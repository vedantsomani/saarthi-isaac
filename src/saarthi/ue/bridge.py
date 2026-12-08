"""Unreal bridge with selectable Chaos and reference-core physics ownership.

    Host (firmware, sensors, forces) --UDP 47801--> Unreal (Chaos or reference view)
    Unreal (inputs, Chaos state)    --UDP 47802--> host

Chaos mode sends forces and receives authoritative rigid-body state; the original
core mode sends poses for display. Visual odometry retains its Panda3D proxy scene.
The host control ticks are 1 kHz with frame-sampled measurements in Chaos mode.
Commands are sent at up to 120 Hz; HUD text at 10 Hz.
"""
from __future__ import annotations

from dataclasses import dataclass
from datetime import datetime
import json
import math
import socket
import time
from pathlib import Path

from saarthi.app.host import SessionConfig, SimHost

from saarthi.simcore.frames import q_to_euler

from .convert import ned_to_ue_cm, q_frd_ned_to_ue
from .mission_automaton import MissionAutomaton
from .solar import IST, sun_position

STATE_PORT = 47801
INPUT_PORT = 47802
MODE_KEYS = {"One": "STABILIZE", "Two": "ALT_HOLD", "Three": "POS_HOLD", "Four": "LAND", "Five": "OFFBOARD"}
FAULT_KEYS = {"F1": "imu2_bias", "F2": "baro1_drift", "F3": "mag_interference", "F4": "vibration",
              "F5": "motor0_fail", "F6": "imu0_freeze", "F7": "h7_freeze", "F8": "link_loss"}


@dataclass
class ViewSettings:
    when: datetime                 # local date/time used for the sun position (visual only)
    weather: str = "clear"         # clear | hazy | overcast  (visual sky/fog; physics wind comes from the preset)


WEATHER_VISUAL = {
    # mie_scale: aerosol haze (NCR winter haze ~2-3x clean air); cloud_cover 0..1; fog density.
    "clear": {"mie_scale": 1.0, "cloud_cover": 0.25, "fog_density": 0.012},
    "hazy": {"mie_scale": 3.0, "cloud_cover": 0.35, "fog_density": 0.035},
    "overcast": {"mie_scale": 1.5, "cloud_cover": 0.95, "fog_density": 0.025},
}


class PilotInput:
    """Maps Unreal key/gamepad state onto the host Pilot with the same rules as the Qt GUI."""

    def __init__(self, host: SimHost) -> None:
        self.host = host
        self.takeoff_pending = False
        self.takeoff_until = 0.0
        self.held: set[str] = set()
        self.pad = (0.0, 0.0, 0.0, 0.0)
        self.demo_t0: float | None = None
        self.demo_home = (0.0, 0.0)
        self.demo_centre = (0.0, 1.0)
        self.demo_radius = 10.0
        self.messages: list[str] = []

    def takeoff(self) -> None:
        h = self.host
        h.set_mode("ALT_HOLD")
        h.pilot.throttle = 0.0
        h.arm()
        self.takeoff_pending = True
        self.takeoff_until = 0.0

    mission: MissionAutomaton | None = None

    def press(self, key: str) -> None:
        h = self.host
        if self.mission is not None:
            self.mission.keys.append(key)
            if key == "L" and self.mission.wants_l():
                return  # L ends the mission: the automaton returns home, then lands
        if key == "Enter":
            h.arm()
        elif key == "BackSpace":
            h.disarm(); self.demo_t0 = None
        elif key in MODE_KEYS:
            h.set_mode(MODE_KEYS[key]); self.demo_t0 = None
        elif key == "T":
            self.takeoff()
        elif key == "L":
            h.set_mode("LAND"); self.demo_t0 = None
        elif key == "P":
            h.paused = not h.paused
        elif key == "R":
            h.reset(); self.demo_t0 = None; self.takeoff_pending = False
        elif key == "G":
            ok = h.deploy_parachute()
            self.messages.append(f"parachute request {'accepted' if ok else 'rejected'}")
        elif key == "O":
            self.start_demo()
        elif key in FAULT_KEYS:
            self.messages.append(h.inject(FAULT_KEYS[key]))

    def start_demo(self) -> None:
        """OFFBOARD 20 m circle (the acceptance-soak route) about the current estimated position."""
        a = self.host.sim.actuator
        if a is None or not a.armed:
            self.messages.append("demo route needs an armed, airborne aircraft (press T first)")
            return
        home = (a.pos_ned[0], a.pos_ned[1])
        alt = min(a.pos_ned[2], -5.0)
        # Stay at the current height: the companion's visual odometry needs the downward rangefinder (8 m
        # class) for scale, so climbing over an obstacle would trade a collision risk for a navigation loss
        # (measured: 43 m estimate error at 10 m AGL on the test range). Try the four circle directions.
        blocked, chosen = [], None
        for radius in (10.0, 7.5, 5.0, 4.0):
            for label, centre in (("east", (0.0, 1.0)), ("south", (-1.0, 0.0)), ("west", (0.0, -1.0)), ("north", (1.0, 0.0))):
                hit = self.route_clearance(home, alt, centre, radius)
                if hit is None:
                    chosen = (radius, label, centre)
                    break
                blocked.append(hit)
            if chosen:
                break
        if chosen is None:
            self.messages.append(f"circle demo refused: no circle of 4-10 m radius keeps {self.ROUTE_MARGIN_M:.0f} m "
                                 f"clearance at {-alt:.0f} m ({blocked[0]}); move and press O again")
            return
        radius, label, centre = chosen
        if blocked:
            self.messages.append(f"circle demo: {blocked[0]} is within {self.ROUTE_MARGIN_M:.0f} m of the default route; "
                                 f"flying a {2 * radius:.0f} m circle centred to the {label} instead")
        if -alt > self.RANGEFINDER_M - 1.0:
            self.messages.append(f"warning: {-alt:.0f} m is at the limit of the {self.RANGEFINDER_M:.0f} m rangefinder; "
                                 "visual odometry degrades above it")
        self.demo_t0 = self.host.sim.t
        self.demo_home, self.demo_alt, self.demo_centre, self.demo_radius = home, alt, centre, radius
        self.host.set_mode("OFFBOARD")

    ROUTE_MARGIN_M = 3.0
    RANGEFINDER_M = 8.0

    @staticmethod
    def circle_point(home, centre, phase: float, radius: float = 10.0) -> tuple[float, float]:
        """Point on the demo circle through `home`, centred `radius` away along `centre` (n, e)."""
        cn, ce = centre
        tn, te = ce, -cn                       # tangent at the start point
        return (home[0] + radius * (math.sin(phase) * tn + (1.0 - math.cos(phase)) * cn),
                home[1] + radius * (math.sin(phase) * te + (1.0 - math.cos(phase)) * ce))

    def route_clearance(self, home, alt_d, centre=(0.0, 1.0), radius: float = 10.0) -> str | None:
        """Name of the first obstacle within ROUTE_MARGIN_M of the demo circle, else None.
        Operator-side planning on the known map (estimate frame -> world via the take-off point)."""
        s = self.host.sim.config.start_ned
        world = self.host.world
        for k in range(72):
            pn, pe = self.circle_point(home, centre, 2 * math.pi * k / 72, radius)
            n, e, d = pn + s[0], pe + s[1], alt_d + s[2]
            if world.sphere_contact((n, e, d), self.ROUTE_MARGIN_M) is not None:
                near = min((o for o in world._near(e, n)), default=None,
                           key=lambda o: math.hypot((o.bbox[0] + o.bbox[2]) / 2 - e, (o.bbox[1] + o.bbox[3]) / 2 - n))
                return near.name if near is not None else "an obstacle"
        return None

    def apply(self) -> None:
        h, p = self.host, self.host.pilot
        a = h.sim.actuator
        armed = bool(a and a.armed)
        if self.demo_t0 is not None:
            w, fly = 0.1, h.sim.t - self.demo_t0
            # constant ~1 m/s ground speed whatever the radius
            pn, pe = self.circle_point(self.demo_home, self.demo_centre, w * fly * 10.0 / self.demo_radius, self.demo_radius)
            p.sp_ned = (pn, pe, self.demo_alt)
            p.sp_yaw, p.throttle, p.roll, p.pitch, p.yaw = 0.0, 0.5, 0.0, 0.0, 0.0
            return
        if any(abs(v) > 0.08 for v in self.pad):
            p.roll, p.pitch, p.yaw, thr = self.pad
            p.throttle = (thr + 1) / 2
        else:
            k = self.held
            p.roll = (("Right" in k) - ("Left" in k)) * 0.6
            p.pitch = (("Up" in k) - ("Down" in k)) * 0.6
            p.yaw = (("D" in k) - ("A" in k)) * 0.7
            if p.mode == "STABILIZE":
                p.throttle = min(1.0, max(0.0, p.throttle + 0.01 * (("W" in k) - ("S" in k))))
            else:
                centre = 0.5 if armed else 0.0
                p.throttle = centre + 0.35 * ("W" in k) - (0.35 if centre else 0.0) * ("S" in k)
        if self.takeoff_pending and armed:
            self.takeoff_pending = False
            self.takeoff_until = h.sim.t + 4.0
        if self.takeoff_pending:
            p.throttle = 0.0
        elif armed and self.takeoff_until > h.sim.t:
            p.throttle = 0.85
            # ALT_HOLD holds height only: in a 4 m/s site wind the aircraft drifted into the tree line within
            # 4 s of lift-off (found with the noida_summer_afternoon preset). With a horizontal position source,
            # hand over to POS_HOLD as soon as the aircraft is off the ground.
            pos = h.sim.vehicle.s.pos
            agl = h.sim.vehicle.ground_down(pos[0], pos[1], pos[2]) - pos[2]
            if p.mode == "ALT_HOLD" and h.companion is not None and agl > 0.6 and a.has("ODOM_OK"):
                h.set_mode("POS_HOLD")
                self.messages.append(f"t={h.sim.t:.1f} s: airborne, POS_HOLD on visual odometry")


class UeBridge:
    def __init__(self, cfg: SessionConfig, view: ViewSettings, *, state_port: int = STATE_PORT,
                 input_port: int = INPUT_PORT, host: SimHost | None = None, physics: str = "core") -> None:
        if physics not in ("core", "chaos"):
            raise ValueError("physics must be core or chaos")
        self.cfg, self.view = cfg, view
        self.host = host or SimHost(cfg)
        self.physics = physics
        self.physics_epoch = 0
        self._physics_sim = None
        self._physics_processed_time = None
        self._sync_physics_vehicle()
        self.input = PilotInput(self.host)
        stamp = time.strftime("%Y%m%d_%H%M%S")
        self.mission = MissionAutomaton(Path(__file__).resolve().parents[3] / "logs" / "ue" / f"automaton_{stamp}")
        self.input.mission = self.mission
        self.tx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.rx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.rx.bind(("127.0.0.1", input_port))
        self.rx.setblocking(False)
        self.dest = ("127.0.0.1", state_port)
        self.seq = 0
        self.last_input_wall = None
        self.sun = sun_position(view.when if view.when.tzinfo else view.when.replace(tzinfo=IST))
        self.view_stats: dict = {}
        self.observer_ned = self.pick_observer()

    def _sync_physics_vehicle(self) -> None:
        """Install a force-only vehicle once per session/reset, never during a flight."""
        if self.physics != "chaos" or self._physics_sim is self.host.sim:
            return
        from .chaos import ChaosVehicle
        sim = self.host.sim
        old = sim.vehicle
        sim.vehicle = ChaosVehicle(old.p, sim.env, world=sim.world,
                                   position_ned=sim.config.start_ned, yaw=sim.config.start_yaw,
                                   soc=sim.config.battery_soc, fidelity=sim.fidelity, seed=sim.config.seed,
                                   ambient_c=sim.config.ambient_c)
        self._physics_sim = sim
        self._physics_processed_time = None
        self.physics_epoch += 1

    def pick_observer(self) -> tuple[float, float, float]:
        """Ground-observer camera spot near the take-off point: eye height 1.7 m, >= 3 m from every obstacle
        (a fixed offset once put the camera inside a Bennett building)."""
        s = self.host.sim.config.start_ned
        world = self.host.world
        for r in (15.0, 20.0, 25.0, 30.0, 40.0, 10.0):
            for k in range(16):
                ang = math.pi + 2 * math.pi * k / 16          # start looking from the south-west side
                n, e = s[0] + r * math.cos(ang), s[1] + r * math.sin(ang)
                if world.sphere_contact((n, e, -1.7), 3.0) is None and world.surface_height(e, n) == 0.0:
                    return (n, e, -1.7)
        return (s[0] - 15.0, s[1], -1.7)

    # ------------------------------------------------------------------ input
    def poll_input(self) -> None:
        self._sync_physics_vehicle()
        while True:
            try:
                data, _ = self.rx.recvfrom(65536)
            except (BlockingIOError, ConnectionResetError):
                break
            try:
                msg = json.loads(data)
            except ValueError:
                continue
            if not isinstance(msg, dict):
                continue
            self.last_input_wall = time.perf_counter()
            self.input.held = set(msg.get("held", ()))
            pad = msg.get("pad")
            if pad and len(pad) == 4:
                self.input.pad = tuple(float(v) for v in pad)
            for key in msg.get("pressed", ()):
                self.input.press(key)
            self._sync_physics_vehicle()
            packet = msg.get("physics")
            if (self.physics == "chaos" and isinstance(packet, dict)
                    and packet.get("epoch") == self.physics_epoch):
                self.host.sim.vehicle.accept_feedback(packet)
            if "stats" in msg:
                self.view_stats = msg["stats"]

    # ------------------------------------------------------------------ output
    def estimate_world(self, a) -> tuple[float, float, float]:
        """Firmware position estimate (local frame anchored at the take-off point) in world NED."""
        s = self.host.sim.config.start_ned
        return (a.pos_ned[0] + s[0], a.pos_ned[1] + s[1], a.pos_ned[2] + s[2])

    def state(self) -> dict:
        h = self.host
        sim = h.sim
        v = sim.vehicle
        a = sim.actuator
        chute = h.chute.status() if h.chute else {"state": "n/a", "canopy_fraction": 0.0, "released": False}
        wind = sim.env.wind_ned()
        msg = {
            "seq": self.seq, "t": round(sim.t, 4),
            "pos": [round(c, 2) for c in ned_to_ue_cm(v.s.pos)],
            "q": [round(c, 7) for c in q_frd_ned_to_ue(v.s.q)],
            "vel": [round(c, 2) for c in ned_to_ue_cm(v.s.vel)],
            "rotor": [round(w, 1) for w in v.rotor_omega],
            "est": [round(c, 2) for c in ned_to_ue_cm(self.estimate_world(a))] if a else None,
            "start": [round(c, 2) for c in ned_to_ue_cm(sim.config.start_ned)],
            "observer": [round(c, 2) for c in ned_to_ue_cm(self.observer_ned)],
            "wind": [round(c, 2) for c in ned_to_ue_cm(wind)],
            "chute": {"state": chute["state"], "fraction": round(float(chute.get("canopy_fraction") or 0.0), 3),
                      "released": bool(chute.get("released"))},
            "armed": bool(a and a.armed), "paused": h.paused,
            "sun": {"azimuth": round(self.sun[0], 3), "elevation": round(self.sun[1], 3)},
            "weather": WEATHER_VISUAL[self.view.weather],
        }
        self.seq += 1
        if sim.gnss:
            msg["gnss"] = sim.gnss.status()
            msg["denied_spheres"] = [
                {"name": z.name, "center": ned_to_ue_cm(tuple(p + o for p, o in
                    zip(sim.gnss.frame.geo_to_ned(z.center), sim.gnss.origin_ned))),
                 "radius_cm": z.radius_m * 100}
                for z in sim.gnss.config.denied]
        if self.physics == "chaos":
            msg["physics"] = v.physics_command(self.physics_epoch, h.paused)
        return msg

    def hud(self) -> str:
        h = self.host
        sim = h.sim
        a = sim.actuator
        v = sim.vehicle
        pos = v.s.pos
        agl = v.ground_down(pos[0], pos[1], pos[2]) - pos[2] if hasattr(v, "ground_down") else -pos[2]
        spd = math.hypot(v.s.vel[0], v.s.vel[1])
        lines = [f"SAARTHI | {'UNREAL CHAOS' if self.physics == 'chaos' else 'REFERENCE CORE'}  "
                 f"t={sim.t:7.1f} s  RTF {h.real_time_factor:4.2f}{'  [PAUSED]' if h.paused else ''}",
                 f"{'ARMED' if a and a.armed else 'DISARMED'}  mode {a.mode_name if a else '-'}  "
                 f"AGL {agl:5.1f} m  GS {spd:4.1f} m/s  Vz {-v.s.vel[2]:+4.1f} m/s",
                 f"battery {v.battery.voltage:5.2f} V  SOC {100 * v.battery.soc:3.0f} %",
                 "attitude (sim truth) roll {:+5.1f} pitch {:+5.1f} yaw {:+6.1f} deg".format(
                     *(math.degrees(x) for x in q_to_euler(v.s.q)))]
        if a:
            est = self.estimate_world(a)
            err = math.hypot(est[0] - pos[0], est[1] - pos[1])
            nav = "VO odometry" if a.has("ODOM_OK") else ("GPS" if a.has("GPS_OK") else "NONE (dead reckoning)")
            lines.append(f"nav {nav}  est. error {err:4.1f} m  flags {' '.join(a.status_names()) or '-'}")
        if sim.health is not None:
            hl = sim.health
            lines.append(f"sensors IMU {hl.imu} BARO {hl.baro} MAG {hl.mag}")
        if sim.gnss:
            status = sim.gnss.status()
            lines.append(f"GPS receiver {status['state']}  denied regions: {', '.join(status['regions']) or 'none'}")
        w = sim.env.wind_ned()
        lines.append(f"wind {math.hypot(w[0], w[1]):4.1f} m/s from {(math.degrees(math.atan2(-w[1], -w[0])) % 360):3.0f} deg  "
                     f"sun az {self.sun[0]:3.0f} el {self.sun[1]:3.0f} deg  weather {self.view.weather}")
        if h.chute:
            lines.append(f"parachute {h.chute.state}")
        lines.append(f"VAJRA {h.vajra_status.get('state')}  output stage {'G474 model' if h.stage else 'pass-through'}")
        for m in self.input.messages[-3:]:
            lines.append(f"> {m}")
        lines += self.mission.hud_lines()
        lines.append("T takeoff  L land  1-5 modes  O circle demo  W/S throttle  arrows roll/pitch  A/D yaw  "
                     "C camera  G parachute  F1-F8 faults  R reset  P pause  Esc quit  (L in NAVIGATE = mission_complete)")
        return "\n".join(lines)

    # ------------------------------------------------------------------ loop
    def run(self, duration_s: float | None = None, should_stop=lambda: False, on_tick=None) -> None:
        last = time.perf_counter()
        next_state = next_hud = last
        t_end = None if duration_s is None else last + duration_s
        while not should_stop():
            now = time.perf_counter()
            if t_end is not None and now >= t_end:
                break
            self.poll_input()
            self.input.apply()
            self.advance_physics(now - last)
            self.mission.update(self)
            last = now
            if now >= next_state:
                next_state = now + 1 / 120
                msg = self.state()
                if now >= next_hud:
                    next_hud = now + 0.1
                    msg["hud"] = self.hud()
                self.tx.sendto(json.dumps(msg, separators=(",", ":")).encode(), self.dest)
            if on_tick is not None:
                on_tick(self)
            time.sleep(0.0005)

    def advance_physics(self, wall_dt: float) -> int:
        if self.physics == "core":
            return self.host.advance(wall_dt)
        self._sync_physics_vehicle()
        stamp = self.host.sim.vehicle.feedback_time
        if stamp is None:
            return 0
        previous = self._physics_processed_time
        self._physics_processed_time = stamp
        if previous is None or stamp <= previous:
            return 0
        # Measurements are held between Unreal frames; this is sampled feedback,
        # not an assertion that Chaos or the nav camera runs at 1 kHz.
        return self.host.advance(stamp - previous)

    def close(self) -> None:
        self.mission.close()
        self.tx.close()
        self.rx.close()
        self.host.sim.close()
