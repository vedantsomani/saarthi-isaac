"""Unreal view bridge: runs the authoritative simulation in real time and streams state to Unreal.

    Simulation (SimHost: fc.c + fcm.c SITL, 8 sensors, G474 model, parachute, companion VO on the
    deterministic headless nav camera, VAJRA)  --UDP JSON 127.0.0.1:47801-->  Unreal (draw only)
    Unreal (keyboard/gamepad state)            --UDP JSON 127.0.0.1:47802-->  bridge (pilot input)

Unreal never integrates the vehicle and nothing Unreal renders reaches the navigation stack.
Timing: the host accumulator advances whole 1 kHz plant steps against wall time exactly as in
the Qt GUI; state goes out at 120 Hz, the HUD text at 10 Hz.
"""
from __future__ import annotations

from dataclasses import dataclass
from datetime import datetime
import json
import math
import socket
import time

from saarthi.app.host import SessionConfig, SimHost

from saarthi.simcore.frames import q_to_euler

from .convert import ned_to_ue_cm, q_frd_ned_to_ue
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
        self.messages: list[str] = []

    def takeoff(self) -> None:
        h = self.host
        h.set_mode("ALT_HOLD")
        h.pilot.throttle = 0.0
        h.arm()
        self.takeoff_pending = True
        self.takeoff_until = 0.0

    def press(self, key: str) -> None:
        h = self.host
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
        self.demo_t0 = self.host.sim.t
        self.demo_home = (a.pos_ned[0], a.pos_ned[1])
        self.demo_alt = min(a.pos_ned[2], -5.0)
        self.host.set_mode("OFFBOARD")

    def apply(self) -> None:
        h, p = self.host, self.host.pilot
        a = h.sim.actuator
        armed = bool(a and a.armed)
        if self.demo_t0 is not None:
            w, fly = 0.1, h.sim.t - self.demo_t0
            p.sp_ned = (self.demo_home[0] + 10.0 * math.sin(w * fly), self.demo_home[1] + 10.0 * (1.0 - math.cos(w * fly)),
                        self.demo_alt)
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
                 input_port: int = INPUT_PORT, host: SimHost | None = None) -> None:
        self.cfg, self.view = cfg, view
        self.host = host or SimHost(cfg)
        self.input = PilotInput(self.host)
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
        while True:
            try:
                data, _ = self.rx.recvfrom(65536)
            except (BlockingIOError, ConnectionResetError):
                break
            try:
                msg = json.loads(data)
            except ValueError:
                continue
            self.last_input_wall = time.perf_counter()
            self.input.held = set(msg.get("held", ()))
            pad = msg.get("pad")
            if pad and len(pad) == 4:
                self.input.pad = tuple(float(v) for v in pad)
            for key in msg.get("pressed", ()):
                self.input.press(key)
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
        return msg

    def hud(self) -> str:
        h = self.host
        sim = h.sim
        a = sim.actuator
        v = sim.vehicle
        pos = v.s.pos
        agl = v.ground_down(pos[0], pos[1], pos[2]) - pos[2] if hasattr(v, "ground_down") else -pos[2]
        spd = math.hypot(v.s.vel[0], v.s.vel[1])
        lines = [f"SAARTHI SIM  t={sim.t:7.1f} s  RTF {h.real_time_factor:4.2f}{'  [PAUSED]' if h.paused else ''}",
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
        w = sim.env.wind_ned()
        lines.append(f"wind {math.hypot(w[0], w[1]):4.1f} m/s from {(math.degrees(math.atan2(-w[1], -w[0])) % 360):3.0f} deg  "
                     f"sun az {self.sun[0]:3.0f} el {self.sun[1]:3.0f} deg  weather {self.view.weather}")
        if h.chute:
            lines.append(f"parachute {h.chute.state}")
        lines.append(f"VAJRA {h.vajra_status.get('state')}  output stage {'G474 model' if h.stage else 'pass-through'}")
        for m in self.input.messages[-3:]:
            lines.append(f"> {m}")
        lines.append("T takeoff  L land  1-5 modes  O circle demo  W/S throttle  arrows roll/pitch  A/D yaw  "
                     "C camera  G parachute  F1-F8 faults  R reset  P pause  Esc quit")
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
            self.host.advance(now - last)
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

    def close(self) -> None:
        self.tx.close()
        self.rx.close()
        self.host.sim.close()
