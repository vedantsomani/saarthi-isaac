"""Seeded, declarative scenarios: world + environment preset + faults + mission script.

Environment presets couple to physics only through the wind/pressure model. Lighting, fog
and visibility are VISUAL-ONLY: they change rendered images (and therefore camera-based
navigation) but have no aerodynamic effect.
"""
from __future__ import annotations

from dataclasses import dataclass, field
import json
import math
from pathlib import Path
import time

import yaml

from saarthi.fcsim.wire import ARM, ARM_KEEP, DISARM, KILL, MODE_NAMES, CommandFrame

from .environment import EnvironmentConfig, WindConfig
from .fidelity import Fidelity
from .recorder import Recorder
from .sensors import Fault
from .sim import SimConfig, Simulation

PRESETS = {
    "calm": dict(wind=WindConfig(), visual={"sun_elevation_deg": 50, "fog_density": 0.0, "exposure": 1.0}),
    "gusty": dict(wind=WindConfig(mean_ned_mps=(3.0, 2.0, 0.0), gust_sigma_mps=(1.5, 1.5, 0.6), gust_tau_s=(2.5, 2.5, 1.0),
                                  discrete_gusts=[(20.0, 3.0, (4.0, -2.0, 0.0))]),
                  visual={"sun_elevation_deg": 35, "fog_density": 0.0, "exposure": 1.0}),
    "indoor": dict(wind=WindConfig(), visual={"sun_elevation_deg": 60, "fog_density": 0.0, "exposure": 1.0, "indoor": True}),
    "low_light": dict(wind=WindConfig(gust_sigma_mps=(0.3, 0.3, 0.1)),
                      visual={"sun_elevation_deg": 4, "fog_density": 0.0, "exposure": 0.25}),
    "fog": dict(wind=WindConfig(mean_ned_mps=(1.0, 0.5, 0.0)), visual={"sun_elevation_deg": 30, "fog_density": 0.025, "exposure": 0.9}),
    "disturbed_sensors": dict(wind=WindConfig(mean_ned_mps=(2.0, 0.0, 0.0), gust_sigma_mps=(0.8, 0.8, 0.3)),
                              visual={"sun_elevation_deg": 45, "fog_density": 0.0, "exposure": 1.0},
                              pressure_sigma=8.0),
}

# Site-climate presets for Greater Noida (~200 m AMSL). Typical seasonal conditions from public climate
# normals (IMD/airport climatology class values), not a forecast and not measured at the campus:
# PROVISIONAL. Wind is the mean at 10 m AGL with suburban power-law shear (alpha 0.22), so the aircraft
# sees less wind near the ground than at altitude. Temperature changes air density, hence thrust and
# power (41 C is ~9 % thinner air than ISA at the site). `ue` holds the matching Unreal sky settings.
_ISA_SITE_C = 15.0 - 0.0065 * 200.0                 # ISA temperature at the site elevation


def _from_deg(speed, from_deg):
    """Wind blowing FROM `from_deg` (meteorological) -> NED velocity of the air."""
    a = math.radians(from_deg + 180.0)
    return (round(speed * math.cos(a), 3), round(speed * math.sin(a), 3), 0.0)


SITE_PRESETS = {
    "noida_winter_morning": dict(
        wind=WindConfig(mean_ned_mps=_from_deg(1.5, 315), gust_sigma_mps=(0.35, 0.35, 0.15), gust_tau_s=(4.0, 4.0, 1.5),
                        reference_height_m=10.0, shear_exponent=0.22),
        ambient_c=10.0, visual={"sun_elevation_deg": 25, "fog_density": 0.004, "exposure": 0.9},
        ue={"time": "2026-01-15T08:45", "weather": "hazy"}),
    "noida_summer_afternoon": dict(
        wind=WindConfig(mean_ned_mps=_from_deg(4.0, 270), gust_sigma_mps=(1.6, 1.6, 0.9), gust_tau_s=(3.0, 3.0, 1.2),
                        reference_height_m=10.0, shear_exponent=0.22),
        ambient_c=41.0, visual={"sun_elevation_deg": 45, "fog_density": 0.002, "exposure": 1.1},
        ue={"time": "2026-05-20T15:00", "weather": "hazy"}),
    "noida_monsoon_evening": dict(
        wind=WindConfig(mean_ned_mps=_from_deg(3.5, 90), gust_sigma_mps=(1.2, 1.2, 0.5), gust_tau_s=(3.0, 3.0, 1.0),
                        reference_height_m=10.0, shear_exponent=0.22),
        ambient_c=31.0, pressure_sigma=4.0, visual={"sun_elevation_deg": 15, "fog_density": 0.003, "exposure": 0.7},
        ue={"time": "2026-08-10T17:30", "weather": "overcast"}),
}
for _name, _p in SITE_PRESETS.items():
    _p["temp_offset_c"] = _p["ambient_c"] - _ISA_SITE_C
PRESETS.update(SITE_PRESETS)


def environment_config(name: str) -> EnvironmentConfig:
    preset = PRESETS[name]
    return EnvironmentConfig(wind=preset["wind"], pressure_disturbance_sigma_pa=preset.get("pressure_sigma", 0.0),
                             temp_offset_c=preset.get("temp_offset_c", 0.0))

MODES = {name: i for i, name in enumerate(MODE_NAMES)}


@dataclass
class Scenario:
    name: str
    world: str = "test_range"
    seed: int = 1
    duration_s: float = 30.0
    environment: str = "calm"
    navigation: str = "none"     # none | vo
    plant_rate_hz: int = 1000
    faults: list[Fault] = field(default_factory=list)
    mission: list[dict] = field(default_factory=list)
    start_ned: tuple = (0.0, 0.0, 0.0)
    start_yaw_deg: float = 0.0
    record_rate_hz: float = 50.0
    expect: dict = field(default_factory=dict)
    gnss: dict | None = None
    fidelity: str | dict = "baseline"   # physics-fidelity profile name or flag mapping (fidelity.py)

    @classmethod
    def load(cls, path: str | Path) -> "Scenario":
        d = yaml.safe_load(Path(path).read_text(encoding="utf-8"))
        faults = [Fault(f["target"], f["kind"], float(f["start_s"]), float(f.get("end_s", math.inf)), f.get("params", {}))
                  for f in d.get("faults", [])]
        return cls(name=d["name"], world=d.get("world", "test_range"), seed=int(d.get("seed", 1)),
                   duration_s=float(d.get("duration_s", 30)), environment=d.get("environment", "calm"),
                   navigation=d.get("navigation", "none"), plant_rate_hz=int(d.get("plant_rate_hz", 1000)),
                   faults=faults, mission=list(d.get("mission", [])), start_ned=tuple(d.get("start_ned", (0, 0, 0))),
                   start_yaw_deg=float(d.get("start_yaw_deg", 0)), record_rate_hz=float(d.get("record_rate_hz", 50)),
                   expect=d.get("expect", {}), gnss=d.get("gnss"), fidelity=d.get("fidelity", "baseline"))

    def environment_config(self) -> EnvironmentConfig:
        return environment_config(self.environment)

    @property
    def visual(self) -> dict:
        return dict(PRESETS[self.environment]["visual"])


class MissionScript:
    """Turns timed mission steps into firmware COMMAND frames (the 'pilot' or companion)."""

    def __init__(self, steps: list[dict], *, nav_loss_land_s: float | None = 3.0) -> None:
        self.steps = sorted(steps, key=lambda s: s["at"])
        self.index = 0
        # Mission-level fallback (declared, configurable; NOT firmware behaviour): if a position mode has
        # been in MODE_FALLBACK (no horizontal position source) for this long, command LAND.
        self.nav_loss_land_s = nav_loss_land_s
        self._fallback_since = None
        self.events: list[dict] = []
        self.state = {"arm": ARM_KEEP, "mode": MODES["STABILIZE"], "sticks": [0.0, 0.0, 0.0, 0.0],
                      "sp": [0.0, 0.0, 0.0], "yaw": 0.0}

    def __call__(self, sim: Simulation) -> None:
        changed = False
        while self.index < len(self.steps) and sim.t >= self.steps[self.index]["at"]:
            s = self.steps[self.index]
            self.index += 1
            changed = True
            if "arm" in s:
                self.state["arm"] = {True: ARM, False: DISARM, "kill": KILL}[s["arm"]]
            if "mode" in s:
                self.state["mode"] = MODES[s["mode"]]
            if "throttle" in s:
                self.state["sticks"][3] = float(s["throttle"])
            for i, key in enumerate(("roll", "pitch", "yaw_stick")):
                if key in s:
                    self.state["sticks"][i] = float(s[key])
            if "sp" in s:
                self.state["sp"] = [float(x) for x in s["sp"]]
            if "yaw" in s:
                self.state["yaw"] = math.radians(float(s["yaw"]))
        a = sim.actuator
        if self.nav_loss_land_s is not None and a is not None and a.armed \
                and self.state["mode"] in (MODES["POS_HOLD"], MODES["OFFBOARD"]) and a.has("MODE_FALLBACK"):
            if self._fallback_since is None:
                self._fallback_since = sim.t
            elif sim.t - self._fallback_since >= self.nav_loss_land_s:
                self.state["mode"] = MODES["LAND"]
                self.index = len(self.steps)   # abandon the rest of the mission
                self.events.append({"t": sim.t, "event": "mission_nav_loss_land",
                                    "fallback_since": self._fallback_since})
                changed = True
        else:
            self._fallback_since = None
        if changed or sim.step_index % 20 == 0:
            st = self.state
            sim.set_command(CommandFrame(time_us=sim.time_us, arm=st["arm"], mode=st["mode"], sticks=tuple(st["sticks"]),
                                         sp_pos_ned=tuple(st["sp"]), sp_yaw=st["yaw"]))


def build(scenario: Scenario, *, odometry_provider=None, output_stage=None, load_providers=(), recorder=None,
          sim_overrides: dict | None = None):
    """`sim_overrides`: SimConfig fields to replace (e.g. a perturbed `aircraft` with nominal `firmware_params`)."""
    from dataclasses import replace
    from .worlds import load as load_world
    world = load_world(scenario.world)
    config = SimConfig(seed=scenario.seed, plant_rate_hz=scenario.plant_rate_hz, environment=scenario.environment_config(),
                       faults=scenario.faults, start_ned=scenario.start_ned, start_yaw=math.radians(scenario.start_yaw_deg),
                       ambient_c=PRESETS[scenario.environment].get("ambient_c", 25.0),
                       fidelity=Fidelity.parse(scenario.fidelity))
    if sim_overrides:
        config = replace(config, **sim_overrides)
    if scenario.gnss:
        from .gnss import GnssConfig
        config.gnss = GnssConfig.from_dict(scenario.gnss)
    sim = Simulation(config, world=world, odometry_provider=odometry_provider, output_stage=output_stage,
                     load_providers=load_providers, recorder=recorder)
    return sim


def fault_detection(sim: Simulation) -> list[dict]:
    """Pair each injected fault with the first firmware health change on that instance."""
    out = []
    for entry in sim.faults.log:
        target = entry["target"]
        detected = None
        if target[:3] in ("imu", "bar", "mag") and target[-1].isdigit():
            kind = "imu" if target.startswith("imu") else "baro" if target.startswith("baro") else "mag"
            idx = int(target[-1])
            for ev in sim.firmware_events:
                if ev["t"] >= entry["t_injected"]:
                    code = ev[kind][idx] if kind != "mag" else ev["mag"]
                    if code not in (0, 1):
                        detected = ev
                        break
        out.append({**entry, "t_detected": detected["t"] if detected else None,
                    "detection_latency_s": round(detected["t"] - entry["t_injected"], 4) if detected else None,
                    "firmware_action": detected["events"] if detected else None})
    return out


def run(scenario: Scenario, output_dir: Path | None = None, *, recorder: Recorder | None = None,
        sim_overrides: dict | None = None, **providers) -> dict:
    """Run the mission. Pass `recorder` to keep the in-memory trace for analysis without writing files."""
    recorder = recorder if recorder is not None else Recorder(scenario.record_rate_hz)
    sim = build(scenario, recorder=recorder, sim_overrides=sim_overrides, **providers)
    script = MissionScript(scenario.mission, nav_loss_land_s=scenario.expect.get("nav_loss_land_s", 3.0))
    wall = time.perf_counter()
    errors = []
    home = sim.vehicle.s.pos   # the firmware's local frame is anchored at the takeoff point
    try:
        steps = round(scenario.duration_s * scenario.plant_rate_hz)
        for k in range(steps):
            script(sim)
            sim.step()
            if k % 100 == 0 and sim.actuator is not None:
                e = sim.actuator.pos_ned
                p = tuple(a - b for a, b in zip(sim.vehicle.s.pos, home))
                errors.append((sim.t, math.hypot(e[0] - p[0], e[1] - p[1]), abs(e[2] - p[2]), math.hypot(p[0], p[1])))
    finally:
        sim.close()
    wall = time.perf_counter() - wall
    horiz = [e[1] for e in errors]
    summary = {
        "scenario": scenario.name, "seed": scenario.seed, "world": scenario.world, "environment": scenario.environment,
        "navigation": scenario.navigation, "plant_rate_hz": scenario.plant_rate_hz, "sim_duration_s": round(sim.t, 3),
        "wall_s": round(wall, 2), "real_time_factor": round(sim.t / wall, 2),
        "controller": "Saarthi firmware fc.c + fcm.c (SITL, in-process)",
        "output_stage": sim.outputs.status() if hasattr(sim.outputs, "status") else str(sim.outputs),
        "final_mode": sim.actuator.mode_name if sim.actuator else None,
        "final_armed": bool(sim.actuator.armed) if sim.actuator else None,
        "final_truth_ned": [round(x, 3) for x in sim.vehicle.s.pos],
        "final_est_ned": [round(x, 3) for x in sim.actuator.pos_ned] if sim.actuator else None,
        "est_horizontal_error_final_m": round(horiz[-1], 3) if horiz else None,
        "est_horizontal_error_max_m": round(max(horiz), 3) if horiz else None,
        "est_vertical_error_max_m": round(max(e[2] for e in errors), 3) if errors else None,
        "truth_horizontal_distance_from_home_final_m": round(errors[-1][3], 3) if errors else None,
        "error_series_1hz": [(round(t, 1), round(h, 3)) for t, h, _, _ in errors[::10]],
        "vehicle_events": sim.vehicle.events, "mission_events": script.events, "faults": fault_detection(sim),
        "fidelity": sim.fidelity.to_dict(),
        "battery_final_v": round(sim.vehicle.battery.voltage, 3), "battery_consumed_ah": round(sim.vehicle.battery.consumed_ah, 4),
        "battery_final_temp_c": round(sim.vehicle.battery.temperature_c, 2) if sim.fidelity.battery_thermal else None,
        "battery_final_soc": round(sim.vehicle.battery.soc, 4),
        "firmware_bytes_sent": sim.firmware.bytes_sent,
        "home_ned": [round(x, 3) for x in home],
        "gnss": sim.gnss.status() if sim.gnss else None,
        "gnss_events": sim.gnss.events if sim.gnss else [],
        "companion": providers["odometry_provider"].summary() if providers.get("odometry_provider") is not None else None,
    }
    if output_dir is not None:
        events = sim.vehicle.events + script.events + [{"t": e["t"], "firmware": e["events"]} for e in sim.firmware_events] + sim.faults.log
        if sim.gnss:
            events += sim.gnss.events
        recorder.write(Path(output_dir), summary=summary, events=sorted(events, key=lambda e: e.get("t", e.get("t_injected", 0))))
        (Path(output_dir) / "scenario.json").write_text(json.dumps(scenario.__dict__, default=str, indent=1), encoding="utf-8")
    return summary
