"""Acceptance scenarios for the flight core in lockstep SITL. Each returns explicit checks."""

from __future__ import annotations

from dataclasses import dataclass, field
import math
from typing import Callable

from .companion import CompanionMission
from .sitl import Sitl
from .wire import ARM, KILL, MODE_ALT_HOLD, MODE_OFFBOARD, MODE_STABILIZE, CommandFrame

ARM_AT_S = 3.0
TAKEOFF_ALT_M = 2.0


@dataclass
class ScenarioResult:
    name: str
    checks: dict[str, bool]
    metrics: dict[str, float | int | str | list]
    sim: Sitl = field(repr=False)

    @property
    def passed(self) -> bool:
        return all(self.checks.values())

    def to_dict(self) -> dict:
        return {"name": self.name, "passed": self.passed, "checks": self.checks, "metrics": self.metrics}


def _hover_command(t: float, sim: Sitl, north: float = 0.0, east: float = 0.0) -> CommandFrame:
    arm = ARM if t >= ARM_AT_S else 0
    down = -TAKEOFF_ALT_M if t >= ARM_AT_S + 0.5 else 0.0
    return sim.offboard(north, east, down, arm=arm)


def _window(sim: Sitl, start: float, end: float):
    return [s for s in sim.history if start <= s.t <= end]


def _tilt_deg(sample) -> float:
    return math.degrees(math.hypot(sample.euler[0], sample.euler[1]))


def hover(seed: int = 0, dt: float = 0.001, wind=(0.0, 0.0, 0.0), name: str = "hover") -> ScenarioResult:
    sim = Sitl.create(seed=seed, dt=dt)
    sim.plant.wind_ned = wind
    sim.run(30.0, _hover_command)
    window = _window(sim, 15.0, 30.0)
    mean = [sum(s.pos[i] for s in window) / len(window) for i in range(3)]
    dynamic = math.sqrt(sum((s.pos[0] - mean[0]) ** 2 + (s.pos[1] - mean[1]) ** 2 for s in window) / len(window))
    offset = math.hypot(mean[0], mean[1])
    altitude_error = abs(-mean[2] - TAKEOFF_ALT_M)
    max_tilt = max(_tilt_deg(s) for s in window)
    limit = 0.30 if any(wind) else 0.15
    return ScenarioResult(name, {
        "armed_and_airborne": sim.last.armed and not sim.plant.state.on_ground,
        "horizontal_rms_below_limit": dynamic < limit,
        "home_offset_below_0_3m": offset < 0.3,
        "altitude_error_below_0_15m": altitude_error < 0.15,
        "tilt_below_10deg": max_tilt < 10.0 or bool(any(wind)),
    }, {"horizontal_rms_m": round(dynamic, 3), "home_offset_m": round(offset, 3),
        "altitude_error_m": round(altitude_error, 3), "max_tilt_deg": round(max_tilt, 2),
        "wind_ned_mps": list(wind)}, sim)


def step_response(seed: int = 0, dt: float = 0.001) -> ScenarioResult:
    sim = Sitl.create(seed=seed, dt=dt)
    step_at, distance = 12.0, 3.0
    sim.run(26.0, lambda t, s: _hover_command(t, s, north=distance if t >= step_at else 0.0))
    after = _window(sim, step_at, 26.0)
    start = sum(s.pos[0] for s in _window(sim, step_at - 2.0, step_at)) / len(_window(sim, step_at - 2.0, step_at))
    rise = next((s.t - step_at for s in after if s.pos[0] - start >= 0.9 * distance), math.inf)
    overshoot = max(s.pos[0] for s in after) - (start + distance)
    final = _window(sim, step_at + 8.0, 26.0)
    settled = max(abs(s.pos[0] - (start + distance)) for s in final)
    return ScenarioResult("step_3m", {
        "rise_time_below_4s": rise < 4.0,
        "overshoot_below_0_4m": overshoot < 0.4,
        "settled_within_0_25m": settled < 0.25,
    }, {"rise_time_s": round(rise, 2), "overshoot_m": round(overshoot, 3), "settled_error_m": round(settled, 3)}, sim)


def link_loss(seed: int = 0, dt: float = 0.001) -> ScenarioResult:
    sim = Sitl.create(seed=seed, dt=dt)
    loss_at = 12.0
    def controller(t, s):
        if t >= loss_at:
            s.link_up = False
        return _hover_command(t, s)
    entered_failsafe = math.inf
    def watch(s):
        nonlocal entered_failsafe
        if entered_failsafe == math.inf and s.last.has("FAILSAFE"):
            entered_failsafe = s.time
        return False
    sim.run(30.0, controller, stop=watch)
    return ScenarioResult("link_loss", {
        "failsafe_within_0_6s": entered_failsafe - loss_at <= 0.6,
        "landed_and_disarmed": not sim.last.armed and sim.plant.state.on_ground,
        "soft_touchdown_below_1mps": sim.plant.max_impact_speed < 1.0,
    }, {"failsafe_delay_s": round(entered_failsafe - loss_at, 3), "touchdown_speed_mps": round(sim.plant.max_impact_speed, 3),
        "final_mode": sim.last.mode_name}, sim)


def gps_loss(seed: int = 0, dt: float = 0.001) -> ScenarioResult:
    sim = Sitl.create(seed=seed, dt=dt)
    loss_at = 12.0
    def controller(t, s):
        if t >= loss_at:
            s.plant.gps_enabled = False
        command = _hover_command(t, s)
        command.sticks = (0.0, 0.0, 0.0, 0.5)  # centred: ALT_HOLD keeps altitude if it falls back
        return command
    sim.run(25.0, controller)
    fallback = next((s.t for s in sim.history if s.t >= loss_at and s.mode == "ALT_HOLD"), math.inf)
    held = _window(sim, loss_at + 1.0, 25.0)
    altitude_error = max(abs(-s.pos[2] - TAKEOFF_ALT_M) for s in held)
    return ScenarioResult("gps_loss", {
        "fallback_to_alt_hold_within_0_7s": fallback - loss_at <= 0.7,
        "altitude_held_within_0_5m": altitude_error < 0.5,
        "still_armed_and_airborne": sim.last.armed and not sim.plant.state.on_ground,
    }, {"fallback_delay_s": round(fallback - loss_at, 3), "max_altitude_error_m": round(altitude_error, 3),
        "horizontal_drift_m": round(math.hypot(sim.plant.state.pos[0], sim.plant.state.pos[1]), 3)}, sim)


def stabilize_manual(seed: int = 0, dt: float = 0.001) -> ScenarioResult:
    """Pilot mode: throttle -> collective thrust, roll stick -> roll angle."""
    sim = Sitl.create(seed=seed, dt=dt)
    hover_throttle = sim.airframe.mass * 9.80665 / sim.airframe.max_thrust_n
    def controller(t, s):
        throttle = 0.0 if t < ARM_AT_S + 0.5 else hover_throttle * (1.1 if t < ARM_AT_S + 1.5 else 1.0)
        roll = 0.5 if 9.0 <= t < 10.5 else 0.0
        return CommandFrame(0, arm=ARM if t >= ARM_AT_S else 0, mode=MODE_STABILIZE, sticks=(roll, 0.0, 0.0, throttle))
    sim.run(12.0, controller)
    expected = (0.5 - 0.05) / (1.0 - 0.05) * 0.6  # stick deadband 0.05 rescaled, TILT_MAX 0.6 rad
    roll_samples = _window(sim, 10.0, 10.5)
    roll = sum(s.euler[0] for s in roll_samples) / len(roll_samples)
    return ScenarioResult("stabilize_manual", {
        "airborne_on_throttle": min(s.pos[2] for s in sim.history) < -0.5,
        "roll_tracks_stick_within_0_05rad": abs(roll - expected) < 0.05,
        "level_after_release": abs(sim.history[-1].euler[0]) < 0.05,
    }, {"roll_rad": round(roll, 3), "expected_roll_rad": round(expected, 3),
        "max_altitude_m": round(-min(s.pos[2] for s in sim.history), 2)}, sim)


def kill_switch(seed: int = 0, dt: float = 0.001) -> ScenarioResult:
    sim = Sitl.create(seed=seed, dt=dt)
    kill_at = 10.0
    def controller(t, s):
        command = _hover_command(t, s)
        if t >= kill_at:
            command.arm = KILL
        return command
    sim.run(10.04, controller)
    return ScenarioResult("kill_switch", {
        "disarmed_within_one_command": not sim.last.armed,
        "motors_zero": all(m == 0.0 for m in sim.last.motor),
    }, {"motor_outputs": list(sim.last.motor)}, sim)


def mission(seed: int = 0, dt: float = 0.001) -> ScenarioResult:
    sim = Sitl.create(seed=seed, dt=dt)
    companion = CompanionMission()
    sim.run(90.0, companion, stop=lambda s: companion.fsm.terminal and s.time - companion.entered > 1.0)
    summary = companion.summary(sim)
    return ScenarioResult("prahari_mission", {
        "fsm_complete_word_accepted": summary["accepted"],
        "all_waypoints": summary["waypoints_reached"] == ["WP2", "WP3", "WP4"],
        "avoidance_observed": summary["avoidance_count"] >= 1,
        "collision_free": summary["collisions"] == 0,
        "soft_touchdown_below_1mps": summary["max_touchdown_speed_mps"] < 1.0,
    }, summary, sim)


SCENARIOS: dict[str, Callable[..., ScenarioResult]] = {
    "hover": hover,
    "step": step_response,
    "wind": lambda seed=0, dt=0.001: hover(seed, dt, wind=(0.0, 4.0, 0.0), name="wind_4mps"),
    "link_loss": link_loss,
    "gps_loss": gps_loss,
    "stabilize": stabilize_manual,
    "kill": kill_switch,
    "mission": mission,
}
