"""PRAHARI companion: the preserved flight FSM flying the firmware through OFFBOARD setpoints.

Same mission (configs/mission.yaml), same obstacle detector and the same state and
event names as the Isaac runners; the difference is that every setpoint goes to the
C flight core, which estimates, controls and mixes on its own. Mission geometry is
ENU (Isaac convention) and is converted to the firmware's NED at the boundary.
"""

from __future__ import annotations

import math
from pathlib import Path

import yaml

from saarthi.autonomy.fsm import Event, FlightState, FlightStateMachine
from saarthi.autonomy.mission import MissionManager, Waypoint
from saarthi.control.waypoint_controller import StabilityGate
from saarthi.sensors.obstacle_detector import Obstacle, ObstacleDetector

from .sitl import Sitl, enu_to_ned, ned_to_enu
from .wire import ARM, DISARM, MODE_LAND, MODE_OFFBOARD, CommandFrame

ROOT = Path(__file__).resolve().parents[3]


def _vector(values) -> tuple[float, float, float]:
    return tuple(float(v) for v in values)  # type: ignore[return-value]


class CompanionMission:
    STATE_TIMEOUT_S = 25.0
    CRUISE_SPEED_MPS = 1.0
    PREFLIGHT_S = 3.0
    carrot: tuple[float, float, float] | None = None
    _legs = 0

    def __init__(self, mission_path: Path = ROOT / "configs" / "mission.yaml") -> None:
        cfg = yaml.safe_load(Path(mission_path).read_text(encoding="utf-8"))
        self.takeoff = _vector(cfg["takeoff"])
        self.mission = MissionManager(
            [Waypoint(w["name"], _vector(w["position"]), float(w["tolerance"])) for w in cfg["waypoints"]],
            home_hover=_vector(cfg["home_hover"]), land=_vector(cfg["home_ground"]),
        )
        self.detector = ObstacleDetector(
            [Obstacle(o["name"], _vector(o["center"]), float(o["radius"]), float(o["height"])) for o in cfg["obstacles"]],
            safety_distance=float(cfg["obstacle_safety_distance"]), corridor_radius=float(cfg["obstacle_corridor_radius"]),
        )
        self.fsm = FlightStateMachine()
        self.entered = 0.0
        self.target = (0.0, 0.0, 0.0)
        self.avoidance_target = None
        self.avoidance_count = 0
        self.collisions = 0
        self._colliding = False
        self.gate = StabilityGate(0.35, 0.20, 0.35)
        self.hover_gate = StabilityGate(1.5, 0.20, 0.35)
        self.min_obstacle_distance = math.inf

    def _event(self, event: Event, sim: Sitl) -> None:
        if self.fsm.dispatch(event, ned_to_enu(sim.plant.state.pos), ned_to_enu(sim.plant.state.vel), timestamp=sim.time):
            self.entered = sim.time
            self.gate.reset()

    def __call__(self, t: float, sim: Sitl) -> CommandFrame | None:
        fc = sim.last
        estimate = ned_to_enu(fc.pos_ned) if fc else (0.0, 0.0, 0.0)
        velocity = ned_to_enu(fc.vel_ned) if fc else (0.0, 0.0, 0.0)
        truth = ned_to_enu(sim.plant.state.pos)
        dt = 0.02
        state = self.fsm.state

        distance, _ = self.detector.nearest_distance(truth)
        self.min_obstacle_distance = min(self.min_obstacle_distance, distance)
        if distance <= -0.03 and not self._colliding:
            self.collisions += 1
            self._event(Event.UNSAFE_CONDITION, sim)
        self._colliding = distance <= -0.03
        if fc is not None and fc.armed and (fc.has("FAILSAFE") or fc.has("CRASH")):
            self._event(Event.UNSAFE_CONDITION, sim)
        if not self.fsm.terminal and state is not FlightState.IDLE and t - self.entered > self.STATE_TIMEOUT_S:
            self._event(Event.TIMEOUT, sim)

        state = self.fsm.state
        arm, mode = 0, MODE_OFFBOARD
        if state is FlightState.IDLE:
            self.target = (truth[0], truth[1], 0.0)
            # Pre-flight: wait for the estimator and a settled GPS home before START.
            if t >= self.PREFLIGHT_S and fc is not None and fc.has("EST_OK") and fc.has("GPS_OK"):
                self._event(Event.START, sim)
                arm = ARM
        elif state is FlightState.ARM:
            arm = ARM
            if fc is not None and fc.armed and t - self.entered >= 0.8:
                self._event(Event.SYSTEM_READY, sim)
        elif state is FlightState.TAKEOFF:
            self.target = self.takeoff
            if self.gate.update(dt, estimate, self.takeoff, velocity):
                self._event(Event.TARGET_ALTITUDE_REACHED, sim)
        elif state is FlightState.HOVER:
            if self.hover_gate.update(dt, estimate, self.takeoff, velocity):
                self._event(Event.STABLE, sim)
        elif state is FlightState.NAVIGATE:
            current = self.mission.current_target
            if self.avoidance_target is None:
                avoid, _, obstacle = self.detector.should_avoid(estimate, current)
                if avoid and obstacle is not None:
                    self.avoidance_target = self.detector.avoidance_waypoint(estimate, current, obstacle)
                    self.avoidance_count += 1
                    self._event(Event.OBSTACLE_DETECTED, sim)
            if self.fsm.state is FlightState.NAVIGATE:
                self.target = current
                self.mission.update(estimate)
                if self.mission.complete:
                    self._event(Event.MISSION_COMPLETE, sim)
        elif state is FlightState.AVOID_OBSTACLE:
            self.target = self.avoidance_target
            if math.dist(estimate, self.avoidance_target) <= 0.25 and math.hypot(*velocity) <= 0.45:
                self._event(Event.PATH_CLEAR, sim)
        elif state is FlightState.RETURN_HOME:
            self.target = self.mission.home_hover
            if self.gate.update(dt, estimate, self.mission.home_hover, velocity):
                self._event(Event.HOME_REACHED, sim)
        elif state is FlightState.LAND:
            mode = MODE_LAND  # the firmware descends and auto-disarms on touchdown
            if fc is not None and not fc.armed and fc.has("LANDED") and sim.plant.state.on_ground:
                self._event(Event.GROUND_CONTACT, sim)
        else:  # COMPLETE / FAILSAFE: keep the vehicle disarmed (FAILSAFE lands via the FC)
            arm = DISARM
            mode = MODE_LAND
        # Trajectory generation: the setpoint ("carrot") moves toward the target at
        # a bounded speed, so the vehicle can always stop inside the detection range.
        # The carrot restarts at the vehicle on every FSM transition, so a new
        # leg (e.g. the avoidance detour) starts where the vehicle actually is.
        feedforward = (0.0, 0.0, 0.0)
        if self.fsm.state in {FlightState.IDLE, FlightState.ARM} or self.carrot is None:
            self.carrot = self.target
        else:
            if len(self.fsm.history) != self._legs:
                self._legs = len(self.fsm.history)
                self.carrot = estimate
            delta = tuple(self.target[i] - self.carrot[i] for i in range(3))
            length = math.sqrt(sum(d * d for d in delta))
            step = self.CRUISE_SPEED_MPS * dt
            if length <= step:
                self.carrot = self.target
            else:
                self.carrot = tuple(self.carrot[i] + delta[i] * step / length for i in range(3))
                feedforward = tuple(delta[i] / length * self.CRUISE_SPEED_MPS for i in range(3))
        return CommandFrame(0, arm=arm, mode=mode, sp_pos_ned=enu_to_ned(self.carrot), sp_vel_ned=enu_to_ned(feedforward))

    def summary(self, sim: Sitl) -> dict:
        word = [record.event.value for record in self.fsm.history]
        return {
            "final_state": self.fsm.state.value,
            "word": word,
            "accepted": self.fsm.state is FlightState.COMPLETE,
            "waypoints_reached": list(self.mission.reached),
            "avoidance_count": self.avoidance_count,
            "collisions": self.collisions,
            "min_obstacle_clearance_m": round(self.min_obstacle_distance, 3),
            "max_touchdown_speed_mps": round(sim.plant.max_impact_speed, 3),
            "mission_time_s": round(sim.time, 2),
            "transitions": [
                {"t": round(r.timestamp, 2), "from": r.previous_state.value, "event": r.event.value, "to": r.next_state.value}
                for r in self.fsm.history
            ],
        }
