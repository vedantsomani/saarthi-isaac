"""Executable restricted finite-state PRAHARI safety properties P1--P8."""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass
import math
from typing import Hashable, TypeVar

from saarthi.automata import DFA

from .config import ShieldConfig
from .models import (
    EstimatorHealth,
    FlightMode,
    NavigationIntent,
    SafetyProperty,
    ShieldContext,
    predicted_position,
)


StateT = TypeVar("StateT", bound=Hashable)


def _segment_intersects_sphere(
    start_m: tuple[float, float, float],
    end_m: tuple[float, float, float],
    center_m: tuple[float, float, float],
    radius_m: float,
) -> bool:
    segment = tuple(end_m[index] - start_m[index] for index in range(3))
    length_squared = sum(value * value for value in segment)
    if length_squared <= 0.0:
        return math.dist(start_m, center_m) <= radius_m
    projection = sum(
        (center_m[index] - start_m[index]) * segment[index]
        for index in range(3)
    ) / length_squared
    fraction = max(0.0, min(1.0, projection))
    closest = tuple(
        start_m[index] + fraction * segment[index] for index in range(3)
    )
    return sum(
        (closest[index] - center_m[index]) ** 2 for index in range(3)
    ) <= radius_m * radius_m


@dataclass(frozen=True, slots=True)
class Violation:
    property: SafetyProperty
    reason: str
    lookahead_step: int | None = None


@dataclass(slots=True)
class MonitorMemory:
    bad_flow_duration_s: float = 0.0
    critical_estimator_steps: int = 0


def states_with_fallback_route(
    supervisor: DFA[StateT, object], fallback_states: frozenset[StateT]
) -> frozenset[StateT]:
    """Return states with some finite route to a configured fallback state."""

    if not fallback_states <= supervisor.states:
        raise ValueError("fallback_states must belong to supervisor")
    reverse: dict[StateT, set[StateT]] = {state: set() for state in supervisor.states}
    for (source, _), destination in supervisor.transitions.items():
        reverse[destination].add(source)
    reachable: set[StateT] = set(fallback_states)
    queue: deque[StateT] = deque(fallback_states)
    while queue:
        state = queue.popleft()
        for predecessor in reverse[state]:
            if predecessor not in reachable:
                reachable.add(predecessor)
                queue.append(predecessor)
    return frozenset(reachable)


class SafetyMonitorSuite:
    """Stateful evaluation of P1--P8 for one navigation-intent stream."""

    def __init__(self, config: ShieldConfig) -> None:
        self.config = config
        self.memory = MonitorMemory()

    def reset(self) -> None:
        self.memory = MonitorMemory()

    @staticmethod
    def _validate_dt(dt_s: float) -> float:
        if type(dt_s) not in (int, float) or type(dt_s) is bool or not math.isfinite(dt_s):
            raise ValueError("dt_s must be finite numeric")
        if dt_s <= 0.0:
            raise ValueError("dt_s must be positive")
        return float(dt_s)

    def update(self, context: ShieldContext, dt_s: float) -> None:
        dt_s = self._validate_dt(dt_s)
        if context.flow_quality < self.config.flow_min_quality:
            self.memory.bad_flow_duration_s += float(dt_s)
        else:
            self.memory.bad_flow_duration_s = 0.0
        if context.estimator_health is EstimatorHealth.CRITICAL:
            self.memory.critical_estimator_steps += 1
        else:
            self.memory.critical_estimator_steps = 0

    def evaluate(
        self, intent: NavigationIntent, context: ShieldContext, dt_s: float
    ) -> tuple[Violation, ...]:
        dt_s = self._validate_dt(dt_s)
        violations: list[Violation] = []
        cfg = self.config

        if intent.mode_intent is FlightMode.LAND and not (
            context.safe_descent_authorized
            and context.automaton_state in cfg.allowed_land_states
        ):
            violations.append(
                Violation(
                    SafetyProperty.LAND_SEQUENCE,
                    "LAND requires an authorized safe descent supervisor state",
                )
            )

        if (
            context.covariance_trace_m2 > cfg.covariance_high_m2
            and intent.horizontal_speed_mps > cfg.safe_horizontal_speed_mps
        ):
            violations.append(
                Violation(
                    SafetyProperty.HIGH_UNCERTAINTY_SPEED,
                    "horizontal speed exceeds the high-uncertainty safe limit",
                )
            )

        if (
            self.memory.bad_flow_duration_s > cfg.bad_flow_timeout_s
            and intent.vz_mps < 0.0
        ):
            violations.append(
                Violation(
                    SafetyProperty.BAD_FLOW_DESCENT,
                    "descent prohibited after sustained low optical-flow quality",
                )
            )

        safe_fallback_modes = {
            FlightMode.DISARMED,
            FlightMode.HOLD,
            FlightMode.RTL,
            FlightMode.LAND,
            FlightMode.FAILSAFE,
        }
        if (
            self.memory.critical_estimator_steps >= cfg.critical_response_steps
            and intent.mode_intent not in safe_fallback_modes
        ):
            violations.append(
                Violation(
                    SafetyProperty.CRITICAL_ESTIMATOR_RESPONSE,
                    "critical estimator did not enter fallback within the response bound",
                )
            )

        envelope_reason: str | None = None
        envelope_step: int | None = None
        if intent.mode_intent is FlightMode.DISARMED and (
            intent.speed_mps > 1e-12 or abs(intent.yaw_rate_rps) > 1e-12
        ):
            envelope_reason = "DISARMED requires a stationary navigation intent"
            envelope_step = 0
        elif (
            intent.mode_intent is FlightMode.DISARMED
            and context.position_m[2] > cfg.min_altitude_m
        ):
            envelope_reason = "DISARMED is permitted only within the ground band"
            envelope_step = 0
        elif context.tilt_rad > cfg.max_tilt_rad:
            envelope_reason = "current tilt exceeds the configured flight envelope"
            envelope_step = 0
        elif intent.speed_mps > cfg.max_speed_mps:
            envelope_reason = "commanded speed exceeds the configured flight envelope"
            envelope_step = 0
        elif intent.horizontal_speed_mps > cfg.max_horizontal_speed_mps:
            envelope_reason = "commanded horizontal speed exceeds the envelope"
            envelope_step = 0
        elif abs(intent.vz_mps) > cfg.max_vertical_speed_mps:
            envelope_reason = "commanded vertical speed exceeds the envelope"
            envelope_step = 0
        elif abs(intent.yaw_rate_rps) > cfg.max_yaw_rate_rps:
            envelope_reason = "commanded yaw rate exceeds the envelope"
            envelope_step = 0
        else:
            authorized_landing = (
                intent.mode_intent is FlightMode.LAND
                and context.safe_descent_authorized
                and context.automaton_state in cfg.allowed_land_states
            )
            ground_stationary = (
                intent.mode_intent
                in {FlightMode.DISARMED, FlightMode.HOLD, FlightMode.FAILSAFE}
                and context.position_m[2] <= cfg.min_altitude_m
                and intent.speed_mps <= 1e-12
            )
            ascending_recovery = (
                context.position_m[2] < cfg.min_altitude_m
                and intent.vz_mps > 0.0
                and intent.horizontal_speed_mps <= 1e-12
            )
            minimum_z_m = (
                0.0
                if authorized_landing or ground_stationary or ascending_recovery
                else cfg.min_altitude_m
            )
            for step in range(cfg.lookahead_steps + 1):
                x_m, y_m, z_m = predicted_position(context.position_m, intent, dt_s, step)
                if not minimum_z_m <= z_m <= cfg.max_altitude_m:
                    envelope_reason = "predicted altitude exits the configured bounds"
                    envelope_step = step
                    break
                if not cfg.geofence.contains_xy(x_m, y_m):
                    envelope_reason = "predicted position exits the configured geofence"
                    envelope_step = step
                    break
        if envelope_reason is not None:
            violations.append(
                Violation(
                    SafetyProperty.FLIGHT_ENVELOPE,
                    envelope_reason,
                    envelope_step,
                )
            )

        collision: Violation | None = None
        previous = predicted_position(context.position_m, intent, dt_s, 0)
        for obstacle in context.obstacles:
            if math.dist(previous, obstacle.center_m) <= (
                obstacle.radius_m + cfg.collision_margin_m
            ):
                collision = Violation(
                    SafetyProperty.COLLISION_HORIZON,
                    f"predicted collision with {obstacle.obstacle_id}",
                    0,
                )
                break
        for step in range(1, cfg.lookahead_steps + 1):
            if collision is not None:
                break
            position = predicted_position(context.position_m, intent, dt_s, step)
            for obstacle in context.obstacles:
                if _segment_intersects_sphere(
                    previous,
                    position,
                    obstacle.center_m,
                    obstacle.radius_m + cfg.collision_margin_m,
                ):
                    collision = Violation(
                        SafetyProperty.COLLISION_HORIZON,
                        f"predicted collision with {obstacle.obstacle_id}",
                        step,
                    )
                    break
            previous = position
        if collision is not None:
            violations.append(collision)

        allowed = cfg.mode_transitions[context.current_mode]
        if intent.mode_intent not in allowed:
            transition = (
                f"{context.current_mode.value}->{intent.mode_intent.value}"
            )
            violations.append(
                Violation(
                    SafetyProperty.COMMAND_MODE_VALIDITY,
                    f"mode transition {transition} is invalid",
                )
            )

        operational = {
            FlightMode.MANUAL,
            FlightMode.HOLD,
            FlightMode.AUTO,
            FlightMode.RTL,
        }
        if (
            context.current_mode in operational
            and not context.fallback_reachable
            and intent.mode_intent is not FlightMode.FAILSAFE
        ):
            violations.append(
                Violation(
                    SafetyProperty.FAILSAFE_REACHABILITY,
                    "mission supervisor has no configured route to a safe fallback",
                )
            )

        return tuple(violations)
