"""SI-unit value objects shared by PRAHARI safety monitors and shield."""

from __future__ import annotations

from dataclasses import dataclass
from enum import Enum
import math
from typing import Any, Iterable


Vector3 = tuple[float, float, float]


class FlightMode(str, Enum):
    DISARMED = "DISARMED"
    MANUAL = "MANUAL"
    HOLD = "HOLD"
    AUTO = "AUTO"
    RTL = "RTL"
    LAND = "LAND"
    FAILSAFE = "FAILSAFE"


class EstimatorHealth(str, Enum):
    GOOD = "GOOD"
    DEGRADED = "DEGRADED"
    POOR = "POOR"
    CRITICAL = "CRITICAL"


class SafetyProperty(str, Enum):
    LAND_SEQUENCE = "P1_LAND_SEQUENCE"
    HIGH_UNCERTAINTY_SPEED = "P2_HIGH_UNCERTAINTY_SPEED"
    BAD_FLOW_DESCENT = "P3_BAD_FLOW_DESCENT"
    CRITICAL_ESTIMATOR_RESPONSE = "P4_CRITICAL_ESTIMATOR_RESPONSE"
    FLIGHT_ENVELOPE = "P5_FLIGHT_ENVELOPE"
    COLLISION_HORIZON = "P6_COLLISION_HORIZON"
    COMMAND_MODE_VALIDITY = "P7_COMMAND_MODE_VALIDITY"
    FAILSAFE_REACHABILITY = "P8_FAILSAFE_REACHABILITY"


class ShieldDecision(str, Enum):
    PASS = "PASS"
    MODIFY = "MODIFY"
    OVERRIDE = "OVERRIDE"
    FAILSAFE = "FAILSAFE"


def _finite(value: float, field: str) -> float:
    if type(value) not in (int, float) or type(value) is bool:
        raise ValueError(f"{field} must be numeric")
    result = float(value)
    if not math.isfinite(result):
        raise ValueError(f"{field} must be finite")
    return result


def vector3(values: Iterable[float], field: str) -> Vector3:
    result = tuple(_finite(value, field) for value in values)
    if len(result) != 3:
        raise ValueError(f"{field} must contain exactly three SI components")
    return result  # type: ignore[return-value]


@dataclass(frozen=True, slots=True)
class NavigationIntent:
    vx_mps: float
    vy_mps: float
    vz_mps: float
    yaw_rate_rps: float
    mode_intent: FlightMode

    def __post_init__(self) -> None:
        for field in ("vx_mps", "vy_mps", "vz_mps", "yaw_rate_rps"):
            object.__setattr__(self, field, _finite(getattr(self, field), field))
        if type(self.mode_intent) is not FlightMode:
            raise ValueError("mode_intent must be FlightMode")

    @property
    def horizontal_speed_mps(self) -> float:
        return math.hypot(self.vx_mps, self.vy_mps)

    @property
    def speed_mps(self) -> float:
        return math.sqrt(
            self.vx_mps * self.vx_mps
            + self.vy_mps * self.vy_mps
            + self.vz_mps * self.vz_mps
        )

    def to_dict(self) -> dict[str, float | str]:
        return {
            "vx_mps": self.vx_mps,
            "vy_mps": self.vy_mps,
            "vz_mps": self.vz_mps,
            "yaw_rate_rps": self.yaw_rate_rps,
            "mode_intent": self.mode_intent.value,
        }


@dataclass(frozen=True, slots=True)
class SphereObstacle:
    obstacle_id: str
    center_m: Vector3
    radius_m: float

    def __post_init__(self) -> None:
        if type(self.obstacle_id) is not str or not self.obstacle_id.strip():
            raise ValueError("obstacle_id must be non-empty")
        object.__setattr__(self, "center_m", vector3(self.center_m, "center_m"))
        object.__setattr__(self, "radius_m", _finite(self.radius_m, "radius_m"))
        if self.radius_m <= 0.0:
            raise ValueError("radius_m must be positive")


@dataclass(frozen=True, slots=True)
class Geofence:
    min_x_m: float
    max_x_m: float
    min_y_m: float
    max_y_m: float

    def __post_init__(self) -> None:
        for field in ("min_x_m", "max_x_m", "min_y_m", "max_y_m"):
            object.__setattr__(self, field, _finite(getattr(self, field), field))
        if self.min_x_m >= self.max_x_m or self.min_y_m >= self.max_y_m:
            raise ValueError("geofence minimums must be less than maximums")

    def contains_xy(self, x_m: float, y_m: float) -> bool:
        return self.min_x_m <= x_m <= self.max_x_m and self.min_y_m <= y_m <= self.max_y_m


@dataclass(frozen=True, slots=True)
class ShieldContext:
    position_m: Vector3
    velocity_mps: Vector3
    position_covariance_diag_m2: Vector3
    flow_quality: float
    estimator_health: EstimatorHealth
    tilt_rad: float
    current_mode: FlightMode
    automaton_state: str
    safe_descent_authorized: bool
    fallback_reachable: bool
    obstacles: tuple[SphereObstacle, ...] = ()

    def __post_init__(self) -> None:
        object.__setattr__(self, "position_m", vector3(self.position_m, "position_m"))
        object.__setattr__(self, "velocity_mps", vector3(self.velocity_mps, "velocity_mps"))
        covariance = vector3(
            self.position_covariance_diag_m2, "position_covariance_diag_m2"
        )
        if any(value < 0.0 for value in covariance):
            raise ValueError("position covariance diagonal must be non-negative")
        object.__setattr__(self, "position_covariance_diag_m2", covariance)
        object.__setattr__(self, "flow_quality", _finite(self.flow_quality, "flow_quality"))
        if not 0.0 <= self.flow_quality <= 1.0:
            raise ValueError("flow_quality must lie in [0, 1]")
        object.__setattr__(self, "tilt_rad", _finite(self.tilt_rad, "tilt_rad"))
        if self.tilt_rad < 0.0:
            raise ValueError("tilt_rad must be non-negative")
        if type(self.estimator_health) is not EstimatorHealth:
            raise ValueError("estimator_health must be EstimatorHealth")
        if type(self.current_mode) is not FlightMode:
            raise ValueError("current_mode must be FlightMode")
        if type(self.automaton_state) is not str or not self.automaton_state.strip():
            raise ValueError("automaton_state must be non-empty")
        if type(self.safe_descent_authorized) is not bool:
            raise ValueError("safe_descent_authorized must be boolean")
        if type(self.fallback_reachable) is not bool:
            raise ValueError("fallback_reachable must be boolean")
        if type(self.obstacles) is not tuple or any(
            type(obstacle) is not SphereObstacle for obstacle in self.obstacles
        ):
            raise ValueError("obstacles must be a tuple of SphereObstacle values")

    @property
    def covariance_trace_m2(self) -> float:
        return sum(self.position_covariance_diag_m2)

    def belief_dict(self) -> dict[str, Any]:
        return {
            "position_m": list(self.position_m),
            "velocity_mps": list(self.velocity_mps),
            "position_covariance_diag_m2": list(self.position_covariance_diag_m2),
            "covariance_trace_m2": self.covariance_trace_m2,
            "flow_quality": self.flow_quality,
            "estimator_health": self.estimator_health.value,
            "tilt_rad": self.tilt_rad,
            "current_mode": self.current_mode.value,
            "automaton_state": self.automaton_state,
            "safe_descent_authorized": self.safe_descent_authorized,
            "fallback_reachable": self.fallback_reachable,
            "obstacles": [
                {
                    "obstacle_id": obstacle.obstacle_id,
                    "center_m": list(obstacle.center_m),
                    "radius_m": obstacle.radius_m,
                }
                for obstacle in self.obstacles
            ],
        }


def predicted_position(
    position_m: Vector3, intent: NavigationIntent, dt_s: float, step: int
) -> Vector3:
    horizon_s = dt_s * step
    return (
        position_m[0] + intent.vx_mps * horizon_s,
        position_m[1] + intent.vy_mps * horizon_s,
        position_m[2] + intent.vz_mps * horizon_s,
    )
