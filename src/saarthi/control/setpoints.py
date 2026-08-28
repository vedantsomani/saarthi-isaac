"""Convert shield-approved navigation intents into physical controller targets."""

from __future__ import annotations

from dataclasses import dataclass
import math

from saarthi.shield import FlightMode, NavigationIntent


Vector3 = tuple[float, float, float]


def _finite(value: float, field: str) -> float:
    if type(value) not in (int, float) or type(value) is bool:
        raise ValueError(f"{field} must be numeric")
    result = float(value)
    if not math.isfinite(result):
        raise ValueError(f"{field} must be finite")
    return result


def _vector3(values: Vector3, field: str) -> Vector3:
    if type(values) is not tuple or len(values) != 3:
        raise ValueError(f"{field} must be a three-component tuple")
    return tuple(_finite(value, field) for value in values)  # type: ignore[return-value]


def _wrap_angle_rad(angle_rad: float) -> float:
    return math.atan2(math.sin(angle_rad), math.cos(angle_rad))


@dataclass(frozen=True, slots=True)
class PhysicalControlSetpoint:
    """Local ENU target consumed by the geometric controller.

    This value contains a target, not vehicle state. Applying it therefore still
    requires the controller and PhysX force/wrench path.
    """

    position_enu_m: Vector3
    yaw_rad: float

    def __post_init__(self) -> None:
        object.__setattr__(self, "position_enu_m", _vector3(self.position_enu_m, "position_enu_m"))
        object.__setattr__(self, "yaw_rad", _wrap_angle_rad(_finite(self.yaw_rad, "yaw_rad")))


def intent_to_physical_setpoint(
    intent: NavigationIntent,
    current_position_enu_m: Vector3,
    current_yaw_rad: float,
    lookahead_s: float,
    *,
    max_horizontal_speed_mps: float = 1.5,
    max_vertical_speed_mps: float = 0.8,
    max_yaw_rate_rps: float = 1.0,
) -> PhysicalControlSetpoint:
    """Project an approved velocity intent into a controller target.

    MANUAL and AUTO intents are integrated over a bounded positive lookahead.
    HOLD freezes the current position and heading. RTL, LAND, FAILSAFE, and
    DISARMED retain dedicated execution semantics and are intentionally rejected.
    The caller must pass the runtime shield's executed intent, not an unreviewed
    candidate command.
    """

    if type(intent) is not NavigationIntent:
        raise ValueError("intent must be NavigationIntent")
    position = _vector3(current_position_enu_m, "current_position_enu_m")
    yaw = _finite(current_yaw_rad, "current_yaw_rad")
    lookahead = _finite(lookahead_s, "lookahead_s")
    horizontal_limit = _finite(max_horizontal_speed_mps, "max_horizontal_speed_mps")
    vertical_limit = _finite(max_vertical_speed_mps, "max_vertical_speed_mps")
    yaw_limit = _finite(max_yaw_rate_rps, "max_yaw_rate_rps")
    if not 0.0 < lookahead <= 2.0:
        raise ValueError("lookahead_s must lie in (0, 2]")
    if horizontal_limit <= 0.0 or vertical_limit <= 0.0 or yaw_limit <= 0.0:
        raise ValueError("setpoint limits must be positive")

    if intent.mode_intent is FlightMode.HOLD:
        if intent.speed_mps != 0.0 or intent.yaw_rate_rps != 0.0:
            raise ValueError("HOLD requires a zero velocity and yaw-rate intent")
        return PhysicalControlSetpoint(position, yaw)

    if intent.mode_intent not in {FlightMode.MANUAL, FlightMode.AUTO}:
        raise ValueError(f"mode {intent.mode_intent.value} requires a dedicated executor")
    if intent.horizontal_speed_mps > horizontal_limit:
        raise ValueError("horizontal speed exceeds the physical setpoint limit")
    if abs(intent.vz_mps) > vertical_limit:
        raise ValueError("vertical speed exceeds the physical setpoint limit")
    if abs(intent.yaw_rate_rps) > yaw_limit:
        raise ValueError("yaw rate exceeds the physical setpoint limit")

    try:
        target = tuple(
            _finite(position[index] + velocity * lookahead, "position setpoint")
            for index, velocity in enumerate((intent.vx_mps, intent.vy_mps, intent.vz_mps))
        )
    except OverflowError as exc:
        raise ValueError("position setpoint must be representable") from exc
    return PhysicalControlSetpoint(
        target,  # type: ignore[arg-type]
        yaw + intent.yaw_rate_rps * lookahead,
    )
