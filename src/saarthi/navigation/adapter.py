"""Strict bridge from high-level velocity intents to position control targets."""

from __future__ import annotations

from saarthi.shield import FlightMode, NavigationIntent

from .config import ClassicalPlannerConfig
from .models import Vector3, finite, vector3


def intent_to_position_setpoint(
    intent: NavigationIntent,
    current_position_enu_m: Vector3,
    lookahead_s: float,
    config: ClassicalPlannerConfig = ClassicalPlannerConfig(),
) -> Vector3:
    """Return an ENU position target for the existing geometric controller.

    AUTO integrates a velocity already bounded by ``config`` over a positive
    lookahead no longer than the planning horizon. A zero HOLD intent maps to
    the current position. FAILSAFE and other modes are rejected because the
    position controller cannot represent their distinct execution semantics;
    yaw-rate commands likewise require a separate adapter.
    """

    if type(intent) is not NavigationIntent:
        raise ValueError("intent must be NavigationIntent")
    if type(config) is not ClassicalPlannerConfig:
        raise ValueError("config must be ClassicalPlannerConfig")
    position = vector3(current_position_enu_m, "current_position_enu_m")
    lookahead = finite(lookahead_s, "lookahead_s")
    if not 0.0 < lookahead <= config.planning_horizon_s:
        raise ValueError("lookahead_s must lie in (0, planning_horizon_s]")

    if intent.mode_intent is FlightMode.AUTO:
        if (
            intent.horizontal_speed_mps > config.max_horizontal_speed_mps
            or abs(intent.vz_mps) > config.max_vertical_speed_mps
        ):
            raise ValueError("AUTO velocity exceeds configured navigation bounds")
        if intent.yaw_rate_rps != 0.0:
            raise ValueError("position-setpoint adapter cannot represent yaw rate")
        try:
            setpoint = tuple(
                finite(
                    position[index] + velocity * lookahead,
                    "position setpoint",
                )
                for index, velocity in enumerate(
                    (intent.vx_mps, intent.vy_mps, intent.vz_mps)
                )
            )
        except OverflowError as exc:
            raise ValueError("position setpoint must be representable") from exc
        return setpoint  # type: ignore[return-value]

    if intent.mode_intent is FlightMode.HOLD:
        if (
            intent.vx_mps != 0.0
            or intent.vy_mps != 0.0
            or intent.vz_mps != 0.0
            or intent.yaw_rate_rps != 0.0
        ):
            raise ValueError("HOLD position targets require a zero intent")
        return position

    raise ValueError(
        f"mode {intent.mode_intent.value} requires a dedicated mode adapter"
    )
