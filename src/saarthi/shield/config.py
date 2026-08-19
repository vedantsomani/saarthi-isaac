"""Validated configuration for PRAHARI safety properties and shield."""

from __future__ import annotations

from dataclasses import dataclass, field
import math
from types import MappingProxyType
from typing import Any, Mapping

from .models import FlightMode, Geofence


def default_mode_transitions() -> Mapping[FlightMode, frozenset[FlightMode]]:
    modes = {
        FlightMode.DISARMED: frozenset(
            {FlightMode.DISARMED, FlightMode.MANUAL, FlightMode.HOLD, FlightMode.FAILSAFE}
        ),
        FlightMode.MANUAL: frozenset(
            {
                FlightMode.MANUAL,
                FlightMode.HOLD,
                FlightMode.AUTO,
                FlightMode.RTL,
                FlightMode.LAND,
                FlightMode.FAILSAFE,
            }
        ),
        FlightMode.HOLD: frozenset(
            {
                FlightMode.MANUAL,
                FlightMode.HOLD,
                FlightMode.AUTO,
                FlightMode.RTL,
                FlightMode.LAND,
                FlightMode.FAILSAFE,
            }
        ),
        FlightMode.AUTO: frozenset(
            {
                FlightMode.AUTO,
                FlightMode.HOLD,
                FlightMode.RTL,
                FlightMode.LAND,
                FlightMode.FAILSAFE,
            }
        ),
        FlightMode.RTL: frozenset(
            {FlightMode.RTL, FlightMode.HOLD, FlightMode.LAND, FlightMode.FAILSAFE}
        ),
        FlightMode.LAND: frozenset(
            {
                FlightMode.DISARMED,
                FlightMode.LAND,
                FlightMode.HOLD,
                FlightMode.FAILSAFE,
            }
        ),
        FlightMode.FAILSAFE: frozenset(
            {
                FlightMode.DISARMED,
                FlightMode.FAILSAFE,
                FlightMode.HOLD,
                FlightMode.LAND,
            }
        ),
    }
    return MappingProxyType(modes)


@dataclass(frozen=True, slots=True)
class ShieldConfig:
    covariance_high_m2: float = 1.0
    safe_horizontal_speed_mps: float = 0.5
    flow_min_quality: float = 0.25
    bad_flow_timeout_s: float = 0.5
    critical_response_steps: int = 3
    min_altitude_m: float = 0.10
    max_altitude_m: float = 30.0
    max_speed_mps: float = 5.0
    max_horizontal_speed_mps: float = 3.0
    max_vertical_speed_mps: float = 1.5
    max_yaw_rate_rps: float = 2.0
    max_tilt_rad: float = math.radians(35.0)
    geofence: Geofence = field(default_factory=lambda: Geofence(-100.0, 100.0, -100.0, 100.0))
    collision_margin_m: float = 0.25
    lookahead_steps: int = 8
    allowed_land_states: frozenset[str] = frozenset({"RETURN_HOME", "LAND"})
    mode_transitions: Mapping[FlightMode, frozenset[FlightMode]] = field(
        default_factory=default_mode_transitions
    )

    def __post_init__(self) -> None:
        if isinstance(self.allowed_land_states, str):
            raise ValueError("allowed_land_states must be a collection of state names")
        object.__setattr__(self, "allowed_land_states", frozenset(self.allowed_land_states))
        object.__setattr__(
            self,
            "mode_transitions",
            MappingProxyType(
                {
                    mode: frozenset(destinations)
                    for mode, destinations in self.mode_transitions.items()
                }
            ),
        )
        positive = (
            "covariance_high_m2",
            "safe_horizontal_speed_mps",
            "bad_flow_timeout_s",
            "max_altitude_m",
            "max_speed_mps",
            "max_horizontal_speed_mps",
            "max_vertical_speed_mps",
            "max_yaw_rate_rps",
            "max_tilt_rad",
            "collision_margin_m",
        )
        for field_name in positive:
            value = getattr(self, field_name)
            if type(value) not in (int, float) or type(value) is bool or not math.isfinite(value):
                raise ValueError(f"{field_name} must be finite numeric")
            if value <= 0.0:
                raise ValueError(f"{field_name} must be positive")
        if (
            type(self.min_altitude_m) not in (int, float)
            or type(self.min_altitude_m) is bool
            or not math.isfinite(self.min_altitude_m)
        ):
            raise ValueError("min_altitude_m must be finite numeric")
        if (
            type(self.flow_min_quality) not in (int, float)
            or type(self.flow_min_quality) is bool
            or not math.isfinite(self.flow_min_quality)
            or not 0.0 <= self.flow_min_quality <= 1.0
        ):
            raise ValueError("flow_min_quality must lie in [0, 1]")
        if self.min_altitude_m < 0.0 or self.min_altitude_m >= self.max_altitude_m:
            raise ValueError("altitude bounds are invalid")
        if type(self.critical_response_steps) is not int or self.critical_response_steps < 1:
            raise ValueError("critical_response_steps must be a positive integer")
        if type(self.lookahead_steps) is not int or self.lookahead_steps < 1:
            raise ValueError("lookahead_steps must be a positive integer")
        if type(self.geofence) is not Geofence:
            raise ValueError("geofence must be Geofence")
        if not self.allowed_land_states or any(
            type(state) is not str or not state.strip()
            for state in self.allowed_land_states
        ):
            raise ValueError("allowed_land_states must contain non-empty strings")
        if set(self.mode_transitions) != set(FlightMode):
            raise ValueError("mode_transitions must define every FlightMode")
        for mode, destinations in self.mode_transitions.items():
            if type(mode) is not FlightMode or not destinations or any(
                type(destination) is not FlightMode for destination in destinations
            ):
                raise ValueError("mode_transitions contains invalid modes")
            if FlightMode.FAILSAFE not in destinations:
                raise ValueError(
                    f"mode_transitions[{mode.value}] must permit FAILSAFE"
                )

    def to_dict(self) -> dict[str, Any]:
        return {
            "covariance_high_m2": self.covariance_high_m2,
            "safe_horizontal_speed_mps": self.safe_horizontal_speed_mps,
            "flow_min_quality": self.flow_min_quality,
            "bad_flow_timeout_s": self.bad_flow_timeout_s,
            "critical_response_steps": self.critical_response_steps,
            "min_altitude_m": self.min_altitude_m,
            "max_altitude_m": self.max_altitude_m,
            "max_speed_mps": self.max_speed_mps,
            "max_horizontal_speed_mps": self.max_horizontal_speed_mps,
            "max_vertical_speed_mps": self.max_vertical_speed_mps,
            "max_yaw_rate_rps": self.max_yaw_rate_rps,
            "max_tilt_rad": self.max_tilt_rad,
            "geofence": {
                "min_x_m": self.geofence.min_x_m,
                "max_x_m": self.geofence.max_x_m,
                "min_y_m": self.geofence.min_y_m,
                "max_y_m": self.geofence.max_y_m,
            },
            "collision_margin_m": self.collision_margin_m,
            "lookahead_steps": self.lookahead_steps,
            "allowed_land_states": sorted(self.allowed_land_states),
            "mode_transitions": {
                mode.value: sorted(destination.value for destination in destinations)
                for mode, destinations in sorted(
                    self.mode_transitions.items(), key=lambda item: item[0].value
                )
            },
        }

    @classmethod
    def from_mapping(cls, data: Mapping[str, Any]) -> "ShieldConfig":
        values = dict(data)
        geofence_data = values.pop("geofence", None)
        if type(geofence_data) is not dict:
            raise ValueError("shield geofence must be a mapping")
        geofence = Geofence(**geofence_data)
        allowed = values.pop("allowed_land_states", ["RETURN_HOME", "LAND"])
        if type(allowed) is not list:
            raise ValueError("allowed_land_states must be an array")
        mode_data = values.pop("mode_transitions", None)
        transitions = default_mode_transitions()
        if mode_data is not None:
            if type(mode_data) is not dict:
                raise ValueError("mode_transitions must be a mapping")
            transitions = MappingProxyType(
                {
                    FlightMode(source): frozenset(FlightMode(target) for target in targets)
                    for source, targets in mode_data.items()
                }
            )
        return cls(
            **values,
            geofence=geofence,
            allowed_land_states=frozenset(allowed),
            mode_transitions=transitions,
        )
