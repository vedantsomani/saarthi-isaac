"""Typed canonical-JSON payloads carried by the HIL frame protocol."""

from __future__ import annotations

from dataclasses import dataclass
import json
import math
from typing import Any, Mapping

from saarthi.sensors import GnssState
from saarthi.shield import FlightMode, NavigationIntent, ShieldDecision


def _finite(value: Any, field: str) -> float:
    if type(value) not in (int, float) or type(value) is bool or not math.isfinite(float(value)):
        raise ValueError(f"{field} must be finite numeric")
    return float(value)


def _vector(values: object, size: int, field: str) -> tuple[float, ...]:
    if isinstance(values, (str, bytes)):
        raise ValueError(f"{field} must be a numeric sequence")
    try:
        result = tuple(_finite(value, field) for value in values)  # type: ignore[union-attr]
    except TypeError as exc:
        raise ValueError(f"{field} must be a numeric sequence") from exc
    if len(result) != size:
        raise ValueError(f"{field} must have {size} components")
    return result


@dataclass(frozen=True, slots=True)
class SimSensorState:
    imu_accel_mps2: tuple[float, float, float]
    imu_gyro_rps: tuple[float, float, float]
    flow_velocity_body_mps: tuple[float, float]
    flow_quality: float
    range_m: float | None
    gnss_state: GnssState
    gnss_position_enu_m: tuple[float, float, float] | None
    mode: FlightMode
    fault_flags: int
    wind_velocity_enu_mps: tuple[float, float, float]

    def __post_init__(self) -> None:
        object.__setattr__(self, "imu_accel_mps2", _vector(self.imu_accel_mps2, 3, "imu_accel_mps2"))
        object.__setattr__(self, "imu_gyro_rps", _vector(self.imu_gyro_rps, 3, "imu_gyro_rps"))
        object.__setattr__(self, "flow_velocity_body_mps", _vector(self.flow_velocity_body_mps, 2, "flow_velocity_body_mps"))
        object.__setattr__(self, "flow_quality", _finite(self.flow_quality, "flow_quality"))
        object.__setattr__(self, "wind_velocity_enu_mps", _vector(self.wind_velocity_enu_mps, 3, "wind_velocity_enu_mps"))
        if self.range_m is not None:
            object.__setattr__(self, "range_m", _finite(self.range_m, "range_m"))
        if self.gnss_position_enu_m is not None:
            object.__setattr__(self, "gnss_position_enu_m", _vector(self.gnss_position_enu_m, 3, "gnss_position_enu_m"))
        if not 0.0 <= self.flow_quality <= 1.0 or (self.range_m is not None and self.range_m < 0.0):
            raise ValueError("flow/range values are out of range")
        if type(self.gnss_state) is not GnssState or type(self.mode) is not FlightMode:
            raise ValueError("GNSS/mode enums are invalid")
        if self.gnss_state in {GnssState.DENIED, GnssState.RECOVERING} and self.gnss_position_enu_m is not None:
            raise ValueError("unavailable GNSS must not carry position")
        if type(self.fault_flags) is not int or not 0 <= self.fault_flags <= 0xFFFFFFFF:
            raise ValueError("fault_flags must be unsigned 32-bit")

    def to_payload(self) -> bytes:
        return _json_bytes({
            "kind": "SIM_SENSOR_STATE",
            "imu_accel_mps2": self.imu_accel_mps2,
            "imu_gyro_rps": self.imu_gyro_rps,
            "flow_velocity_body_mps": self.flow_velocity_body_mps,
            "flow_quality": self.flow_quality,
            "range_m": self.range_m,
            "gnss_state": self.gnss_state.value,
            "gnss_position_enu_m": self.gnss_position_enu_m,
            "mode": self.mode.value,
            "fault_flags": self.fault_flags,
            "wind_velocity_enu_mps": self.wind_velocity_enu_mps,
        })


@dataclass(frozen=True, slots=True)
class FlightControllerCommand:
    mode: FlightMode
    controller_state: str
    navigation_intent: NavigationIntent
    health: str
    shield_state: ShieldDecision
    thrust_n: float | None = None
    moment_nm: tuple[float, float, float] | None = None

    def __post_init__(self) -> None:
        if type(self.mode) is not FlightMode or type(self.navigation_intent) is not NavigationIntent:
            raise ValueError("FC mode/navigation intent types are invalid")
        if type(self.controller_state) is not str or not self.controller_state.strip():
            raise ValueError("controller_state must be non-empty")
        if type(self.health) is not str or not self.health.strip() or type(self.shield_state) is not ShieldDecision:
            raise ValueError("FC health/shield state is invalid")
        if self.thrust_n is not None:
            object.__setattr__(self, "thrust_n", _finite(self.thrust_n, "thrust_n"))
            if self.thrust_n < 0.0:
                raise ValueError("thrust_n must be non-negative")
        if self.moment_nm is not None:
            object.__setattr__(self, "moment_nm", _vector(self.moment_nm, 3, "moment_nm"))
        if (self.thrust_n is None) != (self.moment_nm is None):
            raise ValueError("optional controller wrench must include thrust and moment")

    def to_payload(self) -> bytes:
        return _json_bytes({
            "kind": "FC_COMMAND_STATE",
            "mode": self.mode.value,
            "controller_state": self.controller_state,
            "navigation_intent": self.navigation_intent.to_dict(),
            "health": self.health,
            "shield_state": self.shield_state.value,
            "thrust_n": self.thrust_n,
            "moment_nm": self.moment_nm,
        })


def _json_bytes(value: Mapping[str, Any]) -> bytes:
    return json.dumps(value, sort_keys=True, separators=(",", ":"), allow_nan=False).encode("utf-8")


def _json_object(payload: bytes) -> dict[str, Any]:
    try:
        value = json.loads(payload.decode("utf-8"))
    except (UnicodeDecodeError, json.JSONDecodeError) as exc:
        raise ValueError("invalid HIL JSON payload") from exc
    if type(value) is not dict:
        raise ValueError("HIL payload root must be an object")
    return value


def decode_sim_sensor_state(payload: bytes) -> SimSensorState:
    value = _json_object(payload)
    expected = {
        "kind", "imu_accel_mps2", "imu_gyro_rps", "flow_velocity_body_mps",
        "flow_quality", "range_m", "gnss_state", "gnss_position_enu_m", "mode",
        "fault_flags", "wind_velocity_enu_mps",
    }
    if set(value) != expected or value["kind"] != "SIM_SENSOR_STATE":
        raise ValueError("SIM sensor payload schema mismatch")
    return SimSensorState(
        value["imu_accel_mps2"], value["imu_gyro_rps"],
        value["flow_velocity_body_mps"], value["flow_quality"], value["range_m"],
        GnssState(value["gnss_state"]), value["gnss_position_enu_m"],
        FlightMode(value["mode"]), value["fault_flags"], value["wind_velocity_enu_mps"],
    )


def decode_fc_command(payload: bytes) -> FlightControllerCommand:
    value = _json_object(payload)
    expected = {
        "kind", "mode", "controller_state", "navigation_intent", "health",
        "shield_state", "thrust_n", "moment_nm",
    }
    if set(value) != expected or value["kind"] != "FC_COMMAND_STATE" or type(value["navigation_intent"]) is not dict:
        raise ValueError("FC command payload schema mismatch")
    intent = value["navigation_intent"]
    if set(intent) != {"vx_mps", "vy_mps", "vz_mps", "yaw_rate_rps", "mode_intent"}:
        raise ValueError("FC navigation intent schema mismatch")
    return FlightControllerCommand(
        FlightMode(value["mode"]), value["controller_state"],
        NavigationIntent(
            intent["vx_mps"], intent["vy_mps"], intent["vz_mps"],
            intent["yaw_rate_rps"], FlightMode(intent["mode_intent"]),
        ),
        value["health"], ShieldDecision(value["shield_state"]),
        value["thrust_n"], None if value["moment_nm"] is None else tuple(value["moment_nm"]),
    )
