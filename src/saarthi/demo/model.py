"""Truthful, simulator-independent accounting for the professor demo story."""

from __future__ import annotations

from dataclasses import dataclass, field
import math

from saarthi.autonomy.fsm import FlightState
from saarthi.control import CommandKind, FlightCommand
from saarthi.shield import EstimatorHealth, FlightMode, ShieldDecision
from saarthi.sensors import GnssState


Vector3 = tuple[float, float, float]


def command_supervisor_rejection(
    command: FlightCommand,
    fsm_state: FlightState,
) -> str | None:
    """Reject UI commands that cannot be represented by the preserved FSM."""

    if type(command) is not FlightCommand or type(fsm_state) is not FlightState:
        raise ValueError("command and FSM state must use their declared types")
    if command.kind is not CommandKind.SET_MODE:
        return None
    if command.requested_mode is FlightMode.LAND and fsm_state not in {
        FlightState.RETURN_HOME,
        FlightState.LAND,
    }:
        return "LAND_REQUIRES_SAFE_DESCENT_SEQUENCE"
    if command.requested_mode is FlightMode.RTL and fsm_state not in {
        FlightState.NAVIGATE,
        FlightState.RETURN_HOME,
    }:
        return "RTL_REQUIRES_ACTIVE_MISSION"
    return None


def _finite(value: float, field_name: str) -> float:
    if type(value) not in (int, float) or type(value) is bool:
        raise ValueError(f"{field_name} must be numeric")
    result = float(value)
    if not math.isfinite(result):
        raise ValueError(f"{field_name} must be finite")
    return result


def _vector3(value: Vector3, field_name: str) -> Vector3:
    if type(value) is not tuple or len(value) != 3:
        raise ValueError(f"{field_name} must be a three-component tuple")
    return tuple(_finite(component, field_name) for component in value)  # type: ignore[return-value]


@dataclass(frozen=True, slots=True)
class DashboardSnapshot:
    """One display update. Values are SI and originate in runtime modules."""

    timestamp_s: float
    fsm_state: FlightState
    control_mode: FlightMode
    armed: bool
    position_enu_m: Vector3
    target_enu_m: Vector3
    gnss_state: GnssState
    covariance_trace_m2: float
    estimator_health: EstimatorHealth
    flow_quality: float
    weather_source: str
    wind_speed_mps: float
    gust_mps: float
    shield_decision: ShieldDecision
    shield_interventions: int
    route_points_reached: int
    route_point_count: int
    findings: int
    status: str

    def __post_init__(self) -> None:
        for name in (
            "timestamp_s", "covariance_trace_m2", "flow_quality",
            "wind_speed_mps", "gust_mps",
        ):
            object.__setattr__(self, name, _finite(getattr(self, name), name))
        object.__setattr__(self, "position_enu_m", _vector3(self.position_enu_m, "position_enu_m"))
        object.__setattr__(self, "target_enu_m", _vector3(self.target_enu_m, "target_enu_m"))
        if self.timestamp_s < 0.0 or self.covariance_trace_m2 < 0.0:
            raise ValueError("time and covariance must be non-negative")
        if not 0.0 <= self.flow_quality <= 1.0:
            raise ValueError("flow_quality must lie in [0, 1]")
        if self.wind_speed_mps < 0.0 or self.gust_mps < 0.0:
            raise ValueError("weather speeds must be non-negative")
        if (
            type(self.fsm_state) is not FlightState
            or type(self.control_mode) is not FlightMode
            or type(self.gnss_state) is not GnssState
            or type(self.estimator_health) is not EstimatorHealth
            or type(self.shield_decision) is not ShieldDecision
            or type(self.armed) is not bool
        ):
            raise ValueError("dashboard enum/boolean fields are invalid")
        for name in (
            "shield_interventions", "route_points_reached", "route_point_count", "findings"
        ):
            value = getattr(self, name)
            if type(value) is not int or value < 0:
                raise ValueError(f"{name} must be a non-negative integer")
        if self.route_point_count < 1 or self.route_points_reached > self.route_point_count:
            raise ValueError("route progress is invalid")
        if any(
            type(value) is not str or not value.strip()
            for value in (self.weather_source, self.status)
        ):
            raise ValueError("dashboard strings must be non-empty")


@dataclass(slots=True)
class DemoAudit:
    """Accumulates measured evidence for all critical visual-demo claims."""

    mode_sequence: list[FlightMode] = field(default_factory=list)
    fsm_sequence: list[FlightState] = field(default_factory=lambda: [FlightState.IDLE])
    gnss_sequence: list[GnssState] = field(default_factory=list)
    denial_started_s: float | None = None
    denial_ended_s: float | None = None
    covariance_at_denial_start_m2: float | None = None
    maximum_denial_covariance_m2: float = 0.0
    minimum_flow_quality: float = 1.0
    maximum_flow_quality: float = 0.0
    maximum_wind_force_n: float = 0.0
    shield_decisions: list[ShieldDecision] = field(default_factory=list)
    findings: int = 0
    peak_gpu_memory_mib: float | None = None

    def record_mode(self, mode: FlightMode) -> None:
        if type(mode) is not FlightMode:
            raise ValueError("mode must be FlightMode")
        if not self.mode_sequence or self.mode_sequence[-1] is not mode:
            self.mode_sequence.append(mode)

    def record_fsm(self, state: FlightState) -> None:
        if type(state) is not FlightState:
            raise ValueError("state must be FlightState")
        if self.fsm_sequence[-1] is not state:
            self.fsm_sequence.append(state)

    def record_localization(
        self,
        timestamp_s: float,
        gnss_state: GnssState,
        covariance_trace_m2: float,
        flow_quality: float,
    ) -> None:
        timestamp = _finite(timestamp_s, "timestamp_s")
        covariance = _finite(covariance_trace_m2, "covariance_trace_m2")
        quality = _finite(flow_quality, "flow_quality")
        if timestamp < 0.0 or covariance < 0.0 or not 0.0 <= quality <= 1.0:
            raise ValueError("localization sample is invalid")
        if not self.gnss_sequence or self.gnss_sequence[-1] is not gnss_state:
            self.gnss_sequence.append(gnss_state)
        self.minimum_flow_quality = min(self.minimum_flow_quality, quality)
        self.maximum_flow_quality = max(self.maximum_flow_quality, quality)
        if gnss_state is GnssState.DENIED:
            if self.denial_started_s is None:
                self.denial_started_s = timestamp
                self.covariance_at_denial_start_m2 = covariance
            self.maximum_denial_covariance_m2 = max(self.maximum_denial_covariance_m2, covariance)
        elif self.denial_started_s is not None and self.denial_ended_s is None:
            self.denial_ended_s = timestamp

    def record_shield(self, decision: ShieldDecision) -> None:
        if type(decision) is not ShieldDecision:
            raise ValueError("decision must be ShieldDecision")
        self.shield_decisions.append(decision)

    @property
    def denial_duration_s(self) -> float:
        if self.denial_started_s is None or self.denial_ended_s is None:
            return 0.0
        return self.denial_ended_s - self.denial_started_s

    @property
    def covariance_growth_during_denial_m2(self) -> float:
        if self.covariance_at_denial_start_m2 is None:
            return 0.0
        return self.maximum_denial_covariance_m2 - self.covariance_at_denial_start_m2

    def acceptance(self, *, route_complete: bool, collisions: int, safety_violations: int) -> dict[str, bool]:
        required_modes = (FlightMode.MANUAL, FlightMode.HOLD, FlightMode.AUTO, FlightMode.RTL, FlightMode.LAND)
        cursor = 0
        for mode in self.mode_sequence:
            if cursor < len(required_modes) and mode is required_modes[cursor]:
                cursor += 1
        return {
            "manual_hold_auto_rtl_land_observed": cursor == len(required_modes),
            "gnss_denial_observed": GnssState.DENIED in self.gnss_sequence,
            "gnss_recovery_observed": self.denial_duration_s > 0.0,
            "covariance_grew_during_denial": self.covariance_growth_during_denial_m2 > 1e-6,
            "optical_flow_quality_changed": self.maximum_flow_quality - self.minimum_flow_quality > 0.05,
            "physical_weather_force_applied": self.maximum_wind_force_n > 0.0,
            "shield_intervened": any(decision is not ShieldDecision.PASS for decision in self.shield_decisions),
            "inspection_finding_recorded": self.findings > 0,
            "inspection_route_complete": route_complete,
            "fsm_complete": bool(self.fsm_sequence and self.fsm_sequence[-1] is FlightState.COMPLETE),
            "collision_free": collisions == 0,
            "safety_violation_free": safety_violations == 0,
        }
