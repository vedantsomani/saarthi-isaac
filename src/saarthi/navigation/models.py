"""Immutable, truth-free values for classical high-level navigation."""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Iterable

from saarthi.sensors import GnssState
from saarthi.shield import FlightMode, NavigationIntent, SphereObstacle


Vector3 = tuple[float, float, float]


def finite(value: float, field: str) -> float:
    if type(value) not in (int, float) or type(value) is bool:
        raise ValueError(f"{field} must be numeric")
    try:
        result = float(value)
    except (OverflowError, ValueError) as exc:
        raise ValueError(f"{field} must be finite numeric") from exc
    if not math.isfinite(result):
        raise ValueError(f"{field} must be finite")
    return result


def vector3(values: Iterable[float], field: str) -> Vector3:
    try:
        result = tuple(finite(value, field) for value in values)
    except TypeError as exc:
        raise ValueError(f"{field} must be an iterable") from exc
    if len(result) != 3:
        raise ValueError(f"{field} must contain exactly three SI components")
    return result  # type: ignore[return-value]


@dataclass(frozen=True, slots=True)
class LocalizationRegion:
    """Map-prior region where a candidate route is expected to be observable.

    A region describes prior map knowledge (for example, textured floor), not
    simulator truth. ``quality_gain`` is a bounded heuristic used only for
    local candidate ranking; the estimator covariance remains authoritative.
    """

    region_id: str
    center_enu_m: Vector3
    radius_m: float
    quality_gain: float

    def __post_init__(self) -> None:
        if (
            type(self.region_id) is not str
            or not self.region_id.strip()
            or self.region_id != self.region_id.strip()
        ):
            raise ValueError("region_id must be a non-empty stripped string")
        object.__setattr__(self, "center_enu_m", vector3(self.center_enu_m, "center_enu_m"))
        object.__setattr__(self, "radius_m", finite(self.radius_m, "radius_m"))
        object.__setattr__(self, "quality_gain", finite(self.quality_gain, "quality_gain"))
        if self.radius_m <= 0.0 or not 0.0 <= self.quality_gain <= 1.0:
            raise ValueError("region radius must be positive and quality_gain must lie in [0, 1]")


@dataclass(frozen=True, slots=True)
class NavigationObservation:
    """Measurement-derived support plus explicitly separated map priors.

    ``detected_obstacles`` are local perception outputs transformed upstream
    into ENU using estimated pose only (never truth). ``mapped_obstacles`` are
    likewise ENU, while they and ``localization_regions`` are prior mission-map
    data. No field accepts simulator truth or a reference pose.
    """

    timestamp_s: float
    gnss_state: GnssState
    flow_valid: bool
    flow_quality: float
    range_valid: bool
    range_m: float | None
    detected_obstacles: tuple[SphereObstacle, ...] = ()
    mapped_obstacles: tuple[SphereObstacle, ...] = ()
    localization_regions: tuple[LocalizationRegion, ...] = ()

    def __post_init__(self) -> None:
        object.__setattr__(self, "timestamp_s", finite(self.timestamp_s, "timestamp_s"))
        object.__setattr__(self, "flow_quality", finite(self.flow_quality, "flow_quality"))
        if self.timestamp_s < 0.0:
            raise ValueError("timestamp_s must be non-negative")
        if type(self.gnss_state) is not GnssState:
            raise ValueError("gnss_state must be GnssState")
        if type(self.flow_valid) is not bool or type(self.range_valid) is not bool:
            raise ValueError("flow_valid and range_valid must be boolean")
        if not 0.0 <= self.flow_quality <= 1.0:
            raise ValueError("flow_quality must lie in [0, 1]")
        if not self.flow_valid and self.flow_quality != 0.0:
            raise ValueError("invalid optical flow must have zero quality")
        if self.range_m is not None:
            object.__setattr__(self, "range_m", finite(self.range_m, "range_m"))
            if self.range_m < 0.0:
                raise ValueError("range_m must be non-negative")
        if self.range_valid != (self.range_m is not None):
            raise ValueError("valid range requires a value and invalid range requires None")
        for name, expected_type in (
            ("detected_obstacles", SphereObstacle),
            ("mapped_obstacles", SphereObstacle),
            ("localization_regions", LocalizationRegion),
        ):
            value = getattr(self, name)
            if type(value) is not tuple or any(type(item) is not expected_type for item in value):
                raise ValueError(f"{name} must be a tuple of {expected_type.__name__} values")
            identifiers = [
                item.obstacle_id if expected_type is SphereObstacle else item.region_id
                for item in value
            ]
            if expected_type is SphereObstacle and any(
                identifier != identifier.strip() for identifier in identifiers
            ):
                raise ValueError(f"{name} identifiers must be stripped")
            if len(identifiers) != len(set(identifiers)):
                raise ValueError(f"{name} identifiers must be unique")
        overlap = {item.obstacle_id for item in self.detected_obstacles} & {
            item.obstacle_id for item in self.mapped_obstacles
        }
        if overlap:
            raise ValueError("detected and mapped obstacle identifiers must be disjoint")

    @property
    def obstacles(self) -> tuple[SphereObstacle, ...]:
        return self.detected_obstacles + self.mapped_obstacles


@dataclass(frozen=True, slots=True)
class CandidateCost:
    """Raw and weighted terms of the required classical objective."""

    path_length_m: float
    predicted_uncertainty_m2: float
    collision_risk: float
    control_effort_m2ps2: float
    weighted_path: float
    weighted_uncertainty: float
    weighted_obstacle: float
    weighted_control: float
    total: float

    def __post_init__(self) -> None:
        names = tuple(self.__dataclass_fields__)
        for name in names:
            object.__setattr__(self, name, finite(getattr(self, name), name))
            if getattr(self, name) < 0.0:
                raise ValueError(f"{name} must be non-negative")
        expected = (
            self.weighted_path
            + self.weighted_uncertainty
            + self.weighted_obstacle
            + self.weighted_control
        )
        if not math.isclose(self.total, expected, rel_tol=1e-12, abs_tol=1e-12):
            raise ValueError("total must equal the four weighted cost components")


@dataclass(frozen=True, slots=True)
class CandidateEvaluation:
    index: int
    heading_offset_rad: float
    speed_scale: float
    velocity_enu_mps: Vector3
    endpoint_enu_m: Vector3
    minimum_clearance_m: float | None
    local_observability_gain: float
    blocked: bool
    cost: CandidateCost

    def __post_init__(self) -> None:
        if type(self.index) is not int or self.index < 0:
            raise ValueError("index must be a non-negative integer")
        for name in (
            "heading_offset_rad",
            "speed_scale",
            "local_observability_gain",
        ):
            object.__setattr__(self, name, finite(getattr(self, name), name))
        if self.minimum_clearance_m is not None:
            object.__setattr__(
                self,
                "minimum_clearance_m",
                finite(self.minimum_clearance_m, "minimum_clearance_m"),
            )
        if self.speed_scale <= 0.0 or not 0.0 <= self.local_observability_gain <= 1.0:
            raise ValueError("candidate scale/gain is invalid")
        object.__setattr__(self, "velocity_enu_mps", vector3(self.velocity_enu_mps, "velocity_enu_mps"))
        object.__setattr__(self, "endpoint_enu_m", vector3(self.endpoint_enu_m, "endpoint_enu_m"))
        if type(self.blocked) is not bool or type(self.cost) is not CandidateCost:
            raise ValueError("candidate blocked/cost values are invalid")


@dataclass(frozen=True, slots=True)
class ClassicalDecision:
    """Auditable planner output consumed by the safety shield/controller stack."""

    timestamp_s: float
    intent: NavigationIntent
    reason: str
    uncertainty_speed_scale: float
    selected_candidate_index: int | None
    candidates: tuple[CandidateEvaluation, ...]

    def __post_init__(self) -> None:
        object.__setattr__(self, "timestamp_s", finite(self.timestamp_s, "timestamp_s"))
        object.__setattr__(
            self,
            "uncertainty_speed_scale",
            finite(self.uncertainty_speed_scale, "uncertainty_speed_scale"),
        )
        if self.timestamp_s < 0.0 or not 0.0 <= self.uncertainty_speed_scale <= 1.0:
            raise ValueError("decision timestamp/speed scale is invalid")
        if type(self.intent) is not NavigationIntent:
            raise ValueError("intent must be NavigationIntent")
        if type(self.reason) is not str or not self.reason.strip() or self.reason != self.reason.strip():
            raise ValueError("reason must be a non-empty stripped string")
        if type(self.candidates) is not tuple or any(
            type(candidate) is not CandidateEvaluation for candidate in self.candidates
        ):
            raise ValueError("candidates must be a tuple of CandidateEvaluation values")
        indices = tuple(candidate.index for candidate in self.candidates)
        if len(indices) != len(set(indices)):
            raise ValueError("candidate indices must be unique")
        if self.selected_candidate_index is None:
            if self.intent.mode_intent is FlightMode.AUTO:
                raise ValueError("AUTO decisions require a selected candidate")
        else:
            selected = next(
                (
                    candidate
                    for candidate in self.candidates
                    if candidate.index == self.selected_candidate_index
                ),
                None,
            )
            if type(self.selected_candidate_index) is not int or selected is None:
                raise ValueError("selected_candidate_index must identify a candidate")
            if self.intent.mode_intent is not FlightMode.AUTO:
                raise ValueError("non-AUTO decisions cannot select a candidate")
            if selected.blocked or (
                self.intent.vx_mps,
                self.intent.vy_mps,
                self.intent.vz_mps,
            ) != selected.velocity_enu_mps:
                raise ValueError("AUTO intent must match its selected unblocked candidate")

    @property
    def selected_candidate(self) -> CandidateEvaluation | None:
        return next(
            (item for item in self.candidates if item.index == self.selected_candidate_index),
            None,
        )
