"""Readiness, evidence collection, and evaluation for inspection missions."""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Protocol

from saarthi.autonomy.fsm import FlightState
from saarthi.autonomy.mission import MissionManager, Waypoint
from saarthi.geospatial import GeoPoint
from saarthi.weather import WeatherState

from .detector import AnomalyDetector
from .models import (
    AnomalyDetection,
    GroundTruthAnomaly,
    InspectionFinding,
    InspectionPlan,
    SensorEvidence,
    finite,
)


class LocalGeotagger(Protocol):
    def local_to_geo(
        self, east_m: float, north_m: float, up_m: float = 0.0
    ) -> GeoPoint: ...


@dataclass(frozen=True, slots=True)
class ReadinessResult:
    approved: bool
    reasons: tuple[str, ...]
    weather_source: str
    battery_soc: float

    def __post_init__(self) -> None:
        if type(self.approved) is not bool or type(self.reasons) is not tuple or any(
            type(reason) is not str or not reason for reason in self.reasons
        ):
            raise ValueError("readiness status/reasons are invalid")
        if self.approved == bool(self.reasons):
            raise ValueError("approved readiness must have no reasons and rejection must have reasons")
        if type(self.weather_source) is not str or not self.weather_source.strip():
            raise ValueError("weather_source must be non-empty")
        object.__setattr__(self, "battery_soc", finite(self.battery_soc, "battery_soc"))
        if not 0.0 <= self.battery_soc <= 1.0:
            raise ValueError("battery_soc must lie in [0, 1]")


@dataclass(frozen=True, slots=True)
class InspectionReport:
    mission_id: str
    area_id: str
    start_timestamp_s: float
    end_timestamp_s: float
    readiness: ReadinessResult
    findings: tuple[InspectionFinding, ...]
    route_point_count: int
    reached_route_point_ids: tuple[str, ...]
    target_count_evaluation_only: int
    missed_target_ids_evaluation_only: tuple[str, ...]

    def __post_init__(self) -> None:
        for field in ("start_timestamp_s", "end_timestamp_s"):
            object.__setattr__(self, field, finite(getattr(self, field), field))
        if self.start_timestamp_s < 0.0 or self.end_timestamp_s < self.start_timestamp_s:
            raise ValueError("report timestamps are invalid")
        if type(self.readiness) is not ReadinessResult or not self.readiness.approved:
            raise ValueError("report readiness must be approved")
        if type(self.findings) is not tuple or any(
            type(finding) is not InspectionFinding for finding in self.findings
        ):
            raise ValueError("report findings must be an InspectionFinding tuple")
        if type(self.route_point_count) is not int or self.route_point_count < 1:
            raise ValueError("route_point_count must be a positive integer")
        if type(self.reached_route_point_ids) is not tuple or len(
            self.reached_route_point_ids
        ) != self.route_point_count:
            raise ValueError("report must contain every reached route point")
        if type(self.target_count_evaluation_only) is not int or self.target_count_evaluation_only < 0:
            raise ValueError("target count must be a non-negative integer")
        if type(self.missed_target_ids_evaluation_only) is not tuple or any(
            type(target_id) is not str for target_id in self.missed_target_ids_evaluation_only
        ):
            raise ValueError("missed target IDs must be a tuple of strings")
        if self.matched_count_evaluation_only + len(self.missed_target_ids_evaluation_only) != self.target_count_evaluation_only:
            raise ValueError("matched and missed targets must partition evaluator truth")

    @property
    def duration_s(self) -> float:
        return self.end_timestamp_s - self.start_timestamp_s

    @property
    def matched_count_evaluation_only(self) -> int:
        return sum(finding.matched for finding in self.findings)

    @property
    def false_positive_count_evaluation_only(self) -> int:
        return len(self.findings) - self.matched_count_evaluation_only

    @property
    def precision_evaluation_only(self) -> float:
        return self.matched_count_evaluation_only / len(self.findings) if self.findings else 0.0

    @property
    def recall_evaluation_only(self) -> float:
        return (
            self.matched_count_evaluation_only / self.target_count_evaluation_only
            if self.target_count_evaluation_only else 0.0
        )

    @property
    def mean_geotag_error_m_evaluation_only(self) -> float | None:
        errors = tuple(
            finding.geotag_error_m
            for finding in self.findings
            if finding.geotag_error_m is not None
        )
        return math.fsum(errors) / len(errors) if errors else None


def check_inspection_readiness(
    plan: InspectionPlan,
    weather: WeatherState,
    *,
    battery_soc: float,
    estimator_ready: bool,
    fallback_localization_available: bool,
    minimum_battery_soc: float = 0.30,
) -> ReadinessResult:
    if type(plan) is not InspectionPlan or type(weather) is not WeatherState:
        raise ValueError("readiness requires InspectionPlan and WeatherState")
    battery = finite(battery_soc, "battery_soc")
    minimum = finite(minimum_battery_soc, "minimum_battery_soc")
    if not 0.0 <= battery <= 1.0 or not 0.0 < minimum <= 1.0:
        raise ValueError("battery fractions must lie in [0, 1]")
    if type(estimator_ready) is not bool or type(fallback_localization_available) is not bool:
        raise ValueError("readiness flags must be boolean")
    reasons: list[str] = []
    if battery < minimum:
        reasons.append("BATTERY_BELOW_MINIMUM")
    if not estimator_ready:
        reasons.append("ESTIMATOR_NOT_READY")
    if not fallback_localization_available:
        reasons.append("NO_GNSS_DENIAL_LOCALIZATION_FALLBACK")
    if weather.wind_speed_mps > plan.area.max_wind_mps:
        reasons.append("WIND_LIMIT_EXCEEDED")
    if weather.gust_mps > plan.area.max_gust_mps:
        reasons.append("GUST_LIMIT_EXCEEDED")
    if weather.precipitation_mm_h > plan.area.max_precipitation_mm_h:
        reasons.append("PRECIPITATION_LIMIT_EXCEEDED")
    if weather.visibility_m < plan.area.min_visibility_m:
        reasons.append("VISIBILITY_BELOW_MINIMUM")
    return ReadinessResult(not reasons, tuple(reasons), weather.source, battery)


class InspectionEvaluator:
    """Post-detection evaluator; the only inspection object that receives truth."""

    def __init__(
        self,
        truth_evaluation_only: tuple[GroundTruthAnomaly, ...],
        geotagger: LocalGeotagger,
        *,
        match_radius_m: float,
    ) -> None:
        if type(truth_evaluation_only) is not tuple or any(
            type(target) is not GroundTruthAnomaly for target in truth_evaluation_only
        ):
            raise ValueError("truth must be a tuple of GroundTruthAnomaly")
        if len({target.target_id for target in truth_evaluation_only}) != len(truth_evaluation_only):
            raise ValueError("ground-truth target IDs must be unique")
        if not callable(getattr(geotagger, "local_to_geo", None)):
            raise ValueError("geotagger must provide local_to_geo")
        self.truth = truth_evaluation_only
        self.geotagger = geotagger
        self.match_radius_m = finite(match_radius_m, "match_radius_m")
        if self.match_radius_m <= 0.0:
            raise ValueError("match_radius_m must be positive")

    def evaluate(
        self, detections: tuple[AnomalyDetection, ...]
    ) -> tuple[tuple[InspectionFinding, ...], tuple[str, ...]]:
        if type(detections) is not tuple or any(
            type(detection) is not AnomalyDetection for detection in detections
        ):
            raise ValueError("detections must be a tuple of AnomalyDetection")
        matched_ids: set[str] = set()
        findings: list[InspectionFinding] = []
        ordered = sorted(detections, key=lambda item: (item.timestamp_s, item.detection_id))
        for index, detection in enumerate(ordered, start=1):
            candidates = [
                (math.dist(detection.estimated_position_enu_m, target.position_enu_m), target)
                for target in self.truth
                if target.kind is detection.kind and target.target_id not in matched_ids
            ]
            candidates.sort(key=lambda item: (item[0], item[1].target_id))
            match = candidates[0] if candidates and candidates[0][0] <= self.match_radius_m else None
            truth = None if match is None else match[1]
            error = None if match is None else match[0]
            if truth is not None:
                matched_ids.add(truth.target_id)
            estimated = detection.estimated_position_enu_m
            estimated_geo = self.geotagger.local_to_geo(*estimated)
            truth_geo = None if truth is None else self.geotagger.local_to_geo(*truth.position_enu_m)
            findings.append(InspectionFinding(
                finding_id=f"F{index:04d}",
                target_id=None if truth is None else truth.target_id,
                kind=detection.kind,
                timestamp_s=detection.timestamp_s,
                estimated_position_enu_m=estimated,
                estimated_geotag_wgs84=estimated_geo,
                ground_truth_position_enu_m_evaluation_only=(
                    None if truth is None else truth.position_enu_m
                ),
                ground_truth_geotag_wgs84_evaluation_only=truth_geo,
                confidence=detection.confidence,
                sensor_source=detection.sensor_source,
                evidence_id=detection.evidence_id,
                evidence_uri=detection.evidence_uri,
                mission_state=detection.mission_state,
                geotag_error_m=error,
            ))
        missed = tuple(
            target.target_id for target in self.truth if target.target_id not in matched_ids
        )
        return tuple(findings), missed


class InspectionMission:
    """Stateful collection workflow without simulator or ground-truth access."""

    def __init__(
        self,
        plan: InspectionPlan,
        detector: AnomalyDetector,
        *,
        route_tolerance_m: float = 0.5,
    ) -> None:
        if type(plan) is not InspectionPlan or not callable(getattr(detector, "detect", None)):
            raise ValueError("inspection mission requires a plan and detector")
        tolerance = finite(route_tolerance_m, "route_tolerance_m")
        if tolerance <= 0.0:
            raise ValueError("route_tolerance_m must be positive")
        self.plan = plan
        self.detector = detector
        route = tuple(
            Waypoint(f"INSPECTION_{index:03d}", point, tolerance)
            for index, point in enumerate(plan.route_enu_m, start=1)
        )
        home = plan.route_enu_m[0]
        self.navigation = MissionManager(
            route,
            home_hover=home,
            land=(home[0], home[1], plan.area.min_altitude_m),
        )
        self.readiness: ReadinessResult | None = None
        self.start_timestamp_s: float | None = None
        self._detections: list[AnomalyDetection] = []
        self._evidence_ids: set[str] = set()
        self._last_evidence_timestamp_s = -math.inf
        self.finished = False

    @property
    def detections(self) -> tuple[AnomalyDetection, ...]:
        return tuple(self._detections)

    @property
    def route_complete(self) -> bool:
        return self.navigation.complete

    def update_navigation(self, estimated_position_enu_m: tuple[float, float, float]) -> str | None:
        if self.start_timestamp_s is None or self.finished:
            raise RuntimeError("inspection mission is not navigating")
        return self.navigation.update(estimated_position_enu_m)

    def start(self, readiness: ReadinessResult, *, timestamp_s: float) -> None:
        timestamp = finite(timestamp_s, "timestamp_s")
        if type(readiness) is not ReadinessResult or not readiness.approved:
            raise ValueError("inspection cannot start without approved readiness")
        if timestamp < 0.0 or self.start_timestamp_s is not None:
            raise ValueError("inspection start timestamp/state is invalid")
        self.readiness = readiness
        self.start_timestamp_s = timestamp

    def collect(
        self, evidence: SensorEvidence, *, mission_state: FlightState
    ) -> AnomalyDetection | None:
        if self.start_timestamp_s is None or self.finished:
            raise RuntimeError("inspection mission is not collecting evidence")
        if type(evidence) is not SensorEvidence or type(mission_state) is not FlightState:
            raise ValueError("collect requires SensorEvidence and FlightState")
        if evidence.evidence_id in self._evidence_ids:
            raise ValueError("evidence IDs must be unique")
        if evidence.timestamp_s < self.start_timestamp_s or evidence.timestamp_s < self._last_evidence_timestamp_s:
            raise ValueError("evidence timestamps must be causal and monotonic")
        self._evidence_ids.add(evidence.evidence_id)
        self._last_evidence_timestamp_s = evidence.timestamp_s
        detection = self.detector.detect(evidence, mission_state)
        if detection is not None:
            self._detections.append(detection)
        return detection

    def finish(
        self, evaluator: InspectionEvaluator, *, timestamp_s: float
    ) -> InspectionReport:
        timestamp = finite(timestamp_s, "timestamp_s")
        if self.start_timestamp_s is None or self.readiness is None or self.finished:
            raise RuntimeError("inspection mission cannot be finished in its current state")
        if timestamp < self.start_timestamp_s or timestamp < self._last_evidence_timestamp_s:
            raise ValueError("finish timestamp must follow all evidence")
        if type(evaluator) is not InspectionEvaluator:
            raise ValueError("finish requires InspectionEvaluator")
        if not self.route_complete:
            raise RuntimeError("inspection route is incomplete")
        findings, missed = evaluator.evaluate(self.detections)
        self.finished = True
        return InspectionReport(
            mission_id=self.plan.mission_id,
            area_id=self.plan.area.area_id,
            start_timestamp_s=self.start_timestamp_s,
            end_timestamp_s=timestamp,
            readiness=self.readiness,
            findings=findings,
            route_point_count=len(self.plan.route_enu_m),
            reached_route_point_ids=tuple(self.navigation.reached),
            target_count_evaluation_only=len(evaluator.truth),
            missed_target_ids_evaluation_only=missed,
        )
