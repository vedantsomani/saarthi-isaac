"""Strict SI-unit data contracts for infrastructure assessment."""

from __future__ import annotations

from dataclasses import dataclass
from enum import Enum
import math

from saarthi.autonomy.fsm import FlightState
from saarthi.geospatial import GeoPoint

Vector3 = tuple[float, float, float]


def finite(value: float, field: str) -> float:
    if type(value) not in (int, float) or type(value) is bool:
        raise ValueError(f"{field} must be numeric")
    result = float(value)
    if not math.isfinite(result):
        raise ValueError(f"{field} must be finite")
    return result


def vector3(values: object, field: str) -> Vector3:
    if isinstance(values, (str, bytes)):
        raise ValueError(f"{field} must be a three-component sequence")
    try:
        result = tuple(finite(value, field) for value in values)  # type: ignore[union-attr]
    except TypeError as exc:
        raise ValueError(f"{field} must be a three-component sequence") from exc
    if len(result) != 3:
        raise ValueError(f"{field} must have exactly three components")
    return result  # type: ignore[return-value]


def identifier(value: str, field: str) -> str:
    if type(value) is not str or not value.strip() or value != value.strip():
        raise ValueError(f"{field} must be a stripped non-empty string")
    allowed = "abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789_-"
    if any(character not in allowed for character in value):
        raise ValueError(f"{field} contains unsupported characters")
    return value


class AnomalyKind(str, Enum):
    THERMAL_HOTSPOT = "THERMAL_HOTSPOT"
    DAMAGED_PANEL_MARKER = "DAMAGED_PANEL_MARKER"
    BLOCKED_ROUTE = "BLOCKED_ROUTE"
    STANDING_WATER = "STANDING_WATER"
    DAMAGED_ROOFTOP_OBJECT = "DAMAGED_ROOFTOP_OBJECT"
    UNEXPECTED_OBSTRUCTION = "UNEXPECTED_OBSTRUCTION"


class SensorSource(str, Enum):
    THERMAL = "THERMAL"
    RGB = "RGB"
    RANGE = "RANGE"
    SIMULATED_MARKER = "SIMULATED_MARKER"


@dataclass(frozen=True, slots=True)
class InspectionArea:
    area_id: str
    min_x_m: float
    max_x_m: float
    min_y_m: float
    max_y_m: float
    min_altitude_m: float
    max_altitude_m: float
    max_wind_mps: float
    max_gust_mps: float
    max_precipitation_mm_h: float
    min_visibility_m: float

    def __post_init__(self) -> None:
        object.__setattr__(self, "area_id", identifier(self.area_id, "area_id"))
        for field in (
            "min_x_m", "max_x_m", "min_y_m", "max_y_m", "min_altitude_m",
            "max_altitude_m", "max_wind_mps", "max_gust_mps",
            "max_precipitation_mm_h", "min_visibility_m",
        ):
            object.__setattr__(self, field, finite(getattr(self, field), field))
        if not (
            self.min_x_m < self.max_x_m
            and self.min_y_m < self.max_y_m
            and 0.0 <= self.min_altitude_m < self.max_altitude_m
            and 0.0 < self.max_wind_mps <= self.max_gust_mps
            and self.max_precipitation_mm_h >= 0.0
            and self.min_visibility_m > 0.0
        ):
            raise ValueError("inspection area bounds/weather limits are inconsistent")

    def contains(self, position_enu_m: Vector3) -> bool:
        x_m, y_m, z_m = vector3(position_enu_m, "position_enu_m")
        return (
            self.min_x_m <= x_m <= self.max_x_m
            and self.min_y_m <= y_m <= self.max_y_m
            and self.min_altitude_m <= z_m <= self.max_altitude_m
        )


@dataclass(frozen=True, slots=True)
class InspectionPlan:
    mission_id: str
    area: InspectionArea
    route_enu_m: tuple[Vector3, ...]

    def __post_init__(self) -> None:
        object.__setattr__(self, "mission_id", identifier(self.mission_id, "mission_id"))
        if type(self.area) is not InspectionArea:
            raise ValueError("area must be InspectionArea")
        if type(self.route_enu_m) is not tuple or not self.route_enu_m:
            raise ValueError("inspection route must be a non-empty tuple")
        route = tuple(vector3(point, "route_enu_m") for point in self.route_enu_m)
        if any(not self.area.contains(point) for point in route):
            raise ValueError("every inspection route point must lie inside the selected area")
        object.__setattr__(self, "route_enu_m", route)


@dataclass(frozen=True, slots=True)
class GroundTruthAnomaly:
    """Simulator/evaluator-only anomaly; never passed to a detector."""

    target_id: str
    kind: AnomalyKind
    position_enu_m: Vector3

    def __post_init__(self) -> None:
        object.__setattr__(self, "target_id", identifier(self.target_id, "target_id"))
        if type(self.kind) is not AnomalyKind:
            raise ValueError("kind must be AnomalyKind")
        object.__setattr__(self, "position_enu_m", vector3(self.position_enu_m, "position_enu_m"))


@dataclass(frozen=True, slots=True)
class SensorEvidence:
    evidence_id: str
    timestamp_s: float
    source: SensorSource
    vehicle_estimated_position_enu_m: Vector3
    relative_detection_enu_m: Vector3
    anomaly_kind_hint: AnomalyKind
    signal_score: float
    evidence_uri: str | None = None

    def __post_init__(self) -> None:
        object.__setattr__(self, "evidence_id", identifier(self.evidence_id, "evidence_id"))
        object.__setattr__(self, "timestamp_s", finite(self.timestamp_s, "timestamp_s"))
        object.__setattr__(self, "signal_score", finite(self.signal_score, "signal_score"))
        object.__setattr__(self, "vehicle_estimated_position_enu_m", vector3(
            self.vehicle_estimated_position_enu_m, "vehicle_estimated_position_enu_m"
        ))
        object.__setattr__(self, "relative_detection_enu_m", vector3(
            self.relative_detection_enu_m, "relative_detection_enu_m"
        ))
        if self.timestamp_s < 0.0 or not 0.0 <= self.signal_score <= 1.0:
            raise ValueError("evidence timestamp/score is out of range")
        if type(self.source) is not SensorSource or type(self.anomaly_kind_hint) is not AnomalyKind:
            raise ValueError("evidence source/kind must use declared enums")
        if self.evidence_uri is not None and (
            type(self.evidence_uri) is not str or not self.evidence_uri.strip()
        ):
            raise ValueError("evidence_uri must be a non-empty string or None")

    @property
    def estimated_detection_position_enu_m(self) -> Vector3:
        return tuple(
            self.vehicle_estimated_position_enu_m[index]
            + self.relative_detection_enu_m[index]
            for index in range(3)
        )  # type: ignore[return-value]


@dataclass(frozen=True, slots=True)
class AnomalyDetection:
    detection_id: str
    timestamp_s: float
    kind: AnomalyKind
    estimated_position_enu_m: Vector3
    confidence: float
    sensor_source: SensorSource
    evidence_id: str
    evidence_uri: str | None
    mission_state: FlightState

    def __post_init__(self) -> None:
        object.__setattr__(self, "detection_id", identifier(self.detection_id, "detection_id"))
        object.__setattr__(self, "evidence_id", identifier(self.evidence_id, "evidence_id"))
        object.__setattr__(self, "timestamp_s", finite(self.timestamp_s, "timestamp_s"))
        object.__setattr__(self, "confidence", finite(self.confidence, "confidence"))
        object.__setattr__(self, "estimated_position_enu_m", vector3(
            self.estimated_position_enu_m, "estimated_position_enu_m"
        ))
        if self.timestamp_s < 0.0 or not 0.0 <= self.confidence <= 1.0:
            raise ValueError("detection timestamp/confidence is out of range")
        if type(self.kind) is not AnomalyKind or type(self.sensor_source) is not SensorSource:
            raise ValueError("detection kind/source must use declared enums")
        if type(self.mission_state) is not FlightState:
            raise ValueError("mission_state must preserve FlightState")
        if self.evidence_uri is not None and (
            type(self.evidence_uri) is not str or not self.evidence_uri.strip()
        ):
            raise ValueError("evidence_uri must be a non-empty string or None")


@dataclass(frozen=True, slots=True)
class InspectionFinding:
    finding_id: str
    target_id: str | None
    kind: AnomalyKind
    timestamp_s: float
    estimated_position_enu_m: Vector3
    estimated_geotag_wgs84: GeoPoint
    ground_truth_position_enu_m_evaluation_only: Vector3 | None
    ground_truth_geotag_wgs84_evaluation_only: GeoPoint | None
    confidence: float
    sensor_source: SensorSource
    evidence_id: str
    evidence_uri: str | None
    mission_state: FlightState
    geotag_error_m: float | None

    def __post_init__(self) -> None:
        object.__setattr__(self, "finding_id", identifier(self.finding_id, "finding_id"))
        object.__setattr__(self, "evidence_id", identifier(self.evidence_id, "evidence_id"))
        if self.target_id is not None:
            object.__setattr__(self, "target_id", identifier(self.target_id, "target_id"))
        object.__setattr__(self, "timestamp_s", finite(self.timestamp_s, "timestamp_s"))
        object.__setattr__(self, "confidence", finite(self.confidence, "confidence"))
        object.__setattr__(self, "estimated_position_enu_m", vector3(
            self.estimated_position_enu_m, "estimated_position_enu_m"
        ))
        if self.ground_truth_position_enu_m_evaluation_only is not None:
            object.__setattr__(self, "ground_truth_position_enu_m_evaluation_only", vector3(
                self.ground_truth_position_enu_m_evaluation_only,
                "ground_truth_position_enu_m_evaluation_only",
            ))
        if self.geotag_error_m is not None:
            object.__setattr__(self, "geotag_error_m", finite(self.geotag_error_m, "geotag_error_m"))
        if self.timestamp_s < 0.0 or not 0.0 <= self.confidence <= 1.0:
            raise ValueError("finding timestamp/confidence is out of range")
        if type(self.kind) is not AnomalyKind or type(self.sensor_source) is not SensorSource:
            raise ValueError("finding kind/source must use declared enums")
        if type(self.mission_state) is not FlightState:
            raise ValueError("finding mission_state must preserve FlightState")
        if type(self.estimated_geotag_wgs84) is not GeoPoint:
            raise ValueError("estimated geotag must be GeoPoint")
        truth_fields = (
            self.target_id,
            self.ground_truth_position_enu_m_evaluation_only,
            self.ground_truth_geotag_wgs84_evaluation_only,
            self.geotag_error_m,
        )
        if any(value is None for value in truth_fields) and not all(
            value is None for value in truth_fields
        ):
            raise ValueError("evaluator truth fields must be all present or all absent")
        if self.ground_truth_geotag_wgs84_evaluation_only is not None and type(
            self.ground_truth_geotag_wgs84_evaluation_only
        ) is not GeoPoint:
            raise ValueError("ground-truth geotag must be GeoPoint")
        if self.geotag_error_m is not None and self.geotag_error_m < 0.0:
            raise ValueError("geotag_error_m must be non-negative")
        if self.evidence_uri is not None and (
            type(self.evidence_uri) is not str or not self.evidence_uri.strip()
        ):
            raise ValueError("evidence_uri must be a non-empty string or None")

    @property
    def matched(self) -> bool:
        return self.target_id is not None

    def to_dict(self) -> dict[str, object]:
        truth_position = self.ground_truth_position_enu_m_evaluation_only
        truth_geo = self.ground_truth_geotag_wgs84_evaluation_only
        return {
            "finding_id": self.finding_id,
            "target_id_evaluation_only": self.target_id,
            "anomaly_kind": self.kind.value,
            "timestamp_s": self.timestamp_s,
            "estimated_position_enu_m": list(self.estimated_position_enu_m),
            "estimated_geotag_wgs84": {
                "latitude_deg": self.estimated_geotag_wgs84.latitude_deg,
                "longitude_deg": self.estimated_geotag_wgs84.longitude_deg,
                "altitude_m": self.estimated_geotag_wgs84.altitude_m,
            },
            "ground_truth_position_enu_m_evaluation_only": (
                None if truth_position is None else list(truth_position)
            ),
            "ground_truth_geotag_wgs84_evaluation_only": (
                None if truth_geo is None else {
                    "latitude_deg": truth_geo.latitude_deg,
                    "longitude_deg": truth_geo.longitude_deg,
                    "altitude_m": truth_geo.altitude_m,
                }
            ),
            "confidence": self.confidence,
            "sensor_source": self.sensor_source.value,
            "evidence_id": self.evidence_id,
            "evidence_uri": self.evidence_uri,
            "mission_state": self.mission_state.value,
            "geotag_error_m": self.geotag_error_m,
            "matched_evaluation_only": self.matched,
        }
