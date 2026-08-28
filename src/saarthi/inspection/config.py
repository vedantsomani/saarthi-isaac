"""Strict YAML scenario loader for deterministic inspection trials."""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path
from types import MappingProxyType
from typing import Any, Mapping

import yaml
from yaml.resolver import BaseResolver

from saarthi.autonomy.fsm import FlightState

from .models import (
    AnomalyKind,
    GroundTruthAnomaly,
    InspectionArea,
    InspectionPlan,
    SensorEvidence,
    SensorSource,
    finite,
)


@dataclass(frozen=True, slots=True)
class EvidenceEvent:
    evidence: SensorEvidence
    mission_state: FlightState

    def __post_init__(self) -> None:
        if type(self.evidence) is not SensorEvidence or type(self.mission_state) is not FlightState:
            raise ValueError("evidence event types are invalid")


@dataclass(frozen=True, slots=True)
class InspectionScenario:
    plan: InspectionPlan
    truth_evaluation_only: tuple[GroundTruthAnomaly, ...]
    evidence_events: tuple[EvidenceEvent, ...]
    detector_thresholds: Mapping[AnomalyKind, float]
    match_radius_m: float
    battery_soc: float
    minimum_battery_soc: float
    estimator_ready: bool
    fallback_localization_available: bool
    weather_sample_time_s: float
    start_timestamp_s: float
    end_timestamp_s: float

    def __post_init__(self) -> None:
        if type(self.plan) is not InspectionPlan:
            raise ValueError("scenario plan must be InspectionPlan")
        if type(self.truth_evaluation_only) is not tuple or any(
            type(item) is not GroundTruthAnomaly for item in self.truth_evaluation_only
        ):
            raise ValueError("scenario truth must be GroundTruthAnomaly tuple")
        if type(self.evidence_events) is not tuple or any(
            type(item) is not EvidenceEvent for item in self.evidence_events
        ):
            raise ValueError("scenario evidence must be EvidenceEvent tuple")
        if len({item.target_id for item in self.truth_evaluation_only}) != len(
            self.truth_evaluation_only
        ):
            raise ValueError("scenario ground-truth target IDs must be unique")
        if any(
            not self.plan.area.contains(item.position_enu_m)
            for item in self.truth_evaluation_only
        ):
            raise ValueError("scenario ground truth must lie inside the inspection area")
        if not isinstance(self.detector_thresholds, Mapping) or any(
            type(kind) is not AnomalyKind for kind in self.detector_thresholds
        ):
            raise ValueError("scenario detector thresholds have invalid keys")
        thresholds = {
            kind: finite(value, f"detector_thresholds[{kind.value}]")
            for kind, value in self.detector_thresholds.items()
        }
        if set(thresholds) != set(AnomalyKind) or any(
            type(kind) is not AnomalyKind or not 0.0 < value <= 1.0
            for kind, value in thresholds.items()
        ):
            raise ValueError("scenario thresholds must define every anomaly in (0, 1]")
        object.__setattr__(self, "detector_thresholds", MappingProxyType(thresholds))
        for field in (
            "match_radius_m", "battery_soc", "minimum_battery_soc",
            "weather_sample_time_s", "start_timestamp_s", "end_timestamp_s",
        ):
            object.__setattr__(self, field, finite(getattr(self, field), field))
        if (
            self.match_radius_m <= 0.0
            or not 0.0 <= self.battery_soc <= 1.0
            or not 0.0 < self.minimum_battery_soc <= 1.0
            or self.weather_sample_time_s < 0.0
            or self.start_timestamp_s < 0.0
            or self.end_timestamp_s < self.start_timestamp_s
        ):
            raise ValueError("scenario timing/readiness values are inconsistent")
        if type(self.estimator_ready) is not bool or type(self.fallback_localization_available) is not bool:
            raise ValueError("scenario readiness flags must be boolean")
        timestamps = tuple(event.evidence.timestamp_s for event in self.evidence_events)
        if timestamps != tuple(sorted(timestamps)) or any(
            value < self.start_timestamp_s or value > self.end_timestamp_s
            for value in timestamps
        ):
            raise ValueError("scenario evidence timestamps must be sorted and in mission bounds")


class _UniqueKeyLoader(yaml.SafeLoader):
    pass


def _unique_mapping(
    loader: _UniqueKeyLoader, node: yaml.MappingNode, deep: bool = False
) -> dict[Any, Any]:
    result: dict[Any, Any] = {}
    for key_node, value_node in node.value:
        key = loader.construct_object(key_node, deep=deep)
        try:
            if key in result:
                raise ValueError(f"duplicate YAML key: {key!r}")
            result[key] = loader.construct_object(value_node, deep=deep)
        except TypeError as exc:
            raise ValueError("inspection YAML keys must be hashable") from exc
    return result


_UniqueKeyLoader.add_constructor(BaseResolver.DEFAULT_MAPPING_TAG, _unique_mapping)


def _mapping(value: object, field: str) -> dict[str, Any]:
    if type(value) is not dict or any(type(key) is not str for key in value):
        raise ValueError(f"{field} must be a string-keyed mapping")
    return value


def _exact(data: Mapping[str, Any], expected: set[str], field: str) -> None:
    if set(data) != expected:
        missing, extra = sorted(expected - set(data)), sorted(set(data) - expected)
        raise ValueError(f"{field} schema mismatch: missing={missing}, extra={extra}")


def load_inspection_scenario(path: str | Path) -> InspectionScenario:
    with Path(path).open(encoding="utf-8") as stream:
        root = _mapping(yaml.load(stream, Loader=_UniqueKeyLoader), "inspection root")
    _exact(root, {
        "mission_id", "area", "route_enu_m", "readiness", "detector_thresholds",
        "match_radius_m", "ground_truth_evaluation_only", "evidence",
        "start_timestamp_s", "end_timestamp_s",
    }, "inspection root")

    area_data = _mapping(root["area"], "area")
    _exact(area_data, set(InspectionArea.__dataclass_fields__), "area")
    area = InspectionArea(**area_data)
    if type(root["route_enu_m"]) is not list:
        raise ValueError("route_enu_m must be an array")
    plan = InspectionPlan(root["mission_id"], area, tuple(root["route_enu_m"]))

    readiness = _mapping(root["readiness"], "readiness")
    _exact(readiness, {
        "battery_soc", "minimum_battery_soc", "estimator_ready",
        "fallback_localization_available", "weather_sample_time_s",
    }, "readiness")
    threshold_data = _mapping(root["detector_thresholds"], "detector_thresholds")
    thresholds = {AnomalyKind(key): value for key, value in threshold_data.items()}

    truth_data = root["ground_truth_evaluation_only"]
    if type(truth_data) is not list:
        raise ValueError("ground_truth_evaluation_only must be an array")
    truth: list[GroundTruthAnomaly] = []
    for index, raw in enumerate(truth_data):
        item = _mapping(raw, f"ground_truth_evaluation_only[{index}]")
        _exact(item, {"target_id", "kind", "position_enu_m"}, "ground truth item")
        truth.append(GroundTruthAnomaly(
            item["target_id"], AnomalyKind(item["kind"]), item["position_enu_m"]
        ))

    evidence_data = root["evidence"]
    if type(evidence_data) is not list:
        raise ValueError("evidence must be an array")
    events: list[EvidenceEvent] = []
    for index, raw in enumerate(evidence_data):
        item = _mapping(raw, f"evidence[{index}]")
        _exact(item, {
            "evidence_id", "timestamp_s", "source", "vehicle_estimated_position_enu_m",
            "relative_detection_enu_m", "anomaly_kind_hint", "signal_score",
            "evidence_uri", "mission_state",
        }, "evidence item")
        events.append(EvidenceEvent(
            SensorEvidence(
                evidence_id=item["evidence_id"],
                timestamp_s=item["timestamp_s"],
                source=SensorSource(item["source"]),
                vehicle_estimated_position_enu_m=item["vehicle_estimated_position_enu_m"],
                relative_detection_enu_m=item["relative_detection_enu_m"],
                anomaly_kind_hint=AnomalyKind(item["anomaly_kind_hint"]),
                signal_score=item["signal_score"],
                evidence_uri=item["evidence_uri"],
            ),
            FlightState(item["mission_state"]),
        ))
    return InspectionScenario(
        plan=plan,
        truth_evaluation_only=tuple(truth),
        evidence_events=tuple(events),
        detector_thresholds=thresholds,
        match_radius_m=root["match_radius_m"],
        battery_soc=readiness["battery_soc"],
        minimum_battery_soc=readiness["minimum_battery_soc"],
        estimator_ready=readiness["estimator_ready"],
        fallback_localization_available=readiness["fallback_localization_available"],
        weather_sample_time_s=readiness["weather_sample_time_s"],
        start_timestamp_s=root["start_timestamp_s"],
        end_timestamp_s=root["end_timestamp_s"],
    )
