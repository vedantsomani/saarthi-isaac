"""Replaceable lightweight detector for known/simulated anomaly evidence."""

from __future__ import annotations

from typing import Mapping, Protocol

from saarthi.autonomy.fsm import FlightState

from .models import AnomalyDetection, AnomalyKind, SensorEvidence, finite


class AnomalyDetector(Protocol):
    def detect(
        self, evidence: SensorEvidence, mission_state: FlightState
    ) -> AnomalyDetection | None: ...


class ThresholdAnomalyDetector:
    """Deterministic score gate with no simulator-ground-truth input."""

    def __init__(self, thresholds: Mapping[AnomalyKind, float]) -> None:
        if not isinstance(thresholds, Mapping) or set(thresholds) != set(AnomalyKind):
            raise ValueError("detector thresholds must define every AnomalyKind")
        converted = {
            kind: finite(value, f"threshold[{kind.value}]")
            for kind, value in thresholds.items()
        }
        if any(type(kind) is not AnomalyKind for kind in converted) or any(
            not 0.0 < value <= 1.0 for value in converted.values()
        ):
            raise ValueError("detector thresholds must lie in (0, 1]")
        self.thresholds = converted

    def detect(
        self, evidence: SensorEvidence, mission_state: FlightState
    ) -> AnomalyDetection | None:
        if type(evidence) is not SensorEvidence or type(mission_state) is not FlightState:
            raise ValueError("detector requires SensorEvidence and FlightState")
        if mission_state not in {FlightState.NAVIGATE, FlightState.AVOID_OBSTACLE}:
            return None
        if evidence.signal_score < self.thresholds[evidence.anomaly_kind_hint]:
            return None
        return AnomalyDetection(
            detection_id=f"D_{evidence.evidence_id}",
            timestamp_s=evidence.timestamp_s,
            kind=evidence.anomaly_kind_hint,
            estimated_position_enu_m=evidence.estimated_detection_position_enu_m,
            confidence=evidence.signal_score,
            sensor_source=evidence.source,
            evidence_id=evidence.evidence_id,
            evidence_uri=evidence.evidence_uri,
            mission_state=mission_state,
        )
