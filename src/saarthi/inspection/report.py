"""Deterministic JSON/CSV inspection report writer."""

from __future__ import annotations

import csv
from io import StringIO
import json
from pathlib import Path
import tempfile

from .mission import InspectionReport


def report_payload(report: InspectionReport) -> dict[str, object]:
    if type(report) is not InspectionReport:
        raise ValueError("report must be InspectionReport")
    return {
        "schema_version": 1,
        "mission_id": report.mission_id,
        "area_id": report.area_id,
        "start_timestamp_s": report.start_timestamp_s,
        "end_timestamp_s": report.end_timestamp_s,
        "duration_s": report.duration_s,
        "route": {
            "point_count": report.route_point_count,
            "reached_point_ids": list(report.reached_route_point_ids),
            "complete": len(report.reached_route_point_ids) == report.route_point_count,
        },
        "readiness": {
            "approved": report.readiness.approved,
            "reasons": list(report.readiness.reasons),
            "weather_source": report.readiness.weather_source,
            "battery_soc": report.readiness.battery_soc,
        },
        "metrics_evaluation_only": {
            "target_count": report.target_count_evaluation_only,
            "detection_count": len(report.findings),
            "matched_count": report.matched_count_evaluation_only,
            "false_positive_count": report.false_positive_count_evaluation_only,
            "missed_target_ids": list(report.missed_target_ids_evaluation_only),
            "precision": report.precision_evaluation_only,
            "recall": report.recall_evaluation_only,
            "mean_geotag_error_m": report.mean_geotag_error_m_evaluation_only,
        },
        "findings": [finding.to_dict() for finding in report.findings],
        "trust_boundary": (
            "ground truth and matched metrics are evaluator-only; "
            "the detector receives only SensorEvidence"
        ),
    }


def _atomic_text(path: Path, text: str) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    handle = tempfile.NamedTemporaryFile(
        mode="w",
        encoding="utf-8",
        newline="",
        dir=path.parent,
        prefix=f".{path.name}.",
        suffix=".tmp",
        delete=False,
    )
    temporary = Path(handle.name)
    try:
        with handle:
            handle.write(text)
        temporary.replace(path)
    finally:
        if temporary.exists():
            temporary.unlink()


def write_inspection_reports(
    report: InspectionReport, *, json_path: str | Path, csv_path: str | Path
) -> tuple[Path, Path]:
    json_target, csv_target = Path(json_path), Path(csv_path)
    if json_target.resolve() == csv_target.resolve():
        raise ValueError("JSON and CSV report targets must differ")
    payload = report_payload(report)
    _atomic_text(json_target, json.dumps(payload, indent=2, sort_keys=True) + "\n")

    fields = (
        "finding_id", "target_id_evaluation_only", "anomaly_kind", "timestamp_s",
        "estimated_x_m", "estimated_y_m", "estimated_z_m", "estimated_latitude_deg",
        "estimated_longitude_deg", "estimated_altitude_m",
        "truth_x_m_evaluation_only", "truth_y_m_evaluation_only",
        "truth_z_m_evaluation_only", "confidence", "sensor_source", "evidence_id",
        "evidence_uri", "mission_state", "geotag_error_m", "matched_evaluation_only",
    )
    stream = StringIO(newline="")
    writer = csv.DictWriter(stream, fieldnames=fields, lineterminator="\n")
    writer.writeheader()
    for finding in report.findings:
        truth = finding.ground_truth_position_enu_m_evaluation_only
        writer.writerow({
            "finding_id": finding.finding_id,
            "target_id_evaluation_only": finding.target_id or "",
            "anomaly_kind": finding.kind.value,
            "timestamp_s": finding.timestamp_s,
            "estimated_x_m": finding.estimated_position_enu_m[0],
            "estimated_y_m": finding.estimated_position_enu_m[1],
            "estimated_z_m": finding.estimated_position_enu_m[2],
            "estimated_latitude_deg": finding.estimated_geotag_wgs84.latitude_deg,
            "estimated_longitude_deg": finding.estimated_geotag_wgs84.longitude_deg,
            "estimated_altitude_m": finding.estimated_geotag_wgs84.altitude_m,
            "truth_x_m_evaluation_only": "" if truth is None else truth[0],
            "truth_y_m_evaluation_only": "" if truth is None else truth[1],
            "truth_z_m_evaluation_only": "" if truth is None else truth[2],
            "confidence": finding.confidence,
            "sensor_source": finding.sensor_source.value,
            "evidence_id": finding.evidence_id,
            "evidence_uri": finding.evidence_uri or "",
            "mission_state": finding.mission_state.value,
            "geotag_error_m": "" if finding.geotag_error_m is None else finding.geotag_error_m,
            "matched_evaluation_only": finding.matched,
        })
    _atomic_text(csv_target, stream.getvalue())
    return json_target, csv_target
