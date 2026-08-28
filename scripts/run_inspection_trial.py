"""Run the deterministic Bennett infrastructure-assessment evidence trial."""

from __future__ import annotations

import argparse
import json
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))

from saarthi.geospatial import BennettEnvironment  # noqa: E402
from saarthi.inspection import (  # noqa: E402
    InspectionEvaluator,
    InspectionMission,
    ThresholdAnomalyDetector,
    check_inspection_readiness,
    load_inspection_scenario,
    write_inspection_reports,
)
from saarthi.weather import load_configured_weather  # noqa: E402


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--config",
        type=Path,
        default=ROOT / "configs" / "inspection" / "bennett_demo.yaml",
    )
    parser.add_argument(
        "--weather-config",
        type=Path,
        default=ROOT / "configs" / "weather" / "default.yaml",
    )
    parser.add_argument(
        "--output-dir",
        type=Path,
        default=ROOT / "logs" / "inspection" / "phase17",
    )
    args = parser.parse_args()

    scenario = load_inspection_scenario(args.config)
    weather = load_configured_weather(args.weather_config).sample(
        scenario.weather_sample_time_s
    )
    readiness = check_inspection_readiness(
        scenario.plan,
        weather,
        battery_soc=scenario.battery_soc,
        estimator_ready=scenario.estimator_ready,
        fallback_localization_available=scenario.fallback_localization_available,
        minimum_battery_soc=scenario.minimum_battery_soc,
    )
    if not readiness.approved:
        print(json.dumps({"approved": False, "reasons": readiness.reasons}, sort_keys=True))
        return 2

    mission = InspectionMission(
        scenario.plan, ThresholdAnomalyDetector(scenario.detector_thresholds)
    )
    mission.start(readiness, timestamp_s=scenario.start_timestamp_s)
    # Pure mission-layer progression only; Phase 20 provides physical traversal.
    for route_point in scenario.plan.route_enu_m:
        mission.update_navigation(route_point)
    for event in scenario.evidence_events:
        mission.collect(event.evidence, mission_state=event.mission_state)
    evaluator = InspectionEvaluator(
        scenario.truth_evaluation_only,
        BennettEnvironment(seed=29),
        match_radius_m=scenario.match_radius_m,
    )
    report = mission.finish(evaluator, timestamp_s=scenario.end_timestamp_s)
    json_path, csv_path = write_inspection_reports(
        report,
        json_path=args.output_dir / "inspection_report.json",
        csv_path=args.output_dir / "inspection_findings.csv",
    )
    print(json.dumps({
        "approved": True,
        "detections": len(report.findings),
        "matched_evaluation_only": report.matched_count_evaluation_only,
        "false_positives_evaluation_only": report.false_positive_count_evaluation_only,
        "missed_evaluation_only": len(report.missed_target_ids_evaluation_only),
        "mean_geotag_error_m_evaluation_only": report.mean_geotag_error_m_evaluation_only,
        "json": str(json_path),
        "csv": str(csv_path),
    }, sort_keys=True))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
