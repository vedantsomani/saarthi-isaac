from dataclasses import replace
import inspect
import json
from pathlib import Path

import pytest

from saarthi.autonomy.fsm import FlightState
from saarthi.geospatial import BennettEnvironment
from saarthi.inspection import (
    AnomalyKind,
    InspectionArea,
    InspectionEvaluator,
    InspectionMission,
    InspectionPlan,
    SensorEvidence,
    SensorSource,
    ThresholdAnomalyDetector,
    check_inspection_readiness,
    load_inspection_scenario,
    report_payload,
    write_inspection_reports,
)
from saarthi.inspection.detector import AnomalyDetector
from saarthi.weather import load_configured_weather


ROOT = Path(__file__).resolve().parents[1]
CONFIG = ROOT / "configs" / "inspection" / "bennett_demo.yaml"
WEATHER = ROOT / "configs" / "weather" / "default.yaml"


def loaded():
    scenario = load_inspection_scenario(CONFIG)
    weather = load_configured_weather(WEATHER).sample(scenario.weather_sample_time_s)
    readiness = check_inspection_readiness(
        scenario.plan,
        weather,
        battery_soc=scenario.battery_soc,
        estimator_ready=scenario.estimator_ready,
        fallback_localization_available=scenario.fallback_localization_available,
        minimum_battery_soc=scenario.minimum_battery_soc,
    )
    return scenario, weather, readiness


def completed_report():
    scenario, _, readiness = loaded()
    mission = InspectionMission(
        scenario.plan, ThresholdAnomalyDetector(scenario.detector_thresholds)
    )
    mission.start(readiness, timestamp_s=scenario.start_timestamp_s)
    for route_point in scenario.plan.route_enu_m:
        mission.update_navigation(route_point)
    for event in scenario.evidence_events:
        mission.collect(event.evidence, mission_state=event.mission_state)
    evaluator = InspectionEvaluator(
        scenario.truth_evaluation_only,
        BennettEnvironment(seed=29),
        match_radius_m=scenario.match_radius_m,
    )
    return mission.finish(evaluator, timestamp_s=scenario.end_timestamp_s)


def test_strict_scenario_loads_selected_area_route_truth_and_evidence():
    scenario, _, _ = loaded()
    assert scenario.plan.mission_id == "BENNETT_INFRASTRUCTURE_ASSESSMENT_V1"
    assert len(scenario.plan.route_enu_m) == 5
    assert len(scenario.truth_evaluation_only) == 3
    assert len(scenario.evidence_events) == 5
    assert all(scenario.plan.area.contains(point) for point in scenario.plan.route_enu_m)


def test_full_scale_route_tolerance_is_explicit_and_default_is_preserved():
    scenario, _, _ = loaded()
    detector = ThresholdAnomalyDetector(scenario.detector_thresholds)
    default = InspectionMission(scenario.plan, detector)
    presentation = InspectionMission(
        scenario.plan,
        detector,
        route_tolerance_m=1.0,
    )
    assert default.navigation.waypoints[0].tolerance == 0.5
    assert presentation.navigation.waypoints[0].tolerance == 1.0
    with pytest.raises(ValueError, match="positive"):
        InspectionMission(scenario.plan, detector, route_tolerance_m=0.0)


def test_readiness_checks_weather_battery_estimator_and_localization_fallback():
    scenario, weather, readiness = loaded()
    assert readiness.approved and not readiness.reasons
    rejected = check_inspection_readiness(
        scenario.plan,
        replace(weather, wind_speed_mps=7.0, gust_mps=9.0, visibility_m=1000.0),
        battery_soc=0.2,
        estimator_ready=False,
        fallback_localization_available=False,
        minimum_battery_soc=0.3,
    )
    assert not rejected.approved
    assert set(rejected.reasons) == {
        "BATTERY_BELOW_MINIMUM", "ESTIMATOR_NOT_READY",
        "NO_GNSS_DENIAL_LOCALIZATION_FALLBACK", "WIND_LIMIT_EXCEEDED",
        "GUST_LIMIT_EXCEEDED", "VISIBILITY_BELOW_MINIMUM",
    }


def test_detector_interface_has_no_ground_truth_input_and_gates_score_and_state():
    assert tuple(inspect.signature(AnomalyDetector.detect).parameters) == (
        "self", "evidence", "mission_state"
    )
    scenario, _, _ = loaded()
    detector = ThresholdAnomalyDetector(scenario.detector_thresholds)
    high = scenario.evidence_events[0].evidence
    assert detector.detect(high, FlightState.NAVIGATE) is not None
    assert detector.detect(high, FlightState.HOVER) is None
    low = scenario.evidence_events[3].evidence
    assert detector.detect(low, FlightState.NAVIGATE) is None


def test_completed_trial_records_matched_findings_and_an_honest_false_positive():
    report = completed_report()
    assert report.route_point_count == 5
    assert len(report.reached_route_point_ids) == 5
    assert len(report.findings) == 4
    assert report.matched_count_evaluation_only == 3
    assert report.false_positive_count_evaluation_only == 1
    assert report.missed_target_ids_evaluation_only == ()
    assert report.precision_evaluation_only == pytest.approx(0.75)
    assert report.recall_evaluation_only == pytest.approx(1.0)
    assert report.mean_geotag_error_m_evaluation_only == pytest.approx(
        (2 * (0.3**2 + 0.2**2) ** 0.5) / 3
    )
    assert {finding.mission_state for finding in report.findings} == {
        FlightState.NAVIGATE, FlightState.AVOID_OBSTACLE
    }


def test_findings_are_wgs84_geotagged_and_truth_is_explicitly_evaluator_only():
    report = completed_report()
    matched = report.findings[0]
    assert matched.target_id == "HOTSPOT_01"
    assert matched.geotag_error_m == pytest.approx((0.3**2 + 0.2**2) ** 0.5)
    assert 28.44 < matched.estimated_geotag_wgs84.latitude_deg < 28.46
    assert 77.57 < matched.estimated_geotag_wgs84.longitude_deg < 77.60
    false_positive = report.findings[-1]
    assert not false_positive.matched
    assert false_positive.ground_truth_position_enu_m_evaluation_only is None
    assert false_positive.geotag_error_m is None


def test_json_and_csv_reports_contain_required_evidence_fields(tmp_path):
    report = completed_report()
    json_path, csv_path = write_inspection_reports(
        report,
        json_path=tmp_path / "report.json",
        csv_path=tmp_path / "findings.csv",
    )
    payload = json.loads(json_path.read_text(encoding="utf-8"))
    assert payload == report_payload(report)
    required = {
        "finding_id", "timestamp_s", "estimated_position_enu_m",
        "ground_truth_position_enu_m_evaluation_only", "confidence",
        "sensor_source", "evidence_id", "mission_state",
    }
    assert required <= set(payload["findings"][0])
    lines = csv_path.read_text(encoding="utf-8").splitlines()
    assert len(lines) == 5 and "matched_evaluation_only" in lines[0]


def test_mission_rejects_unapproved_start_duplicate_and_noncausal_evidence():
    scenario, weather, readiness = loaded()
    mission = InspectionMission(
        scenario.plan, ThresholdAnomalyDetector(scenario.detector_thresholds)
    )
    denied = check_inspection_readiness(
        scenario.plan,
        weather,
        battery_soc=0.0,
        estimator_ready=True,
        fallback_localization_available=True,
    )
    with pytest.raises(ValueError, match="approved"):
        mission.start(denied, timestamp_s=0.0)
    mission.start(readiness, timestamp_s=0.0)
    first = scenario.evidence_events[0]
    mission.collect(first.evidence, mission_state=first.mission_state)
    with pytest.raises(ValueError, match="unique"):
        mission.collect(first.evidence, mission_state=first.mission_state)
    earlier = replace(
        scenario.evidence_events[1].evidence,
        evidence_id="EV_EARLIER",
        timestamp_s=7.0,
    )
    with pytest.raises(ValueError, match="causal"):
        mission.collect(earlier, mission_state=FlightState.NAVIGATE)


def test_report_cannot_finish_before_route_completion():
    scenario, _, readiness = loaded()
    mission = InspectionMission(
        scenario.plan, ThresholdAnomalyDetector(scenario.detector_thresholds)
    )
    mission.start(readiness, timestamp_s=0.0)
    evaluator = InspectionEvaluator(
        scenario.truth_evaluation_only, BennettEnvironment(), match_radius_m=1.0
    )
    with pytest.raises(RuntimeError, match="route is incomplete"):
        mission.finish(evaluator, timestamp_s=35.0)


def test_plan_rejects_route_outside_selected_area():
    area = InspectionArea(
        "AREA", -1, 1, -1, 1, 0, 3, 4, 6, 0, 1000
    )
    with pytest.raises(ValueError, match="inside"):
        InspectionPlan("MISSION", area, ((2.0, 0.0, 1.0),))


@pytest.mark.parametrize("mutation", ["duplicate", "unknown"])
def test_config_rejects_duplicate_and_unknown_keys(tmp_path, mutation):
    text = CONFIG.read_text(encoding="utf-8")
    if mutation == "duplicate":
        text = "mission_id: DUPLICATE\n" + text
        match = "duplicate"
    else:
        text += "unknown_field: 1\n"
        match = "schema mismatch"
    path = tmp_path / "bad.yaml"
    path.write_text(text, encoding="utf-8")
    with pytest.raises(ValueError, match=match):
        load_inspection_scenario(path)


def test_evidence_constructor_rejects_nonfinite_or_out_of_range_score():
    with pytest.raises(ValueError):
        SensorEvidence(
            "EV", 0.0, SensorSource.RGB, (0.0, 0.0, 1.0),
            (0.0, 0.0, 0.0), AnomalyKind.DAMAGED_PANEL_MARKER, 1.1,
        )
