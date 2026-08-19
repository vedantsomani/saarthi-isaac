from __future__ import annotations

import csv
import json

import pytest

from saarthi.shield.counterexample import run_counterexample


EXPECTED_NAMES = {
    "counterexample_unshielded_telemetry.csv",
    "counterexample_unshielded_events.csv",
    "counterexample_unshielded_summary.json",
    "counterexample_shielded_telemetry.csv",
    "counterexample_shielded_events.csv",
    "counterexample_shielded_summary.json",
}


def test_counterexample_is_matched_and_prevents_modeled_violation(tmp_path) -> None:
    artifacts = run_counterexample(tmp_path)

    assert {path.name for path in tmp_path.iterdir()} == EXPECTED_NAMES
    for field in (
        "seed",
        "scenario_hash",
        "exogenous_trace_hash",
        "policy_trace_hash",
        "shield_config_hash",
        "policy_source",
        "steps",
        "dt_s",
    ):
        assert artifacts.unshielded[field] == artifacts.shielded[field]
    assert artifacts.unshielded["collision_steps"] > 0
    assert artifacts.unshielded["executed_violation_steps"] > 0
    assert artifacts.unshielded["outcome"] == "MODELED_COLLISION"
    assert artifacts.shielded["collision_steps"] == 0
    assert artifacts.shielded["executed_violation_steps"] == 0
    assert artifacts.shielded["interventions"] > 0
    assert artifacts.shielded["outcome"] == "MODELED_VIOLATION_PREVENTED"


def test_counterexample_artifact_schemas_and_rows(tmp_path) -> None:
    artifacts = run_counterexample(tmp_path)

    unshielded_rows = list(
        csv.DictReader(artifacts.unshielded_telemetry.open(encoding="utf-8"))
    )
    shielded_rows = list(
        csv.DictReader(artifacts.shielded_telemetry.open(encoding="utf-8"))
    )
    shielded_events = list(
        csv.DictReader(artifacts.shielded_events.open(encoding="utf-8"))
    )
    assert len(unshielded_rows) == len(shielded_rows) == 21
    assert {row["gnss_state"] for row in unshielded_rows + shielded_rows} == {"DENIED"}
    assert unshielded_rows[0]["timestamp_s"] == "0.0"
    assert unshielded_rows[0]["x_m"] == "0.0"
    assert float(unshielded_rows[-1]["timestamp_s"]) == 2.0
    assert float(unshielded_rows[-1]["x_m"]) == pytest.approx(2.0)
    assert unshielded_rows[-1]["decision"] == "TERMINAL"
    assert shielded_rows[-1]["decision"] == "TERMINAL"
    shared_columns = (
        "timestamp_s",
        "candidate_vx_mps",
        "candidate_vy_mps",
        "candidate_vz_mps",
        "candidate_mode",
        "gnss_state",
        "flow_quality",
        "covariance_trace_m2",
    )
    for unshielded_row, shielded_row in zip(
        unshielded_rows[:-1], shielded_rows[:-1], strict=True
    ):
        assert all(
            unshielded_row[column] == shielded_row[column]
            for column in shared_columns
        )
    assert any(row["collision"] == "True" for row in unshielded_rows)
    assert sum(row["collision"] == "True" for row in unshielded_rows) == 4
    assert all(row["collision"] == "False" for row in shielded_rows)
    assert shielded_events
    assert len(shielded_events) == 20
    assert {row["event"] for row in shielded_events} == {"SHIELD_INTERVENTION"}
    assert "P6_COLLISION_HORIZON" in shielded_events[0]["property"]

    summary = json.loads(artifacts.shielded_summary.read_text(encoding="utf-8"))
    assert summary["model_scope"].endswith("not PhysX evidence")
    assert summary["shield_metrics"]["residual_violation_count"] == 0


def test_counterexample_semantics_repeat_across_runs(tmp_path) -> None:
    first = run_counterexample(tmp_path / "first")
    second = run_counterexample(tmp_path / "second")

    nondeterministic_metrics = {"mean_latency_us", "max_latency_us"}
    for first_summary, second_summary in (
        (first.unshielded, second.unshielded),
        (first.shielded, second.shielded),
    ):
        first_copy = dict(first_summary)
        second_copy = dict(second_summary)
        first_metrics = first_copy.pop("shield_metrics", None)
        second_metrics = second_copy.pop("shield_metrics", None)
        assert first_copy == second_copy
        if first_metrics is not None and second_metrics is not None:
            assert {
                key: value
                for key, value in first_metrics.items()
                if key not in nondeterministic_metrics
            } == {
                key: value
                for key, value in second_metrics.items()
                if key not in nondeterministic_metrics
            }
