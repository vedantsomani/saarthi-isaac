from __future__ import annotations

import csv
import json
from pathlib import Path

import pytest

from saarthi.evaluation import (
    EvidenceValidationError,
    FIGURE_FILENAMES,
    SCENARIOS,
    TABLE_FILENAMES,
    FinalEvidence,
    generate_publication_outputs,
    load_final_evidence,
)
from saarthi.experiments import scenario_registry
from saarthi.reproducibility import hash_config, sha256_file


ROOT = Path(__file__).resolve().parents[2]


TELEMETRY_FIELDS = (
    "timestamp_s", "estimate_x_m", "estimate_y_m", "estimate_z_m",
    "evaluator_truth_x_m", "evaluator_truth_y_m", "evaluator_truth_z_m",
    "position_error_m", "covariance_trace_m2", "flow_quality", "gnss_available",
    "action_x", "action_y", "action_z", "distance_to_goal_m",
    "obstacle_clearance_m", "planner_reason", "shield_decision",
)


def _write_telemetry(path: Path, *, algorithm: str, scenario: str) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", encoding="utf-8", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=TELEMETRY_FIELDS)
        writer.writeheader()
        for index in range(4):
            writer.writerow({
                "timestamp_s": index * 0.5,
                "estimate_x_m": index * 0.10 + (0.01 if algorithm == "B" else 0.02),
                "estimate_y_m": index * 0.05,
                "estimate_z_m": 0.8,
                "evaluator_truth_x_m": index * 0.10,
                "evaluator_truth_y_m": index * 0.05,
                "evaluator_truth_z_m": 0.8,
                "position_error_m": 0.02,
                "covariance_trace_m2": 0.2 + index * 0.03,
                "flow_quality": 0.8,
                "gnss_available": int(not (scenario == "S13" and index in {1, 2})),
                "action_x": 0.1,
                "action_y": 0.0,
                "action_z": 0.0,
                "distance_to_goal_m": 1.0 - index * 0.1,
                "obstacle_clearance_m": 0.7,
                "planner_reason": "TEST",
                "shield_decision": "MODIFY" if algorithm == "BS" and index == 2 else "PASS",
            })


def _synthetic_evidence(tmp_path: Path) -> FinalEvidence:
    seed = 29
    rows = []
    run_directories = {}
    for scenario_index in range(14):
        scenario = f"S{scenario_index}"
        for algorithm_index, algorithm in enumerate(("C", "P", "B", "BS")):
            directory = tmp_path / "runs" / f"{scenario}_{algorithm}_seed{seed}"
            _write_telemetry(directory / "telemetry.csv", algorithm=algorithm, scenario=scenario)
            run_directories[(scenario, algorithm, seed)] = directory
            rows.append({
                "algorithm": algorithm,
                "scenario": scenario,
                "seed": seed,
                "mission_success": 0,
                "safety_violation": int((scenario_index + algorithm_index) % 4 == 0),
                "terminal_position_error": 1.0 + 0.1 * scenario_index - 0.05 * algorithm_index,
                "estimator_position_RMSE": 0.2 + 0.02 * scenario_index,
                "path_length": 2.0 + 0.1 * algorithm_index,
                "time_to_goal": 20.0,
                "recovery_period_observed": int(scenario == "S13" and algorithm == "C"),
                "shield_intervention_rate": 0.02 if algorithm == "BS" else 0.0,
                "sim_FPS": 300.0,
                "inference_latency": 12.0,
                "shield_latency": 30.0 if algorithm == "BS" else 0.0,
            })
    scenarios = []
    for item in scenario_registry()[:14]:
        scenarios.append({
            "scenario_id": item.scenario_id,
            "denial_duration_s": item.denial_duration_s,
            "surface": item.surface,
            "wind_profile": item.wind_profile,
        })
    information_rows = [{
        "algorithm": algorithm, "seed": seed,
        "route_choice": "HIGH_TEXTURE_DETOUR" if algorithm != "C" else "DIRECT_LOW_TEXTURE",
        "path_length_m": 3.0 if algorithm != "C" else 2.5,
        "covariance_after_m2": 0.2 if algorithm != "C" else 0.4,
        "terminal_error_m": 0.6,
        "time_in_high_texture_s": 8.0,
    } for algorithm in ("C", "P", "B", "BS")]
    controls = [{
        "strategy": strategy, "seed": seed,
        "route_choice": "DIRECT_LOW_TEXTURE" if strategy == "DIRECT" else "HIGH_TEXTURE_DETOUR",
        "path_length_m": 2.5 if strategy == "DIRECT" else 3.2,
        "covariance_after_m2": 0.4 if strategy == "DIRECT" else 0.18,
        "terminal_error_m": 0.5,
        "time_in_high_texture_s": 1.0 if strategy == "DIRECT" else 9.0,
    } for strategy in ("DIRECT", "DETOUR")]
    return FinalEvidence(
        matrix_directory=tmp_path / "runs",
        batch_manifest={
            "evaluation_contract_version": 2,
            "git_commit": "1" * 40,
            "seeds": [seed],
            "scenarios": scenarios,
        },
        rows=tuple(rows),
        run_directories=run_directories,
        information_path=tmp_path / "information.json",
        information={"controls": controls, "algorithms": information_rows},
        counterexample_directory=tmp_path / "counterexample",
        counterexample={
            "unshielded": {"collision_steps": 4},
            "shielded": {"collision_steps": 0},
        },
        professor_summary_path=tmp_path / "professor.json",
        professor_summary={
            "gpu": "test GPU",
            "peak_gpu_memory_mib": 1024.0,
            "peak_gpu_utilization_percent": 50.0,
            "wall_time_s": 30.0,
            "acceptance": {"mission_success": True},
            "_provenance_manifest": {"git_dirty": True},
        },
        inspection_report_path=tmp_path / "inspection.json",
        inspection_report={"metrics_evaluation_only": {"precision": 0.75}},
        input_hashes={"synthetic_shape_test": "0" * 64},
    )


def test_publication_generator_emits_all_real_source_links(tmp_path: Path):
    evidence = _synthetic_evidence(tmp_path)
    output = tmp_path / "publication"
    manifest = generate_publication_outputs(evidence, output, repo_root=ROOT)
    assert manifest["figure_count"] == len(FIGURE_FILENAMES) == 16
    assert manifest["table_count"] == len(TABLE_FILENAMES) == 7
    assert len(list((output / "figures").glob("*.svg"))) == 16
    assert len(list((output / "figures").glob("*.png"))) == 16
    assert len(list((output / "figure_data").glob("*.csv"))) == 16
    assert {path.name for path in (output / "tables").glob("*.csv")} == set(TABLE_FILENAMES)
    report = json.loads((output / "evaluation_report.json").read_text(encoding="utf-8"))
    assert report["status"] == "COMPLETE_FINAL_EVIDENCE"
    assert any("No evaluated algorithm" in row["limitation"] for row in report["limitations"])
    assert all(path.stat().st_size > 1000 for path in (output / "figures").glob("*.*"))
    with (output / "figure_data/07_shield_intervention_rate.csv").open(
        encoding="utf-8", newline="",
    ) as stream:
        assert [row["scenario"] for row in csv.DictReader(stream)] == list(SCENARIOS)


def test_publication_figures_are_byte_deterministic(tmp_path: Path):
    evidence = _synthetic_evidence(tmp_path)
    first = tmp_path / "publication_a"
    second = tmp_path / "publication_b"
    generate_publication_outputs(evidence, first, repo_root=ROOT)
    generate_publication_outputs(evidence, second, repo_root=ROOT)
    for suffix in ("svg", "png"):
        left = sorted((first / "figures").glob(f"*.{suffix}"))
        right = sorted((second / "figures").glob(f"*.{suffix}"))
        assert [path.read_bytes() for path in left] == [path.read_bytes() for path in right]


def test_final_loader_rejects_incomplete_matrix_before_plotting(tmp_path: Path):
    matrix = tmp_path / "matrix"
    matrix.mkdir()
    payload = {
        "schema_version": 3,
        "evidence_tier": "final",
        "git_dirty": False,
        "evaluation_contract_version": 2,
        "algorithms": ["C", "P", "B", "BS"],
        "scenarios": [item.__dict__ for item in ()],
        "seeds": list(range(30)),
        "expected_trial_count": 1680,
        "source_hashes": {
            "runner": sha256_file(ROOT / "src/saarthi/experiments/runner.py"),
            "vector_core": sha256_file(ROOT / "src/saarthi/rl/vector_env.py"),
            "environment_config": sha256_file(ROOT / "configs/rl/lightweight_env.yaml"),
        },
    }
    payload["manifest_sha256"] = hash_config(payload)
    (matrix / "batch_manifest.json").write_text(json.dumps(payload), encoding="utf-8")
    with pytest.raises(EvidenceValidationError, match="S0 through S13"):
        load_final_evidence(
            matrix_directory=matrix,
            information_path=tmp_path / "missing.json",
            counterexample_directory=tmp_path / "missing_counterexample",
            professor_summary_path=tmp_path / "missing_professor.json",
            inspection_report_path=tmp_path / "missing_inspection.json",
            repo_root=ROOT,
        )
