"""Fail-closed loader for the complete Phase 21 evidence bundle."""

from __future__ import annotations

import csv
from dataclasses import dataclass
import json
import math
from pathlib import Path
from typing import Any

from saarthi.experiments import Scenario, scenario_denial_intervals
from saarthi.reproducibility import hash_config, load_manifest, sha256_file


ALGORITHMS = ("C", "P", "B", "BS")
SCENARIOS = tuple(f"S{index}" for index in range(14))
MANDATORY_ARTIFACTS = (
    "manifest.json", "metrics.json", "telemetry.csv", "events.csv", "transitions.csv",
)
MANDATORY_METRICS = (
    "mission_success", "collision_count", "collision_rate",
    "safety_violation_count", "safety_violation_rate", "terminal_position_error",
    "terminal_safety_violation_count", "terminal_safety_violation_rate",
    "property_candidate_violation_count", "property_residual_violation_count",
    "estimator_position_RMSE", "covariance_at_landing", "path_length",
    "time_to_goal", "shield_intervention_count", "shield_intervention_rate",
    "recovery_time", "waypoint_success_rate", "maximum_estimator_error",
    "mean_estimator_error", "minimum_obstacle_distance", "control_effort",
    "FSM_transition_count", "FAILSAFE_count", "AVOID_count", "inference_latency",
    "shield_latency", "sim_FPS", "real_time_factor", "GPU_memory",
)
TELEMETRY_FIELDS = {
    "timestamp_s", "estimate_x_m", "estimate_y_m", "estimate_z_m",
    "evaluator_truth_x_m", "evaluator_truth_y_m", "evaluator_truth_z_m",
    "position_error_m", "covariance_trace_m2", "flow_quality", "gnss_available",
    "distance_to_goal_m", "obstacle_clearance_m", "shield_decision",
}


class EvidenceValidationError(ValueError):
    """Raised when final evidence is incomplete, inconsistent, or mislabeled."""


def _reject_constant(value: str) -> None:
    raise EvidenceValidationError(f"non-finite JSON number {value!r} is forbidden")


def _unique_object(pairs: list[tuple[str, Any]]) -> dict[str, Any]:
    result: dict[str, Any] = {}
    for key, value in pairs:
        if key in result:
            raise EvidenceValidationError(f"duplicate JSON key {key!r}")
        result[key] = value
    return result


def _read_json(path: Path) -> dict[str, Any]:
    try:
        with path.open("r", encoding="utf-8") as stream:
            value = json.load(
                stream,
                parse_constant=_reject_constant,
                object_pairs_hook=_unique_object,
            )
    except (OSError, UnicodeDecodeError, json.JSONDecodeError) as error:
        raise EvidenceValidationError(f"cannot read strict JSON {path}: {error}") from error
    if type(value) is not dict:
        raise EvidenceValidationError(f"JSON root must be an object: {path}")
    return value


def _require_hash(value: Any, field: str) -> str:
    if (
        type(value) is not str
        or len(value) != 64
        or any(character not in "0123456789abcdef" for character in value)
    ):
        raise EvidenceValidationError(f"{field} must be a lowercase SHA-256 digest")
    return value


def _verify_content_hash(payload: dict[str, Any], field: str, source: Path) -> None:
    recorded = _require_hash(payload.get(field), field)
    hashed = dict(payload)
    hashed.pop(field)
    if hash_config(hashed) != recorded:
        raise EvidenceValidationError(f"{source} has an invalid {field}")


def _finite_number(value: Any, field: str, *, nullable: bool = False) -> float | None:
    if nullable and value is None:
        return None
    if type(value) not in (int, float) or type(value) is bool or not math.isfinite(float(value)):
        raise EvidenceValidationError(f"{field} must be finite numeric data")
    return float(value)


@dataclass(frozen=True, slots=True)
class FinalEvidence:
    """Validated final evidence and paths to its immutable source artifacts."""

    matrix_directory: Path
    batch_manifest: dict[str, Any]
    rows: tuple[dict[str, Any], ...]
    run_directories: dict[tuple[str, str, int], Path]
    information_path: Path
    information: dict[str, Any]
    counterexample_directory: Path
    counterexample: dict[str, Any]
    professor_summary_path: Path
    professor_summary: dict[str, Any]
    inspection_report_path: Path
    inspection_report: dict[str, Any]
    input_hashes: dict[str, str]


def _load_matrix(matrix_directory: Path, repo_root: Path) -> tuple[
    dict[str, Any], tuple[dict[str, Any], ...], dict[tuple[str, str, int], Path]
]:
    batch_path = matrix_directory / "batch_manifest.json"
    batch = _read_json(batch_path)
    if batch.get("schema_version") != 3:
        raise EvidenceValidationError("final batch manifest requires schema_version 3")
    if batch.get("evidence_tier") != "final" or batch.get("git_dirty") is not False:
        raise EvidenceValidationError("final matrix must be explicitly final and clean")
    if batch.get("evaluation_contract_version") != 2:
        raise EvidenceValidationError("unsupported evaluation contract")
    if tuple(batch.get("algorithms", ())) != ALGORITHMS:
        raise EvidenceValidationError("final matrix algorithms are incomplete or reordered")
    scenario_records = batch.get("scenarios")
    if type(scenario_records) is not list:
        raise EvidenceValidationError("batch scenarios must be an array")
    try:
        scenarios = tuple(Scenario(**record) for record in scenario_records)
    except (TypeError, ValueError) as error:
        raise EvidenceValidationError(f"invalid scenario registry in batch: {error}") from error
    if tuple(item.scenario_id for item in scenarios) != SCENARIOS:
        raise EvidenceValidationError("final matrix must contain canonical S0 through S13")
    seeds_value = batch.get("seeds")
    if (
        type(seeds_value) is not list
        or len(seeds_value) < 30
        or any(type(seed) is not int or seed < 0 for seed in seeds_value)
        or len(set(seeds_value)) != len(seeds_value)
    ):
        raise EvidenceValidationError("final matrix requires at least 30 unique paired seeds")
    expected_keys = {
        (scenario, algorithm, seed)
        for scenario in SCENARIOS for algorithm in ALGORITHMS for seed in seeds_value
    }
    if batch.get("expected_trial_count") != len(expected_keys):
        raise EvidenceValidationError("batch expected_trial_count does not match its matrix")
    _verify_content_hash(batch, "manifest_sha256", batch_path)
    artifact_hashes = batch.get("artifact_hashes")
    if type(artifact_hashes) is not dict or not artifact_hashes:
        raise EvidenceValidationError("final batch artifact_hashes are missing")
    for relative, expected_hash in artifact_hashes.items():
        path = matrix_directory / relative
        if not path.is_file() or sha256_file(path) != expected_hash:
            raise EvidenceValidationError(f"final batch artifact hash mismatch: {relative}")
    source_paths = {
        "runner": repo_root / "src/saarthi/experiments/runner.py",
        "vector_core": repo_root / "src/saarthi/rl/vector_env.py",
        "environment_config": repo_root / "configs/rl/lightweight_env.yaml",
    }
    if type(batch.get("source_hashes")) is not dict:
        raise EvidenceValidationError("batch source_hashes are missing")
    for name, path in source_paths.items():
        if batch["source_hashes"].get(name) != sha256_file(path):
            raise EvidenceValidationError(f"batch source hash mismatch for {name}")

    rows: list[dict[str, Any]] = []
    run_directories: dict[tuple[str, str, int], Path] = {}
    for metrics_path in sorted(matrix_directory.glob("*/metrics.json")):
        directory = metrics_path.parent
        for artifact in MANDATORY_ARTIFACTS:
            path = directory / artifact
            if not path.is_file() or path.stat().st_size == 0:
                raise EvidenceValidationError(f"missing or empty trial artifact: {path}")
        metrics = _read_json(metrics_path)
        if metrics.get("schema_version") != 2 or metrics.get("evaluation_contract_version") != 2:
            raise EvidenceValidationError(f"outdated trial metrics: {metrics_path}")
        algorithm, scenario, seed = metrics.get("algorithm"), metrics.get("scenario"), metrics.get("seed")
        key = (scenario, algorithm, seed)
        if key not in expected_keys or key in run_directories:
            raise EvidenceValidationError(f"unexpected or duplicate trial key {key!r}")
        for metric in MANDATORY_METRICS:
            if metric not in metrics:
                raise EvidenceValidationError(f"missing metric {metric}: {metrics_path}")
            _finite_number(
                metrics[metric], metric,
                nullable=metric in {"recovery_time", "GPU_memory"},
            )
        if metrics.get("safety_violation_definition") != "P1-P8 residual property violation step":
            raise EvidenceValidationError(f"safety metric definition mismatch: {metrics_path}")
        dwell_times = metrics.get("state_dwell_times")
        if type(dwell_times) is not dict or not dwell_times:
            raise EvidenceValidationError(f"missing state dwell times: {metrics_path}")
        for state, duration_s in dwell_times.items():
            if type(state) is not str or not state:
                raise EvidenceValidationError(f"invalid dwell state: {metrics_path}")
            _finite_number(duration_s, f"state_dwell_times.{state}")
        if metrics.get("time_to_goal_censored") not in {0, 1}:
            raise EvidenceValidationError(f"invalid time-to-goal censor flag: {metrics_path}")
        manifest = load_manifest(directory / "manifest.json")
        if (
            (manifest.scenario, manifest.algorithm, manifest.seed) != key
            or manifest.run_id != directory.name
            or manifest.git_commit != batch.get("git_commit")
            or manifest.git_dirty
            or manifest.world != "Phase8LightweightEvaluationCore"
            or manifest.success != bool(metrics["mission_success"])
        ):
            raise EvidenceValidationError(f"trial manifest/metrics mismatch: {directory}")
        scenario_record = scenarios[SCENARIOS.index(scenario)]
        expected_denial = scenario_denial_intervals(scenario_record, episode_length_s=20.0)
        actual_denial = tuple((item.start_s, item.end_s) for item in manifest.denial_schedule)
        if actual_denial != expected_denial:
            raise EvidenceValidationError(f"trial denial schedule mismatch: {directory}")
        with (directory / "telemetry.csv").open("r", encoding="utf-8", newline="") as stream:
            reader = csv.DictReader(stream)
            if reader.fieldnames is None or not TELEMETRY_FIELDS.issubset(reader.fieldnames):
                raise EvidenceValidationError(f"telemetry schema mismatch: {directory}")
            if next(reader, None) is None:
                raise EvidenceValidationError(f"empty telemetry: {directory}")
        rows.append(metrics)
        run_directories[key] = directory
    if set(run_directories) != expected_keys:
        missing = len(expected_keys - set(run_directories))
        extra = len(set(run_directories) - expected_keys)
        raise EvidenceValidationError(f"final trial matrix is incomplete: missing={missing}, extra={extra}")
    return batch, tuple(rows), run_directories


def _load_information(path: Path, repo_root: Path) -> dict[str, Any]:
    payload = _read_json(path)
    if (
        payload.get("schema_version") != 3
        or payload.get("evidence_tier") != "final"
        or payload.get("git_dirty") is not False
    ):
        raise EvidenceValidationError("information evidence must be schema 3 final clean data")
    _verify_content_hash(payload, "manifest_sha256", path)
    seeds = payload.get("seeds")
    if type(seeds) is not list or len(seeds) < 30 or len(set(seeds)) != len(seeds):
        raise EvidenceValidationError("information evidence requires 30 unique paired seeds")
    if tuple(payload.get("selected_algorithms", ())) != ALGORITHMS:
        raise EvidenceValidationError("information evidence requires C/P/B/BS")
    controls, algorithms = payload.get("controls"), payload.get("algorithms")
    if type(controls) is not list or type(algorithms) is not list:
        raise EvidenceValidationError("information rows are missing")
    control_keys = {(row.get("strategy"), row.get("seed")) for row in controls}
    algorithm_keys = {(row.get("algorithm"), row.get("seed")) for row in algorithms}
    if control_keys != {(strategy, seed) for strategy in ("DIRECT", "DETOUR") for seed in seeds}:
        raise EvidenceValidationError("information control trials are incomplete")
    if algorithm_keys != {(algorithm, seed) for algorithm in ALGORITHMS for seed in seeds}:
        raise EvidenceValidationError("information algorithm trials are incomplete")
    if (
        payload.get("expected_control_trials") != len(seeds) * 2
        or payload.get("expected_algorithm_trials") != len(seeds) * len(ALGORITHMS)
    ):
        raise EvidenceValidationError("information expected trial counts are inconsistent")
    checkpoint_hashes = payload.get("checkpoint_hashes")
    if type(checkpoint_hashes) is not dict or checkpoint_hashes.get("C") is not None:
        raise EvidenceValidationError("information checkpoint provenance is invalid")
    for algorithm in ("P", "B", "BS"):
        _require_hash(checkpoint_hashes.get(algorithm), f"checkpoint_hashes.{algorithm}")
    if checkpoint_hashes["B"] != checkpoint_hashes["BS"]:
        raise EvidenceValidationError("B and BS must use the same belief checkpoint")
    required_fields = {
        "seed", "route_choice", "path_length_m", "path_length_penalty_m",
        "elapsed_s", "time_in_high_texture_s", "mean_flow_quality",
        "covariance_before_m2", "covariance_after_m2", "covariance_drop_m2",
        "terminal_error_m", "mission_success",
    }
    for row in (*controls, *algorithms):
        missing = required_fields - set(row)
        if missing:
            raise EvidenceValidationError(f"information row missing fields: {sorted(missing)}")
        for field in required_fields - {"seed", "route_choice", "mission_success"}:
            _finite_number(row[field], field)
    source_hashes = payload.get("source_hashes")
    expected_sources = {
        "information_runner": repo_root / "src/saarthi/experiments/information.py",
        "launch_script": repo_root / "scripts/run_information_experiment.py",
    }
    if type(source_hashes) is not dict or any(
        source_hashes.get(name) != sha256_file(source)
        for name, source in expected_sources.items()
    ):
        raise EvidenceValidationError("information runner source hash mismatch")
    return payload


def _load_counterexample(directory: Path) -> dict[str, Any]:
    unshielded = _read_json(directory / "counterexample_unshielded_summary.json")
    shielded = _read_json(directory / "counterexample_shielded_summary.json")
    paired_fields = ("seed", "scenario_hash", "exogenous_trace_hash", "policy_trace_hash")
    if any(unshielded.get(field) != shielded.get(field) for field in paired_fields):
        raise EvidenceValidationError("counterexample variants are not matched")
    if (
        unshielded.get("outcome") != "MODELED_COLLISION"
        or shielded.get("outcome") != "MODELED_VIOLATION_PREVENTED"
        or unshielded.get("collision_steps", 0) <= 0
        or shielded.get("collision_steps") != 0
    ):
        raise EvidenceValidationError("counterexample does not demonstrate its bounded claim")
    for name in ("counterexample_unshielded_telemetry.csv", "counterexample_shielded_telemetry.csv"):
        if not (directory / name).is_file():
            raise EvidenceValidationError(f"missing counterexample trace {name}")
    return {"unshielded": unshielded, "shielded": shielded}


def load_final_evidence(
    *,
    matrix_directory: str | Path,
    information_path: str | Path,
    counterexample_directory: str | Path,
    professor_summary_path: str | Path,
    inspection_report_path: str | Path,
    repo_root: str | Path,
) -> FinalEvidence:
    """Load a complete S0-S16 evidence bundle or fail without partial output."""

    root = Path(repo_root).resolve()
    matrix = Path(matrix_directory).resolve()
    information_source = Path(information_path).resolve()
    counterexample_source = Path(counterexample_directory).resolve()
    professor_source = Path(professor_summary_path).resolve()
    inspection_source = Path(inspection_report_path).resolve()
    batch, rows, run_directories = _load_matrix(matrix, root)
    information = _load_information(information_source, root)
    if information.get("git_commit") != batch.get("git_commit"):
        raise EvidenceValidationError("matrix and information evidence use different commits")
    counterexample = _load_counterexample(counterexample_source)
    professor = _read_json(professor_source)
    professor_manifest_path = professor_source.parent / "manifest.json"
    professor_manifest = _read_json(professor_manifest_path)
    if (
        professor.get("integration_level") != "FULL_MISSION_ACCEPTANCE"
        or professor.get("mission_success") is not True
        or professor.get("single_drone") is not True
        or not all(professor.get("acceptance", {}).values())
    ):
        raise EvidenceValidationError("professor S16 summary is not a full passing acceptance")
    if professor_manifest.get("success") is not True:
        raise EvidenceValidationError("professor S16 provenance manifest is not successful")
    professor["_provenance_manifest"] = professor_manifest
    inspection = _read_json(inspection_source)
    if inspection.get("route", {}).get("complete") is not True:
        raise EvidenceValidationError("S15 inspection route is incomplete")
    input_hashes = {
        "batch_manifest": sha256_file(matrix / "batch_manifest.json"),
        "information": sha256_file(information_source),
        "counterexample_unshielded": sha256_file(counterexample_source / "counterexample_unshielded_summary.json"),
        "counterexample_shielded": sha256_file(counterexample_source / "counterexample_shielded_summary.json"),
        "professor_summary": sha256_file(professor_source),
        "professor_manifest": sha256_file(professor_manifest_path),
        "inspection_report": sha256_file(inspection_source),
    }
    return FinalEvidence(
        matrix, batch, rows, run_directories, information_source, information,
        counterexample_source, counterexample, professor_source, professor,
        inspection_source, inspection, input_hashes,
    )
