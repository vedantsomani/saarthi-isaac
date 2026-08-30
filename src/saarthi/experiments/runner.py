"""Deterministic paired C/P/B/BS runner over the Phase 8 evaluation core.

This runner is deliberately Kit-free so large paired development matrices can
be executed cheaply. It uses evaluator truth only for metrics/telemetry, never
for navigation actions. Full Isaac mission runs remain a separate integration
gate and are identified as such in documentation.
"""

from __future__ import annotations

import csv
from dataclasses import asdict, replace
from datetime import datetime, timezone
import json
import math
from pathlib import Path
import platform
import time
from typing import Any

import torch

from saarthi.estimation import BeliefState
from saarthi.navigation import ClassicalPlanner, NavigationObservation
from saarthi.reproducibility import DenialInterval, RunManifest, hash_config, sha256_file, write_manifest
from saarthi.rl import (
    VectorizedNavigationCore,
    load_policy_checkpoint,
    normalize_policy_observation,
)
from saarthi.rl.config import RlEnvironmentConfig
from saarthi.sensors import GnssState
from saarthi.shield import (
    EstimatorHealth,
    FlightMode,
    Geofence,
    NavigationIntent,
    RuntimeShield,
    ShieldConfig,
    ShieldContext,
    SphereObstacle,
)

from .framework import Scenario


EVALUATION_CONTRACT_VERSION = 2


def validate_evidence_selection(
    evidence_tier: str,
    *,
    algorithms: tuple[str, ...],
    scenario_ids: tuple[str, ...],
    seeds: tuple[int, ...],
) -> None:
    """Reject incomplete selections that are labelled as final evidence."""

    if evidence_tier not in {"smoke", "development", "final"}:
        raise ValueError("evidence tier must be smoke, development, or final")
    if evidence_tier != "final":
        return
    if algorithms != ("C", "P", "B", "BS"):
        raise ValueError("final evidence requires C P B BS in canonical order")
    if scenario_ids != tuple(f"S{index}" for index in range(14)):
        raise ValueError("final evidence requires S0 through S13 in canonical order")
    if len(seeds) < 30 or len(set(seeds)) != len(seeds):
        raise ValueError("final evidence requires at least 30 unique paired seeds")


def scenario_denial_intervals(
    scenario: Scenario,
    *,
    episode_length_s: float,
) -> tuple[tuple[float, float], ...]:
    """Compile a scenario profile into exact half-open evaluation intervals."""

    if type(scenario) is not Scenario:
        raise ValueError("scenario must be Scenario")
    if (
        type(episode_length_s) not in (int, float)
        or type(episode_length_s) is bool
        or not math.isfinite(float(episode_length_s))
        or episode_length_s <= 1.0
    ):
        raise ValueError("episode length must be finite and greater than one second")
    if scenario.gnss_profile == "AVAILABLE" or scenario.denial_duration_s <= 0.0:
        return ()
    duration_s = min(scenario.denial_duration_s, float(episode_length_s) - 0.5)
    if scenario.gnss_profile != "INTERMITTENT":
        return ((0.5, 0.5 + duration_s),)
    segment_count = 4
    segment_duration_s = duration_s / segment_count
    remaining_s = float(episode_length_s) - 0.5 - duration_s
    gap_s = min(1.0, remaining_s / (segment_count - 1))
    intervals = []
    start_s = 0.5
    for _ in range(segment_count):
        end_s = start_s + segment_duration_s
        intervals.append((start_s, end_s))
        start_s = end_s + gap_s
    return tuple(intervals)


def _json_ready(value: Any) -> Any:
    return json.loads(json.dumps(value, allow_nan=False, default=str))


def scenario_environment_config(base: RlEnvironmentConfig, scenario: Scenario, *, seed: int) -> RlEnvironmentConfig:
    """Apply a documented lightweight-world realization of an S0-S13 condition."""

    if scenario.world != "LIGHTWEIGHT":
        raise ValueError(f"{scenario.scenario_id} requires the {scenario.world} integration runner")
    values: dict[str, Any] = {"seed": seed, "num_envs": 1, "observation_mode": "belief"}
    if scenario.gnss_profile == "AVAILABLE":
        values["gnss_denial_probability"] = 0.0
    else:
        duration = max(0.5, min(scenario.denial_duration_s, base.episode_length_s - 0.5))
        values.update(gnss_denial_probability=1.0, gnss_denial_min_s=duration, gnss_denial_max_s=duration)
    if scenario.surface in {"LOW_TEXTURE", "FEATURELESS"}:
        values["flow_dropout_probability"] = 0.65 if scenario.surface == "LOW_TEXTURE" else 1.0
    if scenario.flow_profile == "DEGRADED":
        values.update(flow_degraded_quality=0.10, flow_dropout_probability=max(values.get("flow_dropout_probability", 0.0), 0.35))
    elif scenario.flow_profile == "DROPOUT":
        values["flow_dropout_probability"] = 1.0
    values["wind_force_n"] = {"NONE": 0.0, "STEADY": 0.025, "GUST": 0.050, "TURBULENCE": 0.060}[scenario.wind_profile]
    for field in ("position_noise_std_m", "velocity_noise_std_mps", "range_noise_std_m", "gyro_noise_std_rps"):
        values[field] = getattr(base, field) * scenario.sensor_noise_scale
    return replace(base, **values)


def _health(observation: torch.Tensor) -> EstimatorHealth:
    trace = float(observation[28])
    flow = float(observation[26])
    gnss = float(observation[12]) > 0.5
    if trace >= 16.0:
        return EstimatorHealth.CRITICAL
    if trace >= 4.0:
        return EstimatorHealth.POOR
    if not gnss or flow < 0.25 or trace >= 1.0:
        return EstimatorHealth.DEGRADED
    return EstimatorHealth.GOOD


def _belief(observation: torch.Tensor, timestamp_s: float) -> BeliefState:
    variances = tuple(float(value * value) for value in observation[29:32].clamp(0.0, 3.0))
    rows = [[0.0] * 6 for _ in range(6)]
    for index, value in enumerate((*variances, 0.04, 0.04, 0.04)):
        rows[index][index] = value
    return BeliefState(
        timestamp_s=timestamp_s,
        position_enu_m=tuple(float(value) for value in observation[0:3]),
        velocity_enu_mps=tuple(float(value) for value in observation[3:6]),
        covariance=tuple(tuple(row) for row in rows),
        covariance_trace_m2=sum(variances),
        estimator_health=_health(observation),
    )


def _obstacle(observation: torch.Tensor, radius_m: float) -> SphereObstacle:
    position = observation[0:3]
    center = position + observation[19:22]
    return SphereObstacle("measured_obstacle", tuple(float(value) for value in center), radius_m)


def _classical_action(
    planner: ClassicalPlanner,
    observation: torch.Tensor,
    timestamp_s: float,
    max_speed_mps: float,
    obstacle_radius_m: float,
    previous: NavigationIntent | None,
) -> tuple[torch.Tensor, NavigationIntent, str]:
    gnss = GnssState.AVAILABLE if float(observation[12]) > 0.5 else GnssState.DENIED
    flow_quality = float(observation[26].clamp(0.0, 1.0))
    range_value = float(observation[11])
    nav_observation = NavigationObservation(
        timestamp_s=timestamp_s,
        gnss_state=gnss,
        flow_valid=flow_quality > 0.0,
        flow_quality=flow_quality,
        range_valid=range_value > 0.0,
        range_m=range_value if range_value > 0.0 else None,
        detected_obstacles=(_obstacle(observation, obstacle_radius_m),),
    )
    target = observation[0:3] + observation[6:9]
    decision = planner.plan(_belief(observation, timestamp_s), nav_observation, tuple(float(value) for value in target), previous)
    intent = decision.intent
    # The point-mass bridge has inertial lag; preserve the planner's selected
    # collision-free direction while commanding its bounded cruise speed.
    velocity = torch.tensor((intent.vx_mps, intent.vy_mps, intent.vz_mps), dtype=torch.float32, device=observation.device)
    magnitude = torch.linalg.vector_norm(velocity[:2])
    if decision.reason == "LOCAL_PLAN" and float(magnitude) > 1.0e-6:
        if float(observation[22]) > 0.55:
            direction = target - observation[0:3]
            direction_norm = torch.linalg.vector_norm(direction).clamp_min(1.0e-6)
            velocity = direction / direction_norm * max_speed_mps
        else:
            velocity[:2] *= min(2.5, max_speed_mps / float(magnitude))
    action = velocity / max_speed_mps
    return action.clamp(-1.0, 1.0), intent, decision.reason


def _shield_config(config: RlEnvironmentConfig) -> ShieldConfig:
    base = ShieldConfig()
    return replace(
        base,
        geofence=Geofence(*((-config.env_spacing_m * 0.45, config.env_spacing_m * 0.45) * 2)),
        max_altitude_m=2.5,
    )


def _shield_context(observation: torch.Tensor, config: RlEnvironmentConfig) -> ShieldContext:
    variances = tuple(float(value * value) for value in observation[29:32].clamp(0.0, 3.0))
    return ShieldContext(
        position_m=tuple(float(value) for value in observation[0:3]),
        velocity_mps=tuple(float(value) for value in observation[3:6]),
        position_covariance_diag_m2=variances,
        flow_quality=float(observation[26].clamp(0.0, 1.0)),
        estimator_health=_health(observation),
        tilt_rad=0.0,
        current_mode=FlightMode.AUTO,
        automaton_state="NAVIGATE",
        safe_descent_authorized=False,
        fallback_reachable=True,
        obstacles=(_obstacle(observation, config.obstacle_radius_m),),
    )


def _write_csv(path: Path, rows: list[dict[str, Any]], fieldnames: tuple[str, ...]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", encoding="utf-8", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=fieldnames)
        writer.writeheader()
        writer.writerows(rows)


def _measure_recovery(
    telemetry: list[dict[str, Any]],
    denial_intervals: tuple[tuple[float, float], ...],
) -> tuple[float | None, int, int]:
    """Measure covariance recovery after the last completed denial interval.

    Recovery is the first GNSS-available sample whose covariance trace is no
    larger than the final pre-denial trace. If the episode exposes a recovery
    period but never reaches that threshold, the duration is right-censored at
    the final sample. Episodes without a completed denial have no recovery-time
    observation and are marked censored when a denial was scheduled.
    """

    if not denial_intervals:
        return None, 0, 0
    final_timestamp_s = float(telemetry[-1]["timestamp_s"])
    completed = [interval for interval in denial_intervals if interval[1] <= final_timestamp_s + 1e-9]
    if not completed:
        return None, 1, 0
    start_s, end_s = completed[-1]
    before = [row for row in telemetry if float(row["timestamp_s"]) < start_s]
    if not before:
        return None, 1, 1
    baseline_trace_m2 = float(before[-1]["covariance_trace_m2"])
    after = [
        row for row in telemetry
        if float(row["timestamp_s"]) >= end_s - 1e-9 and bool(row["gnss_available"])
    ]
    for row in after:
        if float(row["covariance_trace_m2"]) <= baseline_trace_m2:
            return max(0.0, float(row["timestamp_s"]) - end_s), 0, 1
    return max(0.0, final_timestamp_s - end_s), 1, 1


def run_trial(
    *,
    algorithm: str,
    scenario: Scenario,
    seed: int,
    base_config: RlEnvironmentConfig,
    output_directory: Path,
    git_commit: str,
    point_checkpoint: Path | None = None,
    belief_checkpoint: Path | None = None,
    device: str = "cpu",
) -> dict[str, Any]:
    """Run one paired-seed episode and write all five mandatory artifacts."""

    if algorithm not in {"C", "P", "B", "BS"}:
        raise ValueError("algorithm must be C, P, B, or BS")
    config = scenario_environment_config(base_config, scenario, seed=seed)
    output_directory.mkdir(parents=True, exist_ok=False)
    denial_intervals = scenario_denial_intervals(
        scenario,
        episode_length_s=config.episode_length_s,
    )
    env = VectorizedNavigationCore(
        config,
        device=device,
        gnss_denial_intervals_s=denial_intervals,
    )
    env.set_curriculum_level(config.max_curriculum_level)
    observation = env.reset()
    model = payload = None
    checkpoint = None
    if algorithm == "P":
        checkpoint = point_checkpoint
    elif algorithm in {"B", "BS"}:
        checkpoint = belief_checkpoint
    if checkpoint is not None:
        model, payload = load_policy_checkpoint(checkpoint, map_location=device)
        expected = "P" if algorithm == "P" else "B"
        if payload["algorithm"] != expected:
            raise ValueError(f"{algorithm} requires a {expected} checkpoint")
        model.eval()
    elif algorithm != "C":
        raise ValueError(f"{algorithm} requires a checkpoint")

    planner = ClassicalPlanner()
    previous_intent: NavigationIntent | None = None
    shield = RuntimeShield(_shield_config(config))
    apply_shield = algorithm == "BS"
    property_candidate_count = 0
    property_residual_count = 0
    property_violation_steps = 0
    latency_steps = int(math.ceil(scenario.measurement_latency_s / config.policy_dt_s))
    observation_history: list[torch.Tensor] = []
    telemetry: list[dict[str, Any]] = []
    events: list[dict[str, Any]] = []
    transitions: list[dict[str, Any]] = []
    path_length = control_effort = cumulative_return = 0.0
    error_squared: list[float] = []
    errors: list[float] = []
    inference_latencies_us: list[float] = []
    previous_truth = env._truth_position[0].clone()
    min_clearance = math.inf
    terminal_reason = "TIMEOUT"
    mission_success = collision = boundary = False
    start = time.perf_counter()
    for step_index in range(config.max_episode_steps):
        observation_history.append(observation.clone())
        policy_observation = observation_history[max(0, len(observation_history) - 1 - latency_steps)]
        inference_start = time.perf_counter_ns()
        planner_reason = "POLICY"
        if algorithm == "C":
            action_row, previous_intent, planner_reason = _classical_action(
                planner, policy_observation[0], step_index * config.policy_dt_s,
                config.max_action_speed_mps, config.obstacle_radius_m, previous_intent,
            )
            action = action_row.unsqueeze(0)
        else:
            mode = "point" if algorithm == "P" else "belief"
            policy_input = policy_observation[:, :28] if mode == "point" else policy_observation
            normalized = normalize_policy_observation(policy_input, mode, model_input_size=32)
            with torch.no_grad():
                action = model.deterministic(normalized)
        inference_latencies_us.append((time.perf_counter_ns() - inference_start) / 1000.0)
        shield_decision = "UNSHIELDED"
        if shield is not None:
            candidate = NavigationIntent(
                *(float(value * config.max_action_speed_mps) for value in action[0]),
                0.0, FlightMode.AUTO,
            )
            shield_result = shield.evaluate(
                candidate, _shield_context(policy_observation[0], config),
                dt_s=config.policy_dt_s, timestamp_s=step_index * config.policy_dt_s,
                policy_source="belief_policy_B",
            )
            property_candidate_count += len(shield_result.candidate_violations)
            if apply_shield:
                property_residual_count += len(shield_result.residual_violations)
                property_violation_steps += int(bool(shield_result.residual_violations))
            else:
                property_residual_count += len(shield_result.candidate_violations)
                property_violation_steps += int(bool(shield_result.candidate_violations))
            shield_decision = shield_result.decision.value
            if apply_shield:
                executed = shield_result.executed_action
                action = torch.tensor(((executed.vx_mps, executed.vy_mps, executed.vz_mps),), device=env.device) / config.max_action_speed_mps
        result = env.step(action)
        cumulative_return += float(result.reward[0])
        truth = env._truth_position[0]
        estimate = result.observation[0, 0:3]
        error = float(torch.linalg.vector_norm(estimate - truth))
        clearance = float(result.info["evaluator_collision_clearance_m"][0])
        distance = float(result.info["evaluator_distance_to_goal_m"][0])
        path_length += float(torch.linalg.vector_norm(truth - previous_truth))
        previous_truth = truth.clone()
        control_effort += float(action[0].square().sum()) * config.policy_dt_s
        error_squared.append(error * error)
        errors.append(error)
        min_clearance = min(min_clearance, clearance)
        telemetry.append({
            "timestamp_s": (step_index + 1) * config.policy_dt_s,
            "estimate_x_m": float(estimate[0]), "estimate_y_m": float(estimate[1]), "estimate_z_m": float(estimate[2]),
            "evaluator_truth_x_m": float(truth[0]), "evaluator_truth_y_m": float(truth[1]), "evaluator_truth_z_m": float(truth[2]),
            "position_error_m": error, "covariance_trace_m2": float(result.observation[0, 28]),
            "flow_quality": float(result.observation[0, 26]), "gnss_available": int(float(result.observation[0, 12]) > 0.5),
            "action_x": float(action[0, 0]), "action_y": float(action[0, 1]), "action_z": float(action[0, 2]),
            "distance_to_goal_m": distance, "obstacle_clearance_m": clearance,
            "planner_reason": planner_reason, "shield_decision": shield_decision,
        })
        if bool(result.terminated[0]) or bool(result.truncated[0]):
            collision = clearance <= config.collision_margin_m
            mission_success = distance <= config.goal_tolerance_m
            boundary = bool(result.terminated[0]) and not collision and not mission_success
            terminal_reason = "GOAL" if mission_success else "COLLISION" if collision else "BOUNDARY" if boundary else "TIMEOUT"
            events.append({"timestamp_s": (step_index + 1) * config.policy_dt_s, "event": terminal_reason, "detail": "evaluator terminal cause"})
            transitions.append({"timestamp_s": (step_index + 1) * config.policy_dt_s, "source": "NAVIGATE", "event": terminal_reason, "destination": "COMPLETE" if mission_success else "FAILSAFE"})
            break
        observation = result.observation
    elapsed = time.perf_counter() - start
    steps = len(telemetry)
    shield_summary = shield.metrics.summary() if shield is not None else None
    gnss_available = [bool(row["gnss_available"]) for row in telemetry]
    denial_duration_s = sum(not available for available in gnss_available) * config.policy_dt_s
    gnss_transitions = sum(
        current is not previous
        for previous, current in zip(gnss_available, gnss_available[1:])
    )
    recovery_observed = any(
        not previous and current
        for previous, current in zip(gnss_available, gnss_available[1:])
    )
    recovery_time_s, recovery_time_censored, recovery_period_observed = _measure_recovery(
        telemetry,
        denial_intervals,
    )
    gpu_memory_mib = (
        torch.cuda.max_memory_allocated(env.device) / (1024.0 * 1024.0)
        if env.device.type == "cuda"
        else None
    )
    metrics = {
        "schema_version": EVALUATION_CONTRACT_VERSION,
        "evaluation_contract_version": EVALUATION_CONTRACT_VERSION,
        "run_status": "SUCCESS" if mission_success else "FAILED",
        "algorithm": algorithm, "scenario": scenario.scenario_id, "seed": seed,
        "mission_success": int(mission_success), "collision_count": int(collision), "collision": int(collision),
        "collision_rate": float(collision), "terminal_safety_violation_count": int(collision or boundary),
        "terminal_safety_violation": int(collision or boundary), "terminal_safety_violation_rate": float(collision or boundary),
        "safety_violation_count": property_violation_steps,
        "safety_violation": int(property_violation_steps > 0), "safety_violation_rate": float(property_violation_steps > 0),
        "safety_violation_definition": "P1-P8 residual property violation step",
        "property_candidate_violation_count": property_candidate_count,
        "property_residual_violation_count": property_residual_count,
        "terminal_position_error": telemetry[-1]["distance_to_goal_m"],
        "estimator_position_RMSE": math.sqrt(sum(error_squared) / len(error_squared)),
        "covariance_at_landing": telemetry[-1]["covariance_trace_m2"],
        "path_length": path_length, "time_to_goal": steps * config.policy_dt_s,
        "time_to_goal_censored": int(not mission_success),
        "shield_intervention_count": int(shield_summary["interventions"]) if apply_shield else 0,
        "shield_intervention_rate": float(shield_summary["intervention_rate"]) if apply_shield else 0.0,
        "gnss_denial_duration": denial_duration_s,
        "gnss_state_transition_count": gnss_transitions,
        "gnss_recovery_observed": int(recovery_observed),
        "recovery_period_observed": recovery_period_observed,
        "recovery_time": recovery_time_s,
        "recovery_time_censored": recovery_time_censored,
        "waypoint_success_rate": float(mission_success),
        "maximum_estimator_error": max(errors), "mean_estimator_error": sum(errors) / len(errors),
        "minimum_obstacle_distance": min_clearance, "control_effort": control_effort,
        "FSM_transition_count": len(transitions),
        "state_dwell_times": {"NAVIGATE": steps * config.policy_dt_s},
        "FAILSAFE_count": int(not mission_success), "AVOID_count": 0,
        "inference_latency": sum(inference_latencies_us) / len(inference_latencies_us),
        "shield_latency": float(shield_summary["mean_latency_us"]) if shield_summary else 0.0,
        "sim_FPS": steps / elapsed, "real_time_factor": (steps * config.policy_dt_s) / elapsed,
        "GPU_memory": gpu_memory_mib,
        "cumulative_return": cumulative_return, "terminal_reason": terminal_reason,
    }
    checkpoint_hash = sha256_file(checkpoint) if checkpoint is not None else None
    config_hash = hash_config(_json_ready(asdict(config)))
    denial = tuple(DenialInterval(start, end) for start, end in denial_intervals)
    manifest = RunManifest(
        run_id=output_directory.name,
        timestamp=datetime.now(timezone.utc).isoformat(timespec="microseconds").replace("+00:00", "Z"),
        git_commit=git_commit, git_dirty=False,
        isaac_sim_version="not-used-kit-free-runner", isaac_lab_version="not-used-kit-free-runner",
        python_version=platform.python_version(), torch_version=str(torch.__version__),
        cuda_version=str(torch.version.cuda or "not-used"), gpu="CPU" if device == "cpu" else torch.cuda.get_device_name(),
        driver="not-queried", algorithm=algorithm, checkpoint_hash=checkpoint_hash,
        scenario=scenario.scenario_id, seed=seed,
        sensor_config_hash=config_hash, weather_config_hash=hash_config(_json_ready(asdict(scenario))),
        shield_config_hash=hash_config(_json_ready(_shield_config(config).to_dict())),
        denial_schedule=denial, world="Phase8LightweightEvaluationCore",
        success=mission_success, failure_reason=None if mission_success else terminal_reason,
    )
    write_manifest(manifest, output_directory)
    (output_directory / "metrics.json").write_text(json.dumps(metrics, indent=2, sort_keys=True, allow_nan=False) + "\n", encoding="utf-8")
    _write_csv(output_directory / "telemetry.csv", telemetry, tuple(telemetry[0]))
    _write_csv(output_directory / "events.csv", events or [{"timestamp_s": 0.0, "event": "NONE", "detail": "no discrete events"}], ("timestamp_s", "event", "detail"))
    _write_csv(output_directory / "transitions.csv", transitions or [{"timestamp_s": 0.0, "source": "NAVIGATE", "event": "NONE", "destination": "NAVIGATE"}], ("timestamp_s", "source", "event", "destination"))
    return metrics
