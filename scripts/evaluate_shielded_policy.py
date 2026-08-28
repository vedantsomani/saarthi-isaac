"""Matched B versus shielded-B evaluation on the deterministic RL core."""
from __future__ import annotations

import argparse
from dataclasses import replace
import hashlib
import json
from pathlib import Path
import sys
import time

import torch

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))

from saarthi.rl import (  # noqa: E402
    VectorizedNavigationCore,
    load_policy_checkpoint,
    load_rl_environment_config,
    load_ppo_config,
    normalize_policy_observation,
)
from saarthi.shield import (  # noqa: E402
    EstimatorHealth,
    FlightMode,
    Geofence,
    NavigationIntent,
    RuntimeShield,
    ShieldConfig,
    ShieldContext,
    SphereObstacle,
)
from saarthi.shield.telemetry import InterventionLogger


def _sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1 << 20), b""):
            digest.update(block)
    return digest.hexdigest()


def _context(observation: torch.Tensor, index: int, env: VectorizedNavigationCore) -> ShieldContext:
    row = observation[index]
    position = tuple(float(v) for v in row[0:3])
    velocity = tuple(float(v) for v in row[3:6])
    std = row[29:32].clamp(0.0, 3.0)
    covariance = tuple(float(v * v) for v in std)
    flow = float(row[26].clamp(0.0, 1.0))
    gnss = float(row[12]) > 0.5
    trace = sum(covariance)
    health = EstimatorHealth.GOOD if gnss and flow >= 0.25 and trace <= 1.0 else EstimatorHealth.DEGRADED
    obstacle_relative = tuple(float(v) for v in row[19:22])
    obstacle = SphereObstacle(
        "rl_obstacle",
        tuple(position[i] + obstacle_relative[i] for i in range(3)),
        env.config.obstacle_radius_m,
    )
    return ShieldContext(
        position_m=position,
        velocity_mps=velocity,
        position_covariance_diag_m2=covariance,
        flow_quality=flow,
        estimator_health=health,
        tilt_rad=0.0,
        current_mode=FlightMode.AUTO,
        automaton_state="NAVIGATE",
        safe_descent_authorized=False,
        fallback_reachable=True,
        obstacles=(obstacle,),
    )


def _shield_config(env: VectorizedNavigationCore) -> ShieldConfig:
    data = dict(ShieldConfig().to_dict())
    half = env.config.env_spacing_m * 0.45
    data["geofence"] = {"min_x_m": -half, "max_x_m": half, "min_y_m": -half, "max_y_m": half}
    data["max_altitude_m"] = 2.5
    return ShieldConfig.from_mapping(data)


def _run_variant(model, ppo, env_cfg, *, shielded: bool, episodes: int, max_steps: int, output: Path) -> dict:
    env = VectorizedNavigationCore(env_cfg, device="cuda" if torch.cuda.is_available() else "cpu")
    env.set_curriculum_level(env_cfg.max_curriculum_level)
    observation = env.reset()
    shields = [RuntimeShield(_shield_config(env)) for _ in range(env_cfg.num_envs)] if shielded else []
    logger = InterventionLogger(output) if shielded else None
    totals = {"successes": 0, "collisions": 0, "boundaries": 0, "timeouts": 0,
              "low_altitude_boundaries": 0, "high_altitude_boundaries": 0,
              "horizontal_boundaries": 0}
    returns = torch.zeros(env_cfg.num_envs, device=env.device)
    lengths = torch.zeros(env_cfg.num_envs, dtype=torch.long, device=env.device)
    completed = 0
    start = time.perf_counter()
    try:
        for step in range(max_steps):
            with torch.no_grad():
                action = model.deterministic(normalize_policy_observation(observation, ppo.observation_mode, model_input_size=ppo.model_input_size))
            if shielded:
                executed = torch.empty_like(action)
                timestamp = step * env_cfg.policy_dt_s
                for i, runtime_shield in enumerate(shields):
                    candidate = NavigationIntent(*(float(v * env_cfg.max_action_speed_mps) for v in action[i]), 0.0, FlightMode.AUTO)
                    result = runtime_shield.evaluate(candidate, _context(observation, i, env), dt_s=env_cfg.policy_dt_s, timestamp_s=timestamp, policy_source="belief_policy_B")
                    logger.log(result.record)
                    executed[i] = torch.tensor((result.executed_action.vx_mps, result.executed_action.vy_mps, result.executed_action.vz_mps), device=env.device) / env_cfg.max_action_speed_mps
                action = executed.clamp(-1.0, 1.0)
            result = env.step(action)
            returns += result.reward
            lengths += 1
            done = result.terminated | result.truncated
            for i in torch.nonzero(done, as_tuple=False).flatten().tolist():
                if completed >= episodes:
                    break
                totals["successes"] += int(torch.linalg.vector_norm(env._goal_position[i] - env._truth_position[i]) <= env_cfg.goal_tolerance_m)
                totals["collisions"] += int(result.info["evaluator_collision_clearance_m"][i] <= env_cfg.collision_margin_m)
                boundary = bool(result.terminated[i]) and not bool(result.info["evaluator_collision_clearance_m"][i] <= env_cfg.collision_margin_m) and not bool(torch.linalg.vector_norm(env._goal_position[i] - env._truth_position[i]) <= env_cfg.goal_tolerance_m)
                totals["boundaries"] += int(boundary)
                z = float(env._truth_position[i, 2]); horizontal = float(torch.linalg.vector_norm(env._truth_position[i, :2])) > env_cfg.env_spacing_m * 0.45
                totals["low_altitude_boundaries"] += int(boundary and z < 0.08)
                totals["high_altitude_boundaries"] += int(boundary and z > 2.5)
                totals["horizontal_boundaries"] += int(boundary and horizontal)
                totals["timeouts"] += int(bool(result.truncated[i]) and not bool(result.terminated[i]))
                completed += 1
            ended = torch.nonzero(done, as_tuple=False).flatten()
            if ended.numel():
                env.reset(ended)
                returns[ended] = 0
                lengths[ended] = 0
            observation = env._observation()
            if completed >= episodes:
                break
    finally:
        if logger is not None:
            logger.close()
    if completed != episodes:
        raise RuntimeError(f"{completed}/{episodes} episodes completed in {max_steps} steps")
    shield_metrics = None
    if shielded:
        aggregate = {"evaluations": 0, "passes": 0, "modifications": 0, "overrides": 0, "failsafes": 0, "candidate_violation_count": 0, "residual_violation_count": 0}
        latencies = []
        for item in shields:
            summary = item.metrics.summary()
            for key in aggregate: aggregate[key] += int(summary[key])
            latencies.extend(item.metrics.latency_us)
        interventions = aggregate["modifications"] + aggregate["overrides"] + aggregate["failsafes"]
        shield_metrics = {**aggregate, "interventions": interventions, "intervention_rate": interventions / aggregate["evaluations"], "mean_latency_us": sum(latencies) / len(latencies) if latencies else 0.0, "max_latency_us": max(latencies) if latencies else 0.0}
    return {"variant": "BS" if shielded else "B", "episodes": completed, **totals, "success_rate": totals["successes"] / completed, "collision_rate": totals["collisions"] / completed, "boundary_rate": totals["boundaries"] / completed, "timeout_rate": totals["timeouts"] / completed, "elapsed_s": time.perf_counter() - start, "shield_metrics": shield_metrics}


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--checkpoint", type=Path, default=ROOT / "checkpoints/rl/belief_seed29_19aae7d/policy.pt")
    parser.add_argument("--smoke", action="store_true")
    parser.add_argument("--run-id", default="shielded_belief_seed29_19aae7d")
    args = parser.parse_args()
    model, payload = load_policy_checkpoint(args.checkpoint, map_location="cuda" if torch.cuda.is_available() else "cpu")
    model.eval()
    ppo = load_ppo_config(ROOT / "configs/rl/belief_ppo.yaml")
    if payload["algorithm"] != "B": raise RuntimeError("shield gate requires a B checkpoint")
    env_cfg = load_rl_environment_config(ROOT / "configs/rl/lightweight_env.yaml")
    env_cfg = replace(env_cfg, seed=ppo.seed, num_envs=8 if args.smoke else 32, observation_mode="belief")
    episodes = 8 if args.smoke else ppo.evaluation_episodes
    max_steps = 600 if args.smoke else ppo.evaluation_max_steps
    out = ROOT / "logs" / "rl_shield" / args.run_id
    out.mkdir(parents=True, exist_ok=True)
    unshielded = _run_variant(model, ppo, env_cfg, shielded=False, episodes=episodes, max_steps=max_steps, output=out / "interventions.csv")
    shielded = _run_variant(model, ppo, env_cfg, shielded=True, episodes=episodes, max_steps=max_steps, output=out / "interventions.csv")
    summary = {"schema_version": 1, "checkpoint": str(args.checkpoint), "checkpoint_sha256": _sha256(args.checkpoint), "seed": ppo.seed, "algorithm": "B", "variants": {"B": unshielded, "BS": shielded}}
    (out / "summary.json").write_text(json.dumps(summary, indent=2, sort_keys=True) + "\n", encoding="utf-8")
    print("PHASE11_COMPLETE", json.dumps(summary, sort_keys=True))


if __name__ == "__main__":
    main()
