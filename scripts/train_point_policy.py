"""Train and evaluate matched point or belief PPO in the physical Phase 8 world."""

from __future__ import annotations

import argparse
from dataclasses import asdict, replace
from datetime import datetime, timezone
import importlib.metadata
import json
import os
from pathlib import Path
import platform
import shutil
import subprocess
import sys
import tempfile
import time
from typing import Any


ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))


def _atomic_json(path: Path, value: dict[str, Any]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary: Path | None = None
    try:
        with tempfile.NamedTemporaryFile(
            mode="w", encoding="utf-8", newline="\n", prefix=f".{path.name}.",
            suffix=".tmp", dir=path.parent, delete=False,
        ) as stream:
            json.dump(value, stream, indent=2, sort_keys=True, allow_nan=False)
            stream.write("\n")
            stream.flush()
            os.fsync(stream.fileno())
            temporary = Path(stream.name)
        os.replace(temporary, path)
        temporary = None
    finally:
        if temporary is not None:
            temporary.unlink(missing_ok=True)


def _command_text(arguments: list[str], fallback: str) -> str:
    try:
        result = subprocess.run(arguments, cwd=ROOT, capture_output=True, text=True, timeout=15, check=False)
    except (OSError, subprocess.SubprocessError):
        return fallback
    value = result.stdout.strip()
    return value if result.returncode == 0 and value else fallback


def _git_state() -> tuple[str, bool]:
    try:
        commit_result = subprocess.run(
            ["git", "rev-parse", "HEAD"], cwd=ROOT, capture_output=True,
            text=True, timeout=15, check=False,
        )
        status_result = subprocess.run(
            ["git", "status", "--porcelain", "--untracked-files=normal"], cwd=ROOT,
            capture_output=True, text=True, timeout=15, check=False,
        )
    except (OSError, subprocess.SubprocessError) as exc:
        raise RuntimeError("cannot inspect Git state for training provenance") from exc
    commit = commit_result.stdout.strip()
    if commit_result.returncode != 0 or len(commit) != 40 or status_result.returncode != 0:
        raise RuntimeError("training requires a readable repository and full Git commit")
    return commit, bool(status_result.stdout.strip())


def _runtime_versions(torch_module: Any) -> dict[str, str]:
    def distribution(name: str) -> str:
        try:
            return importlib.metadata.version(name)
        except importlib.metadata.PackageNotFoundError:
            return "not-distributed"

    gpu = _command_text(
        ["nvidia-smi", "--query-gpu=name", "--format=csv,noheader"], "unavailable"
    ).splitlines()[0]
    driver = _command_text(
        ["nvidia-smi", "--query-gpu=driver_version", "--format=csv,noheader"], "unavailable"
    ).splitlines()[0]
    isaac_version_file = Path(os.environ.get("ISAAC_PATH", "")) / "VERSION"
    try:
        isaac_sim = isaac_version_file.read_text(encoding="utf-8").strip()
    except OSError:
        isaac_sim = distribution("isaacsim")
    isaac_lab_commit = _command_text(
        ["git", "-C", str(ROOT / "external" / "IsaacLab"), "rev-parse", "HEAD"], "unavailable"
    )
    isaac_lab_revision = _command_text(
        ["git", "-C", str(ROOT / "external" / "IsaacLab"), "describe", "--tags", "--always", "--dirty"],
        "unavailable",
    )
    return {
        "python": platform.python_version(),
        "torch": str(torch_module.__version__),
        "cuda": str(torch_module.version.cuda or "unavailable"),
        "isaac_sim": isaac_sim,
        "isaac_lab_distribution": distribution("isaaclab"),
        "isaac_lab_source_commit": isaac_lab_commit,
        "isaac_lab_source_revision": isaac_lab_revision,
        "gpu": gpu,
        "driver": driver,
        "platform": platform.platform(),
    }


def _reset_policy_observation(env: Any) -> Any:
    result = env.reset()
    observation = result[0] if isinstance(result, tuple) else result
    if type(observation) is not dict or "policy" not in observation:
        raise RuntimeError("environment reset did not return the policy observation group")
    return observation["policy"]


def _curriculum_level(update: int, boundaries: tuple[int, ...]) -> int:
    return max(index for index, boundary in enumerate(boundaries) if boundary <= update)


def classify_child_exit(process_return_code: int, summary_exists: bool, failure_exists: bool) -> int:
    """Make artifact state authoritative when Kit masks its child exit code."""

    if type(process_return_code) is not int or type(summary_exists) is not bool or type(failure_exists) is not bool:
        raise TypeError("child outcome types are invalid")
    if failure_exists or not summary_exists:
        return 1
    return process_return_code if process_return_code != 0 else 0


def _extract_evaluator(extras: dict[str, Any], torch_module: Any, num_envs: int) -> dict[str, Any]:
    if type(extras) is not dict or type(extras.get("evaluator")) is not dict:
        raise RuntimeError("physical environment omitted evaluator-only done reasons")
    evaluator = extras["evaluator"]
    required = {
        "goal", "collision", "boundary", "distance_to_goal_m", "obstacle_clearance_m",
        "boundary_low_altitude", "boundary_high_altitude", "boundary_horizontal",
    }
    if set(evaluator) != required:
        raise RuntimeError("physical evaluator fields do not match the Phase 9 contract")
    for name, value in evaluator.items():
        if not isinstance(value, torch_module.Tensor) or value.shape != (num_envs,):
            raise RuntimeError(f"physical evaluator field {name} has an invalid shape")
        if not torch_module.isfinite(value).all():
            raise RuntimeError(f"physical evaluator field {name} became non-finite")
    return evaluator


def _checkpoint_payload(
    model: Any,
    config: Any,
    completed_updates: int,
    environment_config_hash: str,
    training_config_hash: str,
    git_commit: str,
    runtime_versions: dict[str, str],
) -> dict[str, Any]:
    from saarthi.rl import ObservationLayout

    training_config = json.loads(json.dumps(asdict(config), allow_nan=False))
    return {
        "schema_version": 1,
        "algorithm": "P" if config.observation_mode == "point" else "B",
        "observation_mode": config.observation_mode,
        "observation_names": list(ObservationLayout.for_mode(config.observation_mode).names),
        "observation_size": config.observation_size,
        "model_input_size": config.model_input_size,
        "action_size": config.action_size,
        "hidden_sizes": list(config.hidden_sizes),
        "state_dict": model.state_dict(),
        "seed": config.seed,
        "completed_updates": completed_updates,
        "total_environment_steps": config.num_envs * config.rollout_steps * completed_updates,
        "training_config": training_config,
        "training_config_hash": training_config_hash,
        "environment_config_hash": environment_config_hash,
        "git_commit": git_commit,
        "runtime_versions": runtime_versions,
    }


def _atomic_checkpoint(torch_module: Any, path: Path, payload: dict[str, Any]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary = path.with_name(f".{path.name}.{os.getpid()}.tmp")
    try:
        torch_module.save(payload, temporary)
        os.replace(temporary, path)
    finally:
        temporary.unlink(missing_ok=True)


def _evaluate(
    env: Any,
    model: Any,
    config: Any,
    torch_module: Any,
) -> dict[str, Any]:
    from saarthi.rl import normalize_policy_observation

    model.eval()
    observation = _reset_policy_observation(env)
    episode_return = torch_module.zeros(config.num_envs, device=env.device)
    episode_length = torch_module.zeros(config.num_envs, dtype=torch_module.long, device=env.device)
    returns: list[float] = []
    lengths: list[int] = []
    terminal_distances: list[float] = []
    terminal_clearances: list[float] = []
    successes = collisions = boundaries = timeouts = 0
    low_altitude_boundaries = high_altitude_boundaries = horizontal_boundaries = 0
    completed = 0
    start = time.perf_counter()
    for vector_step in range(config.evaluation_max_steps):
        normalized = normalize_policy_observation(observation, config.observation_mode, model_input_size=config.model_input_size)
        with torch_module.no_grad():
            action = model.deterministic(normalized)
        next_observation, reward, terminated, truncated, extras = env.step(action)
        if not torch_module.isfinite(reward).all() or not torch_module.isfinite(next_observation["policy"]).all():
            raise RuntimeError("evaluation produced non-finite reward or observation")
        evaluator = _extract_evaluator(extras, torch_module, config.num_envs)
        episode_return += reward
        episode_length += 1
        done = terminated | truncated
        ended = torch_module.nonzero(done, as_tuple=False).reshape(-1)
        if ended.numel():
            remaining = config.evaluation_episodes - completed
            selected = ended[:remaining]
            returns.extend(float(value) for value in episode_return[selected].detach().cpu().tolist())
            lengths.extend(int(value) for value in episode_length[selected].detach().cpu().tolist())
            terminal_distances.extend(
                float(value) for value in evaluator["distance_to_goal_m"][selected].detach().cpu().tolist()
            )
            terminal_clearances.extend(
                float(value) for value in evaluator["obstacle_clearance_m"][selected].detach().cpu().tolist()
            )
            successes += int(evaluator["goal"][selected].sum().item())
            collisions += int(evaluator["collision"][selected].sum().item())
            boundaries += int(evaluator["boundary"][selected].sum().item())
            low_altitude_boundaries += int(evaluator["boundary_low_altitude"][selected].sum().item())
            high_altitude_boundaries += int(evaluator["boundary_high_altitude"][selected].sum().item())
            horizontal_boundaries += int(evaluator["boundary_horizontal"][selected].sum().item())
            timeouts += int((truncated[selected] & ~terminated[selected]).sum().item())
            completed += int(selected.numel())
            episode_return[ended] = 0
            episode_length[ended] = 0
        observation = next_observation["policy"]
        if completed >= config.evaluation_episodes:
            break
    if torch_module.cuda.is_available():
        torch_module.cuda.synchronize()
    elapsed = time.perf_counter() - start
    if completed != config.evaluation_episodes:
        raise RuntimeError(
            f"evaluation completed {completed}/{config.evaluation_episodes} episodes "
            f"within {config.evaluation_max_steps} vector steps"
        )
    return {
        "episodes": completed,
        "successes": successes,
        "collisions": collisions,
        "boundaries": boundaries,
        "low_altitude_boundaries": low_altitude_boundaries,
        "high_altitude_boundaries": high_altitude_boundaries,
        "horizontal_boundaries": horizontal_boundaries,
        "timeouts": timeouts,
        "success_rate": successes / completed,
        "collision_rate": collisions / completed,
        "boundary_rate": boundaries / completed,
        "timeout_rate": timeouts / completed,
        "mean_return": sum(returns) / completed,
        "mean_episode_steps": sum(lengths) / completed,
        "mean_terminal_distance_m": sum(terminal_distances) / completed,
        "mean_terminal_clearance_m": sum(terminal_clearances) / completed,
        "vector_steps": vector_step + 1,
        "elapsed_s": elapsed,
        "effective_environment_steps_per_s": sum(lengths) / elapsed,
    }


def _run_training(
    args: argparse.Namespace,
    run_directory: Path,
    checkpoint_directory: Path,
    git_commit: str,
    git_dirty: bool,
) -> dict[str, Any]:
    from isaaclab.app import AppLauncher

    print("PHASE9 app_launcher_start", flush=True)
    launcher = AppLauncher(headless=True)
    app = launcher.app
    env = None
    result: dict[str, Any] | None = None
    pending_error: BaseException | None = None
    try:
        print("PHASE9 app_launcher_ready", flush=True)
        import torch
        print("PHASE9 torch_imported", flush=True)

        from saarthi.reproducibility import hash_config, sha256_file
        print("PHASE9 reproducibility_imported", flush=True)
        from saarthi.rl import (
            ActorCritic,
            generalized_advantage_estimate,
            load_policy_checkpoint,
            load_ppo_config,
            normalize_policy_observation,
            ppo_update,
        )
        print("PHASE9 pure_rl_imported", flush=True)
        from saarthi.rl.config import load_rl_environment_config
        from saarthi.rl.isaac_env import LightweightNavigationEnv, make_isaac_env_cfg
        print("PHASE9 isaac_adapter_imported", flush=True)

        config = load_ppo_config(args.config)
        print("PHASE9 training_config_loaded", flush=True)
        if args.smoke:
            config = replace(
                config,
                num_envs=8,
                rollout_steps=8,
                training_updates=2,
                learning_epochs=1,
                minibatch_size=64,
                curriculum_update_boundaries=(0, 1),
                checkpoint_interval_updates=1,
                evaluation_episodes=8,
                evaluation_max_steps=650,
            )
            print("PHASE9 smoke_config_applied", flush=True)
        if args.updates is not None:
            boundaries = tuple(value for value in config.curriculum_update_boundaries if value < args.updates)
            config = replace(config, training_updates=args.updates, curriculum_update_boundaries=boundaries)
        source = load_rl_environment_config(args.environment_config)
        print("PHASE9 environment_config_loaded", flush=True)
        expected_mode = "point" if args.algorithm == "P" else "belief"
        if source.observation_mode != "point" or config.observation_mode != expected_mode:
            raise RuntimeError(f"{args.algorithm} requires the {expected_mode} observation mode")
        if len(config.curriculum_update_boundaries) > source.max_curriculum_level + 1:
            raise RuntimeError("PPO curriculum has more levels than the physical environment")
        runtime_versions = _runtime_versions(torch)
        print("PHASE9 runtime_versions_captured", flush=True)
        environment_config_data = json.loads(json.dumps(asdict(source), allow_nan=False))
        training_config_data = json.loads(json.dumps(asdict(config), allow_nan=False))
        environment_hash = hash_config(environment_config_data)
        training_hash = hash_config(training_config_data)
        print("PHASE9 configs_hashed", flush=True)
        snapshot = {
            "algorithm": args.algorithm,
            "git_commit": git_commit,
            "git_dirty": git_dirty,
            "environment_config_path": str(Path(args.environment_config).resolve()),
            "environment_config_hash": environment_hash,
            "training_config_path": str(Path(args.config).resolve()),
            "training_config_hash": training_hash,
            "environment_config": environment_config_data,
            "training_config": training_config_data,
        }
        _atomic_json(run_directory / "config_snapshot.json", snapshot)
        print("PHASE9 config_snapshot_written", flush=True)
        shutil.copyfile(args.config, run_directory / f"{args.algorithm.lower()}_ppo_source.yaml")
        shutil.copyfile(args.environment_config, run_directory / "environment_source.yaml")

        torch.manual_seed(config.seed)
        if torch.cuda.is_available():
            torch.cuda.manual_seed_all(config.seed)
        cfg = make_isaac_env_cfg(
            source, num_envs=config.num_envs, curriculum_level=0,
            observation_mode=config.observation_mode,
        )
        cfg.seed = config.seed
        cfg.debug_vis = False
        env = LightweightNavigationEnv(cfg)
        observation = _reset_policy_observation(env)
        model = ActorCritic(
            config.model_input_size,
            config.action_size,
            config.hidden_sizes,
            config.initial_log_std,
        ).to(env.device)
        optimizer = torch.optim.Adam(model.parameters(), lr=config.learning_rate, eps=1.0e-5)
        parameter_count = sum(parameter.numel() for parameter in model.parameters())
        metrics_path = run_directory / "training_metrics.jsonl"
        current_level = 0
        total_start = time.perf_counter()
        with metrics_path.open("w", encoding="utf-8", newline="\n") as metrics_stream:
            for update in range(config.training_updates):
                requested_level = _curriculum_level(update, config.curriculum_update_boundaries)
                if requested_level != current_level:
                    current_level = requested_level
                    env.set_curriculum_level(current_level)
                    observation = _reset_policy_observation(env)
                rollout_observations = []
                rollout_raw_actions = []
                rollout_log_probabilities = []
                rollout_values = []
                rollout_rewards = []
                rollout_dones = []
                goal_count = collision_count = boundary_count = timeout_count = 0
                update_start = time.perf_counter()
                model.eval()
                for _ in range(config.rollout_steps):
                    normalized = normalize_policy_observation(
                        observation, config.observation_mode, model_input_size=config.model_input_size
                    )
                    with torch.no_grad():
                        action, raw_action, log_probability, value = model.sample(normalized)
                    next_observation, reward, terminated, truncated, extras = env.step(action)
                    if not torch.isfinite(reward).all() or not torch.isfinite(next_observation["policy"]).all():
                        raise RuntimeError("training produced non-finite reward or observation")
                    evaluator = _extract_evaluator(extras, torch, config.num_envs)
                    rollout_observations.append(normalized)
                    rollout_raw_actions.append(raw_action)
                    rollout_log_probabilities.append(log_probability)
                    rollout_values.append(value)
                    rollout_rewards.append(reward)
                    rollout_dones.append(terminated | truncated)
                    goal_count += int(evaluator["goal"].sum().item())
                    collision_count += int(evaluator["collision"].sum().item())
                    boundary_count += int(evaluator["boundary"].sum().item())
                    timeout_count += int((truncated & ~terminated).sum().item())
                    observation = next_observation["policy"]
                normalized_next = normalize_policy_observation(
                    observation, config.observation_mode, model_input_size=config.model_input_size
                )
                with torch.no_grad():
                    _, next_value = model.distribution_and_value(normalized_next)
                rewards = torch.stack(rollout_rewards)
                values = torch.stack(rollout_values)
                dones = torch.stack(rollout_dones)
                advantages, returns = generalized_advantage_estimate(
                    rewards, values, dones, next_value, config.gamma, config.gae_lambda
                )
                model.train()
                update_metrics = ppo_update(
                    model,
                    optimizer,
                    torch.stack(rollout_observations).reshape(-1, config.model_input_size),
                    torch.stack(rollout_raw_actions).reshape(-1, config.action_size),
                    torch.stack(rollout_log_probabilities).reshape(-1),
                    values.reshape(-1),
                    advantages.reshape(-1),
                    returns.reshape(-1),
                    config,
                )
                if torch.cuda.is_available():
                    torch.cuda.synchronize()
                update_elapsed = time.perf_counter() - update_start
                completed_updates = update + 1
                record: dict[str, Any] = {
                    "update": completed_updates,
                    "curriculum_level": current_level,
                    "total_environment_steps": config.num_envs * config.rollout_steps * completed_updates,
                    "rollout_reward_mean": float(rewards.mean().item()),
                    "rollout_reward_std": float(rewards.std(unbiased=False).item()),
                    "rollout_goals": goal_count,
                    "rollout_collisions": collision_count,
                    "rollout_boundaries": boundary_count,
                    "rollout_timeouts": timeout_count,
                    "update_elapsed_s": update_elapsed,
                    "effective_environment_steps_per_s": config.num_envs * config.rollout_steps / update_elapsed,
                    **update_metrics,
                }
                metrics_stream.write(json.dumps(record, sort_keys=True, allow_nan=False) + "\n")
                metrics_stream.flush()
                print("PHASE9_UPDATE " + json.dumps(record, sort_keys=True), flush=True)
                if completed_updates % config.checkpoint_interval_updates == 0 and completed_updates < config.training_updates:
                    interim = _checkpoint_payload(
                        model, config, completed_updates, environment_hash, training_hash,
                        git_commit, runtime_versions,
                    )
                    _atomic_checkpoint(
                        torch,
                        checkpoint_directory / f"policy_update_{completed_updates:04d}.pt",
                        interim,
                    )

        env.set_curriculum_level(len(config.curriculum_update_boundaries) - 1)
        evaluation = _evaluate(env, model, config, torch)
        final_payload = _checkpoint_payload(
            model, config, config.training_updates, environment_hash, training_hash,
            git_commit, runtime_versions,
        )
        final_checkpoint = checkpoint_directory / "policy.pt"
        _atomic_checkpoint(torch, final_checkpoint, final_payload)
        loaded_model, loaded_payload = load_policy_checkpoint(final_checkpoint, map_location=env.device)
        probe = normalize_policy_observation(
            observation[: min(4, config.num_envs)], config.observation_mode,
            model_input_size=config.model_input_size,
        )
        with torch.no_grad():
            if not torch.equal(model.deterministic(probe), loaded_model.deterministic(probe)):
                raise RuntimeError("strict checkpoint readback changed deterministic policy output")
        checkpoint_hash = sha256_file(final_checkpoint)
        summary = {
            "schema_version": 1,
            "algorithm": args.algorithm,
            "run_id": args.run_id,
            "generated_utc": datetime.now(timezone.utc).isoformat(),
            "seed": config.seed,
            "git_commit": git_commit,
            "git_dirty": git_dirty,
            "runtime_versions": runtime_versions,
            "environment_config_hash": environment_hash,
            "training_config_hash": training_hash,
            "observation_mode": config.observation_mode,
            "observation_size": config.observation_size,
            "model_input_size": config.model_input_size,
            "belief_padding_is_constant_zero": config.observation_mode == "point",
            "hidden_sizes": list(config.hidden_sizes),
            "parameter_count": parameter_count,
            "training_updates": config.training_updates,
            "rollout_steps": config.rollout_steps,
            "num_envs": config.num_envs,
            "total_environment_steps": config.total_environment_steps,
            "training_elapsed_s": time.perf_counter() - total_start,
            "checkpoint_path": str(final_checkpoint.resolve()),
            "checkpoint_sha256": checkpoint_hash,
            "checkpoint_readback_algorithm": loaded_payload["algorithm"],
            "metrics_path": str(metrics_path.resolve()),
            "evaluation": evaluation,
        }
        _atomic_json(run_directory / "training_summary.json", summary)
        print("PHASE9_COMPLETE " + json.dumps(summary, sort_keys=True), flush=True)
        result = summary
    except BaseException as exc:
        pending_error = exc
    finally:
        if env is not None:
            try:
                env.close()
            except BaseException as close_error:
                if pending_error is None:
                    pending_error = close_error
        # This Kit build can terminate the interpreter with exit code zero from
        # app.close(), masking an active Python exception. On failure, let normal
        # process teardown reclaim Kit after the original error is recorded.
        if pending_error is None:
            try:
                app.close()
            except BaseException as close_error:
                pending_error = close_error
    if pending_error is not None:
        raise pending_error
    if result is None:
        raise RuntimeError("training exited without a result or exception")
    return result


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", default=str(ROOT / "configs" / "rl" / "point_ppo.yaml"))
    parser.add_argument("--environment-config", default=str(ROOT / "configs" / "rl" / "lightweight_env.yaml"))
    parser.add_argument("--run-id", default="point_seed29")
    parser.add_argument("--algorithm", choices=("P", "B"), default="P")
    parser.add_argument("--smoke", action="store_true")
    parser.add_argument("--updates", type=int)
    parser.add_argument("--allow-dirty", action="store_true")
    parser.add_argument("--child", action="store_true", help=argparse.SUPPRESS)
    args = parser.parse_args()
    from saarthi.reproducibility import validate_run_id

    validate_run_id(args.run_id)
    if args.updates is not None and not 1 <= args.updates <= 100_000:
        raise SystemExit("--updates must be in [1, 100000]")
    for name in ("config", "environment_config"):
        value = Path(getattr(args, name)).resolve()
        if not value.is_file():
            raise SystemExit(f"{name.replace('_', '-')} does not exist: {value}")
        setattr(args, name, str(value))
    git_commit, git_dirty = _git_state()
    if git_dirty and not args.allow_dirty:
        raise SystemExit("refusing reproducible training from a dirty worktree; commit or use --allow-dirty for smoke only")
    run_directory = ROOT / "logs" / "rl_training" / args.run_id
    checkpoint_directory = ROOT / "checkpoints" / "rl" / args.run_id
    if run_directory.exists() or checkpoint_directory.exists():
        raise SystemExit("run-id already exists in logs or checkpoints; choose a new immutable run-id")
    if not args.child:
        command = [sys.executable, str(Path(__file__).resolve()), *sys.argv[1:], "--child"]
        completed = subprocess.run(command, cwd=ROOT, check=False)
        return classify_child_exit(
            completed.returncode,
            (run_directory / "training_summary.json").is_file(),
            (run_directory / "failure.json").is_file(),
        )
    run_directory.mkdir(parents=True)
    checkpoint_directory.mkdir(parents=True)
    try:
        _run_training(args, run_directory, checkpoint_directory, git_commit, git_dirty)
    except Exception as exc:
        _atomic_json(
            run_directory / "failure.json",
            {
                "run_id": args.run_id,
                "generated_utc": datetime.now(timezone.utc).isoformat(),
                "git_commit": git_commit,
                "git_dirty": git_dirty,
                "exception_type": type(exc).__name__,
                "detail": str(exc),
            },
        )
        raise
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
