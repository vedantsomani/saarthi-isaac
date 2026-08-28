"""Sanity-check the Phase 9 physical path with a non-learning goal-direction reference."""

from __future__ import annotations

import argparse
from dataclasses import replace
import json
from pathlib import Path
import sys


ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))
sys.path.insert(0, str(ROOT / "scripts"))


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--checkpoint", type=Path)
    parser.add_argument("--episodes", type=int, default=64)
    parser.add_argument("--goal-gain", type=float, default=0.35)
    args = parser.parse_args()
    if not 1 <= args.episodes <= 10_000:
        raise SystemExit("--episodes must be in [1,10000]")
    if not 0 < args.goal_gain <= 1:
        raise SystemExit("--goal-gain must be in (0,1]")

    from isaaclab.app import AppLauncher

    launcher = AppLauncher(headless=True)
    app = launcher.app
    env = None
    try:
        import torch

        from train_point_policy import _evaluate
        from saarthi.rl import load_policy_checkpoint, load_ppo_config
        from saarthi.rl.config import load_rl_environment_config
        from saarthi.rl.isaac_env import LightweightNavigationEnv, make_isaac_env_cfg

        class GoalDirectionReference:
            def __init__(self) -> None:
                self.action_norm_sum = 0.0
                self.goal_cosine_sum = 0.0
                self.samples = 0

            def eval(self) -> None:
                return None

            def deterministic(self, normalized_observation: torch.Tensor) -> torch.Tensor:
                goal_relative = normalized_observation[:, 6:9]
                action = args.goal_gain * goal_relative / torch.linalg.vector_norm(
                    goal_relative, dim=-1, keepdim=True
                ).clamp_min(1.0)
                goal_xy = goal_relative[:, :2]
                action_xy = action[:, :2]
                cosine = (goal_xy * action_xy).sum(-1) / (
                    torch.linalg.vector_norm(goal_xy, dim=-1)
                    * torch.linalg.vector_norm(action_xy, dim=-1)
                ).clamp_min(1.0e-9)
                self.action_norm_sum += float(torch.linalg.vector_norm(action, dim=-1).sum().item())
                self.goal_cosine_sum += float(cosine.sum().item())
                self.samples += action.shape[0]
                return action

            def diagnostics(self) -> dict[str, float]:
                return {
                    "mean_action_norm": self.action_norm_sum / self.samples,
                    "mean_horizontal_goal_cosine": self.goal_cosine_sum / self.samples,
                }

        class CheckpointPolicy:
            def __init__(self, model: object) -> None:
                self.model = model
                self.action_norm_sum = 0.0
                self.goal_cosine_sum = 0.0
                self.samples = 0

            def eval(self) -> None:
                self.model.eval()

            def deterministic(self, normalized_observation: torch.Tensor) -> torch.Tensor:
                action = self.model.deterministic(normalized_observation)
                goal_xy = normalized_observation[:, 6:8]
                action_xy = action[:, :2]
                cosine = (goal_xy * action_xy).sum(-1) / (
                    torch.linalg.vector_norm(goal_xy, dim=-1)
                    * torch.linalg.vector_norm(action_xy, dim=-1)
                ).clamp_min(1.0e-9)
                self.action_norm_sum += float(torch.linalg.vector_norm(action, dim=-1).sum().item())
                self.goal_cosine_sum += float(cosine.sum().item())
                self.samples += action.shape[0]
                return action

            def diagnostics(self) -> dict[str, float]:
                return {
                    "mean_action_norm": self.action_norm_sum / self.samples,
                    "mean_horizontal_goal_cosine": self.goal_cosine_sum / self.samples,
                }

        config = replace(
            load_ppo_config(ROOT / "configs" / "rl" / "point_ppo.yaml"),
            evaluation_episodes=args.episodes,
            evaluation_max_steps=1200,
        )
        source = load_rl_environment_config(ROOT / "configs" / "rl" / "lightweight_env.yaml")
        cfg = make_isaac_env_cfg(
            source, num_envs=config.num_envs, curriculum_level=source.max_curriculum_level
        )
        cfg.seed = config.seed
        env = LightweightNavigationEnv(cfg)
        if args.checkpoint is None:
            policy = GoalDirectionReference()
            label = "goal_direction"
        else:
            model, _ = load_policy_checkpoint(args.checkpoint.resolve(), map_location=env.device)
            policy = CheckpointPolicy(model)
            label = str(args.checkpoint.resolve())
        result = _evaluate(env, policy, config, torch)
        result["policy"] = label
        result.update(policy.diagnostics())
        print("PHASE9_REFERENCE " + json.dumps(result, sort_keys=True), flush=True)
        return 0
    finally:
        if env is not None:
            env.close()
        app.close()


if __name__ == "__main__":
    raise SystemExit(main())
