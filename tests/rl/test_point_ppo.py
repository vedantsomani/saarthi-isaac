from __future__ import annotations

from dataclasses import asdict, replace
import importlib.util
from pathlib import Path

import pytest
import torch

from saarthi.rl import (
    ActorCritic,
    ObservationLayout,
    PpoConfig,
    generalized_advantage_estimate,
    load_policy_checkpoint,
    load_ppo_config,
    normalize_policy_observation,
    ppo_update,
)


ROOT = Path(__file__).resolve().parents[2]
SCRIPT = ROOT / "scripts" / "train_point_policy.py"
SPEC = importlib.util.spec_from_file_location("phase9_training", SCRIPT)
assert SPEC and SPEC.loader
training_script = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(training_script)


def _small_config(**changes: object) -> PpoConfig:
    base = PpoConfig(
        num_envs=4,
        rollout_steps=4,
        training_updates=3,
        learning_epochs=2,
        minibatch_size=8,
        curriculum_update_boundaries=(0, 1, 2),
        evaluation_episodes=4,
        evaluation_max_steps=16,
        checkpoint_interval_updates=1,
    )
    return replace(base, **changes)


def test_point_config_is_strict_matched_and_budgeted(tmp_path: Path) -> None:
    config = load_ppo_config(ROOT / "configs" / "rl" / "point_ppo.yaml")
    assert config.observation_mode == "point"
    assert config.observation_size == 28
    assert config.model_input_size == ObservationLayout.for_mode("belief").size == 32
    assert config.hidden_sizes == (64, 64)
    assert config.total_environment_steps == 983_040
    duplicate = tmp_path / "duplicate.yaml"
    duplicate.write_text("seed: 1\nseed: 2\n", encoding="utf-8")
    with pytest.raises(ValueError, match="duplicate"):
        load_ppo_config(duplicate)


def test_belief_config_matches_point_capacity_and_budget() -> None:
    point = load_ppo_config(ROOT / "configs" / "rl" / "point_ppo.yaml")
    belief = load_ppo_config(ROOT / "configs" / "rl" / "belief_ppo.yaml")
    assert point.observation_mode == "point"
    assert belief.observation_mode == "belief"
    assert belief.observation_size == 32
    assert point.model_input_size == belief.model_input_size == 32
    assert point.hidden_sizes == belief.hidden_sizes == (64, 64)
    assert point.total_environment_steps == belief.total_environment_steps == 983_040
    assert point.num_envs == belief.num_envs and point.rollout_steps == belief.rollout_steps
    assert point.training_updates == belief.training_updates
    assert point.learning_epochs == belief.learning_epochs
    assert point.minibatch_size == belief.minibatch_size
    assert point.curriculum_update_boundaries == belief.curriculum_update_boundaries
    with pytest.raises(ValueError):
        PpoConfig(model_input_size=28)
    with pytest.raises(ValueError):
        PpoConfig(minibatch_size=1000)
    with pytest.raises(ValueError):
        PpoConfig(curriculum_update_boundaries=(1,))
    with pytest.raises(ValueError):
        PpoConfig(learning_rate=float("inf"))


def test_kit_free_supervisor_requires_summary_and_propagates_failure() -> None:
    assert training_script.classify_child_exit(0, True, False) == 0
    assert training_script.classify_child_exit(0, False, False) == 1
    assert training_script.classify_child_exit(0, False, True) == 1
    assert training_script.classify_child_exit(7, True, False) == 7
    with pytest.raises(TypeError):
        training_script.classify_child_exit(True, True, False)


def test_point_normalization_pads_only_constants_and_belief_uses_same_prefix() -> None:
    point = torch.arange(56, dtype=torch.float32).reshape(2, 28) / 20
    belief = torch.cat((point, torch.tensor([[1.0, 0.2, 0.3, 0.4], [2.0, 0.5, 0.6, 0.7]])), dim=-1)
    normalized_point = normalize_policy_observation(point, "point")
    normalized_belief = normalize_policy_observation(belief, "belief")
    assert normalized_point.shape == normalized_belief.shape == (2, 32)
    assert torch.equal(normalized_point[:, :28], normalized_belief[:, :28])
    assert torch.equal(normalized_point[:, 28:], torch.zeros(2, 4))
    assert torch.any(normalized_belief[:, 28:] != 0)
    with pytest.raises(ValueError):
        normalize_policy_observation(torch.zeros(2, 27), "point")
    invalid = point.clone(); invalid[0, 0] = torch.nan
    with pytest.raises(ValueError, match="finite"):
        normalize_policy_observation(invalid, "point")


def test_actor_critic_sampling_is_seeded_bounded_and_self_consistent() -> None:
    torch.manual_seed(101)
    first = ActorCritic(32, 3, (64, 64), -0.5)
    torch.manual_seed(101)
    second = ActorCritic(32, 3, (64, 64), -0.5)
    observation = torch.linspace(-1, 1, 96).reshape(3, 32)
    torch.manual_seed(202)
    action_a, raw_a, log_a, value_a = first.sample(observation)
    torch.manual_seed(202)
    action_b, raw_b, log_b, value_b = second.sample(observation)
    assert torch.equal(action_a, action_b)
    assert torch.equal(raw_a, raw_b)
    assert torch.equal(log_a, log_b)
    assert torch.equal(value_a, value_b)
    assert torch.all(action_a > -1) and torch.all(action_a < 1)
    evaluated_log, entropy, evaluated_value = first.evaluate_raw_action(observation, raw_a)
    assert torch.allclose(evaluated_log, log_a)
    assert torch.equal(evaluated_value, value_a)
    assert torch.isfinite(entropy).all()
    assert torch.all(first.deterministic(observation).abs() <= 1)


def test_gae_handles_terminal_boundaries_exactly() -> None:
    rewards = torch.tensor([[1.0], [2.0], [3.0]])
    values = torch.tensor([[0.5], [0.6], [0.7]])
    dones = torch.tensor([[False], [True], [False]])
    advantages, returns = generalized_advantage_estimate(
        rewards, values, dones, torch.tensor([0.8]), gamma=1.0, gae_lambda=1.0
    )
    assert advantages[:, 0].tolist() == pytest.approx([2.5, 1.4, 3.1])
    assert returns[:, 0].tolist() == pytest.approx([3.0, 2.0, 3.8])
    with pytest.raises(ValueError):
        generalized_advantage_estimate(rewards, values, dones.float(), torch.tensor([0.8]), 1.0, 1.0)


def test_ppo_update_is_finite_changes_parameters_and_respects_budget() -> None:
    config = _small_config()
    torch.manual_seed(config.seed)
    model = ActorCritic(config.model_input_size, config.action_size, config.hidden_sizes, config.initial_log_std)
    optimizer = torch.optim.Adam(model.parameters(), lr=config.learning_rate)
    raw_observation = torch.randn(config.rollout_steps, config.num_envs, config.observation_size)
    observation = normalize_policy_observation(raw_observation.reshape(-1, config.observation_size), "point")
    with torch.no_grad():
        _, raw_action, old_log_probability, old_value = model.sample(observation)
    rewards = torch.randn(config.rollout_steps, config.num_envs) * 0.1
    dones = torch.zeros(config.rollout_steps, config.num_envs, dtype=torch.bool)
    advantages, returns = generalized_advantage_estimate(
        rewards,
        old_value.reshape(config.rollout_steps, config.num_envs),
        dones,
        torch.zeros(config.num_envs),
        config.gamma,
        config.gae_lambda,
    )
    before = {name: value.detach().clone() for name, value in model.state_dict().items()}
    metrics = ppo_update(
        model,
        optimizer,
        observation,
        raw_action,
        old_log_probability,
        old_value,
        advantages.reshape(-1),
        returns.reshape(-1),
        config,
    )
    assert set(metrics) == {
        "policy_loss", "value_loss", "entropy", "approx_kl", "clip_fraction",
        "gradient_norm", "optimizer_steps", "stopped_early", "explained_variance",
    }
    assert all(torch.isfinite(torch.tensor(value)) for value in metrics.values())
    assert any(not torch.equal(before[name], value) for name, value in model.state_dict().items())


def test_policy_checkpoint_uses_strict_matched_metadata(tmp_path: Path) -> None:
    config = _small_config()
    model = ActorCritic(config.model_input_size, config.action_size, config.hidden_sizes, config.initial_log_std)
    payload = {
        "schema_version": 1,
        "algorithm": "P",
        "observation_mode": "point",
        "observation_names": list(ObservationLayout.for_mode("point").names),
        "observation_size": 28,
        "model_input_size": 32,
        "action_size": 3,
        "hidden_sizes": [64, 64],
        "state_dict": model.state_dict(),
        "seed": config.seed,
        "completed_updates": config.training_updates,
        "total_environment_steps": config.total_environment_steps,
        "training_config": asdict(config),
        "training_config_hash": "a" * 64,
        "environment_config_hash": "b" * 64,
        "git_commit": "c" * 40,
        "runtime_versions": {"torch": str(torch.__version__)},
    }
    path = tmp_path / "policy.pt"
    torch.save(payload, path)
    loaded, metadata = load_policy_checkpoint(path)
    assert metadata["algorithm"] == "P"
    assert all(torch.equal(model.state_dict()[name], loaded.state_dict()[name]) for name in model.state_dict())
    payload["observation_size"] = 32
    torch.save(payload, path)
    with pytest.raises(ValueError, match="observation_size"):
        load_policy_checkpoint(path)
