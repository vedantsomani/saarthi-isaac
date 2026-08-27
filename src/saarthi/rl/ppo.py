"""Kit-free PPO primitives shared by the matched P and B policies."""

from __future__ import annotations

from dataclasses import dataclass
import math
from pathlib import Path
import pickle
from typing import Any, Mapping

import torch
from torch import nn
from torch.distributions import Normal
import yaml
from yaml.resolver import BaseResolver

from .vector_env import ObservationLayout


def _number(value: Any, name: str) -> float:
    if type(value) not in (int, float) or type(value) is bool:
        raise ValueError(f"{name} must be numeric")
    try:
        converted = float(value)
    except (OverflowError, ValueError) as exc:
        raise ValueError(f"{name} must be finite") from exc
    if not math.isfinite(converted):
        raise ValueError(f"{name} must be finite")
    return converted


def _integer(value: Any, name: str) -> int:
    if type(value) is not int or value < 0:
        raise ValueError(f"{name} must be a non-negative integer")
    return value


@dataclass(frozen=True, slots=True)
class PpoConfig:
    """Strict matched-budget PPO configuration."""

    seed: int = 29
    observation_mode: str = "point"
    model_input_size: int = 32
    action_size: int = 3
    hidden_sizes: tuple[int, ...] = (64, 64)
    num_envs: int = 64
    rollout_steps: int = 32
    training_updates: int = 80
    learning_epochs: int = 4
    minibatch_size: int = 512
    gamma: float = 0.99
    gae_lambda: float = 0.95
    clip_ratio: float = 0.20
    value_loss_coefficient: float = 0.50
    entropy_coefficient: float = 0.010
    learning_rate: float = 3.0e-4
    max_grad_norm: float = 0.50
    target_kl: float = 0.030
    initial_log_std: float = -0.50
    curriculum_update_boundaries: tuple[int, ...] = (0, 30, 60)
    checkpoint_interval_updates: int = 20
    evaluation_episodes: int = 128
    evaluation_max_steps: int = 1800

    def __post_init__(self) -> None:
        integer_fields = (
            "seed", "model_input_size", "action_size", "num_envs", "rollout_steps",
            "training_updates", "learning_epochs", "minibatch_size",
            "checkpoint_interval_updates", "evaluation_episodes", "evaluation_max_steps",
        )
        for name in integer_fields:
            object.__setattr__(self, name, _integer(getattr(self, name), name))
        if self.seed > 2_000_000_000:
            raise ValueError("seed exceeds the deterministic sampler bound")
        if self.observation_mode not in {"point", "belief"}:
            raise ValueError("observation_mode must be 'point' or 'belief'")
        observation_size = ObservationLayout.for_mode(self.observation_mode).size
        if self.model_input_size != ObservationLayout.for_mode("belief").size:
            raise ValueError("model_input_size must remain 32 for the matched P/B ablation")
        if observation_size > self.model_input_size or self.action_size != 3:
            raise ValueError("observation/action dimensions violate the shared policy contract")
        if not isinstance(self.hidden_sizes, tuple) or not 1 <= len(self.hidden_sizes) <= 4:
            raise ValueError("hidden_sizes must be a tuple with one to four layers")
        object.__setattr__(self, "hidden_sizes", tuple(_integer(value, "hidden_sizes") for value in self.hidden_sizes))
        if any(not 1 <= value <= 1024 for value in self.hidden_sizes):
            raise ValueError("hidden layer widths must be in [1, 1024]")
        if not all(1 <= getattr(self, name) <= 1_000_000 for name in integer_fields[1:]):
            raise ValueError("integer PPO resources must be positive and bounded")
        batch_size = self.num_envs * self.rollout_steps
        if batch_size > 1_000_000 or self.minibatch_size > batch_size or batch_size % self.minibatch_size:
            raise ValueError("rollout batch must be bounded and divisible by minibatch_size")
        numeric_fields = (
            "gamma", "gae_lambda", "clip_ratio", "value_loss_coefficient",
            "entropy_coefficient", "learning_rate", "max_grad_norm", "target_kl",
            "initial_log_std",
        )
        for name in numeric_fields:
            object.__setattr__(self, name, _number(getattr(self, name), name))
        if not 0 < self.gamma <= 1 or not 0 < self.gae_lambda <= 1:
            raise ValueError("gamma and gae_lambda must be in (0, 1]")
        if not 0 < self.clip_ratio <= 1 or not 0 <= self.value_loss_coefficient <= 100:
            raise ValueError("clip/value coefficients are out of bounds")
        if not 0 <= self.entropy_coefficient <= 100 or not 1.0e-8 <= self.learning_rate <= 1:
            raise ValueError("entropy coefficient or learning rate is out of bounds")
        if not 1.0e-6 <= self.max_grad_norm <= 1.0e6 or not 1.0e-6 <= self.target_kl <= 10:
            raise ValueError("gradient/KL bounds are invalid")
        if not -10 <= self.initial_log_std <= 2:
            raise ValueError("initial_log_std is out of bounds")
        if not isinstance(self.curriculum_update_boundaries, tuple):
            raise ValueError("curriculum_update_boundaries must be a tuple")
        boundaries = tuple(_integer(value, "curriculum_update_boundaries") for value in self.curriculum_update_boundaries)
        object.__setattr__(self, "curriculum_update_boundaries", boundaries)
        if not boundaries or boundaries[0] != 0 or tuple(sorted(set(boundaries))) != boundaries:
            raise ValueError("curriculum boundaries must be unique, increasing, and start at zero")
        if boundaries[-1] >= self.training_updates or len(boundaries) > 16:
            raise ValueError("curriculum boundaries must fit inside the training budget")

    @property
    def observation_size(self) -> int:
        return ObservationLayout.for_mode(self.observation_mode).size

    @property
    def total_environment_steps(self) -> int:
        return self.num_envs * self.rollout_steps * self.training_updates

    @classmethod
    def from_mapping(cls, data: Mapping[str, Any]) -> "PpoConfig":
        if not isinstance(data, Mapping) or any(type(key) is not str for key in data):
            raise ValueError("PPO configuration must be a string-keyed mapping")
        unknown = set(data) - set(cls.__dataclass_fields__)
        if unknown:
            raise ValueError(f"unknown PPO configuration fields: {sorted(unknown)}")
        values = dict(data)
        for name in ("hidden_sizes", "curriculum_update_boundaries"):
            if name in values:
                if type(values[name]) is list:
                    values[name] = tuple(values[name])
                elif type(values[name]) is not tuple:
                    raise ValueError(f"{name} must be a sequence")
        return cls(**values)


class _UniqueKeyLoader(yaml.SafeLoader):
    pass


def _unique_mapping(loader: _UniqueKeyLoader, node: yaml.MappingNode, deep: bool = False) -> dict[Any, Any]:
    result: dict[Any, Any] = {}
    for key_node, value_node in node.value:
        key = loader.construct_object(key_node, deep=deep)
        try:
            if key in result:
                raise ValueError(f"duplicate YAML key: {key!r}")
            result[key] = loader.construct_object(value_node, deep=deep)
        except TypeError as exc:
            raise ValueError("PPO YAML mapping keys must be hashable") from exc
    return result


_UniqueKeyLoader.add_constructor(BaseResolver.DEFAULT_MAPPING_TAG, _unique_mapping)


def load_ppo_config(path: str | Path) -> PpoConfig:
    with Path(path).open(encoding="utf-8") as stream:
        data = yaml.load(stream, Loader=_UniqueKeyLoader)
    return PpoConfig.from_mapping(data)


_POINT_SCALES = (
    2.5, 2.5, 2.5, 4.0, 4.0, 4.0, 3.5, 3.5, 3.5, 4.0, 4.0,
    5.0, 1.0, 20.0, 20.0, 20.0, 1.0, 1.0, 1.0, 5.0, 5.0, 5.0,
    5.0, 1.0, 1.0, 1.0, 1.0, 1.0,
)
_BELIEF_SCALES = (27.0, 3.0, 3.0, 3.0)


def normalize_policy_observation(
    observation: torch.Tensor, mode: str, *, model_input_size: int = 32
) -> torch.Tensor:
    """Apply fixed SI-aware scaling and constant padding for matched P/B input."""

    layout = ObservationLayout.for_mode(mode)
    if not isinstance(observation, torch.Tensor) or observation.ndim != 2 or observation.shape[1] != layout.size:
        raise ValueError(f"observation must have shape [N,{layout.size}]")
    if not torch.is_floating_point(observation) or not torch.isfinite(observation).all():
        raise ValueError("observation must be finite floating point")
    if type(model_input_size) is not int or model_input_size < layout.size or model_input_size > 1024:
        raise ValueError("model_input_size cannot represent the observation")
    scales = torch.tensor(
        _POINT_SCALES + (_BELIEF_SCALES if mode == "belief" else ()),
        dtype=observation.dtype,
        device=observation.device,
    )
    normalized = (observation / scales).clamp(-5.0, 5.0)
    if normalized.shape[1] < model_input_size:
        normalized = torch.cat(
            (normalized, torch.zeros(normalized.shape[0], model_input_size - normalized.shape[1], dtype=normalized.dtype, device=normalized.device)),
            dim=-1,
        )
    return normalized


class ActorCritic(nn.Module):
    """Matched-capacity tanh-squashed Gaussian policy and value function."""

    def __init__(
        self,
        model_input_size: int,
        action_size: int,
        hidden_sizes: tuple[int, ...],
        initial_log_std: float,
    ) -> None:
        super().__init__()
        if type(model_input_size) is not int or type(action_size) is not int or model_input_size < 1 or action_size < 1:
            raise ValueError("model dimensions must be positive integers")
        if not isinstance(hidden_sizes, tuple) or not hidden_sizes:
            raise ValueError("hidden_sizes must be a non-empty tuple")
        widths = (model_input_size,) + hidden_sizes

        def network(output_size: int) -> nn.Sequential:
            layers: list[nn.Module] = []
            for source, target in zip(widths[:-1], widths[1:]):
                layers.extend((nn.Linear(source, target), nn.Tanh()))
            layers.append(nn.Linear(widths[-1], output_size))
            return nn.Sequential(*layers)

        self.actor = network(action_size)
        self.critic = network(1)
        self.log_std = nn.Parameter(torch.full((action_size,), float(initial_log_std)))
        self.model_input_size = model_input_size
        self.action_size = action_size
        self._reset_parameters()

    def _reset_parameters(self) -> None:
        for module in self.modules():
            if isinstance(module, nn.Linear):
                nn.init.orthogonal_(module.weight, math.sqrt(2.0))
                nn.init.zeros_(module.bias)
        nn.init.orthogonal_(self.actor[-1].weight, 0.01)
        nn.init.orthogonal_(self.critic[-1].weight, 1.0)

    def _validate(self, observation: torch.Tensor) -> None:
        if not isinstance(observation, torch.Tensor) or observation.ndim != 2 or observation.shape[1] != self.model_input_size:
            raise ValueError(f"normalized observation must have shape [N,{self.model_input_size}]")
        if not torch.is_floating_point(observation) or not torch.isfinite(observation).all():
            raise ValueError("normalized observation must be finite floating point")

    def distribution_and_value(self, observation: torch.Tensor) -> tuple[Normal, torch.Tensor]:
        self._validate(observation)
        mean = self.actor(observation)
        std = self.log_std.clamp(-10.0, 2.0).exp().expand_as(mean)
        return Normal(mean, std), self.critic(observation).squeeze(-1)

    @staticmethod
    def _squashed_log_probability(distribution: Normal, raw_action: torch.Tensor) -> torch.Tensor:
        action = torch.tanh(raw_action)
        correction = torch.log((1.0 - action.square()).clamp_min(1.0e-6))
        return (distribution.log_prob(raw_action) - correction).sum(-1)

    def sample(self, observation: torch.Tensor) -> tuple[torch.Tensor, torch.Tensor, torch.Tensor, torch.Tensor]:
        distribution, value = self.distribution_and_value(observation)
        raw_action = distribution.rsample()
        action = torch.tanh(raw_action)
        log_probability = self._squashed_log_probability(distribution, raw_action)
        return action, raw_action, log_probability, value

    def deterministic(self, observation: torch.Tensor) -> torch.Tensor:
        distribution, _ = self.distribution_and_value(observation)
        return torch.tanh(distribution.mean)

    def evaluate_raw_action(
        self, observation: torch.Tensor, raw_action: torch.Tensor
    ) -> tuple[torch.Tensor, torch.Tensor, torch.Tensor]:
        distribution, value = self.distribution_and_value(observation)
        if not isinstance(raw_action, torch.Tensor) or raw_action.shape != (observation.shape[0], self.action_size):
            raise ValueError("raw_action has an incompatible shape")
        if not torch.isfinite(raw_action).all():
            raise ValueError("raw_action must be finite")
        log_probability = self._squashed_log_probability(distribution, raw_action)
        entropy = distribution.entropy().sum(-1)
        return log_probability, entropy, value


def generalized_advantage_estimate(
    rewards: torch.Tensor,
    values: torch.Tensor,
    dones: torch.Tensor,
    next_value: torch.Tensor,
    gamma: float,
    gae_lambda: float,
) -> tuple[torch.Tensor, torch.Tensor]:
    """Compute terminal-aware GAE for tensors shaped ``[time, env]``."""

    if any(not isinstance(item, torch.Tensor) or item.ndim != 2 for item in (rewards, values, dones)):
        raise ValueError("rewards, values, and dones must be rank-two tensors")
    if rewards.shape != values.shape or rewards.shape != dones.shape:
        raise ValueError("rollout tensor shapes must match")
    if not isinstance(next_value, torch.Tensor) or next_value.shape != rewards.shape[1:]:
        raise ValueError("next_value must contain one value per environment")
    if not torch.isfinite(rewards).all() or not torch.isfinite(values).all() or not torch.isfinite(next_value).all():
        raise ValueError("rollout values must be finite")
    if dones.dtype is not torch.bool:
        raise ValueError("dones must be boolean")
    gamma = _number(gamma, "gamma")
    gae_lambda = _number(gae_lambda, "gae_lambda")
    if not 0 <= gamma <= 1 or not 0 <= gae_lambda <= 1:
        raise ValueError("GAE coefficients must be in [0,1]")
    advantages = torch.zeros_like(rewards)
    running = torch.zeros_like(next_value)
    following_value = next_value
    for step in range(rewards.shape[0] - 1, -1, -1):
        continuing = (~dones[step]).to(rewards.dtype)
        delta = rewards[step] + gamma * continuing * following_value - values[step]
        running = delta + gamma * gae_lambda * continuing * running
        advantages[step] = running
        following_value = values[step]
    returns = advantages + values
    return advantages, returns


def ppo_update(
    model: ActorCritic,
    optimizer: torch.optim.Optimizer,
    observation: torch.Tensor,
    raw_action: torch.Tensor,
    old_log_probability: torch.Tensor,
    old_value: torch.Tensor,
    advantages: torch.Tensor,
    returns: torch.Tensor,
    config: PpoConfig,
) -> dict[str, float]:
    """Apply one bounded PPO update over one complete flattened rollout."""

    if type(config) is not PpoConfig or not isinstance(model, ActorCritic):
        raise TypeError("model/config types are invalid")
    batch_size = observation.shape[0]
    expected_vectors = (old_log_probability, old_value, advantages, returns)
    if observation.ndim != 2 or raw_action.shape != (batch_size, config.action_size):
        raise ValueError("PPO observations/actions have incompatible shapes")
    if any(not isinstance(value, torch.Tensor) or value.shape != (batch_size,) for value in expected_vectors):
        raise ValueError("PPO scalar batches have incompatible shapes")
    if batch_size != config.num_envs * config.rollout_steps:
        raise ValueError("PPO batch does not match the declared rollout budget")
    if any(not torch.isfinite(value).all() for value in (observation, raw_action, *expected_vectors)):
        raise ValueError("PPO batch contains non-finite values")
    standardized_advantage = (advantages - advantages.mean()) / advantages.std(unbiased=False).clamp_min(1.0e-8)
    totals = {name: 0.0 for name in ("policy_loss", "value_loss", "entropy", "approx_kl", "clip_fraction", "gradient_norm")}
    updates = 0
    stopped_early = False
    for _ in range(config.learning_epochs):
        permutation = torch.randperm(batch_size, device=observation.device)
        for start in range(0, batch_size, config.minibatch_size):
            index = permutation[start : start + config.minibatch_size]
            new_log_probability, entropy, value = model.evaluate_raw_action(observation[index], raw_action[index])
            log_ratio = new_log_probability - old_log_probability[index]
            ratio = log_ratio.exp()
            unclipped = ratio * standardized_advantage[index]
            clipped = ratio.clamp(1.0 - config.clip_ratio, 1.0 + config.clip_ratio) * standardized_advantage[index]
            policy_loss = -torch.minimum(unclipped, clipped).mean()
            value_delta = value - old_value[index]
            clipped_value = old_value[index] + value_delta.clamp(-config.clip_ratio, config.clip_ratio)
            value_loss = 0.5 * torch.maximum(
                (value - returns[index]).square(), (clipped_value - returns[index]).square()
            ).mean()
            entropy_mean = entropy.mean()
            loss = policy_loss + config.value_loss_coefficient * value_loss - config.entropy_coefficient * entropy_mean
            if not torch.isfinite(loss):
                raise RuntimeError("PPO loss became non-finite")
            optimizer.zero_grad(set_to_none=True)
            loss.backward()
            gradient_norm = torch.nn.utils.clip_grad_norm_(model.parameters(), config.max_grad_norm)
            if not torch.isfinite(gradient_norm):
                raise RuntimeError("PPO gradient norm became non-finite")
            optimizer.step()
            with torch.no_grad():
                approximate_kl = (old_log_probability[index] - new_log_probability).mean()
                clip_fraction = ((ratio - 1.0).abs() > config.clip_ratio).float().mean()
            for name, value in (
                ("policy_loss", policy_loss), ("value_loss", value_loss),
                ("entropy", entropy_mean), ("approx_kl", approximate_kl),
                ("clip_fraction", clip_fraction), ("gradient_norm", gradient_norm),
            ):
                totals[name] += float(value.detach().item())
            updates += 1
            if approximate_kl > 1.5 * config.target_kl:
                stopped_early = True
                break
        if stopped_early:
            break
    if updates == 0:
        raise RuntimeError("PPO performed no optimizer updates")
    result = {name: value / updates for name, value in totals.items()}
    result["optimizer_steps"] = float(updates)
    result["stopped_early"] = float(stopped_early)
    result["explained_variance"] = float(
        (1.0 - (returns - old_value).var(unbiased=False) / returns.var(unbiased=False).clamp_min(1.0e-8)).item()
    )
    if any(not math.isfinite(value) for value in result.values()):
        raise RuntimeError("PPO metrics became non-finite")
    return result


_CHECKPOINT_FIELDS = {
    "schema_version", "algorithm", "observation_mode", "observation_names",
    "observation_size", "model_input_size", "action_size", "hidden_sizes",
    "state_dict", "seed", "completed_updates", "total_environment_steps",
    "training_config", "training_config_hash", "environment_config_hash",
    "git_commit", "runtime_versions",
}


def load_policy_checkpoint(
    path: str | Path, *, map_location: str | torch.device = "cpu"
) -> tuple[ActorCritic, dict[str, Any]]:
    """Strictly load a P/B checkpoint using Torch's weights-only unpickler."""

    try:
        payload = torch.load(Path(path), map_location=map_location, weights_only=True)
    except (OSError, RuntimeError, EOFError, pickle.UnpicklingError) as exc:
        raise ValueError(f"cannot load policy checkpoint: {exc}") from exc
    if type(payload) is not dict or set(payload) != _CHECKPOINT_FIELDS:
        raise ValueError("policy checkpoint fields do not match schema version 1")
    if payload["schema_version"] != 1 or payload["algorithm"] not in {"P", "B"}:
        raise ValueError("unsupported policy checkpoint schema or algorithm")
    config = PpoConfig.from_mapping(payload["training_config"])
    expected_layout = ObservationLayout.for_mode(config.observation_mode)
    exact_metadata = {
        "observation_mode": config.observation_mode,
        "observation_size": config.observation_size,
        "model_input_size": config.model_input_size,
        "action_size": config.action_size,
        "hidden_sizes": list(config.hidden_sizes),
        "observation_names": list(expected_layout.names),
        "seed": config.seed,
        "total_environment_steps": config.total_environment_steps,
    }
    for name, expected in exact_metadata.items():
        if payload[name] != expected:
            raise ValueError(f"policy checkpoint metadata mismatch: {name}")
    if type(payload["completed_updates"]) is not int or payload["completed_updates"] != config.training_updates:
        raise ValueError("checkpoint is not the declared completed training budget")
    for name in ("training_config_hash", "environment_config_hash"):
        value = payload[name]
        if type(value) is not str or len(value) != 64 or any(character not in "0123456789abcdef" for character in value):
            raise ValueError(f"checkpoint {name} is not a SHA-256 digest")
    commit = payload["git_commit"]
    if type(commit) is not str or len(commit) != 40 or any(character not in "0123456789abcdef" for character in commit):
        raise ValueError("checkpoint git_commit is not a full Git hash")
    if type(payload["runtime_versions"]) is not dict or any(
        type(key) is not str or type(value) is not str or not value
        for key, value in payload["runtime_versions"].items()
    ):
        raise ValueError("checkpoint runtime_versions are invalid")
    if not isinstance(payload["state_dict"], Mapping) or not payload["state_dict"] or any(
        type(name) is not str or not isinstance(value, torch.Tensor)
        for name, value in payload["state_dict"].items()
    ):
        raise ValueError("checkpoint state_dict is invalid")
    model = ActorCritic(
        config.model_input_size,
        config.action_size,
        config.hidden_sizes,
        config.initial_log_std,
    ).to(map_location)
    try:
        model.load_state_dict(payload["state_dict"], strict=True)
    except RuntimeError as exc:
        raise ValueError(f"checkpoint state_dict is incompatible: {exc}") from exc
    if any(not torch.isfinite(parameter).all() for parameter in model.parameters()):
        raise ValueError("checkpoint contains non-finite policy parameters")
    model.eval()
    return model, payload
