"""Strict, Kit-free configuration for the Phase 8 lightweight world."""

from __future__ import annotations

from dataclasses import dataclass
import math
from pathlib import Path
from typing import Any, Mapping

import yaml
from yaml.resolver import BaseResolver


def _number(value: Any, name: str) -> float:
    if type(value) not in (int, float) or type(value) is bool:
        raise ValueError(f"{name} must be numeric")
    try:
        value = float(value)
    except (OverflowError, ValueError) as exc:
        raise ValueError(f"{name} must be finite") from exc
    if not math.isfinite(value):
        raise ValueError(f"{name} must be finite")
    return value


def _integer(value: Any, name: str) -> int:
    if type(value) is not int or value < 0:
        raise ValueError(f"{name} must be a non-negative integer")
    return value


def _bounded(value: float, name: str, lower: float, upper: float) -> None:
    if not lower <= value <= upper:
        raise ValueError(f"{name} must be in [{lower}, {upper}]")


@dataclass(frozen=True, slots=True)
class RlEnvironmentConfig:
    """All values are SI/ENU unless a field explicitly says otherwise.

    ``point`` deliberately has no covariance feature.  ``belief`` appends the
    declared filter-summary terms for the later Phase 10 belief policy, rather
    than silently changing the point-policy contract.
    """

    seed: int = 17
    num_envs: int = 64
    episode_length_s: float = 20.0
    sim_dt_s: float = 1.0 / 120.0
    decimation: int = 4
    env_spacing_m: float = 5.0
    observation_mode: str = "point"
    max_action_speed_mps: float = 1.2
    local_goal_horizon_s: float = 0.65
    mass_kg: float = 0.030
    gravity_mps2: float = 9.81
    drone_radius_m: float = 0.06
    obstacle_radius_m: float = 0.30
    collision_margin_m: float = 0.05
    safety_clearance_m: float = 0.70
    start_goal_radius_m: float = 1.5
    goal_tolerance_m: float = 0.18
    wind_force_n: float = 0.035
    gust_period_s: float = 2.5
    position_noise_std_m: float = 0.025
    velocity_noise_std_mps: float = 0.035
    range_noise_std_m: float = 0.02
    gyro_noise_std_rps: float = 0.004
    flow_dropout_probability: float = 0.08
    gnss_denial_probability: float = 0.45
    gnss_denial_min_s: float = 2.0
    gnss_denial_max_s: float = 6.0
    flow_degraded_quality: float = 0.35
    max_curriculum_level: int = 2
    reward_progress: float = 2.0
    reward_goal: float = 8.0
    reward_collision: float = -10.0
    reward_safety: float = -0.25
    reward_control: float = -0.03
    reward_time: float = -0.04
    reward_uncertainty: float = -0.10
    max_vram_mib: int = 7168
    benchmark_min_envs: int = 8
    benchmark_max_envs: int = 256

    def __post_init__(self) -> None:
        for name in ("seed", "num_envs", "decimation", "max_curriculum_level", "max_vram_mib", "benchmark_min_envs", "benchmark_max_envs"):
            object.__setattr__(self, name, _integer(getattr(self, name), name))
        if self.seed > 2_000_000_000:
            raise ValueError("seed exceeds the stateless sampler bound")
        if not 1 <= self.num_envs <= 4096 or not 1 <= self.decimation <= 64 or not 1 <= self.max_curriculum_level <= 10:
            raise ValueError("num_envs, decimation, and max_curriculum_level are out of bounds")
        for name in (
            "episode_length_s", "sim_dt_s", "env_spacing_m", "max_action_speed_mps", "local_goal_horizon_s",
            "mass_kg", "gravity_mps2", "drone_radius_m", "obstacle_radius_m", "collision_margin_m", "safety_clearance_m",
            "start_goal_radius_m", "goal_tolerance_m", "wind_force_n", "gust_period_s", "position_noise_std_m",
            "velocity_noise_std_mps", "range_noise_std_m", "gyro_noise_std_rps", "flow_dropout_probability", "gnss_denial_probability",
            "gnss_denial_min_s", "gnss_denial_max_s", "flow_degraded_quality", "reward_progress", "reward_goal",
            "reward_collision", "reward_safety", "reward_control", "reward_time", "reward_uncertainty",
        ):
            object.__setattr__(self, name, _number(getattr(self, name), name))
        if self.observation_mode not in {"point", "belief"}:
            raise ValueError("observation_mode must be 'point' or 'belief'")
        bounds = {
            "episode_length_s": (0.1, 3600.0),
            "sim_dt_s": (1.0e-5, 0.1),
            "env_spacing_m": (1.0, 100.0),
            "max_action_speed_mps": (0.01, 20.0),
            "local_goal_horizon_s": (0.01, 10.0),
            "mass_kg": (1.0e-4, 10.0),
            "gravity_mps2": (1.0, 30.0),
            "drone_radius_m": (0.001, 2.0),
            "obstacle_radius_m": (0.01, 10.0),
            "collision_margin_m": (0.0, 2.0),
            "safety_clearance_m": (0.001, 5.0),
            "start_goal_radius_m": (0.1, 40.0),
            "goal_tolerance_m": (0.001, 5.0),
            "wind_force_n": (0.0, 10.0),
            "gust_period_s": (0.05, 3600.0),
            "position_noise_std_m": (0.0, 10.0),
            "velocity_noise_std_mps": (0.0, 10.0),
            "range_noise_std_m": (0.0, 10.0),
            "gyro_noise_std_rps": (0.0, 100.0),
        }
        for name, (lower, upper) in bounds.items():
            _bounded(getattr(self, name), name, lower, upper)
        if self.start_goal_radius_m <= self.goal_tolerance_m:
            raise ValueError("start_goal_radius_m must exceed goal_tolerance_m")
        if self.safety_clearance_m <= self.collision_margin_m:
            raise ValueError("safety_clearance_m must exceed collision_margin_m")
        # Starts and goals are sampled at >= 0.8R around the environment
        # origin.  The replicated obstacle is centred 0.55 m from that origin.
        minimum_obstacle_separation = 0.8 * self.start_goal_radius_m - 0.55
        required_separation = self.obstacle_radius_m + self.drone_radius_m + self.collision_margin_m
        if minimum_obstacle_separation <= required_separation:
            raise ValueError("start/goal geometry can overlap the obstacle")
        if 0.45 * self.env_spacing_m <= self.start_goal_radius_m + self.drone_radius_m + self.collision_margin_m:
            raise ValueError("environment spacing is too small for the sampled start/goal region")
        if self.wind_force_n < 0 or any(getattr(self, name) < 0 for name in ("position_noise_std_m", "velocity_noise_std_mps", "range_noise_std_m", "gyro_noise_std_rps")):
            raise ValueError("wind magnitude and sensor noise standard deviations must be non-negative")
        if not (0 <= self.flow_dropout_probability <= 1 and 0 <= self.gnss_denial_probability <= 1 and 0 < self.flow_degraded_quality <= 1):
            raise ValueError("fault probabilities and flow quality are out of range")
        if not (0 < self.gnss_denial_min_s <= self.gnss_denial_max_s and self.gnss_denial_max_s + 0.5 <= self.episode_length_s):
            raise ValueError("GNSS denial interval is not representable in an episode")
        if not (0 < self.benchmark_min_envs <= self.benchmark_max_envs <= 4096 and 0 < self.max_vram_mib <= 7168):
            raise ValueError("benchmark resource bounds are invalid")
        if not (self.reward_progress > 0 and self.reward_goal > 0 and self.reward_collision < 0 and self.reward_safety <= 0 and self.reward_control <= 0 and self.reward_time < 0 and self.reward_uncertainty <= 0):
            raise ValueError("reward signs must reward progress/goal and penalize collision, refusal time, and effort")
        if any(abs(getattr(self, name)) > 1.0e6 for name in ("reward_progress", "reward_goal", "reward_collision", "reward_safety", "reward_control", "reward_time", "reward_uncertainty")):
            raise ValueError("reward magnitudes exceed the finite audit bound")
        policy_dt = self.policy_dt_s
        ratio = self.episode_length_s / policy_dt
        if not math.isfinite(policy_dt) or policy_dt <= 0 or policy_dt > self.episode_length_s or not math.isfinite(ratio) or ratio > 100_000:
            raise ValueError("policy timestep is not representable")
        if self.reward_time * math.ceil(ratio) >= self.reward_collision:
            raise ValueError("full-episode refusal must be worse than collision")

    @property
    def policy_dt_s(self) -> float:
        return self.sim_dt_s * self.decimation

    @property
    def max_episode_steps(self) -> int:
        ratio = self.episode_length_s / self.policy_dt_s
        if not math.isfinite(ratio) or ratio <= 0 or ratio > 100_000:
            raise ValueError("max episode steps is not representable")
        return math.ceil(ratio)

    @classmethod
    def from_mapping(cls, data: Mapping[str, Any]) -> "RlEnvironmentConfig":
        if not isinstance(data, Mapping) or any(type(key) is not str for key in data):
            raise ValueError("RL environment configuration must be a string-keyed mapping")
        unknown = set(data) - set(cls.__dataclass_fields__)
        if unknown:
            raise ValueError(f"unknown RL environment fields: {sorted(unknown)}")
        return cls(**dict(data))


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
            raise ValueError("RL YAML mapping keys must be hashable") from exc
    return result


_UniqueKeyLoader.add_constructor(BaseResolver.DEFAULT_MAPPING_TAG, _unique_mapping)


def load_rl_environment_config(path: str | Path) -> RlEnvironmentConfig:
    with Path(path).open(encoding="utf-8") as stream:
        data = yaml.load(stream, Loader=_UniqueKeyLoader)
    return RlEnvironmentConfig.from_mapping(data)
