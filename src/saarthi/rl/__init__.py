"""Laptop-light Phase 8 reinforcement-learning environment primitives.

Only the Torch surrogate/configuration API is imported here.  The Isaac Lab
adapter intentionally lives in :mod:`saarthi.rl.isaac_env` and must be loaded
only after ``AppLauncher`` has created a Kit application.
"""

from .config import RlEnvironmentConfig, load_rl_environment_config
from .torch_controller import TorchControlGains, compute_geometric_wrench
from .frames import quaternion_xyzw_to_wxyz
from .vector_env import ObservationLayout, VectorizedNavigationCore
from .ppo import (
    ActorCritic,
    PpoConfig,
    generalized_advantage_estimate,
    load_policy_checkpoint,
    load_ppo_config,
    normalize_policy_observation,
    ppo_update,
)

__all__ = [
    "ObservationLayout",
    "ActorCritic",
    "PpoConfig",
    "RlEnvironmentConfig",
    "TorchControlGains",
    "VectorizedNavigationCore",
    "compute_geometric_wrench",
    "generalized_advantage_estimate",
    "load_policy_checkpoint",
    "load_ppo_config",
    "normalize_policy_observation",
    "ppo_update",
    "quaternion_xyzw_to_wxyz",
    "load_rl_environment_config",
]
