"""Laptop-light Phase 8 reinforcement-learning environment primitives.

Only the Torch surrogate/configuration API is imported here.  The Isaac Lab
adapter intentionally lives in :mod:`saarthi.rl.isaac_env` and must be loaded
only after ``AppLauncher`` has created a Kit application.
"""

from .config import RlEnvironmentConfig, load_rl_environment_config
from .torch_controller import TorchControlGains, compute_geometric_wrench
from .frames import quaternion_xyzw_to_wxyz
from .vector_env import ObservationLayout, VectorizedNavigationCore

__all__ = [
    "ObservationLayout",
    "RlEnvironmentConfig",
    "TorchControlGains",
    "VectorizedNavigationCore",
    "compute_geometric_wrench",
    "quaternion_xyzw_to_wxyz",
    "load_rl_environment_config",
]
