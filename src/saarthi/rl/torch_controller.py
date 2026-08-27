"""Torch port of the validated geometric body-wrench controller.

The port is deliberately transparent and has a scalar parity test against
``GeometricPositionController``.  It accepts high-level local targets and
never exposes raw motor actions to a policy.
"""

from __future__ import annotations

from dataclasses import dataclass
import math
import torch


@dataclass(frozen=True, slots=True)
class TorchControlGains:
    position_kp: tuple[float, float, float] = (1.55, 1.55, 2.20)
    velocity_kd: tuple[float, float, float] = (1.75, 1.75, 1.65)
    attitude_kp: tuple[float, float, float] = (0.0070, 0.0070, 0.0035)
    angular_kd: tuple[float, float, float] = (0.0014, 0.0014, 0.0008)
    max_horizontal_accel_mps2: float = 1.8
    max_thrust_ratio: float = 1.9
    max_moment_nm: tuple[float, float, float] = (0.010, 0.010, 0.006)
    gravity_mps2: float = 9.81

    def __post_init__(self) -> None:
        for name in ("position_kp", "velocity_kd", "attitude_kp", "angular_kd", "max_moment_nm"):
            values = getattr(self, name)
            if not isinstance(values, tuple) or len(values) != 3 or any(type(value) not in (int, float) or type(value) is bool or not math.isfinite(float(value)) or not 0 <= float(value) <= 1e6 for value in values):
                raise ValueError(f"{name} must be three finite non-negative gains")
        for name in ("max_horizontal_accel_mps2", "max_thrust_ratio", "gravity_mps2"):
            value = getattr(self, name)
            if type(value) not in (int, float) or type(value) is bool or not math.isfinite(float(value)) or not 0 < float(value) <= 1e6:
                raise ValueError(f"{name} must be finite and positive")


def _as(values: tuple[float, float, float], ref: torch.Tensor) -> torch.Tensor:
    return torch.tensor(values, dtype=ref.dtype, device=ref.device)


def _quat_matrix(quaternion_wxyz: torch.Tensor) -> torch.Tensor:
    norm = torch.linalg.vector_norm(quaternion_wxyz, dim=-1, keepdim=True)
    identity = torch.zeros_like(quaternion_wxyz)
    identity[:, 0] = 1.0
    q = torch.where(norm < 1e-9, identity, quaternion_wxyz / norm.clamp_min(1e-9))
    w, x, y, z = q.unbind(dim=-1)
    return torch.stack((
        1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w),
        2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w),
        2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y),
    ), dim=-1).reshape(-1, 3, 3)


def _normalize_like_scalar(value: torch.Tensor) -> torch.Tensor:
    """Mirror ``control.controller._normalize`` including its zero fallback."""

    norm = torch.linalg.vector_norm(value, dim=-1, keepdim=True)
    fallback = torch.zeros_like(value)
    fallback[:, 2] = 1.0
    return torch.where(norm < 1e-9, fallback, value / norm.clamp_min(1e-12))


def compute_geometric_wrench(
    position_enu_m: torch.Tensor,
    velocity_enu_mps: torch.Tensor,
    quaternion_wxyz: torch.Tensor,
    angular_velocity_body_rps: torch.Tensor,
    target_enu_m: torch.Tensor,
    mass_kg: float | torch.Tensor,
    gains: TorchControlGains = TorchControlGains(),
) -> tuple[torch.Tensor, torch.Tensor]:
    """Return aggregate body thrust ``[N]`` and moments ``[N,3]`` in SI."""

    tensors = (position_enu_m, velocity_enu_mps, quaternion_wxyz, angular_velocity_body_rps, target_enu_m)
    if type(gains) is not TorchControlGains:
        raise TypeError("gains must be TorchControlGains")
    if any(not isinstance(value, torch.Tensor) or value.ndim != 2 for value in tensors):
        raise ValueError("controller inputs must be rank-two Torch tensors")
    n = position_enu_m.shape[0]
    if n < 1 or any(value.shape[0] != n for value in tensors) or any(value.shape[-1] != 3 for value in (position_enu_m, velocity_enu_mps, angular_velocity_body_rps, target_enu_m)) or quaternion_wxyz.shape[-1] != 4:
        raise ValueError("controller tensor shapes are incompatible")
    if any(not torch.is_floating_point(value) for value in tensors):
        raise ValueError("controller tensors must use a floating-point dtype")
    if any(value.device != position_enu_m.device or value.dtype != position_enu_m.dtype for value in tensors):
        raise ValueError("controller tensors must share one device and dtype")
    if not torch.isfinite(torch.cat((position_enu_m, velocity_enu_mps, quaternion_wxyz, angular_velocity_body_rps, target_enu_m), dim=-1)).all():
        raise ValueError("controller inputs must be finite")
    if torch.cat((position_enu_m, velocity_enu_mps, quaternion_wxyz, angular_velocity_body_rps, target_enu_m), dim=-1).abs().max() > 1e6:
        raise ValueError("controller inputs exceed the finite representable safety bound")
    error = target_enu_m - position_enu_m
    acceleration = _as(gains.position_kp, position_enu_m) * error - _as(gains.velocity_kd, position_enu_m) * velocity_enu_mps
    horizontal = torch.linalg.vector_norm(acceleration[:, :2], dim=-1, keepdim=True)
    scale = (gains.max_horizontal_accel_mps2 / horizontal.clamp_min(1e-12)).clamp(max=1.0)
    acceleration = torch.cat((acceleration[:, :2] * scale, acceleration[:, 2:]), dim=-1)
    desired_force = acceleration + torch.tensor((0.0, 0.0, gains.gravity_mps2), dtype=position_enu_m.dtype, device=position_enu_m.device)
    desired_b3 = _normalize_like_scalar(desired_force)
    heading = torch.tensor((1.0, 0.0, 0.0), dtype=position_enu_m.dtype, device=position_enu_m.device).expand_as(desired_b3)
    desired_b2 = _normalize_like_scalar(torch.linalg.cross(desired_b3, heading, dim=-1))
    # This check is intentionally retained even though the scalar normalizer's
    # zero fallback makes it normally false; parity matters more than elegance.
    fallback = torch.tensor((0.0, 1.0, 0.0), dtype=position_enu_m.dtype, device=position_enu_m.device).expand_as(desired_b2)
    desired_b2 = torch.where(torch.linalg.vector_norm(desired_b2, dim=-1, keepdim=True) < 1e-6, fallback, desired_b2)
    desired_b1 = torch.linalg.cross(desired_b2, desired_b3, dim=-1)
    desired_rotation = torch.stack((desired_b1, desired_b2, desired_b3), dim=-1)
    rotation = _quat_matrix(quaternion_wxyz)
    rdt_r = desired_rotation.transpose(1, 2) @ rotation
    attitude_error = 0.5 * torch.stack((rdt_r[:, 2, 1] - rdt_r[:, 1, 2], rdt_r[:, 0, 2] - rdt_r[:, 2, 0], rdt_r[:, 1, 0] - rdt_r[:, 0, 1]), dim=-1)
    moment = -_as(gains.attitude_kp, position_enu_m) * attitude_error - _as(gains.angular_kd, position_enu_m) * angular_velocity_body_rps
    max_moment = _as(gains.max_moment_nm, position_enu_m)
    moment = torch.maximum(-max_moment, torch.minimum(max_moment, moment))
    current_b3 = rotation[:, :, 2]
    if isinstance(mass_kg, torch.Tensor):
        mass = mass_kg.to(dtype=position_enu_m.dtype, device=position_enu_m.device).reshape(-1)
    else:
        if type(mass_kg) not in (int, float) or type(mass_kg) is bool:
            raise ValueError("mass_kg must be numeric")
        try:
            scalar_mass = float(mass_kg)
        except (OverflowError, ValueError) as exc:
            raise ValueError("mass_kg must be finite and representable") from exc
        mass = torch.full((n,), scalar_mass, dtype=position_enu_m.dtype, device=position_enu_m.device)
    if mass.numel() != n or not torch.isfinite(mass).all() or (mass <= 0).any() or (mass > 1.0e6).any():
        raise ValueError("mass_kg must be finite, positive, bounded, and one per environment")
    thrust = mass * torch.sum(desired_force * current_b3, dim=-1)
    thrust = torch.minimum(thrust.clamp_min(0.0), gains.max_thrust_ratio * mass * gains.gravity_mps2)
    if not torch.isfinite(thrust).all() or not torch.isfinite(moment).all():
        raise ValueError("controller derived wrench is not finite")
    return thrust, moment
