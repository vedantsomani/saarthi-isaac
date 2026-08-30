"""Small vectorized diagonal EKF used by both RL adapters.

The diagonal covariance is an intentional bounded approximation: every value is
still produced by explicit predict/update equations, never by an outage counter.
"""
from __future__ import annotations

import torch


def predict_update(
    state: torch.Tensor,
    variance: torch.Tensor,
    *,
    gnss_position: torch.Tensor,
    gnss_velocity: torch.Tensor,
    flow_velocity: torch.Tensor,
    range_altitude: torch.Tensor,
    range_velocity: torch.Tensor | None = None,
    gnss_available: torch.Tensor,
    flow_quality: torch.Tensor,
    range_valid: torch.Tensor,
    dt: float,
    position_noise_std_m: float,
    velocity_noise_std_mps: float,
    range_noise_std_m: float,
) -> tuple[torch.Tensor, torch.Tensor]:
    """Advance a six-state (position/velocity) diagonal EKF and assimilate sensors."""
    if state.ndim != 2 or state.shape[1] != 6 or variance.shape != state.shape:
        raise ValueError("state and variance must have shape (N, 6)")
    predicted = state.clone()
    predicted[:, :3] = state[:, :3] + state[:, 3:] * dt
    predicted_variance = variance.clone().clamp_min(1.0e-9)
    q_accel = max(1.0e-6, 0.35 ** 2)
    predicted_variance[:, :3] += dt * dt * predicted_variance[:, 3:] + q_accel * dt**4 / 4.0
    predicted_variance[:, 3:] += q_accel * dt * dt

    def update(index: int, measurement: torch.Tensor, noise: torch.Tensor, mask: torch.Tensor) -> None:
        innovation = measurement - predicted[:, index]
        r = noise.square().clamp_min(1.0e-9)
        gain = predicted_variance[:, index] / (predicted_variance[:, index] + r)
        active = mask.to(predicted.dtype)
        predicted[:, index] += active * gain * innovation
        predicted_variance[:, index] *= 1.0 - active * gain

    gnss_mask = gnss_available > 0.5
    for index in range(3):
        update(index, gnss_position[:, index], torch.full_like(gnss_available, position_noise_std_m), gnss_mask)
        update(index + 3, gnss_velocity[:, index], torch.full_like(gnss_available, velocity_noise_std_mps), gnss_mask)
    flow_mask = flow_quality > 0.0
    flow_noise = (velocity_noise_std_mps / flow_quality.clamp_min(0.05)).clamp_max(10.0)
    update(3, flow_velocity[:, 0], flow_noise, flow_mask)
    update(4, flow_velocity[:, 1], flow_noise, flow_mask)
    if range_velocity is not None:
        update(5, range_velocity, torch.full_like(gnss_available, velocity_noise_std_mps), torch.ones_like(gnss_available, dtype=torch.bool))
    update(2, range_altitude, torch.full_like(gnss_available, range_noise_std_m), range_valid)
    return predicted, predicted_variance.clamp(1.0e-9, 1.0e6)
