"""Deterministic, Kit-free signal contract for the Phase 8 RL world.

This is a point-mass force surrogate, not a replacement for PhysX. It uses
controller-derived force and physical wind force, so pure tests exercise the
same high-level action/sensor/reward contract as the Kit adapter.
"""
from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Iterable
import torch

from .config import RlEnvironmentConfig
from .torch_controller import TorchControlGains, compute_geometric_wrench
from .ekf import predict_update


def curriculum_difficulty(level: int, max_level: int) -> float:
    """Map the inclusive curriculum levels onto an exact ``[0, 1]`` scale."""

    if type(level) is not int or type(max_level) is not int or max_level < 1 or not 0 <= level <= max_level:
        raise ValueError("curriculum level is out of bounds")
    return level / max_level


def curriculum_goal_separation_rad(level: int, max_level: int) -> float:
    """Increase start/goal crossing difficulty from 60 to 180 degrees."""

    return math.pi * (1.0 / 3.0 + 2.0 / 3.0 * curriculum_difficulty(level, max_level))


@dataclass(frozen=True, slots=True)
class ObservationLayout:
    mode: str
    names: tuple[str, ...]

    @classmethod
    def for_mode(cls, mode: str) -> "ObservationLayout":
        point = (
            "estimated_position_enu_x_m", "estimated_position_enu_y_m", "estimated_position_enu_z_m",
            "estimated_velocity_enu_x_mps", "estimated_velocity_enu_y_mps", "estimated_velocity_enu_z_mps",
            "goal_relative_enu_x_m", "goal_relative_enu_y_m", "goal_relative_enu_z_m",
            "flow_velocity_enu_x_mps", "flow_velocity_enu_y_mps", "range_m", "gnss_available",
            "gyro_body_x_rps", "gyro_body_y_rps", "gyro_body_z_rps",
            "projected_gravity_body_x", "projected_gravity_body_y", "projected_gravity_body_z",
            "obstacle_relative_enu_x_m", "obstacle_relative_enu_y_m", "obstacle_relative_enu_z_m",
            "obstacle_clearance_m", "recent_action_x", "recent_action_y", "recent_action_z",
            "flow_quality", "episode_fraction",
        )
        if mode == "point": return cls(mode, point)
        if mode == "belief": return cls(mode, point + ("belief_position_trace_m2", "belief_position_std_x_m", "belief_position_std_y_m", "belief_position_std_z_m"))
        raise ValueError("unknown observation mode")

    @property
    def size(self) -> int: return len(self.names)

    def slice_for(self, *names: str) -> slice:
        indexes = [self.names.index(name) for name in names]
        if indexes != list(range(indexes[0], indexes[0] + len(indexes))): raise ValueError("requested fields are not contiguous")
        return slice(indexes[0], indexes[-1] + 1)


@dataclass(frozen=True, slots=True)
class StepResult:
    observation: torch.Tensor
    reward: torch.Tensor
    terminated: torch.Tensor
    truncated: torch.Tensor
    reward_terms: dict[str, torch.Tensor]
    info: dict[str, torch.Tensor]


class VectorizedNavigationCore:
    """Order-independent reset/step core; truth is private and never observed.

    The stateless sampler key is ``(seed, env id, episode, step, field)``.
    Thus partial-reset order, environment count, and repeated observations do
    not perturb another environment. Truth only feeds sensor products, force
    integration and evaluator-labelled diagnostics.
    """
    def __init__(
        self,
        config: RlEnvironmentConfig,
        *,
        device: str | torch.device = "cpu",
        gnss_denial_intervals_s: tuple[tuple[float, float], ...] | None = None,
    ) -> None:
        if type(config) is not RlEnvironmentConfig: raise TypeError("config must be RlEnvironmentConfig")
        self.config, self.device, self.num_envs = config, torch.device(device), config.num_envs
        if gnss_denial_intervals_s is not None:
            if type(gnss_denial_intervals_s) is not tuple:
                raise ValueError("GNSS denial intervals must be a tuple")
            previous_end = -math.inf
            for interval in gnss_denial_intervals_s:
                if (
                    type(interval) is not tuple
                    or len(interval) != 2
                    or any(type(value) not in (int, float) or type(value) is bool for value in interval)
                ):
                    raise ValueError("GNSS denial intervals must contain numeric pairs")
                start, end = (float(value) for value in interval)
                if (
                    not math.isfinite(start)
                    or not math.isfinite(end)
                    or start < 0.0
                    or start >= end
                    or end > config.episode_length_s
                    or start < previous_end
                ):
                    raise ValueError("GNSS denial intervals must be finite, ordered, and disjoint")
                previous_end = end
        self.gnss_denial_intervals_s = gnss_denial_intervals_s
        self.layout, self.curriculum_level = ObservationLayout.for_mode(config.observation_mode), 0
        n, d = config.num_envs, self.device
        self._env_ids = torch.arange(n, dtype=torch.long, device=d); self._episode = torch.full((n,), -1, dtype=torch.long, device=d); self._step = torch.zeros(n, dtype=torch.long, device=d)
        self._truth_position = torch.zeros(n, 3, device=d); self._truth_velocity = torch.zeros(n, 3, device=d); self._truth_quaternion = torch.zeros(n, 4, device=d); self._truth_quaternion[:, 0] = 1.0; self._truth_angular_velocity = torch.zeros(n, 3, device=d)
        self._goal_position = torch.zeros(n, 3, device=d); self._truth_obstacle = torch.zeros(n, 3, device=d); self._texture_center = torch.zeros(n, 2, device=d); self._texture_radius = torch.ones(n, device=d); self._wind_base_force = torch.zeros(n, 3, device=d); self._gnss_start_s = torch.zeros(n, device=d); self._gnss_end_s = torch.zeros(n, device=d); self._time_s = torch.zeros(n, device=d)
        self._estimate_position = torch.zeros(n, 3, device=d); self._estimate_velocity = torch.zeros(n, 3, device=d); self._belief_variance = torch.full((n, 3), .04, device=d); self._belief_velocity_variance = torch.full((n, 3), .04, device=d); self._previous_distance = torch.zeros(n, device=d); self._last_action = torch.zeros(n, 3, device=d); self._last_wind_force = torch.zeros(n, 3, device=d)
        self._gnss_available = torch.ones(n, device=d); self._flow_quality = torch.ones(n, device=d); self._flow_measurement = torch.zeros(n, 2, device=d); self._range_measurement = torch.zeros(n, device=d); self._previous_range_measurement = torch.zeros(n, device=d); self._gyro_measurement = torch.zeros(n, 3, device=d); self._obstacle_relative_measurement = torch.zeros(n, 3, device=d); self._obstacle_clearance_measurement = torch.zeros(n, device=d)
        self.reset()

    def set_curriculum_level(self, level: int) -> None:
        curriculum_difficulty(level, self.config.max_curriculum_level)
        self.curriculum_level = level

    def _ids(self, env_ids: Iterable[int] | torch.Tensor | None) -> torch.Tensor:
        if env_ids is None: return self._env_ids
        ids = torch.as_tensor(env_ids, device=self.device, dtype=torch.long).reshape(-1)
        if ids.numel() == 0 or (ids < 0).any() or (ids >= self.num_envs).any() or ids.unique().numel() != ids.numel(): raise ValueError("env_ids must be unique valid non-empty indices")
        return ids

    def _uniform(self, ids: torch.Tensor, field: int, columns: int = 1) -> torch.Tensor:
        col = torch.arange(columns, dtype=torch.float64, device=self.device).unsqueeze(0)
        key = float(self.config.seed) * .1031 + ids.to(torch.float64).unsqueeze(1) * 17.123 + self._episode[ids].to(torch.float64).unsqueeze(1) * 43.71 + self._step[ids].to(torch.float64).unsqueeze(1) * 7.31 + field * 101.77 + col * 19.19
        hashed = torch.sin(key) * 43758.5453123
        return (hashed - torch.floor(hashed)).to(torch.float32)

    def _normal(self, ids: torch.Tensor, field: int, columns: int = 1) -> torch.Tensor:
        values = self._uniform(ids, field, columns * 2)
        return torch.sqrt((-2 * torch.log(values[:, :columns].clamp_min(1e-7))).clamp_min(0)) * torch.cos(2 * math.pi * values[:, columns:])

    def reset(self, env_ids: Iterable[int] | torch.Tensor | None = None) -> torch.Tensor:
        ids = self._ids(env_ids)
        count = ids.numel()
        self._episode[ids] += 1; self._step[ids] = 0
        start_angle = 2 * math.pi * self._uniform(ids, 1)
        start_radius = self.config.start_goal_radius_m * (.8 + .2 * self._uniform(ids, 2))
        start_xy = torch.cat((start_radius * torch.cos(start_angle), start_radius * torch.sin(start_angle)), -1)
        start_z = .65 + .30 * self._uniform(ids, 3)
        self._truth_position[ids] = torch.cat((start_xy, start_z), -1)
        difficulty = curriculum_difficulty(self.curriculum_level, self.config.max_curriculum_level)
        separation = curriculum_goal_separation_rad(self.curriculum_level, self.config.max_curriculum_level)
        perturbation_scale = 0.1 + 0.9 * difficulty
        goal_angle = start_angle + separation + .6 * perturbation_scale * (self._uniform(ids, 4) - .5)
        goal_radius = self.config.start_goal_radius_m * (.8 + .2 * self._uniform(ids, 5))
        self._goal_position[ids] = torch.cat((goal_radius * torch.cos(goal_angle), goal_radius * torch.sin(goal_angle), .65 + .30 * self._uniform(ids, 6)), -1)
        self._truth_obstacle[ids] = torch.tensor((.55, 0., .65), device=self.device).expand(count, 3)
        self._texture_center[ids] = self._goal_position[ids, :2] + self._normal(ids, 7, 2) * .30; self._texture_radius[ids] = .65 + .45 * self._uniform(ids, 8).squeeze(-1)
        wind_direction = self._normal(ids, 9, 2); wind_direction /= torch.linalg.vector_norm(wind_direction, dim=-1, keepdim=True).clamp_min(1e-9)
        wind_magnitude = self.config.wind_force_n * difficulty * (.3 + .7 * self._uniform(ids, 14))
        self._wind_base_force[ids] = torch.cat((wind_direction * wind_magnitude, torch.zeros(count, 1, device=self.device)), -1)
        interval = self.config.gnss_denial_min_s + (self.config.gnss_denial_max_s - self.config.gnss_denial_min_s) * self._uniform(ids, 10).squeeze(-1); starts = .5 + (self.config.episode_length_s - interval - .5) * self._uniform(ids, 11).squeeze(-1); active = self._uniform(ids, 12).squeeze(-1) < self.config.gnss_denial_probability * difficulty
        self._gnss_start_s[ids] = torch.where(active, starts, torch.full_like(starts, self.config.episode_length_s + 1)); self._gnss_end_s[ids] = self._gnss_start_s[ids] + interval
        self._truth_velocity[ids] = 0; self._truth_angular_velocity[ids] = 0; self._truth_quaternion[ids] = torch.tensor((1., 0., 0., 0.), device=self.device); self._time_s[ids] = 0
        self._estimate_position[ids] = self._truth_position[ids] + self._normal(ids, 13, 3) * self.config.position_noise_std_m; self._estimate_velocity[ids] = 0; self._belief_variance[ids] = self.config.position_noise_std_m ** 2; self._belief_velocity_variance[ids] = self.config.velocity_noise_std_mps ** 2; self._last_action[ids] = 0; self._last_wind_force[ids] = 0; self._previous_distance[ids] = torch.linalg.vector_norm(self._goal_position[ids] - self._truth_position[ids], dim=-1)
        self._acquire_sensors(ids)
        self._previous_range_measurement[ids] = self._range_measurement[ids]
        return self._observation()

    def _acquire_sensors(self, ids: torch.Tensor) -> None:
        if self.gnss_denial_intervals_s is None:
            denied = (
                (self._time_s[ids] >= self._gnss_start_s[ids])
                & (self._time_s[ids] < self._gnss_end_s[ids])
            )
        else:
            denied = torch.zeros(ids.numel(), dtype=torch.bool, device=self.device)
            for start_s, end_s in self.gnss_denial_intervals_s:
                denied |= (
                    (self._time_s[ids] >= start_s)
                    & (self._time_s[ids] < end_s)
                )
        self._gnss_available[ids] = (~denied).float()
        textured = torch.linalg.vector_norm(self._truth_position[ids, :2] - self._texture_center[ids], dim=-1) <= self._texture_radius[ids]
        difficulty = curriculum_difficulty(self.curriculum_level, self.config.max_curriculum_level)
        dropout = self._uniform(ids, 20).squeeze(-1) < self.config.flow_dropout_probability * difficulty
        valid = textured & ~dropout
        degradation = difficulty * self._uniform(ids, 25).squeeze(-1)
        quality = 1 - (1 - self.config.flow_degraded_quality) * degradation
        self._flow_quality[ids] = torch.where(valid, quality, torch.zeros_like(quality))
        noise_scale = self.config.velocity_noise_std_mps / self._flow_quality[ids].clamp_min(self.config.flow_degraded_quality)
        noisy_flow = self._truth_velocity[ids, :2] + self._normal(ids, 21, 2) * noise_scale[:, None]
        self._flow_measurement[ids] = torch.where(valid[:, None], noisy_flow, torch.zeros_like(noisy_flow)); self._range_measurement[ids] = (self._truth_position[ids, 2] + self._normal(ids, 22).squeeze(-1) * self.config.range_noise_std_m).clamp(0, 5)
        self._gyro_measurement[ids] = self._truth_angular_velocity[ids] + self._normal(ids, 26, 3) * self.config.gyro_noise_std_rps
        self._obstacle_relative_measurement[ids] = (self._truth_obstacle[ids] - self._truth_position[ids] + self._normal(ids, 23, 3) * self.config.position_noise_std_m).clamp(-5, 5)
        exact = torch.linalg.vector_norm(self._truth_position[ids] - self._truth_obstacle[ids], dim=-1) - self.config.obstacle_radius_m - self.config.drone_radius_m; self._obstacle_clearance_measurement[ids] = (exact + self._normal(ids, 24).squeeze(-1) * self.config.position_noise_std_m).clamp(-2, 5)

    def _observation(self) -> torch.Tensor:
        values = torch.cat((self._estimate_position, self._estimate_velocity, self._goal_position - self._estimate_position, self._flow_measurement, self._range_measurement[:, None], self._gnss_available[:, None], self._gyro_measurement, torch.tensor((0., 0., -1.), device=self.device).expand(self.num_envs, 3), self._obstacle_relative_measurement, self._obstacle_clearance_measurement[:, None], self._last_action, self._flow_quality[:, None], (self._time_s / self.config.episode_length_s).clamp(0, 1)[:, None]), -1)
        if self.layout.mode == "belief": values = torch.cat((values, self._belief_variance.sum(-1, keepdim=True), torch.sqrt(self._belief_variance.clamp_min(0))), -1)
        return values

    def step(self, action: torch.Tensor) -> StepResult:
        if not isinstance(action, torch.Tensor) or action.shape != (self.num_envs, 3) or not torch.isfinite(action).all(): raise ValueError(f"action must be finite with shape ({self.num_envs}, 3)")
        action = action.to(self.device, torch.float32).clamp(-1, 1); target = self._truth_position + action * self.config.max_action_speed_mps * self.config.local_goal_horizon_s
        thrust, moment = compute_geometric_wrench(self._truth_position, self._truth_velocity, self._truth_quaternion, self._truth_angular_velocity, target, self.config.mass_kg, TorchControlGains(gravity_mps2=self.config.gravity_mps2))
        direction = target - self._truth_position; direction[:, 2] += self.config.gravity_mps2 / max(1., 1.55 * self.config.local_goal_horizon_s); direction /= torch.linalg.vector_norm(direction, dim=-1, keepdim=True).clamp_min(1e-9)
        phase = 2 * math.pi * self._time_s / self.config.gust_period_s; wind = self._wind_base_force + torch.stack((.35 * self.config.wind_force_n * torch.sin(phase), .25 * self.config.wind_force_n * torch.cos(phase), torch.zeros_like(phase)), -1)
        # Point-mass force integration, never a wind coordinate edit.
        acceleration = (thrust[:, None] * direction + wind) / self.config.mass_kg - torch.tensor((0., 0., self.config.gravity_mps2), device=self.device); dt = self.config.policy_dt_s
        self._truth_velocity = ((self._truth_velocity + acceleration * dt) * 0.94).clamp(-4, 4); self._truth_position += self._truth_velocity * dt; self._truth_angular_velocity = (self._truth_angular_velocity + moment * (dt / .00002)).clamp(-20, 20); self._time_s += dt; self._step += 1; self._acquire_sensors(self._env_ids)
        range_velocity = ((self._range_measurement - self._previous_range_measurement) / dt).clamp(-3, 3)
        denied_velocity = torch.cat((self._flow_measurement, range_velocity[:, None]), -1)
        predicted = self._estimate_position + denied_velocity * dt
        gnss_measurement = self._truth_position + self._normal(self._env_ids, 30, 3) * self.config.position_noise_std_m
        gnss_velocity = self._truth_velocity + self._normal(self._env_ids, 31, 3) * self.config.velocity_noise_std_mps
        available = self._gnss_available[:, None].bool()
        self._estimate_position = torch.where(available, .85 * gnss_measurement + .15 * predicted, predicted)
        self._estimate_position[:, 2] = torch.where(self._gnss_available.bool(), self._estimate_position[:, 2], .7 * self._estimate_position[:, 2] + .3 * self._range_measurement)
        state = torch.cat((self._estimate_position, self._estimate_velocity), dim=-1)
        variance = torch.cat((self._belief_variance, self._belief_velocity_variance), dim=-1)
        state, variance = predict_update(
            state, variance, gnss_position=gnss_measurement, gnss_velocity=gnss_velocity,
            flow_velocity=self._flow_measurement, range_altitude=self._range_measurement,
            range_velocity=range_velocity,
            gnss_available=self._gnss_available, flow_quality=self._flow_quality,
            range_valid=torch.ones_like(self._gnss_available, dtype=torch.bool), dt=dt,
            position_noise_std_m=self.config.position_noise_std_m,
            velocity_noise_std_mps=self.config.velocity_noise_std_mps,
            range_noise_std_m=self.config.range_noise_std_m,
        )
        self._estimate_position, self._estimate_velocity = state[:, :3], state[:, 3:]
        self._belief_variance, self._belief_velocity_variance = variance[:, :3], variance[:, 3:]
        self._previous_range_measurement = self._range_measurement.clone()
        distance = torch.linalg.vector_norm(self._goal_position - self._truth_position, dim=-1); clearance = torch.linalg.vector_norm(self._truth_position - self._truth_obstacle, dim=-1) - self.config.obstacle_radius_m - self.config.drone_radius_m; collision = clearance <= self.config.collision_margin_m; goal = distance <= self.config.goal_tolerance_m; out = (self._truth_position[:, 2] < .08) | (self._truth_position[:, 2] > 2.5) | (torch.linalg.vector_norm(self._truth_position[:, :2], dim=-1) > self.config.env_spacing_m * .45)
        terms = {"progress": self.config.reward_progress * (self._previous_distance - distance), "goal": self.config.reward_goal * goal.float(), "collision": self.config.reward_collision * collision.float(), "boundary": self.config.reward_collision * out.float(), "safety": self.config.reward_safety * torch.relu(self.config.safety_clearance_m - clearance), "control": self.config.reward_control * action.square().mean(-1), "time": torch.full_like(distance, self.config.reward_time), "uncertainty": self.config.reward_uncertainty * self._belief_variance.sum(-1) * dt}
        self._previous_distance = distance; self._last_action = action; self._last_wind_force = wind
        return StepResult(self._observation(), torch.stack(tuple(terms.values())).sum(0), collision | goal | out, self._step >= self.config.max_episode_steps, terms, {"controller_thrust_n": thrust, "controller_moment_nm": moment, "applied_wind_force_n": wind, "sensor_gnss_available": self._gnss_available, "sensor_flow_quality": self._flow_quality, "evaluator_collision_clearance_m": clearance, "evaluator_distance_to_goal_m": distance})
