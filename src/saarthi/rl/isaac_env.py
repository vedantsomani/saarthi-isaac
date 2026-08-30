"""Kit-only Phase 8 Isaac Lab environment.

Import this module only after :class:`isaaclab.app.AppLauncher` has started
Kit. The policy controls a bounded ENU local goal; the deterministic geometric
controller remains below it and applies an aggregate physical body wrench to
a procedural, mass-matched rigid training body. The official Crazyflie plant
remains confined to the validated professor/evaluation path.
"""

from __future__ import annotations

import math

import torch
import warp as wp

import isaaclab.sim as sim_utils
from isaaclab.assets import AssetBaseCfg, RigidObjectCfg
from isaaclab.envs import DirectRLEnv, DirectRLEnvCfg
from isaaclab.scene import InteractiveSceneCfg
from isaaclab.sim import SimulationCfg
from isaaclab.utils.configclass import configclass

from .config import RlEnvironmentConfig
from .frames import quaternion_xyzw_to_wxyz
from .torch_controller import TorchControlGains, compute_geometric_wrench
from .ekf import predict_update
from .vector_env import ObservationLayout, curriculum_difficulty, curriculum_goal_separation_rad


_OBSTACLE_OFFSET_ENU_M = (0.55, 0.0, 0.65)


@configclass
class LightweightSceneCfg(InteractiveSceneCfg):
    """Auto-cloned procedural drone, floor, and static spherical collider."""

    floor: AssetBaseCfg = AssetBaseCfg(
        prim_path="{ENV_REGEX_NS}/Floor",
        spawn=sim_utils.CuboidCfg(
            size=(4.5, 4.5, 0.05),
            rigid_props=None,
            collision_props=sim_utils.CollisionPropertiesCfg(collision_enabled=True),
        ),
        init_state=AssetBaseCfg.InitialStateCfg(pos=(0.0, 0.0, -0.025)),
    )
    drone: RigidObjectCfg = RigidObjectCfg(
        prim_path="{ENV_REGEX_NS}/Drone",
        spawn=sim_utils.CuboidCfg(
            size=(0.10, 0.10, 0.04),
            rigid_props=sim_utils.RigidBodyPropertiesCfg(
                disable_gravity=False,
                max_depenetration_velocity=10.0,
                enable_gyroscopic_forces=True,
            ),
            collision_props=sim_utils.CollisionPropertiesCfg(collision_enabled=True),
            mass_props=sim_utils.MassPropertiesCfg(mass=0.030),
        ),
        init_state=RigidObjectCfg.InitialStateCfg(pos=(0.0, 0.0, 0.70)),
    )
    obstacle: AssetBaseCfg = AssetBaseCfg(
        prim_path="{ENV_REGEX_NS}/Obstacle",
        spawn=sim_utils.SphereCfg(
            radius=0.30,
            rigid_props=None,
            collision_props=sim_utils.CollisionPropertiesCfg(collision_enabled=True),
        ),
        init_state=AssetBaseCfg.InitialStateCfg(pos=_OBSTACLE_OFFSET_ENU_M),
    )


@configclass
class LightweightNavigationEnvCfg(DirectRLEnvCfg):
    """Isaac-facing copy of the strict, Kit-free Phase 8 configuration."""

    episode_length_s = 20.0
    decimation = 4
    action_space = 3
    observation_space = 28
    state_space = 0
    seed = 17
    debug_vis = False
    sim: SimulationCfg = SimulationCfg(dt=1 / 120, render_interval=4)
    scene: LightweightSceneCfg = LightweightSceneCfg(
        num_envs=64, env_spacing=5.0, replicate_physics=True, clone_in_fabric=True
    )

    observation_mode = "point"
    curriculum_level = 0
    max_curriculum_level = 2
    max_action_speed_mps = 1.2
    local_goal_horizon_s = 0.65
    gravity_mps2 = 9.81
    drone_radius_m = 0.06
    obstacle_radius_m = 0.30
    collision_margin_m = 0.05
    safety_clearance_m = 0.70
    start_goal_radius_m = 1.5
    goal_tolerance_m = 0.18
    wind_force_n = 0.035
    gust_period_s = 2.5
    position_noise_std_m = 0.025
    velocity_noise_std_mps = 0.035
    range_noise_std_m = 0.02
    gyro_noise_std_rps = 0.004
    flow_dropout_probability = 0.08
    gnss_denial_probability = 0.45
    gnss_denial_min_s = 2.0
    gnss_denial_max_s = 6.0
    flow_degraded_quality = 0.35
    reward_progress = 2.0
    reward_goal = 8.0
    reward_collision = -10.0
    reward_safety = -0.25
    reward_control = -0.03
    reward_time = -0.04
    reward_uncertainty = -0.10


def make_isaac_env_cfg(
    source: RlEnvironmentConfig,
    *,
    num_envs: int | None = None,
    curriculum_level: int = 0,
    observation_mode: str | None = None,
) -> LightweightNavigationEnvCfg:
    """Translate one validated pure configuration into the Kit config."""

    if type(source) is not RlEnvironmentConfig:
        raise TypeError("source must be RlEnvironmentConfig")
    count = source.num_envs if num_envs is None else num_envs
    if type(count) is not int or not 1 <= count <= 4096:
        raise ValueError("num_envs must be an integer in [1, 4096]")
    if type(curriculum_level) is not int or not 0 <= curriculum_level <= source.max_curriculum_level:
        raise ValueError("curriculum_level is out of bounds")

    cfg = LightweightNavigationEnvCfg()
    cfg.episode_length_s = source.episode_length_s
    cfg.decimation = source.decimation
    selected_observation_mode = source.observation_mode if observation_mode is None else observation_mode
    if selected_observation_mode not in {"point", "belief"}:
        raise ValueError("observation_mode must be 'point' or 'belief'")
    cfg.observation_space = ObservationLayout.for_mode(selected_observation_mode).size
    cfg.seed = source.seed
    cfg.sim.dt = source.sim_dt_s
    cfg.sim.render_interval = source.decimation
    cfg.sim.gravity = (0.0, 0.0, -source.gravity_mps2)
    cfg.scene.num_envs = count
    cfg.scene.env_spacing = source.env_spacing_m
    cfg.scene.drone.spawn.mass_props.mass = source.mass_kg
    cfg.scene.obstacle.spawn.radius = source.obstacle_radius_m
    cfg.scene.obstacle.init_state.pos = _OBSTACLE_OFFSET_ENU_M
    for name in (
        "observation_mode",
        "max_curriculum_level",
        "max_action_speed_mps",
        "local_goal_horizon_s",
        "gravity_mps2",
        "drone_radius_m",
        "obstacle_radius_m",
        "collision_margin_m",
        "safety_clearance_m",
        "start_goal_radius_m",
        "goal_tolerance_m",
        "wind_force_n",
        "gust_period_s",
        "position_noise_std_m",
        "velocity_noise_std_mps",
        "range_noise_std_m",
        "gyro_noise_std_rps",
        "flow_dropout_probability",
        "gnss_denial_probability",
        "gnss_denial_min_s",
        "gnss_denial_max_s",
        "flow_degraded_quality",
        "reward_progress",
        "reward_goal",
        "reward_collision",
        "reward_safety",
        "reward_control",
        "reward_time",
        "reward_uncertainty",
    ):
        setattr(cfg, name, getattr(source, name))
    cfg.observation_mode = selected_observation_mode
    cfg.curriculum_level = curriculum_level
    return cfg


class LightweightNavigationEnv(DirectRLEnv):
    """Physical vector world with sensor-derived policy observations."""

    cfg: LightweightNavigationEnvCfg

    def __init__(self, cfg: LightweightNavigationEnvCfg, render_mode: str | None = None, **kwargs):
        super().__init__(cfg, render_mode, **kwargs)
        n, device = self.num_envs, self.device
        self._all_ids = torch.arange(n, dtype=torch.long, device=device)
        self._actions = torch.zeros(n, 3, device=device)
        self._local_force = torch.zeros(n, 1, 3, device=device)
        self._local_torque = torch.zeros(n, 1, 3, device=device)
        self._last_thrust_n = torch.zeros(n, device=device)
        self._wind_force_w = torch.zeros(n, 1, 3, device=device)
        self._target_pos_w = torch.zeros(n, 3, device=device)
        self._goal_pos_w = torch.zeros(n, 3, device=device)
        self._wind_base_w = torch.zeros(n, 3, device=device)
        self._texture_center_w = torch.zeros(n, 2, device=device)
        self._texture_radius_m = torch.ones(n, device=device)
        self._episode_counter = torch.full((n,), -1, dtype=torch.long, device=device)
        self._gnss_start_step = torch.zeros(n, dtype=torch.long, device=device)
        self._gnss_end_step = torch.zeros(n, dtype=torch.long, device=device)
        self._gnss_available = torch.ones(n, device=device)
        self._flow_quality = torch.ones(n, device=device)
        self._flow_measurement = torch.zeros(n, 2, device=device)
        self._range_measurement = torch.zeros(n, device=device)
        self._previous_range = torch.zeros(n, device=device)
        self._gyro_measurement = torch.zeros(n, 3, device=device)
        self._obstacle_relative_measurement = torch.zeros(n, 3, device=device)
        self._sensed_clearance = torch.full((n,), 5.0, device=device)
        self._estimate_position = torch.zeros(n, 3, device=device)
        self._estimate_velocity = torch.zeros(n, 3, device=device)
        self._belief_variance = torch.full((n, 3), self.cfg.position_noise_std_m ** 2, device=device)
        self._belief_velocity_variance = torch.full((n, 3), self.cfg.velocity_noise_std_mps ** 2, device=device)
        self._previous_distance = torch.zeros(n, device=device)
        self._observation_valid = torch.zeros(n, dtype=torch.bool, device=device)
        self._cached_observation = torch.zeros(n, cfg.observation_space, device=device)
        self._body_id = self._robot.find_bodies(".*")[0]
        self._mass_kg = wp.to_torch(self._robot.root_view.get_masses())[0].sum()
        self._gains = TorchControlGains(gravity_mps2=cfg.gravity_mps2)
        self._episode_sums = {
            name: torch.zeros(n, device=device)
            for name in ("progress", "goal", "collision", "boundary", "safety", "control", "time", "uncertainty")
        }

    @property
    def robot_mass_kg(self) -> float:
        return float(self._mass_kg.item())

    @property
    def root_positions_w(self) -> torch.Tensor:
        """Return a detached physical-state snapshot for benchmark evidence."""

        return self._robot.data.root_pos_w.torch.detach().clone()

    @property
    def last_controller_thrust_n(self) -> torch.Tensor:
        """Return the latest bounded aggregate thrust command in newtons."""

        return self._last_thrust_n.detach().clone()

    def _setup_scene(self):
        # InteractiveScene has already constructed and cloned the declarative
        # scene before DirectRLEnv calls this hook.
        self._robot = self.scene.rigid_objects["drone"]

    def set_curriculum_level(self, level: int) -> None:
        curriculum_difficulty(level, self.cfg.max_curriculum_level)
        self.cfg.curriculum_level = level
        self._observation_valid[:] = False

    def _difficulty(self) -> float:
        return curriculum_difficulty(self.cfg.curriculum_level, self.cfg.max_curriculum_level)

    def _uniform(self, ids: torch.Tensor, field: int, columns: int = 1) -> torch.Tensor:
        col = torch.arange(columns, dtype=torch.float64, device=self.device).unsqueeze(0)
        key = (
            float(self.cfg.seed) * 0.1031
            + ids.to(torch.float64).unsqueeze(1) * 17.123
            + self._episode_counter[ids].to(torch.float64).unsqueeze(1) * 43.71
            + self.episode_length_buf[ids].to(torch.float64).unsqueeze(1) * 7.31
            + field * 101.77
            + col * 19.19
        )
        hashed = torch.sin(key) * 43758.5453123
        return (hashed - torch.floor(hashed)).to(torch.float32)

    def _normal(self, ids: torch.Tensor, field: int, columns: int = 1) -> torch.Tensor:
        uniform = self._uniform(ids, field, columns * 2)
        return torch.sqrt((-2 * torch.log(uniform[:, :columns].clamp_min(1e-7))).clamp_min(0)) * torch.cos(
            2 * math.pi * uniform[:, columns:]
        )

    def _obstacle_world(self, ids: torch.Tensor) -> torch.Tensor:
        return self.scene.env_origins[ids] + torch.tensor(_OBSTACLE_OFFSET_ENU_M, device=self.device)

    def _evaluator_geometry(self) -> tuple[torch.Tensor, torch.Tensor, torch.Tensor, torch.Tensor, torch.Tensor]:
        position = self._robot.data.root_pos_w.torch
        distance = torch.linalg.vector_norm(self._goal_pos_w - position, dim=-1)
        clearance = (
            torch.linalg.vector_norm(position - self._obstacle_world(self._all_ids), dim=-1)
            - self.cfg.obstacle_radius_m
            - self.cfg.drone_radius_m
        )
        goal = distance <= self.cfg.goal_tolerance_m
        collision = clearance <= self.cfg.collision_margin_m
        horizontal_from_origin = torch.linalg.vector_norm(position[:, :2] - self.scene.env_origins[:, :2], dim=-1)
        boundary = (position[:, 2] < 0.08) | (position[:, 2] > 2.5) | (
            horizontal_from_origin > self.cfg.scene.env_spacing * 0.45
        )
        return distance, clearance, goal, collision, boundary

    def _acquire_and_estimate(self, ids: torch.Tensor) -> None:
        position = self._robot.data.root_pos_w.torch[ids]
        velocity = self._robot.data.root_lin_vel_w.torch[ids]
        available = ~(
            (self.episode_length_buf[ids] >= self._gnss_start_step[ids])
            & (self.episode_length_buf[ids] < self._gnss_end_step[ids])
        )
        self._gnss_available[ids] = available.float()
        textured = torch.linalg.vector_norm(position[:, :2] - self._texture_center_w[ids], dim=-1) <= self._texture_radius_m[ids]
        dropout = self._uniform(ids, 20).squeeze(-1) < self.cfg.flow_dropout_probability * self._difficulty()
        flow_valid = textured & ~dropout
        degradation = self._difficulty() * self._uniform(ids, 25).squeeze(-1)
        quality = 1 - (1 - self.cfg.flow_degraded_quality) * degradation
        self._flow_quality[ids] = torch.where(flow_valid, quality, torch.zeros_like(quality))
        flow_noise_scale = self.cfg.velocity_noise_std_mps / self._flow_quality[ids].clamp_min(
            self.cfg.flow_degraded_quality
        )
        noisy_flow = velocity[:, :2] + self._normal(ids, 21, 2) * flow_noise_scale[:, None]
        self._flow_measurement[ids] = torch.where(flow_valid[:, None], noisy_flow, torch.zeros_like(noisy_flow))
        self._range_measurement[ids] = (
            position[:, 2] + self._normal(ids, 22).squeeze(-1) * self.cfg.range_noise_std_m
        ).clamp(0, 5)
        self._gyro_measurement[ids] = (
            self._robot.data.root_ang_vel_b.torch[ids] + self._normal(ids, 26, 3) * self.cfg.gyro_noise_std_rps
        )
        obstacle = self._obstacle_world(ids)
        exact_clearance = (
            torch.linalg.vector_norm(position - obstacle, dim=-1)
            - self.cfg.obstacle_radius_m
            - self.cfg.drone_radius_m
        )
        self._obstacle_relative_measurement[ids] = (
            obstacle - position + self._normal(ids, 23, 3) * self.cfg.position_noise_std_m
        ).clamp(-5, 5)
        self._sensed_clearance[ids] = (
            exact_clearance + self._normal(ids, 24).squeeze(-1) * self.cfg.position_noise_std_m
        ).clamp(-2, 5)

        dt = self.step_dt
        range_velocity = ((self._range_measurement[ids] - self._previous_range[ids]) / dt).clamp(-3, 3)
        denied_velocity = torch.cat((self._flow_measurement[ids], range_velocity[:, None]), dim=-1)
        gnss_position = position + self._normal(ids, 30, 3) * self.cfg.position_noise_std_m
        gnss_velocity = velocity + self._normal(ids, 31, 3) * self.cfg.velocity_noise_std_mps
        state = torch.cat((self._estimate_position[ids], self._estimate_velocity[ids]), dim=-1)
        variance = torch.cat((self._belief_variance[ids], self._belief_velocity_variance[ids]), dim=-1)
        state, variance = predict_update(
            state, variance, gnss_position=gnss_position, gnss_velocity=gnss_velocity,
            flow_velocity=self._flow_measurement[ids], range_altitude=self._range_measurement[ids],
            range_velocity=range_velocity,
            gnss_available=self._gnss_available[ids], flow_quality=self._flow_quality[ids],
            range_valid=torch.ones_like(self._gnss_available[ids], dtype=torch.bool), dt=dt,
            position_noise_std_m=self.cfg.position_noise_std_m,
            velocity_noise_std_mps=self.cfg.velocity_noise_std_mps,
            range_noise_std_m=self.cfg.range_noise_std_m,
        )
        self._estimate_position[ids], self._estimate_velocity[ids] = state[:, :3], state[:, 3:]
        self._previous_range[ids] = self._range_measurement[ids]
        self._belief_variance[ids], self._belief_velocity_variance[ids] = variance[:, :3], variance[:, 3:]

        estimated_position_local = self._estimate_position[ids] - self.scene.env_origins[ids]
        values = torch.cat(
            (
                estimated_position_local,
                self._estimate_velocity[ids],
                self._goal_pos_w[ids] - self._estimate_position[ids],
                self._flow_measurement[ids],
                self._range_measurement[ids, None],
                self._gnss_available[ids, None],
                self._gyro_measurement[ids],
                self._robot.data.projected_gravity_b.torch[ids],
                self._obstacle_relative_measurement[ids],
                self._sensed_clearance[ids, None],
                self._actions[ids],
                self._flow_quality[ids, None],
                (self.episode_length_buf[ids].float() / self.max_episode_length).clamp(0, 1)[:, None],
            ),
            dim=-1,
        )
        if self.cfg.observation_mode == "belief":
            values = torch.cat(
                (values, self._belief_variance[ids].sum(-1, keepdim=True), torch.sqrt(self._belief_variance[ids])),
                dim=-1,
            )
        self._cached_observation[ids] = values
        self._observation_valid[ids] = True

    def _ensure_observation_current(self) -> None:
        ids = self._all_ids[~self._observation_valid]
        if ids.numel():
            self._acquire_and_estimate(ids)

    def _pre_physics_step(self, actions: torch.Tensor):
        if not isinstance(actions, torch.Tensor) or actions.shape != (self.num_envs, 3) or not torch.isfinite(actions).all():
            raise ValueError(f"actions must be finite with shape ({self.num_envs}, 3)")
        self._actions = actions.to(self.device, torch.float32).clone().clamp(-1, 1)
        self._target_pos_w = (
            self._robot.data.root_pos_w.torch
            + self._actions * self.cfg.max_action_speed_mps * self.cfg.local_goal_horizon_s
        )
        self._observation_valid[:] = False

    def _apply_action(self):
        quaternion_wxyz = quaternion_xyzw_to_wxyz(self._robot.data.root_quat_w.torch)
        thrust, moment = compute_geometric_wrench(
            self._robot.data.root_pos_w.torch,
            self._robot.data.root_lin_vel_w.torch,
            quaternion_wxyz,
            self._robot.data.root_ang_vel_b.torch,
            self._target_pos_w,
            self._mass_kg.expand(self.num_envs),
            self._gains,
        )
        self._last_thrust_n.copy_(thrust)
        self._local_force.zero_()
        self._local_torque.zero_()
        self._local_force[:, 0, 2] = thrust
        self._local_torque[:, 0] = moment
        composer = self._robot.permanent_wrench_composer
        composer.set_forces_and_torques_index(
            body_ids=self._body_id, forces=self._local_force, torques=self._local_torque
        )
        time_s = self.episode_length_buf.float() * self.step_dt
        phase = 2 * math.pi * time_s / self.cfg.gust_period_s
        gust = torch.stack(
            (
                0.35 * self.cfg.wind_force_n * torch.sin(phase),
                0.25 * self.cfg.wind_force_n * torch.cos(phase),
                torch.zeros_like(phase),
            ),
            dim=-1,
        ) * self._difficulty()
        self._wind_force_w[:, 0] = self._wind_base_w + gust
        composer.add_forces_and_torques_index(
            body_ids=self._body_id, forces=self._wind_force_w, is_global=True
        )

    def _get_dones(self):
        distance, clearance, goal, collision, boundary = self._evaluator_geometry()
        position = self._robot.data.root_pos_w.torch
        horizontal_from_origin = torch.linalg.vector_norm(
            position[:, :2] - self.scene.env_origins[:, :2], dim=-1
        )
        self.extras["evaluator"] = {
            "goal": goal.clone(),
            "collision": collision.clone(),
            "boundary": boundary.clone(),
            "distance_to_goal_m": distance.clone(),
            "obstacle_clearance_m": clearance.clone(),
            "boundary_low_altitude": (position[:, 2] < 0.08).clone(),
            "boundary_high_altitude": (position[:, 2] > 2.5).clone(),
            "boundary_horizontal": (
                horizontal_from_origin > self.cfg.scene.env_spacing * 0.45
            ).clone(),
        }
        return goal | collision | boundary, self.episode_length_buf >= self.max_episode_length - 1

    def _get_rewards(self):
        self._ensure_observation_current()
        distance, clearance, goal, collision, boundary = self._evaluator_geometry()
        terms = {
            "progress": self.cfg.reward_progress * (self._previous_distance - distance),
            "goal": self.cfg.reward_goal * goal.float(),
            "collision": self.cfg.reward_collision * collision.float(),
            "boundary": self.cfg.reward_collision * boundary.float(),
            "safety": self.cfg.reward_safety * torch.relu(self.cfg.safety_clearance_m - clearance),
            "control": self.cfg.reward_control * self._actions.square().mean(-1),
            "time": torch.full_like(distance, self.cfg.reward_time),
            "uncertainty": self.cfg.reward_uncertainty * self._belief_variance.sum(-1) * self.step_dt,
        }
        for name, value in terms.items():
            self._episode_sums[name] += value
        self._previous_distance = distance
        return torch.stack(tuple(terms.values())).sum(0)

    def _get_observations(self):
        self._ensure_observation_current()
        return {"policy": self._cached_observation}

    def _reset_idx(self, env_ids: torch.Tensor | None):
        if env_ids is None:
            env_ids = wp.to_torch(self._robot._ALL_INDICES)
        self.extras["log"] = {
            f"Episode_Reward/{name}": self._episode_sums[name][env_ids].mean().item()
            for name in self._episode_sums
        }
        for values in self._episode_sums.values():
            values[env_ids] = 0
        self._robot.reset(env_ids)
        super()._reset_idx(env_ids)
        self._episode_counter[env_ids] += 1
        origins = self.scene.env_origins[env_ids]
        count = env_ids.numel()

        start_angle = 2 * math.pi * self._uniform(env_ids, 40)
        start_radius = self.cfg.start_goal_radius_m * (0.8 + 0.2 * self._uniform(env_ids, 41))
        start_xy = torch.cat((start_radius * torch.cos(start_angle), start_radius * torch.sin(start_angle)), dim=-1)
        start_z = 0.65 + 0.30 * self._uniform(env_ids, 42)
        start_position = origins + torch.cat((start_xy, start_z), dim=-1)
        separation = curriculum_goal_separation_rad(
            self.cfg.curriculum_level, self.cfg.max_curriculum_level
        )
        perturbation_scale = 0.1 + 0.9 * self._difficulty()
        goal_angle = start_angle + separation + 0.6 * perturbation_scale * (
            self._uniform(env_ids, 43) - 0.5
        )
        goal_radius = self.cfg.start_goal_radius_m * (0.8 + 0.2 * self._uniform(env_ids, 44))
        goal_position = origins + torch.cat(
            (
                goal_radius * torch.cos(goal_angle),
                goal_radius * torch.sin(goal_angle),
                0.65 + 0.30 * self._uniform(env_ids, 45),
            ),
            dim=-1,
        )
        obstacle = self._obstacle_world(env_ids)
        required = self.cfg.obstacle_radius_m + self.cfg.drone_radius_m + self.cfg.collision_margin_m
        if (torch.linalg.vector_norm(start_position - obstacle, dim=-1) <= required).any() or (
            torch.linalg.vector_norm(goal_position - obstacle, dim=-1) <= required
        ).any():
            raise RuntimeError("validated reset geometry produced an obstacle overlap")

        root_pose = self._robot.data.default_root_pose.torch[env_ids].clone()
        root_pose[:, :3] = start_position
        root_velocity = self._robot.data.default_root_vel.torch[env_ids].clone()
        root_velocity.zero_()
        self._robot.write_root_pose_to_sim_index(root_pose=root_pose, env_ids=env_ids)
        self._robot.write_root_velocity_to_sim_index(root_velocity=root_velocity, env_ids=env_ids)
        self._goal_pos_w[env_ids] = goal_position
        self._texture_center_w[env_ids] = goal_position[:, :2] + self._normal(env_ids, 46, 2) * 0.25
        self._texture_radius_m[env_ids] = 0.65 + 0.45 * self._uniform(env_ids, 47).squeeze(-1)
        wind_direction = self._normal(env_ids, 48, 2)
        wind_direction /= torch.linalg.vector_norm(wind_direction, dim=-1, keepdim=True).clamp_min(1e-9)
        wind_magnitude = self.cfg.wind_force_n * self._difficulty() * (0.3 + 0.7 * self._uniform(env_ids, 49))
        self._wind_base_w[env_ids] = torch.cat(
            (wind_direction * wind_magnitude, torch.zeros(count, 1, device=self.device)), dim=-1
        )

        interval_s = self.cfg.gnss_denial_min_s + (
            self.cfg.gnss_denial_max_s - self.cfg.gnss_denial_min_s
        ) * self._uniform(env_ids, 50).squeeze(-1)
        start_s = 0.5 + (self.cfg.episode_length_s - interval_s - 0.5) * self._uniform(
            env_ids, 51
        ).squeeze(-1)
        active = self._uniform(env_ids, 52).squeeze(-1) < self.cfg.gnss_denial_probability * self._difficulty()
        start_step = torch.floor(start_s / self.step_dt).long()
        end_step = torch.ceil((start_s + interval_s) / self.step_dt).long()
        inactive_step = torch.full_like(start_step, self.max_episode_length + 1)
        self._gnss_start_step[env_ids] = torch.where(active, start_step, inactive_step)
        self._gnss_end_step[env_ids] = torch.where(active, end_step, inactive_step)

        initial_position_noise = self._normal(env_ids, 53, 3) * self.cfg.position_noise_std_m
        self._estimate_position[env_ids] = start_position + initial_position_noise
        self._estimate_velocity[env_ids] = 0
        self._belief_variance[env_ids] = self.cfg.position_noise_std_m ** 2
        self._belief_velocity_variance[env_ids] = self.cfg.velocity_noise_std_mps ** 2
        initial_range = (
            start_position[:, 2] + self._normal(env_ids, 22).squeeze(-1) * self.cfg.range_noise_std_m
        ).clamp(0, 5)
        self._previous_range[env_ids] = initial_range
        self._previous_distance[env_ids] = torch.linalg.vector_norm(goal_position - start_position, dim=-1)
        self._actions[env_ids] = 0
        self._target_pos_w[env_ids] = start_position
        self._cached_observation[env_ids] = 0
        self._observation_valid[env_ids] = False
