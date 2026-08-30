from __future__ import annotations

import importlib
import math
from pathlib import Path
import sys

import pytest
import torch

from saarthi.control import GeometricPositionController
from saarthi.rl import ObservationLayout, RlEnvironmentConfig, TorchControlGains, VectorizedNavigationCore, compute_geometric_wrench, load_rl_environment_config, quaternion_xyzw_to_wxyz
from saarthi.rl.vector_env import curriculum_difficulty, curriculum_goal_separation_rad
from saarthi.rl.ekf import predict_update


ROOT = Path(__file__).resolve().parents[2]


def _cfg(**values: object) -> RlEnvironmentConfig:
    return RlEnvironmentConfig(num_envs=4, **values)


def _scalar_controller() -> GeometricPositionController:
    gains = TorchControlGains()
    return GeometricPositionController(gains.position_kp, gains.velocity_kd, gains.attitude_kp, gains.angular_kd, gains.max_horizontal_accel_mps2, gains.max_thrust_ratio, gains.max_moment_nm, gains.gravity_mps2)


def test_yaml_is_strict_and_default_is_representable(tmp_path: Path) -> None:
    cfg = load_rl_environment_config(ROOT / "configs" / "rl" / "lightweight_env.yaml")
    assert cfg.max_episode_steps == 600 and cfg.max_vram_mib == 7168
    duplicate = tmp_path / "duplicate.yaml"; duplicate.write_text("num_envs: 8\nnum_envs: 9\n", encoding="utf-8")
    with pytest.raises(ValueError, match="duplicate"):
        load_rl_environment_config(duplicate)
    with pytest.raises(ValueError): RlEnvironmentConfig(seed=2_000_000_001)
    with pytest.raises(ValueError): RlEnvironmentConfig(max_vram_mib=7169)
    with pytest.raises(ValueError): RlEnvironmentConfig(reward_time=0.0)
    with pytest.raises(ValueError, match="refusal"): RlEnvironmentConfig(reward_time=-0.001)
    with pytest.raises(ValueError): RlEnvironmentConfig(position_noise_std_m=-0.1)
    with pytest.raises(ValueError): RlEnvironmentConfig(episode_length_s=1e308, sim_dt_s=1e-308)
    with pytest.raises(ValueError, match="overlap"): RlEnvironmentConfig(start_goal_radius_m=0.7)
    with pytest.raises(ValueError, match="safety_clearance"): RlEnvironmentConfig(safety_clearance_m=0.05)
    with pytest.raises(ValueError, match="spacing"): RlEnvironmentConfig(env_spacing_m=3.0)
    with pytest.raises(ValueError): RlEnvironmentConfig(gyro_noise_std_rps=math.inf)


def test_controller_matches_scalar_for_nominal_and_zero_quaternion() -> None:
    controller = _scalar_controller()
    positions = torch.tensor(((.2, -.3, .7), (0., 0., .4)), dtype=torch.float64)
    velocities = torch.tensor(((.1, -.2, .05), (0., 0., 0.)), dtype=torch.float64)
    quaternions = torch.tensor(((1., 0., 0., 0.), (0., 0., 0., 0.)), dtype=torch.float64)
    angular = torch.tensor(((.02, -.01, .03), (0., 0., 0.)), dtype=torch.float64)
    targets = torch.tensor(((1.2, .5, .9), (0., 0., .4)), dtype=torch.float64)
    thrust, moments = compute_geometric_wrench(positions, velocities, quaternions, angular, targets, .03)
    for index in range(2):
        expected = controller.compute(tuple(positions[index].tolist()), tuple(velocities[index].tolist()), tuple(quaternions[index].tolist()), tuple(angular[index].tolist()), tuple(targets[index].tolist()), .03)
        assert thrust[index].item() == pytest.approx(expected.thrust, abs=1e-11)
        assert tuple(moments[index].tolist()) == pytest.approx(expected.moment, abs=1e-11)
    with pytest.raises(ValueError):
        compute_geometric_wrench(torch.full((1, 3), 1e20), torch.zeros(1, 3), torch.tensor([[1., 0., 0., 0.]]), torch.zeros(1, 3), torch.zeros(1, 3), .03)
    with pytest.raises(ValueError): TorchControlGains(max_thrust_ratio=math.inf)
    assert torch.equal(quaternion_xyzw_to_wxyz(torch.tensor([[1., 2., 3., 4.]])), torch.tensor([[4., 1., 2., 3.]]))
    with pytest.raises(ValueError): quaternion_xyzw_to_wxyz(torch.tensor([[1, 2, 3, 4]]))
    with pytest.raises(ValueError):
        compute_geometric_wrench(positions[:1], velocities[:1], quaternions[:1], angular[:1], targets[:1], 10**400)
    with pytest.raises(ValueError, match="dtype"):
        compute_geometric_wrench(positions[:1], velocities[:1].float(), quaternions[:1], angular[:1], targets[:1], .03)


def test_layout_has_declared_point_prefix_without_covariance() -> None:
    point = ObservationLayout.for_mode("point")
    belief = ObservationLayout.for_mode("belief")
    assert point.size == 28 and belief.size == 32
    assert point.names[:6] == ("estimated_position_enu_x_m", "estimated_position_enu_y_m", "estimated_position_enu_z_m", "estimated_velocity_enu_x_mps", "estimated_velocity_enu_y_mps", "estimated_velocity_enu_z_mps")
    assert point.names[point.slice_for("flow_velocity_enu_x_mps", "flow_velocity_enu_y_mps")] == ("flow_velocity_enu_x_mps", "flow_velocity_enu_y_mps")
    assert all("covariance" not in name and "belief" not in name for name in point.names)
    assert belief.names[-4:] == ("belief_position_trace_m2", "belief_position_std_x_m", "belief_position_std_y_m", "belief_position_std_z_m")


def test_cached_observation_deterministic_partial_reset_and_env_count_independent() -> None:
    first = VectorizedNavigationCore(_cfg())
    assert torch.equal(first._observation(), first._observation())
    left = VectorizedNavigationCore(_cfg()); right = VectorizedNavigationCore(_cfg())
    left.reset(torch.tensor([3, 1])); right.reset(torch.tensor([1, 3]))
    assert torch.equal(left._observation()[[1, 3]], right._observation()[[1, 3]])
    small = VectorizedNavigationCore(RlEnvironmentConfig(num_envs=1)); large = VectorizedNavigationCore(RlEnvironmentConfig(num_envs=8))
    assert torch.equal(small._observation()[0], large._observation()[0])
    samples = large._uniform(large._env_ids, 99, 32)
    assert torch.all((samples >= 0) & (samples < 1))
    torch.manual_seed(9876)
    independent = VectorizedNavigationCore(RlEnvironmentConfig(num_envs=1))
    assert torch.equal(small._observation(), independent._observation())


def test_reset_geometry_fault_schedule_and_curriculum_are_bounded() -> None:
    env = VectorizedNavigationCore(_cfg(gnss_denial_probability=1.0))
    env.set_curriculum_level(env.config.max_curriculum_level)
    observation = env.reset()
    start_clearance = torch.linalg.vector_norm(env._truth_position - env._truth_obstacle, dim=-1) - env.config.obstacle_radius_m - env.config.drone_radius_m
    goal_clearance = torch.linalg.vector_norm(env._goal_position - env._truth_obstacle, dim=-1) - env.config.obstacle_radius_m - env.config.drone_radius_m
    assert torch.all(start_clearance > env.config.collision_margin_m)
    assert torch.all(goal_clearance > env.config.collision_margin_m)
    assert torch.unique(env._truth_position[:, :2], dim=0).shape[0] > 1
    assert torch.unique(env._goal_position[:, :2], dim=0).shape[0] > 1
    assert torch.all((env._gnss_start_s >= .5) & (env._gnss_end_s <= env.config.episode_length_s))
    assert observation.shape == (env.num_envs, env.layout.size) and torch.isfinite(observation).all()


def test_curriculum_starts_fault_free_and_ends_at_full_crossing_task() -> None:
    env = VectorizedNavigationCore(_cfg(gnss_denial_probability=1.0))
    assert curriculum_difficulty(0, 2) == 0.0
    assert curriculum_difficulty(1, 2) == 0.5
    assert curriculum_difficulty(2, 2) == 1.0
    assert curriculum_goal_separation_rad(0, 2) == pytest.approx(math.pi / 3)
    assert curriculum_goal_separation_rad(2, 2) == pytest.approx(math.pi)
    assert torch.equal(env._wind_base_force, torch.zeros_like(env._wind_base_force))
    assert torch.all(env._gnss_start_s > env.config.episode_length_s)
    start_angle = torch.atan2(env._truth_position[:, 1], env._truth_position[:, 0])
    goal_angle = torch.atan2(env._goal_position[:, 1], env._goal_position[:, 0])
    separation = torch.remainder(goal_angle - start_angle, 2 * math.pi)
    assert torch.all((separation > math.pi / 3 - 0.031) & (separation < math.pi / 3 + 0.031))
    with pytest.raises(ValueError, match="curriculum"):
        curriculum_difficulty(3, 2)


def test_denial_uses_estimate_texture_changes_flow_and_obstacle_is_noisy() -> None:
    env = VectorizedNavigationCore(_cfg())
    env._gnss_start_s[:] = 0.; env._gnss_end_s[:] = 99.
    result = env.step(torch.tensor([[0.3, 0.0, 0.0]] * env.num_envs))
    absolute = result.observation[:, env.layout.slice_for("estimated_position_enu_x_m", "estimated_position_enu_y_m", "estimated_position_enu_z_m")]
    assert torch.equal(result.info["sensor_gnss_available"], torch.zeros(env.num_envs))
    assert not torch.equal(absolute, env._truth_position)
    assert torch.any(torch.abs(result.observation[:, env.layout.slice_for("estimated_velocity_enu_z_mps")]) > 1e-6)
    env._truth_position[:, :2] = env._texture_center; env._acquire_sensors(env._env_ids); good = env._flow_quality.clone()
    env._truth_position[:, :2] = env._texture_center + 100.; env._acquire_sensors(env._env_ids)
    assert torch.all(good >= env._flow_quality) and torch.all(env._flow_quality == 0)
    exact = torch.linalg.vector_norm(env._truth_position - env._truth_obstacle, dim=-1) - env.config.obstacle_radius_m - env.config.drone_radius_m
    assert not torch.equal(env._obstacle_clearance_measurement, exact)


def test_belief_covariance_is_predict_update_derived() -> None:
    state = torch.zeros(2, 6)
    variance = torch.full((2, 6), 0.04)
    _, predicted = predict_update(
        state, variance,
        gnss_position=torch.zeros(2, 3), gnss_velocity=torch.zeros(2, 3),
        flow_velocity=torch.zeros(2, 2), range_altitude=torch.zeros(2),
        gnss_available=torch.zeros(2), flow_quality=torch.zeros(2),
        range_valid=torch.zeros(2, dtype=torch.bool), dt=0.1,
        position_noise_std_m=0.025, velocity_noise_std_mps=0.035,
        range_noise_std_m=0.02,
    )
    assert torch.all(predicted[:, :3] > variance[:, :3])


def test_explicit_denial_intervals_are_exact_and_intermit() -> None:
    env = VectorizedNavigationCore(
        _cfg(),
        gnss_denial_intervals_s=((0.5, 1.0), (1.5, 2.0)),
    )
    for timestamp_s, expected_available in (
        (0.49, 1.0), (0.50, 0.0), (1.00, 1.0),
        (1.50, 0.0), (2.00, 1.0),
    ):
        env._time_s[:] = timestamp_s
        env._acquire_sensors(env._env_ids)
        assert torch.equal(
            env._gnss_available,
            torch.full_like(env._gnss_available, expected_available),
        )
    with pytest.raises(ValueError, match="ordered"):
        VectorizedNavigationCore(
            _cfg(),
            gnss_denial_intervals_s=((0.5, 1.5), (1.0, 2.0)),
        )


def test_action_has_horizontal_force_response_reward_audit_and_no_truth_policy_leak() -> None:
    env = VectorizedNavigationCore(_cfg(wind_force_n=0.0))
    start = env._truth_position.clone(); result = env.step(torch.tensor([[1., 0., 0.]] * env.num_envs))
    assert torch.any(torch.abs(env._truth_position[:, 0] - start[:, 0]) > 1e-6)
    assert set(result.reward_terms) == {"progress", "goal", "collision", "boundary", "safety", "control", "time", "uncertainty"}
    assert torch.equal(result.reward_terms["time"], torch.full((env.num_envs,), env.config.reward_time))
    expected_safety = env.config.reward_safety * torch.relu(
        env.config.safety_clearance_m - result.info["evaluator_collision_clearance_m"]
    )
    assert torch.equal(result.reward_terms["safety"], expected_safety)
    assert env.config.reward_time * env.config.max_episode_steps < env.config.reward_collision
    assert torch.equal(result.reward, torch.stack(tuple(result.reward_terms.values())).sum(0))
    assert all("truth" not in key for key in result.info)
    assert all(key.startswith(("controller_", "applied_", "sensor_", "evaluator_")) for key in result.info)


def test_importing_pure_api_does_not_import_isaac_adapter() -> None:
    import saarthi.rl as rl
    importlib.reload(rl)
    assert "saarthi.rl.isaac_env" not in sys.modules
