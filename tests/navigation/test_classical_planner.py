from __future__ import annotations

from dataclasses import replace
import math

import pytest

from saarthi.estimation import BeliefState
from saarthi.navigation import (
    ClassicalDecision,
    ClassicalMetrics,
    ClassicalPlanner,
    ClassicalPlannerConfig,
    LocalizationRegion,
    NavigationObservation,
    intent_to_position_setpoint,
)
from saarthi.control import GeometricPositionController
from saarthi.sensors import GnssState
from saarthi.shield import EstimatorHealth, FlightMode, NavigationIntent, SphereObstacle


def belief(
    trace_m2: float = 0.3,
    *,
    timestamp_s: float = 1.0,
    position: tuple[float, float, float] = (0.0, 0.0, 1.0),
    health: EstimatorHealth = EstimatorHealth.GOOD,
) -> BeliefState:
    diagonal = trace_m2 / 3.0
    covariance = tuple(
        tuple(diagonal if row == column and row < 3 else (0.1 if row == column else 0.0) for column in range(6))
        for row in range(6)
    )
    return BeliefState(
        timestamp_s=timestamp_s,
        position_enu_m=position,
        velocity_enu_mps=(0.0, 0.0, 0.0),
        covariance=covariance,
        covariance_trace_m2=trace_m2,
        estimator_health=health,
    )


def observation(
    *,
    timestamp_s: float = 1.0,
    gnss_state: GnssState = GnssState.AVAILABLE,
    flow_valid: bool = True,
    flow_quality: float = 0.8,
    range_valid: bool = True,
    range_m: float | None = 1.0,
    detected: tuple[SphereObstacle, ...] = (),
    mapped: tuple[SphereObstacle, ...] = (),
    regions: tuple[LocalizationRegion, ...] = (),
) -> NavigationObservation:
    return NavigationObservation(
        timestamp_s=timestamp_s,
        gnss_state=gnss_state,
        flow_valid=flow_valid,
        flow_quality=flow_quality,
        range_valid=range_valid,
        range_m=range_m,
        detected_obstacles=detected,
        mapped_obstacles=mapped,
        localization_regions=regions,
    )


def test_cost_exposes_and_exactly_uses_all_required_components() -> None:
    config = ClassicalPlannerConfig(
        candidate_heading_offsets_rad=(0.0,),
        candidate_speed_scales=(1.0,),
        weight_path=1.5,
        weight_uncertainty=2.5,
        weight_obstacle=3.5,
        weight_control=4.5,
    )
    result = ClassicalPlanner(config).plan(
        belief(),
        observation(),
        (5.0, 0.0, 1.0),
        previous_intent=NavigationIntent(0.2, 0.0, 0.0, 0.0, FlightMode.AUTO),
    )
    cost = result.selected_candidate.cost
    assert cost.weighted_path == pytest.approx(config.weight_path * cost.path_length_m)
    assert cost.weighted_uncertainty == pytest.approx(
        config.weight_uncertainty * cost.predicted_uncertainty_m2
    )
    assert cost.weighted_obstacle == pytest.approx(config.weight_obstacle * cost.collision_risk)
    assert cost.weighted_control == pytest.approx(
        config.weight_control * cost.control_effort_m2ps2
    )
    assert cost.total == pytest.approx(
        cost.weighted_path
        + cost.weighted_uncertainty
        + cost.weighted_obstacle
        + cost.weighted_control
    )


def test_active_localization_prior_changes_route_choice() -> None:
    planner = ClassicalPlanner()
    plain = planner.plan(belief(), observation(), (5.0, 0.0, 1.0))
    assert plain.selected_candidate.heading_offset_rad == 0.0
    region = LocalizationRegion("textured-left", (1.56, 0.9, 1.0), 0.75, 1.0)
    localized = planner.plan(
        belief(), observation(regions=(region,)), (5.0, 0.0, 1.0)
    )
    assert localized.selected_candidate.heading_offset_rad > 0.0
    assert localized.selected_candidate.local_observability_gain > 0.0
    assert localized.selected_candidate.cost.predicted_uncertainty_m2 < plain.selected_candidate.cost.predicted_uncertainty_m2


def test_swept_segment_obstacle_avoidance_and_stable_left_right_tie() -> None:
    obstacle = SphereObstacle("detected-1", (0.9, 0.0, 1.0), 0.15)
    planner = ClassicalPlanner()
    first = planner.plan(belief(), observation(detected=(obstacle,)), (5.0, 0.0, 1.0))
    second = planner.plan(belief(), observation(detected=(obstacle,)), (5.0, 0.0, 1.0))
    assert first == second
    assert first.intent.mode_intent is FlightMode.AUTO
    assert first.selected_candidate.heading_offset_rad != 0.0
    assert not first.selected_candidate.blocked
    assert all(item.blocked for item in first.candidates if item.heading_offset_rad == 0.0)
    assert first.selected_candidate_index == second.selected_candidate_index
    assert ClassicalMetrics.from_decisions((first,)).obstacle_avoidance_count == 1


@pytest.mark.parametrize("state", [GnssState.DENIED, GnssState.RECOVERING])
def test_gnss_unavailable_continues_only_with_local_support(state: GnssState) -> None:
    planner = ClassicalPlanner()
    supported = planner.plan(
        belief(trace_m2=2.0),
        observation(
            gnss_state=state,
            flow_quality=planner.config.flow_min_quality,
            range_m=planner.config.range_max_m,
        ),
        (3.0, 0.0, 1.0),
    )
    assert supported.intent.mode_intent is FlightMode.AUTO
    assert supported.intent.horizontal_speed_mps > 0.0
    unsupported_inputs = (
        observation(gnss_state=state, flow_valid=False, flow_quality=0.0),
        observation(gnss_state=state, range_valid=False, range_m=None),
        observation(gnss_state=state, flow_quality=math.nextafter(planner.config.flow_min_quality, 0.0)),
        observation(gnss_state=state, range_m=math.nextafter(planner.config.range_max_m, math.inf)),
    )
    for item in unsupported_inputs:
        held = planner.plan(belief(trace_m2=2.0), item, (3.0, 0.0, 1.0))
        assert held.intent.mode_intent is FlightMode.HOLD
        assert held.reason == "DENIED_WITHOUT_LOCAL_SUPPORT"
    over_covariance = planner.plan(
        belief(trace_m2=math.nextafter(planner.config.denied_covariance_limit_m2, math.inf)),
        observation(gnss_state=state),
        (3.0, 0.0, 1.0),
    )
    assert over_covariance.intent.mode_intent is FlightMode.HOLD


def test_range_uncertainty_reduction_requires_configured_range_envelope() -> None:
    config = ClassicalPlannerConfig(
        candidate_heading_offsets_rad=(0.0,), candidate_speed_scales=(1.0,)
    )
    planner = ClassicalPlanner(config)
    valid = planner.plan(belief(), observation(range_m=1.0), (5.0, 0.0, 1.0))
    out_of_model = planner.plan(
        belief(), observation(range_m=config.range_max_m + 1.0), (5.0, 0.0, 1.0)
    )
    no_range = planner.plan(
        belief(), observation(range_valid=False, range_m=None), (5.0, 0.0, 1.0)
    )
    assert valid.selected_candidate.cost.predicted_uncertainty_m2 < out_of_model.selected_candidate.cost.predicted_uncertainty_m2
    assert out_of_model.selected_candidate.cost.predicted_uncertainty_m2 == pytest.approx(
        no_range.selected_candidate.cost.predicted_uncertainty_m2
    )


def test_vertical_speed_is_scaled_by_uncertainty_denial_and_candidate_scale() -> None:
    config = ClassicalPlannerConfig(
        candidate_heading_offsets_rad=(0.0,), candidate_speed_scales=(0.5,)
    )
    planner = ClassicalPlanner(config)
    nominal = planner.plan(belief(trace_m2=0.2), observation(), (0.0, 0.0, 4.0))
    uncertain = planner.plan(
        belief(trace_m2=1.9),
        observation(gnss_state=GnssState.DENIED),
        (0.0, 0.0, 4.0),
    )
    assert nominal.intent.vz_mps == pytest.approx(config.max_vertical_speed_mps * 0.5)
    assert 0.0 < uncertain.intent.vz_mps < nominal.intent.vz_mps


def test_health_covariance_staleness_and_target_equality_boundaries() -> None:
    planner = ClassicalPlanner()
    hold = planner.plan(
        belief(trace_m2=planner.config.hold_covariance_trace_m2),
        observation(),
        (3.0, 0.0, 1.0),
    )
    assert (hold.intent.mode_intent, hold.reason) == (FlightMode.HOLD, "HOLD_UNCERTAINTY")
    failsafe = planner.plan(
        belief(trace_m2=planner.config.failsafe_covariance_trace_m2),
        observation(),
        (3.0, 0.0, 1.0),
    )
    assert (failsafe.intent.mode_intent, failsafe.reason) == (
        FlightMode.FAILSAFE,
        "FAILSAFE_UNCERTAINTY",
    )
    critical = planner.plan(
        belief(health=EstimatorHealth.CRITICAL), observation(), (3.0, 0.0, 1.0)
    )
    assert critical.intent.mode_intent is FlightMode.FAILSAFE
    poor = planner.plan(
        belief(health=EstimatorHealth.POOR), observation(), (3.0, 0.0, 1.0)
    )
    assert poor.intent.mode_intent is FlightMode.HOLD

    fresh_boundary = planner.plan(
        belief(timestamp_s=1.0),
        observation(timestamp_s=1.0 - planner.config.observation_max_age_s),
        (3.0, 0.0, 1.0),
    )
    assert fresh_boundary.intent.mode_intent is FlightMode.AUTO
    stale = planner.plan(
        belief(timestamp_s=1.0),
        observation(
            timestamp_s=math.nextafter(
                1.0 - planner.config.observation_max_age_s,
                -math.inf,
            )
        ),
        (3.0, 0.0, 1.0),
    )
    assert stale.reason == "STALE_OBSERVATION"
    with pytest.raises(ValueError, match="later than the belief"):
        planner.plan(
            belief(timestamp_s=1.0),
            observation(timestamp_s=math.nextafter(1.0, math.inf)),
            (3.0, 0.0, 1.0),
        )

    reached = planner.plan(
        belief(),
        observation(),
        (planner.config.waypoint_tolerance_m, 0.0, 1.0),
    )
    assert reached.reason == "TARGET_REACHED"
    assert reached.intent == NavigationIntent(0.0, 0.0, 0.0, 0.0, FlightMode.HOLD)


def test_uncertainty_speed_scale_is_continuous_and_monotone() -> None:
    planner = ClassicalPlanner()
    traces = (0.25, 0.5, 1.0, 2.0, 3.999)
    speeds = tuple(
        planner.plan(belief(trace_m2=value), observation(), (10.0, 0.0, 1.0)).intent.horizontal_speed_mps
        for value in traces
    )
    assert all(left >= right > 0.0 for left, right in zip(speeds, speeds[1:]))
    below = planner.plan(
        belief(trace_m2=math.nextafter(planner.config.nominal_covariance_trace_m2, 0.0)),
        observation(),
        (10.0, 0.0, 1.0),
    )
    at = planner.plan(
        belief(trace_m2=planner.config.nominal_covariance_trace_m2),
        observation(),
        (10.0, 0.0, 1.0),
    )
    assert below.intent.horizontal_speed_mps == at.intent.horizontal_speed_mps


def test_nominal_progress_prefers_full_scale_and_motion_floor_is_real() -> None:
    config = ClassicalPlannerConfig(candidate_heading_offsets_rad=(0.0,))
    planner = ClassicalPlanner(config)
    nominal = planner.plan(belief(trace_m2=0.2), observation(), (10.0, 0.0, 1.0))
    assert nominal.selected_candidate.speed_scale == 1.0
    assert nominal.intent.horizontal_speed_mps == pytest.approx(config.max_horizontal_speed_mps)

    near_hold = planner.plan(belief(trace_m2=3.999), observation(), (10.0, 0.0, 1.0))
    degraded = planner.plan(
        belief(trace_m2=3.0, health=EstimatorHealth.DEGRADED),
        observation(gnss_state=GnssState.DEGRADED),
        (10.0, 0.0, 1.0),
    )
    denied = planner.plan(
        belief(trace_m2=1.9),
        observation(gnss_state=GnssState.DENIED),
        (10.0, 0.0, 1.0),
    )
    for decision in (near_hold, degraded, denied):
        assert decision.intent.mode_intent is FlightMode.AUTO
        assert decision.intent.horizontal_speed_mps >= config.minimum_motion_speed_mps
        assert decision.intent.horizontal_speed_mps < nominal.intent.horizontal_speed_mps

    near_distance = config.waypoint_tolerance_m + 0.01
    near_target = planner.plan(
        belief(trace_m2=3.999), observation(), (near_distance, 0.0, 1.0)
    )
    assert near_target.intent.mode_intent is FlightMode.AUTO
    assert near_target.intent.horizontal_speed_mps == pytest.approx(
        near_distance / config.planning_horizon_s
    )
    assert near_target.intent.horizontal_speed_mps < config.minimum_motion_speed_mps
    assert near_target.selected_candidate.endpoint_enu_m == pytest.approx(
        (near_distance, 0.0, 1.0)
    )


def test_audit_invariants_reject_forged_or_ambiguous_decisions() -> None:
    valid = ClassicalPlanner().plan(belief(), observation(), (5.0, 0.0, 1.0))
    selected = valid.selected_candidate
    with pytest.raises(ValueError, match="unique"):
        replace(valid, candidates=valid.candidates + (valid.candidates[0],))
    with pytest.raises(ValueError, match="must match"):
        replace(
            valid,
            intent=NavigationIntent(
                selected.velocity_enu_mps[0] + 0.01,
                selected.velocity_enu_mps[1],
                selected.velocity_enu_mps[2],
                0.0,
                FlightMode.AUTO,
            ),
        )
    with pytest.raises(ValueError, match="non-AUTO"):
        replace(valid, intent=NavigationIntent(0.0, 0.0, 0.0, 0.0, FlightMode.HOLD))
    with pytest.raises(ValueError, match="unblocked"):
        replace(
            valid,
            candidates=tuple(
                replace(item, blocked=True) if item.index == valid.selected_candidate_index else item
                for item in valid.candidates
            ),
        )


def test_navigation_boundary_rejects_id_overlap_and_non_stripped_ids() -> None:
    obstacle = SphereObstacle("same", (1.0, 0.0, 1.0), 0.1)
    with pytest.raises(ValueError, match="disjoint"):
        observation(detected=(obstacle,), mapped=(obstacle,))
    with pytest.raises(ValueError, match="stripped"):
        observation(detected=(SphereObstacle(" padded ", (1.0, 0.0, 1.0), 0.1),))


def test_absurd_finite_geometry_and_environment_counts_fail_atomically() -> None:
    planner = ClassicalPlanner(ClassicalPlannerConfig(max_obstacles=1))
    with pytest.raises(ValueError, match="not representable"):
        planner.plan(
            belief(position=(-1e308, 0.0, 1.0)),
            observation(),
            (1e308, 0.0, 1.0),
        )
    too_many = observation(
        detected=(
            SphereObstacle("a", (1.0, 0.0, 1.0), 0.1),
            SphereObstacle("b", (2.0, 0.0, 1.0), 0.1),
        )
    )
    with pytest.raises(ValueError, match="obstacle bound"):
        planner.plan(belief(), too_many, (4.0, 0.0, 1.0))
    # A preceding rejected call cannot mutate the stateless planner.
    assert planner.plan(belief(), observation(), (4.0, 0.0, 1.0)) == planner.plan(
        belief(), observation(), (4.0, 0.0, 1.0)
    )


def test_weighted_cost_sum_overflow_is_value_error_and_atomic() -> None:
    config = ClassicalPlannerConfig(
        candidate_heading_offsets_rad=(0.0,),
        candidate_speed_scales=(1.0,),
        weight_path=1e308,
        weight_control=8e307,
    )
    planner = ClassicalPlanner(config)
    safe_target = (0.13, 0.0, 1.0)
    expected = planner.plan(belief(), observation(), safe_target)
    with pytest.raises(ValueError, match="not representable"):
        planner.plan(belief(), observation(), (3.0, 0.0, 1.0))
    assert planner.plan(belief(), observation(), safe_target) == expected


def test_classical_metrics_do_not_mislabel_localization_detour_as_avoidance() -> None:
    region = LocalizationRegion("left", (1.56, 0.9, 1.0), 0.75, 1.0)
    detour = ClassicalPlanner().plan(
        belief(), observation(regions=(region,)), (5.0, 0.0, 1.0)
    )
    metrics = ClassicalMetrics.from_decisions((detour,))
    assert detour.selected_candidate.heading_offset_rad != 0.0
    assert metrics.obstacle_avoidance_count == 0
    with pytest.raises(ValueError, match="finite"):
        ClassicalMetrics(1, 1, 0, 0, 0, math.inf)
    with pytest.raises(ValueError, match="finite"):
        ClassicalMetrics(1, 1, 0, 0, 0, True)


def test_navigation_package_has_no_truth_or_isaac_runtime_dependency() -> None:
    from pathlib import Path

    sources = tuple(Path("src/saarthi/navigation").glob("*.py"))
    assert sources
    for source in sources:
        text = source.read_text(encoding="utf-8")
        assert "SensorTruth" not in text
        assert "import omni" not in text
        assert "import isaaclab" not in text


def test_planner_adapter_composes_with_existing_geometric_controller() -> None:
    current = belief(trace_m2=0.3)
    planner = ClassicalPlanner()
    decision = planner.plan(current, observation(), (4.0, 1.0, 1.5))
    setpoint = intent_to_position_setpoint(
        decision.intent,
        current.position_enu_m,
        0.25,
        planner.config,
    )
    controller = GeometricPositionController(
        position_kp=(1.5, 1.5, 2.0),
        velocity_kd=(1.5, 1.5, 1.5),
        attitude_kp=(0.007, 0.007, 0.003),
        angular_kd=(0.001, 0.001, 0.001),
        max_horizontal_accel=2.0,
        max_thrust_ratio=1.9,
        max_moment=(0.01, 0.01, 0.006),
    )
    command = controller.compute(
        position=current.position_enu_m,
        velocity=current.velocity_enu_mps,
        quaternion=(1.0, 0.0, 0.0, 0.0),
        angular_velocity_body=(0.0, 0.0, 0.0),
        target=setpoint,
        mass=0.03,
    )
    assert all(
        math.isfinite(value)
        for value in (command.thrust, command.position_error, *command.moment, *command.motors)
    )
    assert 0.0 <= command.thrust <= 1.9 * 0.03 * 9.81
    assert all(
        abs(value) <= limit
        for value, limit in zip(command.moment, (0.01, 0.01, 0.006), strict=True)
    )
    assert all(value >= 0.0 for value in command.motors)


def test_position_setpoint_adapter_has_explicit_conservative_modes() -> None:
    position = (1.0, 2.0, 3.0)
    assert intent_to_position_setpoint(
        NavigationIntent(0.0, 0.0, 0.0, 0.0, FlightMode.HOLD),
        position,
        0.2,
    ) == position
    with pytest.raises(ValueError, match="zero intent"):
        intent_to_position_setpoint(
            NavigationIntent(0.1, 0.0, 0.0, 0.0, FlightMode.HOLD),
            position,
            0.2,
        )
    for mode in (FlightMode.FAILSAFE, FlightMode.LAND, FlightMode.RTL):
        with pytest.raises(ValueError, match="dedicated mode adapter"):
            intent_to_position_setpoint(
                NavigationIntent(0.0, 0.0, 0.0, 0.0, mode),
                position,
                0.2,
            )
