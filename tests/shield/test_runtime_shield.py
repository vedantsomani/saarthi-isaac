from __future__ import annotations

from dataclasses import replace
import csv

import pytest

from saarthi.shield import (
    EstimatorHealth,
    FlightMode,
    InterventionLogger,
    MonitorMemory,
    NavigationIntent,
    RuntimeShield,
    SafetyMonitorSuite,
    SafetyProperty,
    ShieldConfig,
    ShieldContext,
    ShieldDecision,
    SphereObstacle,
)


def evaluate(shield, candidate, context, *, dt=0.1, timestamp=1.0):
    return shield.evaluate(
        candidate,
        context,
        dt_s=dt,
        timestamp_s=timestamp,
        policy_source="test_policy",
    )


def test_safe_action_passes_unchanged(shield_config, nominal_context) -> None:
    shield = RuntimeShield(shield_config)
    candidate = NavigationIntent(0.2, 0.1, 0.0, 0.1, FlightMode.AUTO)
    result = evaluate(shield, candidate, nominal_context)

    assert result.decision is ShieldDecision.PASS
    assert result.executed_action == candidate
    assert not result.candidate_violations
    assert not shield.interventions


def test_high_uncertainty_speed_is_modified_not_stopped(shield_config, context_with) -> None:
    shield = RuntimeShield(shield_config)
    context = context_with(position_covariance_diag_m2=(1.0, 1.0, 1.0))
    candidate = NavigationIntent(2.0, 0.0, 0.0, 0.0, FlightMode.AUTO)
    result = evaluate(shield, candidate, context)

    assert result.decision is ShieldDecision.MODIFY
    assert result.executed_action.horizontal_speed_mps == pytest.approx(0.5)
    assert result.executed_action.mode_intent is FlightMode.AUTO
    assert not result.residual_violations


def test_bad_flow_descent_is_modified_to_zero_vertical_rate(
    shield_config, context_with
) -> None:
    shield = RuntimeShield(shield_config)
    context = context_with(flow_quality=0.1)
    candidate = NavigationIntent(0.1, 0.0, -0.4, 0.0, FlightMode.AUTO)
    for index in range(6):
        result = evaluate(shield, candidate, context, timestamp=index * 0.1)

    assert result.decision is ShieldDecision.MODIFY
    assert result.executed_action.vz_mps == 0.0


def test_collision_prediction_overrides_with_hold(shield_config, context_with) -> None:
    shield = RuntimeShield(shield_config)
    context = context_with(
        obstacles=(SphereObstacle("wall", (1.0, 0.0, 2.0), 0.2),)
    )
    candidate = NavigationIntent(1.0, 0.0, 0.0, 0.0, FlightMode.AUTO)
    result = evaluate(shield, candidate, context, dt=0.2)

    assert result.decision is ShieldDecision.OVERRIDE
    assert result.executed_action == NavigationIntent(0.0, 0.0, 0.0, 0.0, FlightMode.HOLD)
    assert SafetyProperty.COLLISION_HORIZON in {
        value.property for value in result.candidate_violations
    }


def test_unauthorized_land_is_overridden_with_hold(shield_config, nominal_context) -> None:
    shield = RuntimeShield(shield_config)
    result = evaluate(
        shield,
        NavigationIntent(0.0, 0.0, -0.2, 0.0, FlightMode.LAND),
        nominal_context,
    )

    assert result.decision is ShieldDecision.OVERRIDE
    assert result.executed_action.mode_intent is FlightMode.HOLD


def test_ground_land_to_disarmed_passes_unchanged(shield_config, context_with) -> None:
    shield = RuntimeShield(shield_config)
    context = context_with(
        position_m=(0.0, 0.0, 0.0),
        current_mode=FlightMode.LAND,
        automaton_state="LAND",
        safe_descent_authorized=True,
    )
    disarm = NavigationIntent(0.0, 0.0, 0.0, 0.0, FlightMode.DISARMED)
    result = evaluate(shield, disarm, context)

    assert result.decision is ShieldDecision.PASS
    assert result.executed_action == disarm


def test_authorized_fast_land_is_projected_without_blocking_touchdown(
    shield_config, context_with
) -> None:
    shield = RuntimeShield(shield_config)
    context = context_with(
        position_m=(0.0, 0.0, 0.12),
        current_mode=FlightMode.LAND,
        automaton_state="LAND",
        safe_descent_authorized=True,
    )
    result = evaluate(
        shield,
        NavigationIntent(0.0, 0.0, -2.0, 0.0, FlightMode.LAND),
        context,
    )

    assert result.decision is ShieldDecision.MODIFY
    assert result.executed_action.mode_intent is FlightMode.LAND
    assert result.executed_action.vz_mps == pytest.approx(-0.24)
    assert not result.residual_violations


def test_critical_estimator_forces_failsafe_at_bound(shield_config, context_with) -> None:
    shield = RuntimeShield(shield_config)
    context = context_with(estimator_health=EstimatorHealth.CRITICAL)
    candidate = NavigationIntent(0.1, 0.0, 0.0, 0.0, FlightMode.AUTO)

    assert evaluate(shield, candidate, context, timestamp=0.0).decision is ShieldDecision.PASS
    assert evaluate(shield, candidate, context, timestamp=0.1).decision is ShieldDecision.PASS
    result = evaluate(shield, candidate, context, timestamp=0.2)
    assert result.decision is ShieldDecision.FAILSAFE
    assert result.executed_action.mode_intent is FlightMode.FAILSAFE


def test_missing_fallback_route_forces_failsafe(shield_config, context_with) -> None:
    shield = RuntimeShield(shield_config)
    context = context_with(fallback_reachable=False)
    result = evaluate(
        shield,
        NavigationIntent(0.0, 0.0, 0.0, 0.0, FlightMode.AUTO),
        context,
    )

    assert result.decision is ShieldDecision.FAILSAFE
    assert result.executed_action.mode_intent is FlightMode.FAILSAFE


def test_unrecoverable_current_envelope_violation_is_logged_as_residual_failsafe(
    shield_config, context_with
) -> None:
    shield = RuntimeShield(shield_config)
    context = context_with(tilt_rad=0.8)
    result = evaluate(
        shield,
        NavigationIntent(0.0, 0.0, 0.0, 0.0, FlightMode.AUTO),
        context,
    )

    assert result.decision is ShieldDecision.FAILSAFE
    assert SafetyProperty.FLIGHT_ENVELOPE in {
        value.property for value in result.residual_violations
    }


def test_shield_action_decisions_are_repeatable(shield_config, nominal_context) -> None:
    candidate = NavigationIntent(0.2, 0.0, 0.0, 0.0, FlightMode.AUTO)
    first = RuntimeShield(shield_config)
    second = RuntimeShield(shield_config)

    first_result = evaluate(first, candidate, nominal_context)
    second_result = evaluate(second, candidate, nominal_context)
    assert first_result.decision == second_result.decision
    assert first_result.executed_action == second_result.executed_action
    assert first_result.candidate_violations == second_result.candidate_violations


def test_intervention_record_and_metrics_include_required_fields(
    shield_config, context_with
) -> None:
    shield = RuntimeShield(shield_config)
    context = context_with(position_covariance_diag_m2=(1.0, 1.0, 1.0))
    result = evaluate(
        shield,
        NavigationIntent(2.0, 0.0, 0.0, 0.0, FlightMode.AUTO),
        context,
    )
    data = result.record.to_dict()
    summary = shield.metrics.summary()

    assert data["policy_source"] == "test_policy"
    assert data["automaton_state"] == "NAVIGATE"
    assert data["belief_values"]["covariance_trace_m2"] == 3.0
    assert data["belief_values"]["current_mode"] == "AUTO"
    assert data["dt_s"] == 0.1
    assert data["monitor_memory"]["critical_estimator_steps"] == 0
    assert data["shield_config"]["lookahead_steps"] == 5
    assert data["active_properties"] == ["P2_HIGH_UNCERTAINTY_SPEED"]
    assert data["lookahead_depth"] == 5
    assert data["computation_time_us"] >= 0.0
    assert summary["interventions"] == 1
    assert summary["intervention_rate"] == 1.0
    assert summary["residual_violation_count"] == 0


def test_intervention_record_contains_every_input_needed_to_replay_properties(
    shield_config, context_with
) -> None:
    shield = RuntimeShield(shield_config)
    original_context = context_with(
        obstacles=(SphereObstacle("wall", (1.0, 0.0, 2.0), 0.2),)
    )
    result = evaluate(
        shield,
        NavigationIntent(1.0, 0.0, 0.0, 0.0, FlightMode.AUTO),
        original_context,
        dt=0.2,
    )
    record = result.record
    belief = record.belief_values
    replay_context = ShieldContext(
        position_m=tuple(belief["position_m"]),
        velocity_mps=tuple(belief["velocity_mps"]),
        position_covariance_diag_m2=tuple(
            belief["position_covariance_diag_m2"]
        ),
        flow_quality=belief["flow_quality"],
        estimator_health=EstimatorHealth(belief["estimator_health"]),
        tilt_rad=belief["tilt_rad"],
        current_mode=FlightMode(belief["current_mode"]),
        automaton_state=belief["automaton_state"],
        safe_descent_authorized=belief["safe_descent_authorized"],
        fallback_reachable=belief["fallback_reachable"],
        obstacles=tuple(
            SphereObstacle(
                value["obstacle_id"],
                tuple(value["center_m"]),
                value["radius_m"],
            )
            for value in belief["obstacles"]
        ),
    )
    replay = SafetyMonitorSuite(ShieldConfig.from_mapping(record.shield_config))
    replay.memory = MonitorMemory(**record.monitor_memory)

    replayed = replay.evaluate(
        record.candidate_action, replay_context, record.dt_s
    )
    assert tuple(value.property for value in replayed) == record.active_properties


def test_intervention_csv_logs_only_non_pass_decisions(
    tmp_path, shield_config, context_with
) -> None:
    shield = RuntimeShield(shield_config)
    safe = evaluate(
        shield,
        NavigationIntent(0.1, 0.0, 0.0, 0.0, FlightMode.AUTO),
        context_with(),
    )
    unsafe = evaluate(
        shield,
        NavigationIntent(2.0, 0.0, 0.0, 0.0, FlightMode.AUTO),
        context_with(position_covariance_diag_m2=(1.0, 1.0, 1.0)),
        timestamp=2.0,
    )
    path = tmp_path / "events.csv"
    with InterventionLogger(path) as logger:
        logger.log(safe.record)
        logger.log(unsafe.record)

    rows = list(csv.DictReader(path.open(encoding="utf-8")))
    assert len(rows) == 1
    assert rows[0]["decision"] == "MODIFY"
    assert rows[0]["property"] == "P2_HIGH_UNCERTAINTY_SPEED"
