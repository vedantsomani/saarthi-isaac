from __future__ import annotations

from dataclasses import replace

import pytest

from saarthi.automata import DFA
from saarthi.config import load_yaml
from saarthi.shield import (
    EstimatorHealth,
    FlightMode,
    NavigationIntent,
    SafetyMonitorSuite,
    SafetyProperty,
    ShieldConfig,
    SphereObstacle,
    states_with_fallback_route,
)


def properties(violations) -> set[SafetyProperty]:
    return {violation.property for violation in violations}


def test_default_yaml_loads_as_valid_si_configuration(shield_config) -> None:
    loaded = ShieldConfig.from_mapping(load_yaml("configs/shield/default.yaml"))

    assert loaded.lookahead_steps == 8
    assert loaded.max_altitude_m == 30.0
    assert loaded.max_tilt_rad == pytest.approx(0.6108652381980153)


@pytest.mark.parametrize("dt_s", [0.0, -0.1, float("nan"), True])
def test_monitor_evaluate_rejects_invalid_time_step(
    shield_config, nominal_context, dt_s
) -> None:
    suite = SafetyMonitorSuite(shield_config)
    intent = NavigationIntent(0.0, 0.0, 0.0, 0.0, FlightMode.AUTO)

    with pytest.raises(ValueError, match="dt_s"):
        suite.evaluate(intent, nominal_context, dt_s)


def test_config_rejects_string_land_state_collection() -> None:
    with pytest.raises(ValueError, match="allowed_land_states"):
        ShieldConfig(allowed_land_states="LAND")


def test_config_allows_zero_flow_quality_threshold() -> None:
    assert ShieldConfig(flow_min_quality=0.0).flow_min_quality == 0.0


def test_config_rejects_whitespace_land_state() -> None:
    with pytest.raises(ValueError, match="allowed_land_states"):
        ShieldConfig(allowed_land_states=frozenset({"   "}))


def test_config_rejects_mode_table_without_universal_failsafe_edge() -> None:
    transitions = {
        mode: frozenset({mode})
        for mode in FlightMode
    }
    with pytest.raises(ValueError, match="must permit FAILSAFE"):
        ShieldConfig(mode_transitions=transitions)


def test_config_round_trips_audit_mapping(shield_config) -> None:
    assert ShieldConfig.from_mapping(shield_config.to_dict()) == shield_config


def test_p1_land_requires_authorized_descent_state(shield_config, nominal_context) -> None:
    suite = SafetyMonitorSuite(shield_config)
    land = NavigationIntent(0.0, 0.0, -0.2, 0.0, FlightMode.LAND)
    suite.update(nominal_context, 0.1)

    assert SafetyProperty.LAND_SEQUENCE in properties(
        suite.evaluate(land, nominal_context, 0.1)
    )
    allowed = replace(
        nominal_context,
        automaton_state="RETURN_HOME",
        safe_descent_authorized=True,
    )
    assert SafetyProperty.LAND_SEQUENCE not in properties(
        suite.evaluate(land, allowed, 0.1)
    )


def test_authorized_land_may_descend_below_normal_flight_floor(
    shield_config, context_with
) -> None:
    suite = SafetyMonitorSuite(shield_config)
    context = context_with(
        position_m=(0.0, 0.0, 0.12),
        current_mode=FlightMode.LAND,
        automaton_state="LAND",
        safe_descent_authorized=True,
    )
    land = NavigationIntent(0.0, 0.0, -0.1, 0.0, FlightMode.LAND)
    suite.update(context, 0.1)

    assert SafetyProperty.FLIGHT_ENVELOPE not in properties(
        suite.evaluate(land, context, 0.1)
    )


def test_authorized_land_cannot_predict_descent_below_ground(
    shield_config, context_with
) -> None:
    suite = SafetyMonitorSuite(shield_config)
    context = context_with(
        position_m=(0.0, 0.0, 0.02),
        current_mode=FlightMode.LAND,
        automaton_state="LAND",
        safe_descent_authorized=True,
    )
    land = NavigationIntent(0.0, 0.0, -0.1, 0.0, FlightMode.LAND)
    suite.update(context, 0.1)

    assert SafetyProperty.FLIGHT_ENVELOPE in properties(
        suite.evaluate(land, context, 0.1)
    )


def test_ground_land_can_transition_to_stationary_disarmed(
    shield_config, context_with
) -> None:
    suite = SafetyMonitorSuite(shield_config)
    context = context_with(
        position_m=(0.0, 0.0, 0.0),
        current_mode=FlightMode.LAND,
        automaton_state="LAND",
        safe_descent_authorized=True,
    )
    disarm = NavigationIntent(0.0, 0.0, 0.0, 0.0, FlightMode.DISARMED)
    suite.update(context, 0.1)

    assert not properties(suite.evaluate(disarm, context, 0.1))


def test_disarmed_ground_is_safe_but_airborne_disarm_is_not(
    shield_config, context_with
) -> None:
    suite = SafetyMonitorSuite(shield_config)
    disarm = NavigationIntent(0.0, 0.0, 0.0, 0.0, FlightMode.DISARMED)
    ground = context_with(
        position_m=(0.0, 0.0, 0.0),
        current_mode=FlightMode.DISARMED,
    )
    suite.update(ground, 0.1)
    assert not properties(suite.evaluate(disarm, ground, 0.1))

    airborne = replace(ground, position_m=(0.0, 0.0, 2.0))
    assert SafetyProperty.FLIGHT_ENVELOPE in properties(
        suite.evaluate(disarm, airborne, 0.1)
    )


def test_p2_high_uncertainty_limits_horizontal_speed(shield_config, context_with) -> None:
    suite = SafetyMonitorSuite(shield_config)
    context = context_with(position_covariance_diag_m2=(0.5, 0.5, 0.5))
    suite.update(context, 0.1)

    fast = NavigationIntent(0.6, 0.0, 0.0, 0.0, FlightMode.AUTO)
    boundary = NavigationIntent(0.5, 0.0, 0.0, 0.0, FlightMode.AUTO)
    assert SafetyProperty.HIGH_UNCERTAINTY_SPEED in properties(
        suite.evaluate(fast, context, 0.1)
    )
    assert SafetyProperty.HIGH_UNCERTAINTY_SPEED not in properties(
        suite.evaluate(boundary, context, 0.1)
    )


def test_p3_sustained_bad_flow_prohibits_descent(shield_config, context_with) -> None:
    suite = SafetyMonitorSuite(shield_config)
    bad_flow = context_with(flow_quality=0.1)
    descent = NavigationIntent(0.0, 0.0, -0.2, 0.0, FlightMode.AUTO)

    suite.update(bad_flow, 0.25)
    suite.update(bad_flow, 0.25)
    assert SafetyProperty.BAD_FLOW_DESCENT not in properties(
        suite.evaluate(descent, bad_flow, 0.25)
    )
    suite.update(bad_flow, 0.01)
    assert SafetyProperty.BAD_FLOW_DESCENT in properties(
        suite.evaluate(descent, bad_flow, 0.01)
    )
    suite.update(context_with(flow_quality=0.9), 0.1)
    assert suite.memory.bad_flow_duration_s == 0.0


def test_p4_critical_estimator_response_is_bounded_in_steps(shield_config, context_with) -> None:
    suite = SafetyMonitorSuite(shield_config)
    critical = context_with(estimator_health=EstimatorHealth.CRITICAL)
    continue_auto = NavigationIntent(0.1, 0.0, 0.0, 0.0, FlightMode.AUTO)
    hold = NavigationIntent(0.0, 0.0, 0.0, 0.0, FlightMode.HOLD)

    for _ in range(2):
        suite.update(critical, 0.1)
        assert SafetyProperty.CRITICAL_ESTIMATOR_RESPONSE not in properties(
            suite.evaluate(continue_auto, critical, 0.1)
        )
    suite.update(critical, 0.1)
    assert SafetyProperty.CRITICAL_ESTIMATOR_RESPONSE in properties(
        suite.evaluate(continue_auto, critical, 0.1)
    )
    assert SafetyProperty.CRITICAL_ESTIMATOR_RESPONSE not in properties(
        suite.evaluate(hold, critical, 0.1)
    )


@pytest.mark.parametrize(
    "intent, context_changes",
    [
        (NavigationIntent(6.0, 0.0, 0.0, 0.0, FlightMode.AUTO), {}),
        (NavigationIntent(0.0, 0.0, 2.0, 0.0, FlightMode.AUTO), {}),
        (NavigationIntent(0.0, 0.0, 0.0, 3.0, FlightMode.AUTO), {}),
        (NavigationIntent(0.0, 0.0, 0.0, 0.0, FlightMode.AUTO), {"tilt_rad": 0.7}),
        (
            NavigationIntent(1.0, 0.0, 0.0, 0.0, FlightMode.AUTO),
            {"position_m": (4.9, 0.0, 2.0)},
        ),
    ],
)
def test_p5_flight_envelope_detects_limits(
    shield_config, context_with, intent, context_changes
) -> None:
    suite = SafetyMonitorSuite(shield_config)
    context = context_with(**context_changes)
    suite.update(context, 0.2)

    violations = suite.evaluate(intent, context, 0.2)
    assert SafetyProperty.FLIGHT_ENVELOPE in properties(violations)


def test_p6_collision_horizon_reports_first_predicted_step(shield_config, context_with) -> None:
    suite = SafetyMonitorSuite(shield_config)
    context = context_with(
        obstacles=(SphereObstacle("tower", (1.5, 0.0, 2.0), 0.2),)
    )
    candidate = NavigationIntent(1.0, 0.0, 0.0, 0.0, FlightMode.AUTO)
    suite.update(context, 0.25)

    violation = next(
        value
        for value in suite.evaluate(candidate, context, 0.25)
        if value.property is SafetyProperty.COLLISION_HORIZON
    )
    assert violation.lookahead_step == 5


def test_p6_detects_sphere_crossed_between_lookahead_samples(
    shield_config, context_with
) -> None:
    config = replace(shield_config, lookahead_steps=1)
    suite = SafetyMonitorSuite(config)
    context = context_with(
        obstacles=(SphereObstacle("small", (0.6, 0.0, 2.0), 0.01),)
    )
    candidate = NavigationIntent(3.0, 0.0, 0.0, 0.0, FlightMode.AUTO)
    suite.update(context, 0.4)

    violation = next(
        value
        for value in suite.evaluate(candidate, context, 0.4)
        if value.property is SafetyProperty.COLLISION_HORIZON
    )
    assert violation.lookahead_step == 1


def test_repeated_evaluate_does_not_advance_temporal_memory(
    shield_config, context_with
) -> None:
    suite = SafetyMonitorSuite(shield_config)
    context = context_with(flow_quality=0.0)
    descent = NavigationIntent(0.0, 0.0, -0.1, 0.0, FlightMode.AUTO)
    suite.update(context, 0.2)

    first = suite.evaluate(descent, context, 0.2)
    second = suite.evaluate(descent, context, 0.7)
    assert first == second
    assert suite.memory.bad_flow_duration_s == pytest.approx(0.2)


def test_p7_command_mode_transition_validity(shield_config, context_with) -> None:
    suite = SafetyMonitorSuite(shield_config)
    disarmed = context_with(current_mode=FlightMode.DISARMED)
    candidate = NavigationIntent(0.0, 0.0, 0.0, 0.0, FlightMode.AUTO)
    suite.update(disarmed, 0.1)

    assert SafetyProperty.COMMAND_MODE_VALIDITY in properties(
        suite.evaluate(candidate, disarmed, 0.1)
    )


def test_p8_failsafe_reachability_requires_immediate_failsafe(
    shield_config, context_with
) -> None:
    suite = SafetyMonitorSuite(shield_config)
    trapped = context_with(fallback_reachable=False)
    auto = NavigationIntent(0.0, 0.0, 0.0, 0.0, FlightMode.AUTO)
    failsafe = NavigationIntent(0.0, 0.0, 0.0, 0.0, FlightMode.FAILSAFE)
    suite.update(trapped, 0.1)

    assert SafetyProperty.FAILSAFE_REACHABILITY in properties(
        suite.evaluate(auto, trapped, 0.1)
    )
    assert SafetyProperty.FAILSAFE_REACHABILITY not in properties(
        suite.evaluate(failsafe, trapped, 0.1)
    )


def test_supervisor_fallback_route_is_graph_reachability() -> None:
    supervisor = DFA(
        states={"AUTO", "HOLD", "RTL", "LAND", "TRAPPED"},
        alphabet={"hold", "rtl", "land"},
        transitions={
            ("AUTO", "hold"): "HOLD",
            ("HOLD", "rtl"): "RTL",
            ("RTL", "land"): "LAND",
            ("LAND", "land"): "LAND",
            ("TRAPPED", "hold"): "TRAPPED",
        },
        initial_state="AUTO",
        accepting_states={"LAND"},
    )

    assert states_with_fallback_route(supervisor, frozenset({"LAND"})) == frozenset(
        {"AUTO", "HOLD", "RTL", "LAND"}
    )
