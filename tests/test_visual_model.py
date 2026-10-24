import math

import pytest

from saarthi.autonomy.fsm import FlightState, FlightStateMachine
from saarthi.demo.visual_model import (
    NodeStatus,
    TrailBuffer,
    advance_phase,
    automaton_rows,
    covariance_ring_radius_m,
    fade_colors,
    node_status,
    rotor_rate_rps,
    transition_text,
)


def test_rotor_rate_is_zero_without_thrust_and_saturates():
    assert rotor_rate_rps(0.0, 0.5) == 0.0
    assert rotor_rate_rps(-1.0, 0.5) == 0.0
    assert rotor_rate_rps(10.0, 0.5, max_rate_rps=3.0) == 3.0
    assert rotor_rate_rps(0.125, 0.5, max_rate_rps=4.0) == pytest.approx(2.0)


def test_rotor_rate_rejects_bad_inputs():
    with pytest.raises(ValueError):
        rotor_rate_rps(float("nan"), 0.5)
    with pytest.raises(ValueError):
        rotor_rate_rps(0.1, 0.0)


def test_phase_wraps_and_stays_finite():
    phase = 0.0
    for _ in range(10_000):
        phase = advance_phase(phase, 3.0, 0.05)
    assert 0.0 <= phase < 2.0 * math.pi
    assert advance_phase(0.0, 1.0, 0.5) == pytest.approx(math.pi)


def test_covariance_ring_radius_clamps():
    assert covariance_ring_radius_m(0.0, 0.0) == 0.5
    assert covariance_ring_radius_m(4.0, 4.0) == pytest.approx(4.0)
    assert covariance_ring_radius_m(1e9, 1e9) == 40.0
    with pytest.raises(ValueError):
        covariance_ring_radius_m(-1.0, 0.0)


def test_trail_applies_spacing_and_capacity():
    trail = TrailBuffer(min_spacing_m=1.0, max_points=3)
    assert trail.add((0.0, 0.0, 0.0))
    assert not trail.add((0.5, 0.0, 0.0))
    for x in (1.0, 2.0, 3.0, 4.0):
        assert trail.add((x, 0.0, 0.0))
    assert trail.points == ((2.0, 0.0, 0.0), (3.0, 0.0, 0.0), (4.0, 0.0, 0.0))
    with pytest.raises(ValueError):
        trail.add((math.inf, 0.0, 0.0))


def test_fade_colors_run_dim_to_full():
    colors = fade_colors(3, (1.0, 0.5, 0.0), floor=0.2)
    assert colors[0] == pytest.approx((0.2, 0.1, 0.0))
    assert colors[-1] == (1.0, 0.5, 0.0)
    assert fade_colors(0, (1.0, 1.0, 1.0)) == []
    assert fade_colors(1, (1.0, 1.0, 1.0)) == [(1.0, 1.0, 1.0)]


def test_automaton_rows_cover_every_state_once_in_flight_order():
    rows = automaton_rows()
    states = [row.state for row in rows]
    assert sorted(states, key=lambda s: s.value) == sorted(FlightState, key=lambda s: s.value)
    assert len(set(states)) == len(states)
    order = [row.state.value for row in rows]
    assert order == [
        "IDLE", "ARM", "TAKEOFF", "HOVER", "NAVIGATE", "AVOID_OBSTACLE",
        "RETURN_HOME", "LAND", "COMPLETE", "FAILSAFE",
    ]
    branch = next(row for row in rows if row.state is FlightState.AVOID_OBSTACLE)
    assert branch.indent == 1 and branch.entry == "obstacle_detected <-> path_clear"


def test_automaton_entry_events_match_the_transition_table():
    for row in automaton_rows():
        if row.indent or row.state in (FlightState.IDLE, FlightState.FAILSAFE):
            continue
        assert any(
            target is row.state and event.value == row.entry
            for (_state, event), target in FlightStateMachine.TRANSITIONS.items()
        )


def test_node_status_and_transition_text():
    visited = frozenset({FlightState.IDLE, FlightState.ARM})
    assert node_status(FlightState.TAKEOFF, FlightState.TAKEOFF, visited) is NodeStatus.CURRENT
    assert node_status(FlightState.ARM, FlightState.TAKEOFF, visited) is NodeStatus.VISITED
    assert node_status(FlightState.LAND, FlightState.TAKEOFF, visited) is NodeStatus.PENDING
    assert node_status(FlightState.FAILSAFE, FlightState.FAILSAFE, visited) is NodeStatus.FAULT
    assert transition_text(FlightState.HOVER, FlightState.NAVIGATE) == "delta(HOVER, stable) = NAVIGATE"
    assert transition_text(FlightState.IDLE, FlightState.IDLE) == "no transition yet"
    assert "unsafe_condition" in transition_text(FlightState.NAVIGATE, FlightState.FAILSAFE)
