from __future__ import annotations

from saarthi.estimation import BeliefState
from saarthi.navigation import ClassicalPlanner, NavigationObservation
from saarthi.sensors import GnssState
from saarthi.shield import EstimatorHealth, FlightMode


def _belief(timestamp_s: float, position: tuple[float, float, float], trace: float) -> BeliefState:
    diagonal = trace / 3.0
    covariance = tuple(
        tuple(diagonal if row == column and row < 3 else (0.05 if row == column else 0.0) for column in range(6))
        for row in range(6)
    )
    return BeliefState(
        timestamp_s,
        position,
        (0.0, 0.0, 0.0),
        covariance,
        trace,
        EstimatorHealth.GOOD,
    )


def test_deterministic_pure_python_gnss_denied_navigation_rollout() -> None:
    """Evaluator-only kinematics; the planner receives belief, never rollout truth."""

    planner = ClassicalPlanner()
    target = (4.0, 0.0, 1.0)

    def run() -> tuple[tuple[float, float, float], tuple]:
        position = (0.0, 0.0, 1.0)
        trace = 0.30
        decisions = []
        dt_s = 0.10
        for step in range(200):
            timestamp_s = step * dt_s
            current_belief = _belief(timestamp_s, position, trace)
            measured_support = NavigationObservation(
                timestamp_s=timestamp_s,
                gnss_state=GnssState.DENIED,
                flow_valid=True,
                flow_quality=0.85,
                range_valid=True,
                range_m=1.0,
            )
            decision = planner.plan(current_belief, measured_support, target)
            decisions.append(decision)
            if decision.reason == "TARGET_REACHED":
                break
            assert decision.intent.mode_intent is FlightMode.AUTO
            position = (
                position[0] + decision.intent.vx_mps * dt_s,
                position[1] + decision.intent.vy_mps * dt_s,
                position[2] + decision.intent.vz_mps * dt_s,
            )
            # A deterministic evaluator model of bounded filter drift with
            # flow/range corrections; this value enters only through belief.
            trace = min(1.0, trace + 0.001)
        return position, tuple(decisions)

    first_position, first_decisions = run()
    second_position, second_decisions = run()
    assert first_position == second_position
    assert first_decisions == second_decisions
    assert first_decisions[-1].reason == "TARGET_REACHED"
    assert abs(first_position[0] - target[0]) <= planner.config.waypoint_tolerance_m
    assert len(first_decisions) < 200
