from pathlib import Path

import pytest

from saarthi.embedded import (
    EmbeddedShield,
    compile_embedded_library,
    monitor_flight_envelope,
    property_mask,
    run_equivalence,
)
from saarthi.shield import (
    EstimatorHealth,
    FlightMode,
    NavigationIntent,
    RuntimeShield,
    SafetyProperty,
    ShieldConfig,
    ShieldContext,
    ShieldDecision,
    SphereObstacle,
)


@pytest.fixture(scope="module")
def embedded_library(tmp_path_factory):
    path, command = compile_embedded_library(tmp_path_factory.mktemp("embedded_build"))
    return path, command


def context(**changes):
    values = {
        "position_m": (0.0, 0.0, 2.0),
        "velocity_mps": (0.0, 0.0, 0.0),
        "position_covariance_diag_m2": (0.1, 0.1, 0.1),
        "flow_quality": 1.0,
        "estimator_health": EstimatorHealth.GOOD,
        "tilt_rad": 0.0,
        "current_mode": FlightMode.AUTO,
        "automaton_state": "NAVIGATE",
        "safe_descent_authorized": False,
        "fallback_reachable": True,
        "obstacles": (),
    }
    values.update(changes)
    return ShieldContext(**values)


def test_python_compatibility_envelope_is_strict_and_finite():
    assert monitor_flight_envelope(altitude_m=2, speed_mps=1)
    assert monitor_flight_envelope(altitude_m=0.1, speed_mps=5.0)
    assert not monitor_flight_envelope(altitude_m=0, speed_mps=1)
    assert not monitor_flight_envelope(altitude_m=2, speed_mps=6)
    with pytest.raises(ValueError):
        monitor_flight_envelope(altitude_m=float("nan"), speed_mps=1)


def test_c_library_compiles_with_fixed_abi(embedded_library):
    path, command = embedded_library
    embedded = EmbeddedShield(path)
    assert path.is_file() and path.stat().st_size > 0
    assert Path(command[0]).name.lower() in {"cl.exe", "gcc.exe", "clang.exe"}
    assert embedded.structure_sizes == {
        "config": 168, "context": 336, "memory": 16, "result": 56
    }


@pytest.mark.parametrize(
    "candidate,ctx,expected_decision,expected_properties",
    [
        (
            NavigationIntent(0.2, 0.0, 0.0, 0.0, FlightMode.AUTO),
            context(), ShieldDecision.PASS, (),
        ),
        (
            NavigationIntent(4.0, 0.0, 0.0, 0.0, FlightMode.AUTO),
            context(), ShieldDecision.MODIFY, (SafetyProperty.FLIGHT_ENVELOPE,),
        ),
        (
            NavigationIntent(1.0, 0.0, 0.0, 0.0, FlightMode.AUTO),
            context(position_covariance_diag_m2=(1.0, 1.0, 1.0)),
            ShieldDecision.MODIFY, (SafetyProperty.HIGH_UNCERTAINTY_SPEED,),
        ),
        (
            NavigationIntent(0.0, 0.0, 0.0, 0.0, FlightMode.AUTO),
            context(fallback_reachable=False), ShieldDecision.FAILSAFE,
            (SafetyProperty.FAILSAFE_REACHABILITY,),
        ),
    ],
)
def test_compiled_decisions_match_python_boundaries(
    embedded_library, candidate, ctx, expected_decision, expected_properties
):
    path, _ = embedded_library
    config = ShieldConfig()
    python = RuntimeShield(config)
    embedded = EmbeddedShield(path, config)
    python_result = python.evaluate(
        candidate, ctx, dt_s=0.1, timestamp_s=0.0, policy_source="test"
    )
    c_result = embedded.step(candidate, ctx, dt_s=0.1)
    assert python_result.decision is c_result.decision is expected_decision
    assert c_result.candidate_property_mask == property_mask(expected_properties)
    assert c_result.executed_action.mode_intent is python_result.executed_action.mode_intent
    assert (
        c_result.executed_action.vx_mps,
        c_result.executed_action.vy_mps,
        c_result.executed_action.vz_mps,
        c_result.executed_action.yaw_rate_rps,
    ) == pytest.approx((
        python_result.executed_action.vx_mps,
        python_result.executed_action.vy_mps,
        python_result.executed_action.vz_mps,
        python_result.executed_action.yaw_rate_rps,
    ), abs=1e-10)


def test_two_thousand_stateful_random_steps_have_zero_mismatch(embedded_library):
    path, _ = embedded_library
    result = run_equivalence(path, seeds=(29, 30), steps_per_seed=1000)
    assert result["total_steps"] == 2000
    assert result["mismatches"] == 0
    assert result["maximum_action_delta"] <= 1e-10
    assert set(result["decision_counts"]) == {"FAILSAFE", "MODIFY", "OVERRIDE", "PASS"}


def test_embedded_core_is_fixed_size_and_has_no_dynamic_allocation():
    source = (Path(__file__).resolve().parents[1] / "src/saarthi/embedded/prahari_monitor.c").read_text(encoding="utf-8")
    header = (Path(__file__).resolve().parents[1] / "src/saarthi/embedded/prahari_monitor.h").read_text(encoding="utf-8")
    assert "PRAHARI_MAX_OBSTACLES 8" in header
    assert not any(token in source for token in ("malloc(", "calloc(", "realloc(", "free("))


def test_wrapper_rejects_more_than_fixed_obstacle_capacity(embedded_library):
    path, _ = embedded_library
    obstacles = tuple(
        SphereObstacle(f"O{index}", (float(index), 0.0, 2.0), 0.1)
        for index in range(9)
    )
    with pytest.raises(ValueError, match="at most 8"):
        EmbeddedShield(path).step(
            NavigationIntent(0.0, 0.0, 0.0, 0.0, FlightMode.HOLD),
            context(obstacles=obstacles),
            dt_s=0.1,
        )
