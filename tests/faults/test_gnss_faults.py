from __future__ import annotations

from math import isfinite
from pathlib import Path

import pytest

from saarthi.estimation import BeliefEstimator, EstimatorConfig
from saarthi.faults import (
    DegradedNoise,
    FaultConfig,
    FaultPlan,
    GnssFaultInjector,
    InjectionDecision,
    IntermittentFault,
    RandomFault,
    RealizedInterval,
    ScheduledFault,
    compile_fault_plan,
    load_fault_config,
    manifest_denial_schedule,
)
from saarthi.reproducibility import hash_config
from saarthi.sensors import (
    DeliveredSample,
    GnssSample,
    GnssState,
    SensorTruth,
    load_sensor_config,
)


def sample(
    timestamp_s: float,
    *,
    state: GnssState = GnssState.AVAILABLE,
    valid: bool = True,
) -> GnssSample:
    if not valid or state is GnssState.DENIED:
        return GnssSample(timestamp_s, None, None, GnssState.DENIED if state is GnssState.DENIED else state, False, 0.0)
    return GnssSample(timestamp_s, (10.0, 20.0, 30.0), (1.0, 2.0, 3.0), state, True, 0.9)


def config(**changes) -> FaultConfig:
    base = dict(
        seed=9,
        horizon_s=20.0,
        scheduled=(),
        random=(),
        intermittent=(),
        degraded_noise=DegradedNoise(1.0, 0.2, 0.5),
    )
    base.update(changes)
    return FaultConfig(**base)


def test_default_config_compiles_with_representative_fault_kinds() -> None:
    loaded = load_fault_config(Path("configs/faults/default.yaml"))
    plan = compile_fault_plan(loaded)
    assert {interval.source.split("[")[0] for interval in plan.intervals} == {
        "scheduled",
        "random",
        "intermittent",
        "recovery",
    }
    assert plan.horizon_s == 90.0
    assert loaded.recovery_delay_s == 1.0


def test_half_open_boundaries_and_recovery_are_auditable() -> None:
    injector = GnssFaultInjector(config(scheduled=(ScheduledFault(2.0, 4.0, GnssState.DENIED, 1),)))
    assert injector.inject(sample(1.999)).state is GnssState.AVAILABLE
    assert injector.inject(sample(2.0)).state is GnssState.DENIED
    assert injector.inject(sample(3.999)).state is GnssState.DENIED
    assert injector.inject(sample(4.0)).state is GnssState.AVAILABLE
    assert injector.decisions[-1].recovered is True
    assert injector.decisions[-1].reason == "available_passthrough"
    assert injector.decisions[-1].to_dict()["output_valid"] is True


def test_recovery_delay_emits_payload_free_state_before_availability() -> None:
    injector = GnssFaultInjector(
        config(
            recovery_delay_s=1.0,
            scheduled=(
                ScheduledFault(2.0, 4.0, GnssState.DENIED, 1),
            ),
        )
    )
    assert injector.inject(sample(3.999)).state is GnssState.DENIED
    start = injector.inject(sample(4.0))
    assert start == GnssSample(
        4.0,
        None,
        None,
        GnssState.RECOVERING,
        False,
        0.0,
    )
    assert injector.inject(sample(4.999)).state is GnssState.RECOVERING
    available = injector.inject(sample(5.0))
    assert available.state is GnssState.AVAILABLE
    assert injector.decisions[-1].recovered is True
    assert injector.plan.interval_at(4.0).source == "recovery[0]"


def test_recovery_inherits_ending_denial_priority_across_overlap() -> None:
    plan = compile_fault_plan(
        config(
            recovery_delay_s=1.0,
            scheduled=(
                ScheduledFault(0.0, 10.0, GnssState.DEGRADED, 0),
                ScheduledFault(2.0, 4.0, GnssState.DENIED, 1),
            ),
        )
    )
    assert plan.state_at(3.999) is GnssState.DENIED
    assert plan.state_at(4.0) is GnssState.RECOVERING
    assert plan.state_at(4.999) is GnssState.RECOVERING
    assert plan.state_at(5.0) is GnssState.DEGRADED
    assert plan.interval_at(4.0).priority == 1


def test_overlap_precedence_then_stable_declaration_order() -> None:
    low = ScheduledFault(1.0, 8.0, GnssState.DEGRADED, 1)
    high = ScheduledFault(2.0, 6.0, GnssState.DENIED, 2)
    tied = ScheduledFault(2.0, 6.0, GnssState.DEGRADED, 2)
    plan = compile_fault_plan(config(scheduled=(low, high, tied)))
    assert plan.state_at(1.0) is GnssState.DEGRADED
    assert plan.state_at(2.0) is GnssState.DENIED
    assert plan.interval_at(2.0).source == "scheduled[1]"
    assert plan.state_at(6.0) is GnssState.DEGRADED


def test_random_plan_repeats_for_seed_and_changes_when_reseeded() -> None:
    fault = RandomFault(0.0, 20.0, 1.0, 4, GnssState.DENIED, 1)
    cfg = config(random=(fault,))
    first = compile_fault_plan(cfg, seed=1)
    assert first == compile_fault_plan(cfg, seed=1)
    assert first.to_dict() != compile_fault_plan(cfg, seed=2).to_dict()


def test_intermittent_fault_and_recovery_follow_on_off_periods() -> None:
    cfg = config(intermittent=(IntermittentFault(1.0, 8.0, 2.0, 1.0, GnssState.DENIED, 1),))
    plan = compile_fault_plan(cfg)
    assert [
        plan.state_at(t)
        for t in (1.0, 2.999, 3.0, 4.0, 5.999, 6.0, 7.999)
    ] == [
        GnssState.DENIED,
        GnssState.DENIED,
        GnssState.AVAILABLE,
        GnssState.DENIED,
        GnssState.DENIED,
        GnssState.AVAILABLE,
        GnssState.DENIED,
    ]


def test_all_gnss_states_are_supported_by_each_compiled_schedule_kind() -> None:
    cfg = config(
        scheduled=(ScheduledFault(0.0, 1.0, GnssState.AVAILABLE, 1),),
        random=(RandomFault(1.0, 3.0, 1.0, 1, GnssState.DEGRADED, 1),),
        intermittent=(IntermittentFault(3.0, 5.0, 1.0, 1.0, GnssState.DENIED, 1),),
    )
    plan = compile_fault_plan(cfg)
    assert {interval.state for interval in plan.intervals} == {
        GnssState.AVAILABLE,
        GnssState.DEGRADED,
        GnssState.DENIED,
    }
    recovering = compile_fault_plan(
        config(
            recovery_delay_s=0.5,
            scheduled=(
                ScheduledFault(0.0, 1.0, GnssState.DENIED, 1),
            ),
        )
    )
    assert recovering.state_at(1.0) is GnssState.RECOVERING


def test_injector_is_measurement_boundary_only_and_never_restores_source_denial() -> None:
    injector = GnssFaultInjector(config())
    truth = SensorTruth(0.0, (1.0, 2.0, 3.0), (0.0, 0.0, 0.0), (0.0, 0.0, 0.0))
    with pytest.raises(TypeError, match="GnssSample"):
        injector.inject(truth)  # type: ignore[arg-type]
    denied = sample(0.0, state=GnssState.DENIED)
    assert injector.inject(denied) is denied
    assert injector.decisions[-1].reason == "source_invalid_preserved"


def test_denial_strips_numeric_payload_and_source_denial_wins() -> None:
    injector = GnssFaultInjector(config(scheduled=(ScheduledFault(0.0, 2.0, GnssState.DENIED, 1),)))
    output = injector.inject(sample(1.0))
    assert output == GnssSample(1.0, None, None, GnssState.DENIED, False, 0.0)
    # A denied upstream sample remains denied even if the plan has recovered.
    assert injector.inject(sample(3.0, state=GnssState.DENIED)).state is GnssState.DENIED


def test_degraded_measurement_uses_no_truth_and_applies_configured_noise_quality() -> None:
    cfg = config(
        seed=44,
        scheduled=(ScheduledFault(0.0, 2.0, GnssState.DEGRADED, 1),),
        degraded_noise=DegradedNoise(2.0, 0.4, 0.25),
    )
    output = GnssFaultInjector(cfg).inject(sample(1.0))
    assert output.state is GnssState.DEGRADED and output.valid
    assert output.quality == 0.225
    assert output.position_enu_m != (10.0, 20.0, 30.0)
    assert output.velocity_enu_mps != (1.0, 2.0, 3.0)


def test_hidden_noise_draws_are_aligned_after_different_early_schedule() -> None:
    noise = DegradedNoise(1.0, 1.0, 0.5)
    degraded_late = ScheduledFault(3.0, 4.0, GnssState.DEGRADED, 1)
    a = GnssFaultInjector(config(scheduled=(degraded_late,), degraded_noise=noise))
    b = GnssFaultInjector(
        config(
            scheduled=(
                ScheduledFault(0.0, 1.0, GnssState.DENIED, 1),
                degraded_late,
            ),
            degraded_noise=noise,
        )
    )
    for timestamp in (0.0, 1.0, 2.0):
        a.inject(sample(timestamp))
        b.inject(sample(timestamp))
    assert a.inject(sample(3.0)) == b.inject(sample(3.0))


def test_plan_replay_hash_and_manifest_denial_bridge_are_exact() -> None:
    cfg = config(
        scheduled=(
            ScheduledFault(1.0, 5.0, GnssState.DENIED, 1),
            ScheduledFault(2.0, 3.0, GnssState.DEGRADED, 2),
        )
    )
    plan = compile_fault_plan(cfg)
    replay = FaultPlan.from_json(plan.to_json())
    assert replay == plan and replay.hash == plan.hash and len(plan.hash) == 64
    assert plan.hash == hash_config(plan.to_dict())
    assert plan.config_hash == cfg.hash == hash_config(cfg.to_dict())
    assert [
        (item.start_s, item.end_s)
        for item in plan.denial_schedule(upstream_denials=())
    ] == [(1.0, 2.0), (3.0, 5.0)]


def test_manifest_bridge_merges_upstream_and_injected_denials() -> None:
    fault_config = load_fault_config(Path("configs/faults/default.yaml"))
    sensor_config = load_sensor_config(Path("configs/sensors/default.yaml"))
    schedule = manifest_denial_schedule(
        compile_fault_plan(fault_config),
        sensor_config.gnss,
    )
    spans = [(item.start_s, item.end_s) for item in schedule]
    assert (12.0, 18.0) in spans
    assert (45.0, 56.5) in spans


def test_reset_reuses_current_seed_or_reseeds_plan_and_audit() -> None:
    cfg = config(random=(RandomFault(0.0, 10.0, 1.0, 3, GnssState.DENIED, 1),))
    injector = GnssFaultInjector(cfg)
    original = injector.plan.to_dict()
    injector.inject(sample(0.0))
    injector.reset()
    assert injector.plan.to_dict() == original and injector.decisions == ()
    injector.reset(77)
    assert injector.seed == 77 and injector.plan.to_dict() != original


def test_reset_exactly_replays_noise_outputs_and_audit() -> None:
    cfg = config(
        scheduled=(ScheduledFault(0.0, 3.0, GnssState.DEGRADED, 1),)
    )
    injector = GnssFaultInjector(cfg)
    first = tuple(injector.inject(sample(t)) for t in (0.0, 1.0, 2.0))
    first_audit = injector.decisions
    injector.reset()
    second = tuple(injector.inject(sample(t)) for t in (0.0, 1.0, 2.0))
    assert second == first
    assert injector.decisions == first_audit


def test_rejected_inject_is_atomic_for_noise_time_and_audit() -> None:
    cfg = config(
        scheduled=(ScheduledFault(0.0, 3.0, GnssState.DEGRADED, 1),)
    )
    probed = GnssFaultInjector(cfg)
    control = GnssFaultInjector(cfg)
    assert probed.inject(sample(1.0)) == control.inject(sample(1.0))
    before = probed.decisions
    with pytest.raises(ValueError, match="non-decreasing"):
        probed.inject(sample(0.5))
    assert probed.decisions == before
    assert probed.inject(sample(2.0)) == control.inject(sample(2.0))
    assert probed.decisions == control.decisions


@pytest.mark.parametrize(
    "mapping",
    [
        {"seed": 1},
        {
            "seed": 1,
            "horizon_s": 2.0,
            "scheduled": [],
            "random": [],
            "intermittent": [],
            "degraded_noise": {
                "position_sigma_m": 0.0,
                "velocity_sigma_mps": 0.0,
                "quality_scale": 1.0,
            },
            "unexpected": 1,
        },
    ],
)
def test_config_rejects_unknown_or_missing_fields(mapping) -> None:
    with pytest.raises(ValueError):
        FaultConfig.from_mapping(mapping)


def test_plan_checks_horizon_monotonicity_and_severity_before_declaration_order() -> None:
    same_priority = (
        ScheduledFault(1.0, 2.0, GnssState.AVAILABLE, 1),
        ScheduledFault(1.0, 2.0, GnssState.DEGRADED, 1),
        ScheduledFault(1.0, 2.0, GnssState.RECOVERING, 1),
        ScheduledFault(1.0, 2.0, GnssState.DENIED, 1),
    )
    assert (
        compile_fault_plan(config(scheduled=same_priority[:2])).state_at(1.5)
        is GnssState.DEGRADED
    )
    assert (
        compile_fault_plan(config(scheduled=same_priority[:3])).state_at(1.5)
        is GnssState.RECOVERING
    )
    plan = compile_fault_plan(config(scheduled=same_priority))
    assert plan.state_at(1.5) is GnssState.DENIED
    with pytest.raises(ValueError, match="horizon"):
        plan.state_at(-0.001)
    injector = GnssFaultInjector(config(scheduled=same_priority))
    injector.inject(sample(2.0))
    with pytest.raises(ValueError, match="non-decreasing"):
        injector.inject(sample(1.0))
    with pytest.raises(ValueError, match="horizon"):
        injector.inject(sample(20.1))


def test_invalid_non_denied_source_becomes_canonical_denial_when_requested() -> None:
    injector = GnssFaultInjector(config(scheduled=(ScheduledFault(0.0, 1.0, GnssState.DENIED, 1),)))
    invalid_available = GnssSample(0.5, None, None, GnssState.AVAILABLE, False, 0.0)
    output = injector.inject(invalid_available)
    assert output.state is GnssState.DENIED and not output.valid
    assert injector.decisions[-1].input_state is GnssState.AVAILABLE


@pytest.mark.parametrize(
    "requested, expected, reason",
    [
        (
            GnssState.AVAILABLE,
            GnssState.RECOVERING,
            "source_recovering_preserved",
        ),
        (
            GnssState.DEGRADED,
            GnssState.RECOVERING,
            "source_recovering_preserved",
        ),
        (GnssState.DENIED, GnssState.DENIED, "fault_denied"),
        (
            GnssState.RECOVERING,
            GnssState.RECOVERING,
            "source_recovering_preserved",
        ),
    ],
)
def test_source_recovering_precedence_is_payload_free(
    requested: GnssState,
    expected: GnssState,
    reason: str,
) -> None:
    scheduled = (
        ()
        if requested is GnssState.AVAILABLE
        else (ScheduledFault(0.0, 1.0, requested, 1),)
    )
    injector = GnssFaultInjector(config(scheduled=scheduled))
    source = GnssSample(
        0.5,
        None,
        None,
        GnssState.RECOVERING,
        False,
        0.0,
    )
    output = injector.inject(source)
    assert output.state is expected
    assert not output.valid and output.position_enu_m is None
    assert output.velocity_enu_mps is None and output.quality == 0.0
    assert injector.decisions[-1].requested_state is requested
    assert injector.decisions[-1].reason == reason


def test_explicit_replay_plan_survives_reset_without_seed() -> None:
    cfg = config(random=(RandomFault(0.0, 10.0, 1.0, 2, GnssState.DENIED, 1),))
    replay = compile_fault_plan(cfg, seed=77)
    injector = GnssFaultInjector(cfg, plan=replay)
    injector.inject(sample(0.0))
    injector.reset()
    assert injector.plan == replay and injector.decisions == ()
    mismatched = config(
        random=cfg.random,
        degraded_noise=DegradedNoise(2.0, 0.2, 0.5),
    )
    with pytest.raises(ValueError, match="config hash"):
        GnssFaultInjector(mismatched, plan=replay)


def test_effective_source_recovery_is_recorded_even_without_plan_transition() -> None:
    injector = GnssFaultInjector(config())
    injector.inject(sample(0.0, state=GnssState.DENIED))
    assert injector.decisions[-1].recovered is False
    injector.inject(sample(1.0))
    assert injector.decisions[-1].recovered is True
    assert injector.decisions[-1].output_valid is True


def test_valid_degradation_to_available_is_not_counted_as_recovery() -> None:
    injector = GnssFaultInjector(
        config(
            scheduled=(
                ScheduledFault(0.0, 1.0, GnssState.DEGRADED, 1),
            )
        )
    )
    injector.inject(sample(0.5))
    injector.inject(sample(1.0))
    assert not any(decision.recovered for decision in injector.decisions)


def test_bounded_intermittent_config_rejects_ratio_overflow() -> None:
    with pytest.raises(ValueError, match="timestamp scale|more than"):
        IntermittentFault(
            0.0,
            1e308,
            1e-12,
            1e-12,
            GnssState.DENIED,
        )


def test_fault_durations_must_advance_at_configured_timestamp_scale() -> None:
    with pytest.raises(ValueError, match="timestamp scale"):
        RandomFault(
            1e16,
            1e16 + 20.0,
            1e-12,
            1,
            GnssState.DENIED,
        )
    with pytest.raises(ValueError, match="timestamp scale"):
        IntermittentFault(
            1e16,
            1e16 + 20.0,
            1e-12,
            2.0,
            GnssState.DENIED,
        )
    with pytest.raises(ValueError, match="recovery_delay_s"):
        FaultConfig(
            horizon_s=1e16,
            recovery_delay_s=1e-12,
        )


def test_unrepresentable_integer_config_value_uses_value_error() -> None:
    with pytest.raises(ValueError, match="representable"):
        FaultConfig(horizon_s=10**400)


def test_all_canonical_integer_fields_are_bounded() -> None:
    with pytest.raises(ValueError, match="32-bit"):
        ScheduledFault(0.0, 1.0, GnssState.DENIED, 10**5000)
    with pytest.raises(ValueError, match="typed fields"):
        RealizedInterval(
            0.0,
            1.0,
            GnssState.DENIED,
            10**5000,
            0,
            "scheduled[0]",
        )
    with pytest.raises(ValueError, match="typed fields"):
        RealizedInterval(
            0.0,
            1.0,
            GnssState.DENIED,
            1,
            10**5000,
            "scheduled[0]",
        )


def test_declaration_count_is_bounded_even_when_random_count_is_zero() -> None:
    zero = RandomFault(0.0, 1.0, 0.5, 0, GnssState.DENIED, 1)
    with pytest.raises(ValueError, match="declarations"):
        config(random=(zero,) * 10_001)


def test_total_realized_count_is_bounded_across_declarations() -> None:
    maximum = RandomFault(
        0.0,
        1.0,
        0.5,
        10_000,
        GnssState.AVAILABLE,
        1,
    )
    with pytest.raises(ValueError, match="realized intervals"):
        config(random=(maximum, maximum))


def test_replay_plan_must_be_exact_compiler_output() -> None:
    cfg = config(
        scheduled=(ScheduledFault(1.0, 2.0, GnssState.DENIED, 1),)
    )
    fabricated = FaultPlan(cfg.seed, cfg.horizon_s, cfg.hash, ())
    with pytest.raises(ValueError, match="does not match"):
        GnssFaultInjector(cfg, plan=fabricated)


def test_replay_plan_rejects_duplicate_order_and_unstripped_sources() -> None:
    first = RealizedInterval(0.0, 1.0, GnssState.DENIED, 1, 0, "scheduled[0]")
    duplicate = RealizedInterval(1.0, 2.0, GnssState.DEGRADED, 1, 0, "scheduled[1]")
    with pytest.raises(ValueError, match="unique"):
        FaultPlan(1, 2.0, "0" * 64, (first, duplicate))
    with pytest.raises(ValueError, match="stripped"):
        RealizedInterval(0.0, 1.0, GnssState.DENIED, 1, 0, " source")
    same_source = RealizedInterval(
        1.0,
        2.0,
        GnssState.DEGRADED,
        1,
        1,
        "scheduled[0]",
    )
    with pytest.raises(ValueError, match="sources"):
        FaultPlan(1, 2.0, "0" * 64, (first, same_source))


def test_decision_validation_rejects_blank_audit_reason() -> None:
    with pytest.raises(ValueError, match="invalid types"):
        InjectionDecision(
            0.0,
            GnssState.AVAILABLE,
            GnssState.AVAILABLE,
            GnssState.AVAILABLE,
            None,
            True,
            True,
            False,
            " ",
        )


def test_public_replay_and_audit_constructors_normalize_huge_integers() -> None:
    interval = {
        "start_s": 10**400,
        "end_s": 1.0,
        "state": "DENIED",
        "priority": 1,
        "order": 0,
        "source": "scheduled[0]",
    }
    with pytest.raises(ValueError, match="representable"):
        RealizedInterval.from_mapping(interval)
    with pytest.raises(ValueError, match="representable"):
        FaultPlan.from_mapping(
            {
                "seed": 1,
                "horizon_s": 10**400,
                "config_hash": "0" * 64,
                "intervals": [],
            }
        )
    with pytest.raises(ValueError, match="representable"):
        InjectionDecision(
            10**400,
            GnssState.AVAILABLE,
            GnssState.AVAILABLE,
            GnssState.AVAILABLE,
            None,
            True,
            True,
            False,
            "available_passthrough",
        )


def test_yaml_rejects_duplicate_keys_and_outputs_remain_finite(tmp_path: Path) -> None:
    path = tmp_path / "duplicate.yaml"
    path.write_text(
        "seed: 1\nseed: 2\nhorizon_s: 1\nscheduled: []\nrandom: []\n"
        "intermittent: []\ndegraded_noise: {position_sigma_m: 0, "
        "velocity_sigma_mps: 0, quality_scale: 1}\n",
        encoding="utf-8",
    )
    with pytest.raises(ValueError, match="duplicate"):
        load_fault_config(path)
    cfg = config(
        scheduled=(ScheduledFault(0.0, 1.0, GnssState.DEGRADED, 1),),
        degraded_noise=DegradedNoise(1e308, 1e308, 0.5),
    )
    output = GnssFaultInjector(cfg).inject(
        GnssSample(
            0.5,
            (1e308, 1e308, 1e308),
            (1e308, 1e308, 1e308),
            GnssState.AVAILABLE,
            True,
            1.0,
        )
    )
    assert all(isfinite(value) for value in output.position_enu_m + output.velocity_enu_mps)


def test_plan_json_rejects_duplicate_and_nonfinite_values() -> None:
    with pytest.raises(ValueError, match="duplicate"):
        FaultPlan.from_json(
            '{"seed":1,"seed":2,"horizon_s":1,"config_hash":"'
            + "0" * 64
            + '","intervals":[]}'
        )


def test_fault_injector_to_estimator_denial_growth_and_recovery() -> None:
    injector = GnssFaultInjector(
        config(
            scheduled=(
                ScheduledFault(1.0, 3.0, GnssState.DENIED, 1),
            )
        )
    )
    estimator = BeliefEstimator(
        EstimatorConfig(
            reorder_lag_s=0.0,
            innovation_gate_nis=None,
        )
    )
    denial_trace = 0.0
    restored_trace = 0.0
    for sequence, timestamp_s in enumerate((0.0, 1.0, 2.0, 3.0, 4.0)):
        measured = GnssSample(
            timestamp_s,
            (0.0, 0.0, 0.0),
            (0.0, 0.0, 0.0),
            GnssState.AVAILABLE,
            True,
            1.0,
        )
        injected = injector.inject(measured)
        estimator.ingest(DeliveredSample(injected, timestamp_s, sequence))
        if timestamp_s == 3.0:
            denial_trace = estimator.belief.covariance_trace_m2
        if timestamp_s == 4.0:
            restored_trace = estimator.belief.covariance_trace_m2
    estimator.flush()

    assert estimator.metrics.dropout_count == 2
    assert estimator.metrics.out_of_sequence_count == 0
    assert restored_trace < denial_trace
    assert injector.decisions[3].recovered is True
    with pytest.raises(ValueError, match="non-finite"):
        FaultPlan.from_json(
            '{"seed":NaN,"horizon_s":1,"config_hash":"'
            + "0" * 64
            + '","intervals":[]}'
        )
