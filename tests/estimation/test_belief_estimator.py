from __future__ import annotations

import math
from pathlib import Path

import pytest

from saarthi.estimation import (
    BeliefEstimator,
    EstimatorConfig,
    EvaluationSample,
    EstimatorMetrics,
    InnovationRecord,
    load_estimator_config,
    rmse,
    rotate_body_to_enu,
    trace_plot_data,
    trace_svg,
)
from saarthi.sensors import (
    DeliveredSample,
    GnssSample,
    GnssState,
    ImuSample,
    OpticalFlowSample,
    RangeSample,
    SensorSuite,
    SensorTruth,
    load_sensor_config,
)


IDENTITY = (1.0, 0.0, 0.0, 0.0)


def config(**changes: object) -> EstimatorConfig:
    values: dict[str, object] = {
        "initial_covariance": tuple(tuple(1.0 if row == column else 0.0 for column in range(6)) for row in range(6)),
        "acceleration_process_noise_std_mps2_sqrt_hz": 0.2,
        "innovation_gate_nis": None,
        "reorder_lag_s": 0.0,
        "health_degraded_trace_m2": 20.0,
        "health_poor_trace_m2": 40.0,
        "health_critical_trace_m2": 80.0,
    }
    values.update(changes)
    return EstimatorConfig(**values)  # type: ignore[arg-type]


def deliver(sample: object, sequence: int = 0, latency_s: float = 0.0) -> DeliveredSample:
    return DeliveredSample(sample, sample.timestamp_s + latency_s, sequence)  # type: ignore[arg-type,union-attr]


def test_kinematic_prediction_and_white_acceleration_covariance_growth() -> None:
    estimator = BeliefEstimator(config(acceleration_process_noise_std_mps2_sqrt_hz=0.3))
    state = estimator.predict(2.0, (1.0, 0.0, 9.80665), IDENTITY)

    assert state.position_enu_m == pytest.approx((2.0, 0.0, 0.0))
    assert state.velocity_enu_mps == pytest.approx((2.0, 0.0, 0.0))
    # Qpp = sigma^2 * dt^3 / 3, in addition to F P F'.
    assert state.covariance[0][0] == pytest.approx(5.0 + 0.3**2 * 8.0 / 3.0)
    assert state.covariance[0][3] == pytest.approx(2.0 + 0.3**2 * 2.0)


def test_covariance_stays_symmetric_and_grows_through_gnss_denial() -> None:
    estimator = BeliefEstimator(config())
    before = estimator.belief.covariance_trace_m2
    estimator.predict(5.0, (0.0, 0.0, 9.80665), IDENTITY)
    denied = GnssSample(5.0, None, None, GnssState.DENIED, False, 0.0)
    estimator.ingest(deliver(denied))
    state = estimator.flush()

    assert state.covariance_trace_m2 > before
    assert all(math.isfinite(value) for row in state.covariance for value in row)
    assert all(
        state.covariance[row][column] == pytest.approx(state.covariance[column][row])
        for row in range(6)
        for column in range(6)
    )
    assert estimator.metrics.dropout_count == 1


def test_recovering_gnss_is_a_distinct_payload_free_dropout() -> None:
    estimator = BeliefEstimator(config(reorder_lag_s=0.0))
    recovering = GnssSample(
        1.0,
        None,
        None,
        GnssState.RECOVERING,
        False,
        0.0,
    )
    estimator.ingest(deliver(recovering))
    estimator.flush()
    assert estimator.metrics.dropout_count == 1


def test_flow_constrains_horizontal_velocity_in_transformed_enu_frame() -> None:
    estimator = BeliefEstimator(config(optical_flow_velocity_std_mps=0.01))
    # 90 degree ENU yaw maps body forward to ENU north.
    yaw_90 = (math.sqrt(0.5), 0.0, 0.0, math.sqrt(0.5))
    flow = OpticalFlowSample(1.0, (1.5, 0.0), True, 1.0)
    estimator.ingest(deliver(flow), orientation_enu_from_body=yaw_90)
    state = estimator.flush()

    assert abs(state.velocity_enu_mps[0]) < 0.02
    assert state.velocity_enu_mps[1] == pytest.approx(1.5, abs=0.02)
    assert state.velocity_enu_mps[2] == pytest.approx(0.0)


def test_flow_uses_body_plane_observation_without_inventing_up_component() -> None:
    pitch_45 = (math.cos(math.pi / 8.0), 0.0, math.sin(math.pi / 8.0), 0.0)
    velocity_enu = (1.0, 2.0, 3.0)
    velocity_body = rotate_body_to_enu(
        velocity_enu, (pitch_45[0], -pitch_45[1], -pitch_45[2], -pitch_45[3])
    )
    estimator = BeliefEstimator(
        config(initial_velocity_enu_mps=velocity_enu, optical_flow_velocity_std_mps=0.01)
    )
    estimator.ingest(
        deliver(OpticalFlowSample(0.0, velocity_body[:2], True, 1.0)),
        orientation_enu_from_body=pitch_45,
    )
    state = estimator.flush()
    assert state.velocity_enu_mps == pytest.approx(velocity_enu)


def test_range_updates_enu_up_altitude_under_flat_ground_assumption() -> None:
    estimator = BeliefEstimator(config(range_altitude_std_m=0.01))
    estimator.ingest(deliver(RangeSample(1.0, 2.0, True, 1.0)))
    state = estimator.flush()
    assert state.position_enu_m[2] == pytest.approx(2.0, abs=0.03)
    assert state.covariance[2][2] < 0.01


def test_gnss_restoration_reduces_uncertainty_after_denial_prediction() -> None:
    estimator = BeliefEstimator(config())
    estimator.predict(8.0, (0.0, 0.0, 9.80665), IDENTITY)
    denied_trace = estimator.belief.covariance_trace_m2
    gnss = GnssSample(8.0, (0.0, 0.0, 0.0), (0.0, 0.0, 0.0), GnssState.AVAILABLE, True, 1.0)
    estimator.ingest(deliver(gnss))
    restored = estimator.flush()
    assert restored.covariance_trace_m2 < denied_trace
    assert estimator.metrics.accepted_count == 6


def test_degraded_gnss_is_weighted_less_than_available_gnss() -> None:
    available = BeliefEstimator(config())
    degraded = BeliefEstimator(config())
    available.ingest(
        deliver(
            GnssSample(
                0.0,
                (3.0, 0.0, 0.0),
                (0.0, 0.0, 0.0),
                GnssState.AVAILABLE,
                True,
                1.0,
            )
        )
    )
    degraded.ingest(
        deliver(
            GnssSample(
                0.0,
                (3.0, 0.0, 0.0),
                (0.0, 0.0, 0.0),
                GnssState.DEGRADED,
                True,
                1.0,
            )
        )
    )
    assert available.flush().position_enu_m[0] > degraded.flush().position_enu_m[0]


def test_low_quality_measurement_is_weighted_less() -> None:
    high = BeliefEstimator(config(range_altitude_std_m=0.2))
    low = BeliefEstimator(config(range_altitude_std_m=0.2))
    high.ingest(deliver(RangeSample(0.0, 3.0, True, 1.0)))
    low.ingest(deliver(RangeSample(0.0, 3.0, True, 0.1)))
    high_state, low_state = high.flush(), low.flush()
    assert high_state.position_enu_m[2] > low_state.position_enu_m[2]


def test_outlier_is_rejected_and_invalid_sample_is_counted_as_dropout() -> None:
    estimator = BeliefEstimator(config(innovation_gate_nis=2.0))
    estimator.ingest(deliver(RangeSample(0.0, 100.0, True, 1.0)))
    estimator.flush()
    estimator.ingest(deliver(RangeSample(1.0, None, False, 0.0)))
    estimator.flush()
    assert estimator.belief.position_enu_m[2] == pytest.approx(0.0)
    assert estimator.metrics.rejected_count == 1
    assert estimator.metrics.dropout_count == 1


def test_fixed_lag_reorders_by_acquisition_time_and_drops_too_late_message() -> None:
    estimator = BeliefEstimator(config(reorder_lag_s=1.0, range_altitude_std_m=0.01))
    late_acquired = RangeSample(1.0, 1.0, True, 1.0)
    earlier_delivered = RangeSample(2.0, 2.0, True, 1.0)
    # The later acquisition arrives first, but stays behind the one-second watermark.
    estimator.ingest(deliver(earlier_delivered, 0, 0.0))
    estimator.ingest(deliver(late_acquired, 1, 1.0))
    state = estimator.advance_delivery_time(3.1)
    assert state.timestamp_s == pytest.approx(2.0)
    assert estimator.metrics.out_of_sequence_count == 0
    # It is now strictly older than the processed acquisition time and cannot be applied.
    estimator.ingest(deliver(RangeSample(0.5, 9.0, True, 1.0), 2, 3.0))
    assert estimator.metrics.out_of_sequence_count == 1


def test_reset_and_replay_are_exact() -> None:
    messages = (
        (deliver(ImuSample(1.0, (1.0, 0.0, 9.80665), (0.0, 0.0, 0.0), True, 1.0), 0), IDENTITY),
        (deliver(RangeSample(1.0, 0.0, True, 1.0), 1), None),
    )
    estimator = BeliefEstimator(config())
    first = estimator.replay(messages)
    first_metrics = estimator.metrics
    estimator.reset()
    second = estimator.ingest_many(messages, flush=True)
    assert second == first
    assert estimator.metrics == first_metrics


def test_quaternion_transform_and_validation_and_evaluator_only_rmse() -> None:
    assert rotate_body_to_enu(
        (1.0, 0.0, 0.0),
        (math.sqrt(0.5), 0.0, 0.0, math.sqrt(0.5)),
    ) == pytest.approx((0.0, 1.0, 0.0))
    with pytest.raises(ValueError, match="non-zero"):
        rotate_body_to_enu((1.0, 0.0, 0.0), (0.0, 0.0, 0.0, 0.0))
    assert rotate_body_to_enu((1.0, 0.0, 0.0), (1e308, 0.0, 0.0, 0.0)) == pytest.approx((1.0, 0.0, 0.0))
    assert rotate_body_to_enu((1.0, 0.0, 0.0), (1e-300, 0.0, 0.0, 0.0)) == pytest.approx((1.0, 0.0, 0.0))
    with pytest.raises(ValueError, match="finite"):
        EstimatorConfig(acceleration_process_noise_std_mps2_sqrt_hz=math.nan)
    belief = BeliefEstimator(config()).belief
    score = rmse((EvaluationSample(belief, (3.0, 0.0, 0.0), (0.0, 3.0, 0.0)),))
    assert score == {"position_rmse_m": pytest.approx(3.0), "velocity_rmse_mps": pytest.approx(3.0)}


def test_imu_is_a_causal_zero_order_hold_from_its_acquisition_time() -> None:
    estimator = BeliefEstimator(config())
    first = ImuSample(0.0, (1.0, 0.0, 9.80665), (0.0, 0.0, 0.0), True, 1.0)
    second = ImuSample(1.0, (5.0, 0.0, 9.80665), (0.0, 0.0, 0.0), True, 1.0)
    estimator.ingest(deliver(first, 0), orientation_enu_from_body=IDENTITY)
    estimator.ingest(deliver(second, 1), orientation_enu_from_body=IDENTITY)
    state = estimator.flush()
    assert state.position_enu_m[0] == pytest.approx(0.5)
    assert state.velocity_enu_mps[0] == pytest.approx(1.0)


def test_invalid_imu_continues_last_causal_hold_and_counts_dropout() -> None:
    estimator = BeliefEstimator(config())
    valid = ImuSample(0.0, (2.0, 0.0, 9.80665), (0.0, 0.0, 0.0), True, 1.0)
    invalid = ImuSample(1.0, None, None, False, 0.0)
    estimator.ingest(deliver(valid, 0), orientation_enu_from_body=IDENTITY)
    estimator.ingest(deliver(invalid, 1))
    state = estimator.flush()
    assert state.position_enu_m[0] == pytest.approx(1.0)
    assert state.velocity_enu_mps[0] == pytest.approx(2.0)
    assert estimator.metrics.dropout_count == 1


def test_duplicate_external_sequence_keys_retain_ingest_order() -> None:
    estimator = BeliefEstimator(config(reorder_lag_s=2.0, range_altitude_std_m=0.1))
    estimator.ingest(deliver(RangeSample(1.0, 1.0, True, 1.0), sequence=7))
    estimator.ingest(deliver(RangeSample(1.0, 2.0, True, 1.0), sequence=7))
    estimator.flush()
    accepted = [record.innovation for record in estimator.metrics.innovations if record.accepted]
    assert accepted[0] == pytest.approx(1.0)
    assert accepted[1] is not None and accepted[1] > 0.0


def test_delivery_order_and_watermark_are_exactly_causal() -> None:
    estimator = BeliefEstimator(config(reorder_lag_s=0.5))
    estimator.advance_delivery_time(1.0)
    with pytest.raises(ValueError, match="monotonic"):
        estimator.advance_delivery_time(math.nextafter(1.0, 0.0))

    queued = BeliefEstimator(config(reorder_lag_s=0.5))
    queued.ingest(deliver(RangeSample(1.0, 1.0, True, 1.0), latency_s=0.5))
    assert queued.pending_count == 1
    queued.advance_delivery_time(math.nextafter(1.5, math.inf))
    assert queued.pending_count == 0
    just_early = BeliefEstimator(config(reorder_lag_s=0.5))
    sample = RangeSample(1.0, 1.0, True, 1.0)
    just_early.ingest(DeliveredSample(sample, math.nextafter(1.5, 1.0), 0))
    assert just_early.pending_count == 1


def test_late_arrival_still_advances_watermark_for_existing_buffer() -> None:
    estimator = BeliefEstimator(config(reorder_lag_s=1.0))
    estimator.predict(1.0, (0.0, 0.0, 9.80665), IDENTITY)
    estimator.ingest(DeliveredSample(RangeSample(1.9, 2.0, True, 1.0), 2.0, 0))
    assert estimator.pending_count == 1
    estimator.ingest(DeliveredSample(RangeSample(0.5, 0.5, True, 1.0), 3.0, 1))
    assert estimator.pending_count == 0
    assert estimator.belief.timestamp_s == pytest.approx(1.9)
    assert estimator.metrics.out_of_sequence_count == 1


def test_equal_time_sensor_priority_is_independent_of_delivery_order() -> None:
    settings = config(reorder_lag_s=0.5, innovation_gate_nis=16.0)
    gnss = GnssSample(
        0.0,
        (0.0, 0.0, -6.0),
        (0.0, 0.0, 0.0),
        GnssState.AVAILABLE,
        True,
        1.0,
    )
    range_sample = RangeSample(0.0, 4.0, True, 1.0)

    first = BeliefEstimator(settings)
    first.ingest(DeliveredSample(range_sample, 0.5, 0))
    first.ingest(DeliveredSample(gnss, 0.5, 1))
    second = BeliefEstimator(settings)
    second.ingest(DeliveredSample(gnss, 0.5, 0))
    second.ingest(DeliveredSample(range_sample, 0.5, 1))

    assert first.flush() == second.flush()
    assert first.metrics == second.metrics


def test_delivery_beyond_declared_reorder_lag_is_counted_and_discarded() -> None:
    estimator = BeliefEstimator(config(reorder_lag_s=0.15))
    estimator.ingest(
        DeliveredSample(RangeSample(1.0, 4.0, True, 1.0), 3.0, 0)
    )
    assert estimator.belief.timestamp_s == pytest.approx(0.0)
    assert estimator.metrics.out_of_sequence_count == 1
    assert estimator.metrics.innovations[-1].reason == "latency_exceeded"


def test_extreme_finite_measurement_rejects_without_partial_mutation() -> None:
    estimator = BeliefEstimator(config(innovation_gate_nis=16.0))
    before = estimator.belief
    estimator.ingest(deliver(RangeSample(0.0, 1e308, True, 1.0)))
    estimator.flush()
    assert estimator.belief == before
    assert estimator.metrics.rejected_count == 1
    assert estimator.metrics.innovations[-1].reason == "innovation_gate"


def test_extreme_prediction_failure_is_atomic() -> None:
    estimator = BeliefEstimator(config())
    before_state = estimator.belief
    before_metrics = estimator.metrics
    with pytest.raises(ArithmeticError, match="finite numeric range"):
        estimator.predict(1e200, (1.0, 0.0, 9.80665), IDENTITY)
    assert estimator.belief == before_state
    assert estimator.metrics == before_metrics


def test_direct_prediction_cannot_jump_over_buffered_measurements() -> None:
    estimator = BeliefEstimator(config(reorder_lag_s=1.0))
    estimator.ingest(deliver(RangeSample(0.5, 1.0, True, 1.0)))
    with pytest.raises(RuntimeError, match="buffered"):
        estimator.predict(1.0, (0.0, 0.0, 9.80665), IDENTITY)


def test_missing_flow_attitude_fails_before_mutating_estimator() -> None:
    estimator = BeliefEstimator(config())
    before_state = estimator.belief
    before_metrics = estimator.metrics
    with pytest.raises(ValueError, match="require orientation"):
        estimator.ingest(deliver(OpticalFlowSample(1.0, (1.0, 0.0), True, 1.0)))
    assert estimator.belief == before_state
    assert estimator.metrics == before_metrics
    assert estimator.pending_count == 0
    # The rejected call must not advance the delivery clock either.
    estimator.ingest(deliver(RangeSample(0.5, 0.5, True, 1.0)))


def test_metric_snapshot_is_immutable_and_validates_monotonic_history() -> None:
    estimator = BeliefEstimator(config())
    before = estimator.metrics
    estimator.predict(1.0, (0.0, 0.0, 9.80665), IDENTITY)
    assert before.prediction_count == 0
    assert estimator.metrics.prediction_count == 1
    with pytest.raises(ValueError, match="monotonic"):
        EstimatorMetrics(covariance_trace_history_m2=((1.0, 1.0), (0.0, 1.0)))
    with pytest.raises(ValueError, match="stripped"):
        InnovationRecord(0.0, " imu", "all", None, None, None, False, "invalid")
    with pytest.raises(ValueError, match="non-negative"):
        InnovationRecord(0.0, "imu", "x", 1.0, 1.0, -1.0, False, "gate")


def test_trace_plot_data_and_svg_are_deterministic() -> None:
    history = ((0.0, 3.0), (1.0, 4.0), (2.0, 2.0))
    assert trace_plot_data(history)[1] == {
        "timestamp_s": 1.0,
        "covariance_trace_m2": 4.0,
    }
    first = trace_svg(history, width=320, height=180)
    assert first == trace_svg(history, width=320, height=180)
    assert first.startswith('<svg xmlns="http://www.w3.org/2000/svg"')
    assert "position covariance trace (m^2)" in first
    with pytest.raises(ValueError, match="monotonic"):
        trace_plot_data(((1.0, 1.0), (0.0, 2.0)))


def test_default_config_loads_and_duplicate_yaml_is_rejected(tmp_path: Path) -> None:
    loaded = load_estimator_config("configs/estimator/default.yaml")
    assert loaded.reorder_lag_s >= 0.1
    duplicate = tmp_path / "duplicate.yaml"
    duplicate.write_text("gravity_mps2: 9.8\ngravity_mps2: 9.7\n", encoding="utf-8")
    with pytest.raises(ValueError, match="duplicate YAML key"):
        load_estimator_config(duplicate)


@pytest.mark.parametrize("standard_deviation", [1e-300, 1e308])
def test_config_rejects_unrepresentable_measurement_variance(
    standard_deviation: float,
) -> None:
    with pytest.raises(ValueError, match="measurement variances"):
        EstimatorConfig(range_altitude_std_m=standard_deviation)


@pytest.mark.parametrize("standard_deviation", [1e-300, 1e308])
def test_config_rejects_unrepresentable_process_spectral_density(
    standard_deviation: float,
) -> None:
    with pytest.raises(ValueError, match="process spectral density"):
        EstimatorConfig(
            acceleration_process_noise_std_mps2_sqrt_hz=standard_deviation
        )


def test_config_rejects_nonfinite_initial_position_trace() -> None:
    huge_diagonal = tuple(
        tuple(1e308 if row == column else 0.0 for column in range(6))
        for row in range(6)
    )
    with pytest.raises(ValueError, match="position covariance trace"):
        EstimatorConfig(initial_covariance=huge_diagonal)


def test_small_positive_innovation_variance_remains_usable() -> None:
    zero_covariance = tuple(tuple(0.0 for _ in range(6)) for _ in range(6))
    estimator = BeliefEstimator(
        config(
            initial_covariance=zero_covariance,
            range_altitude_std_m=1e-7,
        )
    )
    estimator.ingest(deliver(RangeSample(1.0, 0.0, True, 1.0)))
    estimator.flush()
    assert estimator.metrics.accepted_count == 1


def test_rmse_is_one_pass_scale_safe_and_rejects_unrepresentable_difference() -> None:
    belief = BeliefEstimator(
        config(initial_position_enu_m=(1e300, 0.0, 0.0))
    ).belief
    samples = (
        EvaluationSample(belief, (0.0, 0.0, 0.0), (0.0, 0.0, 0.0))
        for _ in range(10)
    )
    assert rmse(samples)["position_rmse_m"] == pytest.approx(1e300)
    extreme = BeliefEstimator(
        config(initial_position_enu_m=(1e308, 0.0, 0.0))
    ).belief
    with pytest.raises(ArithmeticError, match="difference"):
        rmse(
            (
                EvaluationSample(
                    extreme,
                    (-1e308, 0.0, 0.0),
                    (0.0, 0.0, 0.0),
                ),
            )
        )


def test_health_thresholds_are_derived_from_position_covariance_trace() -> None:
    estimator = BeliefEstimator(
        config(
            health_degraded_trace_m2=3.1,
            health_poor_trace_m2=3.2,
            health_critical_trace_m2=3.3,
            acceleration_process_noise_std_mps2_sqrt_hz=1.0,
        )
    )
    assert estimator.belief.estimator_health.value == "GOOD"
    estimator.predict(1.0, (0.0, 0.0, 9.80665), IDENTITY)
    assert estimator.belief.estimator_health.value == "CRITICAL"


def test_phase4_suite_to_estimator_boundary_is_finite_and_replayable() -> None:
    suite = SensorSuite(load_sensor_config("configs/sensors/default.yaml"))
    messages: list[tuple[DeliveredSample, tuple[float, float, float, float]]] = []
    for step in range(201):
        timestamp_s = step * 0.01
        truth = SensorTruth(
            timestamp_s=timestamp_s,
            position_enu_m=(0.0, 0.0, 2.0),
            velocity_enu_mps=(0.0, 0.0, 0.0),
            acceleration_enu_mps2=(0.0, 0.0, 0.0),
            ground_distance_m=2.0,
        )
        messages.extend((delivered, IDENTITY) for delivered in suite.update(truth))
    messages.extend(
        (delivered, IDENTITY) for delivered in suite.bus.deliver_until(2.2)
    )

    first = BeliefEstimator(load_estimator_config("configs/estimator/default.yaml"))
    second = BeliefEstimator(load_estimator_config("configs/estimator/default.yaml"))
    first_state = first.replay(messages)
    second_state = second.replay(messages)
    assert first_state == second_state
    assert first.metrics == second.metrics
    assert first.pending_count == 0
    assert first.metrics.prediction_count > 0
    assert first.metrics.accepted_count > 0
    assert all(math.isfinite(value) for row in first_state.covariance for value in row)
    assert first_state.position_enu_m[2] == pytest.approx(2.0, abs=0.1)
