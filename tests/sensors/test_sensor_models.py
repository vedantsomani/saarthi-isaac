from __future__ import annotations

from dataclasses import replace
import math

import pytest

from saarthi.sensors import (
    DropoutSchedule,
    GnssConfig,
    GnssSample,
    GnssSensor,
    GnssState,
    GnssStateInterval,
    ImuConfig,
    ImuSample,
    ImuSensor,
    OpticalFlowConfig,
    OpticalFlowSensor,
    RangeConfig,
    RangeSensor,
    SensorTruth,
    TimeInterval,
)


def truth(timestamp_s: float = 0.0, **changes) -> SensorTruth:
    values = {
        "timestamp_s": timestamp_s,
        "position_enu_m": (1.0, 2.0, 1.0),
        "velocity_enu_mps": (0.4, 0.2, 0.0),
        "acceleration_enu_mps2": (0.0, 0.0, 0.0),
        "ground_distance_m": 1.0,
    }
    values.update(changes)
    return SensorTruth(**values)


def test_imu_is_seeded_and_specific_force_uses_enu_gravity() -> None:
    config = ImuConfig(
        acceleration_white_noise_std_mps2=(0.0, 0.0, 0.0),
        angular_velocity_white_noise_std_radps=(0.0, 0.0, 0.0),
    )
    first, second = ImuSensor(config, seed=9), ImuSensor(config, seed=9)
    measurement = first.measure(truth())
    assert measurement == second.measure(truth())
    assert measurement.acceleration_body_mps2 == pytest.approx((0.0, 0.0, 9.80665))


def test_imu_random_walk_reset_is_repeatable() -> None:
    config = ImuConfig(acceleration_bias_random_walk_std_mps2_sqrt_s=(0.1, 0.1, 0.1))
    sensor = ImuSensor(config, seed=4)
    sequence = (sensor.measure(truth(0.0)), sensor.measure(truth(0.5)))
    sensor.reset()
    assert sequence == (sensor.measure(truth(0.0)), sensor.measure(truth(0.5)))


def test_imu_free_fall_and_scaled_yaw_quaternion_frames() -> None:
    config = ImuConfig(
        acceleration_white_noise_std_mps2=(0.0, 0.0, 0.0),
        angular_velocity_white_noise_std_radps=(0.0, 0.0, 0.0),
    )
    sensor = ImuSensor(config)
    free_fall = sensor.measure(
        truth(0.0, acceleration_enu_mps2=(0.0, 0.0, -9.80665))
    )
    yawed = sensor.measure(
        truth(
            0.1,
            acceleration_enu_mps2=(1.0, 0.0, -9.80665),
            orientation_enu_from_body=(math.sqrt(2.0), 0.0, 0.0, math.sqrt(2.0)),
        )
    )
    huge_yawed = sensor.measure(
        truth(
            0.2,
            acceleration_enu_mps2=(1.0, 0.0, -9.80665),
            orientation_enu_from_body=(1e308, 0.0, 0.0, 1e308),
        )
    )

    assert free_fall.acceleration_body_mps2 == pytest.approx((0.0, 0.0, 0.0))
    assert yawed.acceleration_body_mps2 == pytest.approx((0.0, -1.0, 0.0))
    assert huge_yawed.acceleration_body_mps2 == pytest.approx((0.0, -1.0, 0.0))


def test_explicit_dropout_schedule_returns_invalid_without_values() -> None:
    sensor = ImuSensor(ImuConfig(dropout=DropoutSchedule((TimeInterval(1.0, 2.0),))))
    sample = sensor.measure(truth(1.5))
    assert not sample.valid
    assert sample.acceleration_body_mps2 is None
    assert sample.quality == 0.0


def test_invalid_messages_reject_partial_measurement_side_channels() -> None:
    with pytest.raises(ValueError, match="invalid samples require neither"):
        ImuSample(0.0, (1.0, 2.0, 3.0), None, False, 0.0)
    with pytest.raises(ValueError, match="carry no values"):
        GnssSample(
            0.0,
            (1.0, 2.0, 3.0),
            None,
            GnssState.DENIED,
            False,
            0.0,
        )
    with pytest.raises(ValueError, match="require no values"):
        GnssSample(
            0.0,
            None,
            (1.0, 2.0, 3.0),
            GnssState.AVAILABLE,
            False,
            0.0,
        )


def test_flow_quality_degrades_and_invalidates_outside_envelope() -> None:
    sensor = OpticalFlowSensor(OpticalFlowConfig(velocity_white_noise_std_mps=0.0))
    nominal = sensor.measure(truth(ground_distance_m=1.0))
    fast = sensor.measure(truth(ground_distance_m=1.0, velocity_enu_mps=(2.0, 0.0, 0.0)))
    high = sensor.measure(truth(ground_distance_m=3.1))
    assert nominal.valid and fast.valid
    assert fast.quality < nominal.quality
    assert not high.valid and high.ground_velocity_body_mps is None


def test_flow_quality_uses_texture_and_both_altitude_sides() -> None:
    sensor = OpticalFlowSensor(OpticalFlowConfig(velocity_white_noise_std_mps=0.0))
    stationary = {"velocity_enu_mps": (0.0, 0.0, 0.0)}
    nominal = sensor.measure(truth(0.0, ground_distance_m=1.0, **stationary))
    low = sensor.measure(truth(0.1, ground_distance_m=0.6, **stationary))
    high = sensor.measure(truth(0.2, ground_distance_m=2.0, **stationary))
    blank = sensor.measure(truth(0.3, surface_texture=0.0, **stationary))

    assert nominal.quality == 1.0
    assert 0.0 < low.quality < nominal.quality
    assert 0.0 < high.quality < nominal.quality
    assert not blank.valid and blank.quality == 0.0


def test_range_invalidates_below_and_above_operating_bounds() -> None:
    sensor = RangeSensor(RangeConfig(white_noise_std_m=0.0))
    assert not sensor.measure(truth(ground_distance_m=0.03)).valid
    assert sensor.measure(truth(ground_distance_m=0.5)).distance_m == pytest.approx(0.5)
    assert not sensor.measure(truth(ground_distance_m=4.01)).valid


def test_range_noise_is_clamped_to_valid_reportable_bounds() -> None:
    config = RangeConfig(white_noise_std_m=100.0)
    sample = RangeSensor(config, seed=1).measure(truth(ground_distance_m=3.0))

    assert sample.valid
    assert config.min_distance_m <= sample.distance_m <= config.max_distance_m


def test_gnss_states_and_denial_do_not_leak_position() -> None:
    sensor = GnssSensor(
        GnssConfig(
            position_white_noise_std_m=(0.0, 0.0, 0.0),
            velocity_white_noise_std_mps=(0.0, 0.0, 0.0),
            state_intervals=(
                GnssStateInterval(1.0, 2.0, GnssState.DEGRADED),
                GnssStateInterval(2.0, 3.0, GnssState.DENIED),
                GnssStateInterval(3.0, 4.0, GnssState.RECOVERING),
            ),
        )
    )
    available, degraded, denied, recovering = (
        sensor.measure(truth(time)) for time in (0.0, 1.5, 2.5, 3.5)
    )
    assert available.state is GnssState.AVAILABLE and available.position_enu_m == (1.0, 2.0, 1.0)
    assert degraded.state is GnssState.DEGRADED and degraded.valid and degraded.quality < 1.0
    assert denied.state is GnssState.DENIED and not denied.valid
    assert denied.position_enu_m is None and denied.velocity_enu_mps is None
    assert recovering.state is GnssState.RECOVERING and not recovering.valid
    assert recovering.position_enu_m is None and recovering.velocity_enu_mps is None


def test_different_sensor_seeds_produce_different_noise() -> None:
    first = GnssSensor(GnssConfig(), seed=1).measure(truth())
    second = GnssSensor(GnssConfig(), seed=2).measure(truth())

    assert first.position_enu_m != second.position_enu_m


@pytest.mark.parametrize(
    "sensor_type, base_config",
    [
        (ImuSensor, ImuConfig()),
        (OpticalFlowSensor, OpticalFlowConfig()),
        (RangeSensor, RangeConfig()),
        (GnssSensor, GnssConfig()),
    ],
)
def test_dropout_preserves_post_fault_common_random_stream(
    sensor_type, base_config
) -> None:
    dropout = DropoutSchedule((TimeInterval(0.1, 0.2),))
    nominal = sensor_type(base_config, seed=7)
    faulted = sensor_type(replace(base_config, dropout=dropout), seed=7)

    nominal.measure(truth(0.0))
    faulted.measure(truth(0.0))
    nominal.measure(truth(0.1))
    dropped = faulted.measure(truth(0.1))
    nominal_recovery = nominal.measure(truth(0.2))
    faulted_recovery = faulted.measure(truth(0.2))

    assert not dropped.valid
    assert nominal_recovery == faulted_recovery


@pytest.mark.parametrize(
    "sensor",
    [
        ImuSensor(ImuConfig()),
        OpticalFlowSensor(OpticalFlowConfig()),
        RangeSensor(RangeConfig()),
        GnssSensor(GnssConfig()),
    ],
)
def test_every_sensor_rejects_decreasing_truth_timestamps(sensor) -> None:
    sensor.measure(truth(1.0))
    with pytest.raises(ValueError, match="monotonic"):
        sensor.measure(truth(0.9))


def test_rate_gate_rejects_decrease_even_within_one_period() -> None:
    sensor = ImuSensor(ImuConfig(rate_hz=10.0))
    assert sensor.update(truth(0.0)) is not None
    assert sensor.update(truth(0.05)) is None
    with pytest.raises(ValueError, match="monotonic"):
        sensor.update(truth(0.04))


def test_rate_gate_advances_large_timestamp_gap_in_constant_time() -> None:
    sensor = ImuSensor(ImuConfig(rate_hz=100.0))
    assert sensor.update(truth(0.0)) is not None
    assert sensor.update(truth(1.0e12)) is not None
    assert sensor.update(truth(1.0e12)) is None


@pytest.mark.parametrize("rate_hz", [1.0e12, 1.0e13, 1.0e14])
def test_extreme_rate_never_duplicates_unchanged_timestamp(rate_hz: float) -> None:
    sensor = ImuSensor(ImuConfig(rate_hz=rate_hz))

    assert sensor.update(truth(0.0)) is not None
    for _ in range(20):
        assert sensor.update(truth(0.0)) is None


def test_gnss_schedule_boundaries_and_dropout_precedence() -> None:
    sensor = GnssSensor(
        GnssConfig(
            state_intervals=(
                GnssStateInterval(1.0, 2.0, GnssState.DEGRADED),
                GnssStateInterval(2.0, 3.0, GnssState.DENIED),
            ),
            dropout=DropoutSchedule((TimeInterval(1.5, 1.75),)),
        )
    )

    assert sensor.state_at(0.999) is GnssState.AVAILABLE
    assert sensor.state_at(1.0) is GnssState.DEGRADED
    assert sensor.state_at(1.5) is GnssState.DENIED
    assert sensor.state_at(1.75) is GnssState.DEGRADED
    assert sensor.state_at(2.0) is GnssState.DENIED
    assert sensor.state_at(3.0) is GnssState.AVAILABLE


def test_overlapping_schedules_are_rejected() -> None:
    with pytest.raises(ValueError, match="non-overlapping"):
        DropoutSchedule((TimeInterval(0.0, 1.0), TimeInterval(0.5, 1.5)))
    with pytest.raises(ValueError, match="non-overlapping"):
        GnssConfig(
            state_intervals=(
                GnssStateInterval(0.0, 1.0, GnssState.DEGRADED),
                GnssStateInterval(0.5, 1.5, GnssState.DENIED),
            )
        )


@pytest.mark.parametrize("bad", [math.nan, math.inf, -math.inf])
def test_non_finite_truth_is_rejected(bad: float) -> None:
    with pytest.raises(ValueError):
        truth(position_enu_m=(bad, 0.0, 0.0))
