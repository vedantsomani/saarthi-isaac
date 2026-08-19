from __future__ import annotations

from pathlib import Path
from types import MappingProxyType

import pytest

from saarthi.sensors import SensorSuite, SensorSuiteConfig, SensorTruth, load_sensor_config


def test_default_yaml_loads_and_suite_rate_gates_with_latency() -> None:
    root = Path(__file__).resolve().parents[2]
    config = load_sensor_config(root / "configs" / "sensors" / "default.yaml")
    assert config.gnss.state_intervals[1].state.value == "DENIED"
    suite = SensorSuite(SensorSuiteConfig(seed=3))
    truth = SensorTruth(
        0.0,
        (0.0, 0.0, 1.0),
        (0.0, 0.0, 0.0),
        (0.0, 0.0, 0.0),
        ground_distance_m=1.0,
    )
    assert suite.update(truth) == ()
    delivered = suite.update(
        SensorTruth(
            0.11,
            (0.0, 0.0, 1.0),
            (0.0, 0.0, 0.0),
            (0.0, 0.0, 0.0),
            ground_distance_m=1.0,
        )
    )
    assert {type(item.sample).__name__ for item in delivered} == {
        "ImuSample",
        "OpticalFlowSample",
        "RangeSample",
        "GnssSample",
    }


def test_suite_explicit_reseed_then_plain_reset_repeats_new_seed() -> None:
    suite = SensorSuite(SensorSuiteConfig(seed=3))
    sample_truth = SensorTruth(
        0.0,
        (0.0, 0.0, 1.0),
        (0.0, 0.0, 0.0),
        (0.0, 0.0, 0.0),
        ground_distance_m=1.0,
    )
    suite.reset(99)
    first = suite.imu.measure(sample_truth)
    suite.reset()
    second = suite.imu.measure(sample_truth)

    assert first == second


def test_sensor_config_rejects_unknown_top_level_field() -> None:
    with pytest.raises(ValueError, match="unknown"):
        SensorSuiteConfig.from_mapping({"seed": 1, "mystery": {}})


def test_sensor_config_accepts_mapping_contract() -> None:
    config = SensorSuiteConfig.from_mapping(MappingProxyType({"seed": 8}))
    assert config.seed == 8


@pytest.mark.parametrize(
    "mapping",
    [
        {"imu": {"mystery": 1}},
        {
            "gnss": {
                "state_intervals": [
                    {"start_s": 1.0, "state": "DENIED"}
                ]
            }
        },
        {
            "rangefinder": {
                "dropout_intervals": [
                    {"start_s": 1.0, "end_s": 2.0, "extra": True}
                ]
            }
        },
    ],
)
def test_nested_config_errors_use_value_error(mapping) -> None:
    with pytest.raises(ValueError):
        SensorSuiteConfig.from_mapping(mapping)


def test_yaml_loader_rejects_duplicate_keys(tmp_path) -> None:
    path = tmp_path / "duplicate.yaml"
    path.write_text("seed: 1\nseed: 2\n", encoding="utf-8")

    with pytest.raises(ValueError, match="duplicate YAML key"):
        load_sensor_config(path)


def test_cross_sensor_streams_are_consumption_independent() -> None:
    first = SensorSuite(SensorSuiteConfig(seed=19))
    second = SensorSuite(SensorSuiteConfig(seed=19))
    start = SensorTruth(
        0.0,
        (0.0, 0.0, 1.0),
        (0.0, 0.0, 0.0),
        (0.0, 0.0, 0.0),
        ground_distance_m=1.0,
    )
    later = SensorTruth(
        0.1,
        (0.0, 0.0, 1.0),
        (0.0, 0.0, 0.0),
        (0.0, 0.0, 0.0),
        ground_distance_m=1.0,
    )
    assert first.gnss.measure(start) == second.gnss.measure(start)
    first.rangefinder.measure(start)
    first.rangefinder.measure(
        SensorTruth(
            0.05,
            (0.0, 0.0, 1.0),
            (0.0, 0.0, 0.0),
            (0.0, 0.0, 0.0),
            ground_distance_m=1.0,
        )
    )
    assert first.gnss.measure(later) == second.gnss.measure(later)
