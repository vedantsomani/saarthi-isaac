"""YAML-friendly configuration and composition for PRAHARI sensor models."""

from __future__ import annotations

from dataclasses import dataclass, fields
from pathlib import Path
from typing import Any, Mapping

import yaml
from yaml.resolver import BaseResolver

from .bus import DeliveredSample, SensorBus
from .models import (
    DropoutSchedule,
    GnssConfig,
    GnssSensor,
    GnssState,
    GnssStateInterval,
    ImuConfig,
    ImuSensor,
    OpticalFlowConfig,
    OpticalFlowSensor,
    RangeConfig,
    RangeSensor,
    SensorTruth,
    TimeInterval,
)


def _mapping(value: Any, field: str) -> dict[str, Any]:
    if not isinstance(value, Mapping):
        raise ValueError(f"{field} must be a mapping")
    if any(type(key) is not str for key in value):
        raise ValueError(f"{field} keys must be strings")
    return dict(value)


def _exact_fields(
    value: Any, expected: set[str], field: str
) -> dict[str, Any]:
    mapping = _mapping(value, field)
    unknown = set(mapping) - expected
    missing = expected - set(mapping)
    if unknown or missing:
        raise ValueError(
            f"{field} fields mismatch; missing={sorted(missing)}, "
            f"unknown={sorted(unknown)}"
        )
    return mapping


def _intervals(data: Any) -> DropoutSchedule:
    if data is None:
        return DropoutSchedule()
    if type(data) is not list:
        raise ValueError("dropout intervals must be an array")
    return DropoutSchedule(
        tuple(
            TimeInterval(
                **_exact_fields(
                    entry,
                    {"start_s", "end_s"},
                    f"dropout_intervals[{index}]",
                )
            )
            for index, entry in enumerate(data)
        )
    )


def _config(cls, data: Any, *, gnss: bool = False):
    values = _mapping(data, f"{cls.__name__} configuration")
    allowed = {field.name for field in fields(cls)} - {"dropout"}
    allowed.add("dropout_intervals")
    unknown = set(values) - allowed
    if unknown:
        raise ValueError(
            f"unknown {cls.__name__} fields: {sorted(unknown)}"
        )
    values["dropout"] = _intervals(values.pop("dropout_intervals", None))
    if gnss:
        intervals = values.pop("state_intervals", [])
        if type(intervals) is not list:
            raise ValueError("GNSS state_intervals must be an array")
        parsed_intervals = []
        for index, entry in enumerate(intervals):
            parsed = _exact_fields(
                entry,
                {"start_s", "end_s", "state"},
                f"GNSS state_intervals[{index}]",
            )
            parsed_intervals.append(
                GnssStateInterval(
                    start_s=parsed["start_s"],
                    end_s=parsed["end_s"],
                    state=GnssState(parsed["state"]),
                )
            )
        values["state_intervals"] = tuple(parsed_intervals)
    return cls(**values)


@dataclass(frozen=True, slots=True)
class SensorSuiteConfig:
    """Validated config for the four independent seeded Phase 4 sensor models."""

    seed: int = 1
    imu: ImuConfig = ImuConfig()
    optical_flow: OpticalFlowConfig = OpticalFlowConfig()
    rangefinder: RangeConfig = RangeConfig()
    gnss: GnssConfig = GnssConfig()

    def __post_init__(self) -> None:
        if type(self.seed) is not int or self.seed < 0:
            raise ValueError("seed must be a non-negative integer")
        if (
            type(self.imu) is not ImuConfig
            or type(self.optical_flow) is not OpticalFlowConfig
            or type(self.rangefinder) is not RangeConfig
            or type(self.gnss) is not GnssConfig
        ):
            raise ValueError("SensorSuiteConfig requires sensor config value objects")

    @classmethod
    def from_mapping(cls, data: Mapping[str, Any]) -> "SensorSuiteConfig":
        values = _mapping(data, "sensor configuration")
        expected = {"seed", "imu", "optical_flow", "rangefinder", "gnss"}
        unknown = set(values) - expected
        if unknown:
            raise ValueError(f"unknown sensor configuration fields: {sorted(unknown)}")
        return cls(
            seed=values.get("seed", 1),
            imu=_config(ImuConfig, values.get("imu", {})),
            optical_flow=_config(OpticalFlowConfig, values.get("optical_flow", {})),
            rangefinder=_config(RangeConfig, values.get("rangefinder", {})),
            gnss=_config(GnssConfig, values.get("gnss", {}), gnss=True),
        )


class _UniqueKeyLoader(yaml.SafeLoader):
    pass


def _construct_unique_mapping(
    loader: _UniqueKeyLoader, node: yaml.MappingNode, deep: bool = False
) -> dict[Any, Any]:
    mapping: dict[Any, Any] = {}
    for key_node, value_node in node.value:
        key = loader.construct_object(key_node, deep=deep)
        try:
            duplicate = key in mapping
        except TypeError as error:
            raise ValueError("YAML mapping keys must be hashable") from error
        if duplicate:
            raise ValueError(f"duplicate YAML key: {key!r}")
        mapping[key] = loader.construct_object(value_node, deep=deep)
    return mapping


_UniqueKeyLoader.add_constructor(
    BaseResolver.DEFAULT_MAPPING_TAG,
    _construct_unique_mapping,
)


def load_sensor_config(path: str | Path) -> SensorSuiteConfig:
    """Load the Phase 4 YAML sensor configuration without simulator dependencies."""

    with Path(path).open(encoding="utf-8") as stream:
        data = yaml.load(stream, Loader=_UniqueKeyLoader)
    return SensorSuiteConfig.from_mapping(data)


class SensorSuite:
    """Composable four-sensor producer that publishes rate-gated samples to one bus."""

    def __init__(
        self,
        config: SensorSuiteConfig = SensorSuiteConfig(),
        *,
        bus: SensorBus | None = None,
    ) -> None:
        if type(config) is not SensorSuiteConfig:
            raise TypeError("config must be SensorSuiteConfig")
        if bus is not None and type(bus) is not SensorBus:
            raise TypeError("bus must be SensorBus")
        self.config = config
        self._seed = config.seed
        # Adding samples to one model never consumes another model's noise stream.
        self.imu = ImuSensor(config.imu, seed=config.seed + 101)
        self.optical_flow = OpticalFlowSensor(config.optical_flow, seed=config.seed + 211)
        self.rangefinder = RangeSensor(config.rangefinder, seed=config.seed + 307)
        self.gnss = GnssSensor(config.gnss, seed=config.seed + 401)
        self.bus = bus if bus is not None else SensorBus()

    def reset(self, seed: int | None = None) -> None:
        if seed is None:
            seed = self._seed
        if type(seed) is not int or seed < 0:
            raise ValueError("seed must be a non-negative integer")
        self._seed = seed
        self.imu.reset(seed + 101)
        self.optical_flow.reset(seed + 211)
        self.rangefinder.reset(seed + 307)
        self.gnss.reset(seed + 401)
        self.bus.reset()

    def update(self, truth: SensorTruth) -> tuple[DeliveredSample, ...]:
        for sensor, latency_s in (
            (self.imu, self.config.imu.latency_s),
            (self.optical_flow, self.config.optical_flow.latency_s),
            (self.rangefinder, self.config.rangefinder.latency_s),
            (self.gnss, self.config.gnss.latency_s),
        ):
            sample = sensor.update(truth)
            if sample is not None:
                self.bus.publish(sample, latency_s=latency_s)
        return self.bus.deliver_until(truth.timestamp_s)
