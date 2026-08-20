"""Validated configuration for the pure-Python PRAHARI estimator."""

from __future__ import annotations

from dataclasses import dataclass
import math
from pathlib import Path
from typing import Any, Mapping

import yaml
from yaml.resolver import BaseResolver

from .models import Matrix6, Vector3, finite, matrix6, vector3


def _derived_variance(
    standard_deviation: float, quality: float, multiplier: float = 1.0
) -> float:
    """Compute R in an order shared with runtime representability checks."""

    ratio = standard_deviation / quality
    return ratio * ratio * multiplier


@dataclass(frozen=True, slots=True)
class EstimatorConfig:
    """Noise values are one-sigma SI values at quality one.

    ``reorder_lag_s`` is a fixed acquisition-time watermark: samples arriving
    later than their acquisition time plus this lag are counted and discarded.
    This gives deterministic bounded-latency handling without applying an
    out-of-sequence measurement to a current-state filter.
    """

    initial_position_enu_m: Vector3 = (0.0, 0.0, 0.0)
    initial_velocity_enu_mps: Vector3 = (0.0, 0.0, 0.0)
    initial_covariance: Matrix6 = (
        (1.0, 0.0, 0.0, 0.0, 0.0, 0.0),
        (0.0, 1.0, 0.0, 0.0, 0.0, 0.0),
        (0.0, 0.0, 1.0, 0.0, 0.0, 0.0),
        (0.0, 0.0, 0.0, 1.0, 0.0, 0.0),
        (0.0, 0.0, 0.0, 0.0, 1.0, 0.0),
        (0.0, 0.0, 0.0, 0.0, 0.0, 1.0),
    )
    initial_timestamp_s: float = 0.0
    gravity_mps2: float = 9.80665
    acceleration_process_noise_std_mps2_sqrt_hz: float = 0.15
    gnss_position_std_m: Vector3 = (0.8, 0.8, 1.2)
    gnss_velocity_std_mps: Vector3 = (0.08, 0.08, 0.12)
    gnss_degraded_variance_multiplier: float = 16.0
    optical_flow_velocity_std_mps: float = 0.06
    range_altitude_std_m: float = 0.05
    minimum_quality: float = 0.05
    innovation_gate_nis: float | None = 16.0
    reorder_lag_s: float = 0.15
    health_degraded_trace_m2: float = 4.0
    health_poor_trace_m2: float = 16.0
    health_critical_trace_m2: float = 64.0

    def __post_init__(self) -> None:
        object.__setattr__(
            self,
            "initial_position_enu_m",
            vector3(self.initial_position_enu_m, "initial_position_enu_m"),
        )
        object.__setattr__(
            self,
            "initial_velocity_enu_mps",
            vector3(self.initial_velocity_enu_mps, "initial_velocity_enu_mps"),
        )
        object.__setattr__(
            self,
            "initial_covariance",
            matrix6(self.initial_covariance, "initial_covariance"),
        )
        for field in (
            "initial_timestamp_s",
            "gravity_mps2",
            "acceleration_process_noise_std_mps2_sqrt_hz",
            "gnss_degraded_variance_multiplier",
            "optical_flow_velocity_std_mps",
            "range_altitude_std_m",
            "minimum_quality",
            "reorder_lag_s",
            "health_degraded_trace_m2",
            "health_poor_trace_m2",
            "health_critical_trace_m2",
        ):
            object.__setattr__(self, field, finite(getattr(self, field), field))
        object.__setattr__(
            self,
            "gnss_position_std_m",
            vector3(self.gnss_position_std_m, "gnss_position_std_m"),
        )
        object.__setattr__(
            self,
            "gnss_velocity_std_mps",
            vector3(self.gnss_velocity_std_mps, "gnss_velocity_std_mps"),
        )
        if self.innovation_gate_nis is not None:
            object.__setattr__(
                self,
                "innovation_gate_nis",
                finite(self.innovation_gate_nis, "innovation_gate_nis"),
            )
        if (
            self.initial_timestamp_s < 0.0
            or self.gravity_mps2 <= 0.0
            or self.acceleration_process_noise_std_mps2_sqrt_hz < 0.0
            or any(
                value <= 0.0
                for value in self.gnss_position_std_m
                + self.gnss_velocity_std_mps
            )
            or self.gnss_degraded_variance_multiplier < 1.0
            or self.optical_flow_velocity_std_mps <= 0.0
            or self.range_altitude_std_m <= 0.0
            or not 0.0 < self.minimum_quality <= 1.0
            or self.reorder_lag_s < 0.0
            or (
                self.innovation_gate_nis is not None
                and self.innovation_gate_nis <= 0.0
            )
            or not (
                0.0
                < self.health_degraded_trace_m2
                < self.health_poor_trace_m2
                < self.health_critical_trace_m2
            )
        ):
            raise ValueError("estimator configuration values are out of range")
        position_trace = sum(
            self.initial_covariance[index][index] for index in range(3)
        )
        if not math.isfinite(position_trace):
            raise ValueError("initial position covariance trace must be finite")
        process_spectral_density = (
            self.acceleration_process_noise_std_mps2_sqrt_hz
            * self.acceleration_process_noise_std_mps2_sqrt_hz
        )
        if not math.isfinite(process_spectral_density) or (
            self.acceleration_process_noise_std_mps2_sqrt_hz > 0.0
            and process_spectral_density == 0.0
        ):
            raise ValueError("derived acceleration process spectral density must be finite")
        measurement_cases = [
            (std, self.minimum_quality, self.gnss_degraded_variance_multiplier)
            for std in self.gnss_position_std_m + self.gnss_velocity_std_mps
        ] + [
            (self.optical_flow_velocity_std_mps, self.minimum_quality, 1.0),
            (self.range_altitude_std_m, self.minimum_quality, 1.0),
        ]
        for standard_deviation, quality, multiplier in measurement_cases:
            variance = _derived_variance(standard_deviation, quality, multiplier)
            minimum_variance = standard_deviation * standard_deviation
            if (
                not math.isfinite(variance)
                or variance <= 0.0
                or not math.isfinite(minimum_variance)
                or minimum_variance <= 0.0
            ):
                raise ValueError(
                    "derived measurement variances must be finite and positive"
                )

    @classmethod
    def from_mapping(cls, data: Mapping[str, Any]) -> "EstimatorConfig":
        if not isinstance(data, Mapping) or any(type(key) is not str for key in data):
            raise ValueError("estimator configuration must be a string-keyed mapping")
        names = set(cls.__dataclass_fields__)
        unknown = set(data) - names
        if unknown:
            raise ValueError(f"unknown estimator fields: {sorted(unknown)}")
        return cls(**dict(data))


class _UniqueKeyLoader(yaml.SafeLoader):
    pass


def _unique_mapping(
    loader: _UniqueKeyLoader,
    node: yaml.MappingNode,
    deep: bool = False,
) -> dict[Any, Any]:
    result: dict[Any, Any] = {}
    for key_node, value_node in node.value:
        key = loader.construct_object(key_node, deep=deep)
        try:
            if key in result:
                raise ValueError(f"duplicate YAML key: {key!r}")
            result[key] = loader.construct_object(value_node, deep=deep)
        except TypeError as exc:
            raise ValueError("estimator YAML mapping keys must be hashable") from exc
    return result


_UniqueKeyLoader.add_constructor(BaseResolver.DEFAULT_MAPPING_TAG, _unique_mapping)


def load_estimator_config(path: str | Path) -> EstimatorConfig:
    with Path(path).open(encoding="utf-8") as stream:
        data = yaml.load(stream, Loader=_UniqueKeyLoader)
    return EstimatorConfig.from_mapping(data)
