"""Strict configuration for the laptop-light classical local planner."""

from __future__ import annotations

from dataclasses import dataclass
import math
from pathlib import Path
from typing import Any, Mapping

import yaml
from yaml.resolver import BaseResolver

from .models import finite


@dataclass(frozen=True, slots=True)
class ClassicalPlannerConfig:
    max_horizontal_speed_mps: float = 1.2
    max_vertical_speed_mps: float = 0.5
    minimum_motion_speed_mps: float = 0.12
    nominal_covariance_trace_m2: float = 0.25
    hold_covariance_trace_m2: float = 4.0
    failsafe_covariance_trace_m2: float = 16.0
    denied_covariance_limit_m2: float = 2.0
    degraded_health_speed_scale: float = 0.65
    degraded_gnss_speed_scale: float = 0.75
    denied_speed_scale: float = 0.55
    flow_min_quality: float = 0.30
    range_min_m: float = 0.15
    range_max_m: float = 3.5
    observation_max_age_s: float = 0.25
    planning_horizon_s: float = 1.5
    candidate_heading_offsets_rad: tuple[float, ...] = (
        0.0,
        -0.5235987755982988,
        0.5235987755982988,
        -1.0471975511965976,
        1.0471975511965976,
        -1.5707963267948966,
        1.5707963267948966,
    )
    candidate_speed_scales: tuple[float, ...] = (1.0, 0.65)
    max_obstacles: int = 64
    max_localization_regions: int = 32
    vehicle_radius_m: float = 0.10
    collision_margin_m: float = 0.25
    obstacle_influence_m: float = 1.0
    maximum_collision_risk: float = 100.0
    uncertainty_growth_m2_per_s: float = 0.14
    flow_uncertainty_reduction_m2_per_s: float = 0.10
    range_uncertainty_reduction_m2_per_s: float = 0.06
    active_localization_reduction_m2: float = 1.0
    minimum_predicted_uncertainty_m2: float = 0.01
    waypoint_tolerance_m: float = 0.12
    weight_path: float = 1.0
    weight_uncertainty: float = 2.0
    weight_obstacle: float = 8.0
    weight_control: float = 0.15

    def __post_init__(self) -> None:
        scalar_names = tuple(
            name
            for name in self.__dataclass_fields__
            if not name.startswith("candidate_")
            and name not in ("max_obstacles", "max_localization_regions")
        )
        for name in scalar_names:
            object.__setattr__(self, name, finite(getattr(self, name), name))
        for name in ("candidate_heading_offsets_rad", "candidate_speed_scales"):
            value = getattr(self, name)
            if isinstance(value, (str, bytes)):
                raise ValueError(f"{name} must be a finite numeric sequence")
            try:
                converted = tuple(finite(item, name) for item in value)
            except TypeError as exc:
                raise ValueError(f"{name} must be a finite numeric sequence") from exc
            object.__setattr__(self, name, converted)
        if (
            type(self.max_obstacles) is not int
            or type(self.max_localization_regions) is not int
            or not 1 <= self.max_obstacles <= 256
            or not 1 <= self.max_localization_regions <= 128
        ):
            raise ValueError("environment input count limits must be bounded positive integers")

        strictly_positive = (
            "max_horizontal_speed_mps",
            "max_vertical_speed_mps",
            "minimum_motion_speed_mps",
            "nominal_covariance_trace_m2",
            "hold_covariance_trace_m2",
            "failsafe_covariance_trace_m2",
            "denied_covariance_limit_m2",
            "range_max_m",
            "observation_max_age_s",
            "planning_horizon_s",
            "vehicle_radius_m",
            "collision_margin_m",
            "obstacle_influence_m",
            "maximum_collision_risk",
            "uncertainty_growth_m2_per_s",
            "active_localization_reduction_m2",
            "minimum_predicted_uncertainty_m2",
            "waypoint_tolerance_m",
            "weight_path",
            "weight_obstacle",
        )
        if any(getattr(self, name) <= 0.0 for name in strictly_positive):
            raise ValueError("planner positive fields must be greater than zero")
        if any(
            getattr(self, name) < 0.0
            for name in (
                "range_min_m",
                "flow_uncertainty_reduction_m2_per_s",
                "range_uncertainty_reduction_m2_per_s",
                "weight_uncertainty",
                "weight_control",
            )
        ):
            raise ValueError("planner non-negative fields must not be negative")
        if not (
            0.0 < self.minimum_motion_speed_mps <= self.max_horizontal_speed_mps
            and self.nominal_covariance_trace_m2 < self.hold_covariance_trace_m2
            < self.failsafe_covariance_trace_m2
            and self.nominal_covariance_trace_m2 < self.denied_covariance_limit_m2
            <= self.hold_covariance_trace_m2
            and 0.0 <= self.range_min_m < self.range_max_m
            and 0.0 <= self.flow_min_quality <= 1.0
        ):
            raise ValueError("planner covariance, range, flow, or speed bounds are inconsistent")
        for name in (
            "degraded_health_speed_scale",
            "degraded_gnss_speed_scale",
            "denied_speed_scale",
        ):
            if not 0.0 < getattr(self, name) <= 1.0:
                raise ValueError(f"{name} must lie in (0, 1]")
        if (
            not self.candidate_heading_offsets_rad
            or not self.candidate_speed_scales
            or len(self.candidate_heading_offsets_rad) * len(self.candidate_speed_scales) > 64
            or len(set(self.candidate_heading_offsets_rad)) != len(self.candidate_heading_offsets_rad)
            or len(set(self.candidate_speed_scales)) != len(self.candidate_speed_scales)
            or any(abs(value) > math.pi for value in self.candidate_heading_offsets_rad)
            or any(not 0.0 < value <= 1.0 for value in self.candidate_speed_scales)
            or any(
                value * self.max_horizontal_speed_mps < self.minimum_motion_speed_mps
                for value in self.candidate_speed_scales
            )
        ):
            raise ValueError(
                "candidate grid must be unique, bounded, non-empty, respect the motion floor, and contain at most 64 entries"
            )
        # Check calculations used by every candidate are representable now,
        # instead of allowing a valid-looking config to overflow at runtime.
        max_growth_m2 = (
            1.5
            * self.uncertainty_growth_m2_per_s
            * self.planning_horizon_s
        )
        max_flow_reduction_m2 = (
            self.flow_uncertainty_reduction_m2_per_s
            * self.planning_horizon_s
        )
        max_range_reduction_m2 = (
            self.range_uncertainty_reduction_m2_per_s
            * self.planning_horizon_s
        )
        max_predicted_uncertainty_m2 = (
            self.failsafe_covariance_trace_m2 + max_growth_m2
        )
        max_weighted_uncertainty = (
            max_predicted_uncertainty_m2 * self.weight_uncertainty
        )
        max_weighted_obstacle = (
            self.maximum_collision_risk * self.weight_obstacle
        )
        max_candidate_control_effort = (
            self.max_horizontal_speed_mps * self.max_horizontal_speed_mps
            + self.max_vertical_speed_mps * self.max_vertical_speed_mps
        )
        max_weighted_candidate_control = (
            max_candidate_control_effort * self.weight_control
        )
        derived = (
            self.max_horizontal_speed_mps * self.planning_horizon_s,
            self.max_vertical_speed_mps * self.planning_horizon_s,
            max_growth_m2,
            max_flow_reduction_m2,
            max_range_reduction_m2,
            self.active_localization_reduction_m2 * self.weight_uncertainty,
            max_predicted_uncertainty_m2,
            max_weighted_uncertainty,
            max_weighted_obstacle,
            max_candidate_control_effort,
            max_weighted_candidate_control,
        )
        if any(not math.isfinite(value) for value in derived):
            raise ValueError("derived planner values must be representable")
        try:
            maximum_fixed_weighted_cost = math.fsum(
                (
                    max_weighted_uncertainty,
                    max_weighted_obstacle,
                    max_weighted_candidate_control,
                )
            )
        except (OverflowError, ValueError) as exc:
            raise ValueError("derived planner cost sum must be representable") from exc
        if not math.isfinite(maximum_fixed_weighted_cost):
            raise ValueError("derived planner cost sum must be representable")

    @classmethod
    def from_mapping(cls, data: Mapping[str, Any]) -> "ClassicalPlannerConfig":
        if not isinstance(data, Mapping) or any(type(key) is not str for key in data):
            raise ValueError("classical planner configuration must be a string-keyed mapping")
        unknown = set(data) - set(cls.__dataclass_fields__)
        if unknown:
            raise ValueError(f"unknown classical planner fields: {sorted(unknown)}")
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
            raise ValueError("classical planner YAML keys must be hashable") from exc
    return result


_UniqueKeyLoader.add_constructor(BaseResolver.DEFAULT_MAPPING_TAG, _unique_mapping)


def load_classical_planner_config(path: str | Path) -> ClassicalPlannerConfig:
    with Path(path).open(encoding="utf-8") as stream:
        data = yaml.load(stream, Loader=_UniqueKeyLoader)
    return ClassicalPlannerConfig.from_mapping(data)
