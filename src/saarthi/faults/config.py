"""Strict, simulator-independent configuration for deterministic GNSS faults."""

from __future__ import annotations

from dataclasses import dataclass
from math import ceil, isfinite
from pathlib import Path
from typing import Any, Mapping

import yaml
from yaml.resolver import BaseResolver

from saarthi.reproducibility import hash_config
from saarthi.sensors.models import GnssState


MAX_SEED = 2**64 - 1
MAX_REALIZED_INTERVALS = 10_000
MAX_COMPILED_INTERVALS = 2 * MAX_REALIZED_INTERVALS
MIN_PRIORITY = -(2**31)
MAX_PRIORITY = 2**31 - 1


def _finite(
    value: object,
    name: str,
    *,
    minimum: float | None = 0.0,
) -> float:
    if type(value) not in (int, float) or isinstance(value, bool):
        raise ValueError(f"{name} must be a finite number")
    try:
        result = float(value)
    except OverflowError as exc:
        raise ValueError(f"{name} must be a representable finite number") from exc
    if not isfinite(result) or (minimum is not None and result < minimum):
        suffix = "" if minimum is None else f" and >= {minimum}"
        raise ValueError(f"{name} must be finite{suffix}")
    return result


def _state(value: object, name: str) -> GnssState:
    if type(value) is not str:
        raise ValueError(f"{name} must be a GNSS state string")
    try:
        return GnssState(value)
    except ValueError as exc:
        raise ValueError(f"{name} is not a GNSS state") from exc


def _priority(value: object, name: str) -> int:
    if (
        type(value) is not int
        or isinstance(value, bool)
        or not MIN_PRIORITY <= value <= MAX_PRIORITY
    ):
        raise ValueError(
            f"{name} must be a signed 32-bit integer in "
            f"[{MIN_PRIORITY}, {MAX_PRIORITY}]"
        )
    return value


def _intermittent_occurrences(
    start_s: float,
    end_s: float,
    on_s: float,
    off_s: float,
) -> int:
    period = on_s + off_s
    if not isfinite(period) or start_s + period <= start_s:
        raise ValueError("intermittent period cannot advance at this timestamp scale")
    ratio = (end_s - start_s) / period
    if not isfinite(ratio) or ratio > MAX_REALIZED_INTERVALS:
        raise ValueError(
            f"intermittent fault creates more than {MAX_REALIZED_INTERVALS} intervals"
        )
    return max(1, ceil(ratio))


def _mapping(value: object, name: str) -> dict[str, Any]:
    if type(value) is not dict or any(type(key) is not str for key in value):
        raise ValueError(f"{name} must be a string-keyed mapping")
    return dict(value)


def _exact(value: object, names: set[str], name: str) -> dict[str, Any]:
    result = _mapping(value, name)
    unknown, missing = set(result) - names, names - set(result)
    if unknown or missing:
        raise ValueError(
            f"{name} fields mismatch; missing={sorted(missing)}, "
            f"unknown={sorted(unknown)}"
        )
    return result


@dataclass(frozen=True, slots=True)
class ScheduledFault:
    """One explicitly scheduled half-open GNSS state interval."""

    start_s: float
    end_s: float
    state: GnssState
    priority: int = 0

    def __post_init__(self) -> None:
        object.__setattr__(self, "start_s", _finite(self.start_s, "start_s"))
        object.__setattr__(self, "end_s", _finite(self.end_s, "end_s"))
        if self.end_s <= self.start_s:
            raise ValueError("fault interval end_s must be greater than start_s")
        if type(self.state) is not GnssState:
            raise ValueError("state must be GnssState")
        _priority(self.priority, "priority")


@dataclass(frozen=True, slots=True)
class RandomFault:
    """Seeded placements of equal-length fault intervals within a finite window."""

    start_s: float
    end_s: float
    duration_s: float
    count: int
    state: GnssState
    priority: int = 0

    def __post_init__(self) -> None:
        object.__setattr__(self, "start_s", _finite(self.start_s, "random.start_s"))
        object.__setattr__(self, "end_s", _finite(self.end_s, "random.end_s"))
        object.__setattr__(
            self,
            "duration_s",
            _finite(self.duration_s, "random.duration_s", minimum=1e-12),
        )
        if self.end_s <= self.start_s or self.duration_s > self.end_s - self.start_s:
            raise ValueError("random fault duration must fit inside its window")
        if self.end_s + self.duration_s <= self.end_s:
            raise ValueError(
                "random fault duration cannot advance at this timestamp scale"
            )
        if (
            type(self.count) is not int
            or isinstance(self.count, bool)
            or not 0 <= self.count <= MAX_REALIZED_INTERVALS
        ):
            raise ValueError(
                f"random count must be an integer in [0, {MAX_REALIZED_INTERVALS}]"
            )
        if type(self.state) is not GnssState:
            raise ValueError("random state must be GnssState")
        _priority(self.priority, "random priority")


@dataclass(frozen=True, slots=True)
class IntermittentFault:
    """A periodic on/off fault, active first at ``start_s`` and ending at ``end_s``."""

    start_s: float
    end_s: float
    on_s: float
    off_s: float
    state: GnssState
    priority: int = 0

    def __post_init__(self) -> None:
        object.__setattr__(
            self,
            "start_s",
            _finite(self.start_s, "intermittent.start_s"),
        )
        object.__setattr__(
            self,
            "end_s",
            _finite(self.end_s, "intermittent.end_s"),
        )
        object.__setattr__(
            self,
            "on_s",
            _finite(self.on_s, "intermittent.on_s", minimum=1e-12),
        )
        object.__setattr__(
            self,
            "off_s",
            _finite(self.off_s, "intermittent.off_s", minimum=1e-12),
        )
        if self.end_s <= self.start_s:
            raise ValueError("intermittent end_s must be greater than start_s")
        if self.end_s + self.on_s <= self.end_s:
            raise ValueError(
                "intermittent on_s cannot advance at this timestamp scale"
            )
        if type(self.state) is not GnssState:
            raise ValueError("intermittent state must be GnssState")
        _priority(self.priority, "intermittent priority")
        _intermittent_occurrences(
            self.start_s,
            self.end_s,
            self.on_s,
            self.off_s,
        )


@dataclass(frozen=True, slots=True)
class DegradedNoise:
    """Additional zero-mean Gaussian error, applied only at the measurement boundary."""

    position_sigma_m: float = 0.0
    velocity_sigma_mps: float = 0.0
    quality_scale: float = 0.7

    def __post_init__(self) -> None:
        object.__setattr__(
            self,
            "position_sigma_m",
            _finite(self.position_sigma_m, "position_sigma_m"),
        )
        object.__setattr__(
            self,
            "velocity_sigma_mps",
            _finite(self.velocity_sigma_mps, "velocity_sigma_mps"),
        )
        object.__setattr__(
            self,
            "quality_scale",
            _finite(self.quality_scale, "quality_scale"),
        )
        if self.quality_scale > 1.0:
            raise ValueError("quality_scale must be <= 1")


@dataclass(frozen=True, slots=True)
class FaultConfig:
    """All state required to deterministically compile a finite GNSS fault plan."""

    seed: int = 1
    horizon_s: float = 60.0
    recovery_delay_s: float = 0.0
    scheduled: tuple[ScheduledFault, ...] = ()
    random: tuple[RandomFault, ...] = ()
    intermittent: tuple[IntermittentFault, ...] = ()
    degraded_noise: DegradedNoise = DegradedNoise()

    def __post_init__(self) -> None:
        if (
            type(self.seed) is not int
            or isinstance(self.seed, bool)
            or not 0 <= self.seed <= MAX_SEED
        ):
            raise ValueError("seed must be an unsigned 64-bit integer")
        object.__setattr__(
            self,
            "horizon_s",
            _finite(self.horizon_s, "horizon_s", minimum=1e-12),
        )
        object.__setattr__(
            self,
            "recovery_delay_s",
            _finite(self.recovery_delay_s, "recovery_delay_s"),
        )
        if (
            self.recovery_delay_s > 0.0
            and self.horizon_s + self.recovery_delay_s <= self.horizon_s
        ):
            raise ValueError(
                "recovery_delay_s cannot advance at the configured timestamp scale"
            )
        for name, entries, cls in (
            ("scheduled", self.scheduled, ScheduledFault),
            ("random", self.random, RandomFault),
            ("intermittent", self.intermittent, IntermittentFault),
        ):
            if type(entries) is not tuple or any(type(item) is not cls for item in entries):
                raise ValueError(f"{name} must be a tuple of {cls.__name__}")
            if any(item.end_s > self.horizon_s for item in entries):
                raise ValueError(f"{name} interval exceeds horizon_s")
        declaration_count = (
            len(self.scheduled) + len(self.random) + len(self.intermittent)
        )
        if declaration_count > MAX_REALIZED_INTERVALS:
            raise ValueError(
                f"fault config has more than {MAX_REALIZED_INTERVALS} declarations"
            )
        if type(self.degraded_noise) is not DegradedNoise:
            raise ValueError("degraded_noise must be DegradedNoise")
        realized_count = (
            sum(item.count for item in self.random)
            + sum(
                _intermittent_occurrences(
                    item.start_s,
                    item.end_s,
                    item.on_s,
                    item.off_s,
                )
                for item in self.intermittent
            )
            + len(self.scheduled)
        )
        if realized_count > MAX_REALIZED_INTERVALS:
            raise ValueError(
                f"fault config creates more than {MAX_REALIZED_INTERVALS} realized intervals"
            )
        maximum_compiled_count = realized_count + (
            realized_count if self.recovery_delay_s > 0.0 else 0
        )
        if maximum_compiled_count > MAX_COMPILED_INTERVALS:
            raise ValueError(
                f"fault config creates more than {MAX_COMPILED_INTERVALS} compiled intervals"
            )

    def to_dict(self) -> dict[str, Any]:
        def interval(
            item: ScheduledFault | RandomFault | IntermittentFault,
        ) -> dict[str, float | int | str]:
            return {
                "start_s": item.start_s,
                "end_s": item.end_s,
                "state": item.state.value,
                "priority": item.priority,
            }

        return {
            "seed": self.seed,
            "horizon_s": self.horizon_s,
            "recovery_delay_s": self.recovery_delay_s,
            "scheduled": [interval(item) for item in self.scheduled],
            "random": [
                {
                    **interval(item),
                    "duration_s": item.duration_s,
                    "count": item.count,
                }
                for item in self.random
            ],
            "intermittent": [
                {
                    **interval(item),
                    "on_s": item.on_s,
                    "off_s": item.off_s,
                }
                for item in self.intermittent
            ],
            "degraded_noise": {
                "position_sigma_m": self.degraded_noise.position_sigma_m,
                "velocity_sigma_mps": self.degraded_noise.velocity_sigma_mps,
                "quality_scale": self.degraded_noise.quality_scale,
            },
        }

    @property
    def hash(self) -> str:
        return hash_config(self.to_dict())

    @classmethod
    def from_mapping(cls, data: Mapping[str, Any]) -> "FaultConfig":
        values = _exact(
            data,
            {
                "seed",
                "horizon_s",
                "recovery_delay_s",
                "scheduled",
                "random",
                "intermittent",
                "degraded_noise",
            },
            "fault configuration",
        )

        def parse(items: object, parser, name: str):
            if type(items) is not list:
                raise ValueError(f"{name} must be an array")
            return tuple(parser(item, index) for index, item in enumerate(items))

        def scheduled(item: object, index: int) -> ScheduledFault:
            parsed = _exact(
                item,
                {"start_s", "end_s", "state", "priority"},
                f"scheduled[{index}]",
            )
            parsed["state"] = _state(parsed["state"], f"scheduled[{index}].state")
            return ScheduledFault(**parsed)

        def random(item: object, index: int) -> RandomFault:
            parsed = _exact(
                item,
                {
                    "start_s",
                    "end_s",
                    "duration_s",
                    "count",
                    "state",
                    "priority",
                },
                f"random[{index}]",
            )
            parsed["state"] = _state(parsed["state"], f"random[{index}].state")
            return RandomFault(**parsed)

        def intermittent(item: object, index: int) -> IntermittentFault:
            parsed = _exact(
                item,
                {
                    "start_s",
                    "end_s",
                    "on_s",
                    "off_s",
                    "state",
                    "priority",
                },
                f"intermittent[{index}]",
            )
            parsed["state"] = _state(
                parsed["state"],
                f"intermittent[{index}].state",
            )
            return IntermittentFault(**parsed)

        noise = DegradedNoise(
            **_exact(
                values["degraded_noise"],
                {"position_sigma_m", "velocity_sigma_mps", "quality_scale"},
                "degraded_noise",
            )
        )
        return cls(
            seed=values["seed"],
            horizon_s=values["horizon_s"],
            recovery_delay_s=values["recovery_delay_s"],
            scheduled=parse(values["scheduled"], scheduled, "scheduled"),
            random=parse(values["random"], random, "random"),
            intermittent=parse(
                values["intermittent"], intermittent, "intermittent"
            ),
            degraded_noise=noise,
        )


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
            raise ValueError("fault YAML mapping keys must be hashable") from exc
    return result


_UniqueKeyLoader.add_constructor(BaseResolver.DEFAULT_MAPPING_TAG, _unique_mapping)


def load_fault_config(path: str | Path) -> FaultConfig:
    with Path(path).open(encoding="utf-8") as stream:
        data = yaml.load(stream, Loader=_UniqueKeyLoader)
    return FaultConfig.from_mapping(data)
