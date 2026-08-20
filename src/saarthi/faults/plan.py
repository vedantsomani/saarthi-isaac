"""Finite, serializable and replayable GNSS fault plans."""

from __future__ import annotations

from dataclasses import dataclass
from heapq import heappop, heappush
import json
from random import Random
from typing import Any, Mapping

from saarthi.reproducibility import DenialInterval, canonical_json, hash_config
from saarthi.sensors.models import GnssConfig, GnssState

from .config import (
    FaultConfig,
    MAX_COMPILED_INTERVALS,
    MAX_PRIORITY,
    MAX_SEED,
    MIN_PRIORITY,
    _finite,
    _intermittent_occurrences,
)


_SEVERITY = {
    GnssState.DENIED: 0,
    GnssState.RECOVERING: 1,
    GnssState.DEGRADED: 2,
    GnssState.AVAILABLE: 3,
}


@dataclass(frozen=True, slots=True)
class RealizedInterval:
    """A concrete half-open interval in a compiled plan."""

    start_s: float
    end_s: float
    state: GnssState
    priority: int
    order: int
    source: str

    def __post_init__(self) -> None:
        for name in ("start_s", "end_s"):
            object.__setattr__(self, name, _finite(getattr(self, name), name))
        if self.start_s < 0.0 or self.end_s <= self.start_s:
            raise ValueError("realized interval must be positive and ordered")
        if (
            type(self.state) is not GnssState
            or type(self.priority) is not int
            or type(self.order) is not int
            or isinstance(self.priority, bool)
            or isinstance(self.order, bool)
            or not MIN_PRIORITY <= self.priority <= MAX_PRIORITY
            or not 0 <= self.order < MAX_COMPILED_INTERVALS
        ):
            raise ValueError("realized interval has invalid typed fields")
        if (
            type(self.source) is not str
            or not self.source.strip()
            or self.source != self.source.strip()
            or len(self.source) > 128
        ):
            raise ValueError("source must be a stripped string of 1 to 128 characters")

    def contains(self, timestamp_s: float) -> bool:
        return self.start_s <= timestamp_s < self.end_s

    def to_mapping(self) -> dict[str, Any]:
        return {
            "start_s": self.start_s,
            "end_s": self.end_s,
            "state": self.state.value,
            "priority": self.priority,
            "order": self.order,
            "source": self.source,
        }

    @classmethod
    def from_mapping(cls, data: Mapping[str, Any]) -> "RealizedInterval":
        expected = {"start_s", "end_s", "state", "priority", "order", "source"}
        if (
            type(data) is not dict
            or any(type(key) is not str for key in data)
            or set(data) != expected
        ):
            raise ValueError("realized interval mapping has unknown or missing fields")
        try:
            state = GnssState(data["state"])
        except (TypeError, ValueError) as exc:
            raise ValueError("realized interval state is invalid") from exc
        return cls(
            data["start_s"],
            data["end_s"],
            state,
            data["priority"],
            data["order"],
            data["source"],
        )


def _effective_denial_spans(
    intervals: tuple[RealizedInterval, ...],
    horizon_s: float,
) -> tuple[tuple[float, float, int], ...]:
    events: dict[float, list[tuple[bool, RealizedInterval]]] = {}
    for item in intervals:
        events.setdefault(item.start_s, []).append((True, item))
        events.setdefault(item.end_s, []).append((False, item))
    boundaries = sorted({0.0, horizon_s, *events})
    active: set[int] = set()
    heap: list[tuple[int, int, int, RealizedInterval]] = []
    spans: list[tuple[float, float, int]] = []
    for start, end in zip(boundaries, boundaries[1:]):
        for starts, item in events.get(start, ()):
            if starts:
                active.add(item.order)
                heappush(
                    heap,
                    (
                        -item.priority,
                        _SEVERITY[item.state],
                        item.order,
                        item,
                    ),
                )
            else:
                active.discard(item.order)
        while heap and heap[0][2] not in active:
            heappop(heap)
        if not heap or heap[0][3].state is not GnssState.DENIED:
            continue
        winning_priority = heap[0][3].priority
        if spans and spans[-1][1] == start:
            spans[-1] = (spans[-1][0], end, winning_priority)
        else:
            spans.append((start, end, winning_priority))
    return tuple(spans)


@dataclass(frozen=True, slots=True)
class FaultPlan:
    """Finite plan: priority, then severity, then declaration order wins."""

    seed: int
    horizon_s: float
    config_hash: str
    intervals: tuple[RealizedInterval, ...]

    def __post_init__(self) -> None:
        if (
            type(self.seed) is not int
            or isinstance(self.seed, bool)
            or not 0 <= self.seed <= MAX_SEED
        ):
            raise ValueError("plan seed must be an unsigned 64-bit integer")
        object.__setattr__(
            self,
            "horizon_s",
            _finite(self.horizon_s, "plan horizon_s", minimum=1e-12),
        )
        if (
            type(self.config_hash) is not str
            or len(self.config_hash) != 64
            or any(character not in "0123456789abcdef" for character in self.config_hash)
        ):
            raise ValueError("plan config_hash must be a lowercase SHA-256 digest")
        if type(self.intervals) is not tuple or any(
            type(item) is not RealizedInterval for item in self.intervals
        ):
            raise ValueError("plan intervals must be realized intervals")
        if len(self.intervals) > MAX_COMPILED_INTERVALS:
            raise ValueError(
                f"plan has more than {MAX_COMPILED_INTERVALS} intervals"
            )
        if any(item.end_s > self.horizon_s for item in self.intervals):
            raise ValueError("plan interval exceeds horizon")
        orders = tuple(item.order for item in self.intervals)
        if len(set(orders)) != len(orders):
            raise ValueError("plan interval order values must be unique")
        sources = tuple(item.source for item in self.intervals)
        if len(set(sources)) != len(sources):
            raise ValueError("plan interval sources must be unique")
        ordered = tuple(
            sorted(
                self.intervals,
                key=lambda item: (item.start_s, item.end_s, item.order),
            )
        )
        if ordered != self.intervals:
            raise ValueError("plan intervals must use stable chronological ordering")

    def _timestamp(self, timestamp_s: float) -> float:
        timestamp = _finite(timestamp_s, "timestamp_s", minimum=None)
        if not 0.0 <= timestamp <= self.horizon_s:
            raise ValueError("timestamp_s must lie in [0, horizon_s]")
        return timestamp

    def state_at(self, timestamp_s: float) -> GnssState:
        timestamp = self._timestamp(timestamp_s)
        matches = [item for item in self.intervals if item.contains(timestamp)]
        if not matches:
            return GnssState.AVAILABLE
        return min(
            matches,
            key=lambda item: (-item.priority, _SEVERITY[item.state], item.order),
        ).state

    def interval_at(self, timestamp_s: float) -> RealizedInterval | None:
        timestamp = self._timestamp(timestamp_s)
        matches = [item for item in self.intervals if item.contains(timestamp)]
        return None if not matches else min(
            matches,
            key=lambda item: (-item.priority, _SEVERITY[item.state], item.order),
        )

    def to_mapping(self) -> dict[str, Any]:
        return {
            "seed": self.seed,
            "horizon_s": self.horizon_s,
            "config_hash": self.config_hash,
            "intervals": [item.to_mapping() for item in self.intervals],
        }

    def to_dict(self) -> dict[str, Any]:
        """Return the stable JSON-compatible replay representation."""
        return self.to_mapping()

    def to_json(self) -> str:
        return canonical_json(self.to_mapping())

    @property
    def digest(self) -> str:
        return hash_config(self.to_mapping())

    @property
    def hash(self) -> str:
        """SHA-256 of the canonical replay representation."""
        return self.digest

    @classmethod
    def from_mapping(cls, data: Mapping[str, Any]) -> "FaultPlan":
        expected = {"seed", "horizon_s", "config_hash", "intervals"}
        if (
            type(data) is not dict
            or any(type(key) is not str for key in data)
            or set(data) != expected
            or type(data["intervals"]) is not list
        ):
            raise ValueError("fault plan mapping has unknown or missing fields")
        return cls(
            data["seed"],
            data["horizon_s"],
            data["config_hash"],
            tuple(
                RealizedInterval.from_mapping(item)
                for item in data["intervals"]
            ),
        )

    @classmethod
    def from_json(cls, payload: str) -> "FaultPlan":
        if type(payload) is not str:
            raise TypeError("payload must be a string")
        try:
            def unique_object(pairs: list[tuple[str, Any]]) -> dict[str, Any]:
                result: dict[str, Any] = {}
                for key, value in pairs:
                    if key in result:
                        raise ValueError(f"duplicate JSON key: {key!r}")
                    result[key] = value
                return result
            def reject_constant(value: str) -> None:
                raise ValueError(f"non-finite JSON number {value!r} is forbidden")
            data = json.loads(payload, object_pairs_hook=unique_object, parse_constant=reject_constant)
        except json.JSONDecodeError as exc:
            raise ValueError("fault plan is not valid JSON") from exc
        return cls.from_mapping(data)

    def injected_denial_schedule(self) -> tuple[DenialInterval, ...]:
        """Return effective DENIED spans selected by this plan in O(n log n)."""

        return tuple(
            DenialInterval(start, end)
            for start, end, _ in _effective_denial_spans(
                self.intervals,
                self.horizon_s,
            )
        )

    def denial_schedule(
        self,
        *,
        upstream_denials: tuple[DenialInterval, ...],
    ) -> tuple[DenialInterval, ...]:
        """Merge injected and explicitly supplied upstream DENIED spans."""

        if type(upstream_denials) is not tuple or any(
            type(item) is not DenialInterval for item in upstream_denials
        ):
            raise TypeError("upstream_denials must be a tuple of DenialInterval values")
        if any(item.end_s > self.horizon_s for item in upstream_denials):
            raise ValueError("upstream denial interval exceeds plan horizon")
        ordered = sorted(
            (*self.injected_denial_schedule(), *upstream_denials),
            key=lambda item: (item.start_s, item.end_s),
        )
        merged: list[DenialInterval] = []
        for item in ordered:
            if merged and item.start_s <= merged[-1].end_s:
                merged[-1] = DenialInterval(
                    merged[-1].start_s,
                    max(merged[-1].end_s, item.end_s),
                )
            else:
                merged.append(item)
        return tuple(merged)


def manifest_denial_schedule(
    plan: FaultPlan,
    gnss_config: GnssConfig,
) -> tuple[DenialInterval, ...]:
    """Build the effective manifest schedule from source and injected GNSS denial."""

    if type(plan) is not FaultPlan:
        raise TypeError("plan must be FaultPlan")
    if type(gnss_config) is not GnssConfig:
        raise TypeError("gnss_config must be GnssConfig")
    source = [
        DenialInterval(item.start_s, item.end_s)
        for item in gnss_config.state_intervals
        if item.state is GnssState.DENIED
    ]
    source.extend(
        DenialInterval(item.start_s, item.end_s)
        for item in gnss_config.dropout.intervals
    )
    return plan.denial_schedule(upstream_denials=tuple(source))


def compile_fault_plan(config: FaultConfig, *, seed: int | None = None) -> FaultPlan:
    """Compile config using a dedicated PRNG; sensor model PRNG state is never touched."""

    if type(config) is not FaultConfig:
        raise TypeError("config must be FaultConfig")
    plan_seed = config.seed if seed is None else seed
    if (
        type(plan_seed) is not int
        or isinstance(plan_seed, bool)
        or not 0 <= plan_seed <= MAX_SEED
    ):
        raise ValueError("seed must be an unsigned 64-bit integer")
    intervals: list[RealizedInterval] = []
    order = 0

    def add(start: float, end: float, state: GnssState, priority: int, source: str) -> None:
        nonlocal order
        intervals.append(RealizedInterval(start, end, state, priority, order, source))
        order += 1
    for index, item in enumerate(config.scheduled):
        add(item.start_s, item.end_s, item.state, item.priority, f"scheduled[{index}]")
    rng = Random(plan_seed + 0x50524148)
    for index, item in enumerate(config.random):
        latest = item.end_s - item.duration_s
        for occurrence in range(item.count):
            start = (
                item.start_s
                if latest == item.start_s
                else rng.uniform(item.start_s, latest)
            )
            add(
                start,
                start + item.duration_s,
                item.state,
                item.priority,
                f"random[{index}]#{occurrence}",
            )
    for index, item in enumerate(config.intermittent):
        period = item.on_s + item.off_s
        occurrences = _intermittent_occurrences(
            item.start_s,
            item.end_s,
            item.on_s,
            item.off_s,
        )
        for occurrence in range(occurrences):
            cursor = item.start_s + occurrence * period
            if cursor >= item.end_s:
                break
            add(
                cursor,
                min(cursor + item.on_s, item.end_s),
                item.state,
                item.priority,
                f"intermittent[{index}]#{occurrence}",
            )
    if config.recovery_delay_s > 0.0:
        original = tuple(
            sorted(
                intervals,
                key=lambda item: (item.start_s, item.end_s, item.order),
            )
        )
        for index, (_, denied_end_s, denied_priority) in enumerate(
            _effective_denial_spans(original, config.horizon_s)
        ):
            recovery_end_s = min(
                config.horizon_s,
                denied_end_s + config.recovery_delay_s,
            )
            if recovery_end_s > denied_end_s:
                add(
                    denied_end_s,
                    recovery_end_s,
                    GnssState.RECOVERING,
                    denied_priority,
                    f"recovery[{index}]",
                )
    return FaultPlan(
        plan_seed,
        config.horizon_s,
        config.hash,
        tuple(
            sorted(
                intervals,
                key=lambda item: (item.start_s, item.end_s, item.order),
            )
        ),
    )
