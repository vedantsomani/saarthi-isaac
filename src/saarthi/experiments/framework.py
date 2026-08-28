"""Strict, Kit-free PRAHARI scenario registry, manifests, and statistics."""

from __future__ import annotations

from dataclasses import asdict, dataclass
import math
from statistics import median
from typing import Any, Iterable, Mapping

from saarthi.reproducibility import hash_config


ALGORITHMS = ("C", "P", "B", "BS")


@dataclass(frozen=True, slots=True)
class Scenario:
    """One immutable S0-S16 evaluation condition.

    Values describe the externally visible experimental condition. Runners may
    implement them in different worlds, but must preserve these semantics and
    record any unsupported field as a failed run rather than silently weakening
    the condition.
    """

    scenario_id: str
    name: str
    gnss_profile: str = "AVAILABLE"
    denial_duration_s: float = 0.0
    surface: str = "HIGH_TEXTURE"
    flow_profile: str = "NOMINAL"
    wind_profile: str = "NONE"
    sensor_noise_scale: float = 1.0
    measurement_latency_s: float = 0.0
    inspection_enabled: bool = False
    world: str = "LIGHTWEIGHT"

    def __post_init__(self) -> None:
        if self.scenario_id not in {f"S{index}" for index in range(17)}:
            raise ValueError("scenario_id must be S0 through S16")
        if type(self.name) is not str or not self.name.strip():
            raise ValueError("scenario name must be non-empty")
        if self.gnss_profile not in {"AVAILABLE", "SCHEDULED_DENIAL", "INTERMITTENT", "RECOVERY"}:
            raise ValueError("unsupported GNSS profile")
        if self.surface not in {"HIGH_TEXTURE", "MEDIUM_TEXTURE", "LOW_TEXTURE", "FEATURELESS"}:
            raise ValueError("unsupported surface")
        if self.flow_profile not in {"NOMINAL", "DEGRADED", "DROPOUT"}:
            raise ValueError("unsupported flow profile")
        if self.wind_profile not in {"NONE", "STEADY", "GUST", "TURBULENCE"}:
            raise ValueError("unsupported wind profile")
        for field in ("denial_duration_s", "sensor_noise_scale", "measurement_latency_s"):
            value = getattr(self, field)
            if type(value) not in (int, float) or type(value) is bool or not math.isfinite(value) or value < 0.0:
                raise ValueError(f"{field} must be finite and non-negative")
        if type(self.inspection_enabled) is not bool or self.world not in {"LIGHTWEIGHT", "COUNTEREXAMPLE", "BENNETT"}:
            raise ValueError("scenario world/application fields are invalid")


def scenario_registry() -> tuple[Scenario, ...]:
    """Return the exact deterministic scenario matrix mandated by the spec."""

    return (
        Scenario("S0", "nominal GNSS"),
        Scenario("S1", "short GNSS outage", "SCHEDULED_DENIAL", 2.0),
        Scenario("S2", "medium GNSS outage", "SCHEDULED_DENIAL", 5.0),
        Scenario("S3", "long GNSS outage", "SCHEDULED_DENIAL", 10.0),
        Scenario("S4", "low-texture route", surface="LOW_TEXTURE"),
        Scenario("S5", "optical-flow degradation", flow_profile="DEGRADED"),
        Scenario("S6", "optical-flow dropout", flow_profile="DROPOUT"),
        Scenario("S7", "steady crosswind", wind_profile="STEADY"),
        Scenario("S8", "gust event", wind_profile="GUST"),
        Scenario("S9", "sensor noise", sensor_noise_scale=2.0),
        Scenario("S10", "measurement latency", measurement_latency_s=0.20),
        Scenario("S11", "intermittent GNSS", gnss_profile="INTERMITTENT", denial_duration_s=8.0),
        Scenario(
            "S12", "combined denial, poor texture, and gust", "SCHEDULED_DENIAL", 8.0,
            "FEATURELESS", "DEGRADED", "GUST",
        ),
        Scenario("S13", "GNSS recovery", gnss_profile="RECOVERY", denial_duration_s=6.0),
        Scenario("S14", "counterexample", world="COUNTEREXAMPLE"),
        Scenario("S15", "infrastructure inspection", inspection_enabled=True),
        Scenario("S16", "Bennett demo", inspection_enabled=True, world="BENNETT"),
    )


def build_manifest(
    *,
    seeds: Iterable[int] | None = None,
    seed: int | None = None,
    algorithms: Iterable[str],
    scenarios: Iterable[Scenario],
    checkpoint_hashes: Mapping[str, str | None] | None = None,
) -> dict[str, Any]:
    """Build a canonical batch manifest and content hash.

    ``seed`` remains accepted for compatibility and is normalized to a
    one-element seed list. New callers should pass ``seeds``.
    """

    if (seeds is None) == (seed is None):
        raise ValueError("provide exactly one of seed or seeds")
    seed_values = (seed,) if seed is not None else tuple(seeds or ())
    if not seed_values or any(type(value) is not int or value < 0 for value in seed_values):
        raise ValueError("seeds must be non-negative integers")
    if len(set(seed_values)) != len(seed_values):
        raise ValueError("seeds must be unique")
    algorithm_values = tuple(algorithms)
    if not algorithm_values or any(value not in ALGORITHMS for value in algorithm_values):
        raise ValueError("algorithms must be drawn from C/P/B/BS")
    if len(set(algorithm_values)) != len(algorithm_values):
        raise ValueError("algorithms must be unique")
    scenario_values = tuple(scenarios)
    if not scenario_values or len({value.scenario_id for value in scenario_values}) != len(scenario_values):
        raise ValueError("scenarios must have unique IDs")
    hashes = dict(checkpoint_hashes or {})
    if set(hashes) - set(algorithm_values):
        raise ValueError("checkpoint hashes contain an unselected algorithm")
    for algorithm, value in hashes.items():
        if value is not None and (type(value) is not str or len(value) != 64 or any(c not in "0123456789abcdef" for c in value)):
            raise ValueError(f"invalid checkpoint SHA-256 for {algorithm}")
    payload: dict[str, Any] = {
        "schema_version": 2,
        "seeds": list(seed_values),
        "algorithms": list(algorithm_values),
        "scenarios": [asdict(value) for value in scenario_values],
        "checkpoint_hashes": {key: hashes.get(key) for key in algorithm_values},
    }
    payload["manifest_sha256"] = hash_config(payload)
    return payload


def _t_critical_95(n: int) -> float:
    # Conservative two-sided Student-t critical values; normal approximation
    # above 30. This avoids a heavyweight statistics dependency.
    values = {2: 12.706, 3: 4.303, 4: 3.182, 5: 2.776, 6: 2.571, 7: 2.447, 8: 2.365, 9: 2.306, 10: 2.262,
              11: 2.228, 12: 2.201, 13: 2.179, 14: 2.160, 15: 2.145, 16: 2.131, 17: 2.120, 18: 2.110, 19: 2.101,
              20: 2.093, 21: 2.086, 22: 2.080, 23: 2.074, 24: 2.069, 25: 2.064, 26: 2.060, 27: 2.056, 28: 2.052,
              29: 2.048, 30: 2.045}
    return values.get(n, 1.96)


def aggregate_results(
    rows: Iterable[Mapping[str, Any]],
    *,
    group_fields: tuple[str, ...] = ("algorithm", "scenario"),
) -> list[dict[str, Any]]:
    """Compute complete descriptive statistics without dropping failures."""

    groups: dict[tuple[Any, ...], list[Mapping[str, Any]]] = {}
    for row in rows:
        key = tuple(row.get(field) for field in group_fields)
        if any(value is None for value in key):
            raise ValueError("every result row must contain group fields")
        groups.setdefault(key, []).append(row)
    output: list[dict[str, Any]] = []
    for key in sorted(groups, key=str):
        group = groups[key]
        result = {field: value for field, value in zip(group_fields, key)}
        result["n"] = len(group)
        result["failed_runs"] = sum(1 for row in group if row.get("run_status") == "FAILED")
        metrics = sorted({name for row in group for name, value in row.items() if name not in group_fields and type(value) in (int, float)})
        for metric in metrics:
            values: list[float] = []
            for row in group:
                value = row.get(metric)
                if type(value) in (int, float):
                    converted = float(value)
                    if not math.isfinite(converted):
                        raise ValueError(f"non-finite metric {metric}")
                    values.append(converted)
            if not values:
                continue
            mean = sum(values) / len(values)
            variance = sum((value - mean) ** 2 for value in values) / (len(values) - 1) if len(values) > 1 else 0.0
            stdev = math.sqrt(variance)
            half_width = _t_critical_95(len(values)) * stdev / math.sqrt(len(values)) if len(values) > 1 else 0.0
            result.update({
                f"{metric}_n": len(values), f"{metric}_mean": mean,
                f"{metric}_median": median(values), f"{metric}_stdev": stdev,
                f"{metric}_min": min(values), f"{metric}_max": max(values),
                f"{metric}_ci95_low": mean - half_width,
                f"{metric}_ci95_high": mean + half_width,
            })
            if metric in {"mission_success", "collision", "safety_violation"}:
                result[f"{metric}_rate"] = mean
        output.append(result)
    return output
