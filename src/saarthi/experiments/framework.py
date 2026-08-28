"""Kit-free experiment manifests, scenario registry, and honest aggregation."""
from __future__ import annotations

from dataclasses import asdict, dataclass
import hashlib
import json
import math
from typing import Any, Iterable, Mapping


@dataclass(frozen=True, slots=True)
class Scenario:
    scenario_id: str
    name: str
    gnss_denial: bool
    flow_degradation: bool
    wind_scale: float
    obstacle: bool


def scenario_registry() -> tuple[Scenario, ...]:
    """Return the fixed S0-S16 registry; ordering is part of the manifest."""
    values = []
    for index in range(17):
        values.append(Scenario(
            scenario_id=f"S{index}", name=("nominal" if index == 0 else f"factorial_{index}"),
            gnss_denial=index >= 2, flow_degradation=index in {3, 6, 9, 12, 15},
            wind_scale=0.0 if index == 0 else min(1.0, ((index + 1) % 4) / 3.0),
            obstacle=index not in {0, 1},
        ))
    return tuple(values)


def build_manifest(*, seed: int, algorithms: Iterable[str], scenarios: Iterable[Scenario], checkpoint_hash: str | None = None) -> dict[str, Any]:
    algorithms_tuple = tuple(algorithms)
    scenarios_tuple = tuple(scenarios)
    if type(seed) is not int or seed < 0:
        raise ValueError("seed must be a non-negative integer")
    if not algorithms_tuple or any(type(value) is not str or not value.strip() for value in algorithms_tuple):
        raise ValueError("algorithms must be non-empty names")
    if not scenarios_tuple or len({value.scenario_id for value in scenarios_tuple}) != len(scenarios_tuple):
        raise ValueError("scenarios must have unique IDs")
    payload: dict[str, Any] = {"schema_version": 1, "seed": seed, "algorithms": list(algorithms_tuple), "scenarios": [asdict(value) for value in scenarios_tuple], "checkpoint_hash": checkpoint_hash}
    encoded = json.dumps(payload, sort_keys=True, separators=(",", ":"), allow_nan=False).encode()
    payload["manifest_sha256"] = hashlib.sha256(encoded).hexdigest()
    return payload


def aggregate_results(rows: Iterable[Mapping[str, Any]], *, group_fields: tuple[str, ...] = ("algorithm", "scenario")) -> list[dict[str, Any]]:
    """Aggregate only finite numeric metrics, retaining sample counts and stdev."""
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
        metrics = sorted({name for row in group for name, value in row.items() if name not in group_fields and isinstance(value, (int, float)) and not isinstance(value, bool)})
        for metric in metrics:
            values = [float(row[metric]) for row in group if isinstance(row.get(metric), (int, float)) and not isinstance(row.get(metric), bool) and math.isfinite(float(row[metric]))]
            if not values:
                continue
            mean = sum(values) / len(values)
            variance = sum((value - mean) ** 2 for value in values) / (len(values) - 1) if len(values) > 1 else 0.0
            result[f"{metric}_mean"] = mean
            result[f"{metric}_stdev"] = math.sqrt(variance)
            result[f"{metric}_n"] = len(values)
        output.append(result)
    return output
