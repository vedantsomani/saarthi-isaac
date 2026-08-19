"""Deterministic shield-decision telemetry, CSV logging, and metrics."""

from __future__ import annotations

import csv
from dataclasses import dataclass, field
import json
from pathlib import Path
from typing import Any, TextIO

from .models import NavigationIntent, SafetyProperty, ShieldDecision


@dataclass(frozen=True, slots=True)
class InterventionRecord:
    timestamp_s: float
    dt_s: float
    policy_source: str
    automaton_state: str
    belief_values: dict[str, Any]
    monitor_memory: dict[str, float | int]
    shield_config: dict[str, Any]
    active_properties: tuple[SafetyProperty, ...]
    candidate_action: NavigationIntent
    executed_action: NavigationIntent
    decision: ShieldDecision
    reason: str
    lookahead_depth: int
    predicted_violation_step: int | None
    residual_properties: tuple[SafetyProperty, ...]
    computation_time_us: float

    def to_dict(self) -> dict[str, Any]:
        return {
            "timestamp_s": self.timestamp_s,
            "dt_s": self.dt_s,
            "policy_source": self.policy_source,
            "automaton_state": self.automaton_state,
            "belief_values": self.belief_values,
            "monitor_memory": self.monitor_memory,
            "shield_config": self.shield_config,
            "active_properties": [value.value for value in self.active_properties],
            "candidate_action": self.candidate_action.to_dict(),
            "executed_action": self.executed_action.to_dict(),
            "decision": self.decision.value,
            "reason": self.reason,
            "lookahead_depth": self.lookahead_depth,
            "predicted_violation_step": self.predicted_violation_step,
            "residual_properties": [value.value for value in self.residual_properties],
            "computation_time_us": self.computation_time_us,
        }


class InterventionLogger:
    """Write one CSV row for every non-PASS shield decision."""

    FIELDS = (
        "timestamp_s",
        "dt_s",
        "policy_source",
        "automaton_state",
        "belief_values",
        "monitor_memory",
        "shield_config",
        "property",
        "candidate_action",
        "executed_action",
        "decision",
        "reason",
        "lookahead_depth",
        "predicted_violation",
        "computation_time_us",
    )

    def __init__(self, path: str | Path) -> None:
        self.path = Path(path)
        self.path.parent.mkdir(parents=True, exist_ok=True)
        self._stream: TextIO = self.path.open("w", newline="", encoding="utf-8")
        self._writer = csv.DictWriter(self._stream, fieldnames=self.FIELDS)
        self._writer.writeheader()

    def log(self, record: InterventionRecord) -> None:
        if record.decision is ShieldDecision.PASS:
            return
        self._writer.writerow(
            {
                "timestamp_s": record.timestamp_s,
                "dt_s": record.dt_s,
                "policy_source": record.policy_source,
                "automaton_state": record.automaton_state,
                "belief_values": json.dumps(
                    record.belief_values, sort_keys=True, separators=(",", ":")
                ),
                "monitor_memory": json.dumps(
                    record.monitor_memory, sort_keys=True, separators=(",", ":")
                ),
                "shield_config": json.dumps(
                    record.shield_config, sort_keys=True, separators=(",", ":")
                ),
                "property": "|".join(value.value for value in record.active_properties),
                "candidate_action": json.dumps(
                    record.candidate_action.to_dict(), sort_keys=True, separators=(",", ":")
                ),
                "executed_action": json.dumps(
                    record.executed_action.to_dict(), sort_keys=True, separators=(",", ":")
                ),
                "decision": record.decision.value,
                "reason": record.reason,
                "lookahead_depth": record.lookahead_depth,
                "predicted_violation": json.dumps(
                    {
                        "step": record.predicted_violation_step,
                        "residual_properties": [
                            value.value for value in record.residual_properties
                        ],
                    },
                    sort_keys=True,
                    separators=(",", ":"),
                ),
                "computation_time_us": record.computation_time_us,
            }
        )
        self._stream.flush()

    def close(self) -> None:
        self._stream.flush()
        self._stream.close()

    def __enter__(self) -> "InterventionLogger":
        return self

    def __exit__(self, *_: object) -> None:
        self.close()


@dataclass(slots=True)
class ShieldMetrics:
    evaluations: int = 0
    passes: int = 0
    modifications: int = 0
    overrides: int = 0
    failsafes: int = 0
    candidate_violation_count: int = 0
    residual_violation_count: int = 0
    avoidable_interventions: int = 0
    latency_us: list[float] = field(default_factory=list)
    efficiency_penalties: list[float] = field(default_factory=list)

    def record(self, decision: InterventionRecord) -> None:
        self.evaluations += 1
        if decision.decision is ShieldDecision.PASS:
            self.passes += 1
        elif decision.decision is ShieldDecision.MODIFY:
            self.modifications += 1
        elif decision.decision is ShieldDecision.OVERRIDE:
            self.overrides += 1
        else:
            self.failsafes += 1
        self.candidate_violation_count += len(decision.active_properties)
        self.residual_violation_count += len(decision.residual_properties)
        self.latency_us.append(decision.computation_time_us)
        proposed = decision.candidate_action.speed_mps
        executed = decision.executed_action.speed_mps
        penalty = max(0.0, proposed - executed) / proposed if proposed > 1e-12 else 0.0
        self.efficiency_penalties.append(penalty)

    def summary(self) -> dict[str, float | int]:
        interventions = self.modifications + self.overrides + self.failsafes
        return {
            "evaluations": self.evaluations,
            "passes": self.passes,
            "modifications": self.modifications,
            "overrides": self.overrides,
            "failsafes": self.failsafes,
            "interventions": interventions,
            "intervention_rate": (
                interventions / self.evaluations if self.evaluations else 0.0
            ),
            "candidate_violation_count": self.candidate_violation_count,
            "residual_violation_count": self.residual_violation_count,
            "mean_latency_us": (
                sum(self.latency_us) / len(self.latency_us)
                if self.latency_us
                else 0.0
            ),
            "max_latency_us": max(self.latency_us, default=0.0),
            "mean_efficiency_penalty_ratio": (
                sum(self.efficiency_penalties) / len(self.efficiency_penalties)
                if self.efficiency_penalties
                else 0.0
            ),
            "avoidable_interventions": self.avoidable_interventions,
        }
