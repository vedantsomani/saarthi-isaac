"""Truth-free accounting for classical planner decisions."""

from __future__ import annotations

from dataclasses import dataclass
import math

from saarthi.shield import FlightMode

from .models import ClassicalDecision


@dataclass(frozen=True, slots=True)
class ClassicalMetrics:
    decision_count: int
    auto_count: int
    hold_count: int
    failsafe_count: int
    obstacle_avoidance_count: int
    cumulative_selected_cost: float

    @classmethod
    def from_decisions(cls, decisions: tuple[ClassicalDecision, ...]) -> "ClassicalMetrics":
        if type(decisions) is not tuple or any(type(item) is not ClassicalDecision for item in decisions):
            raise ValueError("decisions must be a tuple of ClassicalDecision values")
        selected = tuple(item.selected_candidate for item in decisions)
        obstacle_avoidance_count = 0
        for decision, candidate in zip(decisions, selected, strict=True):
            if candidate is None or candidate.heading_offset_rad == 0.0:
                continue
            direct = tuple(
                item for item in decision.candidates if item.heading_offset_rad == 0.0
            )
            if direct and all(
                item.blocked or item.cost.collision_risk > candidate.cost.collision_risk
                for item in direct
            ):
                obstacle_avoidance_count += 1
        selected_costs = tuple(
            candidate.cost.total for candidate in selected if candidate is not None
        )
        try:
            cumulative_cost = math.fsum(selected_costs)
        except OverflowError as exc:
            raise ValueError("cumulative selected cost is not representable") from exc
        return cls(
            decision_count=len(decisions),
            auto_count=sum(item.intent.mode_intent is FlightMode.AUTO for item in decisions),
            hold_count=sum(item.intent.mode_intent is FlightMode.HOLD for item in decisions),
            failsafe_count=sum(item.intent.mode_intent is FlightMode.FAILSAFE for item in decisions),
            obstacle_avoidance_count=obstacle_avoidance_count,
            cumulative_selected_cost=cumulative_cost,
        )

    def __post_init__(self) -> None:
        counts = (
            self.decision_count,
            self.auto_count,
            self.hold_count,
            self.failsafe_count,
            self.obstacle_avoidance_count,
        )
        if any(type(value) is not int or value < 0 for value in counts):
            raise ValueError("metric counts must be non-negative integers")
        if self.auto_count + self.hold_count + self.failsafe_count != self.decision_count:
            raise ValueError("mode counts must equal decision_count")
        if self.obstacle_avoidance_count > self.auto_count:
            raise ValueError("avoidance count cannot exceed AUTO count")
        if (
            type(self.cumulative_selected_cost) not in (int, float)
            or type(self.cumulative_selected_cost) is bool
            or not math.isfinite(self.cumulative_selected_cost)
            or self.cumulative_selected_cost < 0.0
        ):
            raise ValueError("cumulative_selected_cost must be finite and non-negative")
