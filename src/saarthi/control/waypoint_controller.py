"""Stateful helpers around waypoint stability criteria."""

from __future__ import annotations

import math


class StabilityGate:
    def __init__(self, required_time: float, position_tolerance: float, speed_tolerance: float) -> None:
        self.required_time = required_time
        self.position_tolerance = position_tolerance
        self.speed_tolerance = speed_tolerance
        self.accumulated_time = 0.0

    def update(
        self,
        dt: float,
        position: tuple[float, float, float],
        target: tuple[float, float, float],
        velocity: tuple[float, float, float],
    ) -> bool:
        stable = math.dist(position, target) <= self.position_tolerance and math.sqrt(
            sum(v * v for v in velocity)
        ) <= self.speed_tolerance
        self.accumulated_time = self.accumulated_time + dt if stable else 0.0
        return self.accumulated_time >= self.required_time

    def reset(self) -> None:
        self.accumulated_time = 0.0

