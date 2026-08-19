"""Waypoint mission progression independent of the simulator runtime."""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Iterable


Vector3 = tuple[float, float, float]


@dataclass(frozen=True)
class Waypoint:
    name: str
    position: Vector3
    tolerance: float = 0.25

    def distance(self, position: Vector3) -> float:
        return math.dist(self.position, position)


class MissionManager:
    def __init__(self, waypoints: Iterable[Waypoint], home_hover: Vector3, land: Vector3) -> None:
        self.waypoints = tuple(waypoints)
        if not self.waypoints:
            raise ValueError("At least one navigation waypoint is required")
        self.home_hover = tuple(float(v) for v in home_hover)
        self.land = tuple(float(v) for v in land)
        self.index = 0
        self.reached: list[str] = []

    @property
    def current(self) -> Waypoint | None:
        return None if self.complete else self.waypoints[self.index]

    @property
    def current_target(self) -> Vector3:
        waypoint = self.current
        if waypoint is None:
            return self.home_hover
        return waypoint.position

    @property
    def complete(self) -> bool:
        return self.index >= len(self.waypoints)

    @property
    def success_rate(self) -> float:
        return len(self.reached) / len(self.waypoints)

    def update(self, position: Vector3) -> str | None:
        waypoint = self.current
        if waypoint is None or waypoint.distance(position) > waypoint.tolerance:
            return None
        self.reached.append(waypoint.name)
        self.index += 1
        return waypoint.name

    def reset(self) -> None:
        self.index = 0
        self.reached.clear()

