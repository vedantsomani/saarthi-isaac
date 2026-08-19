"""Geometric forward-corridor proximity detector used by v0.1."""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Iterable


Vector3 = tuple[float, float, float]


@dataclass(frozen=True)
class Obstacle:
    name: str
    center: Vector3
    radius: float
    height: float


class ObstacleDetector:
    def __init__(self, obstacles: Iterable[Obstacle], safety_distance: float, corridor_radius: float = 0.25) -> None:
        self.obstacles = tuple(obstacles)
        self.safety_distance = safety_distance
        self.corridor_radius = corridor_radius

    def nearest_distance(self, position: Vector3) -> tuple[float, Obstacle | None]:
        nearest = math.inf
        nearest_obstacle = None
        for obstacle in self.obstacles:
            if not (0.0 <= position[2] <= obstacle.height):
                continue
            distance = math.hypot(position[0] - obstacle.center[0], position[1] - obstacle.center[1]) - obstacle.radius
            if distance < nearest:
                nearest, nearest_obstacle = distance, obstacle
        return nearest, nearest_obstacle

    def forward_detection(self, position: Vector3, target: Vector3) -> tuple[float, Obstacle | None]:
        dx, dy = target[0] - position[0], target[1] - position[1]
        length = math.hypot(dx, dy)
        if length < 1e-9:
            return self.nearest_distance(position)
        ux, uy = dx / length, dy / length
        best = math.inf
        detected = None
        for obstacle in self.obstacles:
            if not (0.0 <= position[2] <= obstacle.height):
                continue
            ox, oy = obstacle.center[0] - position[0], obstacle.center[1] - position[1]
            forward = ox * ux + oy * uy
            lateral = abs(ox * uy - oy * ux)
            if 0.0 <= forward <= length and lateral <= obstacle.radius + self.corridor_radius:
                surface_distance = max(0.0, forward - obstacle.radius)
                if surface_distance < best:
                    best, detected = surface_distance, obstacle
        return best, detected

    def should_avoid(self, position: Vector3, target: Vector3) -> tuple[bool, float, Obstacle | None]:
        distance, obstacle = self.forward_detection(position, target)
        return obstacle is not None and distance <= self.safety_distance, distance, obstacle

    def avoidance_waypoint(self, position: Vector3, target: Vector3, obstacle: Obstacle) -> Vector3:
        dx, dy = target[0] - position[0], target[1] - position[1]
        length = max(math.hypot(dx, dy), 1e-9)
        ux, uy = dx / length, dy / length
        clearance = obstacle.radius + self.safety_distance + self.corridor_radius
        # Positive left-hand detour is deterministic and keeps the classroom trajectory repeatable.
        return (obstacle.center[0] - uy * clearance, obstacle.center[1] + ux * clearance, target[2])

