"""Simulator-free pieces of the factory patrol: manual envelope and key mapping."""

from __future__ import annotations

from dataclasses import dataclass
from enum import Enum
import math
from typing import Iterable

from saarthi.sensors.obstacle_detector import Obstacle


Vector3 = tuple[float, float, float]

MANUAL_SPEED_MPS = 0.6
MANUAL_CLIMB_MPS = 0.35

# Held-key velocities (ENU). Same directions as the shared KEY_COMMANDS table.
HELD_KEY_VELOCITY: dict[str, Vector3] = {
    "W": (MANUAL_SPEED_MPS, 0.0, 0.0),
    "S": (-MANUAL_SPEED_MPS, 0.0, 0.0),
    "A": (0.0, MANUAL_SPEED_MPS, 0.0),
    "D": (0.0, -MANUAL_SPEED_MPS, 0.0),
    "X": (0.0, 0.0, MANUAL_CLIMB_MPS),
    "Z": (0.0, 0.0, -MANUAL_CLIMB_MPS),
}


def normalize_key(name: str) -> str:
    """Map carb key names (``KEY_1``, ``NUMPAD_2``, ``SPACE``) to the shared table."""
    key = str(name).upper()
    for prefix in ("KEYBOARDINPUT.", "KEY_", "NUMPAD_"):
        if key.startswith(prefix):
            key = key[len(prefix):]
    return key


def held_velocity(keys: Iterable[str]) -> Vector3:
    total = [0.0, 0.0, 0.0]
    for key in keys:
        for axis, component in enumerate(HELD_KEY_VELOCITY.get(key, (0.0, 0.0, 0.0))):
            total[axis] += component
    horizontal = math.hypot(total[0], total[1])
    if horizontal > MANUAL_SPEED_MPS:
        total[0] *= MANUAL_SPEED_MPS / horizontal
        total[1] *= MANUAL_SPEED_MPS / horizontal
    total[2] = max(-MANUAL_CLIMB_MPS, min(MANUAL_CLIMB_MPS, total[2]))
    return (total[0], total[1], total[2])


class EnvelopeDecision(str, Enum):
    PASS = "PASS"
    CLAMP_GEOFENCE = "CLAMP_GEOFENCE"
    CLAMP_OBSTACLE = "CLAMP_OBSTACLE"


@dataclass(frozen=True, slots=True)
class ManualEnvelope:
    """Box geofence plus obstacle keep-out cylinders for operator setpoints.

    The operator moves a position setpoint; the controller still flies the
    vehicle physically. A proposed setpoint that leaves the box or enters an
    obstacle keep-out is clamped (box) or pushed radially out (obstacle).
    """

    minimum: Vector3
    maximum: Vector3
    obstacles: tuple[Obstacle, ...]
    keep_out_margin_m: float = 0.30

    def __post_init__(self) -> None:
        if any(low >= high for low, high in zip(self.minimum, self.maximum)):
            raise ValueError("envelope minimum must be below maximum on every axis")
        if self.keep_out_margin_m < 0.0:
            raise ValueError("keep-out margin must be non-negative")

    def contains(self, point: Vector3) -> bool:
        return all(low <= value <= high for low, value, high in zip(self.minimum, point, self.maximum))

    def constrain(self, proposed: Vector3) -> tuple[Vector3, EnvelopeDecision]:
        point = [min(max(value, low), high) for low, value, high in zip(self.minimum, proposed, self.maximum)]
        decision = EnvelopeDecision.PASS if tuple(point) == tuple(proposed) else EnvelopeDecision.CLAMP_GEOFENCE
        for obstacle in self.obstacles:
            if point[2] > obstacle.height + self.keep_out_margin_m:
                continue
            radius = obstacle.radius + self.keep_out_margin_m
            dx, dy = point[0] - obstacle.center[0], point[1] - obstacle.center[1]
            distance = math.hypot(dx, dy)
            if distance >= radius:
                continue
            if distance < 1e-9:
                dx, dy, distance = 1.0, 0.0, 1.0
            point[0] = obstacle.center[0] + dx / distance * radius
            point[1] = obstacle.center[1] + dy / distance * radius
            decision = EnvelopeDecision.CLAMP_OBSTACLE
        return (point[0], point[1], point[2]), decision

    def advance(self, current: Vector3, velocity: Vector3, dt: float) -> tuple[Vector3, EnvelopeDecision]:
        proposed = tuple(current[axis] + velocity[axis] * dt for axis in range(3))
        return self.constrain(proposed)  # type: ignore[arg-type]
