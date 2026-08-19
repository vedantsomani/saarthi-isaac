"""Simple deterministic flight-envelope checks."""

from __future__ import annotations

import math


class SafetyMonitor:
    def __init__(
        self,
        max_horizontal_distance: float,
        max_altitude: float,
        max_speed: float,
        max_tilt_radians: float,
    ) -> None:
        self.max_horizontal_distance = max_horizontal_distance
        self.max_altitude = max_altitude
        self.max_speed = max_speed
        self.max_tilt_radians = max_tilt_radians

    def violation(
        self,
        position: tuple[float, float, float],
        velocity: tuple[float, float, float],
        attitude: tuple[float, float, float],
    ) -> str | None:
        if not all(math.isfinite(v) for v in (*position, *velocity, *attitude)):
            return "non_finite_state"
        if math.hypot(position[0], position[1]) > self.max_horizontal_distance:
            return "horizontal_geofence"
        if position[2] > self.max_altitude or position[2] < -0.25:
            return "altitude_geofence"
        if math.sqrt(sum(v * v for v in velocity)) > self.max_speed:
            return "overspeed"
        if max(abs(attitude[0]), abs(attitude[1])) > self.max_tilt_radians:
            return "excessive_tilt"
        return None

