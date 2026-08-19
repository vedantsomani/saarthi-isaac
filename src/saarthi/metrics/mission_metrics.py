"""Online mission metrics with deterministic summary calculations."""

from __future__ import annotations

import math


class MissionMetrics:
    def __init__(self, total_waypoints: int) -> None:
        self.total_waypoints = total_waypoints
        self.errors: list[float] = []
        self.collision_count = 0
        self.reached_waypoints = 0
        self.transition_count = 0
        self.simulation_steps = 0

    def record_error(self, error: float) -> None:
        if math.isfinite(error):
            self.errors.append(float(error))
        self.simulation_steps += 1

    @property
    def rmse(self) -> float:
        return math.sqrt(sum(error * error for error in self.errors) / len(self.errors)) if self.errors else 0.0

    @property
    def average_error(self) -> float:
        return sum(self.errors) / len(self.errors) if self.errors else 0.0

    @property
    def maximum_error(self) -> float:
        return max(self.errors, default=0.0)

    @property
    def waypoint_success_rate(self) -> float:
        return self.reached_waypoints / self.total_waypoints if self.total_waypoints else 1.0

    def summary(self, success: bool, mission_time: float, wall_time: float) -> dict[str, float | int | bool]:
        return {
            "mission_success": bool(success),
            "total_mission_time_s": float(mission_time),
            "wall_time_s": float(wall_time),
            "collision_count": self.collision_count,
            "waypoint_success_rate": self.waypoint_success_rate,
            "trajectory_rmse_m": self.rmse,
            "maximum_position_error_m": self.maximum_error,
            "average_position_error_m": self.average_error,
            "fsm_transitions": self.transition_count,
            "simulation_steps": self.simulation_steps,
            "simulation_fps": self.simulation_steps / wall_time if wall_time > 0 else 0.0,
            "real_time_factor": mission_time / wall_time if wall_time > 0 else 0.0,
        }

