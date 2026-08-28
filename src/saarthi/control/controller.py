"""Compact geometric position/attitude controller for the Crazyflie body wrench."""

from __future__ import annotations

from dataclasses import dataclass
import math


Vector3 = tuple[float, float, float]
Quaternion = tuple[float, float, float, float]  # w, x, y, z


def _cross(a: Vector3, b: Vector3) -> Vector3:
    return (a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0])


def _norm(v: Vector3) -> float:
    return math.sqrt(sum(x * x for x in v))


def _normalize(v: Vector3) -> Vector3:
    magnitude = _norm(v)
    if magnitude < 1e-9:
        return (0.0, 0.0, 1.0)
    return tuple(x / magnitude for x in v)  # type: ignore[return-value]


def _quat_matrix(q: Quaternion) -> tuple[Vector3, Vector3, Vector3]:
    w, x, y, z = q
    scale = math.sqrt(w * w + x * x + y * y + z * z)
    if scale < 1e-9:
        return ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0))
    w, x, y, z = w / scale, x / scale, y / scale, z / scale
    return (
        (1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)),
        (2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)),
        (2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)),
    )


@dataclass(frozen=True)
class ControlCommand:
    thrust: float
    moment: Vector3
    motors: tuple[float, float, float, float]
    position_error: float


class GeometricPositionController:
    """SE(3)-style controller producing the body thrust and moment used by Isaac Lab's stock task."""

    def __init__(
        self,
        position_kp: Vector3,
        velocity_kd: Vector3,
        attitude_kp: Vector3,
        angular_kd: Vector3,
        max_horizontal_accel: float,
        max_thrust_ratio: float,
        max_moment: Vector3,
        gravity: float = 9.81,
    ) -> None:
        self.position_kp = position_kp
        self.velocity_kd = velocity_kd
        self.attitude_kp = attitude_kp
        self.angular_kd = angular_kd
        self.max_horizontal_accel = max_horizontal_accel
        self.max_thrust_ratio = max_thrust_ratio
        self.max_moment = max_moment
        self.gravity = gravity

    def compute(
        self,
        position: Vector3,
        velocity: Vector3,
        quaternion: Quaternion,
        angular_velocity_body: Vector3,
        target: Vector3,
        mass: float,
        target_yaw_rad: float = 0.0,
    ) -> ControlCommand:
        error = tuple(target[i] - position[i] for i in range(3))
        acceleration = [
            self.position_kp[i] * error[i] - self.velocity_kd[i] * velocity[i] for i in range(3)
        ]
        horizontal = math.hypot(acceleration[0], acceleration[1])
        if horizontal > self.max_horizontal_accel:
            scale = self.max_horizontal_accel / horizontal
            acceleration[0] *= scale
            acceleration[1] *= scale
        desired_force = (acceleration[0], acceleration[1], acceleration[2] + self.gravity)
        desired_b3 = _normalize(desired_force)

        if not math.isfinite(target_yaw_rad):
            raise ValueError("target_yaw_rad must be finite")
        desired_heading = (math.cos(target_yaw_rad), math.sin(target_yaw_rad), 0.0)
        desired_b2 = _normalize(_cross(desired_b3, desired_heading))
        if _norm(desired_b2) < 1e-6:
            desired_b2 = (0.0, 1.0, 0.0)
        desired_b1 = _cross(desired_b2, desired_b3)
        desired_rotation = tuple(zip(desired_b1, desired_b2, desired_b3))
        rotation = _quat_matrix(quaternion)

        # vee(0.5 * (Rd^T R - R^T Rd)) without a matrix dependency.
        rdt_r = [[sum(desired_rotation[k][i] * rotation[k][j] for k in range(3)) for j in range(3)] for i in range(3)]
        attitude_error = (
            0.5 * (rdt_r[2][1] - rdt_r[1][2]),
            0.5 * (rdt_r[0][2] - rdt_r[2][0]),
            0.5 * (rdt_r[1][0] - rdt_r[0][1]),
        )
        moment = tuple(
            max(
                -self.max_moment[i],
                min(self.max_moment[i], -self.attitude_kp[i] * attitude_error[i] - self.angular_kd[i] * angular_velocity_body[i]),
            )
            for i in range(3)
        )

        current_b3 = (rotation[0][2], rotation[1][2], rotation[2][2])
        thrust = mass * sum(desired_force[i] * current_b3[i] for i in range(3))
        thrust = max(0.0, min(thrust, self.max_thrust_ratio * mass * self.gravity))
        motors = self._mix_motors(thrust, moment)
        return ControlCommand(thrust, moment, motors, math.dist(position, target))

    @staticmethod
    def _mix_motors(thrust: float, moment: Vector3) -> tuple[float, float, float, float]:
        # Telemetry-only X-configuration mix. PhysX receives the equivalent aggregate wrench.
        roll, pitch, yaw = moment
        arm_gain = 2.0
        yaw_gain = 1.0
        values = (
            thrust / 4 - arm_gain * roll + arm_gain * pitch + yaw_gain * yaw,
            thrust / 4 - arm_gain * roll - arm_gain * pitch - yaw_gain * yaw,
            thrust / 4 + arm_gain * roll - arm_gain * pitch + yaw_gain * yaw,
            thrust / 4 + arm_gain * roll + arm_gain * pitch - yaw_gain * yaw,
        )
        return tuple(max(0.0, value) for value in values)  # type: ignore[return-value]
