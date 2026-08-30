"""Thin adapter over the official Isaac Lab Crazyflie articulation."""

from __future__ import annotations

from dataclasses import dataclass
import math

import torch

from saarthi.control.controller import ControlCommand


Vector3 = tuple[float, float, float]
Quaternion = tuple[float, float, float, float]


@dataclass(frozen=True)
class VehicleState:
    position: Vector3
    velocity: Vector3
    quaternion: Quaternion
    angular_velocity_body: Vector3
    attitude: Vector3


def quaternion_to_euler(q: Quaternion) -> Vector3:
    w, x, y, z = q
    sinr_cosp = 2.0 * (w * x + y * z)
    cosr_cosp = 1.0 - 2.0 * (x * x + y * y)
    roll = math.atan2(sinr_cosp, cosr_cosp)
    sinp = 2.0 * (w * y - z * x)
    pitch = math.copysign(math.pi / 2.0, sinp) if abs(sinp) >= 1.0 else math.asin(sinp)
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    return roll, pitch, math.atan2(siny_cosp, cosy_cosp)


class CrazyflieVehicle:
    def __init__(self, articulation: object, device: str) -> None:
        self.robot = articulation
        self.device = device
        self.body_ids = None
        self.mass = 0.0

    def initialize(self) -> None:
        self.body_ids = self.robot.find_bodies("body")[0]
        self.mass = float(self.robot.data.body_mass.torch[0].sum().item())
        if self.mass <= 0.0:
            raise RuntimeError("Crazyflie mass was not initialized")

    def read_state(self) -> VehicleState:
        position = tuple(float(v) for v in self.robot.data.root_pos_w.torch[0].detach().cpu().tolist())
        velocity = tuple(float(v) for v in self.robot.data.root_lin_vel_w.torch[0].detach().cpu().tolist())
        # Isaac Lab 3.0 ProxyArray semantics expose root_quat_w as XYZW. Keep the
        # controller boundary explicitly WXYZ so its math stays unambiguous.
        quaternion_xyzw = tuple(float(v) for v in self.robot.data.root_quat_w.torch[0].detach().cpu().tolist())
        quaternion = (quaternion_xyzw[3], quaternion_xyzw[0], quaternion_xyzw[1], quaternion_xyzw[2])
        angular = tuple(float(v) for v in self.robot.data.root_ang_vel_b.torch[0].detach().cpu().tolist())
        return VehicleState(position, velocity, quaternion, angular, quaternion_to_euler(quaternion))

    @staticmethod
    def world_force_to_body(force_enu_n: Vector3, quaternion_wxyz: Quaternion) -> Vector3:
        """Rotate a world-frame external force into the articulation body frame."""

        if len(force_enu_n) != 3 or len(quaternion_wxyz) != 4:
            raise ValueError("force/quaternion dimensions are invalid")
        if any(not math.isfinite(float(value)) for value in force_enu_n + quaternion_wxyz):
            raise ValueError("force/quaternion values must be finite")
        w, x, y, z = quaternion_wxyz
        scale = math.sqrt(w * w + x * x + y * y + z * z)
        if scale <= 1e-12:
            raise ValueError("quaternion must be non-zero")
        w, x, y, z = w / scale, x / scale, y / scale, z / scale
        rotation = (
            (1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)),
            (2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)),
            (2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)),
        )
        return tuple(
            sum(rotation[row][column] * force_enu_n[row] for row in range(3))
            for column in range(3)
        )  # type: ignore[return-value]

    def apply_command(
        self,
        command: ControlCommand,
        *,
        external_force_enu_n: Vector3 = (0.0, 0.0, 0.0),
        quaternion_wxyz: Quaternion | None = None,
    ) -> None:
        """Apply controller thrust/moment plus an optional physical ENU force."""

        if external_force_enu_n != (0.0, 0.0, 0.0):
            if quaternion_wxyz is None:
                raise ValueError("world external force requires the measured body attitude")
            external_body_n = self.world_force_to_body(external_force_enu_n, quaternion_wxyz)
        else:
            external_body_n = (0.0, 0.0, 0.0)
        forces = torch.zeros((1, 1, 3), dtype=torch.float32, device=self.device)
        moments = torch.zeros_like(forces)
        forces[0, 0, :] = torch.tensor(external_body_n, dtype=torch.float32, device=self.device)
        forces[0, 0, 2] += command.thrust
        moments[0, 0, :] = torch.tensor(command.moment, dtype=torch.float32, device=self.device)
        self.robot.permanent_wrench_composer.set_forces_and_torques_index(
            forces=forces,
            torques=moments,
            body_ids=self.body_ids,
            is_global=False,
        )
        self.robot.write_data_to_sim()

    def apply_body_wrench(self, thrust: float, moment: Vector3 = (0.0, 0.0, 0.0)) -> None:
        command = ControlCommand(thrust, moment, (thrust / 4,) * 4, 0.0)
        self.apply_command(command)

    def update(self, dt: float) -> None:
        self.robot.update(dt)
