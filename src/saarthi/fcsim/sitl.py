"""Lockstep SITL: QuadPlant <-> real C flight core, one SENSOR/ACTUATOR exchange per step."""

from __future__ import annotations

from dataclasses import dataclass, field
import math
from typing import Callable

from .airframe import Airframe
from .firmware import InProcessFirmware
from .plant import QuadPlant, q_to_euler
from .wire import ActuatorFrame, CommandFrame

COMMAND_PERIOD_S = 0.02  # companion/RC link at 50 Hz
Controller = Callable[[float, "Sitl"], CommandFrame | None]


def enu_to_ned(v):
    return (v[1], v[0], -v[2])


def ned_to_enu(v):
    return (v[1], v[0], -v[2])


@dataclass
class Sample:
    t: float
    pos: tuple
    vel: tuple
    euler: tuple
    est_pos: tuple
    motors: tuple
    armed: bool
    mode: str
    status: int
    setpoint: tuple | None


@dataclass
class Sitl:
    airframe: Airframe
    firmware: object
    plant: QuadPlant
    link_up: bool = True
    last: ActuatorFrame | None = None
    last_command: CommandFrame | None = None
    history: list[Sample] = field(default_factory=list)
    record_every: int = 10

    @classmethod
    def create(cls, airframe: Airframe | None = None, *, seed: int = 0, dt: float = 0.001,
               firmware=None, params: dict[str, float] | None = None) -> "Sitl":
        airframe = airframe or Airframe.load()
        merged = {**airframe.firmware_parameters(), **(params or {})}
        firmware = firmware or InProcessFirmware(params=merged)
        return cls(airframe, firmware, QuadPlant(airframe, seed=seed, dt=dt))

    @property
    def time(self) -> float:
        return self.plant.time

    def step(self, command: CommandFrame | None) -> ActuatorFrame:
        sensor = self.plant.sensor_frame()
        if command is not None:
            command.time_us = sensor.time_us
            self.last_command = command
        actuator = self.firmware.step(sensor, command if self.link_up else None)
        self.plant.step(actuator.motor, actuator.armed)
        self.last = actuator
        if self.plant.step_index % self.record_every == 0:
            s = self.plant.state
            self.history.append(Sample(
                self.plant.time, s.pos, s.vel, q_to_euler(s.q), actuator.pos_ned, actuator.motor,
                actuator.armed, actuator.mode_name, actuator.status,
                self.last_command.sp_pos_ned if self.last_command is not None else None,
            ))
        return actuator

    def run(self, duration_s: float, controller: Controller, stop: Callable[["Sitl"], bool] | None = None) -> None:
        every = max(1, round(COMMAND_PERIOD_S / self.plant.dt))
        end = self.time + duration_s
        while self.time < end - 1e-9:
            command = controller(self.time, self) if self.plant.step_index % every == 0 else None
            self.step(command)
            if stop is not None and stop(self):
                return

    # convenience -------------------------------------------------------------
    def offboard(self, north: float, east: float, down: float, *, arm: int = 0, yaw: float = 0.0) -> CommandFrame:
        return CommandFrame(0, arm=arm, mode=3, sp_pos_ned=(north, east, down), sp_yaw=yaw)

    def position_error(self, target_ned) -> float:
        return math.dist(self.plant.state.pos, target_ned)

    def close(self) -> None:
        close = getattr(self.firmware, "close", None)
        if close:
            close()
