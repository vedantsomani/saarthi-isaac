"""Pegasus Simulator control backend for the Saarthi flight core (SITL or HIL).

Pegasus calls, every physics step: update_sensor(...) for each sensor that fired,
update_state(state), input_reference() (rotor speeds applied this step) and
update(dt). This backend converts Pegasus' IMU/GPS/Barometer/Magnetometer dicts
into FCW SENSOR frames, runs the firmware in lockstep over the selected link and
returns rotor speeds from the ACTUATOR frame. No MAVLink and no PX4 involved.

Written against Pegasus v5.x (Isaac Sim 5.1) sensor keys:
  IMU:          angular_velocity (rad/s, FRD), linear_acceleration (m/s^2, FRD, specific force)
  GPS:          latitude/longitude (deg), altitude (m), velocity_north/east/down, eph, epv,
                fix_type, sattelites_visible (sic)
  Barometer:    absolute_pressure (hPa), temperature (C)
  Magnetometer: magnetic_field (gauss, FRD)
Not yet executed inside Pegasus here (installed Isaac Sim is 6.1); unit-tested with
recorded-format dicts and a stand-in base class.
"""

from __future__ import annotations

import math
from pathlib import Path
from typing import Callable

from .airframe import DEFAULT_AIRFRAME, Airframe
from .firmware import InProcessFirmware, SerialFirmware, UdpFirmware
from .wire import BARO_NEW, GPS_NEW, IMU_VALID, MAG_NEW, ActuatorFrame, CommandFrame, SensorFrame

try:  # Pegasus is only importable inside its Isaac Sim installation.
    from pegasus.simulator.logic.backends.backend import Backend, BackendConfig
except ImportError:  # pragma: no cover - exercised implicitly by unit tests
    class BackendConfig:  # type: ignore[no-redef]
        pass

    class Backend:  # type: ignore[no-redef]
        def __init__(self, config=None):
            self._vehicle = None
            self.config = config

        @property
        def vehicle(self):
            return self._vehicle

        def initialize(self, vehicle):
            self._vehicle = vehicle

COMMAND_PERIOD_S = 0.02


class SaarthiFirmwareBackendConfig(BackendConfig):
    def __init__(self, config: dict | None = None) -> None:
        config = dict(config or {})
        self.link = config.get("link", "inprocess")          # inprocess | udp | serial
        self.udp_port = int(config.get("udp_port", 14660))
        self.launch_sitl = bool(config.get("launch_sitl", True))
        self.serial_port = config.get("serial_port", "COM5")
        self.baudrate = int(config.get("baudrate", 2_000_000))
        self.airframe = Path(config.get("airframe", DEFAULT_AIRFRAME))
        self.params = dict(config.get("params", {}))
        self.companion = config.get("companion")             # callable(t, view) -> CommandFrame | None
        self.num_rotors = int(config.get("num_rotors", 4))


class _PegasusView:
    """Gives a companion the same view it has in lockstep SITL (NED truth, last actuator)."""

    def __init__(self, backend: "SaarthiFirmwareBackend") -> None:
        self._backend = backend
        self.plant = self

    @property
    def time(self) -> float:
        return self._backend.time

    @property
    def last(self) -> ActuatorFrame | None:
        return self._backend.actuator

    @property
    def state(self):
        return self

    @property
    def pos(self):
        p = self._backend.truth_position_enu
        return (p[1], p[0], -p[2])

    @property
    def vel(self):
        v = self._backend.truth_velocity_enu
        return (v[1], v[0], -v[2])

    @property
    def on_ground(self) -> bool:
        return self._backend.truth_position_enu[2] < 0.12 and math.hypot(*self._backend.truth_velocity_enu) < 0.15

    max_impact_speed = 0.0


class SaarthiFirmwareBackend(Backend):
    def __init__(self, config: SaarthiFirmwareBackendConfig | None = None) -> None:
        config = config or SaarthiFirmwareBackendConfig()
        try:
            super().__init__(config)
        except TypeError:  # older Pegasus Backend.__init__ takes no config
            super().__init__()
            self.config = config
        self.cfg = config
        self.airframe = Airframe.load(config.airframe)
        self.link = None
        self.time = 0.0
        self.actuator: ActuatorFrame | None = None
        self.truth_position_enu = (0.0, 0.0, 0.0)
        self.truth_velocity_enu = (0.0, 0.0, 0.0)
        self.view = _PegasusView(self)
        self.exchanges = 0
        self._next_command = 0.0
        self._reset_sensors()

    # Pegasus callbacks -------------------------------------------------------
    def update_sensor(self, sensor_type: str, data) -> None:
        if sensor_type == "IMU":
            self._gyro = tuple(float(v) for v in data["angular_velocity"][:3])
            self._accel = tuple(float(v) for v in data["linear_acceleration"][:3])
            self._have_imu = True
        elif sensor_type == "GPS":
            self._gps = (
                round(float(data["latitude"]) * 1e7), round(float(data["longitude"]) * 1e7), float(data["altitude"]),
                (float(data["velocity_north"]), float(data["velocity_east"]), float(data["velocity_down"])),
                float(data.get("eph", 1.0)), float(data.get("epv", 1.0)),
                int(data.get("fix_type", 3)), int(data.get("sattelites_visible", data.get("satellites_visible", 10))),
            )
            self._flags |= GPS_NEW
        elif sensor_type == "Barometer":
            self._baro = (float(data["absolute_pressure"]) * 100.0, float(data.get("temperature", 15.0)))
            self._flags |= BARO_NEW
        elif sensor_type == "Magnetometer":
            self._mag = tuple(float(v) for v in data["magnetic_field"][:3])
            self._flags |= MAG_NEW

    def update_graphical_sensor(self, sensor_type: str, data) -> None:
        pass

    def update_state(self, state) -> None:
        self.truth_position_enu = tuple(float(v) for v in state.position[:3])
        self.truth_velocity_enu = tuple(float(v) for v in state.linear_velocity[:3])

    def input_reference(self) -> list[float]:
        if self.actuator is None:
            return [0.0] * self.cfg.num_rotors
        return [self.airframe.omega_from_output(u, self.actuator.armed) for u in self.actuator.motor[: self.cfg.num_rotors]]

    def update(self, dt: float) -> None:
        self.time += dt
        if not self._have_imu:
            return
        if self.link is None:
            self.start()
        lat, lon, alt, vel, eph, epv, fix, sats = self._gps
        frame = SensorFrame(
            time_us=round(self.time * 1e6), gyro=self._gyro, accel=self._accel, mag=self._mag,
            baro_pa=self._baro[0], baro_temp_c=self._baro[1], lat_e7=lat, lon_e7=lon, alt_m=alt,
            vel_ned=vel, eph_m=eph, epv_m=epv, fix=fix, sats=sats, flags=IMU_VALID | self._flags,
        )
        command = None
        if self.cfg.companion is not None and self.time >= self._next_command:
            command = self.cfg.companion(self.time, self.view)
            self._next_command = self.time + COMMAND_PERIOD_S
            if command is not None:
                command.time_us = frame.time_us
        self.actuator = self.link.step(frame, command)
        self.exchanges += 1
        self._flags = 0

    def start(self) -> None:
        if self.link is not None:
            return
        params = {**self.airframe.firmware_parameters(), **self.cfg.params}
        if self.cfg.link == "udp":
            self.link = UdpFirmware(self.cfg.udp_port, launch=self.cfg.launch_sitl, params=params)
        elif self.cfg.link == "serial":
            self.link = SerialFirmware(self.cfg.serial_port, self.cfg.baudrate)
        else:
            self.link = InProcessFirmware(params=params)

    def stop(self) -> None:
        if self.link is not None:
            self.link.close()
            self.link = None

    def reset(self) -> None:
        self.stop()
        self.time = 0.0
        self.actuator = None
        self._next_command = 0.0
        self._reset_sensors()

    def _reset_sensors(self) -> None:
        self._have_imu = False
        self._gyro = (0.0, 0.0, 0.0)
        self._accel = (0.0, 0.0, -9.80665)
        self._mag = (0.0, 0.0, 0.0)
        self._baro = (101325.0, 15.0)
        self._gps = (0, 0, 0.0, (0.0, 0.0, 0.0), 1.0, 1.0, 0, 0)
        self._flags = 0


def mission_companion() -> Callable[[float, object], CommandFrame | None]:
    """The PRAHARI FSM companion, ready to pass as config {'companion': ...}."""
    from .companion import CompanionMission

    return CompanionMission()
