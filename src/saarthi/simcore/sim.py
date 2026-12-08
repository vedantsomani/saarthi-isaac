"""Authoritative fixed-step simulation: clock, plant, sensors, firmware, output stage.

Clock: integer microseconds. One plant step per `plant_dt_us`. Each step, in this order:
  1. the vehicle integrates with the ESC commands held from the previous step (ZOH),
  2. sensor instances sample truth on their own schedules and queue samples with latency,
  3. on firmware ticks (every `control_every` plant steps) delivered samples, optional
     companion odometry and the latest pilot/mission command go to the firmware, which
     answers ACTUATOR + HEALTH,
  4. the output stage (G474 functional model, or a labelled pass-through) turns the H7
     motor request into ESC commands for the next step,
  5. external-load providers (parachute) update forces for the next step,
  6. the recorder samples.
Rendering and GUI never call into this loop except through `step`/`run`, and read state
only; frame rate cannot change control timing. Determinism scope: identical seeds,
configuration, command sequence and firmware binary give bit-identical state traces on
the same machine and Python build (tested).

Physics fidelity (`SimConfig.fidelity`): "baseline" is the validated plant; "realistic" adds
rotor inflow/drag, vortex ring state, Dryden turbulence, battery and sensor thermal models
(fidelity.py). Every profile is seeded and deterministic.

Ground truth (`Truth`) goes to sensors, the recorder and scoring only. The firmware link
accepts only sensor samples, odometry and commands (audited in tests).
"""
from __future__ import annotations

from dataclasses import dataclass, field, replace
import math
from pathlib import Path
import time

from saarthi.fcsim.wire import ARM_KEEP, MODE_STABILIZE, ActuatorFrame, CommandFrame

from .environment import Environment, EnvironmentConfig
from .fidelity import Fidelity
from .fcw_multi import Health, MultiSensorFirmware, Odometry
from .gnss import GnssConfig, GnssReceiver
from .sensors import DEFAULT_SENSORS, Fault, FaultSet, SensorSuite, Truth
from .vehicle import DEFAULT_AIRCRAFT, AircraftParams, ExternalLoad, Vehicle


@dataclass
class SimConfig:
    seed: int = 1
    plant_rate_hz: int = 1000
    control_rate_hz: int = 1000
    aircraft: Path = DEFAULT_AIRCRAFT
    sensors: Path = DEFAULT_SENSORS
    environment: EnvironmentConfig = field(default_factory=EnvironmentConfig)
    faults: list[Fault] = field(default_factory=list)
    start_ned: tuple = (0.0, 0.0, 0.0)
    start_yaw: float = 0.0
    battery_soc: float = 1.0
    ambient_c: float = 25.0
    firmware_params: dict = field(default_factory=dict)
    gnss: GnssConfig | None = None
    fidelity: Fidelity | str | dict = "baseline"


class PassThroughOutputs:
    """Reference output stage: ESC commands = H7 request. Used only when the G474 model is
    not attached; reports itself as such so the UI can label the integration level."""
    name = "PASS_THROUGH (no safety-MCU model)"

    def update(self, sim: "Simulation", actuator: ActuatorFrame | None, dt: float):
        if actuator is None:
            return (0.0, 0.0, 0.0, 0.0), False
        return actuator.motor, actuator.armed

    def status(self) -> dict:
        return {"model": self.name}


class Simulation:
    def __init__(self, config: SimConfig, *, world=None, firmware: MultiSensorFirmware | None = None,
                 output_stage=None, odometry_provider=None, load_providers=(), recorder=None) -> None:
        if config.plant_rate_hz % config.control_rate_hz:
            raise ValueError("plant rate must be an integer multiple of the control rate")
        self.config = config
        self.plant_dt_us = round(1e6 / config.plant_rate_hz)
        self.dt = self.plant_dt_us * 1e-6
        self.control_every = config.plant_rate_hz // config.control_rate_hz
        self.params = AircraftParams.load(config.aircraft)
        self.world = world
        self.fidelity = fidelity = Fidelity.parse(config.fidelity)
        env_config = config.environment
        if fidelity.dryden_turbulence:   # copy: never mutate the caller's (possibly shared) preset
            env_config = replace(env_config, wind=replace(env_config.wind, turbulence="dryden"))
        self.env = Environment(env_config, seed=config.seed)
        self.vehicle = Vehicle(self.params, self.env, world=world, yaw=config.start_yaw,
                               position_ned=config.start_ned, soc=config.battery_soc, fidelity=fidelity,
                               seed=config.seed, ambient_c=config.ambient_c)
        self.faults = FaultSet(config.faults)
        self.sensors = SensorSuite(config.sensors, seed=config.seed, plant_rate_hz=config.plant_rate_hz,
                                   hover_omega=self.params.hover_omega, faults=self.faults,
                                   warmup=fidelity.sensor_warmup)
        params = self.params.firmware_parameters()
        params.update(config.firmware_params)
        self.firmware = firmware or MultiSensorFirmware(params=params)
        if firmware is not None:
            for k, v in params.items():
                self.firmware.set_param(k, v)
        self.outputs = output_stage or PassThroughOutputs()
        self.odometry_provider = odometry_provider
        self.load_providers = list(load_providers)
        self.recorder = recorder
        self.time_us = 0
        self.step_index = 0
        self.command = CommandFrame(time_us=0, arm=ARM_KEEP, mode=MODE_STABILIZE)
        self._command_dirty = True
        self.actuator: ActuatorFrame | None = None
        self.health: Health | None = None
        self.esc = ((0.0, 0.0, 0.0, 0.0), False)
        self.pending = ([], [], [])
        self.last_odometry: Odometry | None = None
        self.wall_time_s = 0.0
        self.firmware_events: list[dict] = []
        self.truth: Truth | None = None
        self.gnss = GnssReceiver(config.gnss, seed=config.seed, origin_ned=config.start_ned) if config.gnss else None
        self.last_gnss = None
        self._outside_logged = False

    # ---------------------------------------------------------------- inputs
    def set_command(self, command: CommandFrame) -> None:
        self.command = command
        self._command_dirty = True

    @property
    def t(self) -> float:
        return self.time_us * 1e-6

    # ---------------------------------------------------------------- loop
    def step(self) -> None:
        wall = time.perf_counter()
        v = self.vehicle
        motors, armed = self.esc
        v.step(motors, armed, self.dt)
        self.time_us += self.plant_dt_us
        t = self.t
        truth = Truth(t=t, pos_ned=v.s.pos, vel_ned=v.s.vel, q=v.s.q, omega_body=v.s.omega, alpha_body=v.alpha_body,
                      specific_force_body=v.specific_force_body, rotor_omega=v.rotor_omega,
                      total_thrust=sum(v.thrust), hover_thrust=self.params.mass * 9.80665,
                      battery_current=v.battery.current, air_pressure_fn=self.env.air,
                      wind_ned=self.env.wind_ned(height_m=v.ground_down(v.s.pos[0], v.s.pos[1], v.s.pos[2]) - v.s.pos[2]),
                      ambient_c=self.config.ambient_c)
        self.truth = truth
        self.sensors.update(truth, self.dt)
        imu, baro, mag = self.sensors.drain(t)
        self.pending[0].extend(imu)
        self.pending[1].extend(baro)
        self.pending[2].extend(mag)
        self.step_index += 1
        if self.step_index % self.control_every == 0:
            fix = self.gnss.update(self.time_us, truth.pos_ned, truth.vel_ned) if self.gnss else None
            if fix is not None:
                self.last_gnss = fix
            odometry = self.odometry_provider.poll(self) if self.odometry_provider is not None else None
            if odometry is not None:
                self.last_odometry = odometry
            command = None
            if self._command_dirty or self.step_index % 20 == 0:  # re-send at >= 50 Hz to keep the link alive
                command = CommandFrame(time_us=self.time_us, arm=self.command.arm, mode=self.command.mode,
                                       sticks=self.command.sticks, sp_pos_ned=self.command.sp_pos_ned,
                                       sp_yaw=self.command.sp_yaw, sp_vel_ned=self.command.sp_vel_ned)
                self._command_dirty = False
            options = {"gnss": fix} if self.gnss else {}
            self.actuator, self.health = self.firmware.tick(self.time_us, *self.pending, odometry=odometry, command=command, **options)
            self.pending = ([], [], [])
            if self.health.events:
                self.firmware_events.append({"t": t, "events": self.health.event_names(),
                                             "imu": self.health.imu, "baro": self.health.baro, "mag": self.health.mag})
        self.esc = self.outputs.update(self, self.actuator, self.dt)
        load = ExternalLoad()
        for provider in self.load_providers:
            extra = provider.update(self, self.dt)
            if extra is not None:
                load = ExternalLoad(tuple(a + b for a, b in zip(load.force_ned, extra.force_ned)),
                                    tuple(a + b for a, b in zip(load.torque_body, extra.torque_body)),
                                    load.added_mass + extra.added_mass)
        v.load = load
        if self.world is not None and not self._outside_logged:
            n, e = v.s.pos[0], v.s.pos[1]
            if max(abs(n), abs(e)) > self.world.extent_m * 1.5:
                self._outside_logged = True
                v.events.append({"t": t, "event": "left_world_extent", "pos_ned": [round(n, 1), round(e, 1)],
                                 "extent_m": self.world.extent_m})
        if self.recorder is not None:
            self.recorder.sample(self)
        self.wall_time_s += time.perf_counter() - wall

    def run(self, duration_s: float, controller=None) -> None:
        """Advance `duration_s` of simulated time. `controller(sim)` may set commands each step."""
        steps = round(duration_s * 1e6 / self.plant_dt_us)
        for _ in range(steps):
            if controller is not None:
                controller(self)
            self.step()

    @property
    def real_time_factor(self) -> float:
        return self.t / self.wall_time_s if self.wall_time_s > 0 else math.inf

    def close(self) -> None:
        self.firmware.close()
