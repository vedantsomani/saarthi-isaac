"""Fast deterministic quadrotor plant for lockstep SITL (NED world, FRD body).

Rigid-body 6-DOF with first-order motors, quadratic thrust, rotor reaction
torque, linear body drag, wind, a flat ground contact and seeded sensor models
(IMU, magnetometer, barometer, GPS). It is the stand-in for Pegasus/Isaac when
iterating on firmware: thousands of simulated seconds per minute, no GPU.
"""

from __future__ import annotations

from dataclasses import dataclass
import math
import random

from .airframe import Airframe
from .wire import BARO_NEW, GPS_NEW, IMU_VALID, MAG_NEW, SensorFrame

G = 9.80665
R_EARTH = 6371000.0
Vec = tuple[float, float, float]


def _add(a: Vec, b: Vec) -> Vec: return (a[0] + b[0], a[1] + b[1], a[2] + b[2])
def _scale(a: Vec, s: float) -> Vec: return (a[0] * s, a[1] * s, a[2] * s)
def _cross(a: Vec, b: Vec) -> Vec:
    return (a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0])


def q_mul(a, b):
    return (a[0] * b[0] - a[1] * b[1] - a[2] * b[2] - a[3] * b[3],
            a[0] * b[1] + a[1] * b[0] + a[2] * b[3] - a[3] * b[2],
            a[0] * b[2] - a[1] * b[3] + a[2] * b[0] + a[3] * b[1],
            a[0] * b[3] + a[1] * b[2] - a[2] * b[1] + a[3] * b[0])


def q_rotate(q, v: Vec) -> Vec:
    """Body -> world."""
    w, x, y, z = q
    tx, ty, tz = 2 * (y * v[2] - z * v[1]), 2 * (z * v[0] - x * v[2]), 2 * (x * v[1] - y * v[0])
    return (v[0] + w * tx + y * tz - z * ty, v[1] + w * ty + z * tx - x * tz, v[2] + w * tz + x * ty - y * tx)


def q_rotate_inv(q, v: Vec) -> Vec:
    return q_rotate((q[0], -q[1], -q[2], -q[3]), v)


def q_from_euler(roll: float, pitch: float, yaw: float):
    cr, sr = math.cos(roll / 2), math.sin(roll / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    return (cr * cp * cy + sr * sp * sy, sr * cp * cy - cr * sp * sy,
            cr * sp * cy + sr * cp * sy, cr * cp * sy - sr * sp * cy)


def q_to_euler(q) -> Vec:
    w, x, y, z = q
    return (math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y)),
            math.asin(max(-1.0, min(1.0, 2 * (w * y - z * x)))),
            math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)))


@dataclass
class PlantState:
    pos: Vec = (0.0, 0.0, 0.0)
    vel: Vec = (0.0, 0.0, 0.0)
    q: tuple[float, float, float, float] = (1.0, 0.0, 0.0, 0.0)
    omega: Vec = (0.0, 0.0, 0.0)
    rotor_speed: tuple[float, float, float, float] = (0.0, 0.0, 0.0, 0.0)
    on_ground: bool = True


class QuadPlant:
    def __init__(self, airframe: Airframe, *, seed: int = 0, dt: float = 0.001, yaw: float = 0.0) -> None:
        self.frame = airframe
        self.dt = dt
        self.rng = random.Random(seed)
        self.state = PlantState(q=q_from_euler(0.0, 0.0, yaw))
        self.time = 0.0
        self.step_index = 0
        self.accel_world: Vec = (0.0, 0.0, 0.0)
        self.wind_ned: Vec = (0.0, 0.0, 0.0)
        self.gps_enabled = True
        self.max_impact_speed = 0.0
        sensors = airframe.sensors
        self.imu_every = max(1, round(1.0 / (sensors["imu_rate_hz"] * dt)))
        self.mag_every = max(1, round(1.0 / (sensors["mag_rate_hz"] * dt)))
        self.baro_every = max(1, round(1.0 / (sensors["baro_rate_hz"] * dt)))
        self.gps_every = max(1, round(1.0 / (sensors["gps_rate_hz"] * dt)))
        origin = sensors["origin"]
        self.origin = (float(origin["latitude_deg"]), float(origin["longitude_deg"]), float(origin["altitude_m"]))

    # dynamics ----------------------------------------------------------------
    def step(self, motor_outputs, armed: bool) -> None:
        f, s, dt = self.frame, self.state, self.dt
        speeds = []
        for output, current in zip(motor_outputs, s.rotor_speed):
            target = f.omega_from_output(output, armed)
            tau = f.tau_up if target > current else f.tau_down
            speeds.append(current + (target - current) * (dt / tau if tau > dt else 1.0))
        s.rotor_speed = tuple(speeds)  # type: ignore[assignment]

        thrust = [f.kt * w * w for w in speeds]
        total = sum(thrust)
        torque = (
            sum(-r.y * t for r, t in zip(f.rotors, thrust)),
            sum(r.x * t for r, t in zip(f.rotors, thrust)),
            sum(r.direction * f.kq * w * w for r, w in zip(f.rotors, speeds)),
        )
        air_body = q_rotate_inv(s.q, (s.vel[0] - self.wind_ned[0], s.vel[1] - self.wind_ned[1], s.vel[2] - self.wind_ned[2]))
        drag_body = (-f.drag[0] * air_body[0], -f.drag[1] * air_body[1], -f.drag[2] * air_body[2])
        force_world = q_rotate(s.q, (drag_body[0], drag_body[1], drag_body[2] - total))
        accel = (force_world[0] / f.mass, force_world[1] / f.mass, force_world[2] / f.mass + G)

        inertia = f.inertia
        j_omega = (inertia[0] * s.omega[0], inertia[1] * s.omega[1], inertia[2] * s.omega[2])
        gyroscopic = _cross(s.omega, j_omega)
        alpha = tuple((torque[i] - gyroscopic[i]) / inertia[i] for i in range(3))

        velocity = _add(s.vel, _scale(accel, dt))
        position = _add(s.pos, _scale(velocity, dt))
        omega = _add(s.omega, _scale(alpha, dt))  # type: ignore[arg-type]

        # Flat ground at z = 0 (NED): landing gear stops descent and holds the frame level.
        lifting = total > f.mass * G * 1.02
        if position[2] >= 0.0 and (velocity[2] >= 0.0 or not lifting):
            if not s.on_ground:
                self.max_impact_speed = max(self.max_impact_speed, velocity[2])
            position = (position[0], position[1], 0.0)
            friction = max(0.0, 1.0 - 30.0 * dt)
            velocity = (velocity[0] * friction, velocity[1] * friction, min(velocity[2], 0.0))
            if not lifting:
                yaw = q_to_euler(s.q)[2]
                s.q = q_from_euler(0.0, 0.0, yaw)
                omega = (0.0, 0.0, 0.0)
                velocity = (0.0, 0.0, 0.0)
            s.on_ground = True
        else:
            s.on_ground = False
        self.accel_world = _scale(_add(velocity, _scale(s.vel, -1.0)), 1.0 / dt)
        s.vel, s.pos, s.omega = velocity, position, omega  # type: ignore[assignment]
        angle = math.sqrt(sum(w * w for w in omega)) * dt
        if angle > 1e-12:
            k = math.sin(angle / 2) / (angle / dt)
            dq = (math.cos(angle / 2), omega[0] * k, omega[1] * k, omega[2] * k)
        else:
            dq = (1.0, omega[0] * dt / 2, omega[1] * dt / 2, omega[2] * dt / 2)
        q = q_mul(s.q, dq)
        n = math.sqrt(sum(c * c for c in q))
        s.q = tuple(c / n for c in q)  # type: ignore[assignment]
        self.time += dt
        self.step_index += 1

    # sensors -----------------------------------------------------------------
    def _noise(self, sigma: float) -> float:
        return self.rng.gauss(0.0, sigma) if sigma > 0 else 0.0

    def geodetic(self, pos: Vec | None = None) -> tuple[float, float, float]:
        north, east, down = pos or self.state.pos
        lat0, lon0, alt0 = self.origin
        lat = lat0 + math.degrees(north / R_EARTH)
        lon = lon0 + math.degrees(east / (R_EARTH * math.cos(math.radians(lat0))))
        return lat, lon, alt0 - down

    def sensor_frame(self) -> SensorFrame:
        c, s, k = self.frame.sensors, self.state, self.step_index
        gb, ab = c["gyro_bias_radps"], c["accel_bias_mps2"]
        gyro = tuple(s.omega[i] + gb[i] + self._noise(c["gyro_noise_radps"]) for i in range(3))
        specific = q_rotate_inv(s.q, (self.accel_world[0], self.accel_world[1], self.accel_world[2] - G))
        accel = tuple(specific[i] + ab[i] + self._noise(c["accel_noise_mps2"]) for i in range(3))
        frame = SensorFrame(time_us=round(self.time * 1e6), gyro=gyro, accel=accel, flags=IMU_VALID)  # type: ignore[arg-type]
        if k % self.mag_every == 0:
            field = q_rotate_inv(s.q, tuple(c["mag_field_ned_gauss"]))  # type: ignore[arg-type]
            frame.mag = tuple(v + self._noise(c["mag_noise_gauss"]) for v in field)  # type: ignore[assignment]
            frame.flags |= MAG_NEW
        if k % self.baro_every == 0:
            altitude = self.geodetic()[2]
            frame.baro_pa = 101325.0 * (1.0 - 2.25577e-5 * altitude) ** 5.25588 + self._noise(c["baro_noise_pa"])
            frame.baro_temp_c = 15.0 - 0.0065 * altitude
            frame.flags |= BARO_NEW
        if k % self.gps_every == 0 and self.gps_enabled:
            h, v = c["gps_horizontal_noise_m"], c["gps_vertical_noise_m"]
            noisy = (s.pos[0] + self._noise(h), s.pos[1] + self._noise(h), s.pos[2] + self._noise(v))
            lat, lon, alt = self.geodetic(noisy)
            frame.lat_e7, frame.lon_e7, frame.alt_m = round(lat * 1e7), round(lon * 1e7), alt
            frame.vel_ned = tuple(s.vel[i] + self._noise(c["gps_velocity_noise_mps"]) for i in range(3))  # type: ignore[assignment]
            frame.eph_m, frame.epv_m, frame.fix, frame.sats = h, v, 3, 12
            frame.flags |= GPS_NEW
        return frame
