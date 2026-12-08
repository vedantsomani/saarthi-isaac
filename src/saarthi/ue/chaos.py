"""Force-only adapter for an externally integrated Unreal Chaos rigid body.

SI/NED inside Python; cm and kg*cm/s^2 at the Unreal boundary. Chaos owns pose,
velocity, gravity and contact. This adapter only advances motors, battery and wind.
Firmware still receives the noisy sensor suite, never this raw feedback packet.
This asynchronous mode is not the deterministic 1 kHz plant acceptance backend.
"""
from __future__ import annotations

import math

from saarthi.simcore.environment import RHO0
from saarthi.simcore.frames import q_normalize, q_rotate, q_rotate_inv, v_cross
from saarthi.simcore.vehicle import G, Vehicle, VehicleState
from .convert import ned_to_ue_cm, q_frd_ned_to_ue


def vector(value, size=3):
    if not isinstance(value, (list, tuple)) or len(value) != size:
        raise ValueError("invalid physics vector size")
    if any(type(x) not in (int, float) or not math.isfinite(x) for x in value):
        raise ValueError("physics vectors must contain finite numbers")
    return tuple(float(x) for x in value)


def ue_to_ned(v):
    x, y, z = vector(v)
    return x / 100, y / 100, -z / 100


def axial_to_ue(v, scale=1.0):
    """Axial vectors (torque/angular velocity) mirror differently from forces."""
    return (-v[0] * scale, -v[1] * scale, v[2] * scale)


class ChaosVehicle(Vehicle):
    backend = "UNREAL_CHAOS"

    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self.feedback_seq = -1
        self.feedback_time = None
        self.force_ned = (0.0, 0.0, 0.0)
        self.torque_body = (0.0, 0.0, 0.0)
        self.feedback_rejections = 0
        self.contact_force = math.nan  # Chaos contact impulses are not exposed by this bridge
        self._clear = self._clear_walls = True

    def accept_feedback(self, packet: dict) -> bool:
        """Reject malformed, reordered and invalid packets before mutating state."""
        try:
            seq, timestamp = packet["seq"], packet["time_s"]
            if type(seq) is not int or seq <= self.feedback_seq:
                return False
            if type(timestamp) not in (int, float) or not math.isfinite(timestamp) or timestamp < 0:
                raise ValueError("invalid physics timestamp")
            if self.feedback_time is not None and timestamp <= self.feedback_time:
                return False
            pos, vel = ue_to_ned(packet["pos_cm"]), ue_to_ned(packet["vel_cm_s"])
            on_ground = packet.get("on_ground", False)
            if type(on_ground) is not bool:
                raise ValueError("ground-support status must be boolean")
            q = vector(packet["q_wxyz"], 4)
            if not 0.9 < sum(x*x for x in q) < 1.1:
                raise ValueError("invalid physics quaternion")
            q = q_normalize(q_frd_ned_to_ue(q))
            w = axial_to_ue(vector(packet["omega_world_rad_s"]))  # mirror is its own inverse
            omega = q_rotate_inv(q, w)
            dt = timestamp - self.feedback_time if self.feedback_time is not None else None
            if dt is not None and dt > 1e-5:
                accel = tuple((b-a)/dt for a, b in zip(self.s.vel, vel))
                alpha = tuple((b-a)/dt for a, b in zip(self.s.omega, omega))
            else:
                accel, alpha = (0., 0., 0.), (0., 0., 0.)
        except (KeyError, TypeError, ValueError, OverflowError):
            self.feedback_rejections += 1
            return False
        self.s = VehicleState(pos, vel, q, omega)
        self.on_ground = on_ground
        self.accel_ned, self.alpha_body = accel, alpha
        self.specific_force_body = q_rotate_inv(q, (accel[0], accel[1], accel[2] - G))
        self.feedback_seq, self.feedback_time = seq, timestamp
        return True

    def step(self, commands, armed: bool, dt: float) -> None:
        # Deliberately no RK4, pose update, gravity integration or Python contact.
        self._update_motors(commands, armed, dt)
        if self.aero is not None:   # realistic fidelity: same rotor inflow/VRS model as the reference plant
            self._update_rotor_aero(dt)
        s = self.s
        _, acceleration, _, alpha = self._derivative(s.pos, s.vel, s.q, s.omega, h=dt)
        mass = self.p.mass + self.load.added_mass
        self.force_ned = tuple(mass * (a - (G if i == 2 else 0.0)) for i, a in enumerate(acceleration))
        angular_momentum = tuple(i*w for i, w in zip(self.p.inertia, s.omega))
        gyroscopic = v_cross(s.omega, angular_momentum)
        self.torque_body = tuple(i*a + g for i, a, g in zip(self.p.inertia, alpha, gyroscopic))
        _, _, rho = self.env.air(s.pos[2])
        shaft = sum(self.p.kq * rho/RHO0 * w**3 * h * r
                    for w, h, r in zip(self.rotor_omega, self.rotor_health, self.torque_ratio))
        current = shaft / (self.p.efficiency * max(self.battery.voltage, 1.)) + self.p.battery.avionics_current_a
        self.battery.step(current, dt)
        if self.battery.events:
            self.events.extend({"t": round(self.time + dt, 6), **e} for e in self.battery.events)
            self.battery.events.clear()
        if self.env.dryden is not None:
            self.env.step(dt, height_m=self.ground_down(s.pos[0], s.pos[1], s.pos[2]) - s.pos[2], vel_ned=s.vel)
        else:
            self.env.step(dt)
        self.time += dt

    def physics_command(self, epoch: int, paused: bool) -> dict:
        torque_world = q_rotate(self.s.q, self.torque_body)
        return {"backend": self.backend, "epoch": epoch, "paused": paused,
                "mass_kg": self.p.mass + self.load.added_mass,
                "inertia_kg_cm2": [v * 10000 for v in self.p.inertia],
                "spawn_cm": list(ned_to_ue_cm(self.s.pos)),
                "spawn_q": list(q_frd_ned_to_ue(self.s.q)),
                "force": list(ned_to_ue_cm(self.force_ned)),
                "torque": list(axial_to_ue(torque_world, 10000)),
                "feedback_seq": self.feedback_seq}
