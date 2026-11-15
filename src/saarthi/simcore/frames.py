"""Coordinate frames and quaternion math for the simulator core.

Conventions (one owner: this module):
- World frame: local NED (north, east, down), metres, origin = scenario home on the ground.
- Body frame: FRD (forward, right, down), origin = centre of mass.
- Quaternion q = (w, x, y, z), Hamilton product, rotates body-frame vectors into the
  world frame: v_ned = q * v_frd * q^-1. Same convention as firmware/include/fc_math.h.
- Euler angles: roll, pitch, yaw (intrinsic Z-Y-X), radians.
- Graphics (Panda3D): right-handed Z-up with +Y forward. World ENU maps directly to Panda
  (x=east, y=north, z=up). A model authored FLU-with-forward-+Y uses `frd_to_panda_hpr`.
Plain tuples are used on purpose: they are faster than tiny NumPy arrays at 1 kHz.
"""
from __future__ import annotations

import math

Vec = tuple[float, float, float]
Quat = tuple[float, float, float, float]


def v_add(a: Vec, b: Vec) -> Vec: return (a[0] + b[0], a[1] + b[1], a[2] + b[2])
def v_sub(a: Vec, b: Vec) -> Vec: return (a[0] - b[0], a[1] - b[1], a[2] - b[2])
def v_scale(a: Vec, s: float) -> Vec: return (a[0] * s, a[1] * s, a[2] * s)
def v_dot(a: Vec, b: Vec) -> float: return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
def v_norm(a: Vec) -> float: return math.sqrt(a[0] * a[0] + a[1] * a[1] + a[2] * a[2])


def v_cross(a: Vec, b: Vec) -> Vec:
    return (a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0])


def q_mul(a: Quat, b: Quat) -> Quat:
    aw, ax, ay, az = a
    bw, bx, by, bz = b
    return (aw * bw - ax * bx - ay * by - az * bz,
            aw * bx + ax * bw + ay * bz - az * by,
            aw * by - ax * bz + ay * bw + az * bx,
            aw * bz + ax * by - ay * bx + az * bw)


def q_conj(q: Quat) -> Quat: return (q[0], -q[1], -q[2], -q[3])


def q_normalize(q: Quat) -> Quat:
    n = math.sqrt(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3])
    if n < 1e-12:
        raise ValueError("degenerate quaternion")
    return (q[0] / n, q[1] / n, q[2] / n, q[3] / n)


def q_rotate(q: Quat, v: Vec) -> Vec:
    """Body -> world."""
    w, x, y, z = q
    tx = 2.0 * (y * v[2] - z * v[1])
    ty = 2.0 * (z * v[0] - x * v[2])
    tz = 2.0 * (x * v[1] - y * v[0])
    return (v[0] + w * tx + y * tz - z * ty, v[1] + w * ty + z * tx - x * tz, v[2] + w * tz + x * ty - y * tx)


def q_rotate_inv(q: Quat, v: Vec) -> Vec:
    """World -> body."""
    return q_rotate(q_conj(q), v)


def q_from_euler(roll: float, pitch: float, yaw: float) -> Quat:
    cr, sr = math.cos(roll / 2), math.sin(roll / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    return (cr * cp * cy + sr * sp * sy, sr * cp * cy - cr * sp * sy,
            cr * sp * cy + sr * cp * sy, cr * cp * sy - sr * sp * cy)


def q_to_euler(q: Quat) -> Vec:
    w, x, y, z = q
    roll = math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    pitch = math.asin(max(-1.0, min(1.0, 2 * (w * y - z * x))))
    yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    return (roll, pitch, yaw)


def q_from_rotvec(r: Vec) -> Quat:
    angle = v_norm(r)
    if angle < 1e-12:
        return q_normalize((1.0, r[0] / 2, r[1] / 2, r[2] / 2))
    s = math.sin(angle / 2) / angle
    return (math.cos(angle / 2), r[0] * s, r[1] * s, r[2] * s)


def q_derivative(q: Quat, omega_body: Vec) -> Quat:
    """dq/dt for body angular rate (rad/s)."""
    w, x, y, z = q
    p, r_, s = omega_body
    return (0.5 * (-x * p - y * r_ - z * s), 0.5 * (w * p + y * s - z * r_),
            0.5 * (w * r_ - x * s + z * p), 0.5 * (w * s + x * r_ - y * p))


def rot_matrix(q: Quat) -> tuple[Vec, Vec, Vec]:
    """Rows of R (body -> world)."""
    w, x, y, z = q
    return ((1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)),
            (2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)),
            (2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)))


def mat_vec(m: tuple[Vec, Vec, Vec], v: Vec) -> Vec:
    return (v_dot(m[0], v), v_dot(m[1], v), v_dot(m[2], v))


def euler_matrix_deg(rpy_deg) -> tuple[Vec, Vec, Vec]:
    r, p, y = (math.radians(a) for a in rpy_deg)
    return rot_matrix(q_from_euler(r, p, y))


# ---------------------------------------------------------------- frame changes

def ned_to_enu(v: Vec) -> Vec: return (v[1], v[0], -v[2])
def enu_to_ned(v: Vec) -> Vec: return (v[1], v[0], -v[2])
def frd_to_flu(v: Vec) -> Vec: return (v[0], -v[1], -v[2])
def flu_to_frd(v: Vec) -> Vec: return (v[0], -v[1], -v[2])


_Q_NED_ENU = (0.0, math.sqrt(0.5), math.sqrt(0.5), 0.0)  # rotation taking NED axes to ENU axes
_Q_FRD_FLU = (0.0, 1.0, 0.0, 0.0)                         # 180 deg about x


def q_frd_ned_to_flu_enu(q: Quat) -> Quat:
    """Attitude body FRD->world NED  ->  body FLU->world ENU."""
    return q_normalize(q_mul(q_mul(_Q_NED_ENU, q), _Q_FRD_FLU))


def frd_ned_to_panda_hpr(q: Quat) -> Vec:
    """Panda3D (H, P, R) degrees for a model authored with +Y forward, +Z up, +X right.

    Panda HPR: heading about +Z (CCW from +Y), pitch about +X, roll about +Y.
    """
    roll, pitch, yaw = q_to_euler(q)
    # NED yaw is clockwise from north; Panda heading is counter-clockwise from +Y (north).
    return (-math.degrees(yaw), math.degrees(pitch), math.degrees(roll))
