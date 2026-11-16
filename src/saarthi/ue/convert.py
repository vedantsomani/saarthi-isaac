"""Frame conversion: simulator NED / FRD (metres)  ->  Unreal world / actor (centimetres).

Unreal is left-handed, Z-up, X-forward, Y-right, centimetres. Mapping world NED to Unreal as
X = north, Y = east, Z = up gives a left-handed (N, E, Up) basis, which is exactly Unreal's
handedness, so no axis swap is needed: only Z is mirrored (down -> up) and metres -> cm.
The same mirror maps body FRD to an actor's local (X forward, Y right, Z up).

For a rotation R expressed in NED/FRD coordinates, the Unreal-coordinate rotation is
M R M with M = diag(1, 1, -1). For a unit quaternion (w, x, y, z) that is (w, -x, -y, z):
a yaw about the vertical keeps its sense, roll and pitch flip sign because the vertical is
mirrored. Unreal's FQuat stores (X, Y, Z, W) and rotates vectors with the same Hamilton
formula, so the result is handed to Unreal as a quaternion (never via Euler angles).
Tested in tests/ue/test_convert.py.
"""
from __future__ import annotations

CM = 100.0


def ned_to_ue_cm(p) -> tuple[float, float, float]:
    return (p[0] * CM, p[1] * CM, -p[2] * CM)


def world_xy_to_ue_cm(x_east: float, y_north: float, z_up: float = 0.0) -> tuple[float, float, float]:
    """simcore World obstacles are stored as (x = east, y = north, z = up) metres."""
    return (y_north * CM, x_east * CM, z_up * CM)


def q_frd_ned_to_ue(q) -> tuple[float, float, float, float]:
    """(w, x, y, z) body FRD -> world NED  ->  (w, x, y, z) actor local -> Unreal world."""
    w, x, y, z = q
    return (w, -x, -y, z)
