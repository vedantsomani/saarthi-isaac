"""NED/FRD -> Unreal conversion: the classic silent sign bug, pinned with known attitudes."""
import math

import pytest

from saarthi.simcore.frames import q_from_euler, q_rotate
from saarthi.ue.convert import ned_to_ue_cm, q_frd_ned_to_ue, world_xy_to_ue_cm


def mirror(v):
    return (v[0], v[1], -v[2])


def body_axis_in_ue(q_ned, axis_frd):
    """Rotate an actor-local Unreal axis (FRD mirrored) into Unreal world with the converted quaternion."""
    return q_rotate(q_frd_ned_to_ue(q_ned), mirror(axis_frd))


def close(a, b, tol=1e-9):
    return all(abs(x - y) < tol for x, y in zip(a, b))


def test_position_mapping():
    assert ned_to_ue_cm((1.0, 2.0, -3.0)) == (100.0, 200.0, 300.0)   # 3 m up -> +Z 300 cm
    assert world_xy_to_ue_cm(2.0, 1.0, 3.0) == (100.0, 200.0, 300.0)  # world x = east, y = north


@pytest.mark.parametrize("rpy", [(0.0, 0.0, 0.0), (0.3, -0.2, 1.1), (-1.2, 0.7, -2.5), (2.9, 1.4, 0.4)])
def test_quaternion_is_mirror_conjugation(rpy):
    q = q_from_euler(*rpy)
    for v in ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0), (0.3, -0.5, 0.8)):
        expected = mirror(q_rotate(q, v))
        assert close(q_rotate(q_frd_ned_to_ue(q), mirror(v)), expected)


def test_yaw_east_points_nose_along_unreal_plus_y():
    nose = body_axis_in_ue(q_from_euler(0.0, 0.0, math.pi / 2), (1.0, 0.0, 0.0))
    assert close(nose, (0.0, 1.0, 0.0))


def test_roll_right_puts_right_arm_down_in_unreal():
    right = body_axis_in_ue(q_from_euler(math.radians(30), 0.0, 0.0), (0.0, 1.0, 0.0))
    assert right[2] < -0.49 and right[1] > 0.86          # right arm drops (Unreal +Z is up)


def test_pitch_up_raises_the_nose_in_unreal():
    nose = body_axis_in_ue(q_from_euler(0.0, math.radians(20), 0.0), (1.0, 0.0, 0.0))
    assert nose[2] > 0.34 and nose[0] > 0.93


def test_body_down_maps_to_unreal_down_when_level():
    assert close(body_axis_in_ue((1.0, 0.0, 0.0, 0.0), (0.0, 0.0, 1.0)), (0.0, 0.0, -1.0))
