import math

from saarthi.sim.vehicle import quaternion_to_euler


def test_wxyz_identity_quaternion() -> None:
    assert quaternion_to_euler((1.0, 0.0, 0.0, 0.0)) == (0.0, 0.0, 0.0)


def test_wxyz_quarter_turn_yaw() -> None:
    half = math.sqrt(0.5)
    roll, pitch, yaw = quaternion_to_euler((half, 0.0, 0.0, half))
    assert abs(roll) < 1e-9
    assert abs(pitch) < 1e-9
    assert math.isclose(yaw, math.pi / 2.0)
