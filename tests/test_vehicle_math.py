import math

import pytest

from saarthi.sim.vehicle import CrazyflieVehicle, quaternion_to_euler


def test_wxyz_identity_quaternion() -> None:
    assert quaternion_to_euler((1.0, 0.0, 0.0, 0.0)) == (0.0, 0.0, 0.0)


def test_wxyz_quarter_turn_yaw() -> None:
    half = math.sqrt(0.5)
    roll, pitch, yaw = quaternion_to_euler((half, 0.0, 0.0, half))
    assert abs(roll) < 1e-9
    assert abs(pitch) < 1e-9
    assert math.isclose(yaw, math.pi / 2.0)


def test_world_force_to_body_identity_and_normalization() -> None:
    force = (1.5, -2.0, 0.25)
    assert CrazyflieVehicle.world_force_to_body(force, (1.0, 0.0, 0.0, 0.0)) == force
    assert CrazyflieVehicle.world_force_to_body(force, (2.0, 0.0, 0.0, 0.0)) == force


def test_world_force_to_body_inverts_quarter_turn_yaw() -> None:
    half = math.sqrt(0.5)
    body_force = CrazyflieVehicle.world_force_to_body(
        (1.0, 0.0, 0.0),
        (half, 0.0, 0.0, half),
    )
    assert body_force == pytest.approx((0.0, -1.0, 0.0), abs=1e-12)


@pytest.mark.parametrize(
    "force, quaternion",
    [
        ((0.0, 0.0, 0.0), (0.0, 0.0, 0.0, 0.0)),
        ((math.inf, 0.0, 0.0), (1.0, 0.0, 0.0, 0.0)),
    ],
)
def test_world_force_to_body_rejects_invalid_values(force, quaternion) -> None:
    with pytest.raises(ValueError):
        CrazyflieVehicle.world_force_to_body(force, quaternion)
