import math

from saarthi.control.controller import GeometricPositionController


def make_controller() -> GeometricPositionController:
    return GeometricPositionController(
        position_kp=(1.5, 1.5, 2.0),
        velocity_kd=(1.5, 1.5, 1.5),
        attitude_kp=(0.007, 0.007, 0.003),
        angular_kd=(0.001, 0.001, 0.001),
        max_horizontal_accel=2.0,
        max_thrust_ratio=1.9,
        max_moment=(0.01, 0.01, 0.006),
    )


def test_hover_command_is_weight() -> None:
    command = make_controller().compute(
        position=(0.0, 0.0, 2.0), velocity=(0.0, 0.0, 0.0), quaternion=(1.0, 0.0, 0.0, 0.0),
        angular_velocity_body=(0.0, 0.0, 0.0), target=(0.0, 0.0, 2.0), mass=0.03,
    )
    assert math.isclose(command.thrust, 0.03 * 9.81, rel_tol=1e-6)
    assert max(abs(value) for value in command.moment) < 1e-9


def test_horizontal_target_requests_attitude_and_bounded_outputs() -> None:
    controller = make_controller()
    command = controller.compute(
        position=(0.0, 0.0, 2.0), velocity=(0.0, 0.0, 0.0), quaternion=(1.0, 0.0, 0.0, 0.0),
        angular_velocity_body=(0.0, 0.0, 0.0), target=(5.0, 0.0, 2.0), mass=0.03,
    )
    assert command.thrust <= 1.9 * 0.03 * 9.81
    assert any(abs(value) > 0 for value in command.moment)
    assert all(value >= 0.0 for value in command.motors)

