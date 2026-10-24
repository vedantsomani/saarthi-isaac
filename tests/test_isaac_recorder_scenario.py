import pytest

from saarthi.blackbox.isaac_scenario import flight_target


def test_normal_landing_has_continuous_bounded_descent_setpoint():
    assert flight_target(37.99)[2] == flight_target(38.0)[2] == 2.0
    assert flight_target(41.0)[2] == pytest.approx(1.04)
    assert flight_target(44.0)[2] == pytest.approx(0.08)
    assert flight_target(45.0)[2] == pytest.approx(0.08)
    for step in range(3800, 4500):
        dz = flight_target((step + 1) / 100)[2] - flight_target(step / 100)[2]
        assert -0.0032 - 1e-12 <= dz <= 1e-12
