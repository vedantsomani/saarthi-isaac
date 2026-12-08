"""Regression checks for the editor adapter without loading Unreal or running a flight."""
import importlib.util
from pathlib import Path
import sys
from types import SimpleNamespace
from unittest.mock import Mock

import pytest


ROOT = Path(__file__).resolve().parents[2]


def load_file(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


@pytest.fixture
def runtime(monkeypatch):
    monkeypatch.setitem(sys.modules, "unreal", SimpleNamespace())
    return load_file("chaos_runtime_test", ROOT / "unreal/SaarthiUE/Content/Python/saarthi_chaos_runtime.py")


def box_inertia(mass, dimensions):
    x, y, z = dimensions
    return [mass * (y*y + z*z) / 12, mass * (x*x + z*z) / 12, mass * (x*x + y*y) / 12]


def test_configured_inertia_matches_equivalent_box_and_survives_reset(runtime):
    from saarthi.simcore.vehicle import AircraftParams

    aircraft = AircraftParams.load()
    target = [x * 10000 for x in aircraft.inertia]
    dimensions = [50., 50., 40.]
    current = box_inertia(aircraft.mass, dimensions)
    scale = runtime.inertia_scale(current, target, [1., 1., 1.])
    actual = box_inertia(aircraft.mass, [d*s for d, s in zip(dimensions, scale)])
    assert actual == pytest.approx(target)
    assert runtime.inertia_scale(actual, target, scale) == pytest.approx(scale)


@pytest.mark.parametrize("target", [[1., 1., 3.], [0., 1., 1.], [float("nan"), 1., 1.]])
def test_invalid_inertia_is_rejected(runtime, target):
    with pytest.raises(ValueError):
        runtime.inertia_scale([1127.5, 1127.5, 1375.], target, [1., 1., 1.])


@pytest.mark.parametrize("mass,inertia", [
    (3.3, [887.272827, 887.272827, 727.272827]),  # Actual failing coastal startup.
    (4.0, [820., 820., 1500.]),
    (3.3, [float("nan"), 820., 1500.]),
])
def test_wrong_readback_stops_body_before_flight(runtime, mass, inertia):
    component = Mock()
    component.get_mass.return_value = mass
    component.get_inertia_tensor.return_value = SimpleNamespace(**dict(zip("xyz", inertia)))
    body = runtime.ChaosBody(SimpleNamespace(static_mesh_component=component), None, Mock())
    with pytest.raises(RuntimeError, match="mass/inertia mismatch"):
        body.verify_mass_properties({"mass_kg": 3.3, "inertia_kg_cm2": [820., 820., 1500.]})
    component.set_simulate_physics.assert_called_once_with(False)
    component.add_force.assert_not_called()


def test_matching_readback_is_accepted(runtime):
    component = Mock()
    component.get_mass.return_value = 3.300001
    component.get_inertia_tensor.return_value = SimpleNamespace(x=820.0001, y=820., z=1500.)
    body = runtime.ChaosBody(SimpleNamespace(static_mesh_component=component), None, Mock())
    body.verify_mass_properties({"mass_kg": 3.3, "inertia_kg_cm2": [820., 820., 1500.]})
    component.set_simulate_physics.assert_not_called()


def test_launcher_defaults_to_reference_and_requires_explicit_chaos():
    launcher = load_file("unreal_launcher_test", ROOT / "scripts/saarthi_unreal.py")
    assert launcher.parse_args([]).physics == "core"
    assert launcher.parse_args(["--fps", "30"]).physics == "core"
    assert launcher.parse_args(["--physics", "chaos"]).physics == "chaos"
    with pytest.raises(SystemExit):
        launcher.parse_args(["--physics", "chaos", "--fps", "30"])
