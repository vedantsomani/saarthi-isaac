"""Regression tests for navigation failures discovered in simulation (GPU required for camera rendering).

Each test reproduces a scenario that previously failed and asserts the fixed behaviour. Skipped where no
OpenGL context can be created (e.g. CI without a GPU). Runtime ~2-3 min in total.
"""
from __future__ import annotations

import math
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[2]
pytestmark = pytest.mark.gpu


def _gl_available() -> bool:
    try:
        from saarthi.render.headless import base
        base()
        return True
    except Exception:
        return False


def _run(name, seed=None, environment=None):
    if not _gl_available():
        pytest.skip("no OpenGL context for camera rendering")
    from saarthi.companion.provider import CompanionOdometry
    from saarthi.simcore.scenario import Scenario, run
    sc = Scenario.load(ROOT / "configs" / "sim" / "scenarios" / f"{name}.yaml")
    if seed is not None:
        sc.seed = seed
    if environment:
        sc.environment = environment
    return run(sc, None, odometry_provider=CompanionOdometry.for_scenario(sc))


def test_vo_square_accuracy():
    s = _run("vo_square", seed=1)
    assert s["est_horizontal_error_max_m"] < 4.0
    assert s["truth_horizontal_distance_from_home_final_m"] < 1.5
    assert not [e for e in s["vehicle_events"] if e["event"] in ("collision", "prop_strike", "hard_landing")]


def test_low_light_vo_refuses_and_mission_lands_safely():
    """Regression for F-1: underexposed VO once produced confident wrong velocity and a runaway."""
    s = _run("vo_low_light")
    assert s["companion"]["ok"] == 0 and s["companion"]["loss_reasons"].get("underexposed", 0) > 0
    assert any(e["event"] == "mission_nav_loss_land" for e in s["mission_events"])
    assert not [e for e in s["vehicle_events"] if e["event"] in ("collision", "prop_strike", "hard_landing")]
    assert s["truth_horizontal_distance_from_home_final_m"] < 15.0


def test_tracking_loss_falls_back_and_recovers():
    s = _run("vo_tracking_loss")
    assert s["companion"]["resets"] >= 1
    assert s["est_horizontal_error_max_m"] < 3.0
    assert s["final_mode"] == "LAND"


def test_odometry_gate_latch_recovers():
    """Regression for the gate latch: FC rejection must end in a forced frame reset, not a stuck fallback."""
    s = _run("vo_gate_latch")
    assert s["companion"]["loss_reasons"].get("fc_rejecting_forced_reset", 0) >= 1
    assert not [e for e in s["vehicle_events"] if e["event"] in ("collision", "prop_strike", "hard_landing")]


def test_rendered_ground_covers_reachable_area():
    """Regression for F-5: the rendered ground ended at 320 m while physics ground is unbounded."""
    if not _gl_available():
        pytest.skip("no OpenGL context")
    from saarthi.render.headless import base
    from saarthi.render.scene import WorldView
    from saarthi.simcore import worlds
    b = base()
    for name in ("test_range", "bennett", "indoor"):
        view = WorldView(b.render.attachNewNode("t"), worlds.load(name), {}, shadows=False)
        lo, hi = view.root.getTightBounds()
        assert min(-lo.x, -lo.y, hi.x, hi.y) >= 2999.0, name
        view.root.getParent().removeNode()


def test_left_world_extent_event_is_logged():
    from saarthi.simcore.sim import SimConfig, Simulation
    from saarthi.simcore import worlds
    w = worlds.load("indoor")
    sim = Simulation(SimConfig(seed=1, start_ned=(w.extent_m * 2, 0.0, 0.0)), world=w)
    sim.run(0.01)
    assert any(e["event"] == "left_world_extent" for e in sim.vehicle.events)
    sim.close()
