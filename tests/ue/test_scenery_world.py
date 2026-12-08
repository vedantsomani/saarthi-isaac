"""Unreal streetscape/facade solids must also exist in the simulator World used with the Unreal view."""
from datetime import datetime
import socket

import pytest

from saarthi.app.host import SessionConfig, SimHost
from saarthi.simcore import worlds
from saarthi.ue.bridge import PilotInput, UeBridge, ViewSettings
from saarthi.ue.scenery_world import scenery_obstacles, with_scenery
from saarthi.ue.solar import IST


def free_port():
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.bind(("127.0.0.1", 0))
    p = s.getsockname()[1]
    s.close()
    return p


def test_base_worlds_are_untouched_and_scenery_is_added():
    base = worlds.load("test_range")
    n = len(base.obstacles)
    s = with_scenery(base)
    assert len(base.obstacles) == n and len(s.obstacles) > n + 100


def test_streetlight_pole_is_a_physics_and_sensor_obstacle():
    base = worlds.load("test_range")
    s = with_scenery(base)
    pole_ned = (-128.0, 7.3, -3.0)                      # found from the generator; 6 m pole beside the road
    assert base.sphere_contact(pole_ned, 0.45) is None  # the mismatch this module removes
    assert s.sphere_contact(pole_ned, 0.45) is not None
    assert s.surface_height(7.3, -128.0) == pytest.approx(6.0, abs=0.05)
    assert s.raycast_down(-128.0, 7.3, -12.0, 30.0) == pytest.approx(6.0, abs=0.2)   # rangefinder sees it


@pytest.mark.parametrize("name", ["test_range", "bennett", "coastal", "indoor"])
def test_flush_facade_trim_is_excluded_but_protruding_parts_kept(name):
    extra = scenery_obstacles(worlds.load(name))
    widths = [min(o.bbox[2] - o.bbox[0], o.bbox[3] - o.bbox[1]) for o in extra]
    assert not any(o.name.startswith("scenery_glass") for o in extra)        # glazing bands are flush
    assert len(extra) < 4000 and min(widths) > 0.0
    assert all(o.top > 0.05 for o in extra)


@pytest.mark.parametrize("name", ["test_range", "bennett", "coastal", "indoor"])
def test_scenery_does_not_obstruct_the_take_off_point(name):
    """Added solids must leave the launch spot exactly as clear as the base world (0.5 m airframe sphere)."""
    base = worlds.load(name)
    s = with_scenery(base)
    n, e, _ = SessionConfig(world=name).start_position()
    assert s.sphere_contact((n, e, -0.5), 0.5) is None
    assert s.surface_height(e, n, 0.5) == base.surface_height(e, n, 0.5) == 0.0


def test_circle_demo_avoids_the_streetlights():
    from types import SimpleNamespace
    cfg = SessionConfig(world="test_range", navigation="none", vajra=False)
    host = SimHost(cfg, world=with_scenery(worlds.load("test_range")))
    b = UeBridge(cfg, ViewSettings(when=datetime(2026, 3, 20, 10, 30, tzinfo=IST)), state_port=free_port(),
                 input_port=free_port(), host=host)
    try:
        assert b.input.route_clearance((0.0, 0.0), -6.0) is not None        # default (east): lamp arm at 6 m
        host.advance(0.05)
        # Airborne at the take-off point, 6 m up (estimate frame is anchored at the take-off point).
        host.sim.actuator = SimpleNamespace(armed=True, pos_ned=(0.0, 0.0, -6.0))
        b.input.start_demo()
        assert b.input.demo_t0 is not None
        assert b.input.demo_alt == -6.0                                      # never climbs out of rangefinder range
        assert b.input.demo_radius < 10.0                                   # the lit road leaves no 20 m circle
        assert b.input.route_clearance((0.0, 0.0), -6.0, b.input.demo_centre, b.input.demo_radius) is None
        assert any("circle centred" in m for m in b.input.messages)
        # the default circle is unchanged where nothing is in the way
        assert PilotInput.circle_point((0.0, 0.0), (0.0, 1.0), 1.0) == pytest.approx((10 * 0.8414709848, 10 * (1 - 0.5403023059)))
    finally:
        b.close()
