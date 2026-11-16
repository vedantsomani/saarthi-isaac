"""Bridge tests without Unreal: state packet contents, input mapping, UDP loop-back."""
from datetime import datetime
import json
import socket

import pytest

from saarthi.app.host import SessionConfig
from saarthi.ue.bridge import PilotInput, UeBridge, ViewSettings
from saarthi.ue.convert import ned_to_ue_cm
from saarthi.ue.solar import IST


def free_port():
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.bind(("127.0.0.1", 0))
    p = s.getsockname()[1]
    s.close()
    return p


@pytest.fixture()
def bridge():
    cfg = SessionConfig(world="test_range", navigation="none", vajra=False)
    b = UeBridge(cfg, ViewSettings(when=datetime(2026, 3, 20, 10, 30, tzinfo=IST)), state_port=free_port(),
                 input_port=free_port())
    yield b
    b.close()


def test_state_packet_matches_truth_in_unreal_units(bridge):
    bridge.host.advance(0.05)
    m = bridge.state()
    assert m["pos"] == [round(c, 2) for c in ned_to_ue_cm(bridge.host.sim.vehicle.s.pos)]
    assert len(m["q"]) == 4 and abs(sum(c * c for c in m["q"]) - 1) < 1e-5
    assert 90 < m["sun"]["azimuth"] < 180 and m["sun"]["elevation"] > 30     # equinox mid-morning
    assert "hud" not in m and json.dumps(m)                                   # serialisable


def test_estimate_is_reported_in_world_frame(bridge):
    """The firmware estimate is anchored at the take-off point; at rest it must coincide with the aircraft."""
    bridge.host.advance(1.0)
    m = bridge.state()
    assert abs(m["est"][0] - m["pos"][0]) < 50 and abs(m["est"][1] - m["pos"][1]) < 50   # cm
    assert "est. error" in bridge.hud()


def test_observer_camera_is_clear_of_obstacles():
    cfg = SessionConfig(world="bennett", navigation="none", vajra=False)
    b = UeBridge(cfg, ViewSettings(when=datetime(2026, 3, 20, 10, 30, tzinfo=IST)), state_port=free_port(),
                 input_port=free_port())
    try:
        n, e, d = b.observer_ned
        assert b.host.world.sphere_contact((n, e, d), 3.0) is None
        assert b.host.world.surface_height(e, n) == 0.0
    finally:
        b.close()


def test_hud_mentions_integration_honestly(bridge):
    bridge.host.advance(0.05)
    text = bridge.hud()
    assert "G474 model" in text and "VAJRA" in text and "mode" in text


def test_keyboard_takeoff_arms_at_zero_throttle_then_climbs(bridge):
    h = bridge.host
    pi = bridge.input
    pi.press("T")
    for _ in range(60):
        pi.apply()
        assert h.pilot.throttle == 0.0 or (h.sim.actuator and h.sim.actuator.armed)
        h.advance(0.05)
        if h.sim.actuator and h.sim.actuator.armed:
            break
    assert h.sim.actuator.armed, "firmware did not arm on the scripted take-off"
    pi.apply()
    assert h.pilot.throttle == pytest.approx(0.85)


def test_held_keys_map_like_the_qt_gui(bridge):
    pi: PilotInput = bridge.input
    pi.held = {"Right", "Up", "D", "W"}
    bridge.host.set_mode("ALT_HOLD")
    pi.apply()
    p = bridge.host.pilot
    assert (p.roll, p.pitch, p.yaw) == (0.6, 0.6, 0.7)
    assert p.throttle == pytest.approx(0.35)                    # disarmed: centre 0, +0.35 with W


def test_udp_input_round_trip(bridge):
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.sendto(json.dumps({"held": ["Left"], "pressed": ["Two"], "pad": [0, 0, 0, 0]}).encode(),
             ("127.0.0.1", bridge.rx.getsockname()[1]))
    s.close()
    for _ in range(50):
        bridge.poll_input()
        if bridge.last_input_wall is not None:
            break
    assert bridge.input.held == {"Left"} and bridge.host.pilot.mode == "ALT_HOLD"


def test_fault_keys_inject_into_the_simulation(bridge):
    bridge.host.advance(0.02)
    bridge.input.press("F1")
    assert any(f.target == "imu2" for f in bridge.host.sim.faults.faults)
