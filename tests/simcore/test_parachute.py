"""Parachute servo-latch tests. Point-mass integration against the load provider; no full Simulation."""
from __future__ import annotations

from pathlib import Path
from types import SimpleNamespace

import math
import pytest

from saarthi.simcore.parachute import (
    ARMED, DEPLOY_REQUESTED, DEPLOYED, DEPLOYING, FAILED, IN_ENVELOPE, OUTSIDE_ENVELOPE, SAFE,
    TOO_LOW, UNAVAILABLE, Parachute, ParachuteParams,
)
from saarthi.simcore.safety_mcu import G474OutputStage
from saarthi.fcsim.wire import ActuatorFrame

G = 9.80665
DT = 0.001
RHO = 1.225
GEAR_HEIGHT_M = 0.3  # origin height above the surface at gear contact (PROVISIONAL test value)
DEFAULT_CFG = Path(__file__).resolve().parents[2] / "configs" / "sim" / "parachute_provisional.yaml"


class FakeSim:
    """Minimal `sim`: time, vehicle state (NED, down positive), ground, constant ISA-like air."""

    def __init__(self, agl: float = 300.0, vz: float = 0.0, mass: float = 2.0) -> None:
        self.t = 0.0
        self.mass = mass
        self.vehicle = SimpleNamespace(s=SimpleNamespace(pos=(0.0, 0.0, -agl), vel=(0.0, 0.0, vz)),
                                       ground_down=lambda n, e, d=None: 0.0, on_ground=agl <= GEAR_HEIGHT_M)
        self.env = SimpleNamespace(air=lambda d: (101325.0, 288.15, RHO), wind_ned=lambda: (0.0, 0.0, 0.0))

    @property
    def agl(self) -> float:
        return -self.vehicle.s.pos[2]


def fly(chute: Parachute, sim: FakeSim, t_end: float, *, stage=None, on_step=None) -> list[dict]:
    """Point-mass descent: vehicle mass plus the load's added mass, gravity and the chute force.
    Ground at AGL 0 clamps the motion. `on_step(t)` runs before each step (e.g. requests)."""
    rows = []
    steps = round(t_end / DT)
    sim.t = 0.0
    if on_step is not None:
        on_step(0.0)  # hooks scheduled at t=0 run before the first step
    for i in range(1, steps + 1):
        t = round(i * DT, 6)
        sim.t = t
        if on_step is not None:
            on_step(t)
        if stage is not None:
            stage.update(sim, ActuatorFrame(time_us=round(t * 1e6), motor=(0.3, 0.3, 0.3, 0.3), armed=True,
                                            mode=0, status=0, q=(1, 0, 0, 0), pos_ned=(0, 0, 0), vel_ned=(0, 0, 0)), DT)
        load = chute.update(sim, DT)
        added = load.added_mass if load is not None else 0.0
        force = load.force_ned[2] if load is not None else 0.0
        if not sim.vehicle.on_ground:
            acc = force / (sim.mass + added) + G
            vz = sim.vehicle.s.vel[2] + acc * DT
            sim.vehicle.s.vel = (0.0, 0.0, vz)
            sim.vehicle.s.pos = (0.0, 0.0, sim.vehicle.s.pos[2] + vz * DT)
        if sim.agl <= GEAR_HEIGHT_M:  # gear contact, as in the real vehicle: origin stays above ground
            sim.vehicle.on_ground = True
            sim.vehicle.s.pos = (0.0, 0.0, -GEAR_HEIGHT_M)
            sim.vehicle.s.vel = (0.0, 0.0, 0.0)
        rows.append({"t": t, "vz": sim.vehicle.s.vel[2], "agl": sim.agl, "state": chute.state, "load": load})
    return rows


def arm(chute: Parachute, t: float = 0.0) -> None:
    assert chute.arm(t, by_h7=True, by_g474=True)


def event_names(chute: Parachute) -> list[str]:
    return [e["event"] for e in chute.events]


def event_time(chute: Parachute, name: str) -> float:
    return next(e["t"] for e in chute.events if e["event"] == name)


# ---------------------------------------------------------------- parameters
def test_provisional_config_loads_and_drives_canopy_area():
    p = ParachuteParams.load(DEFAULT_CFG)
    assert p.canopy_diameter_m == pytest.approx(1.5)
    assert p.area_m2 == pytest.approx(math.pi * 0.75 ** 2)
    assert p.cda_m2 == pytest.approx(0.8 * math.pi * 0.75 ** 2)
    assert p.trigger_latency_s == pytest.approx(0.1) and p.opening_time_s == pytest.approx(1.2)


def test_config_schema_is_checked(tmp_path):
    bad = tmp_path / "bad.yaml"
    bad.write_text("schema: wrong/1\n", encoding="utf-8")
    with pytest.raises(ValueError):
        ParachuteParams.load(bad)


# ---------------------------------------------------------------- arm and power
def test_single_mcu_cannot_arm():
    c = Parachute()
    assert c.arm(0.0, by_h7=True, by_g474=False) is False
    assert c.arm(0.0, by_h7=False, by_g474=True) is False
    assert c.state == SAFE
    assert [e["reason"] for e in c.events if e["event"] == "ARM_REJECTED"] == ["SINGLE_MCU", "SINGLE_MCU"]
    assert c.arm(0.1, by_h7=True, by_g474=True) is True
    assert c.state == ARMED


def test_unpowered_latch_is_unavailable_and_cannot_arm_or_deploy():
    c = Parachute(powered=False)
    assert c.state == UNAVAILABLE
    assert c.arm(0.0, by_h7=True, by_g474=True) is False
    assert c.request_deploy(0.0, "G474") is False
    assert c.state == UNAVAILABLE


def test_only_g474_can_disarm_the_retained_latch():
    c = Parachute()
    arm(c)
    assert c.disarm(1.0, by_g474=False) is False
    assert c.state == ARMED
    assert c.disarm(1.1, by_g474=True) is True
    assert c.state == SAFE


def test_g474_fault_notification_does_not_clear_retained_arm():
    c = Parachute()
    arm(c)
    c.notify_g474_fault(1.0, True)
    assert c.state == ARMED
    c.notify_g474_fault(1.5, False)
    assert c.state == ARMED


def test_power_loss_clears_arm_and_restore_is_safe_until_rearmed():
    c = Parachute()
    arm(c)
    c.power_loss(1.0)
    assert c.state == UNAVAILABLE
    assert c.request_deploy(1.1, "G474") is False
    c.power_restore(2.0)
    assert c.state == SAFE
    assert c.request_deploy(2.1, "G474") is False  # not armed after power cycle


# ---------------------------------------------------------------- H7 failover qualification
def test_h7_requests_need_a_qualified_g474_failure_for_50ms():
    c = Parachute()
    arm(c)
    assert c.request_deploy(1.0, "H7") is False           # G474 healthy
    c.notify_g474_fault(1.0, True)
    assert c.request_deploy(1.04, "H7") is False           # 40 ms: not qualified
    assert c.request_deploy(1.05, "H7") is True            # 50 ms: qualified
    assert c.state == DEPLOY_REQUESTED


def test_g474_can_deploy_alone_once_armed():
    c = Parachute()
    arm(c)
    assert c.request_deploy(1.0, "G474") is True
    assert c.state == DEPLOY_REQUESTED


def test_g474_request_refused_while_its_failed_latch_is_set():
    c = Parachute()
    arm(c)
    c.notify_g474_fault(0.0, True)  # G474 restart in progress: FAILED_A_N not healthy
    assert c.request_deploy(0.1, "G474") is False
    assert c.events[-1]["reason"] == "G474_FAILED_LATCH_SET"
    assert c.state == ARMED
    c.notify_g474_fault(0.2, False)  # healthy clear
    assert c.request_deploy(0.2, "G474") is True


def test_request_rejected_when_not_armed():
    c = Parachute()
    assert c.request_deploy(0.0, "G474") is False
    assert c.events[-1]["event"] == "DEPLOY_REJECTED" and c.events[-1]["reason"] == "STATE_SAFE"


# ---------------------------------------------------------------- deploy sequence and timing
def test_deploy_sequence_timing_latency_then_opening():
    c = Parachute()
    arm(c)
    sim = FakeSim(agl=300.0, vz=0.0)
    rows = fly(c, sim, 2.4, on_step=lambda t: c.request_deploy(1.0, "G474") if abs(t - 1.0) < 1e-9 else None)
    t_req = event_time(c, "DEPLOY_REQUESTED")
    t_rel = event_time(c, "PACK_RELEASED")
    t_full = event_time(c, "FULLY_INFLATED")
    assert t_req == pytest.approx(1.0, abs=1e-6)
    assert t_rel - t_req == pytest.approx(0.1, abs=0.002)
    assert t_full - t_rel == pytest.approx(1.2, abs=0.002)
    assert {r["state"] for r in rows if 1.0 < r["t"] < 1.09} == {DEPLOY_REQUESTED}
    assert c.state == DEPLOYED
    assert c.outcome == IN_ENVELOPE


def test_pack_release_adds_canopy_mass_only_after_release():
    c = Parachute()
    arm(c)
    sim = FakeSim(agl=300.0)
    rows = fly(c, sim, 0.5, on_step=lambda t: c.request_deploy(0.2, "G474") if abs(t - 0.2) < 1e-9 else None)
    assert all(r["load"] is None for r in rows if r["t"] < 0.29)
    released = [r for r in rows if r["load"] is not None]
    assert released and released[0]["load"].added_mass == pytest.approx(0.25)


def test_deploy_waits_for_motor_disarm_confirmation_stub():
    class SlowStage:
        motors_disabled = False

        def deploy_disarm(self, t):
            pass

    stage = SlowStage()
    c = Parachute(output_stage=stage)
    arm(c)
    sim = FakeSim(agl=300.0)

    def on_step(t):
        if abs(t - 0.0) < 1e-9:
            c.request_deploy(0.0, "G474")
        if abs(t - 0.5) < 1e-9:
            stage.motors_disabled = True

    fly(c, sim, 0.7, on_step=on_step)
    assert "DEPLOY_WAIT_MOTOR_DISARM" in event_names(c)
    assert event_time(c, "PACK_RELEASED") >= 0.5


def test_disarm_first_with_real_g474_stage():
    c = Parachute()
    stage = G474OutputStage(parachute=c)
    arm(c)
    sim = FakeSim(agl=300.0)
    rows = fly(c, sim, 0.3, stage=stage,
               on_step=lambda t: stage.request_chute_deploy(0.05) if abs(t - 0.05) < 1e-9 else None)
    names = sorted(stage.events + c.events, key=lambda e: e["t"])
    order = [e["event"] for e in names]
    assert order.index("MOTORS_DISARM_FOR_DEPLOY") < order.index("DEPLOY_REQUESTED") < order.index("PACK_RELEASED")
    assert "DEPLOY_WAIT_MOTOR_DISARM" not in order
    assert stage.motors_disabled is True
    assert rows[-1]["state"] in (DEPLOYING, DEPLOYED)


# ---------------------------------------------------------------- descent physics
def test_in_envelope_descent_converges_to_terminal_speed():
    c = Parachute()
    arm(c)
    sim = FakeSim(agl=300.0, vz=0.0, mass=2.0)
    # Released at t=0 from rest. Mass for the terminal balance includes the 0.25 kg canopy.
    rows = fly(c, sim, 9.0, on_step=lambda t: c.request_deploy(0.0, "G474") if abs(t) < 1e-9 else None)
    cda = ParachuteParams.load(DEFAULT_CFG).cda_m2
    v_term = math.sqrt(2 * (2.0 + 0.25) * G / (RHO * cda))
    assert rows[-1]["vz"] == pytest.approx(v_term, rel=0.02)
    assert c.outcome == IN_ENVELOPE
    assert rows[-1]["agl"] > 200


def test_too_low_deployment_is_classified_when_ground_comes_first():
    c = Parachute()
    arm(c)
    sim = FakeSim(agl=3.0, vz=5.0)
    fly(c, sim, 2.0, on_step=lambda t: c.request_deploy(0.0, "G474") if abs(t) < 1e-9 else None)
    assert c.outcome == TOO_LOW
    assert "GROUND_BEFORE_FULL_INFLATION" in event_names(c)
    assert event_time(c, "GROUND_BEFORE_FULL_INFLATION") < event_time(c, "PACK_RELEASED") + 1.2


def test_low_release_outside_envelope_when_ground_not_reached():
    c = Parachute()
    arm(c)
    sim = FakeSim(agl=10.0, vz=1.0)
    rows = fly(c, sim, 1.6, on_step=lambda t: c.request_deploy(0.0, "G474") if abs(t) < 1e-9 else None)
    assert c.outcome == OUTSIDE_ENVELOPE
    assert [e for e in c.events if e["event"] == "PACK_RELEASED"][0]["violations"] == ["MIN_HEIGHT"]
    assert rows[-1]["agl"] > 0 and c.state == DEPLOYED


def test_fast_descent_at_release_is_outside_envelope():
    c = Parachute()
    arm(c)
    sim = FakeSim(agl=200.0, vz=20.0)
    fly(c, sim, 1.5, on_step=lambda t: c.request_deploy(0.0, "G474") if abs(t) < 1e-9 else None)
    viol = [e for e in c.events if e["event"] == "PACK_RELEASED"][0]["violations"]
    assert "MAX_DESCENT_RATE" in viol
    assert c.outcome == OUTSIDE_ENVELOPE


# ---------------------------------------------------------------- failures
def test_servo_no_release_is_failed_with_no_drag():
    c = Parachute()
    c.inject_failure("SERVO_NO_RELEASE")
    arm(c)
    sim = FakeSim(agl=100.0, vz=0.0)
    rows = fly(c, sim, 1.0, on_step=lambda t: c.request_deploy(0.0, "G474") if abs(t) < 1e-9 else None)
    assert c.state == FAILED and c.outcome == "FAILED"
    assert all(r["load"] is None for r in rows)
    assert rows[-1]["vz"] == pytest.approx(G * 1.0, rel=0.01)  # free fall for 1 s after the 0.1 s latency


def test_fouled_canopy_is_failed_after_opening_time():
    c = Parachute()
    c.inject_failure("CANOPY_FOULED")
    arm(c)
    sim = FakeSim(agl=300.0)
    fly(c, sim, 1.5, on_step=lambda t: c.request_deploy(0.0, "G474") if abs(t) < 1e-9 else None)
    assert c.outcome == FAILED and c.state == FAILED
    assert c.status()["canopy_fraction"] == pytest.approx(0.1)


def test_pwm_open_circuit_blocks_request_and_fails_latch():
    c = Parachute()
    c.inject_failure("PWM_OPEN_CIRCUIT")
    arm(c)
    assert c.request_deploy(0.0, "G474") is False
    assert c.state == FAILED and c.outcome == "FAILED"


def test_unknown_failure_kind_rejected():
    with pytest.raises(ValueError):
        Parachute().inject_failure("PYRO_FIRE")


# ---------------------------------------------------------------- power loss during deployment
def test_power_loss_cancels_a_pending_request():
    c = Parachute()
    arm(c)
    sim = FakeSim(agl=300.0)
    fly(c, sim, 0.5, on_step=lambda t: (c.request_deploy(0.0, "G474") if abs(t) < 1e-9 else
                                        c.power_loss(0.05) if abs(t - 0.05) < 1e-9 else None))
    assert c.state == UNAVAILABLE
    assert "PACK_RELEASED" not in event_names(c)
    assert "DEPLOY_CANCELLED_POWER_LOSS" in event_names(c)


def test_power_loss_after_release_does_not_stop_mechanical_inflation():
    c = Parachute()
    arm(c)
    sim = FakeSim(agl=300.0)
    rows = fly(c, sim, 1.5, on_step=lambda t: (c.request_deploy(0.0, "G474") if abs(t) < 1e-9 else
                                               c.power_loss(0.2) if abs(t - 0.2) < 1e-9 else None))
    assert c.state == DEPLOYED
    assert rows[-1]["load"] is not None


def test_disarm_during_request_cancels_it():
    c = Parachute()
    arm(c)
    c.request_deploy(0.0, "G474")
    assert c.disarm(0.02, by_g474=True) is True
    assert c.state == SAFE
    assert "DEPLOY_CANCELLED_DISARM" in event_names(c)


def test_identical_runs_give_identical_traces():
    def run_once():
        c = Parachute()
        arm(c)
        rows = fly(c, FakeSim(agl=150.0, vz=2.0), 3.0,
                   on_step=lambda t: c.request_deploy(0.0, "G474") if abs(t) < 1e-9 else None)
        return rows[-1]["vz"], rows[-1]["agl"], [e["event"] for e in c.events]

    assert run_once() == run_once()
