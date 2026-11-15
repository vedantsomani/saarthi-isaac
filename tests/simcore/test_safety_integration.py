"""Full-loop integration: Saarthi firmware -> G474 functional output stage -> plant, with parachute."""
from __future__ import annotations

import math

import pytest

from saarthi.fcsim.wire import ARM, ARM_KEEP, MODE_ALT_HOLD, CommandFrame
from saarthi.simcore.parachute import DEPLOYED, FAILED, IN_ENVELOPE, OUTCOME_FAILED, TOO_LOW, Parachute
from saarthi.simcore.safety_mcu import G474OutputStage
from saarthi.simcore.sim import SimConfig, Simulation


def _climb(target_agl):
    def ctl(sim):
        if sim.step_index % 20:
            return
        t = sim.t
        agl = -sim.actuator.pos_ned[2] if sim.actuator else 0.0
        thr = 0.0 if t < 1.0 else (0.85 if agl < target_agl else 0.5)
        sim.set_command(CommandFrame(time_us=sim.time_us, arm=ARM if t > 0.5 else ARM_KEEP, mode=MODE_ALT_HOLD,
                                     sticks=(0, 0, 0, thr)))
    return ctl


def _sim(seed=4):
    stage = G474OutputStage(seed=seed)
    chute = Parachute(output_stage=stage)
    sim = Simulation(SimConfig(seed=seed), output_stage=stage, load_providers=[chute])
    return sim, stage, chute


def _fly_to(sim, agl, timeout=40.0):
    ctl = _climb(agl + 2.0)   # controller uses the baro-fused estimate; give it margin over the truth threshold
    while sim.t < timeout and -sim.vehicle.s.pos[2] < agl:
        ctl(sim)
        sim.step()
    assert -sim.vehicle.s.pos[2] >= agl, "did not reach test altitude"
    return ctl


def test_normal_flight_through_g474_stage():
    sim, stage, chute = _sim()
    ctl = _fly_to(sim, 4.0)
    sim.run(2.0, ctl)
    assert stage.status()["state"] == "NORMAL" and not stage.motors_disabled
    assert sim.actuator.armed and -sim.vehicle.s.pos[2] > 3.0


def test_h7_freeze_cuts_motors_then_in_envelope_parachute():
    sim, stage, chute = _sim()
    ctl = _fly_to(sim, 30.0)
    assert chute.arm(sim.t, by_h7=True, by_g474=True)
    t_freeze = sim.t
    stage.inject_h7_freeze(t_freeze)
    detected = None
    while sim.t < t_freeze + 1.0:
        ctl(sim)
        sim.step()
        if detected is None and stage.motors_disabled:
            detected = sim.t
    assert detected is not None and detected - t_freeze <= 0.2   # documented-class heartbeat timeout
    assert sum(sim.esc[0]) == 0.0
    # The deployment decision on H7 loss is unspecified in the design (auto-deploy PROVISIONAL, off);
    # the test plays the G474-owned decision explicitly.
    assert chute.request_deploy(sim.t, "G474")
    v_samples = []
    while sim.t < t_freeze + 25 and not sim.vehicle.on_ground:
        sim.step()
        if chute.state == DEPLOYED:
            v_samples.append(sim.vehicle.s.vel[2])
    assert chute.outcome == IN_ENVELOPE and chute.state == DEPLOYED
    _, _, rho = sim.env.air(sim.vehicle.s.pos[2])
    terminal = math.sqrt(2 * (sim.params.mass) * 9.80665 / (rho * chute.p.cda_m2))
    assert v_samples[-1] == pytest.approx(terminal, rel=0.15)
    landing = [e for e in sim.vehicle.events if e["event"] in ("touchdown", "hard_landing")][-1]
    # With the PROVISIONAL 1.5 m canopy the touchdown is ~6 m/s: logged as a hard landing, not a safe one.
    assert landing["vertical_speed_mps"] > 4.0


def _late(agl, seed):
    sim, stage, chute = _sim(seed=seed)
    ctl = _fly_to(sim, agl)
    chute.arm(sim.t, True, True)
    stage.inject_h7_freeze(sim.t)
    sim.run(0.3, ctl)
    chute.request_deploy(sim.t, "G474")
    while sim.t < 40 and not sim.vehicle.on_ground:
        sim.step()
    return chute


def test_late_deployment_ground_before_inflation_is_too_low():
    chute = _late(4.0, seed=5)
    assert chute.outcome == TOO_LOW and chute.state != DEPLOYED


def test_release_below_envelope_floor_is_flagged_even_if_canopy_opens():
    chute = _late(9.0, seed=5)
    assert chute.outcome == "OUTSIDE_ENVELOPE" and chute.state == DEPLOYED


def test_release_failure_free_fall():
    sim, stage, chute = _sim(seed=6)
    ctl = _fly_to(sim, 25.0)
    chute.arm(sim.t, True, True)
    chute.inject_failure("SERVO_NO_RELEASE")
    stage.inject_h7_freeze(sim.t)
    sim.run(0.3, ctl)
    chute.request_deploy(sim.t, "G474")
    while sim.t < 60 and not sim.vehicle.on_ground:
        sim.step()
    assert chute.outcome == OUTCOME_FAILED and chute.state == FAILED
    impact = [e for e in sim.vehicle.events if e["event"] in ("touchdown", "hard_landing")][-1]
    # Vertical quadratic body drag (provisional 0.25 N/(m/s)^2) limits free fall to ~11.4 m/s.
    assert impact["event"] == "hard_landing" and impact["vertical_speed_mps"] > 8.0


def test_single_mcu_cannot_arm_parachute():
    sim, stage, chute = _sim()
    assert not chute.arm(0.0, by_h7=True, by_g474=False)
    assert not chute.arm(0.0, by_h7=False, by_g474=True)

