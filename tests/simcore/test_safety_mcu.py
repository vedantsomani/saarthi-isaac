"""G474 output-stage tests. No full Simulation: a small fake `sim` supplies t and the vehicle flag."""
from __future__ import annotations

from types import SimpleNamespace

import pytest

from saarthi.fcsim.wire import ActuatorFrame
from saarthi.simcore.parachute import ARMED, DEPLOY_REQUESTED, DEPLOYING, Parachute
from saarthi.simcore.safety_mcu import (
    DEPLOY_LOCKED, FAILSAFE_MOTORS_OFF, FAILSAFE_REARM_WAIT, FREEZE_REPEAT, FREEZE_SILENT,
    G474_RESET, H7_STALE, NORMAL, STATES, G474OutputStage,
)

DT = 0.001
ZERO = (0.0, 0.0, 0.0, 0.0)


class FakeSim:
    def __init__(self, on_ground: bool = False) -> None:
        self.t = 0.0
        self.vehicle = SimpleNamespace(on_ground=on_ground, s=SimpleNamespace(pos=(0.0, 0.0, -10.0), vel=(0.0, 0.0, 0.0)),
                                       ground_down=lambda n, e, d=None: 0.0)
        self.env = SimpleNamespace(air=lambda d: (101325.0, 288.15, 1.225), wind_ned=lambda: (0.0, 0.0, 0.0))


def h7_frame(t: float, motor=(0.3, 0.3, 0.3, 0.3), armed=True) -> ActuatorFrame:
    return ActuatorFrame(time_us=round(t * 1e6), motor=tuple(motor), armed=armed, mode=0, status=0,
                         q=(1.0, 0.0, 0.0, 0.0), pos_ned=(0.0, 0.0, 0.0), vel_ned=(0.0, 0.0, 0.0))


def run(stage: G474OutputStage, sim: FakeSim, t_end: float, frame_at, parachute: Parachute | None = None,
        t_start: float = 0.0):
    """Advance the stage in 1 ms steps. `frame_at(t)` returns a fresh H7 frame (or None)."""
    trace = []
    steps = round((t_end - t_start) / DT)
    for i in range(1, steps + 1):
        t = round(t_start + i * DT, 6)
        sim.t = t
        out = stage.update(sim, frame_at(t), DT)
        if parachute is not None:
            parachute.update(sim, DT)
        trace.append((t, out, stage._state))
    return trace


def live(armed_fn=lambda t: True, motor=(0.3, 0.3, 0.3, 0.3)):
    return lambda t: h7_frame(t, motor=motor, armed=armed_fn(t))


def state_at(trace, t):
    return min(trace, key=lambda row: abs(row[0] - t))[2]


def first_time_in(trace, state, after=0.0):
    for t, _, s in trace:
        if s == state and t >= after:
            return t
    return None


def events_named(stage, name):
    return [e for e in stage.events if e["event"] == name]


# ---------------------------------------------------------------- normal operation
def test_normal_passthrough_follows_h7_request_and_reports_owner():
    stage = G474OutputStage()
    sim = FakeSim()
    trace = run(stage, sim, 0.05, live(), t_start=0.0)
    motors, armed = trace[-1][1]
    assert motors == pytest.approx((0.3, 0.3, 0.3, 0.3))
    assert armed is True
    assert trace[-1][2] == NORMAL
    st = stage.status()
    assert st["esc_owner"] == "G474"
    assert st["outputs"]["out_oe_n"] is False
    assert st["heartbeat_age_s"] is not None and st["heartbeat_age_s"] <= 0.002
    assert st["counters"]["frames_accepted"] > 40
    assert all(s in STATES for _, _, s in trace)


def test_h7_disarmed_request_gives_zero_motors():
    stage = G474OutputStage()
    sim = FakeSim()
    trace = run(stage, sim, 0.02, live(armed_fn=lambda t: False))
    assert trace[-1][1] == (ZERO, False)
    assert stage.status()["outputs"]["out_oe_n"] is True


def test_motor_request_is_clipped_to_unit_range():
    stage = G474OutputStage()
    sim = FakeSim()
    trace = run(stage, sim, 0.01, live(motor=(1.7, -0.2, 0.5, 2.0)))
    assert trace[-1][1][0] == pytest.approx((1.0, 0.0, 0.5, 1.0))


def test_no_heartbeat_at_boot_keeps_motors_off_until_first_valid_frame():
    stage = G474OutputStage()
    sim = FakeSim()
    trace = run(stage, sim, 0.01, lambda t: None)
    assert trace[-1][1] == (ZERO, False)
    assert trace[-1][2] == FAILSAFE_MOTORS_OFF
    # Power-on needs no disarm/arm sequence, only a valid heartbeat (PROVISIONAL).
    assert stage.status()["fault_latches"]["rearm_required"] is False
    trace = run(stage, sim, 0.02, live(), t_start=0.01)
    assert trace[-1][2] == NORMAL and trace[-1][1][1] is True


# ---------------------------------------------------------------- H7 freeze
def test_h7_freeze_repeat_holds_then_fails_safe_within_timeout():
    stage = G474OutputStage(h7_timeout_s=0.1, stale_limit_s=0.02)
    stage.inject_h7_freeze(0.2, mode=FREEZE_REPEAT)
    sim = FakeSim()
    trace = run(stage, sim, 0.5, live())
    # Within the freeze, the last command is held while the heartbeat is only stale.
    assert state_at(trace, 0.235) == H7_STALE
    assert trace[int(0.25 / DT) - 1][1][1] is True
    t_fail = first_time_in(trace, FAILSAFE_MOTORS_OFF, after=0.2)
    assert t_fail is not None
    # Documented response in this model: motors disarmed once the 100 ms H7 timeout expires.
    assert 0.2 + 0.1 <= t_fail <= 0.2 + 0.1 + 0.003
    assert trace[-1][1] == (ZERO, False)
    dup = [e for e in stage.events if e["event"] == "STALE_COMMAND_REJECTED"]
    assert dup and dup[0]["reason"] == "DUPLICATE_OR_REORDERED"
    assert stage.counters["frames_rejected_duplicate"] > 50


def test_h7_freeze_silent_fails_safe_within_timeout():
    stage = G474OutputStage(h7_timeout_s=0.1)
    stage.inject_h7_freeze(0.2, mode=FREEZE_SILENT)
    trace = run(stage, sim := FakeSim(), 0.5, live())
    t_fail = first_time_in(trace, FAILSAFE_MOTORS_OFF, after=0.2)
    assert 0.2 + 0.1 <= t_fail <= 0.2 + 0.1 + 0.003
    assert stage.counters["frames_rejected_duplicate"] == 0


def test_freeze_on_ground_disarms_without_chute_decision():
    parachute = Parachute()
    stage = G474OutputStage(parachute=parachute)
    stage.inject_h7_freeze(0.2)
    run(stage, FakeSim(on_ground=True), 0.5, live())
    assert events_named(stage, "GROUND_DISARM_ON_H7_LOSS")
    assert not events_named(stage, "CHUTE_DECISION")
    assert parachute.state != DEPLOY_REQUESTED


# ---------------------------------------------------------------- H7 reset and link loss
def test_h7_reset_shorter_than_timeout_holds_then_resumes_normal():
    stage = G474OutputStage(h7_timeout_s=0.1)
    stage.inject_h7_reset(0.2, 0.05)
    trace = run(stage, FakeSim(), 0.4, live())
    states = {s for t, _, s in trace if 0.235 <= t < 0.25}
    assert H7_STALE in states
    assert FAILSAFE_MOTORS_OFF not in {s for t, _, s in trace if t > 0.05}
    assert all(out == ((0.3, 0.3, 0.3, 0.3), True) for t, out, _ in trace if 0.2 < t < 0.25)
    assert trace[-1][2] == NORMAL
    assert events_named(stage, "H7_RESET_START") and events_named(stage, "H7_RESET_END")


def test_h7_reset_longer_than_timeout_requires_disarm_then_rearm():
    stage = G474OutputStage(h7_timeout_s=0.1)
    stage.inject_h7_reset(0.2, 0.3)

    def armed(t):  # H7 comes back armed, disarms at 0.6..0.62, then re-arms
        return not (0.6 <= t < 0.62)

    trace = run(stage, FakeSim(), 0.9, live(armed_fn=armed))
    assert first_time_in(trace, FAILSAFE_MOTORS_OFF, after=0.2) is not None
    waiting = [t for t, _, s in trace if s == FAILSAFE_REARM_WAIT]
    assert waiting, "fresh heartbeat after failsafe must enter the rearm wait"
    # Still armed by H7 at 0.55 s, so the rearm wait has not cleared yet.
    assert all(out == (ZERO, False) for t, out, _ in trace if 0.5 < t < 0.6)
    # After the disarm-then-arm sequence the outputs come back.
    assert trace[-1][2] == NORMAL
    assert trace[-1][1][1] is True
    assert events_named(stage, "H7_REARM_ACCEPTED")


def test_link_loss_within_timeout_is_stale_not_failsafe():
    stage = G474OutputStage(h7_timeout_s=0.1, stale_limit_s=0.02)
    stage.inject_link_loss(0.2, 0.25)
    trace = run(stage, FakeSim(), 0.4, live())
    assert H7_STALE in {s for _, _, s in trace}
    assert FAILSAFE_MOTORS_OFF not in {s for t, _, s in trace if t > 0.05}
    assert stage.counters["frames_lost"] >= 49
    assert trace[-1][2] == NORMAL


def test_link_loss_beyond_timeout_fails_safe():
    stage = G474OutputStage(h7_timeout_s=0.1)
    stage.inject_link_loss(0.2, 0.4)
    trace = run(stage, FakeSim(), 0.6, live())
    assert first_time_in(trace, FAILSAFE_MOTORS_OFF, after=0.2) is not None
    assert events_named(stage, "LINK_LOSS_START")


# ---------------------------------------------------------------- stale commands
def test_stale_and_duplicate_commands_are_rejected_without_changing_outputs():
    stage = G474OutputStage(stale_limit_s=0.02)
    sim = FakeSim()
    # A frame stamped 50 ms before its arrival, with a very different motor request, replaces the
    # live frame at t=0.3 only. Live H7 frames continue before and after.
    stale = ActuatorFrame(time_us=250_000, motor=(0.9, 0.9, 0.9, 0.9), armed=True, mode=0, status=0,
                          q=(1.0, 0.0, 0.0, 0.0), pos_ned=(0.0, 0.0, 0.0), vel_ned=(0.0, 0.0, 0.0))
    trace = run(stage, sim, 0.4, lambda t: stale if abs(t - 0.3) < 1e-9 else h7_frame(t))
    # time_us older than the last accepted frame: rejected as reordered, not used.
    assert stage.counters["frames_rejected_duplicate"] == 1
    reasons = [e["reason"] for e in events_named(stage, "STALE_COMMAND_REJECTED")]
    assert reasons == ["DUPLICATE_OR_REORDERED"]
    assert all(out[0] == pytest.approx((0.3, 0.3, 0.3, 0.3)) for t, out, _ in trace if t > 0.01)


def test_frames_older_than_stale_limit_at_arrival_are_rejected():
    # 25 ms link delay with a 20 ms stale limit: every command arrives too old, none is accepted.
    stage = G474OutputStage(link_delay_ticks=25, stale_limit_s=0.02, h7_timeout_s=0.1)
    trace = run(stage, FakeSim(), 0.2, live())
    assert stage.counters["frames_accepted"] == 0
    assert stage.counters["frames_rejected_stale"] > 100
    assert {e["reason"] for e in events_named(stage, "STALE_COMMAND_REJECTED")} == {"AGED_AT_ARRIVAL"}
    assert trace[-1][2] == FAILSAFE_MOTORS_OFF and trace[-1][1] == (ZERO, False)


# ---------------------------------------------------------------- G474 reset and halt
def test_g474_reset_drops_outputs_latches_fault_and_clears_after_restart():
    parachute = Parachute()
    stage = G474OutputStage(parachute=parachute, g474_clear_delay_s=0.1)
    stage.inject_g474_reset(0.2, 0.1)
    sim = FakeSim()
    trace = run(stage, sim, 0.35, live())
    during = [out for t, out, s in trace if 0.2 <= t < 0.3]
    assert all(out == (ZERO, False) for out in during)
    assert all(s == G474_RESET for t, _, s in trace if 0.2 <= t < 0.3)
    assert events_named(stage, "WDO_LOW_G474_RESET")
    assert stage.status()["fault_latches"]["wdo_fault"] is True
    trace += run(stage, sim, 0.5, live(), t_start=0.35)
    # Latch clears 100 ms after restart (PROVISIONAL), not at restart.
    assert stage.status()["fault_latches"]["wdo_fault"] is False
    cleared = events_named(stage, "WDO_FAULT_CLEARED")
    assert cleared and 0.3 + 0.1 <= cleared[0]["t"] <= 0.3 + 0.1 + 0.002
    assert parachute.status()["events"]  # FAILED latch notification reached the parachute
    assert any(e["event"] == "G474_FAILED_LATCH_SET" for e in parachute.events)
    assert any(e["event"] == "G474_FAILED_LATCH_CLEAR" for e in parachute.events)


def test_g474_restart_keeps_motors_disarmed_until_h7_rearm():
    stage = G474OutputStage()
    stage.inject_g474_reset(0.2, 0.05)
    trace = run(stage, FakeSim(), 0.5, live())  # H7 never disarms
    assert all(out == (ZERO, False) for t, out, _ in trace if t > 0.26)
    assert trace[-1][2] == FAILSAFE_REARM_WAIT


def test_short_g474_halt_holds_outputs_without_watchdog_trip():
    stage = G474OutputStage(wdo_timeout_s=0.2)
    stage.inject_g474_halt(0.2, 0.1)
    trace = run(stage, FakeSim(), 0.4, live())
    held = [out for t, out, _ in trace if 0.2 <= t < 0.3]
    assert all(out == ((0.3, 0.3, 0.3, 0.3), True) for out in held)
    assert not events_named(stage, "WDO_LOW_G474_RESET")


def test_long_g474_halt_trips_watchdog_after_documented_200ms():
    stage = G474OutputStage(wdo_timeout_s=0.2)
    stage.inject_g474_halt(0.2, 0.5)
    trace = run(stage, FakeSim(), 0.5, live())
    trips = events_named(stage, "WDO_LOW_G474_RESET")
    assert trips and abs(trips[0]["t"] - 0.4) <= 0.002
    assert [out for t, out, s in trace if 0.45 < t < 0.65][0] == (ZERO, False)


# ---------------------------------------------------------------- deploy interaction
def test_chute_deploy_drops_motor_arm_before_release():
    """Motors must be zero on every step from the request until the pack is released."""
    parachute = Parachute()
    stage = G474OutputStage(parachute=parachute)
    sim = FakeSim()
    run(stage, sim, 0.05, live())
    assert parachute.arm(0.05, by_h7=True, by_g474=True)
    run(stage, sim, 0.1, live(), t_start=0.05)
    assert stage.request_chute_deploy(0.1) is True
    trace = []
    for i in range(1, 201):
        t = round(0.1 + i * DT, 6)
        sim.t = t
        out = stage.update(sim, h7_frame(t), DT)
        parachute.update(sim, DT)
        trace.append((t, out, parachute.state, parachute.outcome))
    released = next(t for t, _, st, _ in trace if st == "DEPLOYING")
    assert all(out == (ZERO, False) for t, out, _, _ in trace if t <= released + 1e-9)
    assert released - 0.1 == pytest.approx(0.1, abs=0.002)  # trigger latency after the request
    order = [e["event"] for e in sorted(stage.events + parachute.events, key=lambda e: e["t"])]
    assert order.index("MOTORS_DISARM_FOR_DEPLOY") < order.index("DEPLOY_REQUESTED") < order.index("PACK_RELEASED")
    assert "DEPLOY_WAIT_MOTOR_DISARM" not in order


def test_refused_chute_request_does_not_latch_motors():
    parachute = Parachute()  # not armed
    stage = G474OutputStage(parachute=parachute)
    run(stage, FakeSim(), 0.05, live())
    assert stage.request_chute_deploy(0.05) is False
    assert stage.motors_disabled is False
    assert not events_named(stage, "MOTORS_DISARM_FOR_DEPLOY")
    run(stage, FakeSim(), 0.1, live(), t_start=0.05)
    assert stage._state == NORMAL


def test_chute_request_refused_while_g474_is_in_reset_or_halted():
    parachute = Parachute()
    stage = G474OutputStage(parachute=parachute)
    sim = FakeSim()
    run(stage, sim, 0.05, live())
    parachute.arm(0.05, by_h7=True, by_g474=True)
    stage.inject_g474_reset(0.1, 0.1)
    run(stage, sim, 0.15, live(), t_start=0.05)
    assert stage.request_chute_deploy(0.15) is False
    assert events_named(stage, "DEPLOY_REFUSED_G474_DOWN")
    assert stage.motors_disabled is True  # outputs off by reset, but no deploy lock taken
    assert not events_named(stage, "MOTORS_DISARM_FOR_DEPLOY")
    assert parachute.state == ARMED


def test_g474_request_refused_during_failed_latch_after_restart():
    parachute = Parachute()
    stage = G474OutputStage(parachute=parachute, g474_clear_delay_s=0.1)
    sim = FakeSim()
    run(stage, sim, 0.05, live())
    parachute.arm(0.05, by_h7=True, by_g474=True)
    stage.inject_g474_reset(0.1, 0.05)
    run(stage, sim, 0.2, live(), t_start=0.05)  # restarted at 0.15; latch clears at 0.25
    assert stage.status()["fault_latches"]["wdo_fault"] is True
    assert stage.request_chute_deploy(0.2) is False
    assert parachute.events[-1]["reason"] == "G474_FAILED_LATCH_SET"
    assert not events_named(stage, "MOTORS_DISARM_FOR_DEPLOY")


def test_g474_restart_is_not_treated_as_h7_loss_for_the_chute():
    parachute = Parachute()
    stage = G474OutputStage(parachute=parachute, h7_loss_chute_deploy=True)
    sim = FakeSim(on_ground=False)
    run(stage, sim, 0.05, live())
    parachute.arm(0.05, by_h7=True, by_g474=True)
    stage.inject_g474_reset(0.1, 0.05)  # H7 stays live throughout
    run(stage, sim, 0.4, live(), parachute=parachute, t_start=0.05)
    assert not events_named(stage, "CHUTE_DECISION")
    assert parachute.state == ARMED
    assert stage.status()["state"] == FAILSAFE_REARM_WAIT  # H7 never disarmed: rearm still pending


def test_motor_lock_persists_after_a_cancelled_request_provisional():
    parachute = Parachute()
    stage = G474OutputStage(parachute=parachute)
    sim = FakeSim()
    run(stage, sim, 0.05, live())
    parachute.arm(0.05, by_h7=True, by_g474=True)
    assert stage.request_chute_deploy(0.05) is True
    parachute.disarm(0.06, by_g474=True)  # cancels the pending request
    run(stage, sim, 0.2, live(), t_start=0.05)
    assert parachute.state == "SAFE"
    assert stage.motors_disabled is True  # PROVISIONAL: lock stays latched for the rest of flight
    assert stage.status()["state"] == DEPLOY_LOCKED


def test_deploy_lock_survives_h7_recovery_and_keeps_motors_off():
    parachute = Parachute()
    stage = G474OutputStage(parachute=parachute)
    sim = FakeSim()
    run(stage, sim, 0.05, live())
    parachute.arm(0.05, by_h7=True, by_g474=True)
    stage.request_chute_deploy(0.05)
    trace = run(stage, sim, 0.3, live(), t_start=0.05)  # H7 keeps requesting armed motors
    assert trace[-1][2] == DEPLOY_LOCKED
    assert trace[-1][1] == (ZERO, False)


def test_airborne_h7_loss_default_is_no_auto_deploy_provisional():
    parachute = Parachute()
    stage = G474OutputStage(parachute=parachute)  # h7_loss_chute_deploy defaults to False
    sim = FakeSim(on_ground=False)
    run(stage, sim, 0.05, live())
    parachute.arm(0.05, by_h7=True, by_g474=True)
    stage.inject_h7_freeze(0.1, mode=FREEZE_SILENT)
    trace = run(stage, sim, 0.4, live(), parachute=parachute, t_start=0.05)
    decisions = events_named(stage, "CHUTE_DECISION")
    assert decisions and decisions[0]["decision"] == "NO_DEPLOY" and decisions[0]["provisional"] is True
    assert parachute.state == ARMED
    assert trace[-1][2] == FAILSAFE_MOTORS_OFF


def test_airborne_h7_loss_with_deploy_flag_requests_chute_through_g474():
    parachute = Parachute()
    stage = G474OutputStage(parachute=parachute, h7_loss_chute_deploy=True)
    sim = FakeSim(on_ground=False)
    run(stage, sim, 0.05, live())
    parachute.arm(0.05, by_h7=True, by_g474=True)
    stage.inject_h7_freeze(0.1, mode=FREEZE_SILENT)
    trace = run(stage, sim, 0.4, live(), parachute=parachute, t_start=0.05)
    assert events_named(stage, "CHUTE_DECISION")[0]["decision"] == "DEPLOY_ON_H7_LOSS"
    assert trace[-1][2] == DEPLOY_LOCKED
    assert parachute.state in (DEPLOY_REQUESTED, DEPLOYING, "DEPLOYED")
    assert parachute._request_source == "G474"


def test_seeded_message_loss_is_deterministic():
    def counts(seed):
        stage = G474OutputStage(loss_probability=0.3, seed=seed)
        run(stage, FakeSim(), 0.3, live())
        return dict(stage.counters)

    assert counts(7) == counts(7)
    assert counts(7)["frames_lost"] > 0
    assert counts(7) != counts(8)


def test_status_exposes_states_ages_latches_and_timed_events():
    stage = G474OutputStage()
    stage.inject_h7_freeze(0.1, mode=FREEZE_SILENT)
    run(stage, FakeSim(), 0.3, live())
    st = stage.status()
    assert st["state"] in STATES
    assert st["heartbeat_age_s"] is not None
    assert set(st["fault_latches"]) >= {"wdo_fault", "g474_failed", "deploy_lock", "rearm_required"}
    assert all("t" in e and "event" in e for e in st["events"])
    assert any(e["event"] == "H7_FREEZE_START" for e in st["events"])
