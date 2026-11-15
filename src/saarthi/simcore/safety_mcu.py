"""Functional model of the STM32G474 safety/IO MCU output chain (H7 request -> G474 -> ESCs).

Integration level: functional model of main/safety MCU interaction, not cycle-accurate
emulation; not HIL. Timing values not stated in the project documents are PROVISIONAL and
are labelled as such in code, configuration and docs/sim/SAFETY_MODELS.md.

Documented anchors (saarthi-v1-pcb docs, see docs/sim/SAFETY_MODELS.md for the full table):
  * G474 owns all actuator outputs; H7 sends motor requests over the H7<->G474 link (SPEC s.2).
  * OUT_OE_N = NOT(ARM AND WDO AND CORE_PRESENT) (D74, D476, D481); any G474 reset pulls WDO low
    and disables outputs (D90); TPS3431 CWD preset 200 ms (D74, P21_bench_additions).
  * H7 heartbeat is a separate pin (D72, D464 R4635). Loss of heartbeat edges or a stuck chip
    select for longer than the G474 link timeout is "H7 lost" (reports/D463/firmware_requirements.md FW-3).
  * FW-3 on "H7 lost": disarmed -> refuse arming; armed on ground -> disarm; airborne -> run the
    G474-owned failsafe (content not specified; PROVISIONAL here).
  * G474 link frames carry CRC and a sequence counter (FW-3). The CRC is outside this model;
    the frame time_us stands in for the sequence counter (PROVISIONAL).
  * Restart firmware keeps motor ARM low until recovery completes (P2_parachute.md).
  * After a deployment decision G474 drops motor ARM first, then fires (P2_parachute.md, D200).

States (names are the public contract of this model):
  NORMAL                H7 heartbeat fresh; outputs follow the H7 request.
  H7_STALE              heartbeat older than stale limit, within H7 timeout; holds last command (PROVISIONAL).
  FAILSAFE_MOTORS_OFF   heartbeat older than H7 timeout or never seen; motors disarmed (PROVISIONAL).
  FAILSAFE_REARM_WAIT   fresh heartbeat again; motors stay disarmed until H7 disarm then arm (PROVISIONAL).
  G474_RESET            G474 in reset or after a watchdog trip; outputs disabled, WDO low (D90).
  DEPLOY_LOCKED         chute deployment commanded; motor ARM latched low for the rest of flight (D200, D481).
"""
from __future__ import annotations

from collections import deque
from dataclasses import dataclass
import random

NORMAL = "NORMAL"
H7_STALE = "H7_STALE"
FAILSAFE_MOTORS_OFF = "FAILSAFE_MOTORS_OFF"
FAILSAFE_REARM_WAIT = "FAILSAFE_REARM_WAIT"
G474_RESET = "G474_RESET"
DEPLOY_LOCKED = "DEPLOY_LOCKED"
STATES = (NORMAL, H7_STALE, FAILSAFE_MOTORS_OFF, FAILSAFE_REARM_WAIT, G474_RESET, DEPLOY_LOCKED)

FREEZE_REPEAT = "REPEAT_LAST"   # H7 keeps re-sending its last frame with a frozen time_us
FREEZE_SILENT = "SILENT"        # H7 sends nothing after the freeze

# Documented watchdog interval: TPS3431 CWD preset 200 ms (D74; P21_bench_additions).
WDO_TIMEOUT_DOCUMENTED_S = 0.2


@dataclass(frozen=True)
class _Window:
    t0: float
    t1: float

    def active(self, t: float) -> bool:
        return self.t0 <= t < self.t1


def _in(windows: list[_Window], t: float) -> bool:
    return any(w.active(t) for w in windows)


class G474OutputStage:
    """Output-stage interface: `update(sim, actuator, dt) -> (motors4, armed)`, `status() -> dict`.

    Only this object drives the ESCs. Arguments are injected by the caller; no wall clock.
    All times are simulation seconds read from `sim.t`.

    PROVISIONAL defaults (not stated in the documents): link delay 1 control tick, stale limit
    20 ms, H7 heartbeat timeout 100 ms, G474 restart clear delay 100 ms, no automatic chute
    decision on H7 loss (`h7_loss_chute_deploy=False`).
    """

    name = "G474_FUNCTIONAL_MODEL (PROVISIONAL timing)"
    esc_owner = "G474"

    def __init__(self, *, link_delay_ticks: int = 1, control_period_s: float = 0.001,
                 loss_probability: float = 0.0, seed: int = 1,
                 stale_limit_s: float = 0.02, h7_timeout_s: float = 0.1,
                 wdo_timeout_s: float = WDO_TIMEOUT_DOCUMENTED_S, g474_clear_delay_s: float = 0.1,
                 h7_loss_chute_deploy: bool = False, parachute=None) -> None:
        if link_delay_ticks < 0 or control_period_s <= 0:
            raise ValueError("link delay must be >= 0 ticks and control period > 0")
        if not 0.0 <= loss_probability < 1.0:
            raise ValueError("loss probability must be in [0, 1)")
        if not 0 < stale_limit_s < h7_timeout_s:
            raise ValueError("require 0 < stale_limit_s < h7_timeout_s")
        self.link_delay_s = link_delay_ticks * control_period_s
        self.loss_probability = loss_probability
        self._rng = random.Random(seed)
        self.stale_limit_s = stale_limit_s
        self.h7_timeout_s = h7_timeout_s
        self.wdo_timeout_s = wdo_timeout_s
        self.g474_clear_delay_s = g474_clear_delay_s
        self.h7_loss_chute_deploy = h7_loss_chute_deploy
        self.parachute = parachute
        if parachute is not None and getattr(parachute, "output_stage", None) is None:
            parachute.output_stage = self

        self._h7_reset: list[_Window] = []
        self._link_loss: list[_Window] = []
        self._g474_down: list[_Window] = []
        self._g474_hold: list[_Window] = []
        self._freeze: tuple[float, str] | None = None
        self._frozen_frame = None
        self._frozen_active = False

        self._seen = None
        self._last_generated = None
        self._queue: deque = deque()
        self._last_time_us: int | None = None
        self._hb_t: float | None = None
        self._cmd: tuple | None = None
        self._cmd_t: float | None = None
        self._stale_episode = False

        self._state = FAILSAFE_MOTORS_OFF
        # PROVISIONAL: power-on needs no rearm sequence, only a valid heartbeat. Rearm is required
        # after a G474 restart or after an H7 heartbeat loss (P2_parachute.md restart rule).
        self._rearm_required = False
        self._rearm_low_seen = False
        self._deploy_lock = False
        self._wdo_fault = False
        self._clear_at: float | None = None
        self._was_down = False
        self._flags: dict[str, bool] = {}
        self._out_oe_n = True
        self._last_out = ((0.0, 0.0, 0.0, 0.0), False)
        self._h7_link = "RUN"
        self._now = 0.0
        self.events: list[dict] = []
        self.counters = {"frames_sent": 0, "frames_lost": 0, "frames_accepted": 0,
                         "frames_rejected_stale": 0, "frames_rejected_duplicate": 0}

    # ------------------------------------------------------------ injections
    def inject_h7_freeze(self, t: float, mode: str = FREEZE_REPEAT) -> None:
        """From time t the H7 stops producing new data. REPEAT_LAST re-sends the last frame
        with its old time_us; SILENT sends nothing. Heartbeat does not advance in either case."""
        if mode not in (FREEZE_REPEAT, FREEZE_SILENT):
            raise ValueError(f"unknown freeze mode {mode!r}")
        self._freeze = (float(t), mode)

    def inject_h7_reset(self, t: float, duration: float) -> None:
        """H7 outputs nothing on the link for [t, t+duration). Firmware resumes afterwards."""
        self._h7_reset.append(_Window(float(t), float(t) + float(duration)))

    def inject_link_loss(self, t0: float, t1: float) -> None:
        """Frames produced by H7 in [t0, t1) never reach G474 (H7 itself keeps running)."""
        self._link_loss.append(_Window(float(t0), float(t1)))

    def inject_g474_reset(self, t: float, duration: float) -> None:
        """G474 reset for `duration`. WDO goes low at once (D90), outputs are disabled, RAM state
        (heartbeat, command, rearm progress) is lost. The WDO fault latch is set and is cleared
        by a healthy G474 after g474_clear_delay_s (D200, P2_parachute.md)."""
        self._g474_down.append(_Window(float(t), float(t) + float(duration)))

    def inject_g474_halt(self, t: float, duration: float) -> None:
        """G474 stops servicing the TPS3431. Outputs hold for min(duration, wdo_timeout); if the
        halt outlasts the watchdog, WDO trips at t+wdo_timeout (D74) and G474 resets at the end."""
        t, d = float(t), float(duration)
        self._g474_hold.append(_Window(t, t + min(d, self.wdo_timeout_s)))
        if d > self.wdo_timeout_s:
            self._g474_down.append(_Window(t + self.wdo_timeout_s, t + d))

    # ------------------------------------------------------------ chute interface
    @property
    def motors_disabled(self) -> bool:
        """True when OUT_OE_N is high or the deploy interlock has latched motor ARM low."""
        return self._out_oe_n or self._deploy_lock

    def deploy_disarm(self, t: float) -> None:
        """Called by Parachute.request_deploy when a request is accepted. Drops motor ARM and latches
        it low (PROVISIONAL: for the rest of flight, including after a cancelled request), before
        FIRE (P2_parachute.md, D200, D481). Not called on a refused request."""
        if not self._deploy_lock:
            self._deploy_lock = True
            self._event(t, "MOTORS_DISARM_FOR_DEPLOY")

    def request_chute_deploy(self, t: float) -> bool:
        """G474-owned deployment command. Refused while G474 is in reset or halted. Otherwise the
        parachute decides; it disarms motors through deploy_disarm only if it accepts the request."""
        if self.parachute is None:
            return False
        if self._state == G474_RESET or _in(self._g474_hold, t):
            self._event(t, "DEPLOY_REFUSED_G474_DOWN")
            return False
        return self.parachute.request_deploy(t, "G474")

    # ------------------------------------------------------------ main step
    def update(self, sim, actuator, dt: float):
        t = float(sim.t)
        self._now = t
        down = _in(self._g474_down, t)
        self._track("G474_DOWN", down, t)
        if down:
            self._h7_link = "G474_DOWN"
            if not self._was_down:
                self._wdo_fault = True
                self._clear_at = None
                self._rearm_required = True
                self._rearm_low_seen = False
                self._hb_t = None
                self._cmd = None
                self._cmd_t = None
                self._last_time_us = None
                self._queue.clear()
                self._event(t, "WDO_LOW_G474_RESET")
                self._notify_fault(t, True)
            self._was_down = True
            self._state = G474_RESET
            self._last_out = ((0.0, 0.0, 0.0, 0.0), False)
            self._out_oe_n = True
            return self._last_out
        if self._was_down:
            self._was_down = False
            self._clear_at = t + self.g474_clear_delay_s
            self._event(t, "G474_RESTART")
        if self._clear_at is not None and t >= self._clear_at:
            self._clear_at = None
            self._wdo_fault = False
            self._event(t, "WDO_FAULT_CLEARED")
            self._notify_fault(t, False)

        hold = _in(self._g474_hold, t)
        self._track("G474_HOLD", hold, t)
        if hold:
            return self._last_out

        self._h7_link = "RUN"
        self._track_link_state(t)
        self._transmit(t, actuator)
        self._deliver(t)
        self._update_state(t, sim)
        return self._outputs()

    # ------------------------------------------------------------ internals
    def _track_link_state(self, t: float) -> None:
        if _in(self._h7_reset, t):
            self._h7_link = "H7_RESET"
        elif self._freeze is not None and t >= self._freeze[0]:
            self._h7_link = "H7_FROZEN"
        elif _in(self._link_loss, t):
            self._h7_link = "LINK_LOSS"
        self._track("H7_RESET", _in(self._h7_reset, t), t)
        self._track("H7_FREEZE", self._freeze is not None and t >= self._freeze[0], t)
        self._track("LINK_LOSS", _in(self._link_loss, t), t)

    def _transmit(self, t: float, actuator) -> None:
        if actuator is None or actuator is self._seen:
            return
        self._seen = actuator
        frozen = self._freeze is not None and t >= self._freeze[0]
        if frozen and not self._frozen_active:
            self._frozen_active = True
            self._frozen_frame = self._last_generated
        self._last_generated = actuator
        if _in(self._h7_reset, t):
            return
        if frozen:
            if self._freeze[1] == FREEZE_SILENT or self._frozen_frame is None:
                return
            frame = self._frozen_frame
        else:
            frame = actuator
        if _in(self._link_loss, t) or (self.loss_probability > 0.0 and self._rng.random() < self.loss_probability):
            self.counters["frames_lost"] += 1
            return
        self.counters["frames_sent"] += 1
        self._queue.append((t + self.link_delay_s, frame))

    def _deliver(self, t: float) -> None:
        while self._queue and self._queue[0][0] <= t + 1e-9:
            _, frame = self._queue.popleft()
            self._accept(t, frame)

    def _accept(self, t: float, frame) -> None:
        if self._last_time_us is not None and frame.time_us <= self._last_time_us:
            self.counters["frames_rejected_duplicate"] += 1
            if not self._stale_episode:
                self._stale_episode = True
                self._event(t, "STALE_COMMAND_REJECTED", reason="DUPLICATE_OR_REORDERED")
            return
        if t - frame.time_us * 1e-6 > self.stale_limit_s:
            self.counters["frames_rejected_stale"] += 1
            if not self._stale_episode:
                self._stale_episode = True
                self._event(t, "STALE_COMMAND_REJECTED", reason="AGED_AT_ARRIVAL")
            return
        self._stale_episode = False
        motors = tuple(min(max(float(m), 0.0), 1.0) for m in frame.motor)
        cmd = (motors, bool(frame.armed))
        if cmd != self._cmd:
            self._cmd_t = t
        self._cmd = cmd
        self._last_time_us = frame.time_us
        self._hb_t = t
        self.counters["frames_accepted"] += 1
        if self._rearm_required:
            if not cmd[1]:
                self._rearm_low_seen = True
            elif self._rearm_low_seen:
                self._rearm_required = False
                self._event(t, "H7_REARM_ACCEPTED")

    def _update_state(self, t: float, sim) -> None:
        hb_age = None if self._hb_t is None else t - self._hb_t
        if self._deploy_lock:
            new = DEPLOY_LOCKED
        elif hb_age is None or hb_age > self.h7_timeout_s:
            new = FAILSAFE_MOTORS_OFF
        elif self._rearm_required:
            new = FAILSAFE_REARM_WAIT
        elif hb_age > self.stale_limit_s:
            new = H7_STALE
        else:
            new = NORMAL
        if new == self._state:
            return
        old, self._state = self._state, new
        self._event(t, "STATE_CHANGE", frm=old, to=new)
        if new == FAILSAFE_MOTORS_OFF:
            if hb_age is not None:  # heartbeat lost after being seen: require a disarm/arm sequence
                self._rearm_required = True
                self._rearm_low_seen = False
                self._failsafe_chute_decision(t, sim)

    def _failsafe_chute_decision(self, t: float, sim) -> None:
        """FW-3 on H7 loss. Only runs once a heartbeat has been accepted since the last restart, so
        a G474 restart or boot does not look like an H7 loss."""
        airborne = not getattr(sim.vehicle, "on_ground", True)
        if not airborne:
            self._event(t, "GROUND_DISARM_ON_H7_LOSS")
            return
        if self.h7_loss_chute_deploy:
            self._event(t, "CHUTE_DECISION", decision="DEPLOY_ON_H7_LOSS", provisional=True)
            self.request_chute_deploy(t)
        else:
            self._event(t, "CHUTE_DECISION", decision="NO_DEPLOY", provisional=True,
                        note="docs leave the G474-owned airborne failsafe unspecified (FW-3)")

    def _outputs(self):
        enable = self._state in (NORMAL, H7_STALE) and self._cmd is not None and self._cmd[1]
        if enable:
            out = (self._cmd[0], True)
        else:
            out = ((0.0, 0.0, 0.0, 0.0), False)
        self._out_oe_n = not enable
        self._last_out = out
        return out

    def _notify_fault(self, t: float, failed: bool) -> None:
        if self.parachute is not None and hasattr(self.parachute, "notify_g474_fault"):
            self.parachute.notify_g474_fault(t, failed)

    def _track(self, key: str, active: bool, t: float) -> None:
        if self._flags.get(key, False) != active:
            self._flags[key] = active
            self._event(t, f"{key}_{'START' if active else 'END'}")

    def _event(self, t: float, name: str, **info) -> None:
        self.events.append({"t": round(t, 9), "event": name, **info})

    # ------------------------------------------------------------ status
    def status(self) -> dict:
        now = self._now
        return {
            "model": self.name,
            "integration_level": "functional model of main/safety MCU interaction, not cycle-accurate emulation; not HIL",
            "esc_owner": self.esc_owner,
            "t": now,
            "state": self._state,
            "h7_link": self._h7_link,
            "heartbeat_age_s": None if self._hb_t is None else round(now - self._hb_t, 9),
            "command_age_s": None if self._cmd_t is None else round(now - self._cmd_t, 9),
            "fault_latches": {"wdo_fault": self._wdo_fault, "g474_failed": self._wdo_fault,
                              "deploy_lock": self._deploy_lock, "rearm_required": self._rearm_required},
            "outputs": {"out_oe_n": self._out_oe_n, "motors_enabled": not self._out_oe_n,
                        "motors": list(self._last_out[0]), "armed": self._last_out[1]},
            "counters": dict(self.counters),
            "events": list(self.events),
        }
