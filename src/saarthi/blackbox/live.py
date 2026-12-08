"""Live blackbox: records the running simulator (Unreal view or any SimHost) into the C recorder.

Sampling follows simulator time at 100 Hz, independent of the view frame rate. Telemetry is
converted from the simulator's NED/FRD frames to the recorder's ENU convention. When the C
trigger detector freezes a capture it is saved at once, and the recorder re-arms for the next
incident. On exit the current history is saved as a snapshot (frozen bit clear).
"""
from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path

from saarthi.blackbox.bridge import Recorder, Trigger
from saarthi.blackbox.telemetry_adapter import TelemetryAdapter
from saarthi.simcore.frames import q_to_euler

EV_ARM, EV_DISARM, EV_TAKEOFF, EV_LAND, EV_MODE, EV_GPS_LOSS, EV_COLLISION, EV_CRASH, EV_RESET, EV_FAULT = range(1, 11)
FAULT_IDS = {"imu2_bias": 1, "baro1_drift": 2, "mag_interference": 3, "vibration": 4, "motor0_fail": 5,
             "imu0_freeze": 6, "h7_freeze": 7, "link_loss": 8}
PERIOD_S = 0.01


def ned_to_enu(v):
    return (v[1], v[0], -v[2])


@dataclass
class _State:
    position: tuple
    velocity: tuple
    attitude: tuple
    angular_velocity_body: tuple


@dataclass
class _Command:
    motors: tuple


class LiveBlackbox:
    def __init__(self, output: Path, library=None, recorder: Recorder | None = None):
        self.output = Path(output)
        self.recorder = recorder or Recorder(library)
        self.adapter = TelemetryAdapter()
        self.saved: list[Path] = []
        self.base_s = 0.0          # keeps recorder time monotonic across simulator resets
        self.prev_sim_t: float | None = None
        self.next_sample_s = 0.0
        self.armed = False
        self.mode: int | None = None
        self.crash_flagged = False

    def now_ms(self, sim_t: float) -> int:
        return round((self.base_s + sim_t) * 1000)

    def event(self, sim_t: float, event_id: int, value: int = 0) -> None:
        if not self.recorder.frozen:
            self.recorder.event(self.now_ms(sim_t), event_id, value)

    def fault(self, sim_t: float, name: str) -> None:
        self.event(sim_t, EV_FAULT, FAULT_IDS.get(name, 0))

    def manual(self, sim_t: float) -> None:
        if not self.recorder.reason:
            self.recorder.trigger(Trigger.MANUAL)

    def update(self, sim) -> Path | None:
        """Call every loop iteration; records at most one sample per 10 ms of simulator time."""
        t = sim.t
        if self.prev_sim_t is not None and t < self.prev_sim_t:   # host reset: time restarted at zero
            self.base_s += self.prev_sim_t + PERIOD_S
            self.event(0.0, EV_RESET)
            self.adapter = TelemetryAdapter()
            self.next_sample_s = 0.0
        self.prev_sim_t = t
        if t + 1e-9 < self.next_sample_s:
            return None
        self.next_sample_s = t + PERIOD_S
        self._events(sim, t)
        v = sim.vehicle
        a = sim.actuator
        crash = bool(a is not None and a.has("CRASH"))
        roll, pitch, yaw = q_to_euler(v.s.q)
        state = _State(ned_to_enu(v.s.pos), ned_to_enu(v.s.vel), (roll, pitch, yaw), tuple(v.s.omega))
        sample = self.adapter.collect(self.base_s + t, state, _Command(tuple(v.thrust)), collision=crash,
                                      battery_voltage=float(v.battery.voltage),
                                      acceleration_enu=ned_to_enu(v.accel_ned))
        sample.altitude = float(v.ground_down(v.s.pos[0], v.s.pos[1], v.s.pos[2]) - v.s.pos[2])  # AGL, m
        self.recorder.push(sample)
        self.recorder.tick(self.now_ms(t))
        if self.recorder.frozen:
            path = self.save("crash")
            self.recorder.reset()
            self.adapter = TelemetryAdapter()
            self.crash_flagged = False
            return path
        return None

    def _events(self, sim, t: float) -> None:
        a = sim.actuator
        if a is None:
            return
        if a.armed != self.armed:
            self.event(t, EV_ARM if a.armed else EV_DISARM)
            if a.armed:
                self.event(t, EV_TAKEOFF)
            self.armed = a.armed
        if a.mode != self.mode:
            if self.mode is not None:
                self.event(t, EV_LAND if a.mode_name == "LAND" else EV_MODE, a.mode)
            self.mode = a.mode
        if a.has("CRASH") and not self.crash_flagged:
            self.event(t, EV_CRASH)
            self.crash_flagged = True

    def save(self, kind: str = "snapshot") -> Path | None:
        if self.recorder.count == 0:
            return None
        reason = self.recorder.reason.name.lower() if self.recorder.reason else kind
        n = len(self.saved) + 1
        path = self.recorder.save(self.output / f"blackbox_unreal_{n:02d}_{reason}.bin")
        self.saved.append(path)
        return path

    @property
    def status(self) -> str:
        r = self.recorder
        state = f"TRIGGERED {r.reason.name}" if r.reason else "RECORDING"
        return f"BBX {state} {r.count / 100:.1f}s"
