"""Interactive simulation host: owns the Simulation and advances it against wall time.

Timing contract: the simulation advances in fixed plant steps. Each GUI frame asks for
`advance(wall_dt)`; the host runs as many whole steps as wall time allows (accumulator),
capped at `max_steps_per_frame`. If the cap is hit the run is behind real time: the host
reports real-time factor < 1 and counts overload frames instead of enlarging the step, so
control timing never depends on frame rate. Pause holds the clock; step advances one
control period.
"""
from __future__ import annotations

from dataclasses import dataclass, field
import math
from pathlib import Path
import tempfile
import time

from saarthi.fcsim.wire import ARM, ARM_KEEP, DISARM, KILL, MODE_NAMES, CommandFrame
from saarthi.simcore.parachute import Parachute
from saarthi.simcore.recorder import Recorder
from saarthi.simcore.safety_mcu import G474OutputStage
from saarthi.simcore.scenario import PRESETS
from saarthi.simcore.sensors import Fault
from saarthi.simcore.sim import SimConfig, Simulation
from saarthi.simcore import worlds as world_catalog

ROOT = Path(__file__).resolve().parents[3]
MODES = {n: i for i, n in enumerate(MODE_NAMES)}


@dataclass
class SessionConfig:
    world: str = "test_range"
    environment: str = "calm"
    navigation: str = "vo"            # vo | none
    seed: int = 1
    quality: str = "Balanced"         # Performance | Balanced | Visual Quality (graphics only)
    output_stage: str = "g474"        # g474 | passthrough
    vajra: bool = True
    start_ned: tuple = (0.0, 0.0, 0.0)
    gnss_scenario: str | None = None
    fidelity: str = "baseline"        # baseline | realistic (physics models, docs/sim/FIDELITY.md)

    def start_position(self) -> tuple:
        if self.start_ned != (0.0, 0.0, 0.0):
            return self.start_ned
        return {"test_range": (-120.0, 0.0, 0.0), "bennett": (-40.0, -20.0, 0.0),
                "indoor": (-6.0, -14.0, 0.0), "coastal": (-120.0, 8.0, 0.0),
                "foothills": (-110.0, 0.0, 0.0)}[self.world]


@dataclass
class Pilot:
    """Stick state from keyboard/gamepad. Throttle centred = hold in ALT/POS modes."""
    roll: float = 0.0
    pitch: float = 0.0
    yaw: float = 0.0
    throttle: float = 0.0
    mode: str = "ALT_HOLD"
    arm_request: int = ARM_KEEP
    sp_ned: tuple = (0.0, 0.0, 0.0)   # OFFBOARD setpoint (companion/mission), local NED
    sp_yaw: float = 0.0


class SimHost:
    def __init__(self, cfg: SessionConfig, renderer=None, world=None) -> None:
        self.cfg = cfg
        self.world = world if world is not None else world_catalog.load(cfg.world)
        from saarthi.simcore.scenario import environment_config
        self.sim_config = SimConfig(seed=cfg.seed, environment=environment_config(cfg.environment),
                                    start_ned=cfg.start_position(),
                                    ambient_c=PRESETS[cfg.environment].get("ambient_c", 25.0),
                                    fidelity=cfg.fidelity)
        if cfg.gnss_scenario:
            from saarthi.simcore.gnss import GnssConfig
            self.sim_config.gnss = GnssConfig.load(cfg.gnss_scenario)
        self.stage = G474OutputStage(seed=cfg.seed) if cfg.output_stage == "g474" else None
        self.chute = Parachute(output_stage=self.stage) if self.stage is not None else None
        self.recorder = Recorder(50.0)
        self.recording = False
        self.companion = None
        self.renderer = renderer
        self._build()
        self.pilot = Pilot()
        self._arm_retries = 0
        self._rearm_at = None
        self.paused = False
        self.accumulator = 0.0
        self.max_steps_per_frame = 60
        self.overload_frames = 0
        self.frames = 0
        self.rtf_window: list[tuple[float, float]] = []
        self.ui_events: list[dict] = []
        self.vajra = None
        self.vajra_status = {"state": "disabled"}
        if cfg.vajra:
            self._start_vajra()

    # ------------------------------------------------------------------ construction
    def _build(self) -> None:
        if self.cfg.navigation == "vo":
            from saarthi.companion.provider import CompanionOdometry
            from saarthi.simcore.vehicle import AircraftParams
            self.companion = CompanionOdometry(self.world, AircraftParams.load(), PRESETS[self.cfg.environment]["visual"],
                                               seed=self.cfg.seed, renderer=self.renderer)
        self.sim = Simulation(self.sim_config, world=self.world, output_stage=self.stage,
                              load_providers=[self.chute] if self.chute else [], odometry_provider=self.companion,
                              recorder=self)

    def sample(self, sim) -> None:   # recorder hook (Simulation calls recorder.sample)
        if self.recording:
            self.recorder.sample(sim)

    def reset(self) -> None:
        self.sim.close()
        self.stage = G474OutputStage(seed=self.cfg.seed) if self.cfg.output_stage == "g474" else None
        self.chute = Parachute(output_stage=self.stage) if self.stage is not None else None
        if self.companion is not None:
            self.companion.vo.reset()
            self.companion.queue.clear()
            self.companion.pos = [0.0, 0.0]
            self.companion.next_capture = 0.0
            self.companion.busy_until = -1.0
        self.sim = Simulation(self.sim_config, world=self.world, output_stage=self.stage,
                              load_providers=[self.chute] if self.chute else [], odometry_provider=self.companion,
                              recorder=self)
        self.pilot = Pilot()
        self.accumulator = 0.0
        self.ui_events.append({"t": 0.0, "event": "reset"})

    # ------------------------------------------------------------------ VAJRA
    def _start_vajra(self) -> None:
        try:
            from saarthi.netsim.link import LinkConfig
            from saarthi.netsim.vajra_adapter import VajraMesh, make_identities, relay_topology, vajra_status
            st = vajra_status()
            if not st.available:
                self.vajra_status = {"state": "BLOCKED", "reason": st.reason}
                return
            self._vajra_dir = tempfile.TemporaryDirectory(prefix="saarthi_vajra_")
            ids = make_identities(self._vajra_dir.name)
            link = LinkConfig(delay_s=0.008, jitter_s=0.002, bandwidth_bps=2_000_000, loss_prob=0.01)
            self.vajra = VajraMesh(ids, relay_topology(link, link)).__enter__()
            hs = self.vajra.handshake()
            self.vajra_status = {"state": "AUTHENTICATED" if hs.ok else "HANDSHAKE_FAILED", "handshake": hs.__dict__,
                                 "telemetry_sent": 0, "telemetry_bytes": 0, "path": st.path}
            self._next_vajra = 0.0
        except Exception as error:  # keep the simulator usable; show the reason in the Network panel
            self.vajra = None
            self.vajra_status = {"state": "ERROR", "reason": f"{type(error).__name__}: {error}"}

    def _vajra_tick(self) -> None:
        if self.vajra is None or self.sim.actuator is None or self.sim.t < self._next_vajra:
            return
        self._next_vajra = self.sim.t + 0.2   # 5 Hz telemetry over VAJRA
        a = self.sim.actuator
        payload = (f"T{self.sim.t:.2f} M{a.mode} A{int(a.armed)} P{a.pos_ned[0]:.2f},{a.pos_ned[1]:.2f},{a.pos_ned[2]:.2f} "
                   f"V{self.sim.vehicle.battery.voltage:.2f}").encode()
        try:
            packet = self.vajra.send_telemetry(payload)
            self.vajra.run_for(0.2)
            self.vajra_status["telemetry_sent"] += 1
            self.vajra_status["telemetry_bytes"] += len(packet)
        except Exception as error:
            self.vajra_status["last_error"] = f"{type(error).__name__}: {error}"

    def network_snapshot(self) -> dict:
        snap = dict(self.vajra_status)
        if self.vajra is not None:
            links = {}
            topo = self.vajra.topology
            for key, link in getattr(topo, "_links", {}).items():
                c = link.counters
                links["-".join(sorted(key))] = {
                    k: getattr(c, k) for k in ("sent", "delivered", "lost", "corrupted", "duplicated", "dropped_queue")
                    if hasattr(c, k)}
            snap["links"] = links
            snap["rejections"] = [r.__dict__ for r in self.vajra.events][-10:]
        return snap

    # ------------------------------------------------------------------ input
    def command(self) -> CommandFrame:
        p = self.pilot
        return CommandFrame(time_us=self.sim.time_us, arm=p.arm_request, mode=MODES[p.mode],
                            sticks=(p.roll, p.pitch, p.yaw, p.throttle), sp_pos_ned=tuple(p.sp_ned), sp_yaw=p.sp_yaw)

    def arm(self) -> None:
        self.pilot.arm_request = ARM
        self._arm_retries = 0
        if self.pilot.mode in ("STABILIZE", "ALT_HOLD"):
            self.pilot.throttle = 0.0 if self.pilot.mode == "STABILIZE" else min(self.pilot.throttle, 0.05)
        if self.chute is not None:
            self.chute.arm(self.sim.t, by_h7=True, by_g474=True)

    def disarm(self) -> None:
        self.pilot.arm_request = DISARM

    def kill(self) -> None:
        self.pilot.arm_request = KILL

    def set_mode(self, mode: str) -> None:
        self.pilot.mode = mode

    def deploy_parachute(self) -> bool:
        return bool(self.chute and self.chute.request_deploy(self.sim.t, "G474"))

    # ------------------------------------------------------------------ faults (Engineering panel)
    def inject(self, name: str) -> str:
        t = self.sim.t + 0.001
        faults = self.sim.faults.faults
        table = {
            "imu2_bias": Fault("imu2", "bias_jump", t, params={"gyro_radps": (0.6, 0.0, 0.0)}),
            "imu0_freeze": Fault("imu0", "freeze", t, t + 5.0),
            "imu3_dropout": Fault("imu3", "dropout", t, t + 3.0),
            "baro1_drift": Fault("baro1", "bias_jump", t, params={"pa": -300.0}),
            "spi5_stall": Fault("bus:h7_spi5", "dropout", t, t + 1.0),
            "vibration": Fault("shared:vibration", "add", t, t + 10.0, params={"gain": 5.0}),
            "pressure_gust": Fault("shared:pressure", "add", t, t + 4.0, params={"pa": -40.0}),
            "mag_interference": Fault("shared:mag", "add", t, t + 8.0, params={"gauss_ned": (0.4, 0.3, 0.0)}),
        }
        if name in table:
            faults.append(table[name])
        elif name == "motor0_fail":
            self.sim.vehicle.rotor_health[0] = 0.0
            self.sim.vehicle.events.append({"t": t, "event": "motor_failure_injected", "rotor": 0})
        elif name == "h7_freeze" and self.stage is not None:
            self.stage.inject_h7_freeze(t)
        elif name == "h7_reset" and self.stage is not None:
            self.stage.inject_h7_reset(t, 0.5)
        elif name == "link_loss" and self.stage is not None:
            self.stage.inject_link_loss(t, t + 0.5)
        else:
            return f"{name}: not available in this configuration"
        self.ui_events.append({"t": t, "event": f"fault:{name}"})
        return f"{name} injected at t={t:.3f} s"

    # ------------------------------------------------------------------ stepping
    def advance(self, wall_dt: float) -> int:
        self.frames += 1
        if self.paused:
            return 0
        self.accumulator += min(wall_dt, 0.25)
        n = int(self.accumulator / self.sim.dt)
        if n > self.max_steps_per_frame:
            self.overload_frames += 1
            n = self.max_steps_per_frame
            self.accumulator = 0.0
        else:
            self.accumulator -= n * self.sim.dt
        t0 = time.perf_counter()
        sim = self.sim
        for _ in range(n):
            if sim.step_index % 20 == 0:
                sim.set_command(self.command())
                a = sim.actuator
                if self.pilot.arm_request in (ARM, DISARM, KILL) and a is not None:
                    done = (self.pilot.arm_request == ARM and a.armed) or (self.pilot.arm_request != ARM and not a.armed)
                    if done:
                        self.pilot.arm_request = ARM_KEEP
                    elif self.pilot.arm_request == ARM and a.has("ARM_DENIED"):
                        # The firmware arms on a request edge only: release and retry (bounded).
                        self._arm_retries += 1
                        self.pilot.arm_request = ARM_KEEP
                        if self._arm_retries <= 10:
                            self._rearm_at = sim.t + 0.3
                        else:
                            self.ui_events.append({"t": sim.t, "event": "arm_denied_by_firmware"})
                if self._rearm_at is not None and sim.t >= self._rearm_at:
                    self._rearm_at = None
                    self.pilot.arm_request = ARM
            sim.step()
        self._vajra_tick()
        cost = time.perf_counter() - t0
        self.rtf_window.append((n * sim.dt, max(wall_dt, 1e-6)))
        self.rtf_window = self.rtf_window[-120:]
        self.last_step_cost = cost
        return n

    def step_once(self) -> None:
        self.sim.set_command(self.command())
        for _ in range(self.sim.control_every):
            self.sim.step()

    @property
    def real_time_factor(self) -> float:
        sim_s = sum(a for a, _ in self.rtf_window)
        wall_s = sum(b for _, b in self.rtf_window)
        return sim_s / wall_s if wall_s > 0 else 0.0

    def save_recording(self) -> Path:
        out = ROOT / "logs" / "sim" / f"gui_{self.cfg.world}_{time.strftime('%Y%m%d_%H%M%S')}"
        events = self.sim.vehicle.events + self.ui_events + [{"t": e["t"], "firmware": e["events"]} for e in self.sim.firmware_events]
        if self.sim.gnss:
            events += self.sim.gnss.events
        summary = {"source": "interactive", "config": self.cfg.__dict__, "sim_duration_s": self.sim.t,
                   "gnss_config": self.sim.config.gnss.to_dict() if self.sim.config.gnss else None,
                   "parachute": self.chute.status() if self.chute else None,
                   "output_stage": self.stage.status() if self.stage else "pass-through",
                   "companion": self.companion.summary() if self.companion else None}
        self.recorder.write(out, summary=summary, events=sorted(events, key=lambda e: e.get("t", 0)))
        return out

    def integration_labels(self) -> dict:
        return {
            "Controller": "Saarthi firmware fc.c + NEW fcm.c (host SITL build; not MCU emulation)",
            "Safety MCU": "G474 functional model (not cycle-accurate)" if self.stage else "pass-through (no safety model)",
            "Navigation": "Companion downward VO + TF-Luna (declared addition)" if self.companion else "IMU/baro/mag only (horizontal drift expected)",
            "GPS": self.sim.gnss.status() if self.sim.gnss else "Disabled (GPS-denied configuration)",
            "Network": "VAJRA Python implementation over emulated mesh" if self.vajra else f"VAJRA {self.vajra_status.get('state')}",
            "HIL": "Not connected (no authorised bench)",
            "Aircraft": "Tarot 650-class PROVISIONAL parameters (no CAD/measurements)",
        }
