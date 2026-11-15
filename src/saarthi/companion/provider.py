"""Companion computer model: nav camera + rangefinder -> visual odometry -> FC ODOMETRY frames.

Separate compute component with explicit timing: frames are captured at the camera rate,
processing takes a MODELLED time (PROVISIONAL: 14 ms + 0.04 ms per tracked feature, i.e. a
Raspberry-Pi-5-class CPU budget; deterministic so runs replay exactly), frames arriving
while busy are dropped, and results reach the FC after camera latency + processing time.
Host-measured OpenCV time is recorded separately and is NOT a target-hardware measurement.

Inputs: rendered nav-camera images (the actual 3D scene at the true pose), the FC's
estimated attitude/altitude from its ACTUATOR telemetry, and a downward rangefinder
(declared TF-Luna addition, see docs/SPEC.md of the PCB project). No ground truth state.
"""
from __future__ import annotations

from dataclasses import dataclass, field
import math
import random
import time

from saarthi.simcore.fcw_multi import Odometry
from saarthi.simcore.frames import q_rotate

from .vo import DownwardVO


@dataclass
class RangefinderSpec:
    """TF-Luna-class downward lidar. PROVISIONAL values; verify against the datasheet."""
    min_m: float = 0.2
    max_m: float = 8.0
    sigma_m: float = 0.03
    sigma_rel: float = 0.01
    rate_hz: float = 100.0


@dataclass
class CompanionStats:
    frames: int = 0
    processed: int = 0
    dropped_busy: int = 0
    ok: int = 0
    lost: int = 0
    resets: int = 0
    host_ms: list = field(default_factory=list)
    reasons: dict = field(default_factory=dict)


class CompanionOdometry:
    def __init__(self, world, params, visual: dict | None = None, *, seed: int = 1, base_ms: float = 14.0,
                 per_feature_ms: float = 0.04, reset_after_lost_s: float = 0.5, rangefinder: RangefinderSpec | None = None) -> None:
        from saarthi.render.camera import NAV_SPEC, CameraSpec
        from saarthi.render.headless import HeadlessRenderer
        spec = CameraSpec(**{**NAV_SPEC.__dict__, "seed": seed})
        self.spec = spec
        self.renderer = HeadlessRenderer(world, params, visual, cameras=[spec])
        self.camera = self.renderer.cameras[spec.name]
        self.world = world
        self.vo = DownwardVO(spec.intrinsics)
        self.range = rangefinder or RangefinderSpec()
        self.rng = random.Random(seed * 7919 + 1)
        self.base_ms, self.per_feature_ms = base_ms, per_feature_ms
        self.next_capture = 0.0
        self.busy_until = -1.0
        self.queue: list[tuple[float, Odometry]] = []
        self.pos = [0.0, 0.0]
        self.reset_counter = 0
        self.lost_since: float | None = None
        self.reset_after_lost_s = reset_after_lost_s
        self.stats = CompanionStats()
        self.last_result = None
        self.last_image = None
        self.label = "Companion downward optical-flow VO (declared addition; laptop CPU, modelled companion timing)"

    @classmethod
    def for_scenario(cls, scenario):
        from saarthi.simcore import worlds
        from saarthi.simcore.vehicle import AircraftParams
        return cls(worlds.load(scenario.world), AircraftParams.load(), scenario.visual, seed=scenario.seed)

    def rangefinder(self, sim) -> float | None:
        v = sim.vehicle
        direction = q_rotate(v.s.q, (0.0, 0.0, 1.0))
        d = self.world.raycast(v.s.pos, direction, self.range.max_m + 0.5) if self.world else None
        if d is None or not (self.range.min_m <= d <= self.range.max_m):
            return None
        return d + self.rng.gauss(0, self.range.sigma_m + self.range.sigma_rel * d)

    def poll(self, sim) -> Odometry | None:
        t = sim.t
        a = sim.actuator
        if t + 1e-9 >= self.next_capture and a is not None:
            self.next_capture += 1.0 / self.spec.rate_hz
            if self.next_capture < t:
                self.next_capture = t + 1.0 / self.spec.rate_hz
            self.stats.frames += 1
            v = sim.vehicle
            self.renderer.render(v.s.pos, v.s.q, v.rotor_omega, 1.0 / self.spec.rate_hz)
            if t < self.busy_until:
                self.stats.dropped_busy += 1
            else:
                frame = self.camera.read(t, mono=True)
                if frame is not None:
                    self._process(frame, a, sim)
        out = None
        while self.queue and self.queue[0][0] <= t + 1e-12:
            out = self.queue.pop(0)[1]
        return out

    def _process(self, frame, actuator, sim) -> None:
        self.last_image = frame.image
        q_est = actuator.q
        rng_m = self.rangefinder(sim)
        down = q_rotate(q_est, (0.0, 0.0, 1.0))[2]
        height = rng_m * down if rng_m is not None else max(0.3, -actuator.pos_ned[2] + 0.30)
        t0 = time.perf_counter()
        r = self.vo.process(frame.image, frame.t_capture, q_est, height)
        self.stats.host_ms.append((time.perf_counter() - t0) * 1e3)
        self.stats.processed += 1
        self.last_result = r
        compute_s = (self.base_ms + self.per_feature_ms * r.tracked) * 1e-3
        self.busy_until = frame.t_capture + compute_s
        if not r.ok:
            self.stats.lost += 1
            self.stats.reasons[r.reason] = self.stats.reasons.get(r.reason, 0) + 1
            if self.lost_since is None:
                self.lost_since = frame.t_capture
            return
        if self.lost_since is not None and frame.t_capture - self.lost_since > self.reset_after_lost_s:
            self.reset_counter += 1          # tracking was lost: start a new odometry frame (FC re-anchors)
            self.stats.resets += 1
        self.lost_since = None
        self.stats.ok += 1
        self.pos[0] += r.disp_ned[0]
        self.pos[1] += r.disp_ned[1]
        pos_sigma = 0.02 + 0.01 * math.hypot(*self.pos)
        odo = Odometry(time_us=int(round(frame.t_capture * 1e6)), pos_ned=(self.pos[0], self.pos[1], 0.0),
                       vel_ned=(r.vel_ned[0], r.vel_ned[1], 0.0), pos_sigma_m=pos_sigma, vel_sigma_mps=r.vel_sigma,
                       quality=r.quality, reset_counter=self.reset_counter)
        self.queue.append((frame.t_available + compute_s, odo))

    def summary(self) -> dict:
        h = sorted(self.stats.host_ms)
        return {"label": self.label, "frames": self.stats.frames, "processed": self.stats.processed,
                "dropped_busy": self.stats.dropped_busy, "ok": self.stats.ok, "lost": self.stats.lost,
                "resets": self.stats.resets, "loss_reasons": self.stats.reasons,
                "host_ms_p50": round(h[len(h) // 2], 2) if h else None, "host_ms_p95": round(h[int(len(h) * 0.95)], 2) if h else None}
