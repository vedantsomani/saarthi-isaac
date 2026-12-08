"""Independent sensor instances: four IMUs, three barometers, one magnetometer.

Each instance has its own seeded error realisation, mounting, lever arm, rate, filtering,
latency and fault state. Shared physical causes (frame vibration from the actual rotor
speeds, atmospheric/propwash pressure, motor-current magnetic interference) are computed
once and reach every instance, so common-mode behaviour is physical and not cloned.

Pipeline per IMU sample: truth at the sensor location (specific force incl. lever arm,
body rate) + shared vibration x isolation -> sensor axes (mount + per-unit misalignment and
scale error) -> bias (initial + random walk + temperature) -> white noise (density *
sqrt(rate)) -> first-order low-pass at the configured bandwidth -> saturation -> quantisation
-> driver rotation back to body FRD with the NOMINAL mount -> transport latency queue.
GPS is not modelled here: the default suite is GPS-denied.

Die temperature: by default each sensor sits at its steady operating temperature from t = 0.
With the `sensor_warmup` fidelity model (`warmup_tau_s`) the die starts at ambient after
power-on and settles exponentially (board self-heating, or the BMI088 heater), so the
temperature coefficients produce the slow post-power-on bias/altitude drift seen on real boards.
"""
from __future__ import annotations

from collections import deque
from dataclasses import dataclass, field
import hashlib
import math
from pathlib import Path
import random

import yaml

from .frames import (Vec, euler_matrix_deg, mat_vec, q_rotate, q_rotate_inv, v_add, v_cross)

G = 9.80665
DEG = math.pi / 180.0
ROOT = Path(__file__).resolve().parents[3]
DEFAULT_SENSORS = ROOT / "configs" / "sim" / "sensors" / "saarthi_v2_provisional.yaml"


def stable_seed(*parts) -> int:
    return int.from_bytes(hashlib.sha256("/".join(map(str, parts)).encode()).digest()[:8], "little")


def _transpose(m):
    return tuple(tuple(m[j][i] for j in range(3)) for i in range(3))


def _small_error_matrix(rng: random.Random, scale_sigma: float, misalign_sigma_rad: float):
    """(I + diag(scale) + skew(misalignment)) drawn once per unit."""
    s = [rng.gauss(0, scale_sigma) for _ in range(3)]
    a, b, c = (rng.gauss(0, misalign_sigma_rad) for _ in range(3))
    return ((1 + s[0], -c, b), (c, 1 + s[1], -a), (-b, a, 1 + s[2]))


def _quantize(v: float, step: float) -> float:
    return round(v / step) * step if step > 0 else v


# ------------------------------------------------------------------ faults

@dataclass
class Fault:
    """A scheduled sensor fault. `target` is an instance key (imu0, baro2, mag0), a bus name
    (bus:h7_spi5) or a shared source (shared:vibration, shared:pressure, shared:mag)."""
    target: str
    kind: str     # bias_jump | freeze | clip | intermittent | dropout | timestamp_drift | noise_scale | add
    start_s: float
    end_s: float = float("inf")
    params: dict = field(default_factory=dict)

    def active(self, t: float) -> bool:
        return self.start_s <= t < self.end_s


class FaultSet:
    def __init__(self, faults: list[Fault] | None = None) -> None:
        self.faults = list(faults or [])
        self.log: list[dict] = []
        self._announced: set[int] = set()

    def for_target(self, keys: tuple[str, ...], t: float):
        out = []
        for i, f in enumerate(self.faults):
            if f.target in keys and f.active(t):
                if i not in self._announced:
                    self._announced.add(i)
                    self.log.append({"t_injected": round(t, 6), "target": f.target, "kind": f.kind,
                                     "params": f.params, "index": i})
                out.append(f)
        return out


# ------------------------------------------------------------------ shared physical sources

class SharedDisturbances:
    """Frame vibration from the real rotor speeds, plus fault-injected common-mode sources."""

    def __init__(self, hover_omega: float, seed: int) -> None:
        self.hover_omega = hover_omega
        self.phase = [0.0, 0.0, 0.0, 0.0]
        self.rng = random.Random(stable_seed(seed, "vibration"))
        self.imbalance = [0.8 + 0.4 * self.rng.random() for _ in range(4)]  # per-prop imbalance (provisional)
        self.accel = (0.0, 0.0, 0.0)
        self.gyro = (0.0, 0.0, 0.0)
        self.vibration_gain = 1.0

    def update(self, rotor_omega, dt: float) -> None:
        ax = ay = az = gx = gy = 0.0
        for i, w in enumerate(rotor_omega):
            self.phase[i] = (self.phase[i] + w * dt) % (2 * math.pi)
            level = (w / self.hover_omega) ** 2 * self.imbalance[i]
            one_p = math.sin(self.phase[i])
            two_p = math.sin(2 * self.phase[i] + 0.7 * i)
            # Provisional amplitudes: 1P lateral imbalance 1.2 m/s^2, 2P vertical 1.8 m/s^2 at hover.
            ax += 1.2 * level * one_p
            ay += 1.2 * level * math.cos(self.phase[i])
            az += 1.8 * level * two_p
            gx += 0.015 * level * one_p
            gy += 0.015 * level * math.cos(self.phase[i])
        g = self.vibration_gain
        self.accel = (ax * g, ay * g, az * g)
        self.gyro = (gx * g, gy * g, 0.0)


@dataclass
class Truth:
    """Plant truth handed to the sensors at one plant step (never to the firmware)."""
    t: float
    pos_ned: Vec
    vel_ned: Vec
    q: tuple
    omega_body: Vec
    alpha_body: Vec
    specific_force_body: Vec
    rotor_omega: list
    total_thrust: float
    hover_thrust: float
    battery_current: float
    air_pressure_fn: object       # down -> (p, T, rho)
    wind_ned: Vec
    ambient_c: float


# ------------------------------------------------------------------ sample types

@dataclass(slots=True)
class ImuOut:
    id: int
    time_us: int
    valid: bool
    gyro: Vec
    accel: Vec
    temp_c: float


@dataclass(slots=True)
class BaroOut:
    id: int
    time_us: int
    valid: bool
    pressure_pa: float
    temp_c: float


@dataclass(slots=True)
class MagOut:
    id: int
    time_us: int
    valid: bool
    field: Vec


class _Instance:
    key_prefix = ""

    def __init__(self, cfg: dict, seed: int, plant_rate_hz: float) -> None:
        self.cfg = cfg
        self.id = int(cfg["id"])
        self.key = f"{self.key_prefix}{self.id}"
        self.bus = cfg.get("bus", "")
        self.mcu = cfg.get("mcu", "")
        self.rate = float(cfg["rate_hz"])
        self.period = max(1, round(plant_rate_hz / self.rate))
        self.rng = random.Random(stable_seed(seed, self.key))
        self.offset = self.rng.randrange(self.period)   # stagger sampling phases
        self.latency = float(cfg.get("latency_s", 0.0))
        self.queue: deque = deque()
        self.last = None
        self.ts_offset = 0.0
        self.samples = 0
        self.dropped = 0

    def faults(self, faults: FaultSet, t: float):
        return faults.for_target((self.key, f"bus:{self.bus}", f"{self.key_prefix}*"), t)

    def emit(self, sample, t: float, faults_now) -> None:
        for f in faults_now:
            if f.kind == "freeze" and self.last is not None:
                sample = self._refreeze(sample)
            if f.kind == "timestamp_drift":
                self.ts_offset += float(f.params.get("ppm", 500)) * 1e-6 / self.rate
        sample.time_us = int(round((t + self.ts_offset) * 1e6))
        drop = any(f.kind in ("dropout",) for f in faults_now) or any(
            f.kind == "intermittent" and self.rng.random() < float(f.params.get("p", 0.3)) for f in faults_now)
        if drop:
            self.dropped += 1
            return
        self.last = sample
        self.samples += 1
        self.queue.append((t + self.latency, sample))

    def _refreeze(self, sample):
        frozen = self.last
        return type(frozen)(*[getattr(frozen, s) for s in frozen.__slots__])

    def drain(self, t: float) -> list:
        out = []
        while self.queue and self.queue[0][0] <= t + 1e-12:
            out.append(self.queue.popleft()[1])
        return out


class ImuModel(_Instance):
    key_prefix = "imu"

    def __init__(self, cfg: dict, seed: int, plant_rate_hz: float) -> None:
        super().__init__(cfg, seed, plant_rate_hz)
        g, a = cfg["gyro"], cfg["accel"]
        self.r = tuple(cfg["position_m"])
        self.mount = euler_matrix_deg(cfg.get("mount_rpy_deg", (0, 0, 0)))  # sensor -> body
        self.mount_t = _transpose(self.mount)
        self.g_err = _small_error_matrix(self.rng, g["scale_error"], g["misalignment_deg"] * DEG)
        self.a_err = _small_error_matrix(self.rng, a["scale_error"], a["misalignment_deg"] * DEG)
        self.g_bias = tuple(self.rng.gauss(0, g["bias_init_dps"] * DEG) for _ in range(3))
        self.a_bias = tuple(self.rng.gauss(0, a["bias_init_mg"] * 1e-3 * G) for _ in range(3))
        self.g_sigma = g["noise_density_dps_rthz"] * DEG * math.sqrt(self.rate)
        self.a_sigma = a["noise_density_ug_rthz"] * 1e-6 * G * math.sqrt(self.rate)
        self.g_rw = g["bias_rw_dps_rts"] * DEG * math.sqrt(1 / self.rate)
        self.a_rw = a["bias_rw_mps2_rts"] * math.sqrt(1 / self.rate)
        self.g_range = g["range_dps"] * DEG
        self.a_range = a["range_g"] * G
        self.g_res = 1.0 / (32768.0 / self.g_range)   # 16-bit output across the configured range
        self.a_res = 1.0 / (32768.0 / self.a_range)
        self.g_tc = g.get("temp_bias_dps_per_c", 0.0) * DEG
        self.a_tc = a.get("temp_bias_mg_per_c", 0.0) * 1e-3 * G
        self.alpha = 1 - math.exp(-2 * math.pi * float(cfg.get("lowpass_hz", 1e9)) / self.rate)
        self.iso = float(cfg.get("vibration_isolation", 1.0))
        temp = cfg.get("temperature", {})
        self.temp_mode = temp.get("mode", "ambient_offset")
        self.temp_value = float(temp.get("setpoint_c", temp.get("offset_c", 0.0)))
        self.fg = [0.0, 0.0, 0.0]
        self.fa = [0.0, 0.0, -G]
        self.primed = False
        self.warmup_tau_s: float | None = None

    def die_temperature(self, t: float, ambient_c: float) -> float:
        if self.warmup_tau_s is None:
            return self.temp_value if self.temp_mode == "heated" else ambient_c + self.temp_value
        if self.temp_mode == "heated":   # closed-loop heater: faster than passive self-heating
            return ambient_c + (self.temp_value - ambient_c) * (1.0 - math.exp(-4.0 * t / self.warmup_tau_s))
        return ambient_c + self.temp_value * (1.0 - math.exp(-t / self.warmup_tau_s))

    def sample(self, truth: Truth, shared: SharedDisturbances, faults: FaultSet, step: int) -> None:
        if (step + self.offset) % self.period:
            return
        t = truth.t
        fnow = self.faults(faults, t)
        w = truth.omega_body
        f = v_add(truth.specific_force_body,
                  v_add(v_cross(truth.alpha_body, self.r), v_cross(w, v_cross(w, self.r))))
        f = v_add(f, tuple(self.iso * x for x in shared.accel))
        w = v_add(w, tuple(self.iso * x for x in shared.gyro))
        temp = self.die_temperature(t, truth.ambient_c)
        dT = temp - 25.0
        rng = self.rng
        self.g_bias = tuple(b + self.g_rw * rng.gauss(0, 1) for b in self.g_bias)
        self.a_bias = tuple(b + self.a_rw * rng.gauss(0, 1) for b in self.a_bias)
        noise_scale = 1.0
        g_extra = (0.0, 0.0, 0.0)
        a_extra = (0.0, 0.0, 0.0)
        g_range, a_range = self.g_range, self.a_range
        for fl in fnow:
            if fl.kind == "bias_jump":
                g_extra = v_add(g_extra, tuple(fl.params.get("gyro_radps", (0, 0, 0))))
                a_extra = v_add(a_extra, tuple(fl.params.get("accel_mps2", (0, 0, 0))))
            elif fl.kind == "noise_scale":
                noise_scale *= float(fl.params.get("factor", 5.0))
            elif fl.kind == "clip":
                g_range = min(g_range, float(fl.params.get("gyro_radps", g_range)))
                a_range = min(a_range, float(fl.params.get("accel_mps2", a_range)))
        ws = mat_vec(self.g_err, mat_vec(self.mount_t, w))
        fs = mat_vec(self.a_err, mat_vec(self.mount_t, f))
        gyro, accel = [], []
        for k in range(3):
            gv = ws[k] + self.g_bias[k] + self.g_tc * dT + g_extra[k] + noise_scale * self.g_sigma * rng.gauss(0, 1)
            av = fs[k] + self.a_bias[k] + self.a_tc * dT + a_extra[k] + noise_scale * self.a_sigma * rng.gauss(0, 1)
            if not self.primed:
                self.fg[k], self.fa[k] = gv, av
            self.fg[k] += self.alpha * (gv - self.fg[k])
            self.fa[k] += self.alpha * (av - self.fa[k])
            gyro.append(_quantize(max(-g_range, min(g_range, self.fg[k])), self.g_res))
            accel.append(_quantize(max(-a_range, min(a_range, self.fa[k])), self.a_res))
        self.primed = True
        # Driver: rotate the sensor-frame reading into body FRD with the nominal mount.
        out = ImuOut(self.id, 0, True, mat_vec(self.mount, tuple(gyro)), mat_vec(self.mount, tuple(accel)), temp)
        self.emit(out, t, fnow)


class BaroModel(_Instance):
    key_prefix = "baro"

    def __init__(self, cfg: dict, seed: int, plant_rate_hz: float) -> None:
        super().__init__(cfg, seed, plant_rate_hz)
        self.r = tuple(cfg["position_m"])
        self.bias = self.rng.gauss(0, cfg["bias_init_pa"])
        self.drift_rate = self.rng.gauss(0, cfg["drift_pa_per_s"])
        self.noise = float(cfg["noise_pa"])
        self.tc = float(cfg["temp_coeff_pa_per_c"])
        self.res = float(cfg["resolution_pa"])
        self.exposure = float(cfg.get("propwash_exposure", 1.0))
        lag = float(cfg.get("lag_s", 0.0))
        self.alpha = 1 - math.exp(-1 / (self.rate * lag)) if lag > 0 else 1.0
        self.filtered = None
        self.warmup_tau_s: float | None = None

    def sample(self, truth: Truth, shared: SharedDisturbances, faults: FaultSet, step: int, shared_pa: float) -> None:
        if (step + self.offset) % self.period:
            return
        t = truth.t
        fnow = self.faults(faults, t)
        down = truth.pos_ned[2] + q_rotate(truth.q, self.r)[2]
        p, temp_k, rho = truth.air_pressure_fn(down)
        # Common local disturbance: propwash suction scaled with thrust, and static-port error
        # from airspeed (PROVISIONAL coefficients), plus injected shared pressure faults.
        rel = tuple(v - w for v, w in zip(truth.vel_ned, truth.wind_ned))
        airspeed2 = rel[0] ** 2 + rel[1] ** 2 + rel[2] ** 2
        load = truth.total_thrust / truth.hover_thrust if truth.hover_thrust > 0 else 0.0
        local = -6.0 * load * self.exposure - 0.1 * 0.5 * rho * airspeed2 + shared_pa
        if self.warmup_tau_s is None:
            temp_c = truth.ambient_c + 6.0
        else:
            temp_c = truth.ambient_c + 6.0 * (1.0 - math.exp(-t / self.warmup_tau_s))
        value = p + local + self.bias + self.drift_rate * t + self.tc * (temp_c - 25.0)
        for fl in fnow:
            if fl.kind == "bias_jump":
                value += float(fl.params.get("pa", 0.0))
        value += self.noise * self.rng.gauss(0, 1)
        self.filtered = value if self.filtered is None else self.filtered + self.alpha * (value - self.filtered)
        out = BaroOut(self.id, 0, True, _quantize(self.filtered, self.res), temp_c)
        self.emit(out, t, fnow)


class MagModel(_Instance):
    key_prefix = "mag"

    def __init__(self, cfg: dict, seed: int, plant_rate_hz: float, field_ned: Vec) -> None:
        super().__init__(cfg, seed, plant_rate_hz)
        self.field_ned = field_ned
        self.mount = euler_matrix_deg(cfg.get("mount_rpy_deg", (0, 0, 0)))
        self.mount_t = _transpose(self.mount)
        self.hard = tuple(cfg["hard_iron_gauss"])
        self.soft = tuple(tuple(r) for r in cfg["soft_iron"])
        self.coupling = tuple(cfg["current_interference_gauss_per_a"])
        self.noise = float(cfg["noise_gauss"])
        self.range = float(cfg["range_gauss"])
        self.res = float(cfg["resolution_gauss"])

    def sample(self, truth: Truth, shared: SharedDisturbances, faults: FaultSet, step: int, shared_field: Vec) -> None:
        if (step + self.offset) % self.period:
            return
        t = truth.t
        fnow = self.faults(faults, t)
        b = q_rotate_inv(truth.q, v_add(self.field_ned, shared_field))
        b = v_add(b, tuple(c * truth.battery_current for c in self.coupling))
        b = v_add(mat_vec(self.soft, b), self.hard)
        for fl in fnow:
            if fl.kind == "bias_jump":
                b = v_add(b, tuple(fl.params.get("gauss", (0, 0, 0))))
        s = mat_vec(self.mount_t, b)
        s = tuple(_quantize(max(-self.range, min(self.range, x + self.noise * self.rng.gauss(0, 1))), self.res) for x in s)
        self.emit(MagOut(self.id, 0, True, mat_vec(self.mount, s)), t, fnow)


class SensorSuite:
    """All onboard sensors of one configuration. GPS is absent by construction."""

    def __init__(self, path: str | Path = DEFAULT_SENSORS, *, seed: int, plant_rate_hz: float, hover_omega: float,
                 faults: FaultSet | None = None, warmup: bool = False) -> None:
        cfg = yaml.safe_load(Path(path).read_text(encoding="utf-8"))
        if cfg.get("schema") != "saarthi.sim.sensors/1":
            raise ValueError("unsupported sensor schema")
        if cfg.get("gps", {}).get("enabled", False):
            raise ValueError("GPS is not modelled in this simulator; the default mission is GPS-denied")
        self.config = cfg
        self.faults = faults or FaultSet()
        self.shared = SharedDisturbances(hover_omega, seed)
        field_ned = tuple(cfg["environment_field"]["mag_ned_gauss"])
        self.imus = [ImuModel(c, seed, plant_rate_hz) for c in cfg["imus"]]
        self.baros = [BaroModel(c, seed, plant_rate_hz) for c in cfg["baros"]]
        self.mags = [MagModel(c, seed, plant_rate_hz, field_ned) for c in cfg["mags"]]
        ids = [m.key for m in self.imus + self.baros + self.mags]
        if len(set(ids)) != len(ids):
            raise ValueError("duplicate sensor ids")
        if warmup:
            tau = float(cfg.get("board_thermal", {}).get("warmup_tau_s", 120.0))
            if not tau > 0:
                raise ValueError("board_thermal.warmup_tau_s must be positive")
            for m in self.imus + self.baros:
                m.warmup_tau_s = tau
        self.step_index = 0

    def update(self, truth: Truth, dt: float) -> None:
        self.shared.update(truth.rotor_omega, dt)
        shared_pa = 0.0
        shared_field = (0.0, 0.0, 0.0)
        for f in self.faults.for_target(("shared:vibration", "shared:pressure", "shared:mag"), truth.t):
            if f.target == "shared:vibration":
                self.shared.vibration_gain = float(f.params.get("gain", 4.0))
            elif f.target == "shared:pressure":
                shared_pa += float(f.params.get("pa", 0.0))
            elif f.target == "shared:mag":
                shared_field = v_add(shared_field, tuple(f.params.get("gauss_ned", (0, 0, 0))))
        if not any(f.target == "shared:vibration" and f.active(truth.t) for f in self.faults.faults):
            self.shared.vibration_gain = 1.0
        k = self.step_index
        for imu in self.imus:
            imu.sample(truth, self.shared, self.faults, k)
        for baro in self.baros:
            baro.sample(truth, self.shared, self.faults, k, shared_pa)
        for mag in self.mags:
            mag.sample(truth, self.shared, self.faults, k, shared_field)
        self.step_index += 1

    def drain(self, t: float):
        imu = [s for m in self.imus for s in m.drain(t)]
        baro = [s for m in self.baros for s in m.drain(t)]
        mag = [s for m in self.mags for s in m.drain(t)]
        return imu, baro, mag
