"""Atmosphere and wind.

ISA troposphere (valid 0-11 km geopotential altitude). Wind = mean vector + first-order
Gauss-Markov gust per axis (a Dryden-like coloured-noise approximation: correct variance
and correlation time, not the full Dryden spectral shape). Gust state is advanced on the
plant step with the exact discrete update, from a seeded simulation RNG.

With `WindConfig.turbulence = "dryden"` (the `dryden_turbulence` fidelity model) the gust is
instead the MIL-F-8785C low-altitude Dryden field of `turbulence.py`: height-dependent scale
lengths and horizontal intensity, second-order lateral/vertical spectra, advected at the
aircraft's air-relative speed. Only the mean wind is then scaled by the shear law, because
the Dryden intensities already depend on height.
"""
from __future__ import annotations

from dataclasses import dataclass, field
import math
import random

from .turbulence import REF_HEIGHT_M, DrydenTurbulence

G0 = 9.80665
R_AIR = 287.05287
P0 = 101325.0
T0 = 288.15
LAPSE = 0.0065
RHO0 = 1.225


def isa(altitude_m: float, sea_level_temp_offset_c: float = 0.0, sea_level_pressure_pa: float = P0):
    """(pressure Pa, temperature K, density kg/m^3) at geopotential altitude AMSL."""
    t0 = T0 + sea_level_temp_offset_c
    t = t0 - LAPSE * altitude_m
    p = sea_level_pressure_pa * (t / t0) ** (G0 / (R_AIR * LAPSE))
    return p, t, p / (R_AIR * t)


@dataclass
class WindConfig:
    mean_ned_mps: tuple[float, float, float] = (0.0, 0.0, 0.0)
    gust_sigma_mps: tuple[float, float, float] = (0.0, 0.0, 0.0)
    gust_tau_s: tuple[float, float, float] = (2.0, 2.0, 1.0)
    # Deterministic discrete gusts: (t_start_s, duration_s, (dn, de, dd) m/s), 1-cos shape.
    discrete_gusts: list = field(default_factory=list)
    # Optional surface-layer wind shear (power law). When set, `mean_ned_mps` and the gust state are the
    # values at `reference_height_m` AGL and the horizontal wind scales as (h / h_ref) ** shear_exponent,
    # floored at `min_height_m`. Exponent ~0.14 open terrain, ~0.22-0.25 suburban/campus (IEC 61400-1 /
    # ESDU-class engineering values; PROVISIONAL for the site). None keeps the height-independent wind.
    reference_height_m: float | None = None
    shear_exponent: float = 0.0
    min_height_m: float = 0.5
    # "gauss_markov" (validated baseline) or "dryden" (fidelity model, see turbulence.py).
    turbulence: str = "gauss_markov"


@dataclass
class EnvironmentConfig:
    home_altitude_amsl_m: float = 200.0
    temp_offset_c: float = 0.0
    sea_level_pressure_pa: float = P0
    wind: WindConfig = field(default_factory=WindConfig)
    # Slow common-mode local pressure disturbance (weather/building), Pa.
    pressure_disturbance_sigma_pa: float = 0.0
    pressure_disturbance_tau_s: float = 30.0


class Environment:
    def __init__(self, config: EnvironmentConfig, seed: int) -> None:
        self.config = config
        self.rng = random.Random(seed)
        self.gust = [0.0, 0.0, 0.0]
        self.pressure_disturbance = 0.0
        self.time = 0.0
        self.dryden = None
        w = config.wind
        if w.turbulence not in ("gauss_markov", "dryden"):
            raise ValueError(f"unknown turbulence model {w.turbulence!r}")
        if w.turbulence == "dryden":
            mean = math.hypot(w.mean_ned_mps[0], w.mean_ned_mps[1]) * self.shear_factor(REF_HEIGHT_M)
            self.dryden = DrydenTurbulence.from_wind(w, self.rng, mean)

    def step(self, dt: float, height_m: float | None = None, vel_ned=None) -> None:
        """Advance gusts and pressure. `height_m` (AGL) and `vel_ned` only matter for Dryden turbulence."""
        if self.dryden is not None:
            self._step_dryden(dt, height_m, vel_ned)
        else:
            self._step_gauss_markov(dt)
        c = self.config
        if c.pressure_disturbance_sigma_pa > 0:
            a = math.exp(-dt / c.pressure_disturbance_tau_s)
            self.pressure_disturbance = (a * self.pressure_disturbance
                                         + c.pressure_disturbance_sigma_pa * math.sqrt(1 - a * a) * self.rng.gauss(0, 1))
        self.time += dt

    def _step_dryden(self, dt: float, height_m: float | None, vel_ned) -> None:
        w = self.config.wind
        h = REF_HEIGHT_M if height_m is None else height_m
        k = self.shear_factor(h)
        mn, me = w.mean_ned_mps[0] * k, w.mean_ned_mps[1] * k
        v = (0.0, 0.0, 0.0) if vel_ned is None else vel_ned
        airspeed = math.sqrt((v[0] - mn) ** 2 + (v[1] - me) ** 2 + (v[2] - w.mean_ned_mps[2]) ** 2)
        direction = math.atan2(me, mn) if math.hypot(mn, me) > 0.5 else 0.0
        self.gust = list(self.dryden.step(dt, h, airspeed, direction))

    def _step_gauss_markov(self, dt: float) -> None:
        w = self.config.wind
        for i in range(3):
            sigma, tau = w.gust_sigma_mps[i], w.gust_tau_s[i]
            if sigma > 0 and tau > 0:
                a = math.exp(-dt / tau)
                self.gust[i] = a * self.gust[i] + sigma * math.sqrt(1 - a * a) * self.rng.gauss(0, 1)

    def wind_ned(self, t: float | None = None, height_m: float | None = None) -> tuple[float, float, float]:
        """Wind (NED, m/s). `height_m` (above local ground) only matters when shear is configured."""
        t = self.time if t is None else t
        w = self.config.wind
        dryden = self.dryden is not None
        # Dryden: shear scales the mean (and scripted gusts) only; its intensity is already height-dependent.
        v = [w.mean_ned_mps[i] + (0.0 if dryden else self.gust[i]) for i in range(3)]
        for start, duration, amplitude in w.discrete_gusts:
            if start <= t <= start + duration:
                shape = 0.5 * (1 - math.cos(2 * math.pi * (t - start) / duration))
                for i in range(3):
                    v[i] += amplitude[i] * shape
        if dryden:
            if w.reference_height_m is not None and height_m is not None:
                k = self.shear_factor(height_m)
                v[0] *= k
                v[1] *= k
            return (v[0] + self.gust[0], v[1] + self.gust[1], v[2] + self.gust[2])
        if w.reference_height_m is not None and height_m is not None:
            k = self.shear_factor(height_m)
            v[0] *= k
            v[1] *= k
        return (v[0], v[1], v[2])

    def shear_factor(self, height_m: float) -> float:
        w = self.config.wind
        if w.reference_height_m is None:
            return 1.0
        return (max(height_m, w.min_height_m) / w.reference_height_m) ** w.shear_exponent

    def air(self, down_m: float):
        """(pressure, temperature K, density) at local NED down coordinate."""
        c = self.config
        p, t, rho = isa(c.home_altitude_amsl_m - down_m, c.temp_offset_c, c.sea_level_pressure_pa)
        return p + self.pressure_disturbance, t, rho
