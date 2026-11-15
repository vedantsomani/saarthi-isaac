"""Atmosphere and wind.

ISA troposphere (valid 0-11 km geopotential altitude). Wind = mean vector + first-order
Gauss-Markov gust per axis (a Dryden-like coloured-noise approximation: correct variance
and correlation time, not the full Dryden spectral shape). Gust state is advanced on the
plant step with the exact discrete update, from a seeded simulation RNG.
"""
from __future__ import annotations

from dataclasses import dataclass, field
import math
import random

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

    def step(self, dt: float) -> None:
        w = self.config.wind
        for i in range(3):
            sigma, tau = w.gust_sigma_mps[i], w.gust_tau_s[i]
            if sigma > 0 and tau > 0:
                a = math.exp(-dt / tau)
                self.gust[i] = a * self.gust[i] + sigma * math.sqrt(1 - a * a) * self.rng.gauss(0, 1)
        c = self.config
        if c.pressure_disturbance_sigma_pa > 0:
            a = math.exp(-dt / c.pressure_disturbance_tau_s)
            self.pressure_disturbance = (a * self.pressure_disturbance
                                         + c.pressure_disturbance_sigma_pa * math.sqrt(1 - a * a) * self.rng.gauss(0, 1))
        self.time += dt

    def wind_ned(self, t: float | None = None) -> tuple[float, float, float]:
        t = self.time if t is None else t
        w = self.config.wind
        v = [w.mean_ned_mps[i] + self.gust[i] for i in range(3)]
        for start, duration, amplitude in w.discrete_gusts:
            if start <= t <= start + duration:
                shape = 0.5 * (1 - math.cos(2 * math.pi * (t - start) / duration))
                for i in range(3):
                    v[i] += amplitude[i] * shape
        return (v[0], v[1], v[2])

    def air(self, down_m: float):
        """(pressure, temperature K, density) at local NED down coordinate."""
        c = self.config
        p, t, rho = isa(c.home_altitude_amsl_m - down_m, c.temp_offset_c, c.sea_level_pressure_pa)
        return p + self.pressure_disturbance, t, rho
