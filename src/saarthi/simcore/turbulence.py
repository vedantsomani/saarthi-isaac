"""Dryden continuous-gust turbulence, low-altitude form (opt-in fidelity model).

Spectra (MIL-F-8785C; equivalently MIL-HDBK-1797 with its halved lateral/vertical scale
convention), frozen turbulence carried past the aircraft at air-relative speed V:
  H_u(s) = sigma_u sqrt(2 L_u / (pi V)) / (1 + (L_u/V) s)
  H_v(s) = sigma_v sqrt(L_v / (pi V)) (1 + sqrt(3) (L_v/V) s) / (1 + (L_v/V) s)^2      (same for w)
Low-altitude scales and intensities (h in feet, valid h < 1000 ft):
  L_w = h,   L_u = L_v = h / (0.177 + 0.000823 h)^1.2
  sigma_w = 0.1 W20,   sigma_u = sigma_v = sigma_w / (0.177 + 0.000823 h)^0.4
u is along the mean wind, v across it, w vertical (positive down here, NED).

Realisation per component, all with unit-variance white input:
  u: Ornstein-Uhlenbeck, time constant b = L_u/V, exact discrete update.
  v, w: x1 = OU(b) with unit variance (exact update); x2 = first-order lag of x1 with the same b;
        out = (x2 + sqrt(3) (x1 - x2)) / sqrt(2).
  The second form has transfer sqrt(2b) (1 + sqrt(3) b s) / (1 + b s)^2 from unit white noise,
  whose variance is (1/2)(1 + a^2/b^2) = 2 with a = sqrt(3) b, hence the 1/sqrt(2).
  The x2 lag uses a zero-order-hold update; with dt = 1 ms and b >= 0.1 s the variance error is
  below 1 %. Intensities scale the unit outputs.

Intensities: the preset's authored gust sigmas are taken as the values at 20 ft (6.1 m) and
scaled with height by the MIL ratio; a preset with mean wind but no authored sigma gets the MIL
default sigma_w = 0.1 W20 from the mean wind at 20 ft. Height is floored at `min_height_m`
(scales vanish at the ground) and V at `min_airspeed_mps` (a hovering aircraft in calm air is not
advected through a frozen field; the floor keeps correlation times finite).
"""
from __future__ import annotations

import math
import random

FT = 0.3048
REF_HEIGHT_M = 20 * FT
SQRT3 = math.sqrt(3.0)
INV_SQRT2 = 1.0 / math.sqrt(2.0)


def scale_lengths(height_m: float) -> tuple[float, float]:
    """(L_u = L_v, L_w) in metres at height above ground."""
    h_ft = height_m / FT
    l_uv = h_ft / (0.177 + 0.000823 * h_ft) ** 1.2
    return l_uv * FT, h_ft * FT


def horizontal_sigma_ratio(height_m: float) -> float:
    """sigma_u / sigma_w at height (low-altitude model)."""
    return 1.0 / (0.177 + 0.000823 * height_m / FT) ** 0.4


class DrydenTurbulence:
    def __init__(self, sigma_horizontal_ref: float, sigma_vertical_ref: float, rng: random.Random, *,
                 min_height_m: float = 1.0, min_airspeed_mps: float = 1.0) -> None:
        if sigma_horizontal_ref < 0 or sigma_vertical_ref < 0:
            raise ValueError("turbulence intensities must be non-negative")
        self.sigma_h_ref = sigma_horizontal_ref
        self.sigma_v_ref = sigma_vertical_ref
        self.rng = rng
        self.min_height_m = min_height_m
        self.min_airspeed_mps = min_airspeed_mps
        self.u = 0.0
        self.v1 = self.v2 = 0.0
        self.w1 = self.w2 = 0.0
        self.last = (0.0, 0.0, 0.0)
        self.height_m = REF_HEIGHT_M
        self.airspeed_mps = min_airspeed_mps

    @classmethod
    def from_wind(cls, wind, rng: random.Random, mean_speed_20ft: float) -> "DrydenTurbulence":
        sn, se, sd = wind.gust_sigma_mps
        sigma_h = math.sqrt((sn * sn + se * se) / 2.0)
        sigma_v = sd
        if sigma_h == 0.0 and sigma_v == 0.0 and mean_speed_20ft > 0.0:
            sigma_v = 0.1 * mean_speed_20ft
            sigma_h = sigma_v * horizontal_sigma_ratio(REF_HEIGHT_M)
        return cls(sigma_h, sigma_v, rng)

    def sigmas(self, height_m: float) -> tuple[float, float]:
        h = max(height_m, self.min_height_m)
        return self.sigma_h_ref * horizontal_sigma_ratio(h) / horizontal_sigma_ratio(REF_HEIGHT_M), self.sigma_v_ref

    def step(self, dt: float, height_m: float, airspeed_mps: float, mean_dir_rad: float) -> tuple[float, float, float]:
        """Advance one step; return the gust in NED (u along `mean_dir_rad` from north, towards east)."""
        h = max(height_m, self.min_height_m)
        speed = max(airspeed_mps, self.min_airspeed_mps)
        self.height_m, self.airspeed_mps = h, speed
        l_uv, l_w = scale_lengths(h)
        sigma_h, sigma_v = self.sigmas(h)
        g = self.rng.gauss
        # u: first-order, exact.
        a = math.exp(-dt * speed / l_uv)
        self.u = a * self.u + math.sqrt(1.0 - a * a) * g(0.0, 1.0)
        # v: second order with the same scale length as u.
        self.v2 = a * self.v2 + (1.0 - a) * self.v1
        self.v1 = a * self.v1 + math.sqrt(1.0 - a * a) * g(0.0, 1.0)
        # w: second order with the vertical scale length.
        aw = math.exp(-dt * speed / l_w)
        self.w2 = aw * self.w2 + (1.0 - aw) * self.w1
        self.w1 = aw * self.w1 + math.sqrt(1.0 - aw * aw) * g(0.0, 1.0)
        gu = sigma_h * self.u
        gv = sigma_h * (self.v2 + SQRT3 * (self.v1 - self.v2)) * INV_SQRT2
        gw = sigma_v * (self.w2 + SQRT3 * (self.w1 - self.w2)) * INV_SQRT2
        c, s = math.cos(mean_dir_rad), math.sin(mean_dir_rad)
        self.last = (c * gu - s * gv, s * gu + c * gv, gw)
        return self.last
