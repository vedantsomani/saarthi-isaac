"""Rotor aerodynamics beyond the static k_T*omega^2 law (opt-in fidelity models).

All per-rotor quantities are normalised by the *static* induced velocity at the present
rotor speed, v_h = sqrt(T_s / (2 rho A)) = Omega R lambda_0, where T_s = k_T (rho/rho0) Omega^2
is the thrust the baseline plant would produce and lambda_0 = sqrt(C_T0 / 2):

  x   = V_c / v_h    axial air speed into the disc from above (climb positive, descent negative)
  y   = V_ip / v_h   in-plane (edgewise) air speed
  w   = v_i / v_h    uniform induced velocity
  tau = T / T_s      thrust ratio (1 in static hover)

Blade-element theory (uniform inflow, untwisted-equivalent blade, small angles; Leishman,
Principles of Helicopter Aerodynamics, ch. 3):
  C_T = (sigma a / 2) * (theta/3 * (1 + 1.5 mu^2) - lambda / 2)
with lambda = lambda_0 (x + w) and mu = lambda_0 y. Static hover fixes theta for the given
sigma*a, so
  tau = (theta3 (1 + 1.5 lambda_0^2 y^2) - lambda_0 (x + w) / 2) / (theta3 - lambda_0 / 2).
Glauert momentum theory, normalised: w * sqrt(y^2 + (x + w)^2) = tau.
The pair is solved for w with a bracketed Newton iteration, warm-started from the previous step.

Torque follows the same decomposition (induced + climb power with an induced-power factor
kappa, plus profile power with the usual 4.65 mu^2 edgewise growth), scaled so the static-hover
value is exactly k_Q Omega^2:
  Q / Q_s = (C_T0 lambda_0 tau (kappa w + x) + C_Qp (1 + 4.65 mu^2)) / C_Q0.

Consequences (all emergent, nothing hard-coded): thrust at fixed rotor speed falls in a climb
(~17 % at 2.7 m/s on the provisional 15-inch rotor, matching the slope of propeller C_T(J)
data), rises in forward flight (translational lift, ~14 % at one hover-induced velocity) and
the vehicle needs less power in cruise than in hover.

Vortex ring state is outside momentum theory. It is modelled empirically: inside the
descent band  u_lo < -x < u_hi  with little in-plane speed, thrust loses a mean fraction and
gains a low-frequency random fluctuation (independent per rotor, so it also produces the
uncommanded roll/pitch wobble seen in VRS), both scaled by a smooth severity in [0, 1].

Not modelled: non-uniform inflow, dynamic inflow lag (time constant ~R/(4 v_i) ~ 10 ms here),
rotor-rotor wake interaction, blade stall, compressibility, rotor-on-frame blockage.
"""
from __future__ import annotations

from dataclasses import dataclass
import math
import random

from .environment import RHO0


@dataclass(frozen=True)
class RotorAeroParams:
    ct0: float                 # static thrust coefficient, T = C_T rho A (Omega R)^2
    cq0: float                 # static torque coefficient, Q = C_Q rho A (Omega R)^2 R
    lambda0: float             # static inflow ratio sqrt(C_T0 / 2)
    theta3: float              # theta / 3 at 3/4 radius (rad), derived from C_T0, sigma, a
    sigma_a_half: float
    kappa: float               # induced power factor
    cqp: float                 # profile torque coefficient (derived from C_Q0 - kappa C_T0 lambda0)
    radius: float
    drag_coefficient: float    # rotor H-force per (rotor rad/s x in-plane m/s), N s^2 / (m rad)
    tau_max: float
    min_omega: float
    vrs_lower: float           # descent onset, fraction of v_h
    vrs_upper: float           # descent exit, fraction of v_h
    vrs_inplane_scale: float   # in-plane speed (fraction of v_h) at which severity falls by 1/e
    vrs_mean_loss: float
    vrs_fluctuation: float
    vrs_tau_s: float

    @classmethod
    def from_aircraft(cls, cfg: dict, *, kt: float, kq: float, radius: float, hover_omega: float,
                      drag_lin_xy: float) -> "RotorAeroParams":
        cfg = cfg or {}

        def v(key, default):
            item = cfg.get(key, default)
            return float(item["value"] if isinstance(item, dict) else item)

        area_r2 = math.pi * radius ** 4
        ct0 = kt / (RHO0 * area_r2)
        cq0 = kq / (RHO0 * area_r2 * radius)
        lambda0 = math.sqrt(ct0 / 2.0)
        sigma = v("blade_solidity", 0.10)
        lift_slope = v("lift_curve_slope_per_rad", 5.7)
        kappa = v("induced_power_factor", 1.15)
        sigma_a_half = sigma * lift_slope / 2.0
        theta3 = ct0 / sigma_a_half + lambda0 / 2.0
        cqp = cq0 - kappa * ct0 * lambda0
        if cqp <= 0:
            raise ValueError("rotor torque coefficient is below ideal induced torque: check k_Q, k_T, kappa")
        # Default H-force coefficient reproduces the legacy linear body drag at hover rotor speed.
        drag = cfg.get("rotor_drag_coefficient")
        drag = float(drag["value"] if isinstance(drag, dict) else drag) if drag is not None \
            else drag_lin_xy / (4.0 * hover_omega)
        vrs = cfg.get("vortex_ring", {}) or {}
        return cls(ct0=ct0, cq0=cq0, lambda0=lambda0, theta3=theta3, sigma_a_half=sigma_a_half, kappa=kappa, cqp=cqp,
                   radius=radius, drag_coefficient=drag, tau_max=v("max_thrust_ratio", 1.8),
                   min_omega=v("min_omega_radps", 60.0),
                   vrs_lower=float(vrs.get("onset_descent_over_vh", 0.25)),
                   vrs_upper=float(vrs.get("exit_descent_over_vh", 1.8)),
                   vrs_inplane_scale=float(vrs.get("inplane_scale_over_vh", 0.7)),
                   vrs_mean_loss=float(vrs.get("mean_thrust_loss", 0.25)),
                   vrs_fluctuation=float(vrs.get("thrust_fluctuation_sigma", 0.12)),
                   vrs_tau_s=float(vrs.get("fluctuation_tau_s", 0.2)))

    def induced_hover_velocity(self, omega: float) -> float:
        return omega * self.radius * self.lambda0


def solve_inflow(x: float, y: float, p: RotorAeroParams, w_guess: float = 1.0) -> tuple[float, float]:
    """Return (thrust ratio tau, induced ratio w) for normalised axial/in-plane air speeds.

    Newton on g(w) = w sqrt(y^2 + (x+w)^2) - tau(w) from the warm start (2-3 iterations in flight);
    if that leaves the monotone branch, a Newton/bisection hybrid bracketed on [0, w_hi]."""
    l0 = p.lambda0
    d = p.theta3 - l0 / 2.0
    c1 = p.theta3 * (1.0 + 1.5 * l0 * l0 * y * y) / d
    c2 = l0 / (2.0 * d)
    yy = y * y
    # Climbing so fast that the blades produce no thrust even without induced flow.
    if c1 - c2 * x <= 0.0:
        return 0.0, 0.0
    w = w_guess
    for _ in range(8):
        s = x + w
        root = math.sqrt(yy + s * s)
        if root <= 0.0:
            break
        dg = root + w * s / root + c2
        if dg <= 0.0:
            break
        dw = (w * root - (c1 - c2 * s)) / dg
        w -= dw
        if w <= 0.0:
            break
        if abs(dw) < 1e-10:
            return min(max(c1 - c2 * (x + w), 0.0), p.tau_max), w
    lo, hi = 0.0, abs(x) + 3.0
    while True:
        s = x + hi
        if hi * math.sqrt(yy + s * s) - (c1 - c2 * s) > 0.0:
            break
        hi *= 2.0
    w = min(max(w_guess, lo), hi)
    for _ in range(30):
        s = x + w
        root = math.sqrt(yy + s * s)
        g = w * root - (c1 - c2 * s)
        if abs(g) < 1e-12:
            break
        if g > 0.0:
            hi = w
        else:
            lo = w
        dg = root + (w * s / root if root > 0.0 else 0.0) + c2
        step = w - g / dg if dg > 0.0 else -1.0
        if not lo < step < hi:            # Newton left the bracket (non-monotone VRS branch): bisect
            step = 0.5 * (lo + hi)
        if abs(step - w) < 1e-12:
            w = step
            break
        w = step
    tau = c1 - c2 * (x + w)
    return min(max(tau, 0.0), p.tau_max), w


def torque_ratio(x: float, y: float, w: float, tau: float, p: RotorAeroParams) -> float:
    mu2 = (p.lambda0 * y) ** 2
    return (p.ct0 * p.lambda0 * tau * (p.kappa * w + x) + p.cqp * (1.0 + 4.65 * mu2)) / p.cq0


def vrs_severity(x: float, y: float, p: RotorAeroParams) -> float:
    """0 outside the vortex-ring band; smooth bump peaking mid-band at zero in-plane speed."""
    u = -x
    if not p.vrs_lower < u < p.vrs_upper:
        return 0.0
    bump = math.sin(math.pi * (u - p.vrs_lower) / (p.vrs_upper - p.vrs_lower)) ** 2
    return bump * math.exp(-(y / p.vrs_inplane_scale) ** 2)


class RotorAero:
    """Per-rotor inflow state, VRS fluctuation state and the outputs the plant consumes."""

    def __init__(self, params: RotorAeroParams, *, inflow: bool, vortex_ring: bool, seed: int) -> None:
        self.p = params
        self.inflow = inflow
        self.vortex_ring = vortex_ring
        self.w = [1.0, 1.0, 1.0, 1.0]
        self.noise = [0.0, 0.0, 0.0, 0.0]
        from .sensors import stable_seed
        self.rng = random.Random(stable_seed(seed, "vortex_ring"))
        self.thrust_ratio = [1.0, 1.0, 1.0, 1.0]
        self.torque_ratio = [1.0, 1.0, 1.0, 1.0]
        self.vrs = [0.0, 0.0, 0.0, 0.0]
        self.x = [0.0, 0.0, 0.0, 0.0]
        self.y = [0.0, 0.0, 0.0, 0.0]

    def update(self, hub_air_body, rotor_omega, dt: float) -> None:
        """`hub_air_body[i]`: air-relative velocity of hub i in body FRD (vehicle minus wind)."""
        p = self.p
        a = math.exp(-dt / p.vrs_tau_s) if self.vortex_ring else 0.0
        b = math.sqrt(1.0 - a * a)
        for i, omega in enumerate(rotor_omega):
            if omega < p.min_omega:
                self.thrust_ratio[i] = self.torque_ratio[i] = 1.0
                self.vrs[i] = 0.0
                continue
            vh = p.induced_hover_velocity(omega)
            u = hub_air_body[i]
            x = -u[2] / vh                       # body z is down: climbing through the air gives u_z < 0
            y = math.sqrt(u[0] * u[0] + u[1] * u[1]) / vh
            tau, w = solve_inflow(x, y, p, self.w[i])
            self.w[i] = w
            self.x[i], self.y[i] = x, y
            self.torque_ratio[i] = torque_ratio(x, y, w, tau, p)
            if self.vortex_ring:
                sev = vrs_severity(x, y, p)
                self.vrs[i] = sev
                if sev > 0.0:
                    # The fluctuation state only advances inside the band (deterministic, and no RNG cost in
                    # normal flight); it resumes from its last value on re-entry.
                    self.noise[i] = a * self.noise[i] + b * self.rng.gauss(0.0, 1.0)
                    tau *= max(0.0, 1.0 - p.vrs_mean_loss * sev + p.vrs_fluctuation * sev * self.noise[i])
            self.thrust_ratio[i] = tau

    @property
    def vrs_max(self) -> float:
        return max(self.vrs)
