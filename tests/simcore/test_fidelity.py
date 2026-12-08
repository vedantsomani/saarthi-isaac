"""Physics-fidelity models: analytic checks, physical signs, profile wiring and determinism (no Kit, no GPU)."""
from __future__ import annotations

import math
from pathlib import Path
import random
import statistics

import pytest

from saarthi.fcsim.wire import ARM, ARM_KEEP, MODE_ALT_HOLD, CommandFrame
from saarthi.simcore.battery import Battery
from saarthi.simcore.environment import RHO0, Environment, EnvironmentConfig, WindConfig
from saarthi.simcore.fidelity import PROFILES, Fidelity
from saarthi.simcore.rotor_aero import RotorAeroParams, solve_inflow, torque_ratio, vrs_severity
from saarthi.simcore.scenario import Scenario, build, environment_config
from saarthi.simcore.sim import SimConfig, Simulation
from saarthi.simcore.turbulence import FT, DrydenTurbulence, horizontal_sigma_ratio, scale_lengths
from saarthi.simcore.vehicle import AircraftParams, Vehicle

G = 9.80665
ROOT = Path(__file__).resolve().parents[2]


@pytest.fixture(scope="module")
def params():
    return AircraftParams.load()


@pytest.fixture(scope="module")
def aero(params):
    return RotorAeroParams.from_aircraft(params.raw.get("rotor_aero", {}), kt=params.kt, kq=params.kq,
                                         radius=params.prop_radius, hover_omega=params.hover_omega,
                                         drag_lin_xy=params.drag_lin[0])


# ------------------------------------------------------------------ profile
def test_profiles_and_parsing():
    assert Fidelity.parse(None) == Fidelity.parse("baseline") == Fidelity() == PROFILES["baseline"]
    assert not PROFILES["baseline"].any and PROFILES["realistic"].any
    assert Fidelity.parse("realistic").name == "realistic"
    custom = Fidelity.parse({"profile": "realistic", "dryden_turbulence": False})
    assert custom.rotor_inflow and not custom.dryden_turbulence and custom.name.startswith("custom(")
    assert Fidelity.parse({"battery_thermal": True}).to_dict()["battery_thermal"] is True
    for bad in ("ultra", {"warp_drive": True}, {"rotor_inflow": "yes"}, 3):
        with pytest.raises(ValueError):
            Fidelity.parse(bad)
    with pytest.raises(ValueError):
        Fidelity(vortex_ring=True)          # VRS is defined on the inflow ratio


def test_baseline_profile_leaves_every_new_model_off():
    sim = Simulation(SimConfig(seed=1))
    v = sim.vehicle
    assert sim.fidelity == PROFILES["baseline"]
    assert v.aero is None and v._rotor_drag_k == 0.0 and v._drag_lin == sim.params.drag_lin
    assert v.thrust_ratio == v.torque_ratio == [1.0] * 4
    assert sim.env.dryden is None and not v.battery.thermal
    assert all(m.warmup_tau_s is None for m in sim.sensors.imus + sim.sensors.baros)
    sim.close()


def test_realistic_profile_wires_every_model_without_mutating_the_preset():
    preset = environment_config("gusty")
    sim = Simulation(SimConfig(seed=1, environment=preset, fidelity="realistic"))
    v = sim.vehicle
    assert v.aero is not None and v.aero.vortex_ring and v._rotor_drag_k > 0
    assert v._drag_lin == (0.0, 0.0, 0.0)     # rotor drag + inflow replace the linear stand-ins
    assert sim.env.dryden is not None and preset.wind.turbulence == "gauss_markov"
    assert v.battery.thermal and all(m.warmup_tau_s == 120.0 for m in sim.sensors.imus + sim.sensors.baros)
    sim.close()


# ------------------------------------------------------------------ rotor inflow
def test_static_hover_is_exactly_the_baseline_rotor(aero):
    tau, w = solve_inflow(0.0, 0.0, aero)
    assert tau == pytest.approx(1.0, abs=1e-12) and w == pytest.approx(1.0, abs=1e-12)
    assert torque_ratio(0.0, 0.0, w, tau, aero) == pytest.approx(1.0, abs=1e-12)
    # Derived blade pitch and figure of merit are physically plausible for a 15-inch two-blade prop.
    assert 8 < math.degrees(3 * aero.theta3) < 20
    assert 0.5 < aero.ct0 ** 1.5 / math.sqrt(2) / aero.cq0 < 0.8


def test_climb_slope_matches_closed_form_momentum_blade_element(aero):
    """d tau / d x at hover = -c2 / (2 + c2), c2 = lambda0 / (2 (theta/3 - lambda0/2)) (derived in rotor_aero)."""
    c2 = aero.lambda0 / (2 * (aero.theta3 - aero.lambda0 / 2))
    h = 1e-5
    slope = (solve_inflow(h, 0.0, aero)[0] - solve_inflow(-h, 0.0, aero)[0]) / (2 * h)
    assert slope == pytest.approx(-c2 / (2 + c2), rel=1e-5)
    # Thrust falls monotonically with climb speed (propeller C_T(J) behaviour).
    taus = [solve_inflow(x / 10, 0.0, aero)[0] for x in range(0, 15)]
    assert all(a > b for a, b in zip(taus, taus[1:]))


def test_translational_lift_lowers_cruise_power(params, aero):
    """At 1 v_h edgewise speed, the rotor speed that gives hover thrust needs clearly less shaft power."""
    vh = aero.induced_hover_velocity(params.hover_omega)
    speed = vh
    omega = params.hover_omega
    for _ in range(50):           # fixed point: tau(omega) * omega^2 = omega_hover^2
        tau, w = solve_inflow(0.0, speed / aero.induced_hover_velocity(omega), aero)
        omega = params.hover_omega / math.sqrt(tau)
    y = speed / aero.induced_hover_velocity(omega)
    tau, w = solve_inflow(0.0, y, aero)
    power_ratio = torque_ratio(0.0, y, w, tau, aero) * (omega / params.hover_omega) ** 3
    assert tau > 1.05 and omega < params.hover_omega
    assert 0.7 < power_ratio < 0.95


@pytest.mark.parametrize("x", [-4.0, -2.0, -1.3, -0.9, -0.4, 0.0, 0.3, 1.0, 3.0, 8.0])
@pytest.mark.parametrize("y", [0.0, 0.05, 0.5, 1.5, 4.0])
def test_inflow_solver_is_robust_and_consistent_over_the_envelope(aero, x, y):
    for guess in (0.0, 1.0, 5.0):
        tau, w = solve_inflow(x, y, aero, guess)
        assert math.isfinite(tau) and math.isfinite(w) and 0.0 <= tau <= aero.tau_max and w >= 0.0
        if 0.0 < tau < aero.tau_max:     # unclamped: the momentum relation holds at the returned point
            assert w * math.sqrt(y * y + (x + w) ** 2) == pytest.approx(tau, abs=1e-8)


def test_vortex_ring_band(aero):
    assert vrs_severity(0.0, 0.0, aero) == 0.0
    assert vrs_severity(-0.2, 0.0, aero) == 0.0          # managed 1.2 m/s descent is ~0.22 v_h: outside
    assert vrs_severity(-2.5, 0.0, aero) == 0.0          # windmill-brake state
    peak = vrs_severity(-(aero.vrs_lower + aero.vrs_upper) / 2, 0.0, aero)
    assert peak == pytest.approx(1.0)
    assert vrs_severity(-1.0, 1.5, aero) < 0.05 * vrs_severity(-1.0, 0.0, aero)   # edgewise flow clears the ring


# ------------------------------------------------------------------ plant integration
def _vehicle(fidelity, altitude=30.0, vel=(0.0, 0.0, 0.0), seed=1):
    p = AircraftParams.load()
    v = Vehicle(p, Environment(EnvironmentConfig(), seed=1), position_ned=(0.0, 0.0, -altitude),
                fidelity=Fidelity.parse(fidelity), seed=seed)
    v.s.vel = vel
    v.rotor_omega = [p.hover_omega] * 4
    v.rotor_domega = [0.0] * 4
    return p, v


def test_rotor_drag_equals_legacy_linear_drag_at_hover_and_scales_with_rotor_speed():
    """The default H-force coefficient reproduces the legacy 0.35 N/(m/s) at hover rotor speed (times rho/rho0,
    which the legacy constant ignored); unlike the legacy constant it scales with rotor speed."""
    p, drag = _vehicle({"rotor_drag": True}, vel=(2.0, -1.0, 0.0))
    rho_ratio = drag.env.air(drag.s.pos[2])[2] / RHO0
    drag._derivative(drag.s.pos, drag.s.vel, drag.s.q, drag.s.omega, record=True)
    assert drag.rotor_drag_force[0] == pytest.approx(-p.drag_lin[0] * rho_ratio * 2.0, rel=1e-9)
    assert drag.rotor_drag_force[1] == pytest.approx(p.drag_lin[1] * rho_ratio * 1.0, rel=1e-9)
    _, base = _vehicle("baseline", vel=(2.0, -1.0, 0.0))
    _, a0, _, _ = base._derivative(base.s.pos, base.s.vel, base.s.q, base.s.omega)
    _, a1, _, _ = drag._derivative(drag.s.pos, drag.s.vel, drag.s.q, drag.s.omega)
    assert a1[0] - a0[0] == pytest.approx(-p.drag_lin[0] * 2.0 * (rho_ratio - 1.0) / p.mass, rel=1e-6)
    p, slow = _vehicle({"rotor_drag": True}, vel=(2.0, 0.0, 0.0))
    slow.rotor_omega = [p.hover_omega / 2] * 4
    slow._derivative(slow.s.pos, slow.s.vel, slow.s.q, slow.s.omega, record=True)
    assert slow.rotor_drag_force[0] == pytest.approx(-0.5 * p.drag_lin[0] * rho_ratio * 2.0, rel=1e-9)


def test_blade_flapping_moment_pitches_nose_up_in_forward_flight():
    _, base = _vehicle("baseline", vel=(5.0, 0.0, 0.0))
    _, flap = _vehicle({"rotor_drag": True}, vel=(5.0, 0.0, 0.0))
    alpha0 = base._derivative(base.s.pos, base.s.vel, base.s.q, base.s.omega)[3]
    alpha1 = flap._derivative(flap.s.pos, flap.s.vel, flap.s.q, flap.s.omega)[3]
    assert abs(alpha0[1]) < 1e-9 and alpha1[1] > 0.0 and abs(alpha1[0]) < 1e-9


def test_climbing_rotor_loses_thrust_and_vrs_descent_is_logged():
    p, climb = _vehicle("realistic", vel=(0.0, 0.0, -3.0))
    climb.step((0.4,) * 4, True, 0.001)
    assert max(climb.thrust_ratio) < 0.9
    p, sink = _vehicle("realistic", vel=(0.0, 0.0, 5.0), altitude=60.0)
    severities, ratios = [], []
    for _ in range(300):
        sink.s.vel = (0.0, 0.0, 5.0)        # hold the sink rate: isolate the rotor model from the dynamics
        sink.step((0.4,) * 4, True, 0.001)
        severities.append(sink.aero.vrs_max)
        ratios.append(tuple(sink.thrust_ratio))
    assert min(severities) > 0.8
    assert any(e["event"] == "vortex_ring_state" for e in sink.events)
    assert statistics.pstdev([r[0] for r in ratios]) > 0.01      # fluctuating thrust ...
    assert len({round(x, 9) for x in ratios[-1]}) == 4             # ... independently per rotor


# ------------------------------------------------------------------ Dryden turbulence
def test_dryden_scales_follow_mil_low_altitude_formulas():
    l_uv, l_w = scale_lengths(30 * FT)
    assert l_w == pytest.approx(30 * FT)
    assert l_uv == pytest.approx(30 / (0.177 + 0.000823 * 30) ** 1.2 * FT)
    assert horizontal_sigma_ratio(1000 * FT) == pytest.approx(1.0)
    assert horizontal_sigma_ratio(5.0) > horizontal_sigma_ratio(50.0) > 1.0


def _autocorr(x, lag):
    m = statistics.fmean(x)
    num = sum((a - m) * (b - m) for a, b in zip(x, x[lag:]))
    return num / sum((a - m) ** 2 for a in x)


def test_dryden_variance_and_spectral_shape():
    """Unit-variance check, and the lateral (second-order) correlation at one time constant is
    (1 - 1/2) e^-1 = 0.184 versus e^-1 = 0.368 for the first-order longitudinal component."""
    turb = DrydenTurbulence(1.0, 1.0, random.Random(4))
    h, speed, dt = 20 * FT, 30.0, 0.01      # b = L/V ~ 1.46 s: ~3400 correlation times in the sample
    l_uv, _ = scale_lengths(h)
    sigma_h, _ = turb.sigmas(h)
    u, v = [], []
    for _ in range(500_000):
        gn, ge, _ = turb.step(dt, h, speed, 0.0)
        u.append(gn)
        v.append(ge)
    assert statistics.pstdev(u) == pytest.approx(sigma_h, rel=0.08)
    assert statistics.pstdev(v) == pytest.approx(sigma_h, rel=0.08)
    lag = round(l_uv / speed / dt)
    assert _autocorr(u, lag) == pytest.approx(math.exp(-1), abs=0.06)
    assert _autocorr(v, lag) == pytest.approx(0.5 * math.exp(-1), abs=0.06)


def test_environment_dryden_shear_scales_only_the_mean_and_is_deterministic():
    wind = WindConfig(mean_ned_mps=(4.0, 0.0, 0.0), gust_sigma_mps=(1.0, 1.0, 0.5), reference_height_m=10.0,
                      shear_exponent=0.22, turbulence="dryden")
    a, b = Environment(EnvironmentConfig(wind=wind), seed=3), Environment(EnvironmentConfig(wind=wind), seed=3)
    for _ in range(500):
        a.step(0.001, height_m=2.0, vel_ned=(0.0, 0.0, 0.0))
        b.step(0.001, height_m=2.0, vel_ned=(0.0, 0.0, 0.0))
    assert a.wind_ned(height_m=2.0) == b.wind_ned(height_m=2.0)
    low, high = a.wind_ned(height_m=2.0), a.wind_ned(height_m=40.0)
    gust = a.gust
    assert low[0] - gust[0] == pytest.approx(4.0 * 0.2 ** 0.22)
    assert high[0] - gust[0] == pytest.approx(4.0 * 4 ** 0.22)
    with pytest.raises(ValueError):
        Environment(EnvironmentConfig(wind=WindConfig(turbulence="von_karman")), seed=1)


def test_dryden_default_intensity_from_mean_wind_when_preset_has_none():
    env = Environment(EnvironmentConfig(wind=WindConfig(mean_ned_mps=(5.0, 0.0, 0.0), turbulence="dryden")), seed=1)
    assert env.dryden.sigma_v_ref == pytest.approx(0.5)           # sigma_w = 0.1 W20
    calm = Environment(EnvironmentConfig(wind=WindConfig(turbulence="dryden")), seed=1)
    calm.step(0.01, height_m=5.0, vel_ned=(3.0, 0.0, 0.0))
    assert calm.wind_ned() == (0.0, 0.0, 0.0)                     # calm air has no turbulence


# ------------------------------------------------------------------ battery thermal
def test_battery_self_heating_reaches_analytic_steady_state(params):
    """Thermal unit test only (SOC runs out long before; temperature does not depend on it)."""
    b = Battery(params.battery, thermal=True, temperature_c=25.0, ambient_c=25.0)
    for _ in range(5000):
        b.step(60.0, 1.0)                  # ~6 thermal time constants (m c / hA ~ 840 s)
    t = b.thermal_params
    k = b.resistance_scale()
    expected = 25.0 + 60.0 ** 2 * (params.battery.r0 + params.battery.r1) * k / t["cooling_w_per_k"]
    assert b.temperature_c == pytest.approx(expected, abs=0.2)
    assert b.temperature_c > 45.0


def test_cold_pack_sags_more_and_overtemperature_is_reported(params):
    cold = Battery(params.battery, thermal=True, temperature_c=0.0, ambient_c=0.0)
    warm = Battery(params.battery, thermal=True, temperature_c=25.0, ambient_c=25.0)
    plain = Battery(params.battery)
    for bat in (cold, warm, plain):
        bat.step(40.0, 0.001)
    ocv = plain.ocv()
    assert warm.voltage == pytest.approx(plain.voltage, abs=1e-6)          # reference temperature = legacy
    assert (ocv - cold.voltage) / (ocv - warm.voltage) == pytest.approx(math.exp(0.022 * 25), rel=0.02)
    # A hot pack has low resistance: at 45 C ambient even 80 A cools it. Heat-soaked (65 C) and 150 A heats it.
    hot = Battery(params.battery, thermal=True, temperature_c=69.995, ambient_c=65.0)
    hot.step(150.0, 1.0)
    assert {e["event"] for e in hot.events} == {"battery_hot", "battery_overtemperature"}


# ------------------------------------------------------------------ sensor warm-up
def test_sensor_die_warms_up_from_ambient():
    sim = Simulation(SimConfig(seed=2, ambient_c=10.0, fidelity={"sensor_warmup": True}))
    imu0, bmi088 = sim.sensors.imus[0], sim.sensors.imus[2]
    assert imu0.die_temperature(0.0, 10.0) == pytest.approx(10.0)
    assert imu0.die_temperature(120.0, 10.0) == pytest.approx(10.0 + 8.0 * (1 - math.exp(-1)))
    assert imu0.die_temperature(2000.0, 10.0) == pytest.approx(18.0, abs=1e-3)
    assert bmi088.die_temperature(1e4, 10.0) == pytest.approx(45.0, abs=1e-6)           # heater setpoint
    assert bmi088.die_temperature(30.0, 10.0) < 45.0
    sim.close()


# ------------------------------------------------------------------ closed loop
def _hover(sim):
    if sim.step_index % 20 == 0:
        t = sim.t
        sim.set_command(CommandFrame(time_us=sim.time_us, arm=ARM if t > 0.5 else ARM_KEEP, mode=MODE_ALT_HOLD,
                                     sticks=(0, 0, 0, 0.0 if t < 1.0 else (0.8 if t < 3.0 else 0.5))))


def test_firmware_flies_alt_hold_in_realistic_gusty_air_deterministically():
    def flight():
        sim = Simulation(SimConfig(seed=3, environment=environment_config("gusty"), fidelity="realistic"))
        sim.run(6.0, _hover)
        out = (sim.vehicle.s.pos, sim.vehicle.s.q, sim.actuator.motor, sim.vehicle.battery.temperature_c,
               tuple(sim.vehicle.thrust_ratio))
        assert sim.actuator.armed and sim.actuator.mode_name == "ALT_HOLD"
        assert -4.5 < sim.vehicle.s.pos[2] < -1.5
        assert abs(sim.actuator.pos_ned[2] - sim.vehicle.s.pos[2]) < 0.6
        assert sim.health.imu == (0, 0, 0, 0) and sim.health.baro == (0, 0, 0)
        assert sim.vehicle.thrust_ratio != [1.0] * 4
        sim.close()
        return out
    first = flight()
    assert first == flight()


def test_shipped_fidelity_scenarios_load_and_build():
    for name in ("realistic_route", "vrs_throttle_chop"):
        sc = Scenario.load(ROOT / "configs" / "sim" / "scenarios" / f"{name}.yaml")
        assert sc.fidelity == "realistic"
        sim = build(sc)
        assert sim.fidelity == PROFILES["realistic"] and sim.vehicle.aero is not None
        sim.close()


def test_chaos_backend_runs_the_same_rotor_model():
    from saarthi.ue.chaos import ChaosVehicle
    p = AircraftParams.load()
    v = ChaosVehicle(p, Environment(EnvironmentConfig(), seed=1), position_ned=(0, 0, -20),
                     fidelity=PROFILES["realistic"], seed=1)
    v.s.vel = (0.0, 0.0, -3.0)
    v.rotor_omega = [p.hover_omega] * 4
    v.step((0.4,) * 4, True, 0.001)
    assert max(v.thrust_ratio) < 0.9 and v.battery.thermal
