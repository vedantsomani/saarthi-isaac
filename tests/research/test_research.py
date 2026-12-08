"""Research tooling: statistics, Morris sensitivity, force-model identification, campaign runner."""
from __future__ import annotations

import math
from pathlib import Path

import numpy as np
import pytest
import yaml

from saarthi.research import aero_id, morris, stats
from saarthi.research.campaign import PLANT_FACTORS, RunSpec, perturbed_aircraft, run_one
from saarthi.simcore.rotor_aero import RotorAeroParams, solve_inflow
from saarthi.simcore.vehicle import DEFAULT_AIRCRAFT, AircraftParams

ROOT = Path(__file__).resolve().parents[2]


# ------------------------------------------------------------------ statistics
def test_holm_matches_hand_computation():
    assert stats.holm([0.01, 0.04, 0.03, 0.20]) == pytest.approx([0.04, 0.09, 0.09, 0.20])
    assert stats.holm([0.5, 0.9]) == pytest.approx([1.0, 1.0])


def test_exact_sign_flip_p_values():
    assert stats.sign_flip_p_value([1, 2, 3, 4]) == pytest.approx(2 / 16)       # only all-+ and all-- as extreme
    assert stats.sign_flip_p_value([0, 0]) == 1.0
    assert stats.sign_flip_p_value([1, -1, 1, -1]) == 1.0
    d = np.random.default_rng(3).normal(0.4, 1.0, 14)
    exact = stats.sign_flip_p_value(d)
    mc = stats.sign_flip_p_value(d, exact_limit=5, samples=400_000, seed=1)
    assert mc == pytest.approx(exact, abs=0.01)


def test_paired_family_detects_a_real_shift_and_not_noise():
    rng = np.random.default_rng(0)
    a = rng.normal(10, 1, 20)
    shifted = a + 0.5 + rng.normal(0, 0.1, 20)
    noise = a + rng.normal(0, 0.1, 20)
    res = {r.metric: r for r in stats.paired_family({"shift": (a, shifted), "none": (a, noise)})}
    assert stats.is_significant(res["shift"]) and res["shift"].ci_low > 0.3
    assert not stats.is_significant(res["none"])
    assert res["shift"].p_holm >= res["shift"].p_value
    with pytest.raises(ValueError):
        stats.paired("bad", [1.0], [2.0])


# ------------------------------------------------------------------ Morris
def test_morris_design_moves_one_factor_by_delta():
    d = morris.trajectories(5, 7, levels=4, seed=2)
    assert d.shape == (7, 6, 5) and d.min() >= 0.0 and d.max() <= 1.0
    steps = np.diff(d, axis=1)
    assert np.all((np.abs(steps) > 1e-12).sum(-1) == 1)
    assert np.allclose(np.abs(steps[np.abs(steps) > 1e-12]), 2 / 3)
    assert np.all((np.abs(steps) > 1e-12).sum(1) == 1)       # every factor moves exactly once per trajectory


def test_morris_recovers_known_effects():
    factors = [morris.Factor("a", 0, 2), morris.Factor("b", -1, 1), morris.Factor("c", 5, 6)]
    design = morris.trajectories(3, 30, seed=4)
    xs = np.stack([[f.scale(u) for f, u in zip(factors, row)] for row in design.reshape(-1, 3)])
    y = (3 * xs[:, 0] + xs[:, 1] ** 2).reshape(30, 4)
    res = {r.factor: r for r in morris.analyse(factors, design, {"y": y})}
    assert res["a"].mu == pytest.approx(3.0) and res["a"].sigma == pytest.approx(0.0, abs=1e-12)
    assert res["c"].mu_star == 0.0
    assert res["b"].sigma > 0                                   # non-linear factor shows spread
    assert [r.factor for r in morris.ranking(list(res.values()), "y")] == ["a", "b", "c"]


# ------------------------------------------------------------------ force-model identification
def test_vectorised_inflow_matches_scalar_solver():
    p = AircraftParams.load()
    ap = RotorAeroParams.from_aircraft({}, kt=p.kt, kq=p.kq, radius=p.prop_radius, hover_omega=p.hover_omega,
                                       drag_lin_xy=0.35)
    xs, ys = np.meshgrid(np.linspace(-3, 6, 37), np.linspace(0, 5, 21))
    tau, w = aero_id.solve_inflow_np(xs.ravel(), ys.ravel(), ap.theta3, ap.lambda0, ap.tau_max)
    ref = np.array([solve_inflow(x, y, ap)[0] for x, y in zip(xs.ravel(), ys.ravel())])
    # The descent branch can have two roots; both solvers must agree wherever the root is unique (x >= -0.2).
    unique = xs.ravel() >= -0.2
    assert np.allclose(tau[unique], ref[unique], atol=1e-8)
    assert np.all(np.isfinite(tau)) and np.all((tau >= 0) & (tau <= ap.tau_max))


def test_body_rotation_and_acceleration_convention():
    q = np.array([[0.0, 0.0, math.sin(math.pi / 4), math.cos(math.pi / 4)]])     # yaw +90 deg, xyzw
    assert aero_id.rotate_world_to_body(q, np.array([[0.0, 1.0, 0.0]])) == pytest.approx(np.array([[1.0, 0.0, 0.0]]))
    seg = aero_id.Segment("s", np.zeros((10, 29)))
    seg.data[:, aero_id.COLS.index("qw")] = 1.0
    assert aero_id.acceleration_kind([seg]) == "kinematic"
    f = aero_id.measured_force(seg, "kinematic", mass=2.0)           # hovering: needs +2 g of force upwards
    assert f[0] == pytest.approx([0.0, 0.0, 2.0 * aero_id.G])
    seg.data[:, aero_id.COLS.index("acc_z")] = aero_id.G
    assert aero_id.acceleration_kind([seg]) == "specific"


def _synthetic(n, rng, c_t=1.5e-6, k_d=2.0e-5, q=0.01, k_z=3e-5, sigma_a_half=None):
    d = np.zeros((n, 29))
    d[:, aero_id.COLS.index("qw")] = 1.0
    for i in range(1, 5):
        d[:, aero_id.COLS.index(f"mot{i}")] = rng.uniform(800, 2500, n)
    for k in ("vel_x", "vel_y", "vel_z"):
        d[:, aero_id.COLS.index(k)] = rng.uniform(-8, 8, n) if k != "vel_z" else rng.uniform(-3, 3, n)
    seg = aero_id.Segment("syn", d)
    w = np.stack([seg[f"mot{i}"] for i in range(1, 5)], -1)
    vx, vy, vz = seg["vel_x"], seg["vel_y"], seg["vel_z"]
    if sigma_a_half is None:
        fz = c_t * (w * w).sum(-1) - k_z * w.sum(-1) * vz - 0.02 * np.abs(vz) * vz
    else:
        tau = aero_id._hub_inflow_tau(seg, c_t, sigma_a_half, radius=0.0635, rho=1.17)
        fz = c_t * (w * w * tau).sum(-1) - 0.02 * np.abs(vz) * vz
    f = np.stack([-k_d * w.sum(-1) * vx - q * np.abs(vx) * vx, -k_d * w.sum(-1) * vy - q * np.abs(vy) * vy, fz], -1)
    return seg, f + rng.normal(0, 0.05, f.shape)


def test_rotor_drag_model_is_identified_from_synthetic_flight():
    rng = np.random.default_rng(1)
    seg, f = _synthetic(4000, rng)
    m2 = aero_id.fit([seg], [f], "M2")
    assert m2.coef_x[0] == pytest.approx(-2.0e-5, rel=0.02) and m2.coef_z[0] == pytest.approx(1.5e-6, rel=0.01)
    m1 = aero_id.fit([seg], [f], "M1")
    test, ft = _synthetic(2000, np.random.default_rng(2))
    assert aero_id.errors(aero_id.predict(m2, test), ft)["rmse_xy"] < 0.5 * aero_id.errors(aero_id.predict(m1, test), ft)["rmse_xy"]


def test_inflow_model_recovers_blade_loading_from_synthetic_flight():
    rng = np.random.default_rng(5)
    seg, f = _synthetic(3000, rng, sigma_a_half=0.45)
    m3 = aero_id.fit([seg], [f], "M3", sigma_grid=np.linspace(0.15, 1.5, 28))
    assert m3.extra["sigma_a_half"] == pytest.approx(0.45, abs=0.06)
    assert m3.coef_z[0] == pytest.approx(1.5e-6, rel=0.02)
    lo, hi = aero_id.segment_bootstrap([np.ones(10), np.ones(20) * 4])
    assert 1.0 <= lo <= hi <= 2.0


def test_paired_segment_bootstrap_resolves_a_consistent_improvement():
    rng = np.random.default_rng(0)
    hard = [np.full(50, rng.uniform(0.5, 9.0)) for _ in range(12)]         # very different segment difficulty
    better = [h * 0.8 for h in hard]                                       # model a is 10 % better in RMSE everywhere
    d = aero_id.paired_segment_bootstrap(better, hard)
    assert d["diff"] < 0 and d["ci"][1] < 0 and d["p_boot_ge_0"] == 0.0 and d["segments_a_better"] == 12
    with pytest.raises(ValueError):
        aero_id.paired_segment_bootstrap(better[:3], hard)


# ------------------------------------------------------------------ campaign
def test_plant_perturbation_edits_the_right_values():
    base = yaml.safe_load(Path(DEFAULT_AIRCRAFT).read_text(encoding="utf-8"))
    d = perturbed_aircraft(base, {"mass_kg": 3.6, "inertia_scale": 1.2, "motor_tau_scale": 2.0, "vrs_mean_loss": 0.1,
                                  "rotor_drag_coeff": 3e-4})
    assert d["mass"]["total_kg"]["value"] == 3.6 and d["mass"]["total_kg"]["status"] == "PROVISIONAL"
    assert d["mass"]["inertia_kg_m2"]["value"] == pytest.approx([0.0984, 0.0984, 0.18])
    assert d["motor_esc"]["time_constant_up_s"]["value"] == pytest.approx(0.09)
    assert d["motor_esc"]["time_constant_down_s"]["value"] == pytest.approx(0.15)
    assert d["rotor_aero"]["vortex_ring"]["mean_thrust_loss"] == 0.1 and d["rotor_aero"]["rotor_drag_coefficient"] == 3e-4
    assert base["mass"]["total_kg"]["value"] == 3.30                   # input not mutated
    yaml.safe_dump(perturbed_aircraft(base, {"mass_kg": np.float64(2.9), "inertia_scale": np.float64(0.8)}))
    assert set(PLANT_FACTORS) >= {"mass_kg", "thrust_coeff_scale"}
    with pytest.raises(ValueError):
        perturbed_aircraft(base, {"warp": 1.0})


def test_figure_of_merit_factor_keeps_every_rotor_physical(tmp_path):
    base = yaml.safe_load(Path(DEFAULT_AIRCRAFT).read_text(encoding="utf-8"))
    nominal = AircraftParams.load()
    for kt_scale in (0.85, 1.15):
        for fm in (0.50, 0.61, 0.72):
            d = perturbed_aircraft(base, {"figure_of_merit": fm, "thrust_coeff_scale": kt_scale})
            path = tmp_path / "a.yaml"
            path.write_text(yaml.safe_dump(d), encoding="utf-8")
            p = AircraftParams.load(path)
            ap = RotorAeroParams.from_aircraft(d.get("rotor_aero", {}), kt=p.kt, kq=p.kq, radius=p.prop_radius,
                                               hover_omega=p.hover_omega, drag_lin_xy=0.35)   # raises if unphysical
            assert p.kt == pytest.approx(nominal.kt * kt_scale)
            assert ap.ct0 ** 1.5 / math.sqrt(2) / ap.cq0 == pytest.approx(fm)


def test_path_deviation_geometry():
    from saarthi.research.campaign import _dist_to_segment_sq
    a, b = (0.0, 0.0, -15.0), (-80.0, 0.0, -15.0)
    assert _dist_to_segment_sq((-40.0, 3.0, -15.0), a, b) == pytest.approx(9.0)      # beside the leg
    assert _dist_to_segment_sq((-85.0, 0.0, -15.0), a, b) == pytest.approx(25.0)     # overshoot past the end
    assert _dist_to_segment_sq((1.0, 1.0, -14.0), a, a) == pytest.approx(3.0)        # hold point


def test_campaign_run_is_deterministic_and_keeps_firmware_nominal():
    scen = str(ROOT / "configs" / "sim" / "scenarios" / "vrs_throttle_chop.yaml")
    spec = RunSpec(scen, seed=2, fidelity="realistic", plant={"mass_kg": 3.7}, duration_s=4.0)
    a, b = run_one(spec), run_one(spec)
    assert a == {**b, "wall_s": a["wall_s"]}
    nominal = run_one(RunSpec(scen, seed=2, fidelity="realistic", duration_s=4.0))
    assert a["energy_ah"] > nominal["energy_ah"]                       # heavier aircraft draws more current
    assert math.isnan(a["offboard_path_deviation_rms_m"]) and a["damage_events"] == 0.0
