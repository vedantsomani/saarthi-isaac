"""Validate the simulator's force-model structures against real quadrotor flight data (NeuroBEM).

Fits M0 (static thrust), M1 (+ constant body drag = `baseline`), M2 (rotor drag) and M3 (inflow +
rotor drag = `realistic`) on the training flights and scores them on the authors' held-out test
segments (testset.txt): force RMSE overall and per airspeed band, with segment-bootstrap 95 % CIs.
If the authors' `predictions` folder (BEM+NN model) is present, it is scored on the same samples.

Data (not redistributed; download from https://rpg.ifi.uzh.ch/NeuroBEM.html and cite Bauersfeld et al.,
RSS 2021) into external/datasets/neurobem/: processed_data.zip, testset.txt [, predictions/].

  .venv-sim\\Scripts\\python.exe scripts\\validate_neurobem.py
Writes logs/research/neurobem_validation_<time>/ (results.json, results.md, rmse_by_speed.png).
"""
from __future__ import annotations

import argparse
from datetime import datetime
import hashlib
import json
import math
from pathlib import Path
import sys
import time

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))
DATA = ROOT / "external" / "datasets" / "neurobem"
BANDS = [(0.0, 5.0), (5.0, 10.0), (10.0, 99.0)]
LABELS = {"M0": "M0 static k_T w^2 (no drag)", "M1": "M1 + constant body drag (baseline sim)",
          "M2": "M2 rotor drag (k w v)", "M3": "M3 inflow + rotor drag (realistic sim)",
          "M3p": "M3 with physical blade loading (inflow shape not fitted)",
          "NB": "NeuroBEM BEM+NN (authors' predictions)"}


def sha256(path: Path) -> str:
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def load_predictions(directory: Path, names: set[str], decimate: int) -> dict[str, np.ndarray]:
    out = {}
    for f in directory.rglob("*.csv"):
        stem = f.stem.removeprefix("merged_").removeprefix("bem+nn_")
        if stem in names:
            arr = np.loadtxt(f, delimiter=",")
            out[stem] = arr[::decimate, 29:32]
    return out


def main() -> int:
    from saarthi.research import aero_id as A
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--data", type=Path, default=DATA / "processed_data.zip")
    ap.add_argument("--testset", type=Path, default=DATA / "testset.txt")
    ap.add_argument("--predictions", type=Path, default=DATA / "predictions")
    ap.add_argument("--decimate", type=int, default=8, help="keep every n-th 400 Hz sample (8 -> 50 Hz)")
    ap.add_argument("--rho", type=float, default=1.17, help="air density, kg/m^3 (Zurich, ~430 m AMSL, ISA)")
    ap.add_argument("--mass", type=float, default=0.752,
                    help="mass for f = m a. The authors' released predictions/residuals satisfy residual = 0.752 a - "
                         "prediction exactly, so 0.752 kg scores every model, theirs included, against the same "
                         "target (the Readme's corrected 0.772 kg rescales all forces by +2.7 %%)")
    ap.add_argument("--physical-sigma-a-half", type=float, default=0.35,
                    help="blade loading for M3p: 3 blades x ~12 mm chord (sigma ~0.18) x low-Re lift slope ~4 / 2")
    ap.add_argument("--output", type=Path)
    a = ap.parse_args()
    t0 = time.perf_counter()
    test_names = {line.strip() for line in a.testset.read_text().splitlines() if line.strip()}
    segs = A.load_segments(a.data, decimate=a.decimate)
    kind = A.acceleration_kind(segs)
    train = [s for s in segs if s.name not in test_names]
    test = [s for s in segs if s.name in test_names]
    missing = test_names - {s.name for s in test}
    if missing:
        raise SystemExit(f"test segments missing from the data: {sorted(missing)}")
    f_train = [A.measured_force(s, kind, a.mass) for s in train]
    f_test = [A.measured_force(s, kind, a.mass) for s in test]
    print(f"{len(train)} train / {len(test)} test segments, {sum(len(s.data) for s in train)} / "
          f"{sum(len(s.data) for s in test)} samples, acceleration column is {kind}", flush=True)
    models = {m: A.fit(train, f_train, m, rho=a.rho) for m in ("M0", "M1", "M2", "M3")}
    models["M3p"] = A.fit(train, f_train, "M3", rho=a.rho, sigma_grid=[a.physical_sigma_a_half])
    preds = {m: [A.predict(f, s) for s in test] for m, f in models.items()}
    if a.predictions.exists():
        theirs = load_predictions(a.predictions, test_names, a.decimate)
        if set(theirs) == test_names:
            preds["NB"] = [theirs[s.name][: len(s.data)] for s in test]
    obs = np.concatenate(f_test)
    speed = np.concatenate([np.sqrt(s["vel_x"] ** 2 + s["vel_y"] ** 2 + s["vel_z"] ** 2) for s in test])
    results = {}
    for m, p in preds.items():
        pred = np.concatenate(p)
        e = A.errors(pred, obs)
        sq = [np.sum((pp - oo) ** 2, -1) for pp, oo in zip(p, f_test)]
        sq_xy = [np.sum((pp[:, :2] - oo[:, :2]) ** 2, -1) for pp, oo in zip(p, f_test)]
        sq_z = [(pp[:, 2] - oo[:, 2]) ** 2 for pp, oo in zip(p, f_test)]
        e["ci_xyz"] = A.segment_bootstrap(sq)
        e["ci_xy"] = A.segment_bootstrap(sq_xy)
        e["ci_z"] = A.segment_bootstrap(sq_z)
        e["bands"] = {}
        for lo, hi in BANDS:
            sel = (speed >= lo) & (speed < hi)
            if sel.sum():
                eb = A.errors(pred[sel], obs[sel])
                e["bands"][f"{lo:g}-{hi:g} m/s"] = {k: eb[k] for k in ("rmse_xy", "rmse_z", "rmse_xyz", "n")}
        results[m] = e
    sq_total = {m: [np.sum((pp - oo) ** 2, -1) for pp, oo in zip(p, f_test)] for m, p in preds.items()}
    pairs = [("M2", "M1"), ("M3", "M1"), ("M3p", "M1"), ("M3p", "M2"), ("M3p", "M3")]
    if "NB" in preds:
        pairs.append(("NB", "M3p"))
    paired = {f"{x} - {y}": A.paired_segment_bootstrap(sq_total[x], sq_total[y]) for x, y in pairs}
    coef = {m: {"x": None if f.coef_x is None else f.coef_x.tolist(), "y": None if f.coef_y is None else f.coef_y.tolist(),
                "z": f.coef_z.tolist(), **{k: v for k, v in f.extra.items() if k != "profile"}} for m, f in models.items()}
    m3 = models["M3"]
    theta3, lambda0 = A.inflow_shape(float(m3.coef_z[0]), m3.extra["sigma_a_half"], radius=A.NEUROBEM_PROP_RADIUS_M,
                                     rho=a.rho)
    physics = {"C_T0": float(m3.coef_z[0]) / (a.rho * math.pi * A.NEUROBEM_PROP_RADIUS_M ** 4),
               "lambda0": lambda0, "blade_pitch_075R_deg": math.degrees(3 * theta3),
               "sigma_a_half": m3.extra["sigma_a_half"],
               "hover_rotor_speed_radps": math.sqrt(a.mass * A.G / (4 * float(models["M0"].coef_z[0])))}
    out = a.output or ROOT / "logs" / "research" / f"neurobem_validation_{datetime.now():%Y%m%d_%H%M%S}"
    out.mkdir(parents=True, exist_ok=True)
    report = {"dataset": {"source": "https://rpg.ifi.uzh.ch/NeuroBEM.html", "file": str(a.data.name),
                          "sha256": sha256(a.data), "decimate": a.decimate, "acceleration_column": kind,
                          "train_segments": len(train), "test_segments": sorted(test_names), "rho": a.rho,
                          "mass_kg": a.mass, "prop_radius_m": A.NEUROBEM_PROP_RADIUS_M},
              "results": results, "paired_total_rmse_differences": paired, "coefficients": coef,
              "identified_physics_M3": physics,
              "blade_loading_profile_train": models["M3"].extra["profile"],
              "wall_s": round(time.perf_counter() - t0, 1)}
    (out / "results.json").write_text(json.dumps(report, indent=1), encoding="utf-8")
    lines = ["# Force-model validation on NeuroBEM held-out flights", "",
             f"{len(train)} training / {len(test)} test segments (authors' split), {a.decimate}x decimated, "
             f"acceleration column: {kind}. RMSE in newtons; 95 % CI by test-segment bootstrap.", "",
             "| model | RMSE xy [95 % CI] | RMSE z [95 % CI] | RMSE total [95 % CI] |", "|---|---|---|---|"]
    for m, e in results.items():
        lines.append(f"| {LABELS[m]} | {e['rmse_xy']:.3f} [{e['ci_xy'][0]:.3f}, {e['ci_xy'][1]:.3f}] | "
                     f"{e['rmse_z']:.3f} [{e['ci_z'][0]:.3f}, {e['ci_z'][1]:.3f}] | "
                     f"{e['rmse_xyz']:.3f} [{e['ci_xyz'][0]:.3f}, {e['ci_xyz'][1]:.3f}] |")
    lines += ["", "Paired total-force RMSE differences on identical test samples (segment bootstrap):", "",
              "| comparison | diff [N] [95 % CI] | P(boot diff >= 0) | segments where first is better |",
              "|---|---|---|---|"]
    for k, d in paired.items():
        lines.append(f"| {k} | {d['diff']:+.3f} [{d['ci'][0]:+.3f}, {d['ci'][1]:+.3f}] | {d['p_boot_ge_0']:.4f} | "
                     f"{d['segments_a_better']}/{d['segments']} |")
    lines += ["", "Total-force RMSE by airspeed band:", "", "| model | " + " | ".join(results["M0"]["bands"]) + " |",
              "|---|" + "---|" * len(results["M0"]["bands"])]
    for m, e in results.items():
        lines.append(f"| {m} | " + " | ".join(f"{b['rmse_xyz']:.3f}" for b in e["bands"].values()) + " |")
    lines += ["", "Identified M3 physics: " + ", ".join(f"{k} = {v:.4g}" for k, v in physics.items())]
    (out / "results.md").write_text("\n".join(lines) + "\n", encoding="utf-8")
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        fig, ax = plt.subplots(figsize=(6.4, 3.8), constrained_layout=True)
        names = list(results["M0"]["bands"])
        x = np.arange(len(names))
        width = 0.8 / len(results)
        for i, (m, e) in enumerate(results.items()):
            ax.bar(x + (i - (len(results) - 1) / 2) * width, [e["bands"][n]["rmse_xyz"] for n in names], width, label=m)
        ax.set_xticks(x, names)
        ax.set_ylabel("total force RMSE [N]")
        ax.set_xlabel("airspeed band (held-out test flights)")
        ax.legend(fontsize=8)
        ax.grid(axis="y", alpha=0.3)
        fig.savefig(out / "rmse_by_speed.png", dpi=150)
        prof = models["M3"].extra["profile"]
        fig, ax = plt.subplots(figsize=(5.6, 3.6), constrained_layout=True)
        ax.semilogx([q["sigma_a_half"] for q in prof], [q["train_rmse_z"] for q in prof], "o-", ms=3, label="M3 (inflow)")
        m2_train = float(np.sqrt(np.mean(np.concatenate(
            [(A.predict(models["M2"], s)[:, 2] - fo[:, 2]) ** 2 for s, fo in zip(train, f_train)]))))
        ax.axhline(m2_train, color="gray", ls="--", label="M2 (no inflow model)")
        ax.axvline(a.physical_sigma_a_half, color="#c1121f", ls=":", label="physical estimate")
        ax.set_xlabel("blade loading sigma*a/2")
        ax.set_ylabel("training F_z RMSE [N]")
        ax.legend(fontsize=8)
        ax.grid(alpha=0.3)
        fig.savefig(out / "blade_loading_profile.png", dpi=150)
    except ImportError:
        pass
    print("\n".join(lines))
    print(f"NEUROBEM_VALIDATION_DONE {out}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
