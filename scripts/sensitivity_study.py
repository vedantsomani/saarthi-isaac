"""Global sensitivity of mission outcomes to the PROVISIONAL aircraft parameters (Morris method).

The *true* plant parameters are swept over their stated uncertainty while the firmware keeps the
nominal values (it is tuned on the nominal model, as a real controller would be). All runs share one
seed (common random numbers), so output differences come from the parameters, not sensor noise.
The ranking says which unmeasured quantities most deserve a measurement first.

Example (about 15 min on 14 workers):
  .venv-sim\\Scripts\\python.exe scripts\\sensitivity_study.py --trajectories 10
Writes logs/research/sensitivity_<scenario>_<time>/ (design.json, runs.json, results.json, results.md,
morris.png).
"""
from __future__ import annotations

import argparse
from datetime import datetime
import json
from pathlib import Path
import sys
import time

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))

# Ranges: the uncertainty annotated in the aircraft YAML where it exists (mass +/-0.40 kg, inertia +/-30 %),
# otherwise engineering judgement for an unmeasured 650-class quad (documented in docs/sim/RESEARCH.md).
FACTORS = [
    ("mass_kg", 2.90, 3.70, "kg"),
    ("inertia_scale", 0.70, 1.30, "x"),
    ("thrust_coeff_scale", 0.85, 1.15, "x"),
    ("figure_of_merit", 0.50, 0.72, "-"),       # sets k_Q from k_T; nominal 0.61; small rotors ~0.5-0.7
    ("motor_tau_scale", 0.60, 1.60, "x"),
    ("parasite_drag_scale", 0.50, 1.50, "x"),
    ("rotor_drag_coeff", 1.2e-4, 3.7e-4, "N s/(m rad)"),
    ("blade_solidity", 0.07, 0.13, "-"),
    ("battery_r0_scale", 0.60, 1.60, "x"),
    ("vrs_mean_loss", 0.10, 0.40, "-"),
    ("motor_efficiency", 0.70, 0.85, "-"),
]
OUTPUTS = {
    "realistic_route": ["energy_ah", "offboard_path_deviation_rms_m", "max_tilt_deg", "min_battery_v",
                        "final_distance_from_home_m"],
    "vrs_throttle_chop": ["manual_peak_sink_mps", "manual_body_rate_rms_radps", "energy_ah", "max_descent_rate_mps"],
}


def plot(results: list[dict], outputs, factors: dict, path: Path) -> None:
    """One panel per output: factors sorted by full-range effect mu* x (high - low), with its bootstrap 95 % CI
    (also range-scaled) and the range-scaled sigma as a second marker. Range scaling makes factors with
    different units comparable; raw mu* is per unit of each factor and is not."""
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig, axes = plt.subplots(1, len(outputs), figsize=(3.6 * len(outputs), 4.2), constrained_layout=True)
    axes = np.atleast_1d(axes)
    for ax, name in zip(axes, outputs):
        rows = sorted((r for r in results if r["output"] == name), key=lambda r: r["mu_star_range"])
        span = [factors[r["factor"]] for r in rows]
        y = np.arange(len(rows))
        eff = np.array([r["mu_star_range"] for r in rows])
        lo = np.array([r["mu_star_ci"][0] * s for r, s in zip(rows, span)])
        hi = np.array([r["mu_star_ci"][1] * s for r, s in zip(rows, span)])
        ax.barh(y, eff, color="#2a6f97", xerr=[eff - lo, hi - eff], error_kw={"lw": 0.8, "capsize": 2})
        ax.plot([r["sigma"] * s for r, s in zip(rows, span)], y, "o", ms=3, color="#c1121f", label="sigma x range")
        ax.set_yticks(y, [r["factor"].replace("_scale", "") for r in rows], fontsize=7)
        ax.set_title(name, fontsize=9)
        ax.set_xlabel("output change over the factor's full range", fontsize=8)
        ax.grid(axis="x", alpha=0.3)
        ax.legend(fontsize=7, loc="lower right")
    fig.savefig(path, dpi=150)


def main() -> int:
    from saarthi.research import morris
    from saarthi.research.campaign import RunSpec, run_many
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--scenario", default="realistic_route", choices=sorted(OUTPUTS))
    ap.add_argument("--trajectories", type=int, default=10)
    ap.add_argument("--seed", type=int, default=1, help="common simulation seed for every run")
    ap.add_argument("--design-seed", type=int, default=11)
    ap.add_argument("--fidelity", default="realistic", choices=["baseline", "realistic"])
    ap.add_argument("--workers", type=int)
    ap.add_argument("--output", type=Path)
    ap.add_argument("--replot", type=Path, help="redraw morris.png of an existing study directory and exit")
    a = ap.parse_args()
    if a.replot:
        results = json.loads((a.replot / "results.json").read_text(encoding="utf-8"))
        spans = {n: hi - lo for n, lo, hi, _ in json.loads((a.replot / "design.json").read_text(encoding="utf-8"))["factors"]}
        outputs = list(dict.fromkeys(r["output"] for r in results))
        plot(results, outputs, spans, a.replot / "morris.png")
        print(f"REPLOT_DONE {a.replot / 'morris.png'}")
        return 0
    factors = [morris.Factor(n, lo, hi, u) for n, lo, hi, u in FACTORS]
    if a.fidelity == "baseline":     # these parameters do nothing without the realistic models
        factors = [f for f in factors if f.name not in ("rotor_drag_coeff", "blade_solidity", "vrs_mean_loss")]
    k = len(factors)
    design = morris.trajectories(k, a.trajectories, seed=a.design_seed)
    out = a.output or ROOT / "logs" / "research" / f"sensitivity_{a.scenario}_{datetime.now():%Y%m%d_%H%M%S}"
    out.mkdir(parents=True, exist_ok=True)
    scen = str(ROOT / "configs" / "sim" / "scenarios" / f"{a.scenario}.yaml")
    points = design.reshape(-1, k)
    specs = [RunSpec(scen, a.seed, a.fidelity, plant={f.name: f.scale(u) for f, u in zip(factors, row)}, tag=str(i))
             for i, row in enumerate(points)]
    (out / "design.json").write_text(json.dumps({"factors": FACTORS, "unit_design": design.tolist(),
                                                 "trajectories": a.trajectories, "design_seed": a.design_seed,
                                                 "sim_seed": a.seed, "fidelity": a.fidelity}, indent=1),
                                     encoding="utf-8")
    t0 = time.perf_counter()
    runs = run_many(specs, workers=a.workers,
                    progress=lambda d, n: print(f"\r{d}/{n} runs {time.perf_counter() - t0:6.0f} s", end="", flush=True))
    print()
    (out / "runs.json").write_text(json.dumps(runs, indent=1), encoding="utf-8")
    outputs = OUTPUTS[a.scenario]
    y = {name: np.array([r[name] for r in runs]).reshape(a.trajectories, k + 1) for name in outputs}
    results = morris.analyse(factors, design, y, seed=3)
    (out / "results.json").write_text(json.dumps([r.to_dict() for r in results], indent=1), encoding="utf-8")
    lines = [f"# Morris sensitivity: {a.scenario} ({a.fidelity}, r={a.trajectories}, {len(runs)} runs)", ""]
    for name in outputs:
        lines += [f"## {name}", "", "| rank | factor | range | full-range effect | mu* [95 % CI] | mu | sigma |",
                  "|---|---|---|---|---|---|---|"]
        for i, r in enumerate(morris.ranking(results, name), 1):
            f = next(f for f in factors if f.name == r.factor)
            lines.append(f"| {i} | {r.factor} | {f.low:g}-{f.high:g} {f.unit} | {r.mu_star_range:.4g} | "
                         f"{r.mu_star:.4g} [{r.mu_star_ci[0]:.3g}, {r.mu_star_ci[1]:.3g}] | {r.mu:+.4g} | {r.sigma:.4g} |")
        lines.append("")
    lines.append("full-range effect = mu* x (high - low): typical output change for a full swing of that factor.")
    (out / "results.md").write_text("\n".join(lines) + "\n", encoding="utf-8")
    plot([r.to_dict() for r in results], outputs, {f.name: f.high - f.low for f in factors}, out / "morris.png")
    print("\n".join(lines))
    print(f"SENSITIVITY_DONE {out}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
