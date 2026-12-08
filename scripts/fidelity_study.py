"""Matched multi-seed study: how do the `realistic` physics models change mission outcomes vs `baseline`?

Design: for every scenario and seed, the same mission, firmware, sensors and seed are flown under both
profiles (paired units). Per metric: mean paired difference with a 95 % percentile-bootstrap CI over
seeds, exact sign-flip permutation p-value, paired effect size d_z, Holm adjustment across the metric
family of each scenario. Metrics with any non-finite value are reported descriptively only.

Example (about 10 min on 14 workers):
  .venv-sim\\Scripts\\python.exe scripts\\fidelity_study.py --seeds 20
Writes logs/research/fidelity_study_<time>/ (runs.json, results.json, results.md).
"""
from __future__ import annotations

import argparse
from datetime import datetime
import json
import math
from pathlib import Path
import platform
import subprocess
import sys
import time

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))

SCENARIOS = ["realistic_route", "vrs_throttle_chop"]
METRICS = ["energy_ah", "offboard_path_deviation_rms_m", "final_distance_from_home_m", "est_vertical_error_max_m",
           "max_tilt_deg", "max_descent_rate_mps", "manual_peak_sink_mps", "manual_body_rate_rms_radps",
           "min_battery_v", "vrs_entries", "landed_disarmed", "damage_events"]


def git_state() -> dict:
    def g(*args):
        try:
            return subprocess.run(["git", *args], cwd=ROOT, capture_output=True, text=True, timeout=20).stdout.strip()
        except OSError:
            return None
    return {"commit": g("rev-parse", "HEAD"), "dirty": bool(g("status", "--porcelain"))}


def main() -> int:
    from saarthi.research import stats
    from saarthi.research.campaign import RunSpec, run_many
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--seeds", type=int, default=20)
    ap.add_argument("--first-seed", type=int, default=1)
    ap.add_argument("--scenarios", nargs="+", default=SCENARIOS)
    ap.add_argument("--workers", type=int)
    ap.add_argument("--output", type=Path)
    a = ap.parse_args()
    out = a.output or ROOT / "logs" / "research" / f"fidelity_study_{datetime.now():%Y%m%d_%H%M%S}"
    out.mkdir(parents=True, exist_ok=True)
    seeds = list(range(a.first_seed, a.first_seed + a.seeds))
    specs = [RunSpec(str(ROOT / "configs" / "sim" / "scenarios" / f"{s}.yaml"), seed, profile, tag=s)
             for s in a.scenarios for seed in seeds for profile in ("baseline", "realistic")]
    t0 = time.perf_counter()

    def progress(done, total):
        print(f"\r{done}/{total} runs  {time.perf_counter() - t0:6.0f} s", end="", flush=True)

    runs = run_many(specs, workers=a.workers, progress=progress)
    print()
    (out / "runs.json").write_text(json.dumps(runs, indent=1), encoding="utf-8")
    report = {"design": {"seeds": seeds, "scenarios": a.scenarios, "profiles": ["baseline", "realistic"],
                         "unit": "seed (paired)", "ci": "95 % percentile bootstrap, 10000 resamples",
                         "test": "exact two-sided sign-flip permutation, Holm within scenario"},
              "provenance": {**git_state(), "python": platform.python_version(), "machine": platform.machine(),
                             "wall_s": round(time.perf_counter() - t0, 1)},
              "scenarios": {}}
    lines = [f"# Fidelity study: realistic vs baseline ({len(seeds)} paired seeds)", ""]
    for scen in a.scenarios:
        by = {(r["seed"], r["fidelity"]): r for r in runs if r["tag"] == scen}
        family, descriptive = {}, {}
        for m in METRICS:
            base = [by[(s, "baseline")][m] for s in seeds]
            real = [by[(s, "realistic")][m] for s in seeds]
            if all(map(math.isfinite, base + real)):
                if len(set(base + real)) > 1:
                    family[m] = (base, real)
                else:
                    descriptive[m] = {"baseline": base[0], "realistic": real[0], "note": "constant across all runs"}
            elif any(map(math.isfinite, base + real)):
                descriptive[m] = {"note": "non-finite values present", "baseline": base, "realistic": real}
        results = stats.paired_family(family, seed=7)
        report["scenarios"][scen] = {"paired": [r.to_dict() for r in results], "descriptive": descriptive}
        lines += [f"## {scen}", "", "| metric | baseline mean | realistic mean | diff [95 % CI] | rel. | d_z | p (Holm) |",
                  "|---|---|---|---|---|---|---|"]
        for r in results:
            rel = f"{100 * r.relative_diff:+.1f} %" if r.relative_diff is not None else "n/a"
            dz = f"{r.effect_size_dz:+.2f}" if r.effect_size_dz is not None else "n/a"
            mark = " *" if stats.is_significant(r) else ""
            lines.append(f"| {r.metric} | {r.mean_a:.4g} | {r.mean_b:.4g} | {stats.fmt_ci(r, 4)} | {rel} | {dz} | "
                         f"{r.p_holm:.3g}{mark} |")
        for m, d in descriptive.items():
            lines.append(f"| {m} | {d.get('baseline')} | {d.get('realistic')} | {d['note']} | | | |")
        lines.append("")
    lines.append("`*` = Holm-adjusted p < 0.05 and the bootstrap CI excludes zero.")
    (out / "results.json").write_text(json.dumps(report, indent=1), encoding="utf-8")
    (out / "results.md").write_text("\n".join(lines) + "\n", encoding="utf-8")
    print("\n".join(lines))
    print(f"FIDELITY_STUDY_DONE {out}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
