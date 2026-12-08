"""Run one scenario under the `baseline` and `realistic` physics-fidelity profiles and compare.

Same seed, mission, firmware and sensors; only the plant models differ (docs/sim/FIDELITY.md).
Prints a side-by-side table and writes logs/fidelity/<scenario>_s<seed>_<time>/comparison.json
plus each run's trace/events/summary under baseline/ and realistic/. Camera (VO) scenarios need a GPU.

Example:
  .venv-sim\\Scripts\\python.exe scripts\\fidelity_compare.py configs\\sim\\scenarios\\realistic_route.yaml
"""
from __future__ import annotations

import argparse
from datetime import datetime
import json
import math
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))

PROFILES = ("baseline", "realistic")


def _metrics(summary: dict, header: list[str], rows: list[list]) -> dict:
    col = {name: i for i, name in enumerate(header)}

    def series(name):
        return [r[col[name]] for r in rows if isinstance(r[col[name]], float) and not math.isnan(r[col[name]])]

    roll, pitch = series("truth_roll"), series("truth_pitch")
    vd = series("truth_vd")
    current = series("batt_a")
    ratio = series("thrust_ratio_mean")
    vrs = series("vrs_severity")
    temp = series("batt_temp_c")
    events = [e["event"] for e in summary["vehicle_events"]]
    return {
        "final_mode": summary["final_mode"],
        "final_distance_from_home_m": summary["truth_horizontal_distance_from_home_final_m"],
        "est_horizontal_error_max_m": summary["est_horizontal_error_max_m"],
        "est_vertical_error_max_m": summary["est_vertical_error_max_m"],
        "battery_consumed_ah": summary["battery_consumed_ah"],
        "battery_final_v": summary["battery_final_v"],
        "battery_mean_current_a": round(sum(current) / len(current), 2) if current else None,
        "battery_temp_rise_c": round(max(temp) - temp[0], 3) if temp else None,
        "max_tilt_deg": round(math.degrees(max(max(map(abs, roll)), max(map(abs, pitch)))), 2) if roll else None,
        "max_descent_rate_mps": round(max(vd), 2) if vd else None,
        "thrust_ratio_min": round(min(ratio), 3) if ratio else None,
        "thrust_ratio_max": round(max(ratio), 3) if ratio else None,
        "vrs_severity_max": round(max(vrs), 3) if vrs else None,
        "vortex_ring_entries": events.count("vortex_ring_state"),
        "hard_landings_or_strikes": sum(e in ("hard_landing", "prop_strike", "collision") for e in events),
        "real_time_factor": summary["real_time_factor"],
    }


def main() -> int:
    from saarthi.simcore.recorder import load_trace
    from saarthi.simcore.scenario import Scenario, run
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("scenario", type=Path)
    ap.add_argument("--seed", type=int)
    ap.add_argument("--duration", type=float)
    ap.add_argument("--environment", help="override the scenario's environment preset")
    ap.add_argument("--output", type=Path)
    a = ap.parse_args()
    base = Scenario.load(a.scenario)
    if a.seed is not None:
        base.seed = a.seed
    if a.duration is not None:
        base.duration_s = a.duration
    if a.environment:
        base.environment = a.environment
    out = a.output or ROOT / "logs" / "fidelity" / f"{base.name}_s{base.seed}_{datetime.now():%Y%m%d_%H%M%S}"
    results = {}
    for profile in PROFILES:
        sc = Scenario.load(a.scenario)
        sc.seed, sc.duration_s, sc.environment, sc.fidelity = base.seed, base.duration_s, base.environment, profile
        providers = {}
        if sc.navigation == "vo":
            from saarthi.companion.provider import CompanionOdometry
            providers["odometry_provider"] = CompanionOdometry.for_scenario(sc)
        print(f"running {sc.name} seed {sc.seed} with fidelity={profile} ...", flush=True)
        summary = run(sc, out / profile, **providers)
        header, rows = load_trace(out / profile)
        results[profile] = _metrics(summary, header, rows)
    keys = list(results["baseline"])
    width = max(map(len, keys)) + 2
    print(f"\n{'metric':<{width}}{'baseline':>16}{'realistic':>16}")
    for k in keys:
        b, r = results["baseline"][k], results["realistic"][k]
        print(f"{k:<{width}}{str(b):>16}{str(r):>16}")
    report = {"scenario": base.name, "seed": base.seed, "environment": base.environment,
              "duration_s": base.duration_s, "results": results}
    (out / "comparison.json").write_text(json.dumps(report, indent=2), encoding="utf-8")
    print(f"\nFIDELITY_COMPARE_DONE {out}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
