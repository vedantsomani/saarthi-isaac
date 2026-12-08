"""Run a simulator scenario headless and write logs/sim/<run_id>/ (trace, events, summary).

Example:
  .venv-sim\\Scripts\\python.exe scripts\\sim_run.py configs\\sim\\scenarios\\gps_denied_baseline.yaml
"""
from __future__ import annotations

import argparse
from datetime import datetime
import json
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))


def main() -> int:
    from saarthi.simcore.scenario import Scenario, run
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("scenario", type=Path)
    ap.add_argument("--seed", type=int)
    ap.add_argument("--duration", type=float)
    ap.add_argument("--output", type=Path)
    ap.add_argument("--environment", help="override the scenario's environment preset")
    ap.add_argument("--fidelity", choices=["baseline", "realistic"],
                    help="override the physics-fidelity profile (docs/sim/FIDELITY.md)")
    a = ap.parse_args()
    sc = Scenario.load(a.scenario)
    if a.fidelity:
        sc.fidelity = a.fidelity
        sc.name = f"{sc.name}_{a.fidelity}"
    if a.environment:
        sc.environment = a.environment
        sc.name = f"{sc.name}_{a.environment}"
    if a.seed is not None:
        sc.seed = a.seed
    if a.duration is not None:
        sc.duration_s = a.duration
    providers = {}
    if sc.navigation == "vo":
        from saarthi.companion.provider import CompanionOdometry
        providers["odometry_provider"] = CompanionOdometry.for_scenario(sc)
    out = a.output or ROOT / "logs" / "sim" / f"{sc.name}_s{sc.seed}_{datetime.now():%Y%m%d_%H%M%S}"
    summary = run(sc, out, **providers)
    brief = {k: summary[k] for k in ("scenario", "seed", "sim_duration_s", "real_time_factor", "final_mode",
                                     "est_horizontal_error_final_m", "est_horizontal_error_max_m",
                                     "truth_horizontal_distance_from_home_final_m", "vehicle_events", "companion",
                                     "battery_consumed_ah", "battery_final_temp_c")}
    brief["fidelity"] = summary["fidelity"]["profile"]
    print(json.dumps(brief, indent=1))
    print(f"SIM_RUN_DONE {out}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

