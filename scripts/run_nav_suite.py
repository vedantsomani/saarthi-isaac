"""Run the navigation scenario suite at the current commit and write a metrics table.

Metrics (scored against withheld ground truth): horizontal estimate error (max/final), landing offset,
attitude error (RMS/max roll-pitch and yaw), hover-hold 95 % radius in a window, recovery time after an
injected outage, safety events. Output: logs/sim/nav_suite_<commit>.json and a Markdown table on stdout.
  .venv-sim\\Scripts\\python.exe scripts\\run_nav_suite.py
"""
from __future__ import annotations

import json
import math
from pathlib import Path
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))

SUITE = [  # (scenario file, seed, environment override, hover window for 95 % radius, outage end time)
    ("vo_square", 1, None, (8.0, 12.0), None), ("vo_square", 2, None, (8.0, 12.0), None),
    ("vo_square", 3, None, (8.0, 12.0), None), ("vo_square", 4, None, (8.0, 12.0), None),
    ("vo_square", 5, None, (8.0, 12.0), None),
    ("vo_square", 1, "gusty", (8.0, 12.0), None), ("vo_square", 1, "fog", (8.0, 12.0), None),
    ("vo_square", 1, "disturbed_sensors", (8.0, 12.0), None),
    ("vo_indoor", 3, None, (6.0, 10.0), None), ("vo_tracking_loss", 2, None, (8.0, 15.0), 19.0),
    ("vo_low_light", 1, None, None, None), ("vo_gate_latch", 4, None, (8.0, 15.0), 18.0),
    ("gps_denied_baseline", 1, None, None, None),
]


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def metrics(directory: Path, hover, outage_end) -> dict:
    from saarthi.simcore.recorder import load_trace
    h, r = load_trace(directory)
    i = {n: k for k, n in enumerate(h)}
    hn, he = r[0][i["truth_n"]], r[0][i["truth_e"]]
    air = [x for x in r if -x[i["truth_d"]] > 0.6]
    herr = [math.hypot(x[i["est_n"]] - (x[i["truth_n"]] - hn), x[i["est_e"]] - (x[i["truth_e"]] - he)) for x in r]
    rp = [max(abs(x[i["est_roll"]] - x[i["truth_roll"]]), abs(x[i["est_pitch"]] - x[i["truth_pitch"]])) for x in air]
    yaw = [abs(wrap(x[i["est_yaw"]] - x[i["truth_yaw"]])) for x in air]
    out = {"h_err_max_m": round(max(herr), 2), "h_err_final_m": round(herr[-1], 2),
           "landing_offset_m": round(math.hypot(r[-1][i["truth_n"]] - hn, r[-1][i["truth_e"]] - he), 2),
           "att_rp_rms_deg": round(math.degrees(math.sqrt(sum(a * a for a in rp) / len(rp))), 2) if rp else None,
           "att_rp_max_deg": round(math.degrees(max(rp)), 2) if rp else None,
           "yaw_rms_deg": round(math.degrees(math.sqrt(sum(a * a for a in yaw) / len(yaw))), 2) if yaw else None}
    if hover:
        pts = [(x[i["truth_n"]], x[i["truth_e"]]) for x in r if hover[0] <= x[0] <= hover[1]]
        if pts:
            cn, ce = sum(p[0] for p in pts) / len(pts), sum(p[1] for p in pts) / len(pts)
            d = sorted(math.hypot(p[0] - cn, p[1] - ce) for p in pts)
            out["hover_95pct_radius_m"] = round(d[int(0.95 * (len(d) - 1))], 3)
            out["hover_agl_m"] = round(-sum(x[i["truth_d"]] for x in r if hover[0] <= x[0] <= hover[1]) / len(pts), 2)
    if outage_end is not None:
        back = next((x[0] for x in r if x[0] >= outage_end and int(x[i["nav_source"]]) == 2 and int(x[i["mode"]]) == 2), None)
        out["recovery_s_after_fault_end"] = round(back - outage_end, 2) if back is not None else None
    return out


def main() -> int:
    from saarthi.companion.provider import CompanionOdometry
    from saarthi.simcore.scenario import Scenario, run
    commit = subprocess.run(["git", "rev-parse", "--short", "HEAD"], capture_output=True, text=True, cwd=ROOT).stdout.strip()
    dirty = bool(subprocess.run(["git", "status", "--porcelain", "--", "src", "firmware", "configs"], capture_output=True,
                                text=True, cwd=ROOT).stdout.strip())
    rows = []
    for name, seed, env, hover, outage_end in SUITE:
        sc = Scenario.load(ROOT / "configs" / "sim" / "scenarios" / f"{name}.yaml")
        sc.seed = seed
        if env:
            sc.environment = env
        label = f"{name}{'+' + env if env else ''} s{seed}"
        out = ROOT / "logs" / "sim" / f"suite_{commit}_{label.replace(' ', '_').replace('+', '_')}"
        providers = {"odometry_provider": CompanionOdometry.for_scenario(sc)} if sc.navigation == "vo" else {}
        s = run(sc, out, **providers)
        m = metrics(out, hover, outage_end)
        m.update({"scenario": label, "rtf": s["real_time_factor"], "final_mode": s["final_mode"],
                  "events": sorted({e["event"] for e in s["vehicle_events"]} | {e["event"] for e in s["mission_events"]}),
                  "companion_resets": (s["companion"] or {}).get("resets")})
        rows.append(m)
        print(json.dumps(m), flush=True)
    path = ROOT / "logs" / "sim" / f"nav_suite_{commit}.json"
    path.write_text(json.dumps({"commit": commit, "dirty_sources": dirty, "rows": rows}, indent=1), encoding="utf-8")
    cols = ["scenario", "h_err_max_m", "h_err_final_m", "landing_offset_m", "att_rp_rms_deg", "att_rp_max_deg",
            "yaw_rms_deg", "hover_95pct_radius_m", "recovery_s_after_fault_end", "events"]
    print("| " + " | ".join(cols) + " |")
    print("|" + "---|" * len(cols))
    for m in rows:
        print("| " + " | ".join(str(m.get(c, "")) for c in cols) + " |")
    print(f"NAV_SUITE {path} commit={commit} dirty={dirty}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
