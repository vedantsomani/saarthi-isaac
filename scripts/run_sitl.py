"""Fly the real C flight core in lockstep SITL and write evidence.

    python scripts/run_sitl.py                       # every scenario, in-process firmware
    python scripts/run_sitl.py --scenario mission --seeds 10
    python scripts/run_sitl.py --udp                 # through the fc_sitl UDP process instead
    python scripts/run_sitl.py --rate 250            # Pegasus' default physics rate

Outputs: logs/sitl/<run_id>/<scenario>_seed<N>.csv, summary.json, and PNG plots.
"""

from __future__ import annotations

import argparse
import csv
from datetime import datetime
import hashlib
import json
from pathlib import Path
import sys
import time

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))
sys.path.insert(0, str(ROOT / "scripts"))

from build_firmware import build  # noqa: E402
from saarthi.fcsim import scenarios as catalogue  # noqa: E402
from saarthi.fcsim.airframe import Airframe  # noqa: E402
from saarthi.fcsim.firmware import UdpFirmware  # noqa: E402
from saarthi.fcsim.sitl import Sitl  # noqa: E402


def write_csv(path: Path, result) -> None:
    with path.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.writer(stream)
        writer.writerow(["t", "n", "e", "d", "vn", "ve", "vd", "roll", "pitch", "yaw", "est_n", "est_e", "est_d",
                         "sp_n", "sp_e", "sp_d", "m0", "m1", "m2", "m3", "armed", "mode", "status"])
        for s in result.sim.history:
            sp = s.setpoint or ("", "", "")
            writer.writerow([round(s.t, 4), *s.pos, *s.vel, *s.euler, *s.est_pos, *sp, *s.motors, int(s.armed), s.mode, s.status])


def plot(path: Path, result) -> bool:
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except ImportError:
        return False
    history = result.sim.history
    t = [s.t for s in history]
    figure, axes = plt.subplots(3, 1, figsize=(9, 8), sharex=True)
    for index, label in enumerate(("north", "east", "down")):
        axes[0].plot(t, [s.pos[index] for s in history], label=f"true {label}")
        axes[0].plot(t, [s.est_pos[index] for s in history], "--", linewidth=0.8, label=f"est {label}")
    axes[0].set_ylabel("position [m]"); axes[0].legend(ncol=3, fontsize=7); axes[0].grid(alpha=0.3)
    for index, label in enumerate(("roll", "pitch", "yaw")):
        axes[1].plot(t, [s.euler[index] * 57.2958 for s in history], label=label)
    axes[1].set_ylabel("attitude [deg]"); axes[1].legend(fontsize=7); axes[1].grid(alpha=0.3)
    for index in range(4):
        axes[2].plot(t, [s.motors[index] for s in history], linewidth=0.8, label=f"motor {index}")
    axes[2].set_ylabel("output [0-1]"); axes[2].set_xlabel("time [s]"); axes[2].legend(ncol=4, fontsize=7); axes[2].grid(alpha=0.3)
    figure.suptitle(f"{result.name}: {'PASS' if result.passed else 'FAIL'}")
    figure.tight_layout()
    figure.savefig(path, dpi=110)
    plt.close(figure)
    return True


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--scenario", choices=["all", *catalogue.SCENARIOS], default="all")
    parser.add_argument("--seeds", type=int, default=1, help="repeat each scenario with seeds 1..N")
    parser.add_argument("--rate", type=float, default=1000.0, help="physics/IMU/firmware loop rate in Hz")
    parser.add_argument("--udp", action="store_true", help="use the fc_sitl UDP process instead of the in-process library")
    parser.add_argument("--no-build", action="store_true")
    parser.add_argument("--no-plots", action="store_true")
    parser.add_argument("--run-id", default=None)
    args = parser.parse_args()
    if not 100.0 <= args.rate <= 2000.0 or not 1 <= args.seeds <= 100:
        parser.error("--rate must be 100..2000 Hz and --seeds 1..100")
    if not args.no_build:
        build()
    dt = 1.0 / args.rate
    run_id = args.run_id or datetime.now().strftime("sitl_%Y%m%d_%H%M%S")
    output = ROOT / "logs" / "sitl" / run_id
    output.mkdir(parents=True, exist_ok=False)
    names = list(catalogue.SCENARIOS) if args.scenario == "all" else [args.scenario]
    airframe = Airframe.load()

    if args.udp:  # route every scenario through one fc_sitl process per run
        original = Sitl.create

        def udp_create(airframe=None, *, seed=0, dt=0.001, firmware=None, params=None):
            frame = airframe or Airframe.load()
            return original(frame, seed=seed, dt=dt, firmware=UdpFirmware(params={**frame.firmware_parameters(), **(params or {})}))
        Sitl.create = udp_create  # type: ignore[method-assign]

    results = []
    for name in names:
        for seed in range(1, args.seeds + 1):
            started = time.perf_counter()
            result = catalogue.SCENARIOS[name](seed=seed, dt=dt)
            wall = time.perf_counter() - started
            stem = f"{name}_seed{seed}"
            write_csv(output / f"{stem}.csv", result)
            plotted = not args.no_plots and seed == 1 and plot(output / f"{stem}.png", result)
            result.sim.close()
            record = {**result.to_dict(), "scenario": name, "seed": seed, "wall_s": round(wall, 2),
                      "sim_s": round(result.sim.time, 2), "plot": f"{stem}.png" if plotted else None}
            results.append(record)
            failed = [check for check, ok in result.checks.items() if not ok]
            print(f"[SITL] {'PASS' if result.passed else 'FAIL'} {name} seed={seed} sim={result.sim.time:.1f}s "
                  f"wall={wall:.1f}s{' failed=' + ','.join(failed) if failed else ''}", flush=True)

    library = ROOT / "firmware" / "build" / ("fc.dll" if sys.platform == "win32" else "libfc.so")
    summary = {
        "schema_version": 1, "run_id": run_id, "transport": "udp_fc_sitl" if args.udp else "in_process_ctypes",
        "loop_rate_hz": args.rate, "airframe": airframe.name, "thrust_to_weight": round(airframe.thrust_to_weight, 2),
        "passed": all(r["passed"] for r in results), "passed_count": sum(r["passed"] for r in results),
        "total": len(results), "results": results,
        "firmware_sha256": hashlib.sha256(library.read_bytes()).hexdigest() if library.exists() else None,
        "boundary": "Lockstep SITL with a simplified rigid-body plant; Pegasus/Isaac and hardware are separate steps.",
    }
    (output / "summary.json").write_text(json.dumps(summary, indent=2) + "\n", encoding="utf-8")
    print(f"[SITL] {summary['passed_count']}/{summary['total']} passed -> {output}", flush=True)
    return 0 if summary["passed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
