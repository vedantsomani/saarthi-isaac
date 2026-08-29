"""Compile and verify the fixed-size C PRAHARI shield against Python."""

from __future__ import annotations

import argparse
import json
from pathlib import Path
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))

from saarthi.embedded import (  # noqa: E402
    benchmark_host_wrapper,
    compile_embedded_library,
    run_equivalence,
)


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--seeds", type=int, nargs="+", default=[29, 30, 31, 32])
    parser.add_argument("--steps-per-seed", type=int, default=2500)
    parser.add_argument(
        "--output-dir",
        type=Path,
        default=ROOT / "logs" / "embedded" / "phase19",
    )
    args = parser.parse_args()
    library, command = compile_embedded_library(args.output_dir / "build")
    result = run_equivalence(
        library,
        seeds=tuple(args.seeds),
        steps_per_seed=args.steps_per_seed,
    )
    benchmark = benchmark_host_wrapper(library, iterations=10_000)
    version = subprocess.run(
        [command[0], "/Bv" if Path(command[0]).name.lower() == "cl.exe" else "--version"],
        capture_output=True,
        text=True,
        check=False,
    )
    version_lines = tuple(
        line.strip() for line in (version.stdout + version.stderr).splitlines()
        if line.strip()
    )
    payload = {
        "schema_version": 1,
        "compiled_source": "src/saarthi/embedded/prahari_monitor.c",
        "compiler_command": list(command),
        "compiler_identity": version_lines[0] if version_lines else "UNKNOWN",
        "equivalence": result,
        "host_ctypes_wrapper_benchmark": benchmark,
        "claim_boundary": (
            "host-compiled C11 equivalence only; STM32H753 flash, RAM, and latency require hardware/toolchain evidence"
        ),
    }
    output = args.output_dir / "equivalence_report.json"
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_text(json.dumps(payload, indent=2, sort_keys=True) + "\n", encoding="utf-8")
    print(json.dumps({
        "total_steps": result["total_steps"],
        "mismatches": result["mismatches"],
        "maximum_action_delta": result["maximum_action_delta"],
        "library_bytes": result["library_bytes"],
        "host_ctypes_wrapper_median_us": benchmark["median_us"],
        "host_equivalence_harness_mean_us_per_step": result[
            "host_equivalence_harness_mean_us_per_step"
        ],
        "output": str(output),
    }, sort_keys=True))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
