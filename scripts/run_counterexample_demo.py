"""Run the deterministic paired Phase 3 shield counterexample."""

from __future__ import annotations

import argparse
from pathlib import Path

from saarthi.shield.counterexample import run_counterexample


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output-dir", type=Path, default=Path("logs"))
    args = parser.parse_args()

    artifacts = run_counterexample(args.output_dir)
    print(
        "COUNTEREXAMPLE_PASS "
        f"unshielded_collisions={artifacts.unshielded['collision_steps']} "
        f"shielded_collisions={artifacts.shielded['collision_steps']} "
        f"interventions={artifacts.shielded['interventions']}"
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
