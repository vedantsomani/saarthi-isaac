"""Run measured direct/detour controls and C/P/B/BS route-choice trials."""
from __future__ import annotations

import argparse
from dataclasses import asdict
import json
from pathlib import Path
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))

from saarthi.experiments import (
    run_information_algorithm_trial,
    run_information_trial,
    validate_information_evidence_selection,
)
from saarthi.reproducibility import hash_config, sha256_file


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--seeds", type=int, nargs="+", default=list(range(29, 39)))
    parser.add_argument("--algorithms", nargs="+", choices=("C", "P", "B", "BS"), default=["C", "P", "B", "BS"])
    parser.add_argument("--point-checkpoint", type=Path, default=ROOT / "checkpoints/rl/point_seed29_215e7af/policy.pt")
    parser.add_argument("--belief-checkpoint", type=Path, default=ROOT / "checkpoints/rl/belief_seed29_19aae7d/policy.pt")
    parser.add_argument("--output", type=Path, default=ROOT / "logs/experiments/information_matrix.json")
    parser.add_argument("--device", choices=("cpu", "cuda"), default="cpu")
    parser.add_argument(
        "--evidence-tier",
        choices=("smoke", "development", "final"),
        default="development",
    )
    args = parser.parse_args()
    if args.output.exists():
        raise RuntimeError(f"immutable output already exists: {args.output}")
    validate_information_evidence_selection(
        args.evidence_tier,
        algorithms=tuple(args.algorithms),
        seeds=tuple(args.seeds),
    )
    commit = subprocess.run(
        ["git", "rev-parse", "HEAD"], cwd=ROOT, capture_output=True, text=True, check=True,
    ).stdout.strip()
    status = subprocess.run(
        ["git", "status", "--porcelain"], cwd=ROOT, capture_output=True, text=True, check=True,
    ).stdout.strip()
    if status:
        raise RuntimeError("information experiment runs require a clean worktree")
    controls = [
        {"seed": seed, "strategy": "DIRECT", **asdict(run_information_trial(seed=seed, choose_observability=False))}
        for seed in args.seeds
    ] + [
        {"seed": seed, "strategy": "DETOUR", **asdict(run_information_trial(seed=seed, choose_observability=True))}
        for seed in args.seeds
    ]
    rows = []
    for seed in args.seeds:
        for algorithm in args.algorithms:
            result = run_information_algorithm_trial(
                algorithm=algorithm, seed=seed,
                point_checkpoint=args.point_checkpoint, belief_checkpoint=args.belief_checkpoint,
                device=args.device,
            )
            row = {"algorithm": algorithm, "seed": seed, **asdict(result.route),
                   "shield_interventions": result.shield_interventions,
                   "shield_intervention_rate": result.shield_intervention_rate}
            rows.append(row)
            print(json.dumps(row, sort_keys=True), flush=True)
    payload = {
        "schema_version": 3,
        "evidence_tier": args.evidence_tier,
        "git_commit": commit,
        "git_dirty": False,
        "seeds": args.seeds,
        "selected_algorithms": args.algorithms,
        "expected_control_trials": len(args.seeds) * 2,
        "expected_algorithm_trials": len(args.seeds) * len(args.algorithms),
        "checkpoint_hashes": {
            "C": None,
            **{
                algorithm: sha256_file(
                    args.point_checkpoint if algorithm == "P" else args.belief_checkpoint
                )
                for algorithm in args.algorithms if algorithm != "C"
            },
        },
        "source_hashes": {
            "information_runner": sha256_file(ROOT / "src/saarthi/experiments/information.py"),
            "launch_script": sha256_file(ROOT / "scripts/run_information_experiment.py"),
        },
        "controls": controls,
        "algorithms": rows,
    }
    payload["manifest_sha256"] = hash_config(payload)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(payload, indent=2, sort_keys=True, allow_nan=False) + "\n", encoding="utf-8")
    print(json.dumps({"control_trials": len(controls), "algorithm_trials": len(rows), "output": str(args.output)}, sort_keys=True))


if __name__ == "__main__":
    main()
