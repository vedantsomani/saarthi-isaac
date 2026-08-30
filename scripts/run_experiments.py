"""Run paired C/P/B/BS development trials with mandatory artifacts."""
from __future__ import annotations

import argparse
import csv
import json
from pathlib import Path
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))

from saarthi.experiments import (
    aggregate_results,
    build_manifest,
    run_trial,
    scenario_registry,
    validate_evidence_selection,
)
from saarthi.reproducibility import hash_config, sha256_file
from saarthi.rl import load_rl_environment_config


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--algorithms", nargs="+", choices=("C", "P", "B", "BS"), default=["C", "P", "B", "BS"])
    parser.add_argument("--scenarios", nargs="+", default=[f"S{i}" for i in range(14)])
    parser.add_argument("--seeds", nargs="+", type=int, default=list(range(29, 39)))
    parser.add_argument("--output", type=Path, default=ROOT / "logs" / "experiments" / "development")
    parser.add_argument("--point-checkpoint", type=Path, default=ROOT / "checkpoints" / "rl" / "point_seed29_215e7af" / "policy.pt")
    parser.add_argument("--belief-checkpoint", type=Path, default=ROOT / "checkpoints" / "rl" / "belief_seed29_19aae7d" / "policy.pt")
    parser.add_argument("--device", choices=("cpu", "cuda"), default="cpu")
    parser.add_argument(
        "--evidence-tier",
        choices=("smoke", "development", "final"),
        default="development",
    )
    args = parser.parse_args()
    if args.output.exists():
        raise RuntimeError(f"immutable output directory already exists: {args.output}")
    commit = subprocess.run(["git", "rev-parse", "HEAD"], cwd=ROOT, capture_output=True, text=True, check=True).stdout.strip()
    status = subprocess.run(["git", "status", "--porcelain"], cwd=ROOT, capture_output=True, text=True, check=True).stdout.strip()
    if status:
        raise RuntimeError("experiment runs require a clean worktree")
    registry = {item.scenario_id: item for item in scenario_registry()}
    unknown = set(args.scenarios) - set(registry)
    if unknown:
        raise ValueError(f"unknown scenarios: {sorted(unknown)}")
    scenarios = tuple(registry[value] for value in args.scenarios)
    validate_evidence_selection(
        args.evidence_tier,
        algorithms=tuple(args.algorithms),
        scenario_ids=tuple(args.scenarios),
        seeds=tuple(args.seeds),
    )
    args.output.mkdir(parents=True)
    batch = build_manifest(
        seeds=args.seeds, algorithms=args.algorithms, scenarios=scenarios,
        checkpoint_hashes={
            algorithm: None if algorithm == "C" else sha256_file(args.point_checkpoint if algorithm == "P" else args.belief_checkpoint)
            for algorithm in args.algorithms
        },
    )
    batch.pop("manifest_sha256")
    batch.update({
        "schema_version": 3,
        "git_commit": commit,
        "git_dirty": False,
        "evidence_tier": args.evidence_tier,
        "evaluation_contract_version": 2,
        "expected_trial_count": len(args.seeds) * len(args.algorithms) * len(scenarios),
        "source_hashes": {
            "runner": sha256_file(ROOT / "src" / "saarthi" / "experiments" / "runner.py"),
            "vector_core": sha256_file(ROOT / "src" / "saarthi" / "rl" / "vector_env.py"),
            "environment_config": sha256_file(ROOT / "configs" / "rl" / "lightweight_env.yaml"),
        },
    })
    batch["manifest_sha256"] = hash_config(batch)
    (args.output / "batch_manifest.json").write_text(json.dumps(batch, indent=2, sort_keys=True) + "\n", encoding="utf-8")
    base = load_rl_environment_config(ROOT / "configs" / "rl" / "lightweight_env.yaml")
    rows = []
    for scenario in scenarios:
        for seed in args.seeds:
            for algorithm in args.algorithms:
                run_id = f"{scenario.scenario_id}_{algorithm}_seed{seed}"
                metrics = run_trial(
                    algorithm=algorithm, scenario=scenario, seed=seed, base_config=base,
                    output_directory=args.output / run_id, git_commit=commit,
                    point_checkpoint=args.point_checkpoint, belief_checkpoint=args.belief_checkpoint,
                    device=args.device,
                )
                rows.append(metrics)
                print(json.dumps({"run_id": run_id, "success": metrics["mission_success"], "terminal_reason": metrics["terminal_reason"]}, sort_keys=True), flush=True)
    aggregate = aggregate_results(rows)
    (args.output / "aggregate.json").write_text(json.dumps(aggregate, indent=2, sort_keys=True, allow_nan=False) + "\n", encoding="utf-8")
    fields = sorted({field for row in rows for field in row})
    with (args.output / "runs.csv").open("w", encoding="utf-8", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=fields); writer.writeheader(); writer.writerows(rows)
    batch["artifact_hashes"] = {
        path.relative_to(args.output).as_posix(): sha256_file(path)
        for path in sorted(args.output.glob("*/**"))
        if path.is_file() and path.name != "batch_manifest.json"
    }
    batch["manifest_sha256"] = hash_config({key: value for key, value in batch.items() if key != "manifest_sha256"})
    (args.output / "batch_manifest.json").write_text(json.dumps(batch, indent=2, sort_keys=True) + "\n", encoding="utf-8")
    print(json.dumps({"runs": len(rows), "groups": len(aggregate), "output": str(args.output)}, sort_keys=True))


if __name__ == "__main__":
    main()
