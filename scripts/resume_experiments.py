"""Resume an interrupted canonical experiment directory without overwriting rows."""
from __future__ import annotations

import argparse
import csv
import json
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))

from saarthi.experiments import aggregate_results, run_trial, scenario_registry
from saarthi.reproducibility import hash_config, sha256_file
from saarthi.rl import load_rl_environment_config


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--point-checkpoint", type=Path, required=True)
    parser.add_argument("--belief-checkpoint", type=Path, required=True)
    parser.add_argument("--device", choices=("cpu", "cuda"), default="cpu")
    args = parser.parse_args()
    manifest_path = args.output / "batch_manifest.json"
    if not manifest_path.is_file():
        raise FileNotFoundError(manifest_path)
    batch = json.loads(manifest_path.read_text(encoding="utf-8"))
    if batch.get("evidence_tier") != "final" or batch.get("git_dirty") is not False:
        raise RuntimeError("resume requires a final-tier clean manifest")
    registry = {item.scenario_id: item for item in scenario_registry()}
    scenarios = tuple(registry[item["scenario_id"]] for item in batch["scenarios"])
    algorithms = tuple(batch["algorithms"])
    seeds = tuple(batch["seeds"])
    base = load_rl_environment_config(ROOT / "configs" / "rl" / "lightweight_env.yaml")
    existing: dict[str, dict] = {}
    for directory in args.output.iterdir():
        metrics_path = directory / "metrics.json"
        if directory.is_dir() and metrics_path.is_file():
            payload = json.loads(metrics_path.read_text(encoding="utf-8"))
            existing[directory.name] = payload
    for scenario in scenarios:
        for seed in seeds:
            for algorithm in algorithms:
                run_id = f"{scenario.scenario_id}_{algorithm}_seed{seed}"
                if run_id in existing:
                    continue
                partial = args.output / run_id
                if partial.exists():
                    leftovers = list(partial.rglob("*"))
                    if any(item.is_file() for item in leftovers):
                        raise RuntimeError(f"incomplete non-empty run directory: {partial}")
                    partial.rmdir()
                metrics = run_trial(
                    algorithm=algorithm, scenario=scenario, seed=seed, base_config=base,
                    output_directory=partial,
                    git_commit=batch["git_commit"],
                    point_checkpoint=args.point_checkpoint,
                    belief_checkpoint=args.belief_checkpoint,
                    device=args.device,
                )
                existing[run_id] = metrics
                print(json.dumps({"run_id": run_id, "success": metrics["mission_success"], "terminal_reason": metrics["terminal_reason"]}, sort_keys=True), flush=True)
    rows = list(existing.values())
    expected = len(scenarios) * len(seeds) * len(algorithms)
    if len(rows) != expected:
        raise RuntimeError(f"incomplete matrix: {len(rows)}/{expected}")
    (args.output / "aggregate.json").write_text(json.dumps(aggregate_results(rows), indent=2, sort_keys=True, allow_nan=False) + "\n", encoding="utf-8")
    fields = sorted({field for row in rows for field in row})
    with (args.output / "runs.csv").open("w", encoding="utf-8", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=fields)
        writer.writeheader()
        writer.writerows(rows)
    batch["artifact_hashes"] = {
        path.relative_to(args.output).as_posix(): sha256_file(path)
        for path in sorted(args.output.glob("*/**"))
        if path.is_file() and path.name != "batch_manifest.json"
    }
    batch["manifest_sha256"] = hash_config({key: value for key, value in batch.items() if key != "manifest_sha256"})
    manifest_path.write_text(json.dumps(batch, indent=2, sort_keys=True) + "\n", encoding="utf-8")
    print(json.dumps({"runs": len(rows), "expected": expected, "output": str(args.output)}, sort_keys=True))


if __name__ == "__main__":
    main()
