"""Create and aggregate a deterministic Phase 12 experiment manifest."""
from __future__ import annotations
import argparse, json
from pathlib import Path
import sys
ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))
from saarthi.experiments import aggregate_results, build_manifest, scenario_registry

def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--output", type=Path, default=ROOT / "logs/experiments/manifest.json")
    parser.add_argument("--seeds", type=int, nargs="+", default=[29])
    args = parser.parse_args()
    scenarios = scenario_registry()
    manifest = build_manifest(seeds=args.seeds, algorithms=("C", "P", "B", "BS"), scenarios=scenarios)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(manifest, indent=2, sort_keys=True) + "\n", encoding="utf-8")
    print(json.dumps({"scenario_count": len(scenarios), "algorithms": manifest["algorithms"], "manifest_sha256": manifest["manifest_sha256"]}, sort_keys=True))

if __name__ == "__main__":
    main()
