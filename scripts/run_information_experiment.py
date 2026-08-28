from __future__ import annotations
import argparse, json
from dataclasses import asdict
from pathlib import Path
import sys
ROOT = Path(__file__).resolve().parents[1]; sys.path.insert(0, str(ROOT / "src"))
from saarthi.experiments import run_information_trial

def main() -> None:
    parser = argparse.ArgumentParser(); parser.add_argument("--seed", type=int, default=29); parser.add_argument("--output", type=Path, default=ROOT / "logs/experiments/information_seed29.json")
    args = parser.parse_args()
    rows = [asdict(run_information_trial(seed=args.seed, choose_observability=value)) for value in (False, True)]
    args.output.parent.mkdir(parents=True, exist_ok=True); args.output.write_text(json.dumps({"seed": args.seed, "rows": rows}, indent=2, sort_keys=True) + "\n", encoding="utf-8"); print(json.dumps(rows, sort_keys=True))
if __name__ == "__main__": main()
