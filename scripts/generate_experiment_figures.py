from __future__ import annotations
import argparse
from pathlib import Path
import sys
ROOT = Path(__file__).resolve().parents[1]; sys.path.insert(0, str(ROOT / "src"))
from saarthi.experiments import generate_core_figures
def main() -> None:
    parser=argparse.ArgumentParser(); parser.add_argument("runs_csv", type=Path); parser.add_argument("output", type=Path); args=parser.parse_args()
    paths=generate_core_figures(args.runs_csv,args.output)
    print(f"generated {len(paths)} figures in {args.output}")
if __name__ == "__main__": main()
