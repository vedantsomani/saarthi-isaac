"""Validate complete PRAHARI evidence and generate publication outputs."""

from __future__ import annotations

import argparse
import json
from pathlib import Path
import subprocess
import sys


ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))

from saarthi.evaluation import generate_publication_outputs, load_final_evidence


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "--matrix-directory", type=Path,
        default=ROOT / "logs/experiments/final_matrix",
    )
    parser.add_argument(
        "--information", type=Path,
        default=ROOT / "logs/experiments/information_matrix_final.json",
    )
    parser.add_argument(
        "--counterexample-directory", type=Path,
        default=ROOT / "logs/phase3_counterexample",
    )
    parser.add_argument(
        "--inspection-report", type=Path,
        default=ROOT / "logs/inspection/phase17_20260829_final/inspection_report.json",
    )
    parser.add_argument(
        "--professor-summary", type=Path,
        default=ROOT / "logs/professor_demo/phase20_windowed_acceptance_final/summary.json",
    )
    parser.add_argument(
        "--output", type=Path,
        default=ROOT / "logs/final_evaluation/final",
    )
    args = parser.parse_args()
    status = subprocess.run(
        ["git", "status", "--porcelain"], cwd=ROOT,
        capture_output=True, text=True, check=True,
    ).stdout.strip()
    if status:
        raise RuntimeError("final publication generation requires a clean worktree")
    head = subprocess.run(
        ["git", "rev-parse", "HEAD"], cwd=ROOT,
        capture_output=True, text=True, check=True,
    ).stdout.strip()
    evidence = load_final_evidence(
        matrix_directory=args.matrix_directory,
        information_path=args.information,
        counterexample_directory=args.counterexample_directory,
        professor_summary_path=args.professor_summary,
        inspection_report_path=args.inspection_report,
        repo_root=ROOT,
    )
    ancestry = subprocess.run(
        ["git", "merge-base", "--is-ancestor", evidence.batch_manifest["git_commit"], head],
        cwd=ROOT,
    )
    if ancestry.returncode != 0:
        raise RuntimeError("final matrix commit is not an ancestor of the generator commit")
    manifest = generate_publication_outputs(evidence, args.output, repo_root=ROOT)
    print(json.dumps({
        "status": manifest["status"],
        "figures": manifest["figure_count"],
        "tables": manifest["table_count"],
        "output": str(args.output.resolve()),
    }, sort_keys=True))


if __name__ == "__main__":
    main()
