"""Export the flight FSM's formal audit without starting Isaac Sim."""
from __future__ import annotations

import argparse
from pathlib import Path

from saarthi.autonomy.audit import write_audit
from saarthi.autonomy.terminal import format_audit, format_definition


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output-dir", type=Path, default=Path("logs/project_verification/automata"))
    args = parser.parse_args()
    report = write_audit(args.output_dir)
    print(format_definition())
    print(format_audit(report))
    print(f"AUTOMATA_{'PASS' if report['passed'] else 'FAIL'} "
          f"pairs={report['checked_state_event_pairs']} states={report['state_count']} "
          f"report={args.output_dir / 'flight_audit.md'}")
    return 0 if report["passed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
