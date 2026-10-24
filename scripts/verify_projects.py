"""Verify both course projects without starting Kit; retain a machine-readable receipt."""
from __future__ import annotations

import argparse
import hashlib
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
import xml.etree.ElementTree as ET

from build_blackbox import build
from saarthi.autonomy.audit import write_audit
from saarthi.shield.counterexample import run_counterexample

ROOT = Path(__file__).resolve().parents[1]


def source_hashes() -> dict[str, str]:
    """Bind verification to code/config bytes, including uncommitted work."""
    folders = ["src", "tests", "scripts", "configs", "blackbox/src", "blackbox/include",
               "blackbox/bridge", "blackbox/tests"]
    paths = [ROOT / "pyproject.toml", ROOT / "blackbox/CMakeLists.txt"]
    for folder in folders:
        paths += [path for path in (ROOT / folder).rglob("*")
                  if path.is_file() and path.suffix in {".py", ".c", ".h", ".bat", ".json", ".yaml", ".yml"}]
    return {path.relative_to(ROOT).as_posix(): hashlib.sha256(path.read_bytes()).hexdigest()
            for path in sorted(paths)}


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output-dir", type=Path, default=ROOT / "logs/project_verification")
    args = parser.parse_args()
    output = args.output_dir.resolve()
    output.mkdir(parents=True, exist_ok=True)
    receipt = {"schema_version": 1, "passed": False, "scope": "pure Python and desktop C; no Kit",
               "python": sys.executable, "checks": {}, "source_sha256": source_hashes()}
    try:
        report = write_audit(output / "automata")
        receipt["checks"]["automata"] = report["passed"]
        if not report["passed"]:
            raise RuntimeError(f"Automata audit failed: {report['failures']}")
        artifacts = run_counterexample(output / "shield")
        shield_pass = (artifacts.unshielded["collision_steps"] > 0
                       and artifacts.shielded["collision_steps"] == 0
                       and artifacts.shielded["interventions"] > 0)
        receipt["checks"]["shield_counterexample"] = shield_pass
        if not shield_pass:
            raise RuntimeError("Paired shield counterexample failed")
        library = build(test=True)
        receipt["c_library_sha256"] = hashlib.sha256(library.read_bytes()).hexdigest()
        (output / "c").mkdir(exist_ok=True)
        for name in ("test_blackbox_results.txt", "benchmark_blackbox_results.txt"):
            shutil.copyfile(ROOT / "blackbox/build" / name, output / "c" / name)
        receipt["checks"]["c_assertions_and_benchmark"] = True
        env = os.environ.copy()
        env["PYTHONPATH"] = str(ROOT / "src") + os.pathsep + env.get("PYTHONPATH", "")
        # A failed pytest startup must never reuse a previous run's test evidence.
        (output / "tests.xml").unlink(missing_ok=True)
        result = subprocess.run(
            [sys.executable, "-m", "pytest", "-q", "-p", "no:cacheprovider", "tests",
             "-m", "not isaacsim", f"--junitxml={output / 'tests.xml'}"],
            cwd=ROOT, env=env, check=False,
        )
        receipt["checks"]["pure_tests"] = result.returncode == 0
        receipt["pytest_exit_code"] = result.returncode
        if (output / "tests.xml").exists():
            suites = ET.parse(output / "tests.xml").getroot()
            receipt["test_totals"] = {
                key: sum(int(suite.get(key, "0")) for suite in suites.iter("testsuite"))
                for key in ("tests", "failures", "errors", "skipped")
            }
        if source_hashes() != receipt["source_sha256"]:
            raise RuntimeError("Source changed during verification; rerun on a stable working tree")
        receipt["passed"] = all(receipt["checks"].values())
    except (OSError, RuntimeError, subprocess.CalledProcessError) as error:
        receipt["error"] = str(error)
        print(f"VERIFICATION_ERROR: {error}", file=sys.stderr)
    finally:
        receipt["artifact_sha256"] = {
            path.relative_to(output).as_posix(): hashlib.sha256(path.read_bytes()).hexdigest()
            for path in sorted(output.rglob("*")) if path.is_file() and path.name != "verification.json"
        }
        (output / "verification.json").write_text(json.dumps(receipt, indent=2) + "\n", encoding="utf-8")
    print(f"PROJECTS_{'PASS' if receipt['passed'] else 'FAIL'} receipt={output / 'verification.json'}")
    return 0 if receipt["passed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
