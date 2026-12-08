"""Build a 1:1 Earth planning level without launching a simulation."""
import argparse
import json
import os
from pathlib import Path
import subprocess
import sys

import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))
from saarthi.simcore.gnss import GnssConfig
from saarthi.ue.paths import UPROJECT, editor_exe


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--config", default=str(ROOT / "configs/sim/gnss/bennett_denial.yaml"))
    a = ap.parse_args(argv)
    GnssConfig.load(a.config)
    output = ROOT / "assets/generated/ue/earth"
    output.mkdir(parents=True, exist_ok=True)
    config = output / "scenario.json"
    config.write_text(json.dumps(yaml.safe_load(Path(a.config).read_text(encoding="utf-8"))), encoding="utf-8")
    report = output / "build.json"
    report.unlink(missing_ok=True)
    log = ROOT / "logs/ue/build_earth.log"
    log.parent.mkdir(parents=True, exist_ok=True)
    startup = subprocess.STARTUPINFO()
    startup.dwFlags |= subprocess.STARTF_USESHOWWINDOW
    startup.wShowWindow = subprocess.SW_HIDE
    cmd = [str(editor_exe()), str(UPROJECT), "/Engine/Maps/Entry",
           f"-ExecutePythonScript={ROOT / 'unreal/scripts/build_earth.py'}", "-EnablePlugins=CesiumForUnreal", "-unattended", "-nosplash", "-nop4",
           f"-abslog={log}"]
    process = subprocess.run(cmd, env=dict(os.environ, SAARTHI_EARTH_CONFIG=str(config), SAARTHI_RESULT=str(report)),
                             startupinfo=startup, timeout=900)
    result = json.loads(report.read_text(encoding="utf-8")) if report.exists() else {"ok": False, "error": "No build receipt"}
    print(json.dumps(result, indent=2))
    return 0 if result.get("ok") and process.returncode == 0 else 1


if __name__ == "__main__":
    raise SystemExit(main())
