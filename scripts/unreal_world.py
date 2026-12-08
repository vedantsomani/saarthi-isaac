"""Open the original offline world in native Unreal Editor, without starting a flight."""
import argparse
import json
import os
from pathlib import Path
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/"src"))
from saarthi.ue.paths import UPROJECT, editor_exe


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--build-only",action="store_true",help="Generate assets and exit; no interactive editor")
    args = parser.parse_args(argv)
    level = ROOT/"unreal/SaarthiUE/Content/Saarthi/Maps/Saarthi_foothills.umap"
    if args.build_only or not level.exists():
        from ue_build import build
        report = build("foothills",2048,3600.)
        print(json.dumps(report,indent=2))
        if not report.get("ok"):
            return 1
    if args.build_only:
        return 0
    # Do not rebuild an existing map: preserve the user's native edits.
    subprocess.Popen([str(editor_exe()),str(UPROJECT),"/Game/Saarthi/Maps/Saarthi_foothills","-nosplash","-nop4"],
                     env=dict(os.environ,SAARTHI_UE_MODE="world_editor"))
    print("Opening original offline foothill world. Use Saarthi World to edit/export GPS regions. No flight started.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
