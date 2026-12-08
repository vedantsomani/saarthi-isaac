"""Open the native Unreal Earth editor and its Saarthi Earth tools (no flight)."""
import argparse
import os
from pathlib import Path
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))
from saarthi.ue.paths import UPROJECT, editor_exe


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--config", default=str(ROOT / "configs/sim/gnss/bennett_denial.yaml"))
    args = ap.parse_args(argv)
    plugin = ROOT / "unreal/SaarthiUE/Plugins/CesiumForUnreal/CesiumForUnreal.uplugin"
    if not plugin.exists():
        raise SystemExit("Run scripts\\setup_earth.bat first to install the pinned Unreal plugin.")
    level = ROOT / "unreal/SaarthiUE/Content/Saarthi/Maps/Saarthi_Earth.umap"
    if not level.exists():
        from ue_earth import main as build
        if build(["--config", args.config]):
            return 1
    # Existing level edits are preserved. Rebuilding is a separate explicit command.
    cmd = [str(editor_exe()), str(UPROJECT), "/Game/Saarthi/Maps/Saarthi_Earth",
           "-EnablePlugins=CesiumForUnreal", "-nosplash", "-nop4"]
    subprocess.Popen(cmd, env=dict(os.environ, SAARTHI_UE_MODE="earth_editor"))
    print("Opening Unreal Editor. Use the Saarthi Earth menu to edit/export GPS-denied regions.")
    print("Use the native Cesium panel to connect terrain and aerial imagery. No flight started.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
