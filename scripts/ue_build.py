"""Build the Unreal view's levels from the simulator worlds (export -> Unreal editor-Python builder).

  .venv-sim\\Scripts\\python.exe scripts\\ue_build.py --world test_range      (or bennett / indoor / all)

Needs Unreal Engine 5.8 (found via SAARTHI_UE_ROOT, then D:\\UE_5.8, C:\\Program Files\\Epic Games\\UE_5.8).
Generated Unreal content goes to unreal/SaarthiUE/Content/Saarthi (git-ignored); first build of a world
takes a few minutes (texture import + shader compilation).
"""
from __future__ import annotations

import argparse
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import time

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))

from saarthi.ue.export import export  # noqa: E402
from saarthi.ue.paths import UPROJECT, editor_exe  # noqa: E402
from saarthi.ue.scenery import SCENE_VERSION  # noqa: E402


def build(world: str, tex_size: int, timeout_s: float) -> dict:
    t0 = time.time()
    manifest = export(world, tex_size=tex_size)
    result = Path(tempfile.gettempdir()) / f"saarthi_ue_build_{world}.json"
    result.unlink(missing_ok=True)
    env = dict(os.environ, SAARTHI_MANIFEST=str(manifest), SAARTHI_RESULT=str(result), SAARTHI_QUIT="1",
               SAARTHI_UE_MODE="asset_build")
    log = ROOT / "logs" / "ue" / f"build_{world}.log"
    log.parent.mkdir(parents=True, exist_ok=True)
    cmd = [str(editor_exe()), str(UPROJECT), "/Engine/Maps/Entry",
           f"-ExecutePythonScript={ROOT / 'unreal' / 'scripts' / 'build_world.py'}",
           "-unattended", "-nosplash", "-nop4", "-log", f"-abslog={log}"]
    startup = None
    if sys.platform == "win32":
        startup = subprocess.STARTUPINFO()
        startup.dwFlags |= subprocess.STARTF_USESHOWWINDOW
        startup.wShowWindow = subprocess.SW_HIDE
    proc = subprocess.run(cmd, env=env, timeout=timeout_s, startupinfo=startup)
    report = json.loads(result.read_text(encoding="utf-8")) if result.exists() else {"ok": False, "error": "no report"}
    report.update(world=world, exit_code=proc.returncode, seconds=round(time.time() - t0, 1), log=str(log))
    # Unreal only warns when a material fails to compile (and silently uses its default material in game):
    # treat that as a build failure.
    failed = sorted({line.split("[AssetLog]")[-1].split(":")[0].strip()
                     for line in log.read_text(encoding="utf-8", errors="replace").splitlines()
                     if "Failed to compile Material" in line}) if log.exists() else []
    if failed:
        report["ok"] = False
        report["material_compile_failures"] = failed
    if proc.returncode != 0:
        report["ok"] = False
    if report.get("ok"):
        receipt = ROOT / "unreal/SaarthiUE/Content/Saarthi/Maps" / f"Saarthi_{world}.build.json"
        receipt.write_text(json.dumps({"scene_version": SCENE_VERSION, "physics": "chaos_ready",
                                       "world": world, "report": report}, indent=2), encoding="utf-8")
    return report


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description="Build Saarthi Unreal levels")
    ap.add_argument("--world", default="bennett", choices=["test_range", "bennett", "coastal", "indoor", "foothills", "all"])
    ap.add_argument("--tex-size", type=int, default=2048)
    ap.add_argument("--timeout", type=float, default=3600)
    a = ap.parse_args(argv)
    worlds = ["test_range", "bennett", "coastal", "indoor", "foothills"] if a.world == "all" else [a.world]
    ok = True
    for w in worlds:
        r = build(w, a.tex_size, a.timeout)
        print(json.dumps(r, indent=1))
        ok &= bool(r.get("ok"))
    return 0 if ok else 1


if __name__ == "__main__":
    raise SystemExit(main())
