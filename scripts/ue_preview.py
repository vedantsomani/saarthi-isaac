"""Render a static editor preview of generated assets; never starts flight physics."""
import argparse
import json
import os
from pathlib import Path
import subprocess
import sys

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/"src"))
from saarthi.ue.paths import UPROJECT, editor_exe


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--world",choices=["bennett","coastal","test_range","indoor","foothills","Earth"],default="coastal")
    ap.add_argument("--detail",action="store_true",help="Closer foothill village asset preview")
    a=ap.parse_args()
    if a.detail and a.world != "foothills":
        ap.error("--detail is available for foothills")
    image=ROOT/"logs/ue/previews"/f"{a.world}{'_village' if a.detail else ''}.png"
    image.parent.mkdir(parents=True,exist_ok=True)
    image.unlink(missing_ok=True)
    receipt=Path(str(image)+".json")
    receipt.unlink(missing_ok=True)
    env=dict(os.environ,SAARTHI_PREVIEW_WORLD=a.world,SAARTHI_PREVIEW_IMAGE=str(image),
             SAARTHI_UE_MODE="asset_preview",SAARTHI_PREVIEW_SCRIPT=str(ROOT/"unreal/scripts/preview_world.py"),
             SAARTHI_PREVIEW_DETAIL="1" if a.detail else "0")
    startup=subprocess.STARTUPINFO()
    startup.dwFlags|=subprocess.STARTF_USESHOWWINDOW
    startup.wShowWindow=subprocess.SW_HIDE
    initial_map = "/Game/Saarthi/Maps/Saarthi_Earth" if a.world == "Earth" else "/Engine/Maps/Entry"
    result=subprocess.run([str(editor_exe()),str(UPROJECT),initial_map,
        "-unattended","-nosplash","-nop4", *(["-EnablePlugins=CesiumForUnreal"] if a.world == "Earth" else []),
        f"-abslog={image.with_suffix('.log')}"],env=env,startupinfo=startup,timeout=180)
    report=json.loads(receipt.read_text(encoding="utf-8")) if receipt.exists() else {"ok":False,"error":"no preview receipt"}
    report["exit_code"]=result.returncode
    print(json.dumps(report,indent=2))
    return 0 if report.get("ok") and result.returncode==0 else 1


if __name__=="__main__":
    raise SystemExit(main())
