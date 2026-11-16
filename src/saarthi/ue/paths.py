"""Locations of the Unreal project and engine (no global PATH dependency)."""
from __future__ import annotations

import os
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
UPROJECT = ROOT / "unreal" / "SaarthiUE" / "SaarthiUE.uproject"
CANDIDATES = (r"D:\UE_5.8", r"C:\Program Files\Epic Games\UE_5.8", r"E:\UE_5.8")


def engine_root() -> Path:
    for c in ([os.environ["SAARTHI_UE_ROOT"]] if os.environ.get("SAARTHI_UE_ROOT") else []) + list(CANDIDATES):
        if (Path(c) / "Engine" / "Binaries" / "Win64" / "UnrealEditor.exe").exists():
            return Path(c)
    raise FileNotFoundError("Unreal Engine 5.8 not found: set SAARTHI_UE_ROOT to the folder containing Engine\\")


def editor_exe() -> Path:
    return engine_root() / "Engine" / "Binaries" / "Win64" / "UnrealEditor.exe"
