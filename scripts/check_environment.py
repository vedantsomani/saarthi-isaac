"""Report the local Saarthi/Isaac runtime without launching Kit."""

from __future__ import annotations

import importlib.metadata as metadata
import json
from pathlib import Path
import subprocess
import sys


def version(name: str) -> str | None:
    try:
        return metadata.version(name)
    except metadata.PackageNotFoundError:
        return None


root = Path(__file__).resolve().parents[1]
isaac_path = Path(sys.executable).parents[2]
gpu = subprocess.run(
    ["nvidia-smi", "--query-gpu=name,driver_version,memory.total", "--format=csv,noheader"],
    capture_output=True,
    text=True,
    check=False,
)
import torch

report = {
    "project": str(root),
    "python": sys.executable,
    "python_version": sys.version.split()[0],
    "isaac_sim_path": str(isaac_path),
    "isaac_sim_version": (isaac_path / "VERSION").read_text(encoding="utf-8").strip(),
    "isaaclab": version("isaaclab"),
    "isaaclab_assets": version("isaaclab_assets"),
    "isaaclab_physx": version("isaaclab_physx"),
    "torch": torch.__version__,
    "cuda_available": torch.cuda.is_available(),
    "cuda_device": torch.cuda.get_device_name(0) if torch.cuda.is_available() else None,
    "gpu": gpu.stdout.strip(),
}
print(json.dumps(report, indent=2))
raise SystemExit(0 if report["isaaclab"] and report["cuda_available"] else 1)

