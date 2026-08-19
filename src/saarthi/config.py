"""Small configuration loader for the three project YAML files."""

from __future__ import annotations

from pathlib import Path
from typing import Any

import yaml


def load_yaml(path: str | Path) -> dict[str, Any]:
    with Path(path).open("r", encoding="utf-8") as stream:
        data = yaml.safe_load(stream)
    if not isinstance(data, dict):
        raise ValueError(f"Configuration must contain a mapping: {path}")
    return data


def load_project_config(root: str | Path) -> dict[str, dict[str, Any]]:
    root = Path(root)
    config_dir = root / "configs"
    return {
        "simulation": load_yaml(config_dir / "simulation.yaml"),
        "mission": load_yaml(config_dir / "mission.yaml"),
        "vehicle": load_yaml(config_dir / "vehicle.yaml"),
    }

