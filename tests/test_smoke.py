"""Opt-in simulator smoke test; normal pytest runs stay fast and GUI-free."""

from __future__ import annotations

import os
from pathlib import Path
import subprocess
import sys

import pytest


@pytest.mark.isaacsim
@pytest.mark.skipif(os.getenv("SAARTHI_RUN_SIM_SMOKE") != "1", reason="set SAARTHI_RUN_SIM_SMOKE=1")
def test_isaac_sim_smoke() -> None:
    root = Path(__file__).resolve().parents[1]
    result = subprocess.run(
        [sys.executable, str(root / "scripts" / "smoke_test.py"), "--viz", "none"],
        cwd=root,
        timeout=180,
        check=False,
    )
    assert result.returncode == 0

