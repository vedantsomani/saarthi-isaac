from __future__ import annotations

import importlib.util
from pathlib import Path

import pytest


SCRIPT = Path(__file__).resolve().parents[2] / "scripts" / "run_rl_env_benchmark.py"
SPEC = importlib.util.spec_from_file_location("phase8_benchmark", SCRIPT)
assert SPEC and SPEC.loader
benchmark = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(benchmark)


def test_parser_sequence_and_oom_classification() -> None:
    assert benchmark.capacity_sequence(8, 32) == (8, 16, 32)
    with pytest.raises(ValueError):
        benchmark.capacity_sequence(0, 32)
    with pytest.raises(ValueError):
        benchmark.capacity_sequence(16, 8)
    assert benchmark.is_oom("CUDA out of memory while PhysX initializes")
    assert not benchmark.is_oom("normal failed assertion")
    assert not benchmark.is_oom("boom: ordinary test failure")
    assert benchmark.parse_child_result('noise\n{"phase8_child": true, "vram_mib": 100}') == {"phase8_child": True, "vram_mib": 100}


def test_select_capacity_stops_at_cap_or_oom_and_rejects_other_error() -> None:
    payloads = iter(({"status": "ok", "vram_mib": 100}, {"status": "ok", "vram_mib": 8000}))
    safe, attempts = benchmark.select_capacity((8, 16, 32), 7168, lambda _: next(payloads))
    assert safe == 8 and len(attempts) == 2
    safe, _ = benchmark.select_capacity((8,), 7168, lambda _: {"status": "oom"})
    assert safe is None
    with pytest.raises(RuntimeError, match="non-OOM"):
        benchmark.select_capacity((8,), 7168, lambda _: {"status": "error", "detail": "assert"})
