"""Recorder: bounded memory via spilling, and identical traces with or without spilling."""
from saarthi.fcsim.wire import ARM, ARM_KEEP, MODE_ALT_HOLD, CommandFrame
from saarthi.simcore.recorder import Recorder, load_trace
from saarthi.simcore.sim import SimConfig, Simulation


def _ctl(sim):
    if sim.step_index % 20 == 0:
        sim.set_command(CommandFrame(time_us=sim.time_us, arm=ARM if sim.t > 0.5 else ARM_KEEP, mode=MODE_ALT_HOLD,
                                     sticks=(0, 0, 0, 0.0 if sim.t < 1 else 0.7)))


def _record(tmp_path, name, spill_rows):
    rec = Recorder(100.0, spill_rows=spill_rows)
    sim = Simulation(SimConfig(seed=8), recorder=rec)
    sim.run(3.0, _ctl)
    assert len(rec.rows) <= spill_rows
    rec.write(tmp_path / name, summary={}, events=[])
    sim.close()
    return load_trace(tmp_path / name), rec.total_rows


def test_spilled_trace_matches_unspilled(tmp_path):
    (h1, r1), n1 = _record(tmp_path, "a", spill_rows=50)
    (h2, r2), n2 = _record(tmp_path, "b", spill_rows=10_000)
    assert h1 == h2 and n1 == n2 == len(r1) == len(r2) >= 290
    assert [list(map(repr, a)) for a in r1] == [list(map(repr, b)) for b in r2]   # NaN-aware equality
