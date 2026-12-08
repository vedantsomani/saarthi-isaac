"""Flight recorder: decimated state trace + events, for analysis and state playback.

Columns are SI. `truth_*` columns are simulator ground truth, written for scoring and
clearly separated from the firmware's `est_*` estimate. Playback of a recording replays
recorded states; re-simulation re-runs the seeded scenario (see docs/sim/REPLAY.md).
"""
from __future__ import annotations

import csv
import gzip
import json
import math
from pathlib import Path

from .frames import q_to_euler

COLUMNS = ["t", "truth_n", "truth_e", "truth_d", "truth_vn", "truth_ve", "truth_vd", "truth_roll", "truth_pitch",
           "truth_yaw", "truth_p", "truth_q", "truth_r", "est_n", "est_e", "est_d", "est_vn", "est_ve", "est_vd",
           "est_roll", "est_pitch", "est_yaw", "motor0", "motor1", "motor2", "motor3", "rotor0", "rotor1", "rotor2",
           "rotor3", "esc_armed", "fc_armed", "mode", "status", "imu_health", "baro_health", "mag_health", "imu_used",
           "baro_used", "nav_source", "batt_v", "batt_a", "batt_soc", "wind_n", "wind_e", "wind_d", "odom_n", "odom_e",
           "odom_quality", "contact_n", "gnss_state", "gnss_fix_age_s",
           # Fidelity-model outputs (NaN / 1.0 / 0.0 when the model is off in the selected profile).
           "batt_temp_c", "thrust_ratio_mean", "vrs_severity"]


class Recorder:
    """Rows are buffered in memory and spilled to a temporary multi-member gzip every `spill_rows`
    rows, so memory stays bounded on long recordings (30-min soak grew ~80 MB before spilling)."""

    def __init__(self, rate_hz: float = 100.0, spill_rows: int = 3000) -> None:
        self.rate_hz = rate_hz
        self.rows: list[list] = []
        self._next = 0.0
        self.spill_rows = spill_rows
        self._spill: Path | None = None
        self.total_rows = 0

    @staticmethod
    def _fmt(row):
        return [f"{x:.6g}" if isinstance(x, float) else x for x in row]

    def _flush_spill(self) -> None:
        if not self.rows:
            return
        if self._spill is None:
            import tempfile
            fd, name = tempfile.mkstemp(prefix="saarthi_trace_", suffix=".csv.gz")
            import os
            os.close(fd)
            self._spill = Path(name)
            with gzip.open(self._spill, "wt", newline="", encoding="utf-8") as f:
                csv.writer(f).writerow(COLUMNS)
        with gzip.open(self._spill, "at", newline="", encoding="utf-8") as f:   # new gzip member per chunk
            w = csv.writer(f)
            for row in self.rows:
                w.writerow(self._fmt(row))
        self.rows.clear()

    def sample(self, sim) -> None:
        if sim.t + 1e-9 < self._next or sim.actuator is None:
            return
        self._next += 1.0 / self.rate_hz
        v, a, h = sim.vehicle, sim.actuator, sim.health
        tr = q_to_euler(v.s.q)
        es = q_to_euler(a.q)
        wind = sim.env.wind_ned()
        odo = sim.last_odometry
        self.rows.append([
            round(sim.t, 6), *v.s.pos, *v.s.vel, *tr, *v.s.omega, *a.pos_ned, *a.vel_ned, *es, *a.motor,
            *v.rotor_omega, int(sim.esc[1]), int(a.armed), a.mode, a.status,
            "".join(str(x) for x in h.imu), "".join(str(x) for x in h.baro), h.mag, h.imu_used_mask,
            h.baro_used_mask, h.nav_source, v.battery.voltage, v.battery.current, v.battery.soc, *wind,
            odo.pos_ned[0] if odo else math.nan, odo.pos_ned[1] if odo else math.nan, odo.quality if odo else 0,
            v.contact_force,
            {"ACQUIRING": 0, "AVAILABLE": 1, "DENIED": 2, "RECOVERING": 3}.get(sim.gnss.state, -1) if sim.gnss else -1,
            (sim.time_us - sim.last_gnss.time_us) * 1e-6 if sim.last_gnss else math.nan,
            v.battery.temperature_c if v.battery.thermal else math.nan,
            sum(v.thrust_ratio) / 4.0,
            v.aero.vrs_max if v.aero is not None else 0.0,
        ])
        self.total_rows += 1
        if len(self.rows) >= self.spill_rows:
            self._flush_spill()

    def write(self, directory: Path, *, summary: dict, events: list[dict]) -> None:
        directory.mkdir(parents=True, exist_ok=True)
        target = directory / "trace.csv.gz"
        if self._spill is not None:
            self._flush_spill()
            import shutil
            shutil.move(str(self._spill), target)
            self._spill = None
        else:
            with gzip.open(target, "wt", newline="", encoding="utf-8") as f:
                w = csv.writer(f)
                w.writerow(COLUMNS)
                for row in self.rows:
                    w.writerow(self._fmt(row))
            self.rows.clear()
        (directory / "events.json").write_text(json.dumps(events, indent=1, default=str), encoding="utf-8")
        (directory / "summary.json").write_text(json.dumps(summary, indent=2, default=str), encoding="utf-8")


def load_trace(directory: Path) -> tuple[list[str], list[list[float]]]:
    with gzip.open(Path(directory) / "trace.csv.gz", "rt", encoding="utf-8") as f:
        r = csv.reader(f)
        header = next(r)
        text_cols = {i for i, name in enumerate(header) if name in ("imu_health", "baro_health")}
        rows = [[x if i in text_cols else float(x) for i, x in enumerate(row)] for row in r]
    return header, rows
