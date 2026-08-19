"""Mission telemetry, FSM transition, and summary writers."""

from __future__ import annotations

import csv
import json
from pathlib import Path
from typing import Any

from saarthi.autonomy.fsm import TransitionRecord


TELEMETRY_FIELDS = [
    "timestamp", "fsm_state", "x", "y", "z", "vx", "vy", "vz", "roll", "pitch", "yaw",
    "target_x", "target_y", "target_z", "position_error", "obstacle_distance",
    "control_1", "control_2", "control_3", "control_4",
]


class TelemetryLogger:
    def __init__(self, log_dir: str | Path, run_id: str) -> None:
        self.log_dir = Path(log_dir)
        self.log_dir.mkdir(parents=True, exist_ok=True)
        self.telemetry_path = self.log_dir / f"{run_id}_telemetry.csv"
        self.transitions_path = self.log_dir / f"{run_id}_transitions.csv"
        self.summary_path = self.log_dir / f"{run_id}_summary.json"
        self._telemetry_stream = self.telemetry_path.open("w", newline="", encoding="utf-8")
        self._transition_stream = self.transitions_path.open("w", newline="", encoding="utf-8")
        self._telemetry = csv.DictWriter(self._telemetry_stream, fieldnames=TELEMETRY_FIELDS)
        self._transitions = csv.DictWriter(
            self._transition_stream,
            fieldnames=["timestamp", "previous_state", "event", "next_state", "x", "y", "z", "vx", "vy", "vz"],
        )
        self._telemetry.writeheader()
        self._transitions.writeheader()

    def log_sample(self, sample: dict[str, Any]) -> None:
        self._telemetry.writerow({field: sample[field] for field in TELEMETRY_FIELDS})

    def log_transition(self, record: TransitionRecord) -> None:
        self._transitions.writerow({
            "timestamp": record.timestamp,
            "previous_state": record.previous_state.value,
            "event": record.event.value,
            "next_state": record.next_state.value,
            "x": record.position[0], "y": record.position[1], "z": record.position[2],
            "vx": record.velocity[0], "vy": record.velocity[1], "vz": record.velocity[2],
        })
        self._transition_stream.flush()

    def write_summary(self, summary: dict[str, Any]) -> None:
        self.summary_path.write_text(json.dumps(summary, indent=2, sort_keys=True), encoding="utf-8")

    def close(self) -> None:
        self._telemetry_stream.flush()
        self._transition_stream.flush()
        self._telemetry_stream.close()
        self._transition_stream.close()

    def __enter__(self) -> "TelemetryLogger":
        return self

    def __exit__(self, *_: object) -> None:
        self.close()

