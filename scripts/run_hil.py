"""Run the deterministic host bridge against the mock flight controller."""

from __future__ import annotations

import argparse
from dataclasses import asdict
import json
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))

from saarthi.hil import (  # noqa: E402
    HILBridge,
    MockFlightController,
    SimSensorState,
    memory_transport_pair,
)
from saarthi.sensors import GnssState  # noqa: E402
from saarthi.shield import FlightMode  # noqa: E402


def sensor_state(fault_flags: int) -> SimSensorState:
    return SimSensorState(
        imu_accel_mps2=(0.0, 0.0, 9.81),
        imu_gyro_rps=(0.0, 0.0, 0.0),
        flow_velocity_body_mps=(0.2, 0.0),
        flow_quality=0.9,
        range_m=1.5,
        gnss_state=GnssState.AVAILABLE if not fault_flags else GnssState.DENIED,
        gnss_position_enu_m=(1.0, 2.0, 1.5) if not fault_flags else None,
        mode=FlightMode.AUTO,
        fault_flags=fault_flags,
        wind_velocity_enu_mps=(2.0, 0.0, 0.0),
    )


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--mock", action="store_true", help="required: no real hardware is claimed")
    parser.add_argument(
        "--output",
        type=Path,
        default=ROOT / "logs" / "hil" / "mock_bridge.json",
    )
    args = parser.parse_args()
    if not args.mock:
        parser.error("only --mock is accepted until real Saarthi H7 hardware is connected")

    host_transport, fc_transport = memory_transport_pair()
    current_us = [1_000_000]
    bridge = HILBridge(host_transport, clock_us=lambda: current_us[0])
    mock = MockFlightController(fc_transport)
    rows: list[dict[str, object]] = []
    for index, flags in enumerate((0, 1, 0)):
        sent = bridge.send_sim_state(sensor_state(flags))
        command = mock.step()
        current_us[0] = sent.timestamp_us + 1_500
        result = bridge.receive_fc_command()
        rows.append({
            "step": index,
            "fault_flags": flags,
            "status": result.status.value,
            "dropped_before": result.dropped_before,
            "mode": None if command is None else command.mode.value,
            "controller_state": None if command is None else command.controller_state,
            "shield_state": None if command is None else command.shield_state.value,
            "safe_intent": result.safe_intent.to_dict(),
        })
        current_us[0] += 10_000
    payload = {
        "schema_version": 1,
        "transport": "IN_MEMORY_MOCK",
        "real_hardware_claimed": False,
        "rows": rows,
        "bridge_metrics": asdict(bridge.metrics),
        "mock_received_frames": mock.received_frames,
    }
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(payload, indent=2, sort_keys=True) + "\n", encoding="utf-8")
    print(json.dumps(payload, sort_keys=True))
    bridge.close()
    fc_transport.close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
