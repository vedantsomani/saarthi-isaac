"""Exercise the deterministic Phase 16 command-to-wrench contract."""

from __future__ import annotations

import argparse
import json
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))

from saarthi.control import (  # noqa: E402
    CommandKind,
    FlightCommand,
    FlightCommandAPI,
    GeometricPositionController,
    button_command,
    intent_to_physical_setpoint,
    keyboard_command,
)
from saarthi.shield import (  # noqa: E402
    EstimatorHealth,
    RuntimeShield,
    ShieldConfig,
    ShieldContext,
)


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--output",
        type=Path,
        default=ROOT / "logs" / "control" / "phase16_trace.json",
    )
    args = parser.parse_args()

    api = FlightCommandAPI()
    shield = RuntimeShield(ShieldConfig())
    controller = GeometricPositionController(
        position_kp=(1.5, 1.5, 2.0),
        velocity_kd=(1.5, 1.5, 1.5),
        attitude_kp=(0.007, 0.007, 0.003),
        angular_kd=(0.001, 0.001, 0.001),
        max_horizontal_accel=2.0,
        max_thrust_ratio=1.9,
        max_moment=(0.01, 0.01, 0.006),
    )
    position = (0.0, 0.0, 1.0)
    yaw_rad = 0.0
    commands = (
        button_command("ARM"),
        button_command("TAKEOFF"),
        keyboard_command("W"),
        keyboard_command("Q"),
        keyboard_command("H"),
        button_command("AUTO"),
        button_command("RETURN HOME"),
        button_command("LAND"),
        FlightCommand(CommandKind.DISARM, "contract"),
    )
    rows: list[dict[str, object]] = []
    for step, command in enumerate(commands):
        result = api.dispatch(command)
        row: dict[str, object] = {
            "step": step,
            "source": command.source,
            "command": command.kind.value,
            "accepted": result.accepted,
            "mode": result.mode.value,
            "armed": result.armed,
            "event": result.event,
            "reason": result.reason,
        }
        if result.intent is not None:
            shield_result = shield.evaluate(
                result.intent,
                ShieldContext(
                    position_m=position,
                    velocity_mps=(0.0, 0.0, 0.0),
                    position_covariance_diag_m2=(0.01, 0.01, 0.01),
                    flow_quality=1.0,
                    estimator_health=EstimatorHealth.GOOD,
                    tilt_rad=0.0,
                    current_mode=result.mode,
                    automaton_state="RETURN_HOME" if result.mode.value in {"RTL", "LAND"} else "READY",
                    safe_descent_authorized=result.mode.value == "LAND",
                    fallback_reachable=True,
                ),
                dt_s=0.05,
                timestamp_s=step * 0.05,
                policy_source=command.source,
            )
            row["candidate_intent"] = result.intent.to_dict()
            row["shield_decision"] = shield_result.decision.value
            row["executed_intent"] = shield_result.executed_action.to_dict()
            if shield_result.executed_action.mode_intent.value in {"MANUAL", "AUTO", "HOLD"}:
                setpoint = intent_to_physical_setpoint(
                    shield_result.executed_action, position, yaw_rad, 0.25
                )
                wrench = controller.compute(
                    position,
                    (0.0, 0.0, 0.0),
                    (1.0, 0.0, 0.0, 0.0),
                    (0.0, 0.0, 0.0),
                    setpoint.position_enu_m,
                    0.03,
                    setpoint.yaw_rad,
                )
                row["physical_target"] = {
                    "position_enu_m": list(setpoint.position_enu_m),
                    "yaw_rad": setpoint.yaw_rad,
                }
                row["controller_wrench"] = {
                    "thrust_n": wrench.thrust,
                    "moment_nm": list(wrench.moment),
                }
        rows.append(row)

    payload = {
        "schema_version": 1,
        "position_was_not_mutated": position == (0.0, 0.0, 1.0),
        "final_mode": api.mode.value,
        "final_armed": api.armed,
        "commands": rows,
    }
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(
        json.dumps(payload, indent=2, sort_keys=True) + "\n", encoding="utf-8"
    )
    print(json.dumps({
        "commands": len(rows),
        "final_mode": api.mode.value,
        "final_armed": api.armed,
        "position_was_not_mutated": payload["position_was_not_mutated"],
        "output": str(args.output),
    }, sort_keys=True))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
