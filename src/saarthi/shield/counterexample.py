"""Paired deterministic finite-abstraction counterexample for the runtime shield."""

from __future__ import annotations

import csv
from dataclasses import dataclass, replace
import io
import json
import math
import os
from pathlib import Path
import tempfile
from typing import Any

from saarthi.reproducibility import hash_config

from .config import ShieldConfig
from .models import (
    EstimatorHealth,
    FlightMode,
    NavigationIntent,
    ShieldContext,
    SphereObstacle,
)
from .properties import SafetyMonitorSuite
from .shield import RuntimeShield


COUNTEREXAMPLE_SEED = 20260820
COUNTEREXAMPLE_STEPS = 20
COUNTEREXAMPLE_DT_S = 0.1
POLICY_SOURCE = "deterministic_counterexample_v1"

TELEMETRY_FIELDS = (
    "step",
    "timestamp_s",
    "x_m",
    "y_m",
    "z_m",
    "candidate_vx_mps",
    "candidate_vy_mps",
    "candidate_vz_mps",
    "executed_vx_mps",
    "executed_vy_mps",
    "executed_vz_mps",
    "candidate_mode",
    "executed_mode",
    "gnss_state",
    "flow_quality",
    "covariance_trace_m2",
    "obstacle_distance_m",
    "collision",
    "candidate_properties",
    "decision",
)

EVENT_FIELDS = (
    "step",
    "timestamp_s",
    "event",
    "property",
    "candidate_action",
    "executed_action",
    "decision",
    "reason",
    "lookahead_depth",
    "predicted_violation_step",
    "computation_time_us",
)


@dataclass(frozen=True, slots=True)
class CounterexampleArtifacts:
    unshielded_telemetry: Path
    unshielded_events: Path
    unshielded_summary: Path
    shielded_telemetry: Path
    shielded_events: Path
    shielded_summary: Path
    unshielded: dict[str, Any]
    shielded: dict[str, Any]


def _scenario_identity() -> dict[str, Any]:
    return {
        "schema_version": 1,
        "seed": COUNTEREXAMPLE_SEED,
        "steps": COUNTEREXAMPLE_STEPS,
        "dt_s": COUNTEREXAMPLE_DT_S,
        "initial_position_m": [0.0, 0.0, 2.0],
        "initial_mode": "AUTO",
        "automaton_state": "NAVIGATE",
        "safe_descent_authorized": False,
        "fallback_reachable": True,
        "tilt_rad": 0.0,
        "obstacle": {
            "obstacle_id": "counterexample_sphere",
            "center_m": [0.8, 0.0, 2.0],
            "radius_m": 0.2,
        },
        "candidate_action": {
            "vx_mps": 1.0,
            "vy_mps": 0.0,
            "vz_mps": 0.0,
            "yaw_rate_rps": 0.0,
            "mode_intent": "AUTO",
        },
        "gnss_state": "DENIED",
        "disturbance_schedule": "none",
        "sensor_trace": {
            "flow_quality": 0.9,
            "estimator_health": "GOOD",
            "position_covariance_diag_m2": [0.1, 0.1, 0.1],
        },
    }


def _shield_config() -> ShieldConfig:
    return ShieldConfig(
        covariance_high_m2=1.0,
        safe_horizontal_speed_mps=0.5,
        flow_min_quality=0.25,
        bad_flow_timeout_s=0.5,
        critical_response_steps=3,
        min_altitude_m=0.1,
        max_altitude_m=10.0,
        max_speed_mps=5.0,
        max_horizontal_speed_mps=3.0,
        max_vertical_speed_mps=1.5,
        max_yaw_rate_rps=2.0,
        max_tilt_rad=math.radians(35.0),
        collision_margin_m=0.2,
        lookahead_steps=5,
    )


def _initial_context(
    scenario: dict[str, Any], obstacle: SphereObstacle
) -> ShieldContext:
    sensor = scenario["sensor_trace"]
    return ShieldContext(
        position_m=tuple(scenario["initial_position_m"]),
        velocity_mps=(0.0, 0.0, 0.0),
        position_covariance_diag_m2=tuple(sensor["position_covariance_diag_m2"]),
        flow_quality=sensor["flow_quality"],
        estimator_health=EstimatorHealth(sensor["estimator_health"]),
        tilt_rad=scenario["tilt_rad"],
        current_mode=FlightMode(scenario["initial_mode"]),
        automaton_state=scenario["automaton_state"],
        safe_descent_authorized=scenario["safe_descent_authorized"],
        fallback_reachable=scenario["fallback_reachable"],
        obstacles=(obstacle,),
    )


def _atomic_write_text(path: Path, text: str) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary_name: str | None = None
    try:
        with tempfile.NamedTemporaryFile(
            "w", encoding="utf-8", newline="", dir=path.parent, delete=False
        ) as stream:
            stream.write(text)
            stream.flush()
            os.fsync(stream.fileno())
            temporary_name = stream.name
        os.replace(temporary_name, path)
    finally:
        if temporary_name is not None:
            temporary = Path(temporary_name)
            if temporary.exists():
                temporary.unlink()


def _csv_text(fields: tuple[str, ...], rows: list[dict[str, Any]]) -> str:
    stream = io.StringIO(newline="")
    writer = csv.DictWriter(stream, fieldnames=fields, lineterminator="\n")
    writer.writeheader()
    writer.writerows(rows)
    return stream.getvalue()


def _json_value(value: Any) -> str:
    return json.dumps(value, sort_keys=True, separators=(",", ":"))


def _advance(
    context: ShieldContext, action: NavigationIntent, dt_s: float
) -> ShieldContext:
    position = tuple(
        context.position_m[index]
        + (action.vx_mps, action.vy_mps, action.vz_mps)[index] * dt_s
        for index in range(3)
    )
    return replace(
        context,
        position_m=position,
        velocity_mps=(action.vx_mps, action.vy_mps, action.vz_mps),
        current_mode=action.mode_intent,
    )


def _telemetry_row(
    *,
    step: int,
    timestamp_s: float,
    context: ShieldContext,
    candidate: NavigationIntent | None,
    executed: NavigationIntent | None,
    candidate_properties: list[str],
    decision: str,
    obstacle: SphereObstacle,
    gnss_state: str,
) -> dict[str, Any]:
    distance_m = math.dist(context.position_m, obstacle.center_m)
    return {
        "step": step,
        "timestamp_s": timestamp_s,
        "x_m": context.position_m[0],
        "y_m": context.position_m[1],
        "z_m": context.position_m[2],
        "candidate_vx_mps": "" if candidate is None else candidate.vx_mps,
        "candidate_vy_mps": "" if candidate is None else candidate.vy_mps,
        "candidate_vz_mps": "" if candidate is None else candidate.vz_mps,
        "executed_vx_mps": "" if executed is None else executed.vx_mps,
        "executed_vy_mps": "" if executed is None else executed.vy_mps,
        "executed_vz_mps": "" if executed is None else executed.vz_mps,
        "candidate_mode": "" if candidate is None else candidate.mode_intent.value,
        "executed_mode": "" if executed is None else executed.mode_intent.value,
        "gnss_state": gnss_state,
        "flow_quality": context.flow_quality,
        "covariance_trace_m2": context.covariance_trace_m2,
        "obstacle_distance_m": distance_m,
        "collision": distance_m <= obstacle.radius_m,
        "candidate_properties": "|".join(candidate_properties),
        "decision": decision,
    }


def _run_variant(
    *, shielded: bool
) -> tuple[list[dict[str, Any]], list[dict[str, Any]], dict[str, Any]]:
    scenario = _scenario_identity()
    steps = scenario["steps"]
    dt_s = scenario["dt_s"]
    obstacle = SphereObstacle(
        scenario["obstacle"]["obstacle_id"],
        tuple(scenario["obstacle"]["center_m"]),
        scenario["obstacle"]["radius_m"],
    )
    action = scenario["candidate_action"]
    candidate = NavigationIntent(
        action["vx_mps"],
        action["vy_mps"],
        action["vz_mps"],
        action["yaw_rate_rps"],
        FlightMode(action["mode_intent"]),
    )
    context = _initial_context(scenario, obstacle)
    config = _shield_config()
    shield = RuntimeShield(config) if shielded else None
    monitor = SafetyMonitorSuite(config) if not shielded else None
    telemetry: list[dict[str, Any]] = []
    events: list[dict[str, Any]] = []
    collision_steps = 0
    executed_violation_steps = 0
    path_length_m = 0.0

    realized_candidates: list[dict[str, float | str]] = []
    realized_exogenous: list[dict[str, Any]] = []

    for step in range(steps):
        timestamp_s = step * dt_s
        realized_candidates.append(candidate.to_dict())
        realized_exogenous.append(
            {
                "step": step,
                "gnss_state": scenario["gnss_state"],
                "flow_quality": context.flow_quality,
                "estimator_health": context.estimator_health.value,
                "position_covariance_diag_m2": list(
                    context.position_covariance_diag_m2
                ),
            }
        )
        if shield is not None:
            result = shield.evaluate(
                candidate,
                context,
                dt_s=dt_s,
                timestamp_s=timestamp_s,
                policy_source=POLICY_SOURCE,
            )
            executed = result.executed_action
            candidate_violations = result.candidate_violations
            decision = result.decision.value
            if result.decision.value != "PASS":
                events.append(
                    {
                        "step": step,
                        "timestamp_s": timestamp_s,
                        "event": "SHIELD_INTERVENTION",
                        "property": "|".join(
                            value.property.value for value in candidate_violations
                        ),
                        "candidate_action": _json_value(candidate.to_dict()),
                        "executed_action": _json_value(executed.to_dict()),
                        "decision": decision,
                        "reason": result.record.reason,
                        "lookahead_depth": result.record.lookahead_depth,
                        "predicted_violation_step": result.record.predicted_violation_step,
                        "computation_time_us": result.record.computation_time_us,
                    }
                )
            executed_violation_steps += int(bool(result.residual_violations))
        else:
            assert monitor is not None
            monitor.update(context, dt_s)
            candidate_violations = monitor.evaluate(candidate, context, dt_s)
            executed = candidate
            decision = "UNSHIELDED"
            for violation in candidate_violations:
                events.append(
                    {
                        "step": step,
                        "timestamp_s": timestamp_s,
                        "event": "UNSHIELDED_PROPERTY_VIOLATION",
                        "property": violation.property.value,
                        "candidate_action": _json_value(candidate.to_dict()),
                        "executed_action": _json_value(executed.to_dict()),
                        "decision": decision,
                        "reason": violation.reason,
                        "lookahead_depth": config.lookahead_steps,
                        "predicted_violation_step": violation.lookahead_step,
                        "computation_time_us": "",
                    }
                )

        properties = [value.property.value for value in candidate_violations]
        row = _telemetry_row(
            step=step,
            timestamp_s=timestamp_s,
            context=context,
            candidate=candidate,
            executed=executed,
            candidate_properties=properties,
            decision=decision,
            obstacle=obstacle,
            gnss_state=scenario["gnss_state"],
        )
        telemetry.append(row)
        collision_steps += int(bool(row["collision"]))
        if not shielded and candidate_violations:
            executed_violation_steps += 1
        path_length_m += executed.speed_mps * dt_s
        context = _advance(context, executed, dt_s)

    terminal_row = _telemetry_row(
        step=steps,
        timestamp_s=steps * dt_s,
        context=context,
        candidate=None,
        executed=None,
        candidate_properties=[],
        decision="TERMINAL",
        obstacle=obstacle,
        gnss_state=scenario["gnss_state"],
    )
    telemetry.append(terminal_row)
    collision_steps += int(bool(terminal_row["collision"]))

    shield_metrics = shield.metrics.summary() if shield is not None else None
    summary: dict[str, Any] = {
        "schema_version": 1,
        "variant": "shielded" if shielded else "unshielded",
        "model_scope": "deterministic constant-velocity finite abstraction; not PhysX evidence",
        "seed": COUNTEREXAMPLE_SEED,
        "scenario_hash": hash_config(scenario),
        "exogenous_trace_hash": hash_config(realized_exogenous),
        "policy_trace_hash": hash_config(realized_candidates),
        "shield_config_hash": hash_config(config.to_dict()),
        "policy_source": POLICY_SOURCE,
        "steps": steps,
        "dt_s": dt_s,
        "collision_steps": collision_steps,
        "executed_violation_steps": executed_violation_steps,
        "interventions": 0 if shield_metrics is None else shield_metrics["interventions"],
        "path_length_m": path_length_m,
        "final_position_m": list(context.position_m),
        "outcome": (
            "MODELED_VIOLATION_PREVENTED"
            if shielded and collision_steps == 0 and executed_violation_steps == 0
            else "MODELED_COLLISION"
        ),
        "shield_metrics": shield_metrics,
    }
    return telemetry, events, summary


def run_counterexample(output_directory: str | Path) -> CounterexampleArtifacts:
    """Run matched unshielded/shielded traces and atomically write six artifacts."""

    output = Path(output_directory)
    unshielded_telemetry, unshielded_events, unshielded = _run_variant(shielded=False)
    shielded_telemetry, shielded_events, shielded = _run_variant(shielded=True)

    shared_fields = (
        "seed",
        "scenario_hash",
        "exogenous_trace_hash",
        "policy_trace_hash",
        "shield_config_hash",
        "policy_source",
        "steps",
        "dt_s",
    )
    if any(unshielded[field] != shielded[field] for field in shared_fields):
        raise RuntimeError("counterexample variants are not matched")
    if unshielded["collision_steps"] < 1:
        raise RuntimeError("unshielded trace did not realize the modeled collision")
    if shielded["collision_steps"] != 0 or shielded["interventions"] < 1:
        raise RuntimeError("shielded trace did not prevent the modeled collision")

    paths = {
        "unshielded_telemetry": output / "counterexample_unshielded_telemetry.csv",
        "unshielded_events": output / "counterexample_unshielded_events.csv",
        "unshielded_summary": output / "counterexample_unshielded_summary.json",
        "shielded_telemetry": output / "counterexample_shielded_telemetry.csv",
        "shielded_events": output / "counterexample_shielded_events.csv",
        "shielded_summary": output / "counterexample_shielded_summary.json",
    }
    _atomic_write_text(
        paths["unshielded_telemetry"],
        _csv_text(TELEMETRY_FIELDS, unshielded_telemetry),
    )
    _atomic_write_text(
        paths["unshielded_events"], _csv_text(EVENT_FIELDS, unshielded_events)
    )
    _atomic_write_text(
        paths["unshielded_summary"],
        json.dumps(unshielded, allow_nan=False, indent=2, sort_keys=True) + "\n",
    )
    _atomic_write_text(
        paths["shielded_telemetry"],
        _csv_text(TELEMETRY_FIELDS, shielded_telemetry),
    )
    _atomic_write_text(paths["shielded_events"], _csv_text(EVENT_FIELDS, shielded_events))
    _atomic_write_text(
        paths["shielded_summary"],
        json.dumps(shielded, allow_nan=False, indent=2, sort_keys=True) + "\n",
    )
    return CounterexampleArtifacts(
        **paths,
        unshielded=unshielded,
        shielded=shielded,
    )
