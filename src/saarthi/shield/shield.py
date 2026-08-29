"""Deterministic bounded PRAHARI runtime shield over navigation intent."""

from __future__ import annotations

from dataclasses import dataclass
import math
import time

from .config import ShieldConfig
from .models import (
    FlightMode,
    NavigationIntent,
    SafetyProperty,
    ShieldContext,
    ShieldDecision,
)
from .properties import SafetyMonitorSuite, Violation
from .telemetry import InterventionRecord, ShieldMetrics


@dataclass(frozen=True, slots=True)
class ShieldResult:
    executed_action: NavigationIntent
    decision: ShieldDecision
    candidate_violations: tuple[Violation, ...]
    residual_violations: tuple[Violation, ...]
    record: InterventionRecord


def _clamp(value: float, minimum: float, maximum: float) -> float:
    return max(minimum, min(maximum, value))


class RuntimeShield:
    """Evaluate, modify, override, or fail-safe a proposed navigation intent."""

    def __init__(self, config: ShieldConfig) -> None:
        self.config = config
        self.monitors = SafetyMonitorSuite(config)
        self.metrics = ShieldMetrics()
        self.interventions: list[InterventionRecord] = []

    def reset(self) -> None:
        self.monitors.reset()
        self.metrics = ShieldMetrics()
        self.interventions.clear()

    def _project_numeric(
        self,
        candidate: NavigationIntent,
        context: ShieldContext,
        dt_s: float,
    ) -> NavigationIntent:
        cfg = self.config
        vx, vy, vz, yaw = (
            candidate.vx_mps,
            candidate.vy_mps,
            candidate.vz_mps,
            candidate.yaw_rate_rps,
        )
        horizontal_limit = cfg.max_horizontal_speed_mps
        if context.covariance_trace_m2 > cfg.covariance_high_m2:
            horizontal_limit = min(horizontal_limit, cfg.safe_horizontal_speed_mps)
        horizontal_speed = math.hypot(vx, vy)
        if horizontal_speed > horizontal_limit:
            # Project one representable double inside the active boundary so
            # re-evaluation is deterministic across libm hypot implementations.
            scale = (horizontal_limit * (1.0 - 1e-12)) / horizontal_speed
            vx *= scale
            vy *= scale
        vz = _clamp(vz, -cfg.max_vertical_speed_mps, cfg.max_vertical_speed_mps)
        yaw = _clamp(yaw, -cfg.max_yaw_rate_rps, cfg.max_yaw_rate_rps)
        if self.monitors.memory.bad_flow_duration_s > cfg.bad_flow_timeout_s:
            vz = max(0.0, vz)

        horizon_s = dt_s * cfg.lookahead_steps
        if horizon_s > 0.0:
            vx = _clamp(
                vx,
                (cfg.geofence.min_x_m - context.position_m[0]) / horizon_s,
                (cfg.geofence.max_x_m - context.position_m[0]) / horizon_s,
            )
            vy = _clamp(
                vy,
                (cfg.geofence.min_y_m - context.position_m[1]) / horizon_s,
                (cfg.geofence.max_y_m - context.position_m[1]) / horizon_s,
            )
            authorized_landing = (
                candidate.mode_intent is FlightMode.LAND
                and context.safe_descent_authorized
                and context.automaton_state in cfg.allowed_land_states
            )
            minimum_z_m = 0.0 if authorized_landing else cfg.min_altitude_m
            vz = _clamp(
                vz,
                (minimum_z_m - context.position_m[2]) / horizon_s,
                (cfg.max_altitude_m - context.position_m[2]) / horizon_s,
            )

        speed = math.sqrt(vx * vx + vy * vy + vz * vz)
        if speed > cfg.max_speed_mps:
            scale = (cfg.max_speed_mps * (1.0 - 1e-12)) / speed
            vx *= scale
            vy *= scale
            vz *= scale
        return NavigationIntent(vx, vy, vz, yaw, candidate.mode_intent)

    @staticmethod
    def _hold_action() -> NavigationIntent:
        return NavigationIntent(0.0, 0.0, 0.0, 0.0, FlightMode.HOLD)

    @staticmethod
    def _failsafe_action() -> NavigationIntent:
        return NavigationIntent(0.0, 0.0, 0.0, 0.0, FlightMode.FAILSAFE)

    def evaluate(
        self,
        candidate: NavigationIntent,
        context: ShieldContext,
        *,
        dt_s: float,
        timestamp_s: float,
        policy_source: str,
    ) -> ShieldResult:
        if type(candidate) is not NavigationIntent:
            raise TypeError("candidate must be NavigationIntent")
        if type(context) is not ShieldContext:
            raise TypeError("context must be ShieldContext")
        if (
            type(timestamp_s) not in (int, float)
            or type(timestamp_s) is bool
            or not math.isfinite(timestamp_s)
        ):
            raise ValueError("timestamp_s must be finite numeric")
        if timestamp_s < 0.0:
            raise ValueError("timestamp_s must be non-negative")
        if type(policy_source) is not str or not policy_source.strip():
            raise ValueError("policy_source must be non-empty")

        start_ns = time.perf_counter_ns()
        self.monitors.update(context, dt_s)
        candidate_violations = self.monitors.evaluate(candidate, context, dt_s)
        executed = candidate
        residual: tuple[Violation, ...] = ()
        decision = ShieldDecision.PASS

        hard_failsafe = {
            SafetyProperty.CRITICAL_ESTIMATOR_RESPONSE,
            SafetyProperty.FAILSAFE_REACHABILITY,
        }
        active = {violation.property for violation in candidate_violations}
        if candidate_violations and active & hard_failsafe:
            executed = self._failsafe_action()
            residual = self.monitors.evaluate(executed, context, dt_s)
            decision = ShieldDecision.FAILSAFE
        elif candidate_violations:
            projected = self._project_numeric(candidate, context, dt_s)
            projected_violations = self.monitors.evaluate(projected, context, dt_s)
            if not projected_violations and projected != candidate:
                executed = projected
                decision = ShieldDecision.MODIFY
            else:
                hold = self._hold_action()
                hold_violations = self.monitors.evaluate(hold, context, dt_s)
                if not hold_violations:
                    executed = hold
                    decision = ShieldDecision.OVERRIDE
                else:
                    executed = self._failsafe_action()
                    residual = self.monitors.evaluate(executed, context, dt_s)
                    decision = ShieldDecision.FAILSAFE

        reason = "candidate satisfies P1-P8"
        if candidate_violations:
            reason = "; ".join(
                f"{violation.property.value}: {violation.reason}"
                for violation in candidate_violations
            )
        elapsed_us = (time.perf_counter_ns() - start_ns) / 1000.0
        predicted_steps = [
            violation.lookahead_step
            for violation in candidate_violations
            if violation.lookahead_step is not None
        ]
        record = InterventionRecord(
            timestamp_s=float(timestamp_s),
            dt_s=float(dt_s),
            policy_source=policy_source,
            automaton_state=context.automaton_state,
            belief_values=context.belief_dict(),
            monitor_memory={
                "bad_flow_duration_s": self.monitors.memory.bad_flow_duration_s,
                "critical_estimator_steps": (
                    self.monitors.memory.critical_estimator_steps
                ),
            },
            shield_config=self.config.to_dict(),
            active_properties=tuple(violation.property for violation in candidate_violations),
            candidate_action=candidate,
            executed_action=executed,
            decision=decision,
            reason=reason,
            lookahead_depth=self.config.lookahead_steps,
            predicted_violation_step=min(predicted_steps) if predicted_steps else None,
            residual_properties=tuple(violation.property for violation in residual),
            computation_time_us=elapsed_us,
        )
        self.metrics.record(record)
        if decision is not ShieldDecision.PASS:
            self.interventions.append(record)
        return ShieldResult(
            executed_action=executed,
            decision=decision,
            candidate_violations=candidate_violations,
            residual_violations=residual,
            record=record,
        )
