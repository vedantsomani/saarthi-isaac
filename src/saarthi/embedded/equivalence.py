"""Deterministic Python-versus-compiled-C shield equivalence harness."""

from __future__ import annotations

from collections import Counter
import hashlib
import math
from pathlib import Path
import random
import statistics
import time

from saarthi.shield import (
    EstimatorHealth,
    FlightMode,
    NavigationIntent,
    RuntimeShield,
    ShieldConfig,
    ShieldContext,
    SphereObstacle,
)

from .monitor import EmbeddedShield, property_mask


def benchmark_host_wrapper(
    library_path: str | Path, *, iterations: int = 10_000
) -> dict[str, float | int]:
    if type(iterations) is not int or iterations < 100:
        raise ValueError("benchmark iterations must be an integer >= 100")
    embedded = EmbeddedShield(library_path)
    context = ShieldContext(
        position_m=(0.0, 0.0, 2.0),
        velocity_mps=(0.0, 0.0, 0.0),
        position_covariance_diag_m2=(0.1, 0.1, 0.1),
        flow_quality=1.0,
        estimator_health=EstimatorHealth.GOOD,
        tilt_rad=0.0,
        current_mode=FlightMode.AUTO,
        automaton_state="NAVIGATE",
        safe_descent_authorized=False,
        fallback_reachable=True,
    )
    candidate = NavigationIntent(0.4, 0.0, 0.0, 0.0, FlightMode.AUTO)
    for _ in range(100):
        embedded.step(candidate, context, dt_s=0.05)
    samples_us: list[float] = []
    for _ in range(iterations):
        start_ns = time.perf_counter_ns()
        embedded.step(candidate, context, dt_s=0.05)
        samples_us.append((time.perf_counter_ns() - start_ns) / 1000.0)
    ordered = sorted(samples_us)
    return {
        "iterations": iterations,
        "mean_us": statistics.fmean(samples_us),
        "median_us": statistics.median(samples_us),
        "p95_us": ordered[math.ceil(0.95 * iterations) - 1],
        "max_us": max(samples_us),
    }


def _case(rng: random.Random, step: int) -> tuple[NavigationIntent, ShieldContext, float]:
    position = (
        rng.uniform(-105.0, 105.0),
        rng.uniform(-105.0, 105.0),
        rng.uniform(0.0, 31.0),
    )
    covariance_trace = rng.uniform(0.0, 2.5)
    covariance = (
        covariance_trace * 0.45,
        covariance_trace * 0.35,
        covariance_trace * 0.20,
    )
    obstacles = tuple(
        SphereObstacle(
            f"O{step}_{index}",
            (
                position[0] + rng.uniform(-8.0, 8.0),
                position[1] + rng.uniform(-8.0, 8.0),
                position[2] + rng.uniform(-4.0, 4.0),
            ),
            rng.uniform(0.1, 2.0),
        )
        for index in range(rng.randrange(4))
    )
    context = ShieldContext(
        position_m=position,
        velocity_mps=(rng.uniform(-2.0, 2.0), rng.uniform(-2.0, 2.0), rng.uniform(-1.0, 1.0)),
        position_covariance_diag_m2=covariance,
        flow_quality=rng.random(),
        estimator_health=rng.choice(tuple(EstimatorHealth)),
        tilt_rad=rng.uniform(0.0, 0.8),
        current_mode=rng.choice(tuple(FlightMode)),
        automaton_state=rng.choice(("NAVIGATE", "RETURN_HOME", "LAND")),
        safe_descent_authorized=bool(rng.getrandbits(1)),
        fallback_reachable=rng.random() > 0.15,
        obstacles=obstacles,
    )
    candidate = NavigationIntent(
        rng.uniform(-5.5, 5.5),
        rng.uniform(-5.5, 5.5),
        rng.uniform(-2.5, 2.5),
        rng.uniform(-3.0, 3.0),
        rng.choice(tuple(FlightMode)),
    )
    return candidate, context, rng.choice((0.02, 0.05, 0.1))


def run_equivalence(
    library_path: str | Path,
    *,
    seeds: tuple[int, ...] = (29,),
    steps_per_seed: int = 1000,
    config: ShieldConfig = ShieldConfig(),
) -> dict[str, object]:
    if (
        type(seeds) is not tuple or not seeds or any(type(seed) is not int or seed < 0 for seed in seeds)
        or type(steps_per_seed) is not int or steps_per_seed < 1
        or type(config) is not ShieldConfig
    ):
        raise ValueError("equivalence seeds/steps/config are invalid")
    embedded = EmbeddedShield(library_path, config)
    decisions: Counter[str] = Counter()
    property_masks: Counter[str] = Counter()
    maximum_action_delta = 0.0
    total = 0
    timestamp_s = 0.0
    start_ns = time.perf_counter_ns()
    for seed in seeds:
        rng = random.Random(seed)
        python = RuntimeShield(config)
        embedded.reset()
        for step in range(steps_per_seed):
            if step and step % 257 == 0:
                python.reset()
                embedded.reset()
            candidate, context, dt_s = _case(rng, step)
            python_result = python.evaluate(
                candidate,
                context,
                dt_s=dt_s,
                timestamp_s=timestamp_s,
                policy_source="equivalence",
            )
            c_result = embedded.step(candidate, context, dt_s=dt_s)
            python_candidate_mask = property_mask(
                violation.property for violation in python_result.candidate_violations
            )
            python_residual_mask = property_mask(
                violation.property for violation in python_result.residual_violations
            )
            deltas = tuple(
                abs(first - second)
                for first, second in zip(
                    (
                        python_result.executed_action.vx_mps,
                        python_result.executed_action.vy_mps,
                        python_result.executed_action.vz_mps,
                        python_result.executed_action.yaw_rate_rps,
                    ),
                    (
                        c_result.executed_action.vx_mps,
                        c_result.executed_action.vy_mps,
                        c_result.executed_action.vz_mps,
                        c_result.executed_action.yaw_rate_rps,
                    ),
                    strict=True,
                )
            )
            maximum_action_delta = max(maximum_action_delta, *deltas)
            mismatch = (
                c_result.decision is not python_result.decision
                or c_result.executed_action.mode_intent is not python_result.executed_action.mode_intent
                or c_result.candidate_property_mask != python_candidate_mask
                or c_result.residual_property_mask != python_residual_mask
                or any(delta > 1e-10 for delta in deltas)
                or abs(embedded.memory.bad_flow_duration_s - python.monitors.memory.bad_flow_duration_s) > 1e-12
                or embedded.memory.critical_estimator_steps != python.monitors.memory.critical_estimator_steps
            )
            if mismatch:
                raise AssertionError({
                    "seed": seed,
                    "step": step,
                    "candidate": candidate.to_dict(),
                    "context": context.belief_dict(),
                    "python_decision": python_result.decision.value,
                    "embedded_decision": c_result.decision.value,
                    "python_action": python_result.executed_action.to_dict(),
                    "embedded_action": c_result.executed_action.to_dict(),
                    "python_candidate_mask": python_candidate_mask,
                    "embedded_candidate_mask": c_result.candidate_property_mask,
                    "python_residual_mask": python_residual_mask,
                    "embedded_residual_mask": c_result.residual_property_mask,
                    "action_deltas": deltas,
                })
            decisions[python_result.decision.value] += 1
            property_masks[str(python_candidate_mask)] += 1
            timestamp_s += dt_s
            total += 1
    elapsed_ns = time.perf_counter_ns() - start_ns
    library = Path(library_path)
    return {
        "trace_count": len(seeds),
        "steps_per_trace": steps_per_seed,
        "total_steps": total,
        "seeds": list(seeds),
        "mismatches": 0,
        "maximum_action_delta": maximum_action_delta,
        "decision_counts": dict(sorted(decisions.items())),
        "candidate_property_mask_counts": dict(sorted(property_masks.items())),
        "elapsed_s": elapsed_ns / 1e9,
        "host_equivalence_harness_mean_us_per_step": elapsed_ns / total / 1000.0,
        "library_bytes": library.stat().st_size,
        "library_sha256": hashlib.sha256(library.read_bytes()).hexdigest(),
        "structure_sizes_bytes": embedded.structure_sizes,
        "persistent_config_and_memory_bytes": (
            embedded.structure_sizes["config"] + embedded.structure_sizes["memory"]
        ),
        "mcu_timing_claimed": False,
        "mcu_flash_claimed": False,
        "mcu_ram_claimed": False,
    }
