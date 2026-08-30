"""Measured controlled-world information-gathering route experiment."""

from __future__ import annotations

from dataclasses import dataclass, field
import math
from pathlib import Path

import torch

from saarthi.estimation import BeliefState
from saarthi.navigation import ClassicalPlanner, LocalizationRegion, NavigationObservation
from saarthi.rl import load_policy_checkpoint, normalize_policy_observation
from saarthi.sensors import GnssState
from saarthi.shield import EstimatorHealth, FlightMode, Geofence, NavigationIntent, RuntimeShield, ShieldConfig, ShieldContext


def validate_information_evidence_selection(
    evidence_tier: str,
    *,
    algorithms: tuple[str, ...],
    seeds: tuple[int, ...],
) -> None:
    """Enforce the paired final-evidence label for the route experiment."""

    if evidence_tier not in {"smoke", "development", "final"}:
        raise ValueError("evidence tier must be smoke, development, or final")
    if evidence_tier != "final":
        return
    if algorithms != ("C", "P", "B", "BS"):
        raise ValueError("final information evidence requires C P B BS")
    if len(seeds) < 30 or len(set(seeds)) != len(seeds):
        raise ValueError("final information evidence requires at least 30 unique paired seeds")


@dataclass(frozen=True, slots=True)
class RouteResult:
    route_choice: str
    path_length_m: float
    path_length_penalty_m: float
    elapsed_s: float
    time_in_high_texture_s: float
    mean_flow_quality: float
    covariance_before_m2: float
    covariance_after_m2: float
    covariance_drop_m2: float
    terminal_error_m: float
    mission_success: bool


@dataclass(frozen=True, slots=True)
class AlgorithmRouteResult:
    algorithm: str
    seed: int
    route: RouteResult
    shield_interventions: int
    shield_intervention_rate: float


@dataclass(slots=True)
class ActiveLocalizationWorld:
    """Two-route kinematic world with a featureless direct corridor.

    The truth position is internal. Navigation receives only its drifting
    estimate, goal, flow quality, and covariance. Covariance follows an
    explicit predict/quality-weighted update rather than a route label.
    """

    seed: int
    dt_s: float = 0.10
    max_steps: int = 120
    speed_mps: float = 0.60
    truth: list[float] = field(init=False)
    estimate: list[float] = field(init=False)
    goal: tuple[float, float] = field(init=False)
    covariance_trace_m2: float = field(init=False)
    step_index: int = field(init=False)
    path_length_m: float = field(init=False)
    quality_sum: float = field(init=False)
    high_texture_steps: int = field(init=False)
    maximum_abs_y_m: float = field(init=False)
    last_velocity_mps: tuple[float, float] = field(init=False)

    def __post_init__(self) -> None:
        if type(self.seed) is not int or self.seed < 0:
            raise ValueError("seed must be non-negative")
        self.truth = [-1.5, 0.0]
        self.estimate = [-1.5, 0.0]
        self.goal = (1.5, 0.0)
        self.covariance_trace_m2 = 0.30
        self.step_index = 0
        self.path_length_m = 0.0
        self.quality_sum = 0.0
        self.high_texture_steps = 0
        self.maximum_abs_y_m = 0.0
        self.last_velocity_mps = (0.0, 0.0)

    @staticmethod
    def flow_quality(position: tuple[float, float] | list[float]) -> float:
        x, y = position
        return 0.05 if -1.05 <= x <= 1.05 and abs(y) <= 0.35 else 0.92

    def step_toward(self, target: tuple[float, float]) -> None:
        dx, dy = target[0] - self.estimate[0], target[1] - self.estimate[1]
        norm = math.hypot(dx, dy)
        if norm <= 1e-12:
            velocity = (0.0, 0.0)
        else:
            scale = self.speed_mps / norm
            velocity = (dx * scale, dy * scale)
        self.step_velocity(velocity)

    def step_velocity(self, velocity_mps: tuple[float, float]) -> None:
        speed = math.hypot(*velocity_mps)
        if speed > self.speed_mps:
            scale = self.speed_mps / speed
            velocity = (velocity_mps[0] * scale, velocity_mps[1] * scale)
        else:
            velocity = velocity_mps
        old = tuple(self.truth)
        self.truth[0] += velocity[0] * self.dt_s
        self.truth[1] += velocity[1] * self.dt_s
        quality = self.flow_quality(self.truth)
        # Explicit scalarized covariance prediction/update. Poor flow leaves
        # process growth dominant; high-quality flow provides a net reduction.
        predicted = self.covariance_trace_m2 + 0.020 * self.dt_s
        self.covariance_trace_m2 = max(0.01, predicted - 0.045 * quality * self.dt_s)
        phase = self.seed * 0.37 + self.step_index * 0.71
        drift = (1.0 - quality) * 0.018
        self.estimate[0] = self.truth[0] + drift * math.sin(phase)
        self.estimate[1] = self.truth[1] + drift * math.cos(1.3 * phase)
        self.path_length_m += math.dist(old, self.truth)
        self.quality_sum += quality
        self.high_texture_steps += int(quality >= 0.70)
        self.maximum_abs_y_m = max(self.maximum_abs_y_m, abs(self.truth[1]))
        self.last_velocity_mps = velocity
        self.step_index += 1

    def observation(self, device: str) -> torch.Tensor:
        quality = self.flow_quality(self.truth)
        phase = self.seed * 0.37 + self.step_index * 0.71
        flow_noise = (1.0 - quality) * 0.03
        std = math.sqrt(self.covariance_trace_m2 / 3.0)
        values = (
            self.estimate[0], self.estimate[1], 0.8,
            self.last_velocity_mps[0], self.last_velocity_mps[1], 0.0,
            self.goal[0] - self.estimate[0], self.goal[1] - self.estimate[1], 0.0,
            self.last_velocity_mps[0] + flow_noise * math.sin(phase),
            self.last_velocity_mps[1] + flow_noise * math.cos(phase),
            0.8, 0.0,
            0.0, 0.0, 0.0,
            0.0, 0.0, -1.0,
            5.0, 5.0, 0.0, 5.0,
            self.last_velocity_mps[0] / self.speed_mps,
            self.last_velocity_mps[1] / self.speed_mps,
            0.0,
            quality, self.step_index / self.max_steps,
            self.covariance_trace_m2, std, std, std,
        )
        return torch.tensor((values,), dtype=torch.float32, device=device)

    @property
    def terminal_error_m(self) -> float:
        return math.dist(self.truth, self.goal)


def run_information_trial(*, seed: int, choose_observability: bool) -> RouteResult:
    """Execute a direct or high-texture route through identical dynamics."""

    world = ActiveLocalizationWorld(seed)
    covariance_before = world.covariance_trace_m2
    observability_waypoint = (0.0, 0.90)
    visited_waypoint = not choose_observability
    for _ in range(world.max_steps):
        if choose_observability and not visited_waypoint:
            target = observability_waypoint
            if math.dist(world.estimate, target) <= 0.12:
                visited_waypoint = True
                target = world.goal
        else:
            target = world.goal
        world.step_toward(target)
        if world.terminal_error_m <= 0.12:
            break
    direct_distance = math.dist((-1.5, 0.0), world.goal)
    route_choice = "HIGH_TEXTURE_DETOUR" if world.maximum_abs_y_m >= 0.60 else "DIRECT_LOW_TEXTURE"
    after = world.covariance_trace_m2
    return RouteResult(
        route_choice=route_choice,
        path_length_m=world.path_length_m,
        path_length_penalty_m=max(0.0, world.path_length_m - direct_distance),
        elapsed_s=world.step_index * world.dt_s,
        time_in_high_texture_s=world.high_texture_steps * world.dt_s,
        mean_flow_quality=world.quality_sum / world.step_index,
        covariance_before_m2=covariance_before,
        covariance_after_m2=after,
        covariance_drop_m2=max(0.0, covariance_before - after),
        terminal_error_m=world.terminal_error_m,
        mission_success=world.terminal_error_m <= 0.12,
    )


def _result(world: ActiveLocalizationWorld, covariance_before: float) -> RouteResult:
    direct_distance = math.dist((-1.5, 0.0), world.goal)
    route_choice = "HIGH_TEXTURE_DETOUR" if world.maximum_abs_y_m >= 0.60 else "DIRECT_LOW_TEXTURE"
    after = world.covariance_trace_m2
    return RouteResult(
        route_choice=route_choice, path_length_m=world.path_length_m,
        path_length_penalty_m=max(0.0, world.path_length_m - direct_distance),
        elapsed_s=world.step_index * world.dt_s,
        time_in_high_texture_s=world.high_texture_steps * world.dt_s,
        mean_flow_quality=world.quality_sum / world.step_index,
        covariance_before_m2=covariance_before, covariance_after_m2=after,
        covariance_drop_m2=max(0.0, covariance_before - after),
        terminal_error_m=world.terminal_error_m,
        mission_success=world.terminal_error_m <= 0.12,
    )


def _belief_for_world(world: ActiveLocalizationWorld) -> BeliefState:
    diagonal = world.covariance_trace_m2 / 3.0
    covariance = tuple(
        tuple(diagonal if row == column and row < 3 else 0.04 if row == column else 0.0 for column in range(6))
        for row in range(6)
    )
    return BeliefState(
        timestamp_s=world.step_index * world.dt_s,
        position_enu_m=(world.estimate[0], world.estimate[1], 0.8),
        velocity_enu_mps=(world.last_velocity_mps[0], world.last_velocity_mps[1], 0.0),
        covariance=covariance, covariance_trace_m2=world.covariance_trace_m2,
        estimator_health=EstimatorHealth.DEGRADED,
    )


def run_information_algorithm_trial(
    *, algorithm: str, seed: int, point_checkpoint: str | Path | None = None,
    belief_checkpoint: str | Path | None = None, device: str = "cpu",
) -> AlgorithmRouteResult:
    """Measure route selection by C/P/B/BS with fixed checkpoint semantics."""

    if algorithm not in {"C", "P", "B", "BS"}:
        raise ValueError("algorithm must be C, P, B, or BS")
    world = ActiveLocalizationWorld(seed)
    covariance_before = world.covariance_trace_m2
    planner = ClassicalPlanner()
    previous: NavigationIntent | None = None
    model = None
    if algorithm != "C":
        checkpoint = point_checkpoint if algorithm == "P" else belief_checkpoint
        if checkpoint is None:
            raise ValueError(f"{algorithm} requires its fixed checkpoint")
        model, payload = load_policy_checkpoint(checkpoint, map_location=device)
        if payload["algorithm"] != ("P" if algorithm == "P" else "B"):
            raise ValueError("checkpoint algorithm mismatch")
        model.eval()
    shield = RuntimeShield(
        ShieldConfig(geofence=Geofence(-2.0, 2.0, -1.5, 1.5), max_altitude_m=2.0)
    ) if algorithm == "BS" else None
    high_texture_region = LocalizationRegion("high_texture_route", (0.0, 0.90, 0.8), 1.0, 1.0)
    for _ in range(world.max_steps):
        observation = world.observation(device)
        if algorithm == "C":
            quality = float(observation[0, 26])
            nav_observation = NavigationObservation(
                timestamp_s=world.step_index * world.dt_s,
                gnss_state=GnssState.DENIED,
                flow_valid=quality > 0.0, flow_quality=quality,
                range_valid=True, range_m=0.8,
                localization_regions=(high_texture_region,),
            )
            decision = planner.plan(_belief_for_world(world), nav_observation, (world.goal[0], world.goal[1], 0.8), previous)
            previous = decision.intent
            velocity = (decision.intent.vx_mps, decision.intent.vy_mps)
        else:
            mode = "point" if algorithm == "P" else "belief"
            policy_input = observation[:, :28] if mode == "point" else observation
            with torch.no_grad():
                action = model.deterministic(normalize_policy_observation(policy_input, mode, model_input_size=32))
            velocity = (float(action[0, 0]) * world.speed_mps, float(action[0, 1]) * world.speed_mps)
            if shield is not None:
                candidate = NavigationIntent(velocity[0], velocity[1], float(action[0, 2]) * world.speed_mps, 0.0, FlightMode.AUTO)
                context = ShieldContext(
                    position_m=(world.estimate[0], world.estimate[1], 0.8),
                    velocity_mps=(world.last_velocity_mps[0], world.last_velocity_mps[1], 0.0),
                    position_covariance_diag_m2=(world.covariance_trace_m2 / 3.0,) * 3,
                    flow_quality=float(observation[0, 26]), estimator_health=EstimatorHealth.DEGRADED,
                    tilt_rad=0.0, current_mode=FlightMode.AUTO, automaton_state="NAVIGATE",
                    safe_descent_authorized=False, fallback_reachable=True,
                )
                shielded = shield.evaluate(candidate, context, dt_s=world.dt_s, timestamp_s=world.step_index * world.dt_s, policy_source="belief_policy_B")
                velocity = (shielded.executed_action.vx_mps, shielded.executed_action.vy_mps)
        world.step_velocity(velocity)
        if world.terminal_error_m <= 0.12:
            break
    summary = shield.metrics.summary() if shield is not None else None
    return AlgorithmRouteResult(
        algorithm=algorithm, seed=seed, route=_result(world, covariance_before),
        shield_interventions=int(summary["interventions"]) if summary else 0,
        shield_intervention_rate=float(summary["intervention_rate"]) if summary else 0.0,
    )
