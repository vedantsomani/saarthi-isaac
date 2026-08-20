"""Deterministic uncertainty-aware local navigation baseline."""

from __future__ import annotations

import math

from saarthi.estimation import BeliefState
from saarthi.sensors import GnssState
from saarthi.shield import EstimatorHealth, FlightMode, NavigationIntent, SphereObstacle

from .config import ClassicalPlannerConfig
from .models import (
    CandidateCost,
    CandidateEvaluation,
    ClassicalDecision,
    LocalizationRegion,
    NavigationObservation,
    Vector3,
    finite,
    vector3,
)


def _checked(value: float, field: str) -> float:
    if not math.isfinite(value):
        raise ValueError(f"{field} is not representable")
    return value


def _checked_sum(values: tuple[float, ...], field: str) -> float:
    try:
        value = math.fsum(values)
    except (OverflowError, ValueError) as exc:
        raise ValueError(f"{field} is not representable") from exc
    return _checked(value, field)


def _difference(left: Vector3, right: Vector3, field: str) -> Vector3:
    return tuple(
        _checked(left[index] - right[index], field) for index in range(3)
    )  # type: ignore[return-value]


def _norm(vector: Vector3) -> float:
    return math.hypot(vector[0], vector[1], vector[2])


def _distance(left: Vector3, right: Vector3, field: str) -> float:
    return _norm(_difference(left, right, field))


def _point_segment_distance(
    point: Vector3,
    start: Vector3,
    end: Vector3,
) -> float:
    """Overflow-aware Euclidean distance from point to a closed segment."""

    segment = _difference(end, start, "candidate segment")
    length = _norm(segment)
    relative = _difference(point, start, "obstacle/region relative position")
    if length == 0.0:
        return _norm(relative)
    direction = tuple(component / length for component in segment)
    # Scaling relative before the dot product avoids overflow for large but
    # finite coordinates, while math.hypot provides the scale robustly.
    relative_norm = _norm(relative)
    if relative_norm == 0.0:
        return 0.0
    scaled_projection = math.fsum(
        (relative[index] / relative_norm) * direction[index]
        for index in range(3)
    )
    if scaled_projection <= 0.0:
        return relative_norm
    if scaled_projection * relative_norm >= length:
        return _distance(point, end, "point/end distance")
    projection = scaled_projection * relative_norm
    residual = tuple(
        relative[index] - projection * direction[index] for index in range(3)
    )
    return _norm(residual)  # type: ignore[arg-type]


class ClassicalPlanner:
    """Stateless bounded local planner over belief and measurement products.

    The planner never consumes simulator truth. Replaying identical explicit
    inputs produces an equal decision; previous command is likewise explicit.
    """

    def __init__(self, config: ClassicalPlannerConfig = ClassicalPlannerConfig()) -> None:
        if type(config) is not ClassicalPlannerConfig:
            raise ValueError("config must be ClassicalPlannerConfig")
        self.config = config

    def plan(
        self,
        belief: BeliefState,
        observation: NavigationObservation,
        target_enu_m: Vector3,
        previous_intent: NavigationIntent | None = None,
    ) -> ClassicalDecision:
        if type(belief) is not BeliefState:
            raise ValueError("belief must be BeliefState")
        if type(observation) is not NavigationObservation:
            raise ValueError("observation must be NavigationObservation")
        target = vector3(target_enu_m, "target_enu_m")
        if previous_intent is not None and type(previous_intent) is not NavigationIntent:
            raise ValueError("previous_intent must be NavigationIntent or None")
        if len(observation.obstacles) > self.config.max_obstacles:
            raise ValueError("observation exceeds configured obstacle bound")
        if len(observation.localization_regions) > self.config.max_localization_regions:
            raise ValueError("observation exceeds configured localization-region bound")

        delta_s = _checked(belief.timestamp_s - observation.timestamp_s, "observation age")
        if delta_s < 0.0:
            raise ValueError("observation timestamp cannot be later than the belief")
        zero = NavigationIntent(0.0, 0.0, 0.0, 0.0, FlightMode.HOLD)
        if belief.estimator_health is EstimatorHealth.CRITICAL:
            return self._fallback(belief.timestamp_s, FlightMode.FAILSAFE, "CRITICAL_ESTIMATOR")
        if belief.covariance_trace_m2 >= self.config.failsafe_covariance_trace_m2:
            return self._fallback(belief.timestamp_s, FlightMode.FAILSAFE, "FAILSAFE_UNCERTAINTY")
        if belief.estimator_health is EstimatorHealth.POOR:
            return self._fallback(belief.timestamp_s, FlightMode.HOLD, "POOR_ESTIMATOR")
        if belief.covariance_trace_m2 >= self.config.hold_covariance_trace_m2:
            return self._fallback(belief.timestamp_s, FlightMode.HOLD, "HOLD_UNCERTAINTY")
        if delta_s > self.config.observation_max_age_s:
            return self._fallback(belief.timestamp_s, FlightMode.HOLD, "STALE_OBSERVATION")

        to_target = _difference(target, belief.position_enu_m, "target displacement")
        if _norm(to_target) <= self.config.waypoint_tolerance_m:
            return ClassicalDecision(
                timestamp_s=belief.timestamp_s,
                intent=zero,
                reason="TARGET_REACHED",
                uncertainty_speed_scale=0.0,
                selected_candidate_index=None,
                candidates=(),
            )

        if observation.gnss_state in (GnssState.DENIED, GnssState.RECOVERING):
            supported = (
                observation.flow_valid
                and observation.flow_quality >= self.config.flow_min_quality
                and observation.range_valid
                and observation.range_m is not None
                and self.config.range_min_m <= observation.range_m <= self.config.range_max_m
                and belief.covariance_trace_m2 <= self.config.denied_covariance_limit_m2
            )
            if not supported:
                return self._fallback(
                    belief.timestamp_s,
                    FlightMode.HOLD,
                    "DENIED_WITHOUT_LOCAL_SUPPORT",
                )

        speed_scale = self._uncertainty_speed_scale(belief.covariance_trace_m2)
        if belief.estimator_health is EstimatorHealth.DEGRADED:
            speed_scale *= self.config.degraded_health_speed_scale
        if observation.gnss_state is GnssState.DEGRADED:
            speed_scale *= self.config.degraded_gnss_speed_scale
        elif observation.gnss_state in (GnssState.DENIED, GnssState.RECOVERING):
            # Better measured flow quality permits more of the conservative
            # denial speed, so optical flow affects behavior as well as cost.
            support_scale = self.config.denied_speed_scale * (
                0.5 + 0.5 * observation.flow_quality
            )
            speed_scale *= support_scale
        speed_scale = max(0.0, min(1.0, speed_scale))

        candidates = self._evaluate_candidates(
            belief,
            observation,
            target,
            speed_scale,
            previous_intent,
        )
        viable = tuple(candidate for candidate in candidates if not candidate.blocked)
        if not viable:
            return ClassicalDecision(
                timestamp_s=belief.timestamp_s,
                intent=zero,
                reason="NO_COLLISION_FREE_CANDIDATE",
                uncertainty_speed_scale=speed_scale,
                selected_candidate_index=None,
                candidates=candidates,
            )
        selected = min(viable, key=lambda item: (item.cost.total, item.index))
        velocity = selected.velocity_enu_mps
        return ClassicalDecision(
            timestamp_s=belief.timestamp_s,
            intent=NavigationIntent(*velocity, 0.0, FlightMode.AUTO),
            reason="LOCAL_PLAN",
            uncertainty_speed_scale=speed_scale,
            selected_candidate_index=selected.index,
            candidates=candidates,
        )

    def _fallback(
        self,
        timestamp_s: float,
        mode: FlightMode,
        reason: str,
    ) -> ClassicalDecision:
        return ClassicalDecision(
            timestamp_s=timestamp_s,
            intent=NavigationIntent(0.0, 0.0, 0.0, 0.0, mode),
            reason=reason,
            uncertainty_speed_scale=0.0,
            selected_candidate_index=None,
            candidates=(),
        )

    def _uncertainty_speed_scale(self, trace_m2: float) -> float:
        if trace_m2 <= self.config.nominal_covariance_trace_m2:
            return 1.0
        minimum_scale = (
            self.config.minimum_motion_speed_mps
            / self.config.max_horizontal_speed_mps
        )
        fraction = (
            trace_m2 - self.config.nominal_covariance_trace_m2
        ) / (
            self.config.hold_covariance_trace_m2
            - self.config.nominal_covariance_trace_m2
        )
        return 1.0 - (1.0 - minimum_scale) * max(0.0, min(1.0, fraction))

    def _evaluate_candidates(
        self,
        belief: BeliefState,
        observation: NavigationObservation,
        target: Vector3,
        uncertainty_speed_scale: float,
        previous_intent: NavigationIntent | None,
    ) -> tuple[CandidateEvaluation, ...]:
        displacement = _difference(target, belief.position_enu_m, "target displacement")
        horizontal_distance = math.hypot(displacement[0], displacement[1])
        direct_heading = math.atan2(displacement[1], displacement[0]) if horizontal_distance else 0.0
        previous_velocity: Vector3 = (
            (0.0, 0.0, 0.0)
            if previous_intent is None
            else (previous_intent.vx_mps, previous_intent.vy_mps, previous_intent.vz_mps)
        )
        evaluations: list[CandidateEvaluation] = []
        index = 0
        for heading_offset in self.config.candidate_heading_offsets_rad:
            for candidate_scale in self.config.candidate_speed_scales:
                speed = (
                    max(
                        self.config.minimum_motion_speed_mps,
                        self.config.max_horizontal_speed_mps
                        * uncertainty_speed_scale
                        * candidate_scale,
                    )
                )
                horizontal_travel = min(horizontal_distance, speed * self.config.planning_horizon_s)
                heading = direct_heading + heading_offset
                dx = horizontal_travel * math.cos(heading)
                dy = horizontal_travel * math.sin(heading)
                max_vertical_travel = (
                    self.config.max_vertical_speed_mps
                    * self.config.planning_horizon_s
                    * uncertainty_speed_scale
                    * candidate_scale
                )
                dz = max(-max_vertical_travel, min(max_vertical_travel, displacement[2]))
                endpoint = tuple(
                    _checked(
                        belief.position_enu_m[axis] + component,
                        "candidate endpoint",
                    )
                    for axis, component in enumerate((dx, dy, dz))
                )
                velocity = tuple(
                    component / self.config.planning_horizon_s
                    for component in (dx, dy, dz)
                )
                evaluation = self._evaluate_candidate(
                    index=index,
                    heading_offset=heading_offset,
                    speed_scale=candidate_scale,
                    start=belief.position_enu_m,
                    endpoint=endpoint,  # type: ignore[arg-type]
                    velocity=velocity,  # type: ignore[arg-type]
                    target=target,
                    trace_m2=belief.covariance_trace_m2,
                    observation=observation,
                    previous_velocity=previous_velocity,
                )
                evaluations.append(evaluation)
                index += 1
        return tuple(evaluations)

    def _evaluate_candidate(
        self,
        *,
        index: int,
        heading_offset: float,
        speed_scale: float,
        start: Vector3,
        endpoint: Vector3,
        velocity: Vector3,
        target: Vector3,
        trace_m2: float,
        observation: NavigationObservation,
        previous_velocity: Vector3,
    ) -> CandidateEvaluation:
        # Finite-horizon cost-to-go: remaining straight-line route length after
        # executing the candidate. This is the path-length term in J and makes
        # progress valuable instead of making every collinear speed tie.
        path_length = _distance(endpoint, target, "remaining path length")
        minimum_clearance, collision_risk, blocked = self._obstacle_terms(
            start,
            endpoint,
            observation.obstacles,
        )
        observability_gain = self._observability_gain(
            start,
            endpoint,
            observation.localization_regions,
        )
        growth = self.config.uncertainty_growth_m2_per_s * self.config.planning_horizon_s * (
            1.0 + 0.5 * speed_scale
        )
        flow_reduction = (
            self.config.flow_uncertainty_reduction_m2_per_s
            * self.config.planning_horizon_s
            * observation.flow_quality
            if observation.flow_valid
            else 0.0
        )
        range_reduction = (
            self.config.range_uncertainty_reduction_m2_per_s
            * self.config.planning_horizon_s
            if (
                observation.range_valid
                and observation.range_m is not None
                and self.config.range_min_m
                <= observation.range_m
                <= self.config.range_max_m
            )
            else 0.0
        )
        signed_predicted_uncertainty = _checked_sum(
            (
                trace_m2,
                growth,
                -flow_reduction,
                -range_reduction,
                -self.config.active_localization_reduction_m2 * observability_gain,
            ),
            "predicted uncertainty",
        )
        predicted_uncertainty = max(
            self.config.minimum_predicted_uncertainty_m2,
            signed_predicted_uncertainty,
        )
        delta_velocity = _difference(velocity, previous_velocity, "control delta")
        delta_speed = _norm(delta_velocity)
        control_effort = _checked(delta_speed * delta_speed, "control effort")
        weighted_path = _checked(self.config.weight_path * path_length, "weighted path")
        weighted_uncertainty = _checked(
            self.config.weight_uncertainty * predicted_uncertainty,
            "weighted uncertainty",
        )
        weighted_obstacle = _checked(
            self.config.weight_obstacle * collision_risk,
            "weighted obstacle risk",
        )
        weighted_control = _checked(
            self.config.weight_control * control_effort,
            "weighted control effort",
        )
        total = _checked_sum(
            (weighted_path, weighted_uncertainty, weighted_obstacle, weighted_control),
            "candidate total cost",
        )
        cost = CandidateCost(
            path_length_m=path_length,
            predicted_uncertainty_m2=predicted_uncertainty,
            collision_risk=collision_risk,
            control_effort_m2ps2=control_effort,
            weighted_path=weighted_path,
            weighted_uncertainty=weighted_uncertainty,
            weighted_obstacle=weighted_obstacle,
            weighted_control=weighted_control,
            total=total,
        )
        return CandidateEvaluation(
            index=index,
            heading_offset_rad=heading_offset,
            speed_scale=speed_scale,
            velocity_enu_mps=velocity,
            endpoint_enu_m=endpoint,
            minimum_clearance_m=minimum_clearance,
            local_observability_gain=observability_gain,
            blocked=blocked,
            cost=cost,
        )

    def _obstacle_terms(
        self,
        start: Vector3,
        endpoint: Vector3,
        obstacles: tuple[SphereObstacle, ...],
    ) -> tuple[float | None, float, bool]:
        if not obstacles:
            return None, 0.0, False
        minimum_clearance = math.inf
        collision_risk = 0.0
        blocked = False
        for obstacle in obstacles:
            inflated_radius = _checked(
                obstacle.radius_m
                + self.config.vehicle_radius_m
                + self.config.collision_margin_m,
                "inflated obstacle radius",
            )
            clearance = _checked(
                _point_segment_distance(obstacle.center_m, start, endpoint) - inflated_radius,
                "obstacle clearance",
            )
            minimum_clearance = min(minimum_clearance, clearance)
            if clearance <= 0.0:
                blocked = True
                risk = min(
                    self.config.maximum_collision_risk,
                    1.0 + (-clearance / self.config.obstacle_influence_m),
                )
            elif clearance < self.config.obstacle_influence_m:
                risk = 1.0 - clearance / self.config.obstacle_influence_m
            else:
                risk = 0.0
            collision_risk = min(
                self.config.maximum_collision_risk,
                _checked(collision_risk + risk, "collision risk"),
            )
        return minimum_clearance, collision_risk, blocked

    @staticmethod
    def _observability_gain(
        start: Vector3,
        endpoint: Vector3,
        regions: tuple[LocalizationRegion, ...],
    ) -> float:
        gain = 0.0
        for region in regions:
            distance = _point_segment_distance(region.center_enu_m, start, endpoint)
            if distance < region.radius_m:
                gain = max(gain, region.quality_gain * (1.0 - distance / region.radius_m))
        return max(0.0, min(1.0, gain))
