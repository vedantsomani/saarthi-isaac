"""Immutable public values for the deterministic PRAHARI belief estimator.

The estimator deliberately has no simulator-truth argument.  Its navigation
state is ``[east, north, up, v_east, v_north, v_up]`` in SI units.
"""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Iterable

from saarthi.shield import EstimatorHealth


Vector3 = tuple[float, float, float]
Matrix6 = tuple[tuple[float, float, float, float, float, float], ...]


def finite(value: float, field: str) -> float:
    if type(value) not in (int, float) or type(value) is bool:
        raise ValueError(f"{field} must be numeric")
    result = float(value)
    if not math.isfinite(result):
        raise ValueError(f"{field} must be finite")
    return result


def vector3(values: Iterable[float], field: str) -> Vector3:
    result = tuple(finite(value, field) for value in values)
    if len(result) != 3:
        raise ValueError(f"{field} must contain exactly three components")
    return result  # type: ignore[return-value]


def matrix6(values: Iterable[Iterable[float]], field: str) -> Matrix6:
    rows = tuple(tuple(finite(value, field) for value in row) for row in values)
    if len(rows) != 6 or any(len(row) != 6 for row in rows):
        raise ValueError(f"{field} must be a 6 by 6 matrix")
    if any(rows[i][j] != rows[j][i] for i in range(6) for j in range(6)):
        raise ValueError(f"{field} must be symmetric")
    if any(rows[index][index] < 0.0 for index in range(6)):
        raise ValueError(f"{field} diagonal must be non-negative")
    # A tiny dependency-free Cholesky check rejects impossible covariance
    # matrices while retaining semidefinite diagonal/zero-noise cases.
    lower = [[0.0] * 6 for _ in range(6)]
    scale = max(1.0, max(abs(value) for row in rows for value in row))
    tolerance = 1e-12 * scale
    for row in range(6):
        for column in range(row + 1):
            residual = rows[row][column] - sum(
                lower[row][inner] * lower[column][inner]
                for inner in range(column)
            )
            if row == column:
                if residual < -tolerance:
                    raise ValueError(f"{field} must be positive semidefinite")
                lower[row][column] = math.sqrt(max(0.0, residual))
            elif lower[column][column] > tolerance:
                lower[row][column] = residual / lower[column][column]
            elif abs(residual) > tolerance:
                raise ValueError(f"{field} must be positive semidefinite")
    return rows  # type: ignore[return-value]


@dataclass(frozen=True, slots=True)
class BeliefState:
    """Finite ENU belief, covariance, and shield-compatible health state."""

    timestamp_s: float
    position_enu_m: Vector3
    velocity_enu_mps: Vector3
    covariance: Matrix6
    covariance_trace_m2: float
    estimator_health: EstimatorHealth

    def __post_init__(self) -> None:
        object.__setattr__(self, "timestamp_s", finite(self.timestamp_s, "timestamp_s"))
        if self.timestamp_s < 0.0:
            raise ValueError("timestamp_s must be non-negative")
        object.__setattr__(self, "position_enu_m", vector3(self.position_enu_m, "position_enu_m"))
        object.__setattr__(self, "velocity_enu_mps", vector3(self.velocity_enu_mps, "velocity_enu_mps"))
        covariance = matrix6(self.covariance, "covariance")
        object.__setattr__(self, "covariance", covariance)
        trace = finite(self.covariance_trace_m2, "covariance_trace_m2")
        expected = sum(covariance[index][index] for index in range(3))
        if abs(trace - expected) > 1e-8 * max(1.0, abs(expected)):
            raise ValueError("covariance_trace_m2 must equal the position covariance trace")
        object.__setattr__(self, "covariance_trace_m2", trace)
        if type(self.estimator_health) is not EstimatorHealth:
            raise ValueError("estimator_health must be EstimatorHealth")

    @property
    def position_covariance_diag_m2(self) -> Vector3:
        return (self.covariance[0][0], self.covariance[1][1], self.covariance[2][2])

    @property
    def state_vector(self) -> tuple[float, float, float, float, float, float]:
        return self.position_enu_m + self.velocity_enu_mps


@dataclass(frozen=True, slots=True)
class InnovationRecord:
    """One scalar update decision, suitable for deterministic CSV export."""

    timestamp_s: float
    sensor: str
    component: str
    innovation: float | None
    innovation_variance: float | None
    normalized_innovation_squared: float | None
    accepted: bool
    reason: str

    def __post_init__(self) -> None:
        object.__setattr__(self, "timestamp_s", finite(self.timestamp_s, "timestamp_s"))
        for field in ("sensor", "component", "reason"):
            value = getattr(self, field)
            if type(value) is not str or not value.strip() or value != value.strip():
                raise ValueError(f"{field} must be a non-empty stripped string")
        if self.timestamp_s < 0.0:
            raise ValueError("innovation record fields are invalid")
        for field in ("innovation", "innovation_variance", "normalized_innovation_squared"):
            value = getattr(self, field)
            if value is not None:
                object.__setattr__(self, field, finite(value, field))
        if self.innovation_variance is not None and self.innovation_variance <= 0.0:
            raise ValueError("innovation_variance must be positive")
        if (
            self.normalized_innovation_squared is not None
            and self.normalized_innovation_squared < 0.0
        ):
            raise ValueError("normalized_innovation_squared must be non-negative")
        if type(self.accepted) is not bool:
            raise ValueError("accepted must be boolean")
        numeric_values = (
            self.innovation,
            self.innovation_variance,
            self.normalized_innovation_squared,
        )
        if self.accepted and any(value is None for value in numeric_values):
            raise ValueError("accepted innovations require all numeric values")
        if not self.accepted and any(value is None for value in numeric_values) and not all(
            value is None for value in numeric_values
        ):
            raise ValueError("rejected innovations require either all or no numeric values")

    def csv_row(self) -> dict[str, float | str | bool | None]:
        return {
            "timestamp_s": self.timestamp_s,
            "sensor": self.sensor,
            "component": self.component,
            "innovation": self.innovation,
            "innovation_variance": self.innovation_variance,
            "normalized_innovation_squared": self.normalized_innovation_squared,
            "accepted": self.accepted,
            "reason": self.reason,
        }


@dataclass(frozen=True, slots=True)
class EstimatorMetrics:
    """Filter-only accounting; truth-based scores live in evaluator helpers."""

    prediction_count: int = 0
    accepted_count: int = 0
    rejected_count: int = 0
    dropout_count: int = 0
    out_of_sequence_count: int = 0
    covariance_trace_history_m2: tuple[tuple[float, float], ...] = ()
    innovations: tuple[InnovationRecord, ...] = ()

    def __post_init__(self) -> None:
        for field in (
            "prediction_count",
            "accepted_count",
            "rejected_count",
            "dropout_count",
            "out_of_sequence_count",
        ):
            value = getattr(self, field)
            if type(value) is not int or value < 0:
                raise ValueError(f"{field} must be a non-negative integer")
        try:
            history = tuple(
                (finite(timestamp_s, "trace timestamp"), finite(trace_m2, "trace"))
                for timestamp_s, trace_m2 in self.covariance_trace_history_m2
            )
        except (TypeError, ValueError) as exc:
            raise ValueError(
                "covariance trace history must contain timestamp/trace pairs"
            ) from exc
        object.__setattr__(self, "covariance_trace_history_m2", history)
        previous_timestamp_s = -math.inf
        for timestamp_s, trace_m2 in history:
            if timestamp_s < 0.0 or trace_m2 < 0.0:
                raise ValueError("covariance trace history must be non-negative and finite")
            if timestamp_s < previous_timestamp_s:
                raise ValueError("covariance trace history must be monotonic")
            previous_timestamp_s = timestamp_s
        innovations = tuple(self.innovations)
        if any(type(record) is not InnovationRecord for record in innovations):
            raise ValueError("innovations must contain InnovationRecord values")
        object.__setattr__(self, "innovations", innovations)

    def summary(self) -> dict[str, int | float]:
        return {
            "prediction_count": self.prediction_count,
            "accepted_count": self.accepted_count,
            "rejected_count": self.rejected_count,
            "dropout_count": self.dropout_count,
            "out_of_sequence_count": self.out_of_sequence_count,
            "latest_covariance_trace_m2": self.covariance_trace_history_m2[-1][1]
            if self.covariance_trace_history_m2
            else 0.0,
        }


@dataclass(frozen=True, slots=True)
class EvaluationSample:
    """Evaluator-only state/reference pair; never accepted by the filter API."""

    belief: BeliefState
    reference_position_enu_m: Vector3
    reference_velocity_enu_mps: Vector3

    def __post_init__(self) -> None:
        if type(self.belief) is not BeliefState:
            raise ValueError("belief must be BeliefState")
        object.__setattr__(
            self,
            "reference_position_enu_m",
            vector3(self.reference_position_enu_m, "reference_position_enu_m"),
        )
        object.__setattr__(
            self,
            "reference_velocity_enu_mps",
            vector3(self.reference_velocity_enu_mps, "reference_velocity_enu_mps"),
        )
