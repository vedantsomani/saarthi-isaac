"""Finite, deterministic six-state translational EKF-style belief estimator.

This module intentionally only consumes typed sensor messages and an estimated
world-from-body attitude.  It neither imports nor accepts simulator truth.
"""

from __future__ import annotations

import heapq
import math
import sys
from typing import Iterable

from saarthi.sensors import (
    DeliveredSample,
    GnssSample,
    GnssState,
    ImuSample,
    OpticalFlowSample,
    RangeSample,
)
from saarthi.shield import EstimatorHealth

from .config import EstimatorConfig, _derived_variance
from .models import (
    BeliefState,
    EstimatorMetrics,
    InnovationRecord,
    Vector3,
    finite,
    matrix6,
    vector3,
)


Quaternion = tuple[float, float, float, float]


def _quaternion(value: Iterable[float]) -> Quaternion:
    result = tuple(finite(component, "orientation_enu_from_body") for component in value)
    if len(result) != 4:
        raise ValueError("orientation_enu_from_body must contain four components")
    norm = math.hypot(*result)
    if norm == 0.0:
        raise ValueError("orientation_enu_from_body must be non-zero")
    return tuple(component / norm for component in result)  # type: ignore[return-value]


def rotate_body_to_enu(vector_body: Iterable[float], orientation_enu_from_body: Iterable[float]) -> Vector3:
    """Rotate a body forward/left/up vector through a normalized ENU quaternion."""

    vx, vy, vz = vector3(vector_body, "vector_body")
    rotation = _rotation_body_to_enu(orientation_enu_from_body)
    rotated = tuple(
        rotation[row][0] * vx
        + rotation[row][1] * vy
        + rotation[row][2] * vz
        for row in range(3)
    )
    return vector3(rotated, "rotated_vector_enu")


def _rotation_body_to_enu(
    orientation_enu_from_body: Iterable[float],
) -> tuple[Vector3, Vector3, Vector3]:
    """Return the row-major rotation matrix for a world-from-body quaternion."""

    w, x, y, z = _quaternion(orientation_enu_from_body)
    return (
        (1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)),
        (2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)),
        (2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)),
    )


def _zeros() -> list[list[float]]:
    return [[0.0] * 6 for _ in range(6)]


def _symmetrize(matrix: list[list[float]]) -> list[list[float]]:
    for row in range(6):
        for column in range(row + 1, 6):
            value = 0.5 * (matrix[row][column] + matrix[column][row])
            matrix[row][column] = value
            matrix[column][row] = value
        if matrix[row][row] < 0.0 and matrix[row][row] > -1e-10:
            matrix[row][row] = 0.0
        if not math.isfinite(matrix[row][row]) or matrix[row][row] < 0.0:
            raise ArithmeticError("estimator covariance became non-finite or negative")
    if any(not math.isfinite(value) for row in matrix for value in row):
        raise ArithmeticError("estimator covariance became non-finite")
    return matrix


def _validated_runtime_covariance(matrix: list[list[float]]) -> list[list[float]]:
    try:
        validated = matrix6(_symmetrize(matrix), "estimator covariance")
    except ValueError as exc:
        raise ArithmeticError("estimator covariance lost positive semidefiniteness") from exc
    if not math.isfinite(sum(validated[index][index] for index in range(3))):
        raise ArithmeticError("estimator position covariance trace became non-finite")
    return [list(row) for row in validated]


def _sensor_name(sample: object) -> str:
    if type(sample) is ImuSample:
        return "imu"
    if type(sample) is GnssSample:
        return "gnss"
    if type(sample) is OpticalFlowSample:
        return "optical_flow"
    if type(sample) is RangeSample:
        return "range"
    raise TypeError("sample must be a supported sensor sample")


def _priority(sample: object) -> int:
    # At identical acquisition time apply the force hold before observations.
    return {"imu": 0, "gnss": 1, "optical_flow": 2, "range": 3}[_sensor_name(sample)]


class BeliefEstimator:
    """A fixed-lag acquisition-time reordered, six-state translational filter.

    ``ingest`` accepts delivery-ordered :class:`DeliveredSample` values.  It
    releases only samples strictly before ``delivery_time - reorder_lag_s``;
    samples released in acquisition-time order are safe to apply.  A delayed
    sample older than an already processed state is deterministically rejected.
    Call ``flush`` only at end-of-stream, when no later sample can arrive.
    """

    def __init__(self, config: EstimatorConfig = EstimatorConfig()) -> None:
        if type(config) is not EstimatorConfig:
            raise TypeError("config must be EstimatorConfig")
        self.config = config
        self.reset()

    def reset(self) -> None:
        """Restore the exact configured state, counters, force hold, and buffer."""

        self._x = list(self.config.initial_position_enu_m + self.config.initial_velocity_enu_mps)
        self._p = [list(row) for row in self.config.initial_covariance]
        self._timestamp_s = self.config.initial_timestamp_s
        self._force_body: Vector3 = (0.0, 0.0, self.config.gravity_mps2)
        self._orientation: Quaternion = (1.0, 0.0, 0.0, 0.0)
        self._buffer: list[
            tuple[float, int, int, int, DeliveredSample, Quaternion | None]
        ] = []
        self._ingest_order = 0
        self._last_delivery_s = -math.inf
        self._prediction_count = 0
        self._accepted_count = 0
        self._rejected_count = 0
        self._dropout_count = 0
        self._out_of_sequence_count = 0
        self._covariance_trace_history_m2 = [
            (self._timestamp_s, self._position_trace())
        ]
        self._innovations: list[InnovationRecord] = []

    @property
    def belief(self) -> BeliefState:
        return self._belief()

    @property
    def state(self) -> BeliefState:
        """Alias for ``belief`` used by logging and evaluator code."""

        return self._belief()

    @property
    def metrics(self) -> EstimatorMetrics:
        """Return an immutable snapshot without quadratic per-step tuple copying."""

        return EstimatorMetrics(
            prediction_count=self._prediction_count,
            accepted_count=self._accepted_count,
            rejected_count=self._rejected_count,
            dropout_count=self._dropout_count,
            out_of_sequence_count=self._out_of_sequence_count,
            covariance_trace_history_m2=tuple(self._covariance_trace_history_m2),
            innovations=tuple(self._innovations),
        )

    @property
    def pending_count(self) -> int:
        return len(self._buffer)

    def predict(
        self,
        timestamp_s: float,
        specific_force_body_mps2: Iterable[float],
        orientation_enu_from_body: Iterable[float],
    ) -> BeliefState:
        """Advance directly using a supplied non-truth attitude and IMU force."""

        if self._buffer:
            raise RuntimeError("cannot predict directly while delivered samples are buffered")
        timestamp_s = self._timestamp(timestamp_s)
        force = vector3(specific_force_body_mps2, "specific_force_body_mps2")
        orientation = _quaternion(orientation_enu_from_body)
        self._propagate(timestamp_s, force, orientation)
        self._force_body, self._orientation = force, orientation
        return self._belief()

    def ingest(
        self,
        delivered: DeliveredSample,
        *,
        orientation_enu_from_body: Iterable[float] | None = None,
    ) -> BeliefState:
        """Add one delivery-order message to the bounded fixed-lag reorder queue."""

        if type(delivered) is not DeliveredSample:
            raise TypeError("delivered must be DeliveredSample")
        attitude = None if orientation_enu_from_body is None else _quaternion(orientation_enu_from_body)
        sample = delivered.sample
        if (
            (type(sample) is ImuSample or type(sample) is OpticalFlowSample)
            and sample.valid
            and attitude is None
        ):
            raise ValueError(
                "valid IMU and optical-flow samples require orientation_enu_from_body"
            )
        if delivered.delivery_time_s < self._last_delivery_s:
            raise ValueError("delivered samples must be in nondecreasing delivery order")
        self._last_delivery_s = delivered.delivery_time_s
        if delivered.delivery_time_s > sample.timestamp_s + self.config.reorder_lag_s:
            self._record_out_of_sequence(
                sample.timestamp_s, _sensor_name(sample), "latency_exceeded"
            )
            self._release(delivered.delivery_time_s)
            return self._belief()
        if sample.timestamp_s < self._timestamp_s:
            self._record_out_of_sequence(sample.timestamp_s, _sensor_name(sample), "late_arrival")
            self._release(delivered.delivery_time_s)
            return self._belief()
        heapq.heappush(
            self._buffer,
            (
                sample.timestamp_s,
                _priority(sample),
                delivered.sequence,
                self._ingest_order,
                delivered,
                attitude,
            ),
        )
        self._ingest_order += 1
        self._release(delivered.delivery_time_s)
        return self._belief()

    def ingest_many(
        self,
        messages: Iterable[tuple[DeliveredSample, Iterable[float] | None]],
        *,
        flush: bool = False,
    ) -> BeliefState:
        for delivered, attitude in messages:
            self.ingest(delivered, orientation_enu_from_body=attitude)
        return self.flush() if flush else self._belief()

    def advance_delivery_time(self, delivery_time_s: float) -> BeliefState:
        """Advance the watermark when no sensor arrives at a delivery clock tick."""

        delivery_time_s = self._timestamp(delivery_time_s)
        if delivery_time_s < self._last_delivery_s:
            raise ValueError("delivery time must be monotonic")
        self._last_delivery_s = delivery_time_s
        self._release(delivery_time_s)
        return self._belief()

    def flush(self) -> BeliefState:
        """End-of-stream release of all buffered samples in acquisition-time order."""

        self._release(math.inf)
        return self._belief()

    def replay(self, messages: Iterable[tuple[DeliveredSample, Iterable[float] | None]]) -> BeliefState:
        """Exact deterministic replay from the configured initial condition."""

        self.reset()
        return self.ingest_many(messages, flush=True)

    def _release(self, delivery_time_s: float) -> None:
        while self._buffer and (
            math.isinf(delivery_time_s)
            or self._buffer[0][0] + self.config.reorder_lag_s < delivery_time_s
        ):
            _, _, _, _, delivered, attitude = heapq.heappop(self._buffer)
            sample = delivered.sample
            if sample.timestamp_s < self._timestamp_s:
                self._record_out_of_sequence(sample.timestamp_s, _sensor_name(sample), "late_after_watermark")
                continue
            self._process(sample, attitude)

    def _process(
        self,
        sample: ImuSample | GnssSample | OpticalFlowSample | RangeSample,
        attitude: Quaternion | None,
    ) -> None:
        timestamp_s = sample.timestamp_s
        if type(sample) is ImuSample:
            if sample.valid:
                if attitude is None:
                    raise ValueError("valid IMU samples require orientation_enu_from_body")
                # A sample acquired at t becomes the zero-order hold for the
                # interval beginning at t.  The preceding interval uses only
                # information already available at its beginning.
                self._propagate(timestamp_s, self._force_body, self._orientation)
                assert sample.acceleration_body_mps2 is not None
                self._force_body = sample.acceleration_body_mps2
                self._orientation = attitude
            else:
                self._propagate(timestamp_s, self._force_body, self._orientation)
                self._record_dropout(timestamp_s, "imu", "invalid")
            return

        self._propagate(timestamp_s, self._force_body, self._orientation)
        if type(sample) is GnssSample:
            if not sample.valid or sample.state in (
                GnssState.DENIED,
                GnssState.RECOVERING,
            ):
                reason = (
                    sample.state.value.lower()
                    if sample.state
                    in (GnssState.DENIED, GnssState.RECOVERING)
                    else "invalid"
                )
                self._record_dropout(timestamp_s, "gnss", reason)
                return
            assert sample.position_enu_m is not None
            assert sample.velocity_enu_mps is not None
            multiplier = self.config.gnss_degraded_variance_multiplier if sample.state is GnssState.DEGRADED else 1.0
            for index, value, std, component in zip(
                range(3),
                sample.position_enu_m,
                self.config.gnss_position_std_m,
                ("east", "north", "up"),
                strict=True,
            ):
                self._scalar_update(
                    timestamp_s,
                    "gnss",
                    f"position_{component}",
                    index,
                    value,
                    self._variance(std, sample.quality, multiplier),
                )
            for index, value, std, component in zip(
                range(3, 6),
                sample.velocity_enu_mps,
                self.config.gnss_velocity_std_mps,
                ("east", "north", "up"),
                strict=True,
            ):
                self._scalar_update(
                    timestamp_s,
                    "gnss",
                    f"velocity_{component}",
                    index,
                    value,
                    self._variance(std, sample.quality, multiplier),
                )
            return
        if type(sample) is OpticalFlowSample:
            if not sample.valid:
                self._record_dropout(timestamp_s, "optical_flow", "invalid")
                return
            if attitude is None:
                raise ValueError("valid optical-flow samples require orientation_enu_from_body")
            assert sample.ground_velocity_body_mps is not None
            rotation = _rotation_body_to_enu(attitude)
            variance = self._variance(self.config.optical_flow_velocity_std_mps, sample.quality)
            # Flow reports body forward/left velocity.  Each measurement row is
            # a column of the body-to-ENU rotation applied to ENU velocity;
            # this avoids inventing a zero body-up velocity under tilt.
            forward_observation = (0.0, 0.0, 0.0, rotation[0][0], rotation[1][0], rotation[2][0])
            left_observation = (0.0, 0.0, 0.0, rotation[0][1], rotation[1][1], rotation[2][1])
            self._linear_update(
                timestamp_s,
                "optical_flow",
                "velocity_body_forward",
                forward_observation,
                sample.ground_velocity_body_mps[0],
                variance,
            )
            self._linear_update(
                timestamp_s,
                "optical_flow",
                "velocity_body_left",
                left_observation,
                sample.ground_velocity_body_mps[1],
                variance,
            )
            return
        if type(sample) is RangeSample:
            if not sample.valid:
                self._record_dropout(timestamp_s, "range", "invalid")
                return
            # The estimator's documented operating assumption is a locally flat
            # ENU ground plane at z=0, so down range is an altitude observation.
            assert sample.distance_m is not None
            self._scalar_update(
                timestamp_s,
                "range",
                "altitude_up",
                2,
                sample.distance_m,
                self._variance(
                    self.config.range_altitude_std_m,
                    sample.quality,
                ),
            )
            return
        raise TypeError("unsupported sensor sample")

    def _propagate(self, timestamp_s: float, force_body: Iterable[float], orientation: Iterable[float]) -> None:
        timestamp_s = self._timestamp(timestamp_s)
        dt = timestamp_s - self._timestamp_s
        if dt < 0.0:
            raise ValueError("prediction timestamp must be monotonic")
        if dt == 0.0:
            return
        force_enu = rotate_body_to_enu(force_body, orientation)
        acceleration = (force_enu[0], force_enu[1], force_enu[2] - self.config.gravity_mps2)
        candidate_x = list(self._x)
        for axis in range(3):
            candidate_x[axis] += (
                candidate_x[axis + 3] * dt
                + 0.5 * acceleration[axis] * dt * dt
            )
            candidate_x[axis + 3] += acceleration[axis] * dt
        if any(not math.isfinite(value) for value in candidate_x):
            raise ArithmeticError("estimator prediction exceeded finite numeric range")
        # P <- F P F' + Q, with the exact integrated white-acceleration Q.
        f = _zeros()
        for index in range(6):
            f[index][index] = 1.0
        for axis in range(3):
            f[axis][axis + 3] = dt
        fp = _zeros()
        for row in range(6):
            for column in range(6):
                fp[row][column] = sum(f[row][inner] * self._p[inner][column] for inner in range(6))
        predicted = _zeros()
        for row in range(6):
            for column in range(6):
                predicted[row][column] = sum(fp[row][inner] * f[column][inner] for inner in range(6))
        spectral_density = self.config.acceleration_process_noise_std_mps2_sqrt_hz ** 2
        qpp = spectral_density * dt * dt * dt / 3.0
        qpv = spectral_density * dt * dt / 2.0
        qvv = spectral_density * dt
        for axis in range(3):
            predicted[axis][axis] += qpp
            predicted[axis][axis + 3] += qpv
            predicted[axis + 3][axis] += qpv
            predicted[axis + 3][axis + 3] += qvv
        candidate_p = _validated_runtime_covariance(predicted)
        self._x = candidate_x
        self._p = candidate_p
        self._timestamp_s = timestamp_s
        self._prediction_count += 1
        self._covariance_trace_history_m2.append(
            (timestamp_s, self._position_trace())
        )

    def _scalar_update(
        self,
        timestamp_s: float,
        sensor: str,
        component: str,
        state_index: int,
        measurement: float,
        variance: float,
    ) -> None:
        observation = tuple(1.0 if index == state_index else 0.0 for index in range(6))
        self._linear_update(
            timestamp_s,
            sensor,
            component,
            observation,
            measurement,
            variance,
        )

    def _linear_update(
        self,
        timestamp_s: float,
        sensor: str,
        component: str,
        observation: Iterable[float],
        measurement: float,
        variance: float,
    ) -> None:
        """Apply one scalar linear observation with a Joseph covariance update."""

        h = tuple(finite(value, "observation") for value in observation)
        if len(h) != 6 or not any(value != 0.0 for value in h):
            raise ValueError("observation must contain six components and be non-zero")
        measurement = finite(measurement, "measurement")
        variance = finite(variance, "variance")
        if variance <= 0.0:
            raise ValueError("variance must be positive")
        innovation = measurement - sum(h[index] * self._x[index] for index in range(6))
        if not math.isfinite(innovation):
            self._reject_numeric_range(timestamp_s, sensor, component)
            return
        covariance_observation = [
            sum(self._p[row][column] * h[column] for column in range(6))
            for row in range(6)
        ]
        innovation_variance = (
            sum(h[index] * covariance_observation[index] for index in range(6))
            + variance
        )
        if not math.isfinite(innovation_variance) or innovation_variance <= 0.0:
            raise ArithmeticError("innovation variance must be finite and positive")
        standardized = innovation / math.sqrt(innovation_variance)
        if not math.isfinite(standardized):
            nis = sys.float_info.max
        elif abs(standardized) > math.sqrt(sys.float_info.max):
            nis = sys.float_info.max
        else:
            nis = standardized * standardized
        if self.config.innovation_gate_nis is not None and nis > self.config.innovation_gate_nis:
            record = InnovationRecord(
                timestamp_s,
                sensor,
                component,
                innovation,
                innovation_variance,
                nis,
                False,
                "innovation_gate",
            )
            self._rejected_count += 1
            self._innovations.append(record)
            return
        gain = [value / innovation_variance for value in covariance_observation]
        candidate_x = [
            self._x[index] + gain[index] * innovation for index in range(6)
        ]
        if any(not math.isfinite(value) for value in candidate_x):
            self._reject_numeric_range(timestamp_s, sensor, component)
            return
        # Joseph scalar form: (I-KH)P(I-KH)' + K R K'.
        left = [
            [
                (1.0 if row == column else 0.0) - gain[row] * h[column]
                for column in range(6)
            ]
            for row in range(6)
        ]
        lp = _zeros()
        for row in range(6):
            for column in range(6):
                lp[row][column] = sum(left[row][inner] * self._p[inner][column] for inner in range(6))
        updated = _zeros()
        for row in range(6):
            for column in range(6):
                updated[row][column] = sum(
                    lp[row][inner] * left[column][inner]
                    for inner in range(6)
                ) + gain[row] * variance * gain[column]
        candidate_p = _validated_runtime_covariance(updated)
        record = InnovationRecord(
            timestamp_s,
            sensor,
            component,
            innovation,
            innovation_variance,
            nis,
            True,
            "accepted",
        )
        self._x = candidate_x
        self._p = candidate_p
        self._accepted_count += 1
        self._covariance_trace_history_m2.append(
            (timestamp_s, self._position_trace())
        )
        self._innovations.append(record)

    def _variance(self, standard_deviation: float, quality: float, multiplier: float = 1.0) -> float:
        quality = finite(quality, "quality")
        if not 0.0 <= quality <= 1.0:
            raise ValueError("quality must lie in [0, 1]")
        variance = _derived_variance(
            standard_deviation,
            max(quality, self.config.minimum_quality),
            multiplier,
        )
        if not math.isfinite(variance) or variance <= 0.0:
            raise ArithmeticError("measurement variance exceeded finite numeric range")
        return variance

    def _record_dropout(self, timestamp_s: float, sensor: str, reason: str) -> None:
        self._dropout_count += 1
        self._innovations.append(
            InnovationRecord(
                timestamp_s, sensor, "all", None, None, None, False, reason
            )
        )

    def _record_out_of_sequence(self, timestamp_s: float, sensor: str, reason: str) -> None:
        self._rejected_count += 1
        self._out_of_sequence_count += 1
        self._innovations.append(
            InnovationRecord(
                timestamp_s, sensor, "all", None, None, None, False, reason
            )
        )

    def _reject_numeric_range(
        self, timestamp_s: float, sensor: str, component: str
    ) -> None:
        record = InnovationRecord(
            timestamp_s,
            sensor,
            component,
            None,
            None,
            None,
            False,
            "numeric_range",
        )
        self._rejected_count += 1
        self._innovations.append(record)

    def _belief(self) -> BeliefState:
        return BeliefState(
            timestamp_s=self._timestamp_s,
            position_enu_m=(self._x[0], self._x[1], self._x[2]),
            velocity_enu_mps=(self._x[3], self._x[4], self._x[5]),
            covariance=tuple(tuple(row) for row in self._p),  # type: ignore[arg-type]
            covariance_trace_m2=self._position_trace(),
            estimator_health=self._health(),
        )

    def _position_trace(self) -> float:
        return self._p[0][0] + self._p[1][1] + self._p[2][2]

    def _health(self) -> EstimatorHealth:
        trace = self._position_trace()
        if trace >= self.config.health_critical_trace_m2:
            return EstimatorHealth.CRITICAL
        if trace >= self.config.health_poor_trace_m2:
            return EstimatorHealth.POOR
        if trace >= self.config.health_degraded_trace_m2:
            return EstimatorHealth.DEGRADED
        return EstimatorHealth.GOOD

    @staticmethod
    def _timestamp(value: float) -> float:
        value = finite(value, "timestamp_s")
        if value < 0.0:
            raise ValueError("timestamp_s must be non-negative")
        return value
