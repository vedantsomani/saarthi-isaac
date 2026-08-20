"""Pure-Python, deterministic sensor models for the PRAHARI estimator.

All positions and velocities use a local ENU world frame: ``x`` east, ``y``
north, and ``z`` up.  Body-frame axes are forward, left, up.  IMU specific
force and optical-flow ground velocity are reported in that body frame;
GNSS position and velocity remain in ENU.  Times are seconds from run start.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from enum import Enum
import math
import random
from typing import Iterable


Vector2 = tuple[float, float]
Vector3 = tuple[float, float, float]
Quaternion = tuple[float, float, float, float]  # world-from-body, w/x/y/z


def _finite(value: float, field: str) -> float:
    if type(value) not in (int, float) or type(value) is bool:
        raise ValueError(f"{field} must be numeric")
    value = float(value)
    if not math.isfinite(value):
        raise ValueError(f"{field} must be finite")
    return value


def _timestamp(value: float) -> float:
    value = _finite(value, "timestamp_s")
    if value < 0.0:
        raise ValueError("timestamp_s must be non-negative")
    return value


def _vector(values: Iterable[float], size: int, field: str) -> tuple[float, ...]:
    result = tuple(_finite(value, field) for value in values)
    if len(result) != size:
        raise ValueError(f"{field} must contain exactly {size} components")
    return result


def vector2(values: Iterable[float], field: str) -> Vector2:
    """Validate a two-component SI vector."""

    return _vector(values, 2, field)  # type: ignore[return-value]


def vector3(values: Iterable[float], field: str) -> Vector3:
    """Validate a three-component SI vector."""

    return _vector(values, 3, field)  # type: ignore[return-value]


def _quality(value: float, field: str = "quality") -> float:
    value = _finite(value, field)
    if not 0.0 <= value <= 1.0:
        raise ValueError(f"{field} must lie in [0, 1]")
    return value


def _optional_vector2(value: Vector2 | None, field: str) -> Vector2 | None:
    return None if value is None else vector2(value, field)


def _optional_vector3(value: Vector3 | None, field: str) -> Vector3 | None:
    return None if value is None else vector3(value, field)


@dataclass(frozen=True, slots=True)
class SensorTruth:
    """Instantaneous simulator truth expressed in the documented ENU/body frames."""

    timestamp_s: float
    position_enu_m: Vector3
    velocity_enu_mps: Vector3
    acceleration_enu_mps2: Vector3
    orientation_enu_from_body: Quaternion = (1.0, 0.0, 0.0, 0.0)
    angular_velocity_body_radps: Vector3 = (0.0, 0.0, 0.0)
    ground_distance_m: float = 0.0
    surface_texture: float = 1.0

    def __post_init__(self) -> None:
        object.__setattr__(self, "timestamp_s", _timestamp(self.timestamp_s))
        object.__setattr__(self, "position_enu_m", vector3(self.position_enu_m, "position_enu_m"))
        object.__setattr__(
            self,
            "velocity_enu_mps",
            vector3(self.velocity_enu_mps, "velocity_enu_mps"),
        )
        object.__setattr__(
            self,
            "acceleration_enu_mps2",
            vector3(self.acceleration_enu_mps2, "acceleration_enu_mps2"),
        )
        quaternion = _vector(self.orientation_enu_from_body, 4, "orientation_enu_from_body")
        if math.hypot(*quaternion) == 0.0:
            raise ValueError("orientation_enu_from_body must be non-zero")
        object.__setattr__(self, "orientation_enu_from_body", quaternion)
        object.__setattr__(
            self,
            "angular_velocity_body_radps",
            vector3(self.angular_velocity_body_radps, "angular_velocity_body_radps"),
        )
        object.__setattr__(
            self,
            "ground_distance_m",
            _finite(self.ground_distance_m, "ground_distance_m"),
        )
        if self.ground_distance_m < 0.0:
            raise ValueError("ground_distance_m must be non-negative")
        object.__setattr__(
            self,
            "surface_texture",
            _quality(self.surface_texture, "surface_texture"),
        )


@dataclass(frozen=True, slots=True)
class ImuSample:
    """Timestamped body-frame IMU reading; acceleration is specific force in m/s²."""

    timestamp_s: float
    acceleration_body_mps2: Vector3 | None
    angular_velocity_body_radps: Vector3 | None
    valid: bool
    quality: float

    def __post_init__(self) -> None:
        object.__setattr__(self, "timestamp_s", _timestamp(self.timestamp_s))
        object.__setattr__(self, "quality", _quality(self.quality))
        if type(self.valid) is not bool:
            raise ValueError("valid must be boolean")
        object.__setattr__(
            self,
            "acceleration_body_mps2",
            _optional_vector3(
                self.acceleration_body_mps2, "acceleration_body_mps2"
            ),
        )
        object.__setattr__(
            self,
            "angular_velocity_body_radps",
            _optional_vector3(
                self.angular_velocity_body_radps, "angular_velocity_body_radps"
            ),
        )
        has_acceleration = self.acceleration_body_mps2 is not None
        has_angular_velocity = self.angular_velocity_body_radps is not None
        if (self.valid and not (has_acceleration and has_angular_velocity)) or (
            not self.valid and (has_acceleration or has_angular_velocity)
        ):
            raise ValueError(
                "valid IMU samples require both values; invalid samples require neither"
            )


@dataclass(frozen=True, slots=True)
class OpticalFlowSample:
    """Timestamped horizontal ground velocity in the body forward/left plane."""

    timestamp_s: float
    ground_velocity_body_mps: Vector2 | None
    valid: bool
    quality: float

    def __post_init__(self) -> None:
        object.__setattr__(self, "timestamp_s", _timestamp(self.timestamp_s))
        object.__setattr__(self, "quality", _quality(self.quality))
        if type(self.valid) is not bool:
            raise ValueError("valid must be boolean")
        object.__setattr__(
            self,
            "ground_velocity_body_mps",
            _optional_vector2(
                self.ground_velocity_body_mps, "ground_velocity_body_mps"
            ),
        )
        if self.valid != (self.ground_velocity_body_mps is not None):
            raise ValueError("valid flow samples require a value; invalid samples require none")


@dataclass(frozen=True, slots=True)
class RangeSample:
    """Timestamped down-looking range in metres; ``None`` means no valid return."""

    timestamp_s: float
    distance_m: float | None
    valid: bool
    quality: float

    def __post_init__(self) -> None:
        object.__setattr__(self, "timestamp_s", _timestamp(self.timestamp_s))
        object.__setattr__(self, "quality", _quality(self.quality))
        if type(self.valid) is not bool:
            raise ValueError("valid must be boolean")
        if self.distance_m is not None:
            object.__setattr__(self, "distance_m", _finite(self.distance_m, "distance_m"))
            if self.distance_m < 0.0:
                raise ValueError("distance_m must be non-negative")
        if self.valid != (self.distance_m is not None):
            raise ValueError("valid range samples require a value; invalid samples require none")


class GnssState(str, Enum):
    AVAILABLE = "AVAILABLE"
    DEGRADED = "DEGRADED"
    DENIED = "DENIED"
    RECOVERING = "RECOVERING"


@dataclass(frozen=True, slots=True)
class GnssSample:
    """Timestamped ENU GNSS reading with payload-free unavailable states."""

    timestamp_s: float
    position_enu_m: Vector3 | None
    velocity_enu_mps: Vector3 | None
    state: GnssState
    valid: bool
    quality: float

    def __post_init__(self) -> None:
        object.__setattr__(self, "timestamp_s", _timestamp(self.timestamp_s))
        object.__setattr__(self, "quality", _quality(self.quality))
        if type(self.state) is not GnssState or type(self.valid) is not bool:
            raise ValueError("state must be GnssState and valid must be boolean")
        object.__setattr__(
            self,
            "position_enu_m",
            _optional_vector3(self.position_enu_m, "position_enu_m"),
        )
        object.__setattr__(
            self,
            "velocity_enu_mps",
            _optional_vector3(self.velocity_enu_mps, "velocity_enu_mps"),
        )
        has_position = self.position_enu_m is not None
        has_velocity = self.velocity_enu_mps is not None
        has_all_values = has_position and has_velocity
        has_any_value = has_position or has_velocity
        if self.state in (GnssState.DENIED, GnssState.RECOVERING):
            if self.valid or has_any_value or self.quality != 0.0:
                raise ValueError(
                    "unavailable GNSS must be invalid, zero-quality, and carry no values"
                )
        elif self.valid:
            if not has_all_values:
                raise ValueError("valid GNSS samples require position and velocity")
        elif has_any_value or self.quality != 0.0:
            raise ValueError("invalid GNSS samples require no values and zero quality")


SensorMessage = ImuSample | OpticalFlowSample | RangeSample | GnssSample


@dataclass(frozen=True, slots=True)
class TimeInterval:
    """A half-open deterministic dropout interval ``[start_s, end_s)``."""

    start_s: float
    end_s: float

    def __post_init__(self) -> None:
        object.__setattr__(self, "start_s", _finite(self.start_s, "start_s"))
        object.__setattr__(self, "end_s", _finite(self.end_s, "end_s"))
        if self.start_s < 0.0 or self.end_s <= self.start_s:
            raise ValueError("interval must be non-negative with end_s greater than start_s")

    def contains(self, timestamp_s: float) -> bool:
        return self.start_s <= timestamp_s < self.end_s


@dataclass(frozen=True, slots=True)
class DropoutSchedule:
    """Explicit, seed-independent loss schedule used by every sensor model."""

    intervals: tuple[TimeInterval, ...] = ()

    def __post_init__(self) -> None:
        if type(self.intervals) is not tuple or any(
            type(item) is not TimeInterval for item in self.intervals
        ):
            raise ValueError("intervals must be a tuple of TimeInterval values")
        previous_end = -math.inf
        for interval in self.intervals:
            if interval.start_s < previous_end:
                raise ValueError("dropout intervals must be ordered and non-overlapping")
            previous_end = interval.end_s

    def active(self, timestamp_s: float) -> bool:
        timestamp_s = _finite(timestamp_s, "timestamp_s")
        return any(interval.contains(timestamp_s) for interval in self.intervals)


@dataclass(frozen=True, slots=True)
class ImuConfig:
    rate_hz: float = 100.0
    latency_s: float = 0.002
    acceleration_white_noise_std_mps2: Vector3 = (0.02, 0.02, 0.02)
    angular_velocity_white_noise_std_radps: Vector3 = (0.002, 0.002, 0.002)
    acceleration_bias_mps2: Vector3 = (0.0, 0.0, 0.0)
    angular_velocity_bias_radps: Vector3 = (0.0, 0.0, 0.0)
    acceleration_bias_random_walk_std_mps2_sqrt_s: Vector3 = (0.0, 0.0, 0.0)
    angular_velocity_bias_random_walk_std_radps_sqrt_s: Vector3 = (0.0, 0.0, 0.0)
    dropout: DropoutSchedule = field(default_factory=DropoutSchedule)

    def __post_init__(self) -> None:
        _validate_timing(self.rate_hz, self.latency_s)
        for name in (
            "acceleration_white_noise_std_mps2",
            "angular_velocity_white_noise_std_radps",
            "acceleration_bias_mps2",
            "angular_velocity_bias_radps",
            "acceleration_bias_random_walk_std_mps2_sqrt_s",
            "angular_velocity_bias_random_walk_std_radps_sqrt_s",
        ):
            value = vector3(getattr(self, name), name)
            if ("white_noise" in name or "random_walk" in name) and any(
                component < 0.0 for component in value
            ):
                raise ValueError(f"{name} must be non-negative")
            object.__setattr__(self, name, value)
        if type(self.dropout) is not DropoutSchedule:
            raise ValueError("dropout must be DropoutSchedule")


def _validate_timing(rate_hz: float, latency_s: float) -> None:
    rate_hz = _finite(rate_hz, "rate_hz")
    latency_s = _finite(latency_s, "latency_s")
    if rate_hz <= 0.0 or latency_s < 0.0:
        raise ValueError("rate_hz must be positive and latency_s non-negative")


@dataclass(frozen=True, slots=True)
class OpticalFlowConfig:
    rate_hz: float = 100.0
    latency_s: float = 0.010
    min_altitude_m: float = 0.20
    max_altitude_m: float = 3.00
    nominal_altitude_m: float = 1.00
    min_quality: float = 0.25
    max_horizontal_speed_mps: float = 3.0
    velocity_white_noise_std_mps: float = 0.03
    dropout: DropoutSchedule = field(default_factory=DropoutSchedule)

    def __post_init__(self) -> None:
        _validate_timing(self.rate_hz, self.latency_s)
        for name in (
            "min_altitude_m",
            "max_altitude_m",
            "nominal_altitude_m",
            "max_horizontal_speed_mps",
            "velocity_white_noise_std_mps",
        ):
            object.__setattr__(self, name, _finite(getattr(self, name), name))
        object.__setattr__(self, "min_quality", _quality(self.min_quality, "min_quality"))
        if not 0.0 <= self.min_altitude_m < self.nominal_altitude_m < self.max_altitude_m:
            raise ValueError("flow altitude bounds must enclose nominal_altitude_m")
        if self.max_horizontal_speed_mps <= 0.0 or self.velocity_white_noise_std_mps < 0.0:
            raise ValueError("flow speed limit must be positive and noise non-negative")
        if type(self.dropout) is not DropoutSchedule:
            raise ValueError("dropout must be DropoutSchedule")


@dataclass(frozen=True, slots=True)
class RangeConfig:
    rate_hz: float = 50.0
    latency_s: float = 0.020
    min_distance_m: float = 0.04
    max_distance_m: float = 4.0
    white_noise_std_m: float = 0.02
    dropout: DropoutSchedule = field(default_factory=DropoutSchedule)

    def __post_init__(self) -> None:
        _validate_timing(self.rate_hz, self.latency_s)
        for name in ("min_distance_m", "max_distance_m", "white_noise_std_m"):
            object.__setattr__(self, name, _finite(getattr(self, name), name))
        if (
            self.min_distance_m < 0.0
            or self.max_distance_m <= self.min_distance_m
            or self.white_noise_std_m < 0.0
        ):
            raise ValueError("range bounds/noise are invalid")
        if type(self.dropout) is not DropoutSchedule:
            raise ValueError("dropout must be DropoutSchedule")


@dataclass(frozen=True, slots=True)
class GnssStateInterval:
    start_s: float
    end_s: float
    state: GnssState

    def __post_init__(self) -> None:
        object.__setattr__(self, "start_s", _finite(self.start_s, "start_s"))
        object.__setattr__(self, "end_s", _finite(self.end_s, "end_s"))
        if self.start_s < 0.0 or self.end_s <= self.start_s or type(self.state) is not GnssState:
            raise ValueError("GNSS state interval is invalid")

    def contains(self, timestamp_s: float) -> bool:
        return self.start_s <= timestamp_s < self.end_s


@dataclass(frozen=True, slots=True)
class GnssConfig:
    rate_hz: float = 10.0
    latency_s: float = 0.100
    position_white_noise_std_m: Vector3 = (0.8, 0.8, 1.2)
    velocity_white_noise_std_mps: Vector3 = (0.05, 0.05, 0.08)
    degraded_noise_multiplier: float = 4.0
    degraded_quality: float = 0.35
    state_intervals: tuple[GnssStateInterval, ...] = ()
    dropout: DropoutSchedule = field(default_factory=DropoutSchedule)

    def __post_init__(self) -> None:
        _validate_timing(self.rate_hz, self.latency_s)
        for name in ("position_white_noise_std_m", "velocity_white_noise_std_mps"):
            value = vector3(getattr(self, name), name)
            if any(component < 0.0 for component in value):
                raise ValueError(f"{name} must be non-negative")
            object.__setattr__(self, name, value)
        object.__setattr__(
            self,
            "degraded_noise_multiplier",
            _finite(self.degraded_noise_multiplier, "degraded_noise_multiplier"),
        )
        object.__setattr__(
            self,
            "degraded_quality",
            _quality(self.degraded_quality, "degraded_quality"),
        )
        if self.degraded_noise_multiplier < 1.0:
            raise ValueError("degraded_noise_multiplier must be at least one")
        if type(self.state_intervals) is not tuple or any(
            type(item) is not GnssStateInterval for item in self.state_intervals
        ):
            raise ValueError("state_intervals must be a tuple of GnssStateInterval")
        previous_end = -math.inf
        for interval in self.state_intervals:
            if interval.start_s < previous_end:
                raise ValueError("GNSS state intervals must be ordered and non-overlapping")
            previous_end = interval.end_s
        if type(self.dropout) is not DropoutSchedule:
            raise ValueError("dropout must be DropoutSchedule")


class _PeriodicSensor:
    """Rate gate shared by sensors; measurement methods stay independently usable."""

    def __init__(self, rate_hz: float) -> None:
        self._period_s = 1.0 / rate_hz
        self._next_due_s: float | None = None
        self._last_truth_s: float | None = None

    def _observe_timestamp(self, timestamp_s: float) -> None:
        if (
            self._last_truth_s is not None
            and timestamp_s + 1e-12 < self._last_truth_s
        ):
            raise ValueError("sensor truth timestamps must be monotonic")
        self._last_truth_s = timestamp_s

    def _due(self, timestamp_s: float) -> bool:
        unchanged = (
            self._last_truth_s is not None
            and timestamp_s == self._last_truth_s
        )
        self._observe_timestamp(timestamp_s)
        if unchanged:
            return False
        if self._next_due_s is None:
            next_due_s = timestamp_s + self._period_s
            if not next_due_s > timestamp_s:
                next_due_s = math.nextafter(timestamp_s, math.inf)
            self._next_due_s = next_due_s
            return True
        early_tolerance_s = max(
            math.ulp(timestamp_s), math.ulp(self._next_due_s)
        )
        if (
            timestamp_s < self._next_due_s
            and self._next_due_s - timestamp_s > early_tolerance_s
        ):
            return False
        gap_s = max(0.0, timestamp_s - self._next_due_s)
        ratio = gap_s / self._period_s
        if math.isfinite(ratio):
            periods = max(1, math.floor(ratio) + 1)
            next_due_s = self._next_due_s + periods * self._period_s
        else:
            next_due_s = math.nextafter(timestamp_s, math.inf)
        if not next_due_s > timestamp_s:
            next_due_s = math.nextafter(timestamp_s, math.inf)
        self._next_due_s = next_due_s
        return True

    def _reset_gate(self) -> None:
        self._next_due_s = None
        self._last_truth_s = None


def _world_to_body(vector: Vector3, quaternion: Quaternion) -> Vector3:
    w, x, y, z = quaternion
    scale = math.hypot(w, x, y, z)
    w, x, y, z = w / scale, x / scale, y / scale, z / scale
    # Rows of R_world_from_body; multiply by its transpose.
    matrix = (
        (1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)),
        (2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)),
        (2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)),
    )
    return tuple(
        sum(matrix[row][column] * vector[row] for row in range(3))
        for column in range(3)
    )  # type: ignore[return-value]


class ImuSensor(_PeriodicSensor):
    """Seeded IMU with independent white noise and per-axis bias random walks."""

    def __init__(self, config: ImuConfig = ImuConfig(), *, seed: int = 1) -> None:
        self.config = config
        self._seed = _seed(seed)
        self._rng = random.Random(self._seed)
        self._accel_bias = config.acceleration_bias_mps2
        self._gyro_bias = config.angular_velocity_bias_radps
        self._last_measurement_s: float | None = None
        super().__init__(config.rate_hz)

    def reset(self, seed: int | None = None) -> None:
        if seed is not None:
            self._seed = _seed(seed)
        self._rng = random.Random(self._seed)
        self._accel_bias = self.config.acceleration_bias_mps2
        self._gyro_bias = self.config.angular_velocity_bias_radps
        self._last_measurement_s = None
        self._reset_gate()

    def measure(self, truth: SensorTruth) -> ImuSample:
        self._observe_timestamp(truth.timestamp_s)
        if self._last_measurement_s is not None and truth.timestamp_s < self._last_measurement_s:
            raise ValueError("sensor truth timestamps must be monotonic")
        dt_s = (
            0.0
            if self._last_measurement_s is None
            else truth.timestamp_s - self._last_measurement_s
        )
        self._last_measurement_s = truth.timestamp_s
        self._accel_bias = _walk(
            self._rng,
            self._accel_bias,
            self.config.acceleration_bias_random_walk_std_mps2_sqrt_s,
            dt_s,
        )
        self._gyro_bias = _walk(
            self._rng,
            self._gyro_bias,
            self.config.angular_velocity_bias_random_walk_std_radps_sqrt_s,
            dt_s,
        )
        specific_enu = (
            truth.acceleration_enu_mps2[0],
            truth.acceleration_enu_mps2[1],
            truth.acceleration_enu_mps2[2] + 9.80665,
        )
        acceleration = _add_noise(
            self._rng,
            _world_to_body(specific_enu, truth.orientation_enu_from_body),
            self._accel_bias,
            self.config.acceleration_white_noise_std_mps2,
        )
        gyro = _add_noise(
            self._rng,
            truth.angular_velocity_body_radps,
            self._gyro_bias,
            self.config.angular_velocity_white_noise_std_radps,
        )
        if self.config.dropout.active(truth.timestamp_s):
            return ImuSample(truth.timestamp_s, None, None, False, 0.0)
        return ImuSample(truth.timestamp_s, acceleration, gyro, True, 1.0)

    def update(self, truth: SensorTruth):
        return self.measure(truth) if self._due(truth.timestamp_s) else None


class OpticalFlowSensor(_PeriodicSensor):
    """Seeded flow model whose quality falls with altitude, texture, and ground speed."""

    def __init__(self, config: OpticalFlowConfig = OpticalFlowConfig(), *, seed: int = 2) -> None:
        self.config, self._seed = config, _seed(seed)
        self._rng = random.Random(self._seed)
        super().__init__(config.rate_hz)

    def reset(self, seed: int | None = None) -> None:
        if seed is not None:
            self._seed = _seed(seed)
        self._rng = random.Random(self._seed)
        self._reset_gate()

    def measure(self, truth: SensorTruth) -> OpticalFlowSample:
        self._observe_timestamp(truth.timestamp_s)
        altitude = truth.ground_distance_m
        body_velocity = _world_to_body(truth.velocity_enu_mps, truth.orientation_enu_from_body)
        horizontal_speed = math.hypot(body_velocity[0], body_velocity[1])
        if altitude <= self.config.nominal_altitude_m:
            altitude_quality = (
                altitude - self.config.min_altitude_m
            ) / (
                self.config.nominal_altitude_m - self.config.min_altitude_m
            )
        else:
            altitude_quality = (
                self.config.max_altitude_m - altitude
            ) / (
                self.config.max_altitude_m - self.config.nominal_altitude_m
            )
        altitude_quality = max(0.0, min(1.0, altitude_quality))
        motion_quality = max(0.0, 1.0 - horizontal_speed / self.config.max_horizontal_speed_mps)
        quality = truth.surface_texture * altitude_quality * motion_quality
        in_envelope = self.config.min_altitude_m <= altitude <= self.config.max_altitude_m
        value = (
            body_velocity[0] + self._rng.gauss(0.0, self.config.velocity_white_noise_std_mps),
            body_velocity[1] + self._rng.gauss(0.0, self.config.velocity_white_noise_std_mps),
        )
        dropped = self.config.dropout.active(truth.timestamp_s)
        valid = not dropped and in_envelope and quality >= self.config.min_quality
        if not valid:
            return OpticalFlowSample(
                truth.timestamp_s,
                None,
                False,
                0.0 if dropped else quality,
            )
        return OpticalFlowSample(truth.timestamp_s, value, True, quality)

    def update(self, truth: SensorTruth):
        return self.measure(truth) if self._due(truth.timestamp_s) else None


class RangeSensor(_PeriodicSensor):
    """Seeded down-looking range sensor with explicit valid operating bounds."""

    def __init__(self, config: RangeConfig = RangeConfig(), *, seed: int = 3) -> None:
        self.config, self._seed = config, _seed(seed)
        self._rng = random.Random(self._seed)
        super().__init__(config.rate_hz)

    def reset(self, seed: int | None = None) -> None:
        if seed is not None:
            self._seed = _seed(seed)
        self._rng = random.Random(self._seed)
        self._reset_gate()

    def measure(self, truth: SensorTruth) -> RangeSample:
        self._observe_timestamp(truth.timestamp_s)
        distance = truth.ground_distance_m
        measured = distance + self._rng.gauss(0.0, self.config.white_noise_std_m)
        valid = (
            not self.config.dropout.active(truth.timestamp_s)
            and self.config.min_distance_m <= distance <= self.config.max_distance_m
        )
        if not valid:
            return RangeSample(truth.timestamp_s, None, False, 0.0)
        measured = max(self.config.min_distance_m, min(self.config.max_distance_m, measured))
        return RangeSample(truth.timestamp_s, measured, True, 1.0)

    def update(self, truth: SensorTruth):
        return self.measure(truth) if self._due(truth.timestamp_s) else None


class GnssSensor(_PeriodicSensor):
    """Seeded ENU GNSS model including available, degraded, and denied states."""

    def __init__(self, config: GnssConfig = GnssConfig(), *, seed: int = 4) -> None:
        self.config, self._seed = config, _seed(seed)
        self._rng = random.Random(self._seed)
        super().__init__(config.rate_hz)

    def reset(self, seed: int | None = None) -> None:
        if seed is not None:
            self._seed = _seed(seed)
        self._rng = random.Random(self._seed)
        self._reset_gate()

    def state_at(self, timestamp_s: float) -> GnssState:
        if self.config.dropout.active(timestamp_s):
            return GnssState.DENIED
        for interval in self.config.state_intervals:
            if interval.contains(timestamp_s):
                return interval.state
        return GnssState.AVAILABLE

    def measure(self, truth: SensorTruth) -> GnssSample:
        self._observe_timestamp(truth.timestamp_s)
        state = self.state_at(truth.timestamp_s)
        multiplier = self.config.degraded_noise_multiplier if state is GnssState.DEGRADED else 1.0
        position = tuple(
            truth.position_enu_m[index]
            + self._rng.gauss(
                0.0,
                self.config.position_white_noise_std_m[index] * multiplier,
            )
            for index in range(3)
        )
        velocity = tuple(
            truth.velocity_enu_mps[index]
            + self._rng.gauss(
                0.0,
                self.config.velocity_white_noise_std_mps[index] * multiplier,
            )
            for index in range(3)
        )
        if state in (GnssState.DENIED, GnssState.RECOVERING):
            return GnssSample(truth.timestamp_s, None, None, state, False, 0.0)
        quality = self.config.degraded_quality if state is GnssState.DEGRADED else 1.0
        return GnssSample(truth.timestamp_s, position, velocity, state, True, quality)

    def update(self, truth: SensorTruth):
        return self.measure(truth) if self._due(truth.timestamp_s) else None


def _seed(value: int) -> int:
    if type(value) is not int or value < 0:
        raise ValueError("seed must be a non-negative integer")
    return value


def _walk(rng: random.Random, bias: Vector3, density: Vector3, dt_s: float) -> Vector3:
    scale = math.sqrt(max(0.0, dt_s))
    return tuple(
        bias[index] + rng.gauss(0.0, density[index] * scale)
        for index in range(3)
    )  # type: ignore[return-value]


def _add_noise(rng: random.Random, value: Vector3, bias: Vector3, white: Vector3) -> Vector3:
    return tuple(
        value[index] + bias[index] + rng.gauss(0.0, white[index])
        for index in range(3)
    )  # type: ignore[return-value]
