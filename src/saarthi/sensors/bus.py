"""Deterministic latency queue for timestamped PRAHARI sensor messages."""

from __future__ import annotations

from dataclasses import dataclass
import heapq
import math

from .models import ImuSample, GnssSample, OpticalFlowSample, RangeSample, SensorMessage, _finite


@dataclass(frozen=True, slots=True)
class DeliveredSample:
    """A typed sensor sample with the deterministic time at which it became available."""

    sample: SensorMessage
    delivery_time_s: float
    sequence: int

    def __post_init__(self) -> None:
        if not isinstance(self.sample, (ImuSample, OpticalFlowSample, RangeSample, GnssSample)):
            raise TypeError("sample must be a typed sensor message")
        object.__setattr__(
            self,
            "delivery_time_s",
            _finite(self.delivery_time_s, "delivery_time_s"),
        )
        if self.delivery_time_s < 0.0:
            raise ValueError("delivery_time_s must be non-negative")
        if self.delivery_time_s < self.sample.timestamp_s:
            raise ValueError("delivery_time_s cannot precede sample acquisition")
        if type(self.sequence) is not int or self.sequence < 0:
            raise ValueError("sequence must be a non-negative integer")


class SensorBus:
    """Stable time-ordered delivery queue; ties retain publish order."""

    def __init__(self) -> None:
        self._queue: list[tuple[float, int, SensorMessage]] = []
        self._sequence = 0
        self._last_delivery_time_s = -math.inf

    def publish(self, sample: SensorMessage, *, latency_s: float = 0.0) -> DeliveredSample:
        if not isinstance(sample, (ImuSample, OpticalFlowSample, RangeSample, GnssSample)):
            raise TypeError("sample must be a typed sensor message")
        latency_s = _finite(latency_s, "latency_s")
        if latency_s < 0.0:
            raise ValueError("latency_s must be non-negative")
        delivery_time_s = sample.timestamp_s + latency_s
        if delivery_time_s < self._last_delivery_time_s:
            raise ValueError("cannot publish a sample after its delivery deadline")
        result = DeliveredSample(sample, delivery_time_s, self._sequence)
        heapq.heappush(self._queue, (delivery_time_s, self._sequence, sample))
        self._sequence += 1
        return result

    def deliver_until(self, timestamp_s: float) -> tuple[DeliveredSample, ...]:
        timestamp_s = _finite(timestamp_s, "timestamp_s")
        if timestamp_s < 0.0:
            raise ValueError("delivery time must be non-negative")
        if timestamp_s < self._last_delivery_time_s:
            raise ValueError("delivery time must be monotonic")
        self._last_delivery_time_s = timestamp_s
        delivered: list[DeliveredSample] = []
        while self._queue and self._queue[0][0] <= timestamp_s:
            delivery_time_s, sequence, sample = heapq.heappop(self._queue)
            delivered.append(DeliveredSample(sample, delivery_time_s, sequence))
        return tuple(delivered)

    def reset(self) -> None:
        self._queue.clear()
        self._sequence = 0
        self._last_delivery_time_s = -math.inf

    @property
    def pending_count(self) -> int:
        return len(self._queue)
