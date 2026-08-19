from __future__ import annotations

import pytest

from saarthi.sensors import DeliveredSample, ImuSample, RangeSample, SensorBus


def test_latency_delivery_is_time_ordered_then_publish_ordered() -> None:
    bus = SensorBus()
    late = RangeSample(1.0, 1.0, True, 1.0)
    first_tie = ImuSample(1.5, (0.0, 0.0, 9.8), (0.0, 0.0, 0.0), True, 1.0)
    second_tie = RangeSample(1.5, 2.0, True, 1.0)
    bus.publish(late, latency_s=0.7)
    bus.publish(first_tie, latency_s=0.1)
    bus.publish(second_tie, latency_s=0.1)
    assert bus.deliver_until(1.59) == ()
    delivered = bus.deliver_until(1.7)
    assert [item.sample for item in delivered] == [first_tie, second_tie, late]
    assert [item.sequence for item in delivered] == [1, 2, 0]


def test_bus_reset_restarts_delivery_sequence() -> None:
    bus = SensorBus()
    sample = RangeSample(0.0, 1.0, True, 1.0)
    bus.publish(sample)
    bus.reset()
    assert bus.publish(sample).sequence == 0


def test_bus_rejects_publication_after_delivery_deadline() -> None:
    bus = SensorBus()
    assert bus.deliver_until(2.0) == ()
    with pytest.raises(ValueError, match="delivery deadline"):
        bus.publish(RangeSample(1.0, 1.0, True, 1.0))


def test_bus_rejects_negative_delivery_poll() -> None:
    with pytest.raises(ValueError, match="non-negative"):
        SensorBus().deliver_until(-0.1)


def test_public_delivered_sample_cannot_precede_acquisition() -> None:
    sample = RangeSample(2.0, 1.0, True, 1.0)
    with pytest.raises(ValueError, match="cannot precede"):
        DeliveredSample(sample, 1.0, 0)


def test_bus_never_delivers_even_fractionally_before_deadline() -> None:
    bus = SensorBus()
    sample = RangeSample(1.0, 1.0, True, 1.0)
    published = bus.publish(sample, latency_s=0.1)

    assert bus.deliver_until(published.delivery_time_s - 1e-13) == ()
    assert bus.deliver_until(published.delivery_time_s)[0].sample == sample
