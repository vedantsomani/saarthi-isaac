"""Deterministic tests for the link emulator and mesh topology (no VAJRA needed)."""

from __future__ import annotations

import math
import random

import pytest

from saarthi.netsim.link import LinkConfig, LinkEmulator
from saarthi.netsim.mesh import MeshError, NoRouteError, Topology, decode_shim, encode_shim


def _drain(link: LinkEmulator, until_s: float) -> list[tuple[str, str, bytes, float]]:
    out = []
    while True:
        nxt = link.next_event_s()
        if nxt is None or nxt > until_s:
            break
        out.extend(link.deliver(nxt))
    out.extend(link.deliver(until_s))
    return out


def test_config_validation_rejects_bad_values() -> None:
    with pytest.raises(ValueError):
        LinkConfig(loss_prob=1.5)
    with pytest.raises(ValueError):
        LinkConfig(bandwidth_bps=0)
    with pytest.raises(ValueError):
        LinkConfig(outages=((2.0, 1.0),))
    with pytest.raises(ValueError):
        LinkConfig(mtu_bytes=0)


def test_delay_is_exact_and_time_cannot_go_backwards() -> None:
    link = LinkEmulator("a", "b", LinkConfig(delay_s=0.05))
    link.send("a", "b", b"hello", now_s=1.0)
    assert link.deliver(1.04) == []
    got = link.deliver(1.05)
    assert got == [("a", "b", b"hello", pytest.approx(1.05))]
    with pytest.raises(ValueError):
        link.send("a", "b", b"late", now_s=0.5)


def test_loss_matches_configured_rate_over_5000_packets() -> None:
    link = LinkEmulator("a", "b", LinkConfig(loss_prob=0.1, bandwidth_bps=1e9, seed=7))
    delivered = 0
    for i in range(5000):
        now = i * 0.01
        link.send("a", "b", b"x" * 100, now_s=now)
        delivered += len(link.deliver(now))
    delivered += len(_drain(link, 5000 * 0.01 + 1.0))
    loss = 1.0 - delivered / 5000
    # sigma = sqrt(0.1 * 0.9 / 5000) ~ 0.0042; tolerance is about 4.7 sigma.
    assert abs(loss - 0.1) < 0.02
    assert link.counters.lost == pytest.approx(5000 * 0.1, abs=100)
    assert link.counters.sent == 5000


def test_same_seed_gives_identical_outcomes_and_different_seed_differs() -> None:
    def run(seed: int) -> list:
        link = LinkEmulator(
            "a",
            "b",
            LinkConfig(loss_prob=0.3, corrupt_prob=0.2, duplicate_prob=0.1, jitter_s=0.02, seed=seed),
        )
        for i in range(300):
            link.send("a", "b", bytes([i % 256]) * 40, now_s=i * 0.001)
        return _drain(link, 10.0)

    assert run(3) == run(3)
    assert run(3) != run(4)


def test_mtu_fragmentation_reassembles_and_loss_drops_whole_datagram() -> None:
    payload = bytes(range(256)) * 1 + b"tail!"  # 261 bytes -> 3 fragments at MTU 100
    link = LinkEmulator("a", "b", LinkConfig(mtu_bytes=100, bandwidth_bps=1e9))
    link.send("a", "b", payload, now_s=0.0)
    got = _drain(link, 1.0)
    assert [item[2] for item in got] == [payload]
    assert link.counters.fragments == 3

    # With per-fragment loss p, a 4-fragment datagram survives with (1-p)^4.
    lossy = LinkEmulator("a", "b", LinkConfig(mtu_bytes=100, loss_prob=0.5, bandwidth_bps=1e9, seed=11))
    n = 2000
    delivered = 0
    for i in range(n):
        now = i * 0.01
        lossy.send("a", "b", b"y" * 350, now_s=now)
        delivered += len(lossy.deliver(now))  # drain as we go so the queue never overflows
    delivered += len(_drain(lossy, n * 0.01 + 1.0))
    assert lossy.counters.dropped_queue == 0
    expected_loss = 1.0 - 0.5**4
    assert abs((1.0 - delivered / n) - expected_loss) < 0.03
    assert lossy.counters.fragments == 4 * n


def test_outage_drops_at_send_and_at_transmit_start() -> None:
    link = LinkEmulator("a", "b", LinkConfig(outages=((1.0, 2.0),)))
    link.send("a", "b", b"before", now_s=0.5)
    link.send("a", "b", b"during", now_s=1.5)
    link.send("a", "b", b"after", now_s=2.5)
    got = [item[2] for item in _drain(link, 3.0)]
    assert got == [b"before", b"after"]
    assert link.counters.dropped_outage == 1

    # Slow link (100 B = 0.1 s on the wire): queued packets that would start
    # inside the outage are dropped by the transmitter, not at send time.
    late = LinkEmulator("a", "b", LinkConfig(bandwidth_bps=8000.0, outages=((0.15, 0.25),)))
    late.send("a", "b", b"x" * 100, now_s=0.0)  # starts 0.0
    late.send("a", "b", b"y" * 100, now_s=0.0)  # starts 0.1, outside the outage
    late.send("a", "b", b"z" * 100, now_s=0.0)  # would start 0.2, inside the outage
    got = [item[2] for item in _drain(late, 1.0)]
    assert got == [b"x" * 100, b"y" * 100]
    assert late.counters.dropped_outage == 1


def test_corruption_flips_exactly_one_byte() -> None:
    link = LinkEmulator("a", "b", LinkConfig(corrupt_prob=1.0, bandwidth_bps=1e9, seed=5))
    original = bytes(range(64))
    link.send("a", "b", original, now_s=0.0)
    (_, _, received, _), = _drain(link, 1.0)
    differing = [i for i, (x, y) in enumerate(zip(original, received)) if x != y]
    assert len(differing) == 1
    assert link.counters.corrupted == 1


def test_duplication_delivers_two_copies() -> None:
    link = LinkEmulator("a", "b", LinkConfig(duplicate_prob=1.0, delay_s=0.01))
    link.send("a", "b", b"dup", now_s=0.0)
    got = _drain(link, 1.0)
    assert [item[2] for item in got] == [b"dup", b"dup"]
    assert link.counters.duplicated == 1
    assert link.counters.delivered == 2


def test_jitter_reorders_datagrams() -> None:
    link = LinkEmulator("a", "b", LinkConfig(jitter_s=0.05, bandwidth_bps=1e9, seed=2))
    for i in range(200):
        link.send("a", "b", bytes([i]), now_s=i * 0.001)
    got = [item[2][0] for item in _drain(link, 5.0)]
    assert sorted(got) == list(range(200))
    inversions = sum(1 for i in range(len(got) - 1) if got[i] > got[i + 1])
    assert inversions > 0


def test_bounded_queue_is_drop_tail_with_counter() -> None:
    link = LinkEmulator("a", "b", LinkConfig(bandwidth_bps=8000.0, max_queue=3))
    for i in range(10):
        link.send("a", "b", bytes([i]) * 100, now_s=0.0)
    assert link.counters.dropped_queue == 7
    got = [item[2][0] for item in _drain(link, 10.0)]
    assert got == [0, 1, 2]


def test_counter_identity_holds_after_drain() -> None:
    link = LinkEmulator(
        "a",
        "b",
        LinkConfig(
            delay_s=0.01,
            jitter_s=0.02,
            bandwidth_bps=50_000.0,
            loss_prob=0.2,
            corrupt_prob=0.1,
            duplicate_prob=0.15,
            mtu_bytes=200,
            outages=((0.5, 0.7),),
            max_queue=40,
            seed=9,
        ),
    )
    rng = random.Random(0)
    for i in range(400):
        link.send("a", "b", bytes(rng.randrange(256) for _ in range(rng.randrange(1, 500))), now_s=i * 0.004, klass="control" if i % 3 else "video")
    got = _drain(link, 100.0)
    c = link.counters
    assert c.delivered == len(got)
    assert c.delivered == c.sent - c.lost - c.dropped_queue - c.dropped_outage + c.duplicated


def test_control_is_served_before_queued_video_at_the_limiter() -> None:
    link = LinkEmulator("a", "b", LinkConfig(bandwidth_bps=8000.0))  # 100 B = 0.1 s
    for i in range(5):
        link.send("a", "b", b"V" * 100 + bytes([i]), now_s=0.0, klass="video")
    link.send("a", "b", b"C" * 10, now_s=0.0, klass="control")
    got = _drain(link, 2.0)
    # Control (10 B = 0.01 s on the wire) starts first at t=0 even though five video
    # datagrams were queued earlier, so it arrives before the first video does.
    assert got[0][2] == b"C" * 10
    assert got[0][3] == pytest.approx(0.01, abs=1e-9)
    assert got[1][2].startswith(b"V")
    assert got[1][3] == pytest.approx(0.01 + 101 * 8 / 8000, abs=1e-9)  # first video, 101 B


def test_control_latency_bounded_while_video_saturates_the_link() -> None:
    # 1 Mbit/s, video fragments of 1000 B (8 ms each). Video offered at 2x line rate.
    cfg = LinkConfig(bandwidth_bps=1e6, delay_s=0.005, mtu_bytes=1000, max_queue=64, seed=1)
    link = LinkEmulator("a", "b", cfg)
    control_sent: dict[bytes, float] = {}
    control_latency: list[float] = []
    horizon = 3.0
    t = 0.0
    k = 0
    next_control = 0.0
    while t < horizon:
        link.send("a", "b", b"v" * 2000, now_s=t, klass="video")  # 2 fragments = 16 ms of line time
        for src, dst, data, arrival in link.deliver(t):
            if data.startswith(b"ctl"):
                control_latency.append(arrival - control_sent[data])
        if t >= next_control:
            payload = b"ctl" + str(k).encode().ljust(20, b".")
            control_sent[payload] = t
            link.send("a", "b", payload, now_s=t, klass="control")
            k += 1
            next_control += 0.05
        t += 0.008
    for _src, _dst, data, arrival in _drain(link, horizon + 2.0):
        if data.startswith(b"ctl"):
            control_latency.append(arrival - control_sent[data])

    assert control_latency, "control packets must arrive"
    assert len(control_latency) == k  # nothing dropped at the control queue
    # Bound: one in-service video fragment (8 ms) + own 0.2 ms serialisation + delay.
    bound = 0.008 + 23 * 8 / 1e6 + cfg.delay_s + 1e-9
    assert max(control_latency) <= bound
    assert link.counters.dropped_queue > 0  # video really did saturate


def test_empty_and_zero_length_payloads_round_trip() -> None:
    link = LinkEmulator("a", "b", LinkConfig(mtu_bytes=10))
    link.send("a", "b", b"", now_s=0.0)
    assert [item[2] for item in _drain(link, 1.0)] == [b""]


def test_unknown_class_and_foreign_endpoints_rejected() -> None:
    link = LinkEmulator("a", "b")
    with pytest.raises(ValueError):
        link.send("a", "b", b"x", now_s=0.0, klass="bulk")
    with pytest.raises(ValueError):
        link.send("a", "c", b"x", now_s=0.0)


# --------------------------------------------------------------------------- #
# Topology and shim
# --------------------------------------------------------------------------- #


def test_shim_round_trip() -> None:
    wire = encode_shim("ground", "drone", 5, "control", b"\x00payload")
    assert decode_shim(wire) == ("ground", "drone", 5, "control", b"\x00payload")
    with pytest.raises(MeshError):
        decode_shim(b"nope")


def test_routes_require_relays_as_intermediates_and_links_must_exist() -> None:
    topo = Topology()
    topo.add_node("ground", "ground")
    topo.add_node("drone", "drone")
    topo.add_node("drone2", "drone")
    topo.add_link("ground", "drone")
    topo.add_link("drone", "drone2")
    with pytest.raises(MeshError):
        topo.set_route("ground", "drone2", ["ground", "drone", "drone2"])
    with pytest.raises(MeshError):
        topo.set_route("ground", "drone2", ["ground", "drone2"])  # no direct link
    with pytest.raises(NoRouteError):
        topo.next_hop("ground", "drone2")


def test_partition_is_a_link_outage_and_routes_are_static() -> None:
    topo = Topology()
    for name, role in (("ground", "ground"), ("relay", "relay"), ("drone", "drone")):
        topo.add_node(name, role)
    topo.add_link("ground", "relay")
    topo.add_link("relay", "drone")
    topo.set_route("ground", "drone", ["ground", "relay", "drone"])
    topo.partition("relay", "drone", 1.0, 2.0)
    assert topo.next_hop("ground", "drone") == "relay"
    assert topo.link("relay", "drone").in_outage(1.5)
    assert not topo.link("relay", "drone").in_outage(2.0)
    assert math.isfinite(topo.link("ground", "relay").config.delay_s)
