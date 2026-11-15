"""Deterministic, clock-driven link emulator for the Saarthi mesh simulator.

This is a link-layer emulator that lives in the Saarthi simulator. It is not a
VAJRA feature: VAJRA only sees datagrams go in and come out.

Model
-----
* The caller owns the simulated clock. ``send`` and ``deliver`` take ``now_s``;
  nothing reads wall-clock time, starts threads or sleeps.
* One ``LinkEmulator`` is one shared half-duplex medium between two ends. Both
  directions contend for the same transmitter (bandwidth limiter).
* A datagram larger than ``mtu_bytes`` is split into fragments. Each fragment is
  a separate link-layer transmission item. The datagram is delivered only if
  every fragment survives the channel; one lost fragment drops the whole
  datagram. Fragment headers are not modelled (no per-fragment byte overhead).
* Priority classes (link-layer feature, not VAJRA): ``"control"`` and ``"video"``.
  The bandwidth limiter is strictly prioritised: whenever it is free it starts the
  head fragment of the highest-priority class that is queued. Transmission is
  non-preemptive per fragment, so a control fragment waits at most one in-flight
  fragment. Each class has its own bounded drop-tail queue of ``max_queue``
  fragments, so video saturation cannot evict control traffic.
* Channel effects, decided at send time from one ``random.Random(seed)``:
  loss (per fragment, datagram lost if any fragment is lost), single-byte
  corruption, and duplication. Jitter is uniform in ``[0, jitter_s]`` per
  delivered copy, which can reorder datagrams.
* Outage intervals ``[t0, t1)``: a datagram offered during an outage is dropped
  at send; a datagram whose transmission would start during an outage is dropped
  at the transmitter.

Counter identity (checked in tests once the link has drained)::

    delivered == sent - lost - dropped_queue - dropped_outage + duplicated
"""

from __future__ import annotations

import heapq
import math
import random
from collections import deque
from dataclasses import dataclass

CLASSES: tuple[str, ...] = ("control", "video")  # strict priority, highest first


@dataclass(frozen=True)
class LinkConfig:
    delay_s: float = 0.0
    jitter_s: float = 0.0
    bandwidth_bps: float = math.inf
    loss_prob: float = 0.0
    corrupt_prob: float = 0.0
    duplicate_prob: float = 0.0
    mtu_bytes: int | None = None
    outages: tuple[tuple[float, float], ...] = ()
    max_queue: int = 1024
    seed: int = 0

    def __post_init__(self) -> None:
        if self.delay_s < 0 or self.jitter_s < 0:
            raise ValueError("delay and jitter must be non-negative")
        if not self.bandwidth_bps > 0:
            raise ValueError("bandwidth must be positive (use math.inf for unlimited)")
        for name in ("loss_prob", "corrupt_prob", "duplicate_prob"):
            value = getattr(self, name)
            if not 0.0 <= value <= 1.0:
                raise ValueError(f"{name} must be in [0, 1]")
        if self.mtu_bytes is not None and self.mtu_bytes < 1:
            raise ValueError("mtu_bytes must be at least 1")
        if self.max_queue < 1:
            raise ValueError("max_queue must be at least 1")
        for t0, t1 in self.outages:
            if not t1 > t0:
                raise ValueError("outage interval must satisfy t1 > t0")


@dataclass
class LinkCounters:
    sent: int = 0
    delivered: int = 0
    lost: int = 0
    corrupted: int = 0
    duplicated: int = 0
    dropped_queue: int = 0
    dropped_outage: int = 0
    fragments: int = 0
    bytes_tx: int = 0


@dataclass
class _Datagram:
    src: str
    dst: str
    payload: bytes
    wire: bytes
    lost: bool
    corrupt: bool
    dup: bool
    dead: bool = False


@dataclass
class _Fragment:
    datagram: _Datagram
    size: int
    last: bool
    enq_s: float


class LinkEmulator:
    """One bidirectional link between two named ends."""

    def __init__(self, end_a: str, end_b: str, config: LinkConfig | None = None) -> None:
        if not end_a or not end_b or end_a == end_b:
            raise ValueError("a link needs two distinct, non-empty end names")
        self.ends = frozenset((end_a, end_b))
        self.config = config if config is not None else LinkConfig()
        self.counters = LinkCounters()
        # Simulation RNG only. Cryptographic randomness is never drawn from here.
        self._rng = random.Random(self.config.seed)
        self._queues: dict[str, deque[_Fragment]] = {name: deque() for name in CLASSES}
        self._outages: list[tuple[float, float]] = list(self.config.outages)
        self._tx_free_s = 0.0
        self._inflight: list[tuple[float, int, str, str, bytes, bool]] = []
        self._tie = 0
        # Sends must be monotonic and never earlier than the last delivery call;
        # deliveries must be monotonic. The transmitter may lag behind sends, so
        # a deliver() call can resolve a backlog at an earlier time than the
        # latest send.
        self._last_send_s = 0.0
        self._last_deliver_s = 0.0

    # ------------------------------------------------------------------ #
    # Configuration helpers
    # ------------------------------------------------------------------ #

    def add_outage(self, t0_s: float, t1_s: float) -> None:
        if not t1_s > t0_s:
            raise ValueError("outage interval must satisfy t1 > t0")
        self._outages.append((t0_s, t1_s))

    def in_outage(self, t_s: float) -> bool:
        return any(t0 <= t_s < t1 for t0, t1 in self._outages)

    def queued(self, klass: str | None = None) -> int:
        if klass is None:
            return sum(len(q) for q in self._queues.values())
        return len(self._queues[_check_class(klass)])

    # ------------------------------------------------------------------ #
    # Clock-driven API
    # ------------------------------------------------------------------ #

    def send(
        self,
        src: str,
        dst: str,
        payload: bytes,
        now_s: float,
        klass: str = "video",
    ) -> None:
        """Offer one datagram to the link at simulated time ``now_s``.

        ``klass`` defaults to ``"video"`` (lowest priority) so that traffic is
        never promoted to control priority by accident.
        """

        if now_s < self._last_send_s or now_s < self._last_deliver_s:
            raise ValueError(
                f"send at {now_s} is before earlier simulated time "
                f"(last send {self._last_send_s}, last deliver {self._last_deliver_s})"
            )
        self._last_send_s = now_s
        if frozenset((src, dst)) != self.ends or src == dst:
            raise ValueError(f"{src}->{dst} is not an end pair of this link")
        _check_class(klass)
        if not isinstance(payload, (bytes, bytearray)):
            raise TypeError("payload must be bytes")
        data = bytes(payload)
        counters = self.counters
        counters.sent += 1

        if self.in_outage(now_s):
            counters.dropped_outage += 1
            return

        cfg = self.config
        chunks = _split(data, cfg.mtu_bytes)
        queue = self._queues[klass]
        if len(queue) + len(chunks) > cfg.max_queue:
            counters.dropped_queue += 1
            return

        # Fixed draw order so the RNG stream is reproducible for a given call sequence.
        lost = False
        for _ in chunks:
            if self._rng.random() < cfg.loss_prob:
                lost = True
        corrupt_draw = self._rng.random()
        dup_draw = self._rng.random()
        corrupt = (not lost) and bool(data) and corrupt_draw < cfg.corrupt_prob
        dup = (not lost) and dup_draw < cfg.duplicate_prob
        wire = data
        if corrupt:
            index = self._rng.randrange(len(data))
            mask = self._rng.randrange(1, 256)
            mutable = bytearray(data)
            mutable[index] ^= mask
            wire = bytes(mutable)

        datagram = _Datagram(
            src=src,
            dst=dst,
            payload=data,
            wire=wire,
            lost=lost,
            corrupt=corrupt,
            dup=dup,
        )
        counters.fragments += len(chunks)
        if lost:
            counters.lost += 1
        for index, chunk in enumerate(chunks):
            queue.append(
                _Fragment(
                    datagram=datagram,
                    size=len(chunk),
                    last=index == len(chunks) - 1,
                    enq_s=now_s,
                )
            )

    def deliver(self, now_s: float) -> list[tuple[str, str, bytes, float]]:
        """Advance the transmitter to ``now_s`` and return copies that arrived.

        Returns ``(src, dst, payload, t_deliver)`` tuples ordered by arrival time,
        ties broken by enqueue order.
        """

        if now_s < self._last_deliver_s:
            raise ValueError(f"simulated time went backwards: {now_s} < {self._last_deliver_s}")
        self._last_deliver_s = now_s
        self._advance(now_s)
        out: list[tuple[str, str, bytes, float]] = []
        while self._inflight and self._inflight[0][0] <= now_s:
            arrival, _tie, src, dst, data, corrupt = heapq.heappop(self._inflight)
            self.counters.delivered += 1
            if corrupt:
                self.counters.corrupted += 1
            out.append((src, dst, data, arrival))
        return out

    def next_event_s(self) -> float | None:
        """Earliest simulated time at which ``deliver`` would do something."""

        candidates: list[float] = []
        if self._inflight:
            candidates.append(self._inflight[0][0])
        heads = [queue[0].enq_s for queue in self._queues.values() if queue]
        if heads:
            candidates.append(max(self._tx_free_s, min(heads)))
        return min(candidates) if candidates else None

    # ------------------------------------------------------------------ #
    # Internals
    # ------------------------------------------------------------------ #

    def _advance(self, now_s: float) -> None:
        while True:
            heads = [queue[0].enq_s for queue in self._queues.values() if queue]
            if not heads:
                return
            start = max(self._tx_free_s, min(heads))
            if start > now_s:
                return
            klass = next(
                name
                for name in CLASSES
                if self._queues[name] and self._queues[name][0].enq_s <= start
            )
            fragment = self._queues[klass].popleft()
            datagram = fragment.datagram
            if datagram.dead:
                continue
            if self.in_outage(start):
                datagram.dead = True
                if not datagram.lost:
                    self.counters.dropped_outage += 1
                continue
            bandwidth = self.config.bandwidth_bps
            tx_time = 0.0 if math.isinf(bandwidth) else fragment.size * 8.0 / bandwidth
            finish = start + tx_time
            self._tx_free_s = finish
            self.counters.bytes_tx += fragment.size
            if fragment.last:
                self._schedule(datagram, finish)

    def _schedule(self, datagram: _Datagram, finish_s: float) -> None:
        if datagram.lost:
            return
        self._push(finish_s, datagram.src, datagram.dst, datagram.wire, datagram.corrupt)
        if datagram.dup:
            self.counters.duplicated += 1
            self._push(finish_s, datagram.src, datagram.dst, datagram.payload, False)

    def _push(self, finish_s: float, src: str, dst: str, data: bytes, corrupt: bool) -> None:
        cfg = self.config
        jitter = self._rng.uniform(0.0, cfg.jitter_s) if cfg.jitter_s > 0 else 0.0
        arrival = finish_s + cfg.delay_s + jitter
        self._tie += 1
        heapq.heappush(self._inflight, (arrival, self._tie, src, dst, data, corrupt))


def _check_class(klass: str) -> str:
    if klass not in CLASSES:
        raise ValueError(f"unknown priority class {klass!r}; expected one of {CLASSES}")
    return klass


def _split(data: bytes, mtu_bytes: int | None) -> list[bytes]:
    if mtu_bytes is None or len(data) <= mtu_bytes:
        return [data]
    return [data[i : i + mtu_bytes] for i in range(0, len(data), mtu_bytes)]
