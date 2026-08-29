"""Transport-neutral HIL datagram interface and in-memory test transport."""

from __future__ import annotations

from queue import Empty, Queue
from typing import Protocol


class Transport(Protocol):
    def send(self, data: bytes) -> None: ...
    def receive(self, timeout_s: float) -> bytes | None: ...
    def close(self) -> None: ...


class MemoryTransport:
    def __init__(self, incoming: Queue[bytes], outgoing: Queue[bytes]) -> None:
        self._incoming, self._outgoing = incoming, outgoing
        self.closed = False

    def send(self, data: bytes) -> None:
        if self.closed or type(data) is not bytes:
            raise RuntimeError("memory transport is closed or data is invalid")
        self._outgoing.put(data)

    def receive(self, timeout_s: float) -> bytes | None:
        if self.closed:
            raise RuntimeError("memory transport is closed")
        if type(timeout_s) not in (int, float) or type(timeout_s) is bool or timeout_s < 0.0:
            raise ValueError("timeout_s must be non-negative numeric")
        try:
            return self._incoming.get(timeout=float(timeout_s))
        except Empty:
            return None

    def close(self) -> None:
        self.closed = True


def memory_transport_pair() -> tuple[MemoryTransport, MemoryTransport]:
    first_to_second: Queue[bytes] = Queue()
    second_to_first: Queue[bytes] = Queue()
    return (
        MemoryTransport(second_to_first, first_to_second),
        MemoryTransport(first_to_second, second_to_first),
    )
