"""Named-node mesh topology, static routing and a clock-driven network loop.

Roles: ``drone`` and ``ground`` are endpoints that may hold keys; ``relay`` only
forwards. A relay has no endpoint object attached, so it cannot run VAJRA code.

Routing uses a small cleartext shim in front of each payload::

    b"SMH1" | ttl(1) | klass(1) | len(src)(1) src | len(dst)(1) dst | payload

The shim carries end-to-end source and destination names, so a relay can route
without touching the payload. That leaks the traffic's endpoints to anyone on
the path. VAJRA's mesh handshake deliberately keeps node IDs off the air, but this
shim is simulator-level routing metadata and does not inherit that property.

Relays forward at the inbound delivery time. The event loop jumps to exact event
times, so the forwarding time equals the arrival time.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Protocol

from .link import CLASSES, LinkConfig, LinkEmulator

ROLES: tuple[str, ...] = ("drone", "ground", "relay")
DEFAULT_TTL = 8
SHIM_MAGIC = b"SMH1"
_KLASS_CODE = {name: index for index, name in enumerate(CLASSES)}
_CODE_KLASS = {index: name for name, index in _KLASS_CODE.items()}


class MeshError(ValueError):
    """Malformed mesh frame or invalid topology operation."""


class NoRouteError(MeshError):
    """No static route is installed from a node toward a destination."""


class Endpoint(Protocol):
    name: str

    def on_message(self, net: "Network", origin: str, payload: bytes, t_s: float) -> None:
        """Handle one end-to-end payload. Responses go out through ``net.inject``."""


def encode_shim(src: str, dst: str, ttl: int, klass: str, payload: bytes) -> bytes:
    source = src.encode("ascii")
    target = dst.encode("ascii")
    if len(source) > 255 or len(target) > 255:
        raise MeshError("node names must be at most 255 bytes")
    if not 0 <= ttl <= 255:
        raise MeshError("ttl out of range")
    header = (
        SHIM_MAGIC
        + bytes((ttl, _KLASS_CODE[klass], len(source)))
        + source
        + bytes((len(target),))
        + target
    )
    return header + payload


def decode_shim(wire: bytes) -> tuple[str, str, int, str, bytes]:
    if len(wire) < len(SHIM_MAGIC) + 3 or wire[:4] != SHIM_MAGIC:
        raise MeshError("not a mesh frame")
    ttl, klass_code, src_len = wire[4], wire[5], wire[6]
    offset = 7
    if klass_code not in _CODE_KLASS or len(wire) < offset + src_len + 1:
        raise MeshError("mesh frame header is truncated")
    source = wire[offset : offset + src_len].decode("ascii")
    offset += src_len
    dst_len = wire[offset]
    offset += 1
    if len(wire) < offset + dst_len:
        raise MeshError("mesh frame header is truncated")
    target = wire[offset : offset + dst_len].decode("ascii")
    offset += dst_len
    return source, target, ttl, _CODE_KLASS[klass_code], wire[offset:]


@dataclass
class Topology:
    """Named nodes, point-to-point links and a static next-hop table."""

    _roles: dict[str, str] = field(default_factory=dict)
    _links: dict[frozenset, LinkEmulator] = field(default_factory=dict)
    _link_order: list[LinkEmulator] = field(default_factory=list)
    _routes: dict[tuple[str, str], str] = field(default_factory=dict)

    def add_node(self, name: str, role: str) -> None:
        if role not in ROLES:
            raise MeshError(f"role must be one of {ROLES}")
        if not name or not name.isascii() or name in self._roles:
            raise MeshError(f"invalid or duplicate node name {name!r}")
        self._roles[name] = role

    def role(self, name: str) -> str:
        try:
            return self._roles[name]
        except KeyError as error:
            raise MeshError(f"unknown node {name!r}") from error

    def add_link(self, a: str, b: str, config: LinkConfig | None = None) -> LinkEmulator:
        self.role(a)
        self.role(b)
        key = frozenset((a, b))
        if key in self._links:
            raise MeshError(f"link {a}-{b} already exists")
        link = LinkEmulator(a, b, config)
        self._links[key] = link
        self._link_order.append(link)
        return link

    def link(self, a: str, b: str) -> LinkEmulator:
        try:
            return self._links[frozenset((a, b))]
        except KeyError as error:
            raise MeshError(f"no link between {a} and {b}") from error

    def set_route(self, src: str, dst: str, path: list[str]) -> None:
        """Install next hops so traffic from ``src`` to ``dst`` follows ``path``.

        Routes are one-directional. Install the reverse path separately.
        Intermediate nodes must be relays.
        """

        if len(path) < 2 or path[0] != src or path[-1] != dst or len(set(path)) != len(path):
            raise MeshError("path must start at src, end at dst, and not repeat nodes")
        for hop in path[1:-1]:
            if self.role(hop) != "relay":
                raise MeshError(f"intermediate node {hop!r} must be a relay")
        for here, there in zip(path, path[1:]):
            self.link(here, there)
        for here, there in zip(path, path[1:]):
            self._routes[(here, dst)] = there

    def next_hop(self, at: str, dst: str) -> str:
        try:
            return self._routes[(at, dst)]
        except KeyError as error:
            raise NoRouteError(f"no route from {at} to {dst}") from error

    def partition(self, a: str, b: str, t0_s: float, t1_s: float) -> None:
        self.link(a, b).add_outage(t0_s, t1_s)

    def send_hop(self, src: str, dst: str, wire: bytes, now_s: float, klass: str) -> None:
        self.link(src, dst).send(src, dst, wire, now_s, klass)

    def deliver(self, now_s: float) -> list[tuple[str, str, bytes, float]]:
        ready: list[tuple[float, int, tuple[str, str, bytes, float]]] = []
        for index, link in enumerate(self._link_order):
            for item in link.deliver(now_s):
                ready.append((item[3], index, item))
        ready.sort(key=lambda entry: (entry[0], entry[1]))
        return [item for _t, _index, item in ready]

    def next_event_s(self) -> float | None:
        times = [t for t in (link.next_event_s() for link in self._link_order) if t is not None]
        return min(times) if times else None

    def byte_counters(self) -> int:
        return sum(link.counters.bytes_tx for link in self._link_order)


class Network:
    """Event loop that moves end-to-end payloads through a topology."""

    def __init__(self, topology: Topology) -> None:
        self.topology = topology
        self.now = 0.0
        self._endpoints: dict[str, Endpoint] = {}
        self.forwarded = 0
        self.dropped_no_route = 0
        self.dropped_ttl = 0
        self.dropped_malformed = 0

    def attach(self, endpoint: Endpoint) -> None:
        role = self.topology.role(endpoint.name)
        if role == "relay":
            raise MeshError("relays cannot host endpoints; they only forward")
        if endpoint.name in self._endpoints:
            raise MeshError(f"endpoint {endpoint.name!r} already attached")
        self._endpoints[endpoint.name] = endpoint

    def has_endpoint(self, name: str) -> bool:
        return name in self._endpoints

    def inject(self, src: str, dst: str, payload: bytes, klass: str = "control") -> None:
        """Send an end-to-end payload from an attached endpoint at ``self.now``."""

        if src not in self._endpoints:
            raise MeshError(f"{src!r} has no endpoint; only endpoints originate traffic")
        if src == dst:
            raise MeshError("cannot send to self")
        next_hop = self.topology.next_hop(src, dst)
        wire = encode_shim(src, dst, DEFAULT_TTL, klass, bytes(payload))
        self.topology.send_hop(src, next_hop, wire, self.now, klass)

    def run_until(self, t_end_s: float) -> None:
        """Process every event up to and including ``t_end_s``, then set the clock."""

        if t_end_s < self.now:
            raise MeshError("cannot run backwards in time")
        while True:
            next_time = self.topology.next_event_s()
            if next_time is None or next_time > t_end_s:
                break
            self.now = max(self.now, next_time)
            for hop_src, hop_dst, wire, t_s in self.topology.deliver(self.now):
                self._on_hop(hop_dst, wire, t_s)
        self.now = t_end_s

    def _on_hop(self, at: str, wire: bytes, t_s: float) -> None:
        try:
            src, dst, ttl, klass, payload = decode_shim(wire)
        except (MeshError, UnicodeDecodeError):
            self.dropped_malformed += 1
            return
        if dst == at:
            endpoint = self._endpoints.get(at)
            if endpoint is not None:
                endpoint.on_message(self, src, payload, t_s)
            return
        if ttl <= 1:
            self.dropped_ttl += 1
            return
        try:
            next_hop = self.topology.next_hop(at, dst)
        except NoRouteError:
            self.dropped_no_route += 1
            return
        self.forwarded += 1
        self.topology.send_hop(at, next_hop, encode_shim(src, dst, ttl - 1, klass, payload), self.now, klass)
