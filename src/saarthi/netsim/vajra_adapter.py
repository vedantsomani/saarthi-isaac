"""Adapter that runs the real VAJRA mesh implementation over the simulated mesh.

VAJRA is an external source tree and is never copied or vendored. Its location
comes from ``SAARTHI_VAJRA_PATH`` and falls back to ``DEFAULT_VAJRA_PATH``. If it
cannot be imported, ``vajra_status()`` reports BLOCKED and nothing here raises at
import time.

What runs where
---------------
* Keys and configs: ``vajra.mesh_config.create_pair_configs``,
  ``write_mesh_config`` (passphrase-sealed) and ``load_mesh_config``. Files are
  written only under a caller-supplied temp directory outside this repository.
* Initiator (ground): ``vajra.mesh_session.MeshControllerHandshake``, with the
  transport steps that ``vajra.controller.establish_mesh_session`` performs
  (INIT, RETRY cookie, fragment, ``Reassembler``). That function uses sockets and
  wall-clock timeouts, so this module reimplements the same steps on the
  simulated clock. The retransmit timer is adapter code, not VAJRA code.
* Responder (drone): ``vajra.node.NodeService(mode="mesh")`` via
  ``process_packet``. VAJRA swallows exceptions there, so rejections are captured
  from its ``vajra.node`` debug log.
* Telemetry (drone to ground) has no NodeService API. The drone seals with
  ``service.active.channel.seal(MSG_TELEMETRY, ...)`` and the ground opens with the
  channel returned by ``MeshControllerHandshake.receive_ready``. This is the closest
  VAJRA usage, not a tested VAJRA path.

Timing
------
The simulated clock drives the link and the retransmit timer only. VAJRA's own
timers (cookie epochs, reassembly TTL, handshake context TTL, per-source rate
limiter) read the host clock, so they do not follow simulated time.

Host timings use ``time.perf_counter_ns`` around VAJRA calls only. They are a
single-thread host measurement, not an STM32 measurement.
"""

from __future__ import annotations

import logging
import os
import sys
import time
from dataclasses import dataclass, field
from pathlib import Path
from types import SimpleNamespace

from .link import LinkConfig
from .mesh import Network, Topology

VAJRA_PATH_ENV = "SAARTHI_VAJRA_PATH"
_REPO_ROOT = Path(__file__).resolve().parents[3]


def _default_vajra_path() -> Path:
    """Machine-specific location: env var, else git-ignored configs/local/paths.yaml (key `vajra`)."""
    local = _REPO_ROOT / "configs" / "local" / "paths.yaml"
    if local.is_file():
        try:
            import yaml
            value = (yaml.safe_load(local.read_text(encoding="utf-8")) or {}).get("vajra")
            if value:
                return Path(value)
        except Exception:
            pass
    return _REPO_ROOT.parent / "Vajra"


DEFAULT_VAJRA_PATH = _default_vajra_path()
# Protects throwaway test identities only. It is not a deployment secret.
_TEST_PASSPHRASE = "saarthi-netsim-ephemeral-test-identities"
_REQUIRED_MODULES = (
    "vajra.mesh_config",
    "vajra.mesh_session",
    "vajra.mesh_transport",
    "vajra.messages",
    "vajra.node",
    "vajra.protocol",
)

GROUND = "ground"
DRONE = "drone"
RELAY = "relay"
_ADDRESSES = {GROUND: ("10.77.0.1", 7000), DRONE: ("10.77.0.2", 7000)}
RTO_S = 0.25          # adapter retransmit timeout (simulated seconds)
MAX_RETRANSMITS = 20
POLL_S = 0.01         # event-loop polling step while waiting on a timer


class VajraBlockedError(RuntimeError):
    """VAJRA cannot be imported, so the mesh integration cannot run."""


@dataclass(frozen=True)
class VajraStatus:
    available: bool
    path: str
    reason: str


_status_cache: VajraStatus | None = None
_loaded: SimpleNamespace | None = None


def _is_under(path: str | Path, root: Path) -> bool:
    try:
        Path(path).resolve().relative_to(root.resolve())
    except (ValueError, OSError):
        return False
    return True


def probe_vajra(path: str | Path | None = None) -> VajraStatus:
    """Try to import VAJRA from ``path`` (default: env var, then the default path)."""

    if path is None:
        raw = os.environ.get(VAJRA_PATH_ENV, "").strip()
        path = Path(raw) if raw else DEFAULT_VAJRA_PATH
    root = Path(path)
    if not root.is_dir():
        return VajraStatus(False, str(root), f"BLOCKED: VAJRA source not found at {root} (set {VAJRA_PATH_ENV})")
    if not (root / "vajra" / "__init__.py").is_file():
        return VajraStatus(False, str(root), f"BLOCKED: no 'vajra' package under {root}")

    previous = sys.modules.get("vajra")
    if previous is not None and not _is_under(getattr(previous, "__file__", "") or "", root):
        return VajraStatus(
            False,
            str(root),
            "BLOCKED: a different 'vajra' package is already imported from "
            f"{getattr(previous, '__file__', '?')}",
        )

    import importlib

    previous_bytecode = sys.dont_write_bytecode
    sys.dont_write_bytecode = True  # never write .pyc files into the VAJRA tree
    try:
        root_text = str(root.resolve())
        if root_text not in sys.path:
            sys.path.insert(0, root_text)
        for name in _REQUIRED_MODULES:
            importlib.import_module(name)
    except Exception as error:  # noqa: BLE001 - any import failure means BLOCKED
        return VajraStatus(False, str(root), f"BLOCKED: VAJRA import failed: {type(error).__name__}: {error}")
    finally:
        sys.dont_write_bytecode = previous_bytecode

    loaded_file = getattr(sys.modules["vajra"], "__file__", "") or ""
    if not _is_under(loaded_file, root):
        return VajraStatus(False, str(root), f"BLOCKED: 'vajra' resolved to {loaded_file}, not {root}")
    return VajraStatus(True, str(root), "available")


def vajra_status() -> VajraStatus:
    global _status_cache
    if _status_cache is None:
        _status_cache = probe_vajra()
    return _status_cache


def _vajra() -> SimpleNamespace:
    global _loaded
    status = vajra_status()
    if not status.available:
        raise VajraBlockedError(status.reason)
    if _loaded is None:
        import vajra.messages as messages
        import vajra.mesh_config as mesh_config
        import vajra.mesh_session as mesh_session
        import vajra.mesh_transport as mesh_transport
        import vajra.node as node
        import vajra.protocol as protocol

        _loaded = SimpleNamespace(
            messages=messages,
            mesh_config=mesh_config,
            mesh_session=mesh_session,
            mesh_transport=mesh_transport,
            node=node,
            protocol=protocol,
        )
    return _loaded


def _addr_of(name: str) -> tuple[str, int]:
    try:
        return _ADDRESSES[name]
    except KeyError as error:
        raise ValueError(f"no VAJRA address configured for {name!r}") from error


def classify_rejection(reason: str) -> str:
    text = reason.lower()
    if "replayed" in text or "stale" in text:
        return "replay"
    if "authentication failed" in text:
        return "tag"
    if any(s in text for s in ("mac mismatch", "did not authenticate", "ml-dsa", "ml-kem", "x25519", "mesh hello", "mesh response", "handshake")):
        return "handshake"
    return "other"


# ---------------------------------------------------------------------- #
# Identities and topologies
# ---------------------------------------------------------------------- #


@dataclass(frozen=True)
class MeshIdentities:
    ground: object  # vajra.mesh_config.MeshConfig
    drone: object


def make_identities(directory: str | Path) -> MeshIdentities:
    """Generate a fresh pair of VAJRA identities and round-trip them through disk.

    Files are written under ``directory``, which must be outside this repository.
    """

    v = _vajra()
    target = Path(directory).resolve()
    if _is_under(target, _REPO_ROOT):
        raise ValueError("refusing to write VAJRA key material inside the repository")
    target.mkdir(parents=True, exist_ok=True)
    ground_config, drone_config = v.mesh_config.create_pair_configs(GROUND, DRONE)
    ground_path = target / "ground.mesh.json"
    drone_path = target / "drone.mesh.json"
    v.mesh_config.write_mesh_config(ground_path, ground_config, passphrase=_TEST_PASSPHRASE)
    v.mesh_config.write_mesh_config(drone_path, drone_config, passphrase=_TEST_PASSPHRASE)
    return MeshIdentities(
        ground=v.mesh_config.load_mesh_config(ground_path, passphrase=_TEST_PASSPHRASE),
        drone=v.mesh_config.load_mesh_config(drone_path, passphrase=_TEST_PASSPHRASE),
    )


def pair_topology(config: LinkConfig | None = None) -> Topology:
    topology = Topology()
    topology.add_node(GROUND, "ground")
    topology.add_node(DRONE, "drone")
    topology.add_link(GROUND, DRONE, config)
    topology.set_route(GROUND, DRONE, [GROUND, DRONE])
    topology.set_route(DRONE, GROUND, [DRONE, GROUND])
    return topology


def relay_topology(first: LinkConfig | None = None, second: LinkConfig | None = None) -> Topology:
    """ground -- relay -- drone. The relay holds no VAJRA objects and no keys."""

    topology = Topology()
    topology.add_node(GROUND, "ground")
    topology.add_node(RELAY, "relay")
    topology.add_node(DRONE, "drone")
    topology.add_link(GROUND, RELAY, first)
    topology.add_link(RELAY, DRONE, second)
    topology.set_route(GROUND, DRONE, [GROUND, RELAY, DRONE])
    topology.set_route(DRONE, GROUND, [DRONE, RELAY, GROUND])
    return topology


# ---------------------------------------------------------------------- #
# Results
# ---------------------------------------------------------------------- #


@dataclass(frozen=True)
class RejectionEvent:
    t_s: float
    side: str    # "drone" or "ground"
    kind: str    # "replay" | "tag" | "handshake" | "other"
    reason: str


@dataclass(frozen=True)
class HandshakeResult:
    ok: bool
    sim_time_s: float | None
    host_time_s: float
    retransmits: int
    vajra_bytes_ground: int
    vajra_bytes_drone: int
    hop_bytes: int
    reason: str = ""


@dataclass(frozen=True)
class CommandResult:
    command_id: str
    acked: bool
    latency_s: float | None
    sends: int
    packet_bytes: int
    hop_bytes: int


# ---------------------------------------------------------------------- #
# Endpoints
# ---------------------------------------------------------------------- #


class _DroneLogCapture(logging.Handler):
    """Turns VAJRA NodeService drop logs into rejection events.

    Only the ``vajra.node`` logger is used. The same drop is also logged by
    ``vajra.protocol`` and ``vajra.mesh_session``, and recording those too would
    count one drop several times.
    """

    def __init__(self, mesh: "VajraMesh") -> None:
        super().__init__(level=logging.DEBUG)
        self._mesh = mesh

    def emit(self, record: logging.LogRecord) -> None:
        message = record.getMessage()
        if not message.startswith("dropping invalid packet"):
            return
        self._mesh.record("drone", message.split(": ", 1)[-1])


class _DroneEndpoint:
    name = DRONE

    def __init__(self, mesh: "VajraMesh", config: object) -> None:
        self._mesh = mesh
        self.commands: list[dict[str, str]] = []
        started = time.perf_counter_ns()
        self.service = mesh.v.node.NodeService(
            mode="mesh",
            master_key=None,
            mesh_config=config,
            on_command=self.commands.append,
        )
        mesh.host_ns += time.perf_counter_ns() - started

    def on_message(self, net: Network, origin: str, payload: bytes, t_s: float) -> None:
        started = time.perf_counter_ns()
        responses = self.service.process_packet(payload, _addr_of(origin))
        self._mesh.host_ns += time.perf_counter_ns() - started
        for datagram in responses:
            self._mesh.send(DRONE, origin, datagram, klass="control")


class _GroundEndpoint:
    """Initiator and ground-side channel holder, driven on the simulated clock."""

    name = GROUND

    def __init__(self, mesh: "VajraMesh", config: object) -> None:
        self._mesh = mesh
        self._config = config
        self.magic = mesh.v.mesh_transport.derive_transport_magic(config.network_id)
        self.state = "idle"
        self.hs = None
        self.channel = None
        self.session_id: bytes | None = None
        self.cookie: bytes | None = None
        self.reassembler = None
        self.deadline: float | None = None
        self.retries = 0
        self.total_retransmits = 0
        self.started_at = 0.0
        self.completed_at: float | None = None
        self.failure = ""
        self.acks: dict[str, float] = {}
        self.telemetry: list[bytes] = []
        self._response: bytes | None = None
        self._confirm: bytes | None = None
        self._seq = 0

    # -- handshake -------------------------------------------------------- #

    def start(self, now_s: float) -> None:
        v = self._mesh.v
        started = time.perf_counter_ns()
        self.hs = v.mesh_session.MeshControllerHandshake(self._config, DRONE)
        self.session_id = self.hs.session_id
        self.reassembler = v.mesh_transport.Reassembler()
        self.channel = None
        self.cookie = None
        self.state = "init"
        self.retries = 0
        self.started_at = now_s
        self.completed_at = None
        self.failure = ""
        self._mesh.host_ns += time.perf_counter_ns() - started
        self._send_init(now_s)

    def _send_init(self, now_s: float) -> None:
        packet = self._mesh.v.mesh_transport.build_init(self.magic, self.session_id)
        self._mesh.send(GROUND, DRONE, packet, klass="control")
        self.deadline = now_s + RTO_S

    def _send_frame(self, frame: bytes, now_s: float) -> None:
        v = self._mesh.v
        started = time.perf_counter_ns()
        pieces = v.mesh_transport.fragment(self.magic, self.session_id, self.cookie, v.mesh_transport.new_msg_id(), frame)
        self._mesh.host_ns += time.perf_counter_ns() - started
        for piece in pieces:
            self._mesh.send(GROUND, DRONE, piece, klass="control")
        self.deadline = now_s + RTO_S

    def check_timeout(self, now_s: float) -> None:
        if self.state in ("idle", "complete", "failed") or self.deadline is None or now_s < self.deadline:
            return
        self.retries += 1
        self.total_retransmits += 1
        if self.retries > MAX_RETRANSMITS:
            self.state = "failed"
            self.failure = f"no progress after {MAX_RETRANSMITS} retransmits"
            return
        if self.state == "init":
            self._send_init(now_s)
        elif self.state == "hello":
            self._send_frame(self.hs.hello, now_s)
        elif self.state == "confirm":
            self._send_frame(self._confirm, now_s)

    # -- inbound ---------------------------------------------------------- #

    def on_message(self, net: Network, origin: str, payload: bytes, t_s: float) -> None:
        if origin != DRONE:
            return
        v = self._mesh.v
        if v.mesh_transport.is_transport_packet(payload, self.magic):
            if self.state in ("init", "hello", "confirm"):
                self._on_transport(payload, t_s)
            return
        if self.channel is not None:
            self._on_application(payload, t_s)

    def _on_transport(self, payload: bytes, t_s: float) -> None:
        v = self._mesh.v
        mt = v.mesh_transport
        try:
            header = mt.peek_transport(payload, self.magic)
        except mt.TransportError:
            return
        if header.session_id != self.session_id:
            return
        if header.ptype == mt.PTYPE_RETRY:
            if self.state != "init":
                return
            try:
                _session, cookie = mt.parse_retry(payload, self.magic)
            except mt.TransportError:
                return
            self.cookie = cookie
            self.state = "hello"
            self.retries = 0
            self._send_frame(self.hs.hello, t_s)
        elif header.ptype == mt.PTYPE_FRAGMENT:
            if self.state not in ("hello", "confirm"):
                return
            try:
                parsed = mt.parse_fragment(payload, self.magic)
                frame = self.reassembler.offer(_addr_of(DRONE), parsed)
            except mt.TransportError:
                return
            if frame is not None:
                self._on_frame(frame, t_s)

    def _on_frame(self, frame: bytes, t_s: float) -> None:
        v = self._mesh.v
        if self.state == "hello":
            started = time.perf_counter_ns()
            try:
                confirm = self.hs.receive_response(frame)
            except v.mesh_session.MeshHandshakeRejectedError as error:
                self._mesh.record("ground", str(error))
                return
            finally:
                self._mesh.host_ns += time.perf_counter_ns() - started
            self._response = frame
            self._confirm = confirm
            self.state = "confirm"
            self.retries = 0
            self._send_frame(confirm, t_s)
        elif self.state == "confirm":
            if frame == self._response:
                return  # duplicate RESPONSE from a retransmitted HELLO
            started = time.perf_counter_ns()
            try:
                self.channel = self.hs.receive_ready(frame)
            except v.mesh_session.MeshHandshakeRejectedError as error:
                self._mesh.record("ground", str(error))
                return
            finally:
                self._mesh.host_ns += time.perf_counter_ns() - started
            self.state = "complete"
            self.completed_at = t_s
            self.deadline = None

    def _on_application(self, payload: bytes, t_s: float) -> None:
        v = self._mesh.v
        p = v.protocol
        started = time.perf_counter_ns()
        try:
            message_type, _counter, plaintext = self.channel.open(payload, {p.MSG_ACK, p.MSG_TELEMETRY})
        except p.PacketRejectedError as error:
            self._mesh.host_ns += time.perf_counter_ns() - started
            self._mesh.record("ground", str(error))
            return
        if message_type == p.MSG_ACK:
            try:
                acknowledgement = v.messages.decode_acknowledgement(plaintext)
            except v.messages.MessageValidationError as error:
                self._mesh.host_ns += time.perf_counter_ns() - started
                self._mesh.record("ground", f"authenticated ACK rejected: {error}")
                return
            self._mesh.host_ns += time.perf_counter_ns() - started
            self.acks[acknowledgement["commandId"]] = t_s
        else:
            self._mesh.host_ns += time.perf_counter_ns() - started
            self.telemetry.append(plaintext)

    # -- outbound --------------------------------------------------------- #

    def seal_command(self, text: str) -> tuple[str, bytes]:
        v = self._mesh.v
        self._seq += 1
        command_id = f"cmd-{self._seq}"
        started = time.perf_counter_ns()
        packet = self.channel.seal(v.protocol.MSG_COMMAND, v.messages.encode_command(command_id=command_id, command=text))
        self._mesh.host_ns += time.perf_counter_ns() - started
        return command_id, packet


# ---------------------------------------------------------------------- #
# Harness
# ---------------------------------------------------------------------- #


class VajraMesh:
    """Ground and drone VAJRA endpoints attached to a simulated topology."""

    def __init__(self, identities: MeshIdentities, topology: Topology) -> None:
        self.v = _vajra()
        self.topology = topology
        self.net = Network(topology)
        self.events: list[RejectionEvent] = []
        self.host_ns = 0
        self.vajra_bytes_by_src = {GROUND: 0, DRONE: 0}
        self.ground = _GroundEndpoint(self, identities.ground)
        self.drone = _DroneEndpoint(self, identities.drone)
        self.net.attach(self.ground)
        self.net.attach(self.drone)
        self._handler = _DroneLogCapture(self)
        self._logger = logging.getLogger("vajra.node")
        self._saved_level = self._logger.level

    def __enter__(self) -> "VajraMesh":
        self._saved_level = self._logger.level
        self._logger.setLevel(logging.DEBUG)
        self._logger.addHandler(self._handler)
        return self

    def __exit__(self, *exc_info: object) -> None:
        self._logger.removeHandler(self._handler)
        self._logger.setLevel(self._saved_level)

    @property
    def now(self) -> float:
        return self.net.now

    def record(self, side: str, reason: str) -> None:
        self.events.append(RejectionEvent(self.net.now, side, classify_rejection(reason), reason))

    def send(self, src: str, dst: str, payload: bytes, klass: str = "control") -> None:
        self.vajra_bytes_by_src[src] += len(payload)
        self.net.inject(src, dst, payload, klass)

    def run_for(self, duration_s: float) -> None:
        self.net.run_until(self.net.now + duration_s)

    def handshake(self, timeout_s: float = 10.0) -> HandshakeResult:
        """Run a fresh VAJRA mesh handshake. Each call creates a new session."""

        ground, drone = self.ground, self.drone
        start = self.net.now
        host0 = self.host_ns
        bytes0 = dict(self.vajra_bytes_by_src)
        hop0 = self.topology.byte_counters()
        retransmits0 = ground.total_retransmits
        ground.start(start)
        deadline = start + timeout_s
        while ground.state not in ("complete", "failed") and self.net.now < deadline:
            self.net.run_until(min(deadline, self.net.now + POLL_S))
            ground.check_timeout(self.net.now)
        ok = ground.state == "complete" and drone.service.active is not None
        return HandshakeResult(
            ok=ok,
            sim_time_s=(ground.completed_at - start) if ok else None,
            host_time_s=(self.host_ns - host0) / 1e9,
            retransmits=ground.total_retransmits - retransmits0,
            vajra_bytes_ground=self.vajra_bytes_by_src[GROUND] - bytes0[GROUND],
            vajra_bytes_drone=self.vajra_bytes_by_src[DRONE] - bytes0[DRONE],
            hop_bytes=self.topology.byte_counters() - hop0,
            reason="" if ok else (ground.failure or "timed out before ready"),
        )

    def command(self, text: str, timeout_s: float = 2.0, rto_s: float = 0.2) -> CommandResult:
        """Send one authenticated command, retransmitting the same packet until acked."""

        if self.ground.channel is None:
            raise RuntimeError("no established session; call handshake() first")
        command_id, packet = self.ground.seal_command(text)
        start = self.net.now
        hop0 = self.topology.byte_counters()
        deadline = start + timeout_s
        next_tx = start
        sends = 0
        while command_id not in self.ground.acks and self.net.now < deadline:
            if self.net.now >= next_tx:
                self.send(GROUND, DRONE, packet, klass="control")
                sends += 1
                next_tx = self.net.now + rto_s
            self.net.run_until(min(deadline, next_tx, self.net.now + POLL_S))
        acked = command_id in self.ground.acks
        return CommandResult(
            command_id=command_id,
            acked=acked,
            latency_s=(self.ground.acks[command_id] - start) if acked else None,
            sends=sends,
            packet_bytes=len(packet),
            hop_bytes=self.topology.byte_counters() - hop0,
        )

    def seal_telemetry(self, payload: bytes) -> bytes:
        """Drone side: seal telemetry on the established channel (not sent yet)."""

        active = self.drone.service.active
        if active is None:
            raise RuntimeError("drone has no established session")
        started = time.perf_counter_ns()
        packet = active.channel.seal(self.v.protocol.MSG_TELEMETRY, payload)
        self.host_ns += time.perf_counter_ns() - started
        return packet

    def send_telemetry(self, payload: bytes) -> bytes:
        packet = self.seal_telemetry(payload)
        self.send(DRONE, GROUND, packet, klass="video")
        return packet

    def open_at_ground(self, packet: bytes) -> None:
        """Feed a packet to the ground channel directly (used for replay tests)."""

        started = time.perf_counter_ns()
        try:
            self.ground.channel.open(packet, {self.v.protocol.MSG_TELEMETRY})
        except self.v.protocol.PacketRejectedError as error:
            self.record("ground", str(error))
        finally:
            self.host_ns += time.perf_counter_ns() - started


# ---------------------------------------------------------------------- #
# Host benchmark (VAJRA calls only, no simulated link)
# ---------------------------------------------------------------------- #


def benchmark_host(handshakes: int = 5, messages: int = 2000, payload_bytes: int = 200, workdir: str | Path | None = None) -> dict:
    """Host Python measurement. This is not an STM32 measurement."""

    import tempfile

    if workdir is None:
        with tempfile.TemporaryDirectory(prefix="saarthi-vajra-bench-") as scratch:
            return benchmark_host(handshakes, messages, payload_bytes, workdir=scratch)
    identities = make_identities(Path(workdir) / "identities")
    handshake_host_s: list[float] = []
    handshake_wall_s: list[float] = []
    for _ in range(handshakes):
        with VajraMesh(identities, pair_topology(None)) as mesh:
            started = time.perf_counter_ns()
            result = mesh.handshake()
            handshake_wall_s.append((time.perf_counter_ns() - started) / 1e9)
            if not result.ok:
                raise RuntimeError(f"benchmark handshake failed: {result.reason}")
            handshake_host_s.append(result.host_time_s)
            channel_drone = mesh.drone.service.active.channel
            channel_ground = mesh.ground.channel

    payload = (b"telemetry-frame-" * 16)[:payload_bytes]
    seal_started = time.perf_counter_ns()
    packets = [channel_drone.seal(mesh.v.protocol.MSG_TELEMETRY, payload) for _ in range(messages)]
    seal_ns = time.perf_counter_ns() - seal_started
    open_started = time.perf_counter_ns()
    for packet in packets:
        channel_ground.open(packet, {mesh.v.protocol.MSG_TELEMETRY})
    open_ns = time.perf_counter_ns() - open_started
    command_packet = channel_ground.seal(
        mesh.v.protocol.MSG_COMMAND,
        mesh.v.messages.encode_command(command_id="cmd-bench", command="status"),
    )
    return {
        "label": "host (Intel Core Ultra 7 356H) Python measurement, not STM32",
        "handshake_host_s_min": min(handshake_host_s),
        "handshake_host_s_median": sorted(handshake_host_s)[len(handshake_host_s) // 2],
        "handshake_wall_s_median": sorted(handshake_wall_s)[len(handshake_wall_s) // 2],
        "handshake_runs": handshakes,
        "telemetry_payload_bytes": payload_bytes,
        "telemetry_packet_bytes": len(packets[0]),
        "telemetry_seal_per_s": messages / (seal_ns / 1e9),
        "telemetry_open_per_s": messages / (open_ns / 1e9),
        "telemetry_roundtrip_per_s": messages / ((seal_ns + open_ns) / 1e9),
        "telemetry_messages": messages,
        "framing_unpadded_bytes": 14 + 16 + 3,
        "command_packet_bytes": len(command_packet),
    }
