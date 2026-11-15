"""Integration tests: the real VAJRA mesh implementation over the simulated mesh.

Tests that need VAJRA skip with the BLOCKED reason from ``vajra_status()``.
Probe and BLOCKED-path tests run without VAJRA.
"""

from __future__ import annotations

import subprocess
import sys
from dataclasses import replace
from pathlib import Path

import pytest

from saarthi.netsim import vajra_adapter as va
from saarthi.netsim.link import LinkConfig
from saarthi.netsim.vajra_adapter import (
    DRONE,
    GROUND,
    RELAY,
    MeshIdentities,
    VajraBlockedError,
    VajraMesh,
    VajraStatus,
    make_identities,
    pair_topology,
    probe_vajra,
    relay_topology,
)

STATUS = va.vajra_status()
REPO_ROOT = Path(__file__).resolve().parents[2]
needs_vajra = pytest.mark.skipif(not STATUS.available, reason=STATUS.reason)


@pytest.fixture(scope="module")
def identities(tmp_path_factory) -> MeshIdentities:
    if not STATUS.available:
        pytest.skip(STATUS.reason)
    return make_identities(tmp_path_factory.mktemp("vajra-identities") / "ids")


def _link(seed: int, **kwargs) -> LinkConfig:
    return LinkConfig(delay_s=0.01, bandwidth_bps=1e6, seed=seed, **kwargs)


# --------------------------------------------------------------------------- #
# Probe and BLOCKED behaviour (no VAJRA required)
# --------------------------------------------------------------------------- #


def test_missing_source_directory_is_blocked_not_fatal(tmp_path: Path) -> None:
    status = probe_vajra(tmp_path / "does-not-exist")
    assert status.available is False
    assert status.reason.startswith("BLOCKED")
    assert va.VAJRA_PATH_ENV in status.reason


def test_directory_without_vajra_package_is_blocked(tmp_path: Path) -> None:
    status = probe_vajra(tmp_path)
    assert status.available is False
    assert "no 'vajra' package" in status.reason


def test_import_failure_is_reported_as_blocked_in_a_subprocess(tmp_path: Path) -> None:
    # A broken package is imported in a child process so it cannot poison this one.
    package = tmp_path / "vajra"
    package.mkdir()
    (package / "__init__.py").write_text("raise ImportError('broken on purpose')\n", encoding="ascii")
    code = (
        "from pathlib import Path;"
        "from saarthi.netsim.vajra_adapter import probe_vajra;"
        f"s = probe_vajra(Path(r'{tmp_path}'));"
        "print(s.available, s.reason)"
    )
    src = str(REPO_ROOT / "src")
    result = subprocess.run(
        [sys.executable, "-c", code],
        capture_output=True,
        text=True,
        env={"PYTHONPATH": src, "PYTHONDONTWRITEBYTECODE": "1", "SYSTEMROOT": _system_root()},
        timeout=120,
        check=True,
    )
    assert result.stdout.startswith("False BLOCKED: VAJRA import failed")


def _system_root() -> str:
    import os

    return os.environ.get("SYSTEMROOT", r"C:\Windows")


def test_env_var_selects_the_vajra_path(monkeypatch, tmp_path: Path) -> None:
    monkeypatch.setenv(va.VAJRA_PATH_ENV, str(tmp_path / "elsewhere"))
    status = probe_vajra()
    assert status.path == str(tmp_path / "elsewhere")
    assert status.available is False


def test_blocked_status_makes_key_generation_raise_not_crash(monkeypatch, tmp_path: Path) -> None:
    blocked = VajraStatus(False, "x", "BLOCKED: test")
    monkeypatch.setattr(va, "_status_cache", blocked)
    with pytest.raises(VajraBlockedError):
        make_identities(tmp_path / "ids")


def test_key_material_inside_the_repository_is_refused() -> None:
    if not STATUS.available:
        pytest.skip(STATUS.reason)
    with pytest.raises(ValueError):
        make_identities(REPO_ROOT / "netsim-must-not-exist")
    assert not (REPO_ROOT / "netsim-must-not-exist").exists()


# --------------------------------------------------------------------------- #
# Handshake and messaging over a two-node link
# --------------------------------------------------------------------------- #


@needs_vajra
def test_handshake_then_authenticated_command_round_trip(identities) -> None:
    with VajraMesh(identities, pair_topology(_link(seed=1))) as mesh:
        result = mesh.handshake()
        assert result.ok, result.reason
        assert 0.0 < result.sim_time_s < 2.0
        assert result.host_time_s > 0.0
        assert result.retransmits == 0

        command = mesh.command("status")
        assert command.acked
        assert command.sends == 1
        assert command.packet_bytes == _vajra_module().mesh_session.MESH_APP_PAD_TO
        assert mesh.drone.commands == [{"id": command.command_id, "command": "status"}]
        assert mesh.events == []


@needs_vajra
def test_telemetry_200_bytes_round_trip_and_framing_overhead(identities) -> None:
    v = _vajra_module()
    payload = bytes(range(200))
    with VajraMesh(identities, pair_topology(_link(seed=2))) as mesh:
        assert mesh.handshake().ok
        packet = mesh.send_telemetry(payload)
        mesh.run_for(0.2)
        assert mesh.ground.telemetry == [payload]
        # VAJRA pads opaque application packets to MESH_APP_PAD_TO. The fixed
        # framing is 14 B header + 16 B tag + 3 B inner header.
        assert len(packet) == v.mesh_session.MESH_APP_PAD_TO
        assert len(packet) - len(payload) == 56
        assert 14 + 16 + 3 == 33


@needs_vajra
def test_corrupted_ciphertext_is_rejected_and_genuine_packet_still_accepted(identities) -> None:
    with VajraMesh(identities, pair_topology(_link(seed=3))) as mesh:
        assert mesh.handshake().ok
        command_id, packet = mesh.ground.seal_command("status")
        damaged = bytearray(packet)
        damaged[20] ^= 0x01  # index >= 14 is ciphertext/tag, not the counter header
        mesh.send(GROUND, DRONE, bytes(damaged))
        mesh.run_for(0.2)

        assert mesh.drone.commands == []
        assert [event.kind for event in mesh.events] == ["tag"]
        assert "authentication failed" in mesh.events[0].reason

        mesh.send(GROUND, DRONE, packet)
        mesh.run_for(0.2)
        assert command_id in mesh.ground.acks
        assert [c["id"] for c in mesh.drone.commands] == [command_id]


@needs_vajra
def test_replayed_command_is_not_executed_again(identities) -> None:
    with VajraMesh(identities, pair_topology(_link(seed=4))) as mesh:
        assert mesh.handshake().ok
        _id1, first = mesh.ground.seal_command("first")
        _id2, second = mesh.ground.seal_command("second")
        mesh.send(GROUND, DRONE, first)
        mesh.run_for(0.2)
        mesh.send(GROUND, DRONE, second)
        mesh.run_for(0.2)
        assert [c["command"] for c in mesh.drone.commands] == ["first", "second"]

        # An older command is replayed: rejected by the strict receive counter.
        mesh.send(GROUND, DRONE, first)
        mesh.run_for(0.2)
        assert [c["command"] for c in mesh.drone.commands] == ["first", "second"]
        assert [e.kind for e in mesh.events] == ["replay"]

        # Replaying the most recent command makes VAJRA's node re-send its cached
        # ACK without executing the command again. The ground then sees that
        # duplicate ACK as a replay, which is expected: it is the same packet.
        mesh.send(GROUND, DRONE, second)
        mesh.run_for(0.2)
        assert [c["command"] for c in mesh.drone.commands] == ["first", "second"]
        assert [(e.side, e.kind) for e in mesh.events] == [("drone", "replay"), ("ground", "replay")]


@needs_vajra
def test_node_command_path_is_strict_so_a_reordered_command_is_rejected(identities) -> None:
    # VAJRA's node uses MemoryStrictReceiveCounter for commands. Unlike the
    # telemetry direction, it has no reorder window.
    with VajraMesh(identities, pair_topology(_link(seed=5))) as mesh:
        assert mesh.handshake().ok
        _id1, first = mesh.ground.seal_command("first")
        _id2, second = mesh.ground.seal_command("second")
        mesh.send(GROUND, DRONE, second)
        mesh.run_for(0.2)
        mesh.send(GROUND, DRONE, first)
        mesh.run_for(0.2)
        assert [c["command"] for c in mesh.drone.commands] == ["second"]
        assert [e.kind for e in mesh.events] == ["replay"]


@needs_vajra
def test_replayed_telemetry_is_rejected_at_ground(identities) -> None:
    with VajraMesh(identities, pair_topology(_link(seed=6))) as mesh:
        assert mesh.handshake().ok
        packet = mesh.send_telemetry(b"t" * 40)
        mesh.run_for(0.2)
        assert mesh.ground.telemetry == [b"t" * 40]
        mesh.send(DRONE, GROUND, packet, klass="video")
        mesh.run_for(0.2)
        assert mesh.ground.telemetry == [b"t" * 40]
        assert [(e.side, e.kind) for e in mesh.events] == [("ground", "replay")]


@needs_vajra
def test_handshake_with_mismatched_pairwise_psk_is_rejected(identities, tmp_path: Path) -> None:
    # Same mesh network id (so the transport tag matches), different PSK and
    # identity. The drone must fail the HELLO MAC and log it as a handshake reject.
    other = make_identities(tmp_path / "other")
    mixed = MeshIdentities(
        ground=identities.ground,
        drone=replace(other.drone, network_id=identities.ground.network_id),
    )
    with VajraMesh(mixed, pair_topology(_link(seed=7))) as mesh:
        result = mesh.handshake(timeout_s=1.5)
        assert not result.ok
        assert result.retransmits > 0
        assert mesh.drone.service.active is None
        assert any(e.side == "drone" and e.kind == "handshake" for e in mesh.events)


@needs_vajra
def test_network_id_mismatch_is_silently_dropped_by_the_transport_tag(identities, tmp_path: Path) -> None:
    # Different mesh network id means a different on-air transport tag. VAJRA's
    # node ignores such datagrams before any parsing, so nothing is logged.
    other = make_identities(tmp_path / "other")
    mixed = MeshIdentities(ground=identities.ground, drone=other.drone)
    with VajraMesh(mixed, pair_topology(_link(seed=16))) as mesh:
        result = mesh.handshake(timeout_s=1.0)
        assert not result.ok
        assert mesh.drone.service.active is None
        assert mesh.events == []


# --------------------------------------------------------------------------- #
# Relay, loss, fragmentation
# --------------------------------------------------------------------------- #


@needs_vajra
def test_handshake_and_messaging_through_a_keyless_relay(identities) -> None:
    topology = relay_topology(_link(seed=8), _link(seed=9))
    with VajraMesh(identities, topology) as mesh:
        assert not mesh.net.has_endpoint(RELAY)  # the relay runs no VAJRA code
        assert topology.role(RELAY) == "relay"

        result = mesh.handshake()
        assert result.ok, result.reason
        assert result.hop_bytes >= 2 * (result.vajra_bytes_ground + result.vajra_bytes_drone)

        command = mesh.command("status")
        assert command.acked
        mesh.send_telemetry(b"relayed telemetry")
        mesh.run_for(0.5)
        assert mesh.ground.telemetry == [b"relayed telemetry"]
        assert mesh.net.forwarded > 0
        assert mesh.events == []


@needs_vajra
def test_handshake_survives_link_level_fragmentation(identities) -> None:
    with VajraMesh(identities, pair_topology(_link(seed=10, mtu_bytes=256))) as mesh:
        assert mesh.handshake().ok
        counters = mesh.topology.link(GROUND, DRONE).counters
        # VAJRA's ~13 datagrams (about 13.5 KB) become several 256 B link fragments each.
        assert counters.fragments > 4 * counters.sent
        assert mesh.command("status").acked


@needs_vajra
def test_handshake_and_command_recover_from_20_percent_loss(identities) -> None:
    with VajraMesh(identities, pair_topology(_link(seed=11, loss_prob=0.2))) as mesh:
        result = mesh.handshake(timeout_s=20.0)
        assert result.ok, result.reason
        assert mesh.command("status", timeout_s=10.0).acked


@needs_vajra
def test_partition_loses_commands_and_the_resumed_session_recovers(identities) -> None:
    topology = relay_topology(_link(seed=12), _link(seed=13))
    with VajraMesh(identities, topology) as mesh:
        assert mesh.handshake().ok
        session_before = mesh.drone.service.active
        start = mesh.now
        topology.partition(RELAY, DRONE, start, start + 2.0)

        during = mesh.command("during-outage", timeout_s=1.0)
        assert not during.acked
        assert during.sends >= 3
        assert topology.link(RELAY, DRONE).counters.dropped_outage >= 1

        resumed = mesh.command("after-rejoin", timeout_s=5.0)
        assert resumed.acked
        assert resumed.latency_s is not None and resumed.latency_s > 0.9
        # No re-handshake: the same in-memory channel on the drone served the
        # post-outage command. The command counter gap left by the lost packet
        # is accepted because the strict check only requires a higher counter.
        assert mesh.drone.service.active is session_before
        assert [c["command"] for c in mesh.drone.commands] == ["after-rejoin"]
        assert mesh.events == []


@needs_vajra
def test_partition_during_handshake_then_fresh_handshake_after_rejoin(identities) -> None:
    topology = relay_topology(_link(seed=14), _link(seed=15))
    topology.partition(RELAY, DRONE, 0.0, 3.0)
    with VajraMesh(identities, topology) as mesh:
        first = mesh.handshake(timeout_s=1.0)
        assert not first.ok
        assert mesh.drone.service.active is None

        mesh.net.run_until(3.01)
        second = mesh.handshake(timeout_s=10.0)
        assert second.ok, second.reason
        assert mesh.command("status").acked


@needs_vajra
def test_benchmark_reports_packet_sizes_without_timing_assertions(tmp_path: Path) -> None:
    report = va.benchmark_host(handshakes=1, messages=20, payload_bytes=200, workdir=tmp_path)
    assert report["telemetry_packet_bytes"] == 256
    assert report["command_packet_bytes"] == 256
    assert report["framing_unpadded_bytes"] == 33
    assert report["handshake_runs"] == 1
    assert report["label"].startswith("host (Intel Core Ultra 7 356H)")


def _vajra_module():
    import vajra.mesh_session as mesh_session

    class _Namespace:
        pass

    namespace = _Namespace()
    namespace.mesh_session = mesh_session
    return namespace
