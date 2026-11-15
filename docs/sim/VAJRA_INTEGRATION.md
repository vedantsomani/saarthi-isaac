# VAJRA mesh integration in the Saarthi simulator

Status: the real VAJRA mesh code runs over a simulated, deterministic mesh
(ground, drone, optional keyless relay). The tests pass (see "Test result").
ProVerif models are documented but NOT RUN.

## What is integrated, and where

| Piece | File |
|---|---|
| Link emulator (clock-driven, seeded) | `src/saarthi/netsim/link.py` |
| Topology, static routes, relay forwarding, event loop | `src/saarthi/netsim/mesh.py` |
| Adapter that drives VAJRA on the simulated clock | `src/saarthi/netsim/vajra_adapter.py` |
| Link and topology tests (no VAJRA needed) | `tests/netsim/test_link.py` |
| VAJRA integration tests | `tests/netsim/test_vajra_mesh.py` |

VAJRA is external and read-only. It is never copied or vendored into this repository.
Its location comes from the `SAARTHI_VAJRA_PATH` environment variable, and defaults to
`%USERPROFILE%\Documents\...\Vajra (local path in configs/local/paths.yaml)`. If VAJRA cannot be imported,
`vajra_status()` returns `BLOCKED: <reason>`, the VAJRA tests skip with that reason,
and nothing raises at import time. Key material is written only under a temp directory
passed by the caller. Writing inside this repository is refused.

Run the suite with the simulator interpreter:

    .venv-sim\Scripts\python.exe -m pytest -q -p no:cacheprovider tests/netsim

## VAJRA API used (verified against source and its tests)

Source tree: `vajra/` at the path above. Primitive names were checked by reading the code.

| Concern | VAJRA name | Notes |
|---|---|---|
| Keys and configs | `mesh_config.create_pair_configs`, `write_mesh_config(..., passphrase=)`, `load_mesh_config(..., passphrase=)`, `MeshConfig` | Secret is sealed with scrypt + ChaCha20-Poly1305 when a passphrase is given. Test identities use a throwaway passphrase. |
| Initiator (ground) | `mesh_session.MeshControllerHandshake(config, peer_id)`: `.session_id`, `.hello`, `.receive_response()`, `.receive_ready()` | Same state machine as `controller.establish_mesh_session`. |
| Transport, initiator side | `mesh_transport.build_init`, `parse_retry`, `fragment`, `parse_fragment`, `Reassembler.offer`, `peek_transport`, `is_transport_packet`, `new_msg_id`, `derive_transport_magic`, `PTYPE_RETRY`, `PTYPE_FRAGMENT`, `TransportError` | `controller.py` uses the same calls, but its own functions are socket-bound, so the adapter reimplements those steps. |
| Responder (drone) | `node.NodeService(mode="mesh", master_key=None, mesh_config=...)`: `.process_packet(packet, remote)`, `.active.channel`, `on_command=` | `process_packet` swallows exceptions and logs them at DEBUG on `vajra.node`. The adapter captures rejections from that log. |
| Application channel | `protocol.SecureChannel.seal/open`, `MSG_COMMAND`, `MSG_ACK`, `MSG_TELEMETRY`, `PacketRejectedError` | Opaque packets are padded to `mesh_session.MESH_APP_PAD_TO` (256). |
| Messages | `messages.encode_command`, `decode_acknowledgement`, `MessageValidationError` | |
| Telemetry | `node.NodeService.active.channel.seal(MSG_TELEMETRY, ...)` | VAJRA has no telemetry API on NodeService. This is the closest usage and is not one of VAJRA's tested paths. |

Primitives confirmed in source:

| Primitive | Where |
|---|---|
| ML-KEM-768 | `pqcrypto.kem.ml_kem_768` in `mesh_session.py` (`generate_keypair`, `encrypt`, `decrypt`) |
| X25519 | `cryptography` `x25519` in `mesh_session.py` (ephemeral DH per session) |
| ML-DSA-65 | `pqcrypto.sign.ml_dsa_65` in `mesh_session.py` and `mesh_config.py` (identity signatures) |
| ChaCha20-Poly1305 | `cryptography` `ChaCha20Poly1305` in `protocol.py` (application AEAD) and `mesh_config.py` (key at rest) |
| HKDF-SHA256 | `mesh_session._hkdf`, `protocol.derive_key` |
| HMAC-SHA256 | `mesh_session._hmac` (PSK MACs), `mesh_transport.mint_cookie` |

## Capability matrix (what VAJRA does and does not do)

| Capability | Status | Evidence |
|---|---|---|
| Mutual authentication (PSK MAC + ML-DSA-65 identity) | Implemented. Tested: mismatched PSK is rejected by the drone (`handshake` event). | `test_handshake_with_mismatched_pairwise_psk_is_rejected` |
| Confidentiality and integrity of commands and telemetry | Implemented (ChaCha20-Poly1305, header is AAD). Tested: corrupted ciphertext rejected with `authentication failed`. | `test_corrupted_ciphertext_is_rejected_and_genuine_packet_still_accepted` |
| Anti-replay, commands (drone) | Implemented with a strict high-water counter (`MemoryStrictReceiveCounter`). An older packet is rejected. Replaying the most recent command re-sends the cached ACK and does not execute it again. | `test_replayed_command_is_not_executed_again` |
| Anti-replay, telemetry (ground) | Implemented with a 64-packet sliding window (`SlidingWindowReplayFilter`). Replay is rejected. | `test_replayed_telemetry_is_rejected_at_ground` |
| Reordering tolerance, commands | NOT tolerated. The strict counter rejects any command that arrives after a higher-numbered one. With link jitter, reordered commands are dropped as replays. | `test_node_command_path_is_strict_so_a_reordered_command_is_rejected` |
| Reordering tolerance, telemetry | Tolerated within a 64-packet window. | sliding window in `state.py` |
| Handshake anti-DoS (cookie, fragment reassembly limits, per-source rate limit) | Implemented. Cookie is bound to the source address the node sees. The rate limiter is 50/s with a burst of 100 per source. | `mesh_transport.py`, `node.py` |
| Rekey | NOT implemented. `state.py` says "rekey before sending" but no rekey code path exists. Mesh counters are memory-only and exhaust at 2^96. The only remedy is a new handshake. | `grep -n rekey vajra/*.py` finds only that message |
| Session resumption after a partition | NOT implemented. An outage does not drop the in-memory channels. The session survives the outage and resumes without re-handshake, provided neither endpoint restarts. Tested. | `test_partition_loses_commands_and_the_resumed_session_recovers` |
| Re-handshake after a partition | Works. A new handshake creates a new session and replaces `NodeService.active`. Tested. | `test_partition_during_handshake_then_fresh_handshake_after_rejoin` |
| Persistence across a drone reboot | NOT in the mesh path. Mesh counters are memory-only, so a reboot needs a new handshake. The Phase 1 path has persistent counters, but it is not the mesh path. | `state.py` persistent classes are used only by phase1 |
| Relay without session keys | Supported by design. A relay forwards opaque bytes. Handshake frames carry no node IDs on the air. The transport magic is derived from a mesh-wide `network_id`. A relay that holds no keys can forward all traffic. | `relay_topology` test, relay has no endpoint |

Relay caveats:

* The adapter gives the drone the end-to-end ground address as the datagram source,
  because the cookie and `active.remote` are bound to it. A real relay that rewrites
  source addresses would present its own address. The adapter does not test that path.
* The relay can see session IDs in cleartext on INIT, RETRY and every fragment, and can
  correlate handshakes. VAJRA's transport docstring says the fragment count stays a
  coarse signal that needs cover traffic and radio-layer work.
* Our routing shim (see `mesh.py`) carries end-to-end node names in cleartext. That is
  simulator routing metadata. It is not part of VAJRA, and it does not inherit VAJRA's
  choice to keep IDs off the air.

Host-clock dependence: VAJRA's cookie epoch (30 s), reassembly TTL (10 s), handshake
context TTL (30 s) and rate limiter all read the host clock, not simulated time.
Simulated time drives only the link and the adapter's retransmit timer (250 ms, up to
20 retransmits).

## Link emulator model (our feature, not VAJRA)

* Simulated clock only. `send(src, dst, payload, now_s, klass)` and `deliver(now_s)`.
  No wall clock, threads or sleeps.
* Each link is one shared medium. Bandwidth limiter with strict priority:
  `control` is served before `video`. Transmission is non-preemptive per fragment.
  Each class has its own bounded drop-tail queue (`max_queue` fragments).
* MTU fragmentation. A datagram is delivered only if every fragment survives the
  channel. Fragment headers are not modelled.
* Seeded channel effects (`random.Random(seed)`, separate from crypto randomness):
  loss, single-byte corruption, duplication, uniform jitter (can reorder).
* Outage intervals. A datagram offered during an outage is dropped at send. One whose
  transmission would start during an outage is dropped at the transmitter.
* Counter identity, checked by tests:
  `delivered == sent - lost - dropped_queue - dropped_outage + duplicated`.

## Measurements

Labelled: host (Intel Core Ultra 7 356H) Python measurement, not STM32.

Handshake host CPU time (7 runs, `perf_counter_ns` around VAJRA calls only, single
thread, no link):
* min 1.70 ms, median 2.08 ms.
* Harness wall time, median 2.37 ms, including the simulated event loop.
* `time.process_time` was not used because its resolution on this Windows host is
  about 15.6 ms.

Handshake traffic (one handshake, 13 datagrams, every datagram padded to the 1200 B
VAJRA MTU):
* Ground to drone: 6,022 B (INIT 22 B, HELLO 4 x 1200 B, CONFIRM 1200 B).
* Drone to ground: 7,238 B (RETRY 38 B, RESPONSE 5 x 1200 B, READY 1200 B).
* Bytes transmitted on the link, including the shim: 13,507 B. Relay path: 27,014 B
  (two hops).

Handshake simulated time (1 Mbit/s links, 10 ms one-way delay, seed 1):
* Direct link: 0.168 s. Through one relay: 0.268 s.

Per-message overhead, opaque application packets:
* 200 B telemetry becomes a 256 B VAJRA packet (56 B overhead: 14 B header, 16 B tag,
  3 B inner header, 23 B padding). Unpadded framing is 33 B.
* A command packet is 256 B. Command and ACK each take 256 B + 19 B shim on the link.
  Command round trip on the direct link: 550 B on the link.

Host throughput, 200 B telemetry, VAJRA `seal`/`open` only (2000 messages, no link):
* seal 278k msg/s, open 209k msg/s, seal+open round trip 119k msg/s.

## ProVerif (NOT RUN)

ProVerif is not installed. It was not installed or run. The models are listed for
reference only.

`formal/vajra_handshake.pv`. Queries (lines 97-105):
* `query attacker(secretCN).`
* `query attacker(secretNC).`
* `query t: bitstring, k: key; inj-event(R_commit(t, k)) ==> inj-event(I_running(t, k)).`
* `query t: bitstring, k: key; inj-event(I_commit(t, k)) ==> inj-event(R_running(t, k)).`

`formal/vajra_pq_hybrid.pv` (PQ-only attacker scenario, confidentiality only). Queries
(lines 69-70):
* `query attacker(secretCN).`
* `query attacker(secretNC).`

## Test result

    38 passed (tests/netsim)

No test skipped. The VAJRA tests ran against the real source tree. If VAJRA were absent,
they would skip with the `BLOCKED: ...` reason from `vajra_status()`.

## Open uncertainties

* The ProVerif models were not run. We have not checked that they correspond to
  `mesh_session.py`. VAJRA's own module docstring calls the handshake a prototype that
  needs review before field deployment.
* Telemetry is sent through `NodeService.active.channel` directly. VAJRA has no
  tested telemetry path on the drone, so that path is the closest usage, not verified
  behaviour.
* The adapter reimplements the controller's transport steps. Those steps are not
  VAJRA's tested code path (VAJRA's tests exercise the socket versions), so drift is
  possible if VAJRA changes.
* Host timings are single-process Python on a laptop CPU. They are not representative
  of the STM32 target and are not timing assertions in the tests.
* Replay and reordering behaviour depends on the command counter being strictly
  increasing. A real radio with jitter would drop reordered commands unless the
  application retransmits in order (stop-and-wait, as the adapter does).
