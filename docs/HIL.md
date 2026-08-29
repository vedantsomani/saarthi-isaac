# Phase 18 HIL transport

PRAHARI implements a transport-independent host bridge for future Saarthi H7-Pro
hardware-in-the-loop work. The verified Phase 18 evidence uses a deterministic mock
flight controller. No real-H7 claim is made.

## Wire contract

Every big-endian frame contains:

- magic `PH` and protocol version 1;
- message type and 16-bit flags;
- wrapping 32-bit sequence number;
- synchronized mission-monotonic timestamp in microseconds;
- bounded payload length (maximum 4096 bytes);
- canonical typed JSON payload;
- CRC-32 over header and payload.

The frame decoder rejects bad magic, version, type, length, payload bounds, and CRC.
The serial stream decoder recovers frames from partial chunks and leading noise. The
bridge rejects future/aged timestamps, timestamp regression, duplicate/reordered
sequences, and malformed/wrong-direction messages. Forward sequence gaps are accepted
but counted as drops, including across 32-bit wrap. Timeout, invalid, stale, and
wrong-type results expose a zero-velocity HOLD intent as the host-safe fallback.

SIM-to-FC payloads carry IMU acceleration/gyro, processed optical-flow velocity and
quality, range, GNSS state and optional ENU position, flight mode, fault flags, and
wind context. Denied/recovering GNSS cannot carry a position. FC-to-SIM payloads carry
mode/controller state, navigation intent, health, shield state, and an optional
complete thrust/moment wrench.

## Transports

`MemoryTransport` supplies deterministic paired endpoints for tests. `UdpTransport`
supports bounded IPv4 datagrams and peer filtering. `SerialTransport` reconstructs
frames from a byte stream; `open_serial_transport` imports pyserial lazily so pure
tests and simulation do not acquire a global serial dependency.

## Host bridge and mock FC

`HILBridge` owns host transmit sequence, timeouts, stale checks, drop measurement,
safe fallback, and metrics. `MockFlightController` returns a nominal AUTO/MANUAL
navigation command, changes to HOLD/OVERRIDE for nonzero fault flags, and holds for
non-flight modes. It is test plumbing, not a model of the Saarthi H7 firmware.

Run the verified mock exchange:

```bat
scripts\run_hil.bat --mock --output logs\hil\mock_bridge.json
```

The three-frame deterministic trace is nominal, fault, nominal. The verified run
accepted all three responses with zero drops, invalid frames, stale frames, timeouts,
or wrong types; the fault response was `FAULT_HOLD`, mode HOLD, shield OVERRIDE.

## Real-hardware boundary

The launcher refuses to run unless `--mock` is explicit. Real HIL remains unavailable
until an actual Saarthi H7, firmware implementing this exact versioned schema, an
electrically safe serial/UDP link, and captured bidirectional byte evidence exist.
The clock domains must be synchronized to the documented mission-monotonic
microsecond epoch before enabling timestamp-age enforcement on hardware.
