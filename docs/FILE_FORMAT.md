# BBX1 binary format, version 1

All integers and IEEE-754 binary32 floats are little endian. There is no alignment
padding in the wire format. Records are fixed size; native struct memory is never
dumped. C11 assertions verify float representation and the ctypes sample ABI.

The file is exactly `48 + sample_count * 92 + event_count * 12` bytes.
The decoder rejects unsupported versions, invalid bounds, invalid trigger indices,
bad header CRC, truncation, extra bytes and non-monotonic valid sample times.
It reports sample/event CRC failures by physical record index, skips those records
from analysis/CSV, and exits nonzero from the decoder CLI. Missing or corrupt
telemetry is not interpolated. Header CRC failure prevents trusting file metadata.

## Header, 48 bytes

| Offset | Type | Meaning |
|---:|---|---|
| 0 | 4 bytes | ASCII BBX1 |
| 4 | uint16 | Version = 1 |
| 6 | uint16 | Sample wire size = 92 |
| 8 | uint32 | Sample count, 0..3501 |
| 12 | uint32 | Nominal sampling rate = 100 Hz |
| 16 | uint32 | Trigger sample index, or 0xffffffff if no matching sample |
| 20 | uint32 | Trigger reason |
| 24 | uint32 | Exact trigger timestamp, ms |
| 28 | uint32 | Event count, 0..128 |
| 32 | uint32 | Configured post duration, 0..5000 ms |
| 36 | uint32 | Events omitted after trigger because buffer was full |
| 40 | uint32 | Bit 0: frozen; no other bits in v1 |
| 44 | uint16 | Header size = 48 |
| 46 | uint16 | CRC of bytes 0..45 |

Trigger values: 0 NONE, 1 MANUAL, 2 HIGH_ACCEL, 3 HIGH_ANGULAR_RATE,
4 ATTITUDE_LIMIT, 5 ALTITUDE_DROP, 6 SIM_CRASH, 7 WATCHDOG, 8 INTERNAL_ERROR.
The trigger timestamp must match its indexed sample when that record is intact.

## FlightSample, 92 bytes

| Offset | Type | Meaning / units |
|---:|---|---|
| 0 | uint32 | Simulation/flight timestamp ms, wrapping |
| 4 | 3 float32 | ENU position xyz, m |
| 16 | 3 float32 | ENU velocity xyz, m/s |
| 28 | 3 float32 | Roll/pitch/yaw, rad |
| 40 | 3 float32 | Body angular velocity xyz, rad/s |
| 52 | 3 float32 | ENU kinematic acceleration xyz, m/s² |
| 64 | float32 | Altitude above world z=0, m |
| 68 | 4 float32 | Controller motor thrust estimates, N |
| 84 | float32 | Battery voltage V; NaN when unavailable |
| 88 | uint16 | Validity/provenance flags |
| 90 | uint16 | CRC of bytes 0..89 |

Flag masks: 0x01 ACCEL_VALID, 0x02 BATTERY_VALID, 0x04 MOTORS_VALID,
0x08 COLLISION, 0x10 ACCEL_DERIVED, 0x20 SYNTHETIC.
Unavailable derived acceleration on the initial sample has ACCEL_VALID clear; stored zeros
are not a measurement. Synthetic applies to the source fixture or a modeled
battery injection. Fault markers identify injected measurement faults.

The decoder checks finite position, velocity, attitude, gyro and altitude on every
CRC-valid record. Acceleration, battery and motors must be finite when their
respective validity bits are set; unavailable fields may contain NaN.
`INTERNAL_ERROR` captures retain nonfinite telemetry for fault diagnosis. The
decoder follows the C detector's validity contract rather than treating absent
measurements as corrupt data.

## Event, 12 bytes

| Offset | Type | Meaning |
|---:|---|---|
| 0 | uint32 | Timestamp ms |
| 4 | uint16 | Event ID |
| 6 | int32 | Event value |
| 10 | uint16 | CRC of bytes 0..9 |

Event IDs are listed in `blackbox_types.h` and decoded in `decoder.py`.
CRASH_TRIGGER value is the trigger enum; FAULT value is the index into the
host's `FAULTS` tuple. Unknown event IDs are retained rather than rejected.
Header trigger metadata is authoritative when markers are omitted.

## CRC and time

CRC-16/CCITT-FALSE: polynomial 0x1021, initial 0xffff, no reflected input/output,
no final XOR. Test vector ASCII `123456789` -> 0x29b1. CRC itself is little endian.

Samples are exported in chronological ring order. Unsigned modulo-2^32 differences
unwrap timestamps; consecutive forward intervals must be less than 2^31 ms.
Reports/plots use seconds from the first valid sample; events before that sample
have signed relative times. Absolute trigger time is available as `trigger_ms`;
the report trigger time is relative to the captured window. Nominal rate is
not evidence that telemetry gaps were filled. Frozen dropout captures can contain
fewer samples and a shorter final measured interval than their configured deadline.
