# 30-second RAM flight blackbox

Read [the pre-implementation inspection](BLACKBOX_INSPECTION.md) for telemetry
provenance. All mission/FSM/shield source remains intact. This recorder is a
diagnostic consumer of simulator truth, not a policy observation or research
estimator. The independent Isaac runner reuses `SaarthiWorld`,
`CrazyflieVehicle`, project YAML and `GeometricPositionController`.

```mermaid
flowchart TD
    A[Isaac Crazyflie at 100 Hz] --> B[VehicleState and ControlCommand]
    S[Explicit synthetic software drone] --> B
    B --> C[Telemetry adapter and measurement faults]
    C --> D[ctypes bridge: caller owns recorder memory]
    D --> E[C RAM ring: latest 3000 records]
    E --> F[C trigger detector and event markers]
    F --> G[Preserve history and append up to 5 seconds]
    G --> H[Freeze recorder]
    H --> I[C little endian serializer and sink callback]
    I --> J[Python desktop file writer]
    J --> K[BBX1 binary]
    K --> L[CRC decoder, CSV, statistics]
    L --> M[Seven telemetry plots and event timeline]
```

## Core ownership and timing

`blackbox/include` and `blackbox/src` are standard C11. There are no heap,
filesystem, OS, thread, Isaac, Python or ROS calls in the core. A caller creates
one `Blackbox`, passes telemetry and timestamps, and supplies an output sink.
The desktop bridge exports a small ABI; its Python wrapper allocates aligned
caller memory. Each instance is independent. Firmware will use static RAM.

Normal operation holds at most 3000 samples in an array with 3501 slots. The
start/count indices locate the oldest sample; insertion moves indices and writes
one sample. Normal overwrite advances start once. The physical ring modulus is
3501 so its spare slots can accept the trigger sample and 500 later samples
without copying the history. `sample_at` and serialization return logical order.

The input contract is at most 100 Hz, with increasing uint32 millisecond times.
Duplicates, backward times, and intervals shorter than 10 ms are rejected without
mutating state. Forward differences must be less than 2^31 ms. Subtraction is
unsigned, so rollover at approximately 49.7 days is supported. Frames use SI units.
At sustained 100 Hz, 3000 records represent 30 seconds of acquisition, with
29.99 seconds between their first and last timestamps.

For short gaps, expired history older than 30 s is trimmed before insertion.
The minimum period and watchdog maximum of 1000 ms bound expiration to 100 steps
independent of history capacity (25 at the default 250 ms watchdog). Thus insertion
is O(1) with fixed bounds, and normally expires one record. A longer gap triggers
WATCHDOG and preserves the last available history; missing telemetry is never
filled with invented records. Calling `tick` each 10 ms lets dropout detection and
post-trigger freezing proceed even when no telemetry arrives.

## Trigger and event contract

Thresholds are in `configs/blackbox.json`; embedded defaults are in
`blackbox_default_config`. Post time may be 0..5000 ms. Watchdog must be
10..1000 ms. Trigger precedence is invalid telemetry, acceleration magnitude,
angular rate magnitude, roll/pitch, downward vertical velocity, then collision.
A telemetry gap overrides the per-sample trigger with WATCHDOG. Limits use
strict comparisons; acceleration is m/s², gyro rad/s, attitude rad, and descent m/s.

Automatic detection marks the incoming trigger sample and retains up to 3000
earlier records. At full history and default post time, export has 3501 records,
an index of 3000 and 35.00 s between first/last sample times. Manual triggering
marks the latest already accepted sample. It yields 3500 records and 34.99 s
at full history because that sample is already inside the 3000-record ring.
A watchdog detected without a sample uses index UINT32_MAX and an explicit
trigger timestamp. A manual trigger on an empty recorder also has no sample index.

The first reason/time/index wins. Later triggers cannot restart the timer or
overwrite the captured history. A sample at exactly the post deadline is included
when pushed before tick; a later one is rejected. Tick can freeze a sparse capture
without a final sample. Saving active normal flight is a snapshot, indicated by
the frozen bit being clear. Reset starts a new capture with the same configuration.

Events use a separate 128-entry circular buffer. Before trigger it overwrites
oldest events; after trigger it preserves entries and reports omitted events in
the header. Events outside the sample window can have negative relative times.
After freeze, events and samples are rejected. The header always retains trigger
metadata even if an event buffer was full when the trigger marker was requested.
Event IDs support ARM, DISARM, TAKEOFF, LAND, control mode, GPS loss, collision,
crash trigger, reset and fault. Modes/fault names are mapped to integer values by
the host application, leaving existing Automata state/event names unchanged.

## Sources and faults

Real Isaac data: position/velocity ENU, Euler attitude, body gyro and controller
motor thrust estimates. The runner prefers Isaac's public world-frame main-body
COM acceleration property, `body_com_lin_acc_w`, supporting both tensors and Lab 3
ProxyArray.torch. See the [official Lab API source](https://isaac-sim.github.io/IsaacLab/develop/_modules/isaaclab_physx/assets/articulation/articulation_data.html).
If the property is absent or unimplemented, the adapter derives acceleration from
successive velocities and marks it DERIVED. It prints the selected source.
The synthetic fixture uses the same derivative path. This is neither a body IMU reading
nor specific force: steady hover reads approximately zero, free fall approximately
one g. Missing battery is NaN with BATTERY_VALID clear. No battery voltage is
inferred from demo SOC. Motors are commanded estimates, not measured PWM or RPM.

Blackbox-specific faults extend the existing fault package's scope without
modifying the GNSS measurement injector. Motor failure approximates one failed
rotor through the baseline aggregate wrench. Control loss supplies a moment;
free fall/collision remove thrust; sudden force supplies an external ENU force.
IMU spike/noise/dropout act only at the recorder measurement boundary. Battery
drop is explicitly modeled and carries the SYNTHETIC bit. Ground collision in
the Isaac runner is a labeled geometric height/velocity condition; the baseline
has no contact sensor. Real impact fidelity and thresholds need Kit validation.

The hard-impact scenario disables descent triggering to isolate the later impact;
loss-of-control disables angular-rate triggering to isolate attitude. All other
thresholds retain their configured values. Overrides live in `configuration`.
The synthetic fixture uses bounded point-mass dynamics with a simple ground
response. It is deterministic and labels every sample SYNTHETIC. It tests recording
behavior; it makes no claim to Isaac, rotor dynamics or hardware evidence.

## Integrity and export

CRC-16/CCITT-FALSE protects each 90-byte sample payload, each 10-byte event
payload and the 46-byte header payload. The C encoder constructs explicit
little endian fields rather than dumping a struct. Export preserves each stored
sample CRC: RAM corruption is reported rather than repaired during export.
The Python file sink writes a temporary file and replaces the destination after
successful C serialization. I/O failures return through the callback.
CRC is error detection, not authentication. See [wire format](FILE_FORMAT.md).
