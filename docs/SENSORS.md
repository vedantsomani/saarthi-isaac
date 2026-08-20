# PRAHARI sensor simulation

Phase 4 provides a deterministic, simulator-independent measurement boundary for the
belief estimator. Simulator truth enters only through `SensorTruth`; policies and
estimators consume immutable timestamped samples delivered by `SensorBus`.

## Frames, units, and timing

- World position, velocity, and acceleration use a local ENU convention: x east,
  y north, z up.
- Body axes are forward, left, up. `orientation_enu_from_body` is a normalized-on-use
  world-from-body quaternion in w/x/y/z order.
- IMU specific force and angular velocity use m/s² and rad/s in the body frame.
- Processed optical flow is a body-frame horizontal ground-velocity abstraction in
  m/s, not raw pixels or pixel flow.
- Range is a down-looking ground distance in metres.
- GNSS position and velocity use the local ENU frame in metres and m/s.
- Sample timestamps are acquisition times in seconds from run start. A
  `DeliveredSample` separately records when configured latency makes the sample
  available. Equal delivery times retain publish order.

The suite rate-gates each source. If the truth input skips over multiple sensor
periods, it advances the deadline arithmetically and emits one sample at the supplied
truth timestamp; it does not invent intermediate truth. Truth and delivery polling
must be monotonic, and delivery can never precede acquisition.

## Sensor models

### IMU

`ImuSensor` converts ENU acceleration to body specific force, adds fixed per-axis
bias, Gaussian per-sample noise, and a Gaussian bias random walk scaled by √dt. The
accelerometer and gyroscope streams share the sensor seed but draw independently from
the other sensor models. Scheduled dropout produces an invalid, zero-quality sample
with no numeric values.

### Optical flow

`OpticalFlowSensor` reports processed horizontal body velocity. Quality is the product
of piecewise altitude quality, surface texture, and motion quality. The measurement
becomes invalid outside the altitude envelope or below the configured minimum quality.
This deliberately exposes quality, not simulator truth, to the estimator.

### Range

`RangeSensor` is valid only inside the configured operating interval. Gaussian noise
is clipped to reportable bounds; dropout or out-of-range truth yields no distance.

### GNSS

`GnssSensor` has explicit `AVAILABLE`, `DEGRADED`, `DENIED`, and `RECOVERING` states.
Degraded state multiplies configured position/velocity noise and lowers quality.
DENIED, RECOVERING, and dropout samples contain neither position nor velocity,
preventing a ground-truth side channel. State and dropout schedules use half-open
intervals `[start_s, end_s)`.

## Reproducibility contract

The four models use distinct deterministic PRNG streams derived from the suite seed,
so consuming one stream cannot advance another. `reset()` repeats the active seed;
`reset(new_seed)` both reseeds and makes that seed the new repeatable reset point.
Scheduled validity changes are seed-independent. Invalid/dropout measurements still
advance hidden noise and bias draws before suppressing values; same-seed fault and
no-fault runs therefore retain a common post-fault random stream for paired analysis.
Config, truth, schedules, message values, and bus ordering reject malformed,
duplicate, non-causal, or non-finite inputs.

`configs/sensors/default.yaml` is the versioned model configuration. Noise values are
per-sample standard deviations unless their field name explicitly says random-walk
density per √s.

## Parameter provenance

The defaults mix hardware-derived bounds with explicit research-model choices. They
must not be presented as a calibrated replica of one physical vehicle.

| Default | Basis | Classification |
|---|---|---|
| BMI088 IMU family | The official Crazyflie 2.1 specification identifies a BMI088 accelerometer/gyroscope. Bosch lists selectable output rates and typical noise densities. | Hardware identity/reference only; 100 Hz, latency, per-sample noise, bias, and random walk are simulation choices. |
| Flow altitude 0.2–3.0 m | Bitcraze's Flow Deck tutorial documents this assisted-flight height interval and warns that blank surfaces and nearby structures impair tracking. | Research validity envelope informed by integration guidance; not a PMW3901 hardware limit. |
| Range 0.04–4.0 m, configured at 50 Hz, 0.02 m noise | ST documents the VL53L1X minimum assured range plus separate headline maxima for distance and rate. The datasheet's long-range performance depends on a longer timing budget. | The combined 4 m/50 Hz envelope is a deliberate research abstraction, not a jointly calibrated physical operating point; Gaussian noise/clipping are also model choices. |
| Generic GNSS 10 Hz and metre-scale noise | The u-blox MAX-M10S datasheet documents 1.5 m CEP under stated conditions and higher maximum navigation rates. PRAHARI has not selected or integrated this module as vehicle hardware. | Illustrative research reference, not installed-hardware evidence. |

Primary sources:

- [Bitcraze Crazyflie 2.1 specification](https://www.bitcraze.io/products/old-products/crazyflie-2-1/)
- [Bosch BMI088 product data and datasheet](https://www.bosch-sensortec.com/en/products/motion-sensors/imus/bmi088)
- [Bitcraze Flow Deck v2 specification](https://www.bitcraze.io/products/flow-deck-v2/)
- [Bitcraze Flow Deck measurement guidance](https://www.bitcraze.io/documentation/tutorials/getting-started-with-flow-deck/)
- [ST VL53L1X product data and datasheet](https://www.st.com/en/imaging-and-photonics-solutions/vl53l1x.html)
- [u-blox MAX-M10S datasheet](https://content.u-blox.com/sites/default/files/MAX-M10S_DataSheet_UBX-20035208.pdf)

## Claim boundary and integration

These models establish measurement semantics, seeded faults, and estimator-facing
interfaces without Kit. They do not yet raycast the Isaac world, model rolling shutter,
render optical texture, simulate GNSS RF propagation/multipath, or establish physical
calibration. A later simulator adapter may populate `SensorTruth`, but research policy
code must never receive that object. The preserved v0.1 geometric obstacle detector is
unchanged and remains baseline plumbing, not PRAHARI perception evidence.
