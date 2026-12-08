# Desktop simulator architecture

Audience: engineers extending the simulator or integrating real Saarthi hardware.

## Components and state ownership

| Component | Module | Owns | Reads |
|---|---|---|---|
| Clock + loop | `saarthi.simcore.sim.Simulation` | integer-µs sim time, step index, ESC command hold | everything below |
| Plant (6-DOF) | `simcore.vehicle.Vehicle` | true pos/vel/attitude/rate, rotor speeds, battery | ESC commands, environment, world, external loads |
| Rotor aero (opt-in) | `simcore.rotor_aero.RotorAero` | per-rotor inflow, thrust/torque ratios, VRS state | hub air velocity, rotor speeds |
| Environment | `simcore.environment` (+ `simcore.turbulence` Dryden, opt-in) | ISA air, wind + gust state, common pressure disturbance | aircraft height/velocity (Dryden only) |
| Fidelity profile | `simcore.fidelity.Fidelity` | which optional plant models run (`baseline` = validated plant) | — |
| World geometry | `simcore.world` / `simcore.worlds` | obstacle list (physics, sensors, rendering share it) | — |
| Sensors | `simcore.sensors.SensorSuite` | per-instance bias/noise/filter/fault state, latency queues | `Truth` (plant) |
| Flight controller | `firmware/src/fc.c` + NEW `fcm.c` (C11, ctypes or UDP/serial) | estimator, supervisor, control | sensor samples, odometry, commands |
| Safety MCU | `simcore.safety_mcu.G474OutputStage` | output ownership, heartbeat, failsafe state | H7 ACTUATOR frames |
| Parachute | `simcore.parachute.Parachute` | chute state machine, drag force | air, vehicle state |
| Companion VO | `saarthi.companion` | VO frame/position, compute queue | nav-camera images, FC estimated attitude, rangefinder |
| Rendering | `saarthi.render`, `saarthi.app.view3d` | scene graph, camera buffers | plant state (read-only) |
| GUI host | `saarthi.app.host.SimHost` | pilot input, accumulator, recording toggle | `Simulation` |
| Network | `saarthi.netsim` | link emulator, mesh routing; VAJRA endpoints (external code) | telemetry bytes |
| Recorder | `simcore.recorder` | trace rows, events | everything (truth columns clearly marked) |

Only `Vehicle` integrates the aircraft. Rendering never writes state. The GUI changes the simulation
through commands, fault injection and pause/step/reset, with one exception: Analysis "state playback"
pauses the simulation and overwrites the vehicle pose with recorded states for display; Reset is required
before live flight resumes (the UI says so).

## Conventions

- Units SI throughout (m, s, kg, rad, N, Pa, gauss for magnetometer, A, V).
- World frame local **NED** (origin: scenario home on the ground); body frame **FRD** (origin: COM).
- Quaternion `(w, x, y, z)`, Hamilton, rotates body→world (`v_ned = q ⊗ v_frd ⊗ q*`), same as `fc_math.h`.
- Euler: roll, pitch, yaw intrinsic Z-Y-X. Panda3D: ENU world (x east, y north, z up); model +Y forward;
  `frd_ned_to_panda_hpr` converts and is tested against Panda's own matrix composition.
- Conversions NED↔ENU and FRD↔FLU in `simcore/frames.py`, unit-tested (`tests/simcore/test_core.py`).
- Rotor order = motor output order = `ROT0..ROT3` in `fc.h`: 0 front-right CCW, 1 rear-left CCW,
  2 front-left CW, 3 rear-right CW; direction +1 = CCW seen from above; reaction yaw torque +z FRD.
- Sensor IDs: IMU0 ICM-45686, IMU1 ISM330DHCX, IMU2 BMI088, IMU3 ICM-42688-P (G474); BARO0 ICP-20100,
  BARO1 BMP581, BARO2 BMP390 (G474); MAG0 MMC5983MA. Timestamps: FC clock µs at sample time
  (+ injected drift); camera frames stamped at exposure midpoint.

## Physics fidelity

`SimConfig.fidelity` selects `baseline` (validated, default) or `realistic` (rotor inflow and
H-force, vortex ring state, Dryden turbulence, battery and sensor thermal models). `baseline` is
bit-identical to the plant before profiles existed. Rotor inflow is evaluated once per plant step
from the state at its start and held across the RK4 stages, like the motor command; the H-force
is evaluated inside every stage. See [FIDELITY.md](FIDELITY.md).

## Timing model

- Plant 1 kHz fixed step (selectable; must be an integer multiple of the control rate). Integrator: RK4 on
  position/velocity/quaternion/body-rate with the exact first-order rotor-lag solution evaluated inside each
  stage; battery voltage feedback is explicit (first-order coupling). Measured convergence:
  rigid body + rotors ≈4th order (1.9e-10 m at 1 ms, battery frozen); full plant first order,
  0.26 mm after 1 s of aggressive tumbling at 1 kHz vs a 62.5 µs reference
  (`test_full_plant_convergence_is_first_order_from_battery_coupling`). 1 kHz chosen to match the
  firmware's IMU-rate loop; 500 Hz gives 0.54 mm on the same test.
- Firmware tick 1 kHz (one `TICK` per plant step); commands re-sent ≥ 50 Hz.
- Sensors on their own rates with per-instance phase offsets: IMUs 1 kHz, baros 50 Hz, mag 100 Hz; latency
  queues per instance (G474 IMU +1 ms link latency, PROVISIONAL).
- Camera: nav 30 Hz, FPV 30 Hz display. Headless: rendered on demand at capture times. Interactive: rendered
  by the frame loop; the nav image is stamped with the sim time of the pose it shows.
- Interactive pacing: wall-clock accumulator; at most 60 plant steps per GUI frame. Falling behind is
  reported as RTF < 1 and counted as overload frames; the step size never changes.
- Headless/lockstep runs go as fast as the CPU allows and report real-time factor.
- No hard real-time guarantee on Windows; HIL (not connected) must use wall-clock timing and abort on missed
  deadlines (see `docs/HIL.md`).

## Queues, backpressure, stale data

| Path | Bound | Policy |
|---|---|---|
| Sensor latency queues | samples within latency (≤ few) | FIFO by delivery time |
| Firmware front end | last sample per instance | stale after 20 ms (IMU) / 300 ms (baro) / 200 ms (mag) → instance not used |
| Companion compute | 1 frame in flight | frames arriving while busy are dropped and counted |
| Odometry in FC | latest frame | unused after `ODO_TIMEOUT` 0.3 s → POS/OFFBOARD fall back to ALT_HOLD |
| FPV display post stage | 1 frame in worker | drop while busy (counted) |
| Link emulator | `max_queue` packets | drop-tail, counted |
| G474 H7 link | configurable delay/loss | stale after 20 ms; heartbeat loss after 100 ms (PROVISIONAL) |

## FCW multi-sensor extension (versioned, wire-compatible)

Header version unchanged (1); new frame types 0x03–0x07 and 0x11 (`firmware/include/fcm.h`). Every
instance keeps its identity on the wire. MAVLink was not evaluated in depth: the existing FCW link already
carries SITL and the documented HIL path, so it was extended rather than replaced; whether MAVLink's
HIL/RAW_IMU/SCALED_PRESSURE messages can carry four IMUs and three barometers with per-instance health
without a custom dialect is unverified. Error behaviour: wrong length or id → frame ignored and counted.

## Determinism scope

Same seed + configuration + command sequence + firmware binary + Python build on this machine → bit-identical
plant/estimator traces for runs without camera navigation (tested). Camera-based runs depend on GPU
rasterisation; identical results across drivers/GPUs are not claimed. Simulation randomness uses seeded
`random.Random`/NumPy generators; cryptographic randomness inside VAJRA is real OS randomness and is never seeded.

## Ground-truth isolation

`Truth` is constructed in `Simulation.step` and passed only to sensors, the recorder, scoring and the
renderer (which needs the true pose to draw the scene the camera sees). The firmware link accepts only
`ImuOut/BaroOut/MagOut/Odometry/CommandFrame` (audited by `test_ground_truth_cannot_enter_firmware_path`).
The audit is type-level plus a source check; it cannot prove that a sensor model's *values* never copy
truth unmodified, which is reviewed by inspection (every sensor adds its own errors) and by the
statistics tests.
The companion receives images, the FC's *estimated* attitude/altitude and a modelled rangefinder; GPS is
refused by the sensor configuration loader.
