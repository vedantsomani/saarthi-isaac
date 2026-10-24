# Saarthi flight firmware: SITL now, Pegasus next, the custom board last

The flight controller is written once, in portable C11, and runs unchanged in
three places:

```
                 FCW frames (SENSOR / COMMAND -> ACTUATOR), same bytes everywhere
  QuadPlant (Python, 1 kHz) ──ctypes──►┐
  QuadPlant ──────────────UDP─────────►├──► firmware/src/fc.c + fcw.c  (estimator, supervisor,
  Pegasus/Isaac Sim 5.1 (backend) ────►┤                                 position/attitude/rate
  Pegasus ──────────USB-CDC/UART──────►┘                                 control, mixer)
                                          on the PC (fc.dll / fc_sitl) or on the board (HIL)
```

- **Today (works and is tested):** the firmware flies a fast deterministic plant
  in lockstep SITL. A PRAHARI companion flies the factory mission through it in
  OFFBOARD mode, using the preserved FSM state and event names.
- **Next:** Pegasus Simulator. `SaarthiFirmwareBackend` replaces PX4/MAVLink with
  this firmware in the loop.
- **Last:** your custom dual-MCU board. The same frames go over USB or UART (HIL),
  and then the board flies on its own drivers.

## Quick start

```powershell
.venv-blackbox\Scripts\python.exe scripts\build_firmware.py --test   # fc.dll, fc_sitl.exe, C tests
scripts\run_sitl.bat                                   # all scenarios, in-process firmware
scripts\run_sitl.bat --scenario mission --seeds 10     # PRAHARI mission, 10 noise seeds
scripts\run_sitl.bat --rate 250                        # Pegasus' default loop rate
scripts\run_sitl.bat --udp                             # through the fc_sitl UDP process
```

Each run writes `logs/sitl/<run_id>/` (ignored by Git). It contains one CSV per
scenario and seed (truth, estimate, setpoint, motors, mode, status), PNG plots for
seed 1, and `summary.json` with every check and the firmware DLL's SHA-256.
A Python 3.12 environment with PyYAML is enough; matplotlib is optional and only
needed for the plots. No GPU or Isaac Sim is required.

## Measured evidence

Evidence was regenerated on 2026-10-15 with the reference Iris airframe and
noisy, biased sensors (`configs/airframe/iris.yaml`):

| Run | Result |
|---|---|
| 8 scenarios × 5 seeds, 1 kHz loop | 40 / 40 pass |
| 8 scenarios × 3 seeds, 250 Hz loop (Pegasus default) | 24 / 24 pass |
| 8 scenarios through the `fc_sitl` UDP process | 8 / 8 pass; same trajectory as in-process (test asserts equality) |
| PRAHARI mission through Pegasus-shaped backend callbacks | accepted (unit test) |
| C unit tests (`firmware/tests/test_fc.c`) | pass |

| Scenario | Checks | Measured (1 kHz, 5 seeds) |
|---|---|---|
| hover | horizontal RMS < 0.15 m, altitude error < 0.15 m, tilt < 10° | RMS 0.043–0.074 m, altitude 0.001–0.056 m, tilt ≤ 2.3°, GPS home offset 0.04–0.17 m |
| step (3 m north) | rise < 4 s, overshoot < 0.4 m, settles < 0.25 m | rise 1.75–1.84 s, overshoot 0.07–0.12 m |
| wind (4 m/s crosswind) | horizontal RMS < 0.30 m | RMS 0.046–0.080 m, tilt ≈ 6° |
| link loss | FAILSAFE→LAND within 0.6 s, lands, disarms, touchdown < 1 m/s | 0.50 s, touchdown 0.46–0.55 m/s |
| GPS loss | falls back to ALT_HOLD within 0.7 s, altitude held within 0.5 m | 0.51 s, altitude error ≤ 0.17 m (drifts 6–9 m horizontally in 13 s, as expected without GPS) |
| STABILIZE (manual) | roll tracks the stick within 0.05 rad | 0.278–0.282 rad vs 0.284 commanded |
| kill switch | disarmed and motors at zero within one command | yes |
| PRAHARI mission | word accepted, WP2–WP4 reached, avoidance observed, no collision, touchdown < 1 m/s | 5/5 accepted, clearance 0.12–0.27 m, touchdown ≤ 0.58 m/s, 30–33 s |

The plant is a rigid body with first-order motors, quadratic thrust, rotor
reaction torque, linear drag, wind and a flat ground. It is good for logic,
tuning structure and regression. It does not model propeller aerodynamics,
vibration, battery sag, ESC behaviour or sensor delays. Pegasus adds rendering
and Isaac physics; real measurements add the rest (see *Make it the best* below).

## FCW wire protocol (ICD)

All fields are little-endian, in SI units, with world frame NED and body frame FRD.

The frame layout is `A5 5A | version=1 u8 | type u8 | payload_len u16 | seq u32 | payload | crc16 u16`.
The CRC is CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF), computed over `version` through the
end of the payload. The maximum payload is 128 bytes.

**SENSOR 0x01** (host → FC, one per control step, 92 bytes)

| Off | Type | Field | Unit / meaning |
|---:|---|---|---|
| 0 | u64 | time_us | sample time; the FC's clock in SITL/HIL |
| 8 | f32×3 | gyro | rad/s, FRD |
| 20 | f32×3 | accel | m/s² specific force, FRD (z ≈ −9.81 at rest) |
| 32 | f32×3 | mag | gauss, FRD |
| 44 | f32 | baro_pa | Pa |
| 48 | f32 | baro_temp_c | °C |
| 52 | i32 | lat_e7 | deg × 1e7 |
| 56 | i32 | lon_e7 | deg × 1e7 |
| 60 | f32 | alt_m | GPS altitude AMSL, m |
| 64 | f32×3 | vel_ned | GPS velocity, m/s |
| 76 | f32 | eph_m | |
| 80 | f32 | epv_m | |
| 84 | u8 | fix | 3 = 3D |
| 85 | u8 | sats | |
| 86 | u16 | flags | 1 IMU_VALID, 2 MAG_NEW, 4 BARO_NEW, 8 GPS_NEW |
| 88 | u32 | reserved | |

**COMMAND 0x02** (host/companion/RC → FC, about 50 Hz, 56 bytes)

| Off | Type | Field | Meaning |
|---:|---|---|---|
| 0 | u64 | time_us | |
| 8 | u8 | arm | 0 keep, 1 arm (edge-triggered), 2 disarm (only when landed), 3 kill |
| 9 | u8 | mode | 0 STABILIZE, 1 ALT_HOLD, 2 POS_HOLD, 3 OFFBOARD, 4 LAND |
| 10 | u16 | reserved | |
| 12 | f32×4 | sticks | roll, pitch, yaw ∈ [−1, 1]; throttle ∈ [0, 1] |
| 28 | f32×3 | sp_pos_ned | OFFBOARD position setpoint, m, local NED (origin = home at arming) |
| 40 | f32 | sp_yaw | rad |
| 44 | f32×3 | sp_vel_ned | OFFBOARD velocity feed-forward, m/s |

**ACTUATOR 0x10** (FC → host, one per SENSOR, 68 bytes)

| Off | Type | Field | Meaning |
|---:|---|---|---|
| 0 | u64 | time_us | echo of the SENSOR frame |
| 8 | f32×4 | motor | normalized 0–1; rotor speed = W_IDLE + u·(W_MAX − W_IDLE) when armed |
| 24 | u8 | armed | |
| 25 | u8 | mode | active mode after failsafes and fallbacks |
| 26 | u16 | status | 1 EST_OK, 2 GPS_OK, 4 LINK_OK, 8 FAILSAFE, 16 LANDED, 32 CRASH, 64 ARM_DENIED, 128 MODE_FALLBACK |
| 28 | f32×4 | q | attitude estimate w x y z, FRD → NED |
| 44 | f32×3 | pos_ned | estimate, m |
| 56 | f32×3 | vel_ned | estimate, m/s |

Motor order is rotor0..rotor3 as listed in `configs/airframe/iris.yaml`, which is
also Pegasus' rotor order: front-right CCW, rear-left CCW, front-left CW, rear-right CW.

## What the firmware does

The firmware runs one full step per SENSOR frame (`fc_step`), so the loop rate
equals the IMU rate. It was tested at 250 Hz and 1 kHz.

- **Estimator.** A Mahony attitude filter takes the accelerometer with linear
  acceleration removed, plus a magnetometer heading that is held between samples.
  Gyro bias is learned only near convergence. NED position and velocity are
  propagated from IMU acceleration and corrected by barometer (with z-accelerometer
  bias estimation) and GPS. While parked, the firmware averages GPS fixes and
  applies a zero-velocity update. On arming it re-zeros home from the filtered
  estimate, never from a single noisy fix.
- **Control.** Control is cascaded: position P (plus feed-forward) → velocity PI →
  acceleration → thrust vector with a tilt limit → attitude (quaternion error) →
  rate PID (D on filtered gyro) → torque `J·α + ω×Jω`.
- **Mixer.** The mixer applies the exact inverse of the measured 4×4 allocation
  matrix (rotor positions, kT, kQ), with saturation priority in the order yaw,
  then roll/pitch, then collective. Thrust is linearised from T = kT·ω² back to
  the motor output.
- **Supervisor.**
  - Arming is edge-triggered. It requires a settled estimator, tilt under 20°,
    a still vehicle, low throttle in manual modes and GPS in GPS modes.
  - Loss of the command link for more than `LINK_TIMEOUT` switches to LAND
    (FAILSAFE). Loss of GPS switches POS_HOLD or OFFBOARD to ALT_HOLD.
  - Tilt above `CRASH_TILT` for 0.3 s disarms the vehicle (CRASH).
  - Kill disarms at any time.
  - The land detector auto-disarms in LAND.
- **Footprint.** The firmware has no heap and no OS calls. `fc_t` is 800 bytes,
  including the stream parser. There are 52 named float parameters
  (`FC_PARAMS` in `fc.h`), settable through `fc_param_set` or as
  `fc_sitl NAME=value`. Airframe parameters are locked while armed.

## Porting to the custom dual-MCU board

The core needs only two calls from your firmware:

```c
static fc_t fc;                        /* static, 800 bytes */
fc_init(&fc);                          /* then fc_param_set(...) from flash */

void control_loop_tick(void) {         /* IMU data-ready interrupt or task, 250 Hz–1 kHz */
    fcw_sensor_t s;  fcw_actuator_t out;
    board_read_sensors(&s);            /* your drivers fill FRD/NED SI units + flags */
    fc_step(&fc, &s, &out);
    board_write_motors(out.motor, out.armed);   /* DShot/PWM: u -> your ESC's range */
}
void on_command(const fcw_command_t *c) { fc_on_command(&fc, c, board_time_us()); }  /* RC or companion */
```

For HIL mode on the same board, compile the same image with the drivers bypassed:
bytes from USB-CDC go to `fc_handle_bytes(&fc, in, n, out, cap)`, and the returned
ACTUATOR bytes go back out. Then run Pegasus or SITL with `--link serial`
(`SerialFirmware`), so the simulator becomes the board's sensors.

A suggested split between the two MCUs:

- **Flight MCU** (FPU, deterministic): IMU, barometer, magnetometer and motor
  drivers, plus `fc_step` at the IMU rate.
- **Second MCU:** GPS, the radio/RC link, telemetry, logging (the C blackbox
  recorder needs about 316 KiB of RAM, see `EMBEDDED_PORT.md`), and the companion
  link. It forwards GPS fields and COMMAND frames to the flight MCU over a UART
  using the same FCW framing. The parser runs byte by byte, so it is safe in an
  interrupt.

Still to do on the board:
- Calibrate the sensor axes into FRD.
- Map ESC outputs (`u` to DShot or PWM) and measure `W_IDLE` and `W_MAX`.
- Add parameter storage in flash and a watchdog.
- Measure timing (WCET of `fc_step`).

None of these have been done; there is no board yet.

### PCB checklist for HIL (before you order)

- **A fast link on the flight MCU:** native USB FS/HS, or a UART capable of
  2 Mbaud or more. One exchange is 10+92+2 bytes in and 80 bytes out per step;
  at 1 kHz that is about 1.5 Mbit/s with headroom.
- **SWD on both MCUs**, and test points on the inter-MCU UART.
- **A spare GPIO per MCU** for scope timing of the loop and the link latency.
- **Motor power switchable separately** from logic power, so you can run
  props-off and powered HIL safely.
- **Enough RAM or flash for logging** if the blackbox runs on board.

## Pegasus Simulator

- **Version.** Pegasus v5.1.0 targets Isaac Sim 5.1. The installed Isaac Sim here
  is 6.1.0, which Pegasus does not claim to support. Install Isaac Sim 5.1 next to
  it for Pegasus, or wait for a Pegasus release for 6.x.
- **Backend.** `src/saarthi/fcsim/pegasus_backend.py` implements Pegasus'
  `Backend` interface:
  - `update_sensor()` converts the IMU, GPS, Barometer and Magnetometer dicts into SENSOR frames.
  - `update()` runs the firmware in lockstep over the selected link.
  - `input_reference()` returns rotor speeds in rad/s.
- **What's tested.** The backend has been unit-tested with Pegasus-format dicts in
  Pegasus' call order: ENU state, FRD sensors, GPS in degrees, barometer in hPa,
  and a one-step actuator delay. The full mission is accepted. **It has not yet run
  inside Pegasus.**
- **Launcher.** `scripts/pegasus_saarthi.py` is the launcher, modelled on Pegasus'
  `1_px4_single_vehicle.py` example:

  ```bat
  <isaac-sim-5.1>\python.bat scripts\pegasus_saarthi.py --link inprocess --mission
  <isaac-sim-5.1>\python.bat scripts\pegasus_saarthi.py --link udp
  <isaac-sim-5.1>\python.bat scripts\pegasus_saarthi.py --link serial --serial-port COM5 --mission
  <isaac-sim-5.1>\python.bat scripts\pegasus_saarthi.py --environment logs\old_factory_isaac\factory_physics.usda --mission
  ```

- **First checks inside Pegasus:**
  1. The Iris USD rotor positions and spin directions match `iris.yaml`.
     The defaults are the Gazebo Iris values.
  2. The Pegasus `QuadraticThrustCurve` uses kT 8.54858e-6, a rolling-moment
     coefficient of 1e-6 and a maximum of 1100 rad/s, matching `iris.yaml`.
  3. At rest, the IMU reads about −9.81 m/s² on z.
  4. A 2 m OFFBOARD hover is stable before you fly the mission.

## Make it the best: measure, then replace the reference numbers

A simulator is only as good as its parameters. Measure your airframe and replace
the Iris values in `configs/airframe/iris.yaml` (or copy it to `your_drone.yaml`):

| Quantity | How to measure | Parameter |
|---|---|---|
| Mass | scale, ready to fly | `mass_kg` → MASS |
| Inertia | bifilar or trifilar pendulum per axis | `inertia_kg_m2` → IXX/IYY/IZZ |
| Thrust and torque vs rotor speed | thrust stand with an RPM sensor; fit T = kT·ω² and Q = kQ·ω² | KT, KQ |
| Output → rotor speed | thrust stand: ω at output 0 (armed) and 1 | W_IDLE, W_MAX |
| Motor time constants | step the throttle on the stand; record RPM rise and fall | `motor_time_constant_*` |
| Rotor geometry | CAD or measurement, in FRD from the centre of gravity | ROTn_X/Y/DIR |
| IMU noise and bias | Allan variance from about 1 h of static logging | sensor noise in YAML |
| Link latency | GPIO toggles on the scope in HIL | budget for loop delay |

After each change, rerun `scripts\run_sitl.bat --seeds 10`, then fly Pegasus,
then HIL with props off, then tethered.

## Files

| Path | Purpose |
|---|---|
| `firmware/include/fcw.h`, `firmware/src/fcw.c` | wire protocol and byte-stream parser |
| `firmware/include/fc.h`, `firmware/src/fc.c`, `fc_math.h` | flight core and parameter table |
| `firmware/sitl/fc_sitl.c` | UDP SITL process (desktop only) |
| `firmware/tests/test_fc.c` | C unit tests |
| `scripts/build_firmware.py` | builds into ignored `firmware/build/` (GCC/Clang, `-Werror`) |
| `src/saarthi/fcsim/` | wire mirror, airframe, plant, firmware links, SITL, companion, scenarios, Pegasus backend |
| `scripts/run_sitl.py` / `.bat` | evidence runner |
| `scripts/pegasus_saarthi.py` | Pegasus app (Isaac Sim 5.1) |
| `tests/test_fcsim.py` | Python tests, including C/Python protocol, UDP equality and the Pegasus emulation |
