# Requirement-to-evidence matrix (desktop simulator)

Audience: reviewers deciding what the simulator can and cannot be trusted for.
Status values: PASS, FAIL, NOT RUN, BLOCKED. Evidence paths under `logs/` are local, git-ignored run outputs;
commands regenerate them. Dates: 2026-11-16, Samsung Galaxy Book6 Ultra (see PERFORMANCE.md for the machine).

| ID | Requirement (brief §) | Implementation | Test / evidence | Result | Known limitation |
|---|---|---|---|---|---|
| R-BUILD-1 | Reproducible setup, launch, saved settings (§17) | `scripts/setup_sim.bat`, `saarthi_sim.bat`, `requirements-sim.lock`, QSettings | fresh `git clone` of the branch → `setup_sim.bat` (67 s with cached wheels; firmware built and tested, 18 core tests) → `saarthi_sim.bat --autostart --smoke` PASS (VAJRA absent → BLOCKED, rest ran). Found and fixed: BOM in the lockfile broke pip; un-normalised path in registry value name | PASS (this machine) | checkout path must be short or Windows long paths enabled (PySide6 exceeds 260 chars under deep paths); second machine NOT RUN; first install needs network for wheels |
| R-PHY-1 | Unit/frame checks, quaternion convention (§5) | `simcore/frames.py` | `test_quaternion_*`, `test_frame_conversions`, `test_panda_hpr_matches_ned_attitude` | PASS | — |
| R-PHY-2 | Hover thrust balance (§17) | `vehicle.py` | `test_hover_thrust_balance` (|a_z| < 1e-3 m/s²) | PASS | provisional kT |
| R-PHY-3 | Motor mixing / torque signs match firmware (§6) | rotor table shared with `fc.h` params | `test_motor_torque_signs_match_firmware_mixer` (4 rotors) | PASS | — |
| R-PHY-4 | Integrator convergence, rate selection (§5) | RK4 + exact rotor lag | rigid body ≥8× error drop per halving (1.9e-10 m @1 ms); full plant first order, 0.26 mm/s aggressive manoeuvre @1 kHz | PASS (documented first-order battery coupling) | explicit battery-voltage coupling |
| R-PHY-5 | Battery sag, capacity, RC response (§6) | `battery.py` | `test_battery_sag_and_discharge` | PASS | generic LiPo OCV curve |
| R-PHY-6 | Collision, landing, no tunnelling (§6) | gear/prop-tip penalty contact, sphere-vs-prism | `test_drop_landing_contact_and_rest` (impact speed within 10 % of √(2gh), rests on gear); `collision_drift_case` scenario (wall strike → prop strike event) | PASS | penalty contact stiffness provisional |
| R-PHY-7 | Wind, gusts, turbulence (§6) | `environment.py` Gauss-Markov + discrete 1-cos gusts | `gusty` preset used in GUI; no quantitative gust-response test | NOT RUN (quantitative) | Dryden-like variance only |
| R-TIME-1 | Fixed-step plant independent of render FPS (§5) | integer-µs clock, accumulator, step cap | step size is fixed in every run; when the frame loop is slow the host runs behind (RTF 0.68–0.73 in the first unoptimised builds, 0.72 during battery throttling) and counts overload frames rather than enlarging steps; optimised builds hold RTF 0.998 | PASS (timing never depends on FPS; real-time pace depends on load) | Windows not hard real-time |
| R-TIME-2 | Deterministic seeded replay (§5, §17) | seeded RNG per instance | `test_deterministic_replay_bit_identical` | PASS (non-camera runs, this machine) | camera runs depend on GPU rasterisation |
| R-TIME-3 | Bounded queues, overload reporting (§5) | see ARCHITECTURE_SIM.md queue table | companion busy-drop counter, FPV worker drop counter, overload_frames in bench JSON | PASS | — |
| R-SEN-1 | Four distinct IMUs, three baros, one mag, independent errors (§7) | `sensors.py` | `test_stationary_sensor_statistics_and_independence` (per-instance σ within 30 % of configured, cross-correlation < 0.15, distinct biases) | PASS | datasheet values unverified |
| R-SEN-2 | Fault injection with logged injection/detection/action (§7) | `Fault`, `FaultSet`, `fault_detection()` | `test_injected_imu_bias_detected_by_firmware_and_logged` (detected < 0.1 s, used mask excludes IMU2) | PASS | — |
| R-SEN-3 | Common-mode effects are not voted away (§7) | shared vibration/pressure/mag sources | `test_shared_pressure_disturbance_is_common_mode_not_rejected` | PASS | — |
| R-SEN-4 | Firmware-side voting/rejection (§7, §9) | NEW `firmware/src/fcm.c` | `test_fcm.c`: voting, stale, frozen, clipping, two-IMU no-majority, baro drift, mag range | PASS | new code, not pre-existing Saarthi behaviour |
| R-GPS-1 | GPS disabled in mission, estimator inputs, controller interface (§8) | sensor loader refuses GPS; fcm never sets GPS_NEW | `test_ground_truth_cannot_enter_firmware_path`; fcm test asserts no GPS flag | PASS | — |
| R-GPS-2 | Ground truth cannot reach estimator/controller (§8) | `Truth` only to sensors/recorder/renderer | audit test (type whitelist on every firmware call) | PASS | renderer uses true pose to draw the scene (that is the camera's physics) |
| R-NAV-1 | Drift baseline with specified sensors only (§8) | `gps_denied_baseline.yaml` | 3 seeds, 60 s: max estimate error 381 / 670 / 287 m, aircraft drift 209 / 187 / 119 m; POS_HOLD fell back to ALT_HOLD | PASS (expected drift demonstrated) | uncalibrated accel bias dominates |
| R-NAV-2 | Declared camera/IMU navigation scenario, accuracy vs withheld truth (§8) | companion VO + TF-Luna + `fc.c` odometry input | `vo_square` seeds 1–5: max error 1.8–2.6 m, final 0.3–0.8 m, landing 0.3–0.9 m from home over a 20 m square | PASS (simulated scenario; no real-world accuracy claimed) | not full VIO; flat-ground assumption |
| R-NAV-3 | Tracking loss and recovery (§8) | ODOM timeout → ALT_HOLD fallback; companion frame reset → FC re-anchor | `vo_tracking_loss.yaml` (4 s camera blackout in POS_HOLD) | PASS: fallback to ALT_HOLD within 0.3 s, recovery to POS_HOLD with 1 frame reset, max error 1.23 m | drift during outage (2.3 m landing offset) |
| R-NAV-4a | Indoor navigation (§8) | indoor world + floor texture | `vo_indoor.yaml` | PASS: max error 0.68 m, landing 0.22 m | synthetic texture |
| R-NAV-4b | Low light (§8) | VO exposure gate + mission land rule | `vo_low_light.yaml` | FAIL for navigation capability (VO unusable: 100 % frames underexposed, no auto-exposure modelled); PASS for safe handling (fallback → LAND at t = 9 s, landed 7.2 m from home, no collision) | see finding F-1 |
| R-NAV-6 | Outlier rejection of odometry (§8) | NEW firmware innovation gate; companion quality gate | `test_odometry_gate` (C), low-light reruns | PASS for gross velocity disagreement; FAIL for consistent-but-wrong VO (finding F-1) | needs inertial cross-check (EKF) |
| R-NAV-5 | Companion as separate compute with latency/drops (§8) | `companion/provider.py` modelled timing | busy-drop and latency queue in code; summaries in run JSON | PASS (modelled) | timing PROVISIONAL, not measured on target |
| R-MCU-1 | H7 freeze / heartbeat loss response per design (§9) | `safety_mcu.py` (FW-3, D72, D464) | `test_h7_freeze_cuts_motors_then_in_envelope_parachute` (motors off ≤ 0.2 s); 77 unit tests | PASS (functional model) | airborne G474 failsafe content unspecified in design → PROVISIONAL motors-off |
| R-MCU-2 | Integration levels distinguished (§9) | UI labels, run summaries | Telemetry/Engineering panels; summary `controller`/`output_stage` fields | PASS | — |
| R-MCU-3 | Real HIL (§9) | `docs/HIL.md`, existing serial link | — | BLOCKED (no authorised bench; actuators must not be energised) | — |
| R-PAR-1 | Parachute in-envelope, late, failure (§10) | `parachute.py` | full-loop tests: in-envelope descent ≈ terminal speed; 4 m release TOO_LOW; 9 m OUTSIDE_ENVELOPE but inflated; servo failure → 10.5 m/s impact | PASS | canopy/latch values PROVISIONAL; 1.5 m canopy lands at ~6 m/s (logged hard landing) |
| R-SEC-1 | Security chip via API or labelled double (§10) | `secure_element.py` SE050TestDouble | 77-test suite includes SE050 states/errors/latency/wrap | PASS (test double) | real SE050 applet/config unknown; no PQC acceleration assumed |
| R-VAJ-1 | Real VAJRA endpoints, authenticated exchange (§11) | `netsim/vajra_adapter.py` drives the external Python VAJRA (handshake state machines, NodeService, SecureChannel, transport helpers) | `tests/netsim` 38 passed; GUI session authenticated through relay; clean checkout without VAJRA reports BLOCKED and runs on | PASS with limits | VAJRA is Python, not the Rust implementation named in the brief (not found). The adapter re-implements the controller's socket-bound transport steps (not VAJRA's tested path); drone telemetry goes through `NodeService.active.channel` (no telemetry API, untested in VAJRA); VAJRA's cookie/TTL/rate-limit timers read the host clock, not sim time. See VAJRA_INTEGRATION.md |
| R-VAJ-2 | Corruption/replay rejection as implemented (§11) | VAJRA strict counters / 64-window | netsim tests | PASS | command reordering rejected by design |
| R-VAJ-3 | Loss, partition/rejoin, MTU, priority (§11) | `netsim/link.py`, `mesh.py` | netsim tests | PASS | no RF propagation model |
| R-VAJ-4 | Rekeying (§11) | — | VAJRA has no rekey implementation | BLOCKED (not in VAJRA) | — |
| R-VAJ-5 | ProVerif models run (§11) | — | ProVerif not installed | NOT RUN | queries listed in VAJRA_INTEGRATION.md |
| R-CAM-1 | Scene-dependent onboard camera, calibration, timestamps (§14) | `render/camera.py` | render checks (`logs/render_check`), intrinsics in every Frame, exposure-midpoint stamps | PASS | no motion blur / rolling shutter / auto-exposure |
| R-CAM-2 | 720p30 camera, p95 capture→display ≤ 100 ms (§16) | async post stage | flying soak: 45,816 FPV frames (25.5 fps shown), p95 24.7 ms; nav camera 30 Hz into VO (45,820 frames) | PASS for latency; FAIL for 30 fps FPV display rate | display rate limited by CPU post stage |
| R-GUI-1 | Quick Start, Flight, Telemetry, Engineering, Network, Analysis (§15) | `saarthi/app` | `--smoke` scripted walkthrough, 19 steps: telemetry tab, takeoff, 5 camera views, camera feed, 6 fault injections, VAJRA panel, debug truth, pause/step/resume, record→Analysis→scrub→export, reset, parachute request, back to Quick Start, second session (indoor); screenshots in `logs/smoke/<run>/`; 0 tracebacks | PASS (scripted; found and fixed: Takeoff never armed, Telemetry plot length mismatch, Panda window lost its parent on a second session) | no human usability test; Qt window grabs show the native 3D area black (view captured separately) |
| R-PERF-1 | 1080p ~60 FPS, p95 ≤ 20 ms, p99 ≤ 33.3 ms (§16) | Balanced preset | flying acceptance soak: 93.8 FPS, p95 14.8 ms, p99 17.3 ms (AC) | PASS (AC power; battery throttling observed separately) | CPU-bound Python frame loop |
| R-PERF-2 | 30-minute sustained run (§16) | Benchmark mode 1800 s, OFFBOARD route | five soak attempts: #1 ended at ~22 min, window closed, cause unknown; #2 parked aircraft (arming bug); #3 tree strike at 69 s; #4 crash at 27.7 min past the rendered ground edge (F-5); #5 full 30 min flying, no crash, memory flat, RTF 0.998 | PASS (attempt #5, after three defects fixed) | — |
| R-PERF-3 | Visual Quality 1440p30 evaluated (§16) | preset exists | Visual Quality measured at the display-limited 1701×1530 view: 90.6 FPS, p95 15.5 ms (PERFORMANCE.md) | NOT RUN at 2560×1440 (display cannot host it); measured at 1701×1530 | — |
| R-ASSET-1 | Editable aircraft model, reproducible export, LOD, collision (§12) | Blender script | build_report.json: LOD0 2,464 tris, LOD1, collision glb; glTF loaded and rendered in Panda3D (`logs/render_check/tarot650_glb.png`); found and fixed: carbon parts exported white (procedural node not exportable) | PASS | visual approximation; no CAD; the runtime simulator still uses its procedural model, the glTF is the editable/exportable asset |
| R-MAP-1 | Bennett environment labelled honestly (§13) | `worlds.bennett` | label in UI and docs | PASS | not a survey |
| R-UE-1 | Unreal Engine 5 view, display/input only, geometry shared with physics | `saarthi/ue/*`, `unreal/` (content-only project; editor-Python level builder; in-game Python runtime) | levels for all three worlds built from the physics obstacle list (`scripts/ue_build.py`, build fails on any material compile error); live flights with screenshots (test range calm; Bennett calm and summer preset); `tests/ue` 22 tests (frame conversion with known attitudes, solar position, bridge packets/input/UDP, estimate frame, observer clearance) | PASS | Python-driven view (no C++ module: the .NET Framework SDK that UBT needs is not installed); HUD is engine debug text; geometry is simple (box buildings, ellipsoid trees, no wind sway: that material graph failed to compile and is disabled); keyboard verified with synthetic key events through `saarthi_unreal.bat` (take-off, circle, camera cycle, quit); gamepad not tested |
| R-ENV-1 | Real-world site environment (sun, weather, wind, temperature) | `ue/solar.py` (NOAA solar position for Bennett), `SITE_PRESETS` (Greater Noida winter/summer/monsoon: temperature → air density, 10 m wind with power-law shear, gusts), Unreal sky/haze/fog | `test_solar.py` (solstice noon elevations ±0.3°, due-south winter noon); `test_environment_site.py` (shear law, 41 °C ≈ 9 % thinner air, legacy presets unchanged); Unreal sun direction logged and checked against expected vector | PASS (models) | climate values are typical seasonal conditions, not site measurements: PROVISIONAL; no rain, dust or building wake models |

## Navigation suite at commit bfe6da3 (`scripts/run_nav_suite.py`, `logs/sim/nav_suite_bfe6da3.json`)

Historical: measured before the texture-seed fix (F-7), when each process drew different nav textures.
See the re-run at HEAD below for current numbers.

Attitude error is estimate vs truth while airborne; hover 95 % radius is the true position spread in a POS_HOLD
window, compared with the PCB spec target of ±0.30 m (95 %) at 2–10 m AGL.

| Scenario | Max / final h-error (m) | Landing offset (m) | Roll-pitch RMS / max (°) | Yaw RMS (°) | Hover 95 % radius (m) | Recovery (s) | Notes |
|---|---|---|---|---|---|---|---|
| vo_square s1–s5 | 2.25 / 0.32; 1.56 / 0.22; 5.15 / 4.26; 2.23 / 0.15; 2.19 / 0.47 | 0.23; 0.37; 4.40; 0.26; 0.55 | 1.2–1.8 / 3.6–8.0 | 2.6–3.7 | 0.02; 0.17; 0.22; 0.03; 0.02 | — | seed 3 regressed vs earlier runs (landing 4.4 m) |
| vo_square + gusty | 1.78 / 0.35 | 0.48 | 1.32 / 3.87 | 3.01 | **0.44 (FAIL vs 0.30)** | — | |
| vo_square + fog | 2.24 / 0.48 | 0.56 | 1.31 / 4.42 | 3.26 | 0.02 | — | fog is visual-only |
| vo_square + disturbed sensors | 1.78 / 0.21 | 0.31 | 2.24 / 5.85 | 3.28 | **0.55 (FAIL vs 0.30)** | — | |
| vo_indoor | 0.76 / 0.23 | 0.24 | 0.88 / 2.86 | 3.39 | 0.02 | — | |
| vo_tracking_loss | 0.83 / 0.82 | 0.36 | 0.68 / 1.77 | 2.63 | 0.22 | 0.06 | POS_HOLD on odometry 0.06 s after images return |
| vo_low_light | 6.69 / 6.69 | 7.17 | 0.67 / 0.79 | 2.90 | — | — | VO refused; mission landed |
| vo_gate_latch (4 m/s²) | 5.76 / 4.42 | 0.78 | 2.99 / 14.78 | 2.88 | 0.03 | 0.00 | forced reset path |
| gps_denied_baseline s1–s3 (land rule off) | 304 / 677 / 329 | drift 102 / 135 / 108 | — | — | — | — | expected unaided drift |

## Navigation suite at HEAD after the texture-seed fix (`logs/sim/nav_suite_3f37b5c.json`, 2026-11-16)

Run on commit 3f37b5c plus uncommitted Unreal-runtime/doc edits (no simulator-core changes). Same columns.
Roll-pitch figures are *estimate error*, not attitude motion (see F-9 for the oscillation).

| Scenario | Max / final h-error (m) | Landing offset (m) | Roll-pitch RMS / max (°) | Yaw RMS (°) | Hover 95 % radius (m) | Recovery (s) | Notes |
|---|---|---|---|---|---|---|---|
| vo_square s1–s5 | 1.88 / 0.32; 1.48 / 0.50; 2.42 / 1.03; 2.53 / 0.31; 2.74 / 0.89 | 0.25; 0.47; 0.84; 0.32; 0.94 | 1.2–1.7 / 3.5–5.2 | 2.8–3.4 | 0.03; 0.16; 0.19; 0.03; 0.01 | — | no 4 m outlier with stable textures |
| vo_square + gusty | 1.84 / 0.56 | 0.51 | 1.33 / 3.16 | 3.03 | 0.22 (within 0.30) | — | was 0.44 with that run's textures |
| vo_square + fog | 2.51 / 0.82 | 0.74 | 1.41 / 6.03 | 3.24 | 0.02 | — | fog is visual-only |
| vo_square + disturbed sensors | 2.42 / 0.65 | 0.63 | 2.10 / 5.12 | 3.41 | **0.44 (FAIL vs 0.30)** | — | |
| vo_indoor | 0.85 / 0.23 | 0.22 | 0.92 / 3.31 | 3.39 | 0.02 | — | |
| vo_tracking_loss | 1.28 / 1.27 | 0.18 | 0.70 / 2.00 | 2.64 | 0.22 | 0.06 | |
| vo_low_light | 6.69 / 6.69 | 7.17 | 0.67 / 0.79 | 2.90 | — | — | VO refused; mission landed |
| vo_gate_latch (4 m/s²) | 4.95 / 4.89 | 1.12 | 1.95 / 8.13 | 2.95 | 0.03 | 0.00 | forced reset path |
| gps_denied_baseline s1 | 304 / 304 | drift 102 | — | — | — | — | expected unaided drift |

Single run per seed: differences from the bfe6da3 table show sensitivity to the ground texture, not an
improvement in the navigation stack.

## Navigation scenarios (earlier runs, before the gate/reset/ground fixes)

| Scenario | Seed | Route | Max est. error | Final est. error | Landing offset | Notes |
|---|---|---|---|---|---|---|
| gps_denied_baseline | 1/2/3 | hover 60 s | 381 / 670 / 287 m | — | — | POS_HOLD → ALT_HOLD fallback (no horizontal observability) |
| vo_square (after gating changes) | 1 / 2 / 3 / 4 / 5 | 20 m square, 5 m AGL | 2.58 / 1.82 / 2.37 / 2.20 / 1.97 m | 0.65 / 0.32 / 0.84 / 0.73 / 0.36 m | 0.67 / 0.29 / 0.86 / 0.65 / 0.42 m | ODOMETRY nav source throughout; ≈ 3 % of 80 m route at worst |
| vo_tracking_loss | 2 | hover, 4 s blackout | 1.23 m | 1.15 m | 2.33 m | fallback + recovery as designed |
| vo_indoor | 3 | 6 m box, 2.5 m AGL | 0.68 m | 0.22 m | 0.22 m | — |
| vo_low_light | 1 | (square requested) | 6.7 m | 6.7 m | 7.2 m | VO refused all frames; mission landed at 9 s |
| vo_square + gusty | 1 | 20 m square | 1.92 m | 0.55 m | 0.70 m | 91 odometry samples gated out, no fallback |
| vo_square + fog | 1 | 20 m square | 1.91 m | 0.58 m | 0.64 m | 72 gated out (fog is visual-only) |
| vo_square + disturbed_sensors | 1 | 20 m square | 3.42 m | 0.33 m | 0.25 m | 498 gated out (~18 %); no latch |
| vo_gate_latch (1.2 m/s² common accel bias, 6 s) | 4 | hover | 0.30 m | 0.04 m | 0.29 m | absorbed by continuous VO correction, no rejection |
| vo_gate_latch (4 m/s² common accel bias, 3 s) | 4 | hover | 5.13 m | 4.89 m | 1.16 m | gate latched → ALT_HOLD at 16 s; companion forced frame reset → POS_HOLD at 17.5 s; estimate keeps a 4.9 m offset (no absolute reference to remove it) |

## Findings raised by the simulator

- **F-1 (navigation safety, open):** in an underexposed, noise-dominated nav image the downward VO tracked
  noise and reported near-zero velocity with medium "quality" while the aircraft actually accelerated to 9 m/s.
  The FC's odometry input could not detect it because its own velocity estimate agreed with the wrong VO.
  First observed run diverged to a 2.8 km estimate error and a 60 m runaway climb before the gates existed.
  Mitigations now: firmware velocity-innovation gate, companion quality gate, companion exposure gate
  (thresholds from measured image statistics), mission-level land after 3 s without a position source.
  Recommended fix (not implemented; owner decision): a VO/inertial consistency check in the estimator
  (e.g. EKF with accelerometer-predicted velocity and χ² gating) and modelled auto-exposure.
- **F-2 (firmware robustness, open):** `fc.c` initialises attitude from a single accelerometer sample. If the
  board powers up while the airframe is moving or in free fall, the initial attitude is arbitrary and Mahony
  convergence takes seconds (observed: 15° roll error after 1.5 s). Recommend averaging over a still period.
- **F-3 (G474 design gap):** the documented airborne response to H7 loss is an unspecified "G474-owned failsafe";
  the model uses PROVISIONAL motors-off. The real choice (motors off + chute, hold, or land) needs owner design.
- **F-5 (simulator defect, fixed):** the rendered ground ended at ±320 m on the test range while the physics
  ground is unbounded. In a 28-minute stick-pattern soak the hold point drifted 200 m south (the estimate
  tracked it within ~2.4 m), the nav camera then saw past the ground edge, VO produced sign-wrong velocity
  and the controller ran away into the ground at t = 1,672 s. Fixed: 3 km rendered ground, a
  `left_world_extent` event, and a repeatable OFFBOARD benchmark route. Lesson recorded: physics and
  rendering must share *all* geometry, including the ground extent, not just the obstacle list.
- **F-6 (navigation, open):** over the 30-min flying soak the true height drifted 4.7 → 3.5 m against a 5 m
  OFFBOARD setpoint: the firmware's altitude is baro-only, so the (provisional) baro drift accumulates. The
  declared downward rangefinder is used only by the companion. Recommend fusing rangefinder height (with
  terrain-change gating) in the firmware estimator for low-altitude GPS-denied flight.
- **F-4 (camera mount):** with the provisional FPV position the front prop discs enter the upper image corners.
- **F-7 (simulator defect, fixed):** the procedural nav-camera textures were seeded with Python's built-in
  `hash(str)`, which is randomised per process (PYTHONHASHSEED). Every process therefore saw different ground
  and building textures, so VO results were not reproducible across processes even with identical seeds.
  Fixed with a CRC32 seed (`render/textures.py`); the 6 GPU nav regressions pass with the new textures.
  Navigation-suite numbers measured before this fix came from whichever textures that process drew.
- **F-8 (operations, mitigated in the Unreal pilot):** with the `noida_summer_afternoon` site preset (4 m/s
  westerly at 10 m, gusts σ 1.6 m/s, 41 °C) the scripted take-off in ALT_HOLD drifted downwind into the
  Bennett tree line and struck rotor 2 at 2.8 m/s, 4 s after lift-off. ALT_HOLD holds height only. The
  Unreal bridge now hands over to POS_HOLD (VO) as soon as the aircraft is 0.6 m off the ground; the same
  wind then held position within 0.3–0.6 m. The Qt GUI's Takeoff button still climbs in ALT_HOLD.
- **F-9 (flight control, open):** with VO as the horizontal position source the aircraft oscillates hard in
  attitude: calm air, test range, measured on sim truth over 3 s windows: POS_HOLD hover up to 14° roll /
  12.5° pitch; OFFBOARD with a fixed setpoint up to 24° / 22°; flying the 1 m/s circle, roll −13…+17° and
  pitch −24…+17° within single seconds. ALT_HOLD (no position loop) stays within ~2°. Position error stays
  small (hover spec met in calm air), so earlier evidence did not show it; the Unreal FPV view made it
  visible. Likely cause: VO velocity noise/latency through the firmware's position/velocity gains. Needs a
  tuning/estimator decision by the owner (filtering the odometry velocity, lower velocity-loop gain, or
  latency compensation); not changed here. It predates today's Unreal/climate changes: the 07:30 acceptance
  soak recording (`gui_test_range_20261116_073033`) shows the same behaviour (1-s windows, 95th-percentile
  peak-to-peak roll 18.4°, max |roll| 23.2°). The Unreal HUD shows sim-truth and Unreal-actor attitude side by side
  (they agree to 0.1°, which is how the Unreal view was ruled out as the cause).
