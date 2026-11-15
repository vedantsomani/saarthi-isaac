# Requirement-to-evidence matrix (desktop simulator)

Audience: reviewers deciding what the simulator can and cannot be trusted for.
Status values: PASS, FAIL, NOT RUN, BLOCKED. Evidence paths under `logs/` are local, git-ignored run outputs;
commands regenerate them. Dates: 2026-11-16, Samsung Galaxy Book6 Ultra (see PERFORMANCE.md for the machine).

| ID | Requirement (brief §) | Implementation | Test / evidence | Result | Known limitation |
|---|---|---|---|---|---|
| R-BUILD-1 | Reproducible setup, launch, saved settings (§17) | `scripts/setup_sim.bat`, `saarthi_sim.bat`, `requirements-sim.lock`, QSettings | GUI launched via `-m saarthi.app.main --autostart` repeatedly; settings persist across runs | PASS (this machine) | Clean-checkout setup on a second machine NOT RUN |
| R-PHY-1 | Unit/frame checks, quaternion convention (§5) | `simcore/frames.py` | `test_quaternion_*`, `test_frame_conversions`, `test_panda_hpr_matches_ned_attitude` | PASS | — |
| R-PHY-2 | Hover thrust balance (§17) | `vehicle.py` | `test_hover_thrust_balance` (|a_z| < 1e-3 m/s²) | PASS | provisional kT |
| R-PHY-3 | Motor mixing / torque signs match firmware (§6) | rotor table shared with `fc.h` params | `test_motor_torque_signs_match_firmware_mixer` (4 rotors) | PASS | — |
| R-PHY-4 | Integrator convergence, rate selection (§5) | RK4 + exact rotor lag | rigid body ≥8× error drop per halving (1.9e-10 m @1 ms); full plant first order, 0.26 mm/s aggressive manoeuvre @1 kHz | PASS (documented first-order battery coupling) | explicit battery-voltage coupling |
| R-PHY-5 | Battery sag, capacity, RC response (§6) | `battery.py` | `test_battery_sag_and_discharge` | PASS | generic LiPo OCV curve |
| R-PHY-6 | Collision, landing, no tunnelling (§6) | gear/prop-tip penalty contact, sphere-vs-prism | `test_drop_landing_contact_and_rest` (impact speed within 10 % of √(2gh), rests on gear); `collision_drift_case` scenario (wall strike → prop strike event) | PASS | penalty contact stiffness provisional |
| R-PHY-7 | Wind, gusts, turbulence (§6) | `environment.py` Gauss-Markov + discrete 1-cos gusts | `gusty` preset used in GUI; no quantitative gust-response test | NOT RUN (quantitative) | Dryden-like variance only |
| R-TIME-1 | Fixed-step plant independent of render FPS (§5) | integer-µs clock, accumulator, step cap | GUI benchmarks at 18–100 FPS all hold RTF ≈ 1.0; overload frames counted | PASS | Windows not hard real-time |
| R-TIME-2 | Deterministic seeded replay (§5, §17) | seeded RNG per instance | `test_deterministic_replay_bit_identical` | PASS (non-camera runs, this machine) | camera runs depend on GPU rasterisation |
| R-TIME-3 | Bounded queues, overload reporting (§5) | see ARCHITECTURE_SIM.md queue table | companion busy-drop counter, FPV worker drop counter, overload_frames in bench JSON | PASS | — |
| R-SEN-1 | Four distinct IMUs, three baros, one mag, independent errors (§7) | `sensors.py` | `test_stationary_sensor_statistics_and_independence` (per-instance σ within 30 % of configured, cross-correlation < 0.15, distinct biases) | PASS | datasheet values unverified |
| R-SEN-2 | Fault injection with logged injection/detection/action (§7) | `Fault`, `FaultSet`, `fault_detection()` | `test_injected_imu_bias_detected_by_firmware_and_logged` (detected < 0.1 s, used mask excludes IMU2) | PASS | — |
| R-SEN-3 | Common-mode effects are not voted away (§7) | shared vibration/pressure/mag sources | `test_shared_pressure_disturbance_is_common_mode_not_rejected` | PASS | — |
| R-SEN-4 | Firmware-side voting/rejection (§7, §9) | NEW `firmware/src/fcm.c` | `test_fcm.c`: voting, stale, frozen, clipping, two-IMU no-majority, baro drift, mag range | PASS | new code, not pre-existing Saarthi behaviour |
| R-GPS-1 | GPS disabled in mission, estimator inputs, controller interface (§8) | sensor loader refuses GPS; fcm never sets GPS_NEW | `test_ground_truth_cannot_enter_firmware_path`; fcm test asserts no GPS flag | PASS | — |
| R-GPS-2 | Ground truth cannot reach estimator/controller (§8) | `Truth` only to sensors/recorder/renderer | audit test (type whitelist on every firmware call) | PASS | renderer uses true pose to draw the scene (that is the camera's physics) |
| R-NAV-1 | Drift baseline with specified sensors only (§8) | `gps_denied_baseline.yaml` | 3 seeds, 60 s: max estimate error 381 / 670 / 287 m, aircraft drift 209 / 187 / 119 m; POS_HOLD fell back to ALT_HOLD | PASS (expected drift demonstrated) | uncalibrated accel bias dominates |
| R-NAV-2 | Declared camera/IMU navigation scenario, accuracy vs withheld truth (§8) | companion VO + TF-Luna + `fc.c` odometry input | `vo_square` seed 1: max error 1.94 m, final 0.23 m, landed 0.31 m from home over a 20 m square | PASS (1 seed; see NAV table below for more) | not full VIO; flat-ground assumption |
| R-NAV-3 | Tracking loss and recovery (§8) | ODOM timeout → ALT_HOLD fallback; reset counter re-anchoring | `vo_tracking_loss.yaml` | NOT RUN (pending) | — |
| R-NAV-4 | Low light / low texture / indoor (§8) | presets + indoor world | `vo_low_light.yaml`, `vo_indoor.yaml` | NOT RUN (pending) | — |
| R-NAV-5 | Companion as separate compute with latency/drops (§8) | `companion/provider.py` modelled timing | busy-drop and latency queue in code; summaries in run JSON | PASS (modelled) | timing PROVISIONAL, not measured on target |
| R-MCU-1 | H7 freeze / heartbeat loss response per design (§9) | `safety_mcu.py` (FW-3, D72, D464) | `test_h7_freeze_cuts_motors_then_in_envelope_parachute` (motors off ≤ 0.2 s); 77 unit tests | PASS (functional model) | airborne G474 failsafe content unspecified in design → PROVISIONAL motors-off |
| R-MCU-2 | Integration levels distinguished (§9) | UI labels, run summaries | Telemetry/Engineering panels; summary `controller`/`output_stage` fields | PASS | — |
| R-MCU-3 | Real HIL (§9) | `docs/HIL.md`, existing serial link | — | BLOCKED (no authorised bench; actuators must not be energised) | — |
| R-PAR-1 | Parachute in-envelope, late, failure (§10) | `parachute.py` | full-loop tests: in-envelope descent ≈ terminal speed; 4 m release TOO_LOW; 9 m OUTSIDE_ENVELOPE but inflated; servo failure → 10.5 m/s impact | PASS | canopy/latch values PROVISIONAL; 1.5 m canopy lands at ~6 m/s (logged hard landing) |
| R-SEC-1 | Security chip via API or labelled double (§10) | `secure_element.py` SE050TestDouble | 77-test suite includes SE050 states/errors/latency/wrap | PASS (test double) | real SE050 applet/config unknown; no PQC acceleration assumed |
| R-VAJ-1 | Real VAJRA endpoints, authenticated exchange (§11) | `netsim/vajra_adapter.py` (external Python VAJRA) | `tests/netsim` 38 passed; GUI session authenticated through relay | PASS | VAJRA is Python, not the Rust implementation named in the brief (not found) |
| R-VAJ-2 | Corruption/replay rejection as implemented (§11) | VAJRA strict counters / 64-window | netsim tests | PASS | command reordering rejected by design |
| R-VAJ-3 | Loss, partition/rejoin, MTU, priority (§11) | `netsim/link.py`, `mesh.py` | netsim tests | PASS | no RF propagation model |
| R-VAJ-4 | Rekeying (§11) | — | VAJRA has no rekey implementation | BLOCKED (not in VAJRA) | — |
| R-VAJ-5 | ProVerif models run (§11) | — | ProVerif not installed | NOT RUN | queries listed in VAJRA_INTEGRATION.md |
| R-CAM-1 | Scene-dependent onboard camera, calibration, timestamps (§14) | `render/camera.py` | render checks (`logs/render_check`), intrinsics in every Frame, exposure-midpoint stamps | PASS | no motion blur / rolling shutter / auto-exposure |
| R-CAM-2 | 720p30 camera, p95 capture→display ≤ 100 ms (§16) | async post stage | GUI bench: 1,592 FPV frames / 60 s (26.5 Hz), p95 53–60 ms | PASS for latency; FAIL marginal for 30 Hz (26.5 Hz shown) | display rate limited by CPU post stage |
| R-GUI-1 | Quick Start, Flight, Telemetry, Engineering, Network, Analysis (§15) | `saarthi/app` | exercised by scripted benchmark sessions; manual walkthrough by the owner NOT RUN | PASS (scripted) | no human usability test |
| R-PERF-1 | 1080p ~60 FPS, p95 ≤ 20 ms, p99 ≤ 33.3 ms (§16) | Balanced preset | see PERFORMANCE.md | FAIL with Camera panel open (p95 30–47 ms); PASS-borderline with Telemetry panel (p95 18 ms) | CPU-bound Python frame loop |
| R-PERF-2 | 30-minute sustained run (§16) | Benchmark mode 1800 s | `logs/bench/soak_*` | NOT RUN (in progress) | — |
| R-PERF-3 | Visual Quality 1440p30 evaluated (§16) | preset exists | — | NOT RUN | — |
| R-ASSET-1 | Editable aircraft model, reproducible export, LOD, collision (§12) | Blender script | build_report.json: LOD0 2,464 tris, LOD1, collision glb | PASS | visual approximation; no CAD |
| R-MAP-1 | Bennett environment labelled honestly (§13) | `worlds.bennett` | label in UI and docs | PASS | not a survey |

## Navigation scenarios (withheld-truth scoring)

| Scenario | Seed | Route | Max est. error | Final est. error | Landing offset | Notes |
|---|---|---|---|---|---|---|
| gps_denied_baseline | 1/2/3 | hover 60 s | 381 / 670 / 287 m | — | — | POS_HOLD → ALT_HOLD fallback (no horizontal observability) |
| vo_square | 1 | 20 m square, 5 m AGL | 1.94 m | 0.23 m | 0.31 m | ODOMETRY nav source throughout |
