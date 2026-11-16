# Measured performance on the target laptop

Audience: whoever decides whether the simulator meets the brief's laptop targets.

## Machine and conditions

Samsung Galaxy Book6 Ultra; Intel Core Ultra 7 356H (16 cores); 31.4 GB RAM; NVIDIA GeForce RTX 5070 Laptop
GPU 8151 MiB (driver 616.92, OpenGL 4.6); Windows 11 Home 10.0.26320; Windows "Balanced" power plan.
Power source changed during the session and is recorded per run (battery unless stated). The discrete GPU
is selected through a per-app Windows GPU preference (FOUNDATION_DECISION.md); the GUI reports the active
OpenGL renderer and warns if it is not NVIDIA. GPU power limit is not reported by nvidia-smi on this machine.
Thermal: GPU stayed at 40–46 °C and 10–13 W in every GUI run (P4/P5 states): the frontend is CPU-bound,
not GPU-bound. CPU temperature/package power not accessible without vendor tools: unknown.

## Interactive simulator (GUI, 1920×1080 window, Balanced preset, seed 1)

Window client area 1701×1530 physical px at 1920×1080 requested size (display scaling); internal render
resolution = window size (no upscaling, no frame generation). 10 s warm-up excluded. Workload: Saarthi
firmware SITL at 1 kHz, 8 sensor instances, G474 model, parachute model, companion VO on the 30 Hz nav
camera, VAJRA telemetry at 5 Hz over the emulated mesh, recording at 50 Hz, Camera panel showing the
1280×720 FPV feed (worst case for the frame loop).

**Correction (found during review):** every benchmark run in the first table below, including the first
completed 30-minute soak, measured a **parked** aircraft. The benchmark script requested arming at 80 %
throttle and the firmware correctly denied it (arming requires ≤ 10 % throttle in ALT_HOLD), so the vehicle
sat on its gear (true height 0.2 m for all 1,781 s). The simulation, sensors, firmware, VO, VAJRA, rendering
and camera workload ran in full, but ground contact was active and the camera views were static. The script
was fixed (arm at zero throttle, climb after the firmware reports armed) and the flying runs are in the
second table.

### Parked-aircraft runs (workload valid, not a flight)

| Run | World | Power | Duration | FPS mean | Frame p50 / p95 / p99 ms | > 50 ms | RTF mean (min) | FPV shown | Capture→display p95 |
|---|---|---|---|---|---|---|---|---|---|
| initial build | test range | battery | 40 s | 14.5 | 90.6 / 99.6 / 101.5 | 293 | 0.73 (0.70) | 357 | 70 ms |
| + camera noise bank, buffer gating, contact early-out | test range | battery | 40 s | 99.9 | 9.8 / 18.0 / 20.6 | 3 | 1.00 (0.99) | 11 (gating bug) | — |
| + FPV buffer active while viewed, async post stage | test range | battery | 40 s | 55.5 | 16.6 / 30.6 / 36.2 | 3 | 1.00 (0.98) | 1,111 | 53.5 ms |
| same build | test range | AC | 60 s | 38.9 | 22.3 / 46.5 / 54.4 | 37 | 1.00 (0.96) | 1,592 | 59.9 ms |
| **30-min soak** | Bennett campus | battery → AC at 05:16 | 1,800 s | 67.1 | 13.2 / 22.0 / 76.5 | 1,253 | 0.984 (0.72) | 42,361 | 34.9 ms |

### Flying runs (aircraft airborne in POS_HOLD on VO, stick pattern flown)

| Run | World | Power | Duration | FPS mean | Frame p50 / p95 / p99 ms | > 50 ms | RTF mean | FPV shown | Capture→display p95 | Airborne |
|---|---|---|---|---|---|---|---|---|---|---|
| fixed benchmark | Bennett campus | AC | 60 s | 85.3 | 11.2 / 16.4 / 18.8 | 1 | 0.998 | 1,726 (28.8 fps) | 26.2 ms | yes, 6.1 m |
| stick-pattern soak | Bennett campus | AC | 1,800 s | 75.3 | 13.2 / 19.0 / 21.8 | 32 | 0.999 | 44,683 | 29.5 ms | no: tree strike at t = 69 s (benchmark pattern wandered) |
| stick-pattern soak | test range | AC | 1,800 s | 91.3 | 10.4 / 15.7 / 19.0 | 30 | 0.998 | 45,708 | 26.4 ms | 27.7 min, then crash past the rendered ground edge (finding F-5, fixed) |
| **OFFBOARD 20 m circle soak (acceptance run)** | test range | AC | 1,800 s | **93.8** | **10.3 / 14.8 / 17.3** | 30 | **0.998** (min 0.916) | 45,816 (25.5 fps) | **24.7 ms** | **yes, 99.9 % of samples, 1,786 m flown** |

Acceptance soak detail (`logs/bench/interactive_test_range_Balanced_20261116_073033.json`, recording
`logs/sim/gui_test_range_20261116_073033`): OFFBOARD for all 58 trend samples; companion VO 45,789 OK / 31 not
OK, 0 resets, odometry the navigation source 100 % of the time; max horizontal estimate error 5.6 m (0.3 % of
distance flown), final 4.3 m; rolling p95 13.9–15.6 ms throughout; working set 412–454 MB (flat); GPU ≤ 45 °C,
≤ 558 MiB; zero tracebacks. True height drifted 4.7 → 3.5 m against the 5 m setpoint (provisional baro drift
model accumulating in the baro-fused altitude; rangefinder is not fused by the firmware).

Parked soak detail (30 s trend samples in `logs/bench/interactive_bennett_Balanced_20261116_053303.json`):
steady-state rolling p95 18–24 ms and RTF 1.00 for 1,680 of 1,800 s. One degraded window, t ≈ 700–830 s
(RTF 0.72, p95 ≈ 85 ms, 1,250 overload frames), coincided with the GPU dropping to power state P5 on battery
and ended within ~20 s of the kernel's "Power source change" event (AC connected at 05:16:28). No crash;
final mode POS_HOLD on VO; companion processed 42,384 frames (0 busy drops, 1 frame reset).
Memory: working set 474 → 553 MB over 30 min, caused by the in-memory recording buffer (≈ 90k rows); the
recorder now spills to disk every 3,000 rows (`test_recorder.py`), verification run below.

Verification after the recorder fix (Bennett, Balanced, 300 s, AC): working set 482 → 449 MB (flat/decreasing
after warm-up, 30 s samples), 76.5 FPS mean, p95 18.9 ms, RTF 0.999, recording written normally.

Run-to-run variance is large (the same build measured 55.5 FPS and 38.9 FPS in consecutive runs; the plain
Panda3D probe also moved from 540 to 383 FPS), so single runs should not be compared at better than ~±30 %.

## Graphics presets (Bennett campus, AC, 60 s each, flying the clearance-checked route at 20 m AGL)

| Preset | 3D view px | FPS | p50 / p95 / p99 ms | RTF | FPV shown | Capture→display p95 |
|---|---|---|---|---|---|---|
| Balanced (4× MSAA, 2048 shadows) | 1701×1530 | 90.5 | 10.7 / 15.6 / 17.7 | 0.998 | 1,734 | 25.3 ms |
| Visual Quality (8× MSAA, 4096 shadows) | 1701×1530 | 90.6 | 10.6 / 15.5 / 17.5 | 0.998 | 1,737 | 24.8 ms |
| Performance (no MSAA, 1024 shadows) | 1701×1530 | 74.6 | 13.2 / 18.8 / 20.8 | 0.998 | 1,680 | 24.8 ms |

The frame loop is CPU-bound, so GPU-side quality costs nothing measurable. The Performance preset measured
slower in two runs; the cause was not identified, so on this machine it offers no benefit. Visual Quality was
requested at 2560×1440 but the display (2880×1620 physical at OS scaling) limits the 3D view to 1701×1530
physical pixels (≈2.6 MP versus 3.7 MP for 1440p), so the brief's 1440p evaluation is NOT RUN as specified.

## Foundation probes (same scene footprint, 1080p + 720p camera readback)

| | Isaac Sim 6.1.0-rc.26 (battery) | Isaac Sim (AC) | Panda3D on RTX (battery) | Panda3D on RTX (AC) |
|---|---|---|---|---|
| FPS / p95 / p99 | 39.9 / 37.0 / 77.9 ms | 45.0 / 26.7 / 74.9 ms | 540 / 2.4 / 3.1 ms | 383 / 3.7 / 4.7 ms |
| Startup | 37.3 s | 29.4 s | 1.2 s | 1.2 s |
| GPU memory | 2,451 MiB | 2,527 MiB | 382 MiB | 926 MiB |

## Headless (lockstep) real-time factor

| Workload | RTF |
|---|---|
| Plant + 8 sensors + firmware, no camera (1 kHz) | 3.9–4.8× |
| + companion VO with headless nav-camera rendering | 2.1–3.9× |
| Legacy single-sensor SITL (`run_sitl.py`) | ≈ 7× |

## Against the brief's provisional targets (acceptance soak, AC power)

| Target | Result | Status |
|---|---|---|
| 1080p ≈ 60 FPS, Balanced, telemetry + recording, flying | 93.8 FPS mean over 30 min, Camera panel open | PASS |
| p95 ≤ 20 ms, p99 ≤ 33.3 ms; stalls reported separately | p95 14.8 ms, p99 17.3 ms; 30 frames > 50 ms (max 178 ms) | PASS |
| 720p camera at 30 captured fps, p95 capture→display ≤ 100 ms | 45,816 frames shown / 1,800 s = 25.5 fps; p95 24.7 ms | latency PASS; 30 fps display rate FAIL (CPU post stage) |
| Fixed steps, RTF ≈ 1.0 interactive | mean 0.998 (min 0.916); 33 overload frames counted | PASS |
| Visual Quality 1440p30 | not run | NOT RUN |
| Headless ≥ real time | 2.1–4.8× | PASS |
| 30-min run without crash or unbounded memory growth | flying, no crash, memory flat after the recorder fix | PASS |
| On battery | earlier parked soak showed a throttling window (RTF 0.72 for ~2 min) on battery | not an acceptance condition; reported |

Largest remaining cost: Python-side FPV post-processing and GPU→RAM copies in the frame thread. Next
optimisation (not done): move distortion + noise into a GPU fragment shader and read back only the final
720p image at 30 Hz; run the 1 kHz simulation in a worker process to decouple it from GUI frame time.
