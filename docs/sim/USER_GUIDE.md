# Saarthi Flight Simulator: user guide

Audience: anyone flying the simulator or running experiments on this laptop.

## Install and launch

Use a short checkout path (e.g. `C:\src\isac`) or enable Windows long paths: PySide6 installs files whose
full path exceeds 260 characters under deep directories. `setup_sim.bat` also sets a per-user Windows GPU
preference (high performance) for the simulator's interpreters; skip with `SAARTHI_SKIP_GPU_PREF=1`.

```bat
scripts\setup_sim.bat          :: once: creates .venv-sim, installs the lockfile, builds firmware, runs core tests
scripts\saarthi_sim.bat        :: launches the GUI (Quick Start)
```
Headless runs (no GPU needed unless the scenario uses camera navigation):
```bat
.venv-sim\Scripts\python.exe scripts\sim_run.py configs\sim\scenarios\vo_square.yaml
```
Outputs go to `logs\sim\<run>\` (`trace.csv.gz`, `events.json`, `summary.json`, `scenario.json`).

## Quick Start

Choose aircraft (provisional Tarot 650-class), world, environment preset, navigation, safety-MCU model,
graphics quality and seed, then **Start flight**. Choices persist; **Reset to defaults** clears them.

- Worlds: offline test range; Bennett-inspired campus (footprints traced from the university's published
  plan, heights estimated, trees procedural — not a survey); indoor course.
- Environment: calm, gusty (wind + turbulence + a scripted gust; physical), indoor, low light, fog
  (visual-only; affects cameras and therefore VO), disturbed sensors (wind + common pressure disturbance).
- Graphics presets (Performance / Balanced / Visual Quality) change only MSAA and shadow-map size.
  They never change physics, sensors, the controller or research-camera settings.

## Flying

| Input | Action |
|---|---|
| Enter / toolbar **Arm** | arm request (retried briefly while the estimator settles; denial is shown) |
| Backspace / **Disarm**, **Kill** | disarm on ground / immediate motor stop |
| **Takeoff** | ALT_HOLD + climb for ~4 s |
| 1 2 3 4 | STABILIZE, ALT_HOLD, POS_HOLD, LAND |
| W / S | throttle (ALT/POS: climb/descend around a held centre) |
| A / D | yaw |
| Arrow keys | pitch / roll |
| P, toolbar Pause/Step/Reset | pause, single control step, restart scenario |
| C | cycle view: Chase, Orbit, FPV camera, Ground observer, Top down |
| F12 / **Screenshot** | 3D view + window PNGs to `logs\screenshots` |
| **● Record** | start/stop recording; saved recording opens in Analysis |
| Gamepad | right stick roll/pitch, left stick yaw/throttle (XInput/HID via Panda3D) when detected |

POS_HOLD and OFFBOARD need a horizontal position source. With camera navigation the firmware uses the
companion's odometry (status `ODOM_OK`); without it the firmware falls back to ALT_HOLD (`MODE_FALLBACK`)
and the aircraft drifts. This is the expected GPS-denied behaviour, not a bug.

## Panels

- **Telemetry**: mode/fallbacks, arm state, estimated attitude/position/velocity, height (reference: takeoff
  point, baro-fused), nav source, VO quality, battery, ESC outputs, G474 state, parachute, VAJRA link,
  RTF; colour-coded health of all eight sensor instances as the firmware sees them. The red "ground truth"
  readout is a DEBUG overlay; the controller never sees it.
- **Camera**: the simulated FPV feed (1280×720) and the downward nav camera (320×240). Status line shows
  sequence number, capture timestamp (exposure midpoint), dropped frames and render→display latency.
- **Engineering**: fault injection (IMU bias/freeze/dropout, baro drift, SPI5 bus stall, common vibration,
  pressure and magnetic disturbances, motor failure, H7 freeze/reset, H7↔G474 link loss), aircraft
  parameter table with provenance/status, integration-level labels.
- **Network**: VAJRA state, handshake timing, per-link counters (sent/delivered/lost/corrupted/duplicated/
  queue drops), authentication rejection events.
- **Analysis**: open a recording; estimate-vs-truth error and height plots with event markers; slider for
  **state playback** (replays recorded states; not re-simulation — use `sim_run.py` with the same seed
  to re-simulate); export plots.

## What is real and what is modelled

| Item | Status |
|---|---|
| Flight controller | Saarthi `fc.c` (existing) + `fcm.c` (NEW multi-sensor front end) compiled for the host: software-in-the-loop, not MCU emulation |
| Safety MCU | functional model of documented G474 behaviour; undocumented items PROVISIONAL |
| VAJRA | the real Python implementation (external checkout) over an emulated mesh |
| Aircraft | provisional parameterised approximation; no CAD, bench or flight data |
| Camera navigation | companion downward optical-flow VO (declared addition), laptop CPU with modelled companion timing |
| HIL | not connected |
