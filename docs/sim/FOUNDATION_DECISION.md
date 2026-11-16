# Foundation decision: desktop simulator (2026-11-16)

Status: DECIDED, reversible at the renderer boundary. Research table:
[../research/SIMULATOR_COMPARISON.md](../research/SIMULATOR_COMPARISON.md) (web research, performance column
estimated). This document supersedes that column with measurements.

## Decision

1. **One simulation core owns aircraft state**: Python plant (fixed step, documented integrator) +
   the existing portable C11 Saarthi firmware (`firmware/src/fc.c`) in lockstep through FCW frames.
   It runs headless with no GPU and no Kit, as `AGENTS.md` requires for tests.
2. **Rendering, onboard camera and GUI are a replaceable frontend** that consumes timestamped state
   and never integrates the vehicle. Default frontend: **Panda3D 1.10.15** (BSD, pip-installable).
3. Isaac Sim scripts in this repository are kept untouched and still work; Isaac is not a
   dependency of the new desktop simulator.
4. **Unreal Engine** is being installed by the owner (2026-11-16). It will be benchmarked as the
   second rendering candidate with the same probe workload once available. An Unreal frontend
   would consume the same state stream; the core does not change.

## Measured probe (same laptop, same session)

Workload: 1920×1080 window, kinematically posed quad on the same 20 m circle over the Bennett
plan footprint (`configs/bennett_replica.json`), 1280×720 onboard RGB read back every other frame,
240 warm-up + 1800 measured frames, no vsync. Probe scripts: `scripts/probes/`.

| Metric | Isaac Sim 6.1.0-rc.26 (RaytracedLighting) | Panda3D 1.10.15 on Intel iGPU | Panda3D 1.10.15 on RTX 5070 |
|---|---|---|---|
| Startup to first frame | 37.3 s | 1.4 s | 1.2 s |
| Mean FPS | 39.9 | 93.2 | 540.0 |
| Frame time p50 / p95 / p99 (ms) | 23.7 / 37.0 / 77.9 | 8.7 / 17.3 / 18.2 | 1.8 / 2.4 / 3.1 |
| Frames > 50 ms | 56 | 0 | 0 |
| Onboard 720p frames delivered | 0 / 900 (annotator returned no data; undiagnosed) | 900 / 900 | 900 / 900 |
| GPU memory (sampled peak) | 2451 MiB | n/a (iGPU) | 382 MiB |

Conditions: Samsung Galaxy Book6 Ultra (NP-model "PAMC"), Intel Core Ultra 7 356H 16C/16T,
31.4 GB RAM, RTX 5070 Laptop 8151 MiB, NVIDIA driver 616.92, Windows 11 Home 10.0.26320,
**on battery, Balanced power plan**, 1080p windowed. GPU power limit not reported by nvidia-smi.

Re-measured on AC power later the same day: Isaac Sim startup 29.4 s, 45.0 FPS, p50/p95/p99 21.6 / 26.7 /
74.9 ms, 58 frames > 50 ms, 2,527 MiB, onboard annotator again 0 / 900 frames; Panda3D 383 FPS, p95 3.7 ms.

Caveats (kept visible on purpose):
- Isaac was not tuned (default RaytracedLighting, no settings work); tuning could improve it.
- The two scenes match in footprint and building geometry only: the Isaac replica also has
  textures, tree crowns and RTX lighting; the Panda3D probe had flat colours and one shadow map.
- Isaac's "0 camera frames" is a probe result, not proof Isaac cannot deliver frames.
- Isaac Sim's published minimum is 16 GB VRAM; this GPU has 8 GB.
- Panda3D picked the Intel iGPU by default (Optimus). Per-app GPU preference was set; see below.

## Re-scored with measurements

Physics/sensor fidelity and custom-controller integration are scored equal because the same core
is used under either frontend. Weights unchanged from the brief.

| Candidate | Ctrl/GPS-denied 25% | Physics+sensors 25% | Laptop perf 25% (measured) | Graphics 10% | Maint. 10% | Usability 5% | Total |
|---|---|---|---|---|---|---|---|
| Shared core + Panda3D | 5 | 4 | 5 (p95 2.4 ms, 0.4 GB) | 3 | 4 | 4 | **4.40** |
| Shared core + Isaac Sim | 5 | 4 | 2 (p95 37 ms, stalls, below VRAM min) | 5 | 3 | 2 | 3.65 |
| Shared core + Unreal 5 | 5 | 4 | 4 (see below) | 5 | 3 | 4 | 4.25 |

(Totals recomputed 2026-11-16; the earlier 4.35 / 3.60 were arithmetic slips. Ranking unchanged.)

**Unreal 5.8.4 (installed 2026-11-16, `D:\UE_5.8`), measured as a second view on the same core** — not the
identical probe: no 720p onboard readback (the nav camera stays on Panda3D by design), and the full
simulation core ran alongside. 1920×1080, Epic scalability, Lumen + virtual shadow maps, AC power:
test range 82.5 FPS (p95 13.7 ms, p99 14.7 ms); Bennett 80.3 FPS (p95 13.8 ms, p99 14.4 ms); 0 frames > 50 ms
per 1,800 (wall-clock frame intervals); sim RTF 1.00. Startup ~8 s after shader compilation. Outcome: Unreal is added as the
**high-fidelity view** (`scripts\saarthi_unreal.bat`, docs/sim/UNREAL_VIEW.md); the Qt/Panda3D GUI stays the
engineering frontend (telemetry, analysis, fault panels) and the source of the deterministic nav camera.

## GPU selection (machine setting written by this project)

Registry values under `HKCU\Software\Microsoft\DirectX\UserGpuPreferences`, value
`GpuPreference=2;` (high performance) for:
- `<repo>\.venv-sim\Scripts\python.exe`
- `C:\isaacsim\kit\python\python.exe` (the venv's real interpreter)

Revert: `reg delete HKCU\Software\Microsoft\DirectX\UserGpuPreferences /v "<path>" /f` for each.
The launcher reports the active OpenGL renderer string and warns if it is not NVIDIA.
