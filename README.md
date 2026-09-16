PRAHARI — shielded belief-space navigation for GPS-denied autonomous flight.
============================================================================

PRAHARI is the active research-platform development branch of the Saarthi
autonomous-flight simulator. Its research question is whether explicit estimator
belief improves navigation under GNSS denial relative to point-estimate learning and
a strong uncertainty-aware classical baseline, and whether a finite-state runtime
shield reduces modeled safety violations at an acceptable efficiency cost.

The repaired final evidence pipeline is complete and loader-validated: 1,680
matched S0-S13 trials, 8,402 cryptographically bound per-run artifacts, and a
56-output publication bundle are retained under the ignored `logs` tree. The
generated result is negative for learned-policy autonomy (C=0.812, P=0.002,
B=0.000, BS=0.000 mission success), while the shield reduces residual P1-P8
violations (B=0.686, BS=0.076). PRAHARI v1.0 is **verified within its documented
simulation and hardware boundaries**: the clean headless and windowed S16 missions
pass, and no superiority claim is supported. The remaining boundaries are explicit
mock-HIL/no-MCU evidence and approximate (not surveyed) campus masses.
Phases 0–22 have completed their evidence audit; the preserved baseline and implemented modules
are documented with their individual evidence boundaries,
covering the preserved Saarthi baseline, automata/formal shield, measurement and
belief stack, classical and learned navigation, matched experiments, Bennett/weather,
manual control, infrastructure assessment, HIL host bridge, compiled embedded shield,
and a measured physical single-drone professor demo. Phase-by-phase evidence and
open work are tracked in
[`docs/PRAHARI_STATUS.md`](docs/PRAHARI_STATUS.md). The preserved baseline is the
annotated Git tag `saarthi-v0.1-verified` at commit `92a4d91`.
The run-artifact and fairness contract is documented in
[`docs/REPRODUCIBILITY.md`](docs/REPRODUCIBILITY.md).

The Phase 3 property contract and shield claim boundary are documented in
[`docs/SAFETY_PROPERTIES.md`](docs/SAFETY_PROPERTIES.md) and
[`docs/SHIELD.md`](docs/SHIELD.md). The pure paired counterexample can be run with
`scripts\run_counterexample_demo.bat --output-dir logs\phase3_counterexample`.
The research measurement boundary and sensor-source provenance are documented in
[`docs/SENSORS.md`](docs/SENSORS.md).
The translational belief, covariance, timing, and evaluator boundary are documented
in [`docs/ESTIMATION.md`](docs/ESTIMATION.md).
The deterministic measurement-boundary fault, replay, audit, and manifest semantics
are documented in [`docs/FAULT_INJECTION.md`](docs/FAULT_INJECTION.md).
The strong classical comparator, its four-term objective, truth boundary, denial
behavior, and controller bridge are documented in
[`docs/CLASSICAL_BASELINE.md`](docs/CLASSICAL_BASELINE.md).
The separate Phase 8 high-level RL world, observation contract, curriculum, and
8-GB capacity evidence are documented in
[`docs/RL_ENVIRONMENT.md`](docs/RL_ENVIRONMENT.md).
The matched-capacity point-estimate PPO contract, launcher, and artifact schema
are documented in [`docs/POINT_POLICY.md`](docs/POINT_POLICY.md).
The matched belief-conditioned policy and negative covariance-ablation result
are documented in [`docs/BELIEF_POLICY.md`](docs/BELIEF_POLICY.md).
The identical-checkpoint PRAHARI shield ablation is documented in
[`docs/SHIELDED_POLICY.md`](docs/SHIELDED_POLICY.md).
The fixed S0–S16 matched experiment registry and aggregation contract are
documented in [`docs/EXPERIMENTS.md`](docs/EXPERIMENTS.md).
The fail-closed 30-seed protocol, exact commands, 16 figures, and seven final
tables are documented in
[`docs/FINAL_EVALUATION.md`](docs/FINAL_EVALUATION.md).
The paper-ready outline and independent Phase 22 evidence audit are in
[`docs/PAPER_OUTLINE.md`](docs/PAPER_OUTLINE.md) and
[`docs/PHASE22_AUDIT.md`](docs/PHASE22_AUDIT.md).
The consolidated claim boundaries are in [`docs/LIMITATIONS.md`](docs/LIMITATIONS.md).
The controlled observability route-choice trial is documented in
[`docs/INFORMATION_GATHERING.md`](docs/INFORMATION_GATHERING.md).
The Bennett fallback, replay/live weather, control contract, inspection application,
host HIL bridge, and embedded monitor are documented in
[`docs/BENNETT.md`](docs/BENNETT.md),
[`docs/WEATHER.md`](docs/WEATHER.md),
[`docs/CONTROL_MODES.md`](docs/CONTROL_MODES.md),
[`docs/INSPECTION.md`](docs/INSPECTION.md),
[`docs/HIL.md`](docs/HIL.md), and [`docs/EMBEDDED.md`](docs/EMBEDDED.md).

## Verified Saarthi v0.1 baseline

Saarthi is a deterministic, research-oriented autonomous Crazyflie demonstration for NVIDIA Isaac Sim 6.0.1 and Isaac Lab 3.0. It launches a lightweight 3D arena, executes a real finite-state machine, takes off to 2 m, holds, navigates a three-waypoint route, detects and avoids a blocking obstacle without teleportation, resumes the mission, returns home, and lands while logging the complete flight.

The validated v0.1 baseline is **classical geometric control + FSM**. Reinforcement learning, ROS 2, PX4, perception networks, and multi-drone operation are intentionally deferred.

## Demonstrated result

Finalized headless acceptance runs 3, 4, and 5 all reached `COMPLETE` with:

- 3/3 navigation waypoints reached;
- one `NAVIGATE -> AVOID_OBSTACLE -> NAVIGATE` detour;
- zero obstacle collisions;
- 26.2 s simulated mission time;
- nine FSM transitions;
- 1,310 physics steps per mission;
- roughly 161–180 simulation steps/s and 3.21–3.60× real time;
- approximately 2,224 MiB GPU memory reported by `nvidia-smi` at summary time.

A separately validated **windowed** run registered the Kit visualizer, completed the same mission, and shut down normally. The final clean run (`phase22_clean_windowed_printwindow_final4`, manifest commit `9b375cf`, `git_dirty=false`) reached `COMPLETE` at 161.22 s with 5/5 route points, four findings, zero collisions/safety violations, 0.608894 m² covariance growth, 0.217487 m estimator RMSE, 0.374231 m final error, 0.042560 N peak weather force, and one shield modification. It used 4,450 MiB peak VRAM and captured four dashboard-plus-renderer-panel frames using `NATIVE_KIT_WINDOW_WITH_RENDERER_EVIDENCE_PANEL`. The schema-2 manifest inventories 12 artifacts by SHA-256, and the launcher receipt binds the run, summary, manifest, and eight PNG hashes.

The first post-implementation run exposed an Isaac Lab 3.0 quaternion-order integration defect and correctly ended in `FAILSAFE`. The installed API declares `root_quat_w` as XYZW; the adapter now converts it to the controller's explicit WXYZ convention. The failed log was retained locally instead of hidden.

The hash-bound final evidence run is `phase22_clean_windowed_printwindow_final4` from
source commit `9b375cf` (`git_dirty=false`). Its schema-2 manifest inventories 12
artifacts by SHA-256, and receipt `_launcher_receipt_1905513403142374726.json`
binds the run, summary, manifest, and all eight PNG hashes.

## Architecture

The simulator layer uses NVIDIA's official `CRAZYFLIE_CFG` articulation and the same aggregate body thrust/moment interface used by `Isaac-Quadcopter-Direct-v0`. A geometric controller converts position targets into bounded thrust and attitude moments. The deterministic FSM owns mission phase changes; the mission manager owns waypoint progression; geometric proximity supplies the v0.1 obstacle event. See [Architecture](docs/ARCHITECTURE.md) and [Automata](docs/AUTOMATA.md).

## Prerequisites

- Windows 11 x64 (the validated host kernel is `10.0.26200`)
- NVIDIA RTX GPU and current driver
- Isaac Sim 6.0.1 downloaded binary installation
- Git
- Internet only for the one-time Isaac Lab/PyTorch setup and uncached Isaac assets

Validated local environment:

- Isaac Sim: `C:\isaacsim`, build `6.0.1-rc.7+release.42383.32955d8d.gl`
- bundled Python: 3.12.13
- Isaac Lab source: tag `v3.0.0-beta2.patch1`, commit `ffff603eafc6b74264a5261cc0183d6a65390d78`
- PyTorch: `2.10.0+cu128`
- GPU: NVIDIA GeForce RTX 5070 Laptop GPU, 8,151 MiB

See [Environment](docs/ENVIRONMENT.md) for the complete inspection record.

## Installation process actually used

The existing Isaac Sim installation was preserved. No PATH, driver, CUDA, registry, or Windows configuration was changed.

From this repository root in PowerShell:

```powershell
git clone --depth 1 --branch v3.0.0-beta2.patch1 https://github.com/isaac-sim/IsaacLab.git external/IsaacLab

& 'C:\isaacsim\kit\python\python.exe' -m pip install `
  --index-url https://download.pytorch.org/whl/cu128 `
  torch==2.10.0 torchvision==0.25.0

$env:PIP_EXTRA_INDEX_URL = 'https://pypi.nvidia.com'
& 'C:\isaacsim\kit\python\python.exe' -m pip install 'setuptools<82.0.0' `
  -e 'external\IsaacLab\source\isaaclab' `
  -e 'external\IsaacLab\source\isaaclab_ppisp' `
  -e 'external\IsaacLab\source\isaaclab_assets' `
  -e 'external\IsaacLab\source\isaaclab_ov' `
  -e 'external\IsaacLab\source\isaaclab_ovphysx' `
  -e 'external\IsaacLab\source\isaaclab_physx' `
  -e 'external\IsaacLab\source\isaaclab_visualizers' `
  -e 'external\IsaacLab\source\isaaclab_tasks'
```

`external/` is ignored by Git. This is the official downloaded-binary model: Isaac Lab runs in Isaac Sim's bundled Python rather than an unsupported Conda/venv overlay.

## Run the professor demo

Run the deterministic PRAHARI story in a Kit window:

```bat
scripts\run_prahari_demo.bat --run-id professor_demo --screenshot
```

Use `--operator` to enable the visible buttons and keyboard for manual ARM/TAKEOFF,
MANUAL movement, HOLD, AUTO, denial/gust/recovery, RTL, and LAND. The default locks
external controls and executes the same command API deterministically. The batch file
detects the validated bundled Isaac Python and does not depend on global PATH.

The final validated windowed mission loaded the labeled Bennett fallback, physically
flew all five inspection points, demonstrated a 16 s GNSS denial, covariance and flow
changes, replay weather force, one controlled P5 shield modification, autonomous RTL,
landing, and `COMPLETE`. It produced four findings with zero collisions and zero
safety violations while peaking at 4,450 MiB VRAM. The four PNGs are native Kit-window
captures; each includes the dashboard and the real Kit renderer frame in the labeled
evidence panel.

The Bennett presentation world is built entirely from lightweight local primitives:
layered modern building facades, rooflines, a marked campus road, launch plaza,
landscaping, street furniture, upgraded inspection equipment, illuminated route
guides, and cinematic warm/cool lighting. This keeps the professor demo attractive
and self-contained while preserving the single-drone 8 GB laptop-GPU target.

Artifacts are written beneath an ignored per-run directory:

```text
logs\professor_demo\professor_demo\summary.json
logs\professor_demo\professor_demo\manifest.json
logs\professor_demo\professor_demo\telemetry.csv
logs\professor_demo\professor_demo\inspection_report.json
```

Keep smoke and full mission separate:

```bat
scripts\run_prahari_demo.bat --viz none --smoke-seconds 2 --run-id prahari_smoke
scripts\run_prahari_demo.bat --viz none --run-id prahari_headless_acceptance
```

See [Professor demo](docs/PROFESSOR_DEMO.md) for controls, evidence, and honest
geospatial/perception/attitude/UI-capture limitations. `scripts\run_demo.bat` remains
the protected v0.1 arena launcher.

## Tests

Environment check:

```bat
scripts\check_environment.bat
```

Unit tests only:

```powershell
$env:PYTHONPATH = "$PWD\src"
& 'C:\isaacsim\kit\python\python.exe' -m pytest -q tests -m 'not isaacsim'
```

Complete headless pipeline (unit tests, simulator smoke, then full mission):

```bat
scripts\run_headless_test.bat
```

Explicit v0.1 regression stages (recommended for new evidence):

```bat
scripts\run_v01_regression.bat pure
scripts\run_v01_regression.bat smoke
scripts\run_v01_regression.bat mission --run-id v01_regression
```

Use `scripts\run_v01_regression.bat all --run-id v01_regression` only when all
three stages were explicitly requested together. Smoke and full-mission acceptance
remain distinct integration runs.

The smoke test is bounded and verifies app launch, Crazyflie asset load, pose readback, applied thrust, physics stepping, and clean shutdown. Its latest result is written to `logs\smoke_result.json`.

## Configuration

- `configs\simulation.yaml`: timestep, camera, timeouts, and safety envelope
- `configs\mission.yaml`: route, obstacle geometry, tolerances, and landing rate
- `configs\vehicle.yaml`: Crazyflie start pose and controller gains/limits
- `configs\shield\default.yaml`: P1-P8 thresholds, finite horizon, geofence, and mode relation
- `configs\sensors\default.yaml`: seeded IMU/flow/range/GNSS rates, noise, latency, and schedules
- `configs\estimator\default.yaml`: translational state, covariance/noise, gating, reorder lag, and health thresholds
- `configs\faults\default.yaml`: seeded GNSS faults, recovery delay, and degraded noise
- `configs\navigation\classical.yaml`: uncertainty-aware local planning, fallback, obstacle, and objective parameters
- `configs\rl\lightweight_env.yaml`: vector training world, point/belief observation mode, faults, curriculum, rewards, and VRAM benchmark bounds
- `configs\rl\point_ppo.yaml`: Phase 9 PPO architecture, optimization budget, curriculum schedule, checkpoints, and deterministic evaluation budget

All distances use metres, time uses seconds, forces use newtons, and moments use newton-metres.

## Troubleshooting

**Isaac Sim not found** — set `ISAACSIM_PATH` for the current shell, for example `set ISAACSIM_PATH=D:\isaacsim`, then rerun the batch file.

**First launch appears slow** — Kit extension/shader initialization varied from seconds to several minutes during validation. Check Task Manager before terminating it. Later physics execution was consistently faster than real time.

**`--headless` visualizer conflict** — Isaac Lab 3.0 deprecates that form for these demos. Use `--viz none`; the supplied headless launcher already does this.

**Asset/network error** — verify that the official Crazyflie asset is cached or that NVIDIA asset service access is available. Do not replace the asset with a hand-built rigid body unless deliberately changing the research baseline.

**Long-path error while cloning** — the validated shallow checkout succeeded with Windows long paths disabled. If a different path/checkout fails, use a shorter repository path before considering an administrator-level registry change.

**Mission reaches `FAILSAFE`** — inspect the run's transition CSV and final telemetry rows. Safety violations and state timeouts are intentionally not suppressed.

## Scope and extension points

The validated `GeometricPositionController` remains the common inner controller.
Classical and learned variants replace only the high-level navigation provider and
emit bounded intents/setpoints above it; learned motor or attitude control is outside
the PRAHARI comparison. Future perturbations and comparison methodology are defined
in [Experiments](docs/EXPERIMENTS.md).
# saarthi-isaac
