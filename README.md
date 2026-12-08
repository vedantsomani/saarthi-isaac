PRAHARI — shielded belief-space navigation for GPS-denied autonomous flight.
============================================================================

The desktop Unreal version now includes a Chaos physics backend and campus,
industrial and coastal scene options. Start it with `scripts\saarthi_unreal.bat`
(reference physics with Unreal graphics; `--physics chaos` is experimental);
see [Unreal setup and current validation boundaries](docs/sim/UNREAL_CHAOS.md).
The deterministic Isaac professor demo remains a separate launcher.

The desktop simulator also has a **realistic physics** profile (`--fidelity realistic`, or the
Quick Start *Physics fidelity* box). It adds rotor inflow and translational lift, rotor drag with
blade flapping, vortex ring state, Dryden turbulence, battery heating and sensor warm-up. The
validated `baseline` stays the default. Run `scripts\fidelity_compare.bat` to see both profiles on
one mission; see [physics fidelity](docs/sim/FIDELITY.md). The research write-up has three parts:

* validation of the force models against real quadrotor flight data (NeuroBEM, RSS 2021);
* a matched 20-seed closed-loop study with confidence intervals;
* a global sensitivity analysis of the provisional airframe parameters.

It is in [docs/sim/RESEARCH.md](docs/sim/RESEARCH.md).

For the original offline world and native GPS-region editing, run
`scripts\unreal_world.bat`. This opens Unreal Editor with the foothill town,
shared terrain collision, and the **Saarthi World** menu. It does not start a flight.
See [original Unreal world](docs/sim/ORIGINAL_WORLD.md) for controls and build commands.
The optional streamed globe remains separate; see
[Earth and GPS-denial experiments](docs/sim/EARTH_GNSS.md) for its limitations.

## Open source

Licensed under [Apache-2.0](LICENSE). The autonomy, shield, estimator, planner,
inspection logic, C flight recorder and all tests are open and run **without a GPU or
any NVIDIA software**; CI re-verifies them on every push. Only the 3D simulation uses
NVIDIA's Isaac runtime. See [what is open and what is not](docs/OPEN_SOURCE.md) and
[how to contribute](CONTRIBUTING.md).

## Start here: the two course projects

This repository contains **Automata: Saarthi/PRAHARI autonomous flight** and
**C: a bounded-RAM flight blackbox recorder**. Follow the
[two-project demonstration guide](docs/PROJECTS.md) for a five-minute presentation
of each project, their implementation boundaries, and reproducible evidence.

Verify both projects without starting the simulator:

```powershell
scripts\verify_projects.bat
```

If Isaac's bundled interpreter lacks the pure-test dependencies, use the existing
isolated test environment explicitly:

```powershell
$env:PROJECTS_PYTHON = "$PWD\.venv-blackbox\Scripts\python.exe"
scripts\verify_projects.bat
```

This checks all 110 flight state/event pairs, exports shortest reachability
witnesses and a reloadable DFA, runs the paired shield counterexample, compiles
and tests C11, benchmarks the recorder, and executes every pure Python test.
The receipt, formal report, diagram source and test results stay under ignored
`logs/project_verification`. Source and artifact SHA-256 hashes bind the receipt
to the files actually verified. The GitHub Actions workflow performs the same
pure verification on pushes and pull requests; Isaac integration remains separate.

## Research platform and retained evidence

For the rebuilt Bennett campus, see [campus reconstruction](docs/BENNETT_REPLICA.md).
Run `scripts\view_bennett.bat` to open the 3D viewer.
For the upgraded 3D scene, see [world graphics](docs/WORLD_GRAPHICS.md).
`scripts\preview_world.bat --view campus` renders a static Isaac preview without
running a mission. Realistic materials and campus detail are enabled by default;
the professor launcher also supports `--graphics classic` for the original look.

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

## 30-second RAM flight blackbox (portable C prototype)

The optional blackbox continuously keeps the latest 3000 telemetry records at
100 Hz. On a crash, excessive motion, watchdog or manual trigger, it preserves
history, records another 5 seconds, freezes, and exports a CRC-protected binary.
This makes recent flight behavior available without writing every live sample to
storage. The recorder, detection, buffering, CRC and serialization are C11; Python
supplies simulation, ctypes, file I/O and analysis. Existing Automata FSM names
and protected mission launchers retain their behavior.

```mermaid
flowchart LR
    A[Isaac drone or labeled software drone] --> B[Telemetry adapter]
    B --> C[C RAM ring and event detection]
    C --> D[Trigger plus 5 seconds]
    D --> E[Freeze and BBX1 export]
    E --> F[CRC decoder]
    F --> G[CSV, plots and event timeline]
```

**Current evidence:** the C library, all five software scenarios, fault injection,
bridge, decoder, CSV and plotting run successfully. The current machine has no
`C:\isaacsim` or Isaac Lab checkout. The new real-Isaac smoke and mission commands
stop at the missing-runtime check. Real Isaac telemetry capture is implemented
but remains unverified; historical mission evidence elsewhere in this README
does not validate the new recorder. See [validation](docs/BLACKBOX_VALIDATION.md).

### Reproduce the demo

With the existing Isaac environment installed, the launcher selects its bundled
Python. Install the optional plotting/test dependencies into that interpreter once:

```powershell
$env:ISAACSIM_PATH = 'C:\isaacsim'
& "$env:ISAACSIM_PATH\kit\python\python.exe" -m pip install -e '.[blackbox]'
scripts\blackbox.bat
```

The default command runs an explicitly labeled lightweight software drone,
takes off, hovers, moves, removes thrust at 32 s, hits its modeled ground,
captures HIGH_ACCEL plus 5 s, saves binary/CSV, prints the report and generates
eight PNG plots. It requires GCC/Clang (`BLACKBOX_CC` can select an executable);
the build script detects `C:\msys64\ucrt64\bin\gcc.exe` on Windows.

On this machine, use the isolated environment created during implementation:

```powershell
$env:BLACKBOX_PYTHON = "$PWD\.venv-blackbox\Scripts\python.exe"
scripts\blackbox.bat
```

To recreate that environment on another host without Isaac, substitute an explicit
installed Python 3.12 path (the launchers do not depend on global Python PATH):

```powershell
& 'C:\path\to\python.exe' -m venv .venv-blackbox
& '.\.venv-blackbox\Scripts\python.exe' -m pip install -e '.[blackbox]'
$env:BLACKBOX_PYTHON = "$PWD\.venv-blackbox\Scripts\python.exe"
scripts\blackbox.bat
```

The equivalent Python entry point is `python demo.py` when the correct interpreter
is already selected. Outputs stay under ignored `logs\blackbox_demo`. The measured
impact demo produces `blackbox_hard_impact_0000037620.bin`, 3501 samples, 35.00 s,
zero CRC errors, sample/event CSVs and seven telemetry plots plus event timeline.
The 62 g synthetic impact is an idealized point-mass ground response, not a
physical impact calibration.

### Scenarios, faults and real Isaac

```powershell
scripts\blackbox.bat --scenario normal
scripts\blackbox.bat --scenario hard_impact --monitor
scripts\blackbox.bat --scenario loss_of_control
scripts\blackbox.bat --scenario rapid_altitude_loss
scripts\blackbox.bat --scenario manual
scripts\blackbox.bat --scenario normal --fault telemetry_dropout
```

Fault choices: `motor_failure`, `imu_spike`, `sensor_noise`, `telemetry_dropout`,
`control_loss`, `sudden_force`, `collision`, `battery_voltage_drop`, `free_fall`,
or `none`. Battery injection is explicitly modeled; normal voltage is unavailable.
Physical motor failure is an aggregate-wrench approximation. Existing GNSS fault
injection is preserved. Normal flight has no crash trigger and exports an active
rolling snapshot. Manual triggering is scripted; the optional monitor is terminal UI.

Real Isaac runs reuse the existing Crazyflie world/vehicle/controller and YAML,
with a separate runner selecting 0.01 s physics dt. It reads native main-body COM
acceleration when available; derivative fallback is flagged. Pose, velocity,
attitude and body gyro come from the existing adapter, while motor values are
controller thrust estimates. No rotor feedback or battery voltage is invented.
Keep the bounded smoke and complete scenario as separate integration runs:

```powershell
$env:ISAACSIM_PATH = 'C:\isaacsim'
scripts\run_blackbox_isaac.bat --smoke-seconds 2 --viz none --output logs\blackbox_isaac_smoke
scripts\run_blackbox_isaac.bat --scenario hard_impact --viz none --output logs\blackbox_isaac_impact
```

Repeat the complete command with the other four scenario names after installing
the README's pinned Isaac stack. `demo.py --isaac` invokes the real runner through
the bundled-Python launcher. Collision indication is currently geometric, not
a PhysX contact sensor. Real ground impact thresholds still need validation.

### Decode and analyze

```powershell
& $env:BLACKBOX_PYTHON tools\decode_blackbox.py logs\blackbox_demo\blackbox_hard_impact_0000037620.bin
& $env:BLACKBOX_PYTHON tools\analyze_blackbox.py logs\blackbox_demo\blackbox_hard_impact_0000037620.bin
```

The decoder validates the header and every CRC, reports corrupt record indices,
prints trigger/peaks/duration/altitude statistics, and writes sample and event CSVs.
`tools\export_csv.py` provides the same CSV export command. Matplotlib generates
separate attitude, angular rate, acceleration, altitude, velocity, motor and battery
plots, with a trigger line and a separate event timeline. Battery plots explicitly
say when voltage is unavailable. Trigger times are relative to the captured window.

### Build, tests, RAM and performance

```powershell
scripts\blackbox.bat build
scripts\blackbox.bat test
```

`build` compiles the shared library with C11, optimization and warnings as errors,
then runs C assertions and the desktop benchmark. `test` additionally runs every
pure project test with `-m 'not isaacsim'`, including all five scenarios and fault
captures. CPU PyTorch is required for the existing pure RL tests if using the
isolated software environment; install it with that interpreter and the official
CPU wheel index. CMake/CTest is also supported by `blackbox/CMakeLists.txt`.

```powershell
& $env:BLACKBOX_PYTHON -m pip install torch --index-url https://download.pytorch.org/whl/cpu
scripts\blackbox.bat test
```

The ring stores 3000 history samples, then uses reserved slots instead of overwriting
history after triggering. Automatic capture allows 3501 records, including the
trigger sample and 500 later samples. Manual capture marks the latest existing
sample and normally has 3500 records. Repeated triggers preserve the first reason.
Thresholds and post duration are in `configs\blackbox.json`; post duration supports
0..5 s. Timestamps wrap correctly; missing telemetry triggers a watchdog and is
never filled with fabricated samples. Normal insertion is constant work, with
short-gap expiration bounded independently of buffer capacity.

Actual `sizeof(FlightSample)` is **92 bytes**. History is **276000 bytes
(269.531 KiB)**. The complete recorder, including post storage, events and metadata,
uses **323692 bytes (316.105 KiB)** of persistent RAM. A representative desktop
benchmark measured push including CRC/detection at **0.241 µs average, 0.300 µs p95,
5.100 µs maximum**, against a 10000 µs sample period. The CRC-only maximum was
74.700 µs in that run, illustrating desktop scheduling variability. These are
host measurements, not MCU timing guarantees; full results are in
[BLACKBOX_VALIDATION.md](docs/BLACKBOX_VALIDATION.md).

The C core moves to STM32 by replacing telemetry/time inputs and the output sink,
placing a static recorder in appropriate RAM, and measuring its target timing.
The current footprint exceeds an F407's SRAM; larger F7/H7 parts require an exact
bank/linker and flight-stack budget. RAM contents require power to survive.
See [architecture](docs/BLACKBOX_ARCHITECTURE.md), [binary format](docs/FILE_FORMAT.md),
[memory and firmware port steps](docs/EMBEDDED_PORT.md), and
[repository inspection](docs/BLACKBOX_INSPECTION.md).

## Existing flight architecture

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

The drone is drawn `--drone-scale` times larger (default 10, range 1-20) so it reads
on a 520 m campus; this is a render-only proxy, and mass, thrust and colliders stay
Crazyflie-sized. The window also shows spinning rotor blades, the planned route, a
fading flight trail, a belief-uncertainty ring with a truth-to-belief line (red during
GNSS denial), and a live flight-automaton panel. `--no-overlays` hides the route, trail
and ring.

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
## Old factory and checked loops

The editable Blender scene and 4K image are in `logs/old_factory_blender`.
The separate Isaac export in `logs/old_factory_isaac` includes baked textures
and static structural collisions. See [factory simulation](docs/FACTORY_SIMULATION.md)
for physics assumptions, rebuilding, smoke checks and stop controls.

```powershell
scripts/run_factory_loop.bat --iterations 3
```

The default loop runs three checked single-drone missions, stops on failure,
and writes summaries, telemetry and screenshots. Use `--forever` to continue
until stopped; physics remains at 100 Hz with a lighter rendering cadence.

For one continuous Isaac session with keyboard takeover and the live PRAHARI
Theory-of-Computation panel, see [factory patrol](docs/FACTORY_PATROL.md):

```powershell
scripts/run_factory_patrol.bat
```

## Flight-controller firmware (SITL → Pegasus → custom board)

`firmware/` is a portable C11 flight core with an estimator, cascaded control,
mixer, arming and failsafes, and a binary FCW wire protocol. The same code runs
in lockstep SITL against a fast quadrotor plant, behind a UDP SITL process, as
a Pegasus Simulator backend, and later on the custom dual-MCU board over
USB/UART HIL. The PRAHARI FSM flies the factory mission through it in OFFBOARD
mode. See [firmware SITL](docs/FIRMWARE_SITL.md) for the protocol ICD, the
measured evidence, porting notes and the PCB checklist.

```powershell
scripts/run_sitl.bat                 # build, then fly all acceptance scenarios
```
