# Environment Report

Current runtime verified: 2026-10-07 (Asia/Calcutta)

The active workspace is `C:\Users\vedan\Downloads\isac`. The installation at
`C:\isaacsim` is now `6.1.0-rc.26+release.49347.2d230af4.gl`, with bundled
Python 3.12.13. The ignored Isaac Lab checkout is `v3.0.0-EA`, commit
`ae37b028ea415c91ea2bc32609efcd759ed2b974`, installed as editable minimal source
packages into that Python. NVIDIA lists the corresponding runtime requirements
in the [release notes](https://github.com/isaac-sim/IsaacLab/releases/tag/v3.0.0-EA).

`scripts/isaac_runtime_env.bat` selects the installation's prebundled
Torch 2.11.0+cu128 and Warp 1.16.0; CUDA tensor execution passed. It also selects
the installed base Python Kit experience, because the Lab default experience
terminated without a test result on this installation. Integration runs must
produce fresh result artifacts; an exit code alone is insufficient evidence.
No `_isaac_sim` junction is required by the project launchers.

The 8 GB RTX 5070 Laptop GPU remains the target. See
[factory simulation](FACTORY_SIMULATION.md) for the tested 100 Hz physics and
bounded loop commands. Pure tests run in `.venv-blackbox` without Kit.

The following report is the historical 2026-08-20 baseline and its versions and
setup decisions do not describe the current installation.

Historical verification: 2026-08-20 (Asia/Calcutta)

## Repository

- Workspace: `C:\Users\vedan\Projects\saarthi-isaac`
- Historical initial state: empty Git repository containing only `.git`; no commits, remotes, or user files
- Git: `2.55.0.windows.4`
- Verified baseline: commit `92a4d919bda127016ee680d81cea4366b0024755`, annotated tag `saarthi-v0.1-verified`
- Active development branch: `prahari-v1`

## Host

- Operating system: native Windows x64; kernel build `10.0.26200`
- GPU: NVIDIA GeForce RTX 5070 Laptop GPU
- GPU memory: 8151 MiB
- NVIDIA driver: 610.88 (WDDM)
- CUDA version reported by the driver: 13.3
- GPU compute capability reported by `nvidia-smi`: 12.0
- GPU visibility: verified with `nvidia-smi`; GPU was idle and visible before simulation startup
- CPU: Intel Core Ultra 7 356H, 16 cores / 16 logical processors (reported by Kit diagnostics)
- RAM: 32,146 MiB (reported by Kit diagnostics)

The laptop has less GPU memory than Isaac Lab's broad 16 GB workstation recommendation. The v0.1 demo therefore uses one environment, modest rendering, and minimal sensors.

## Isaac Sim

- Detected installation: `C:\isaacsim`
- `C:\IsaacSim` resolves to the same case-insensitive Windows path; there is only one detected installation
- Version file: `C:\isaacsim\VERSION`
- Installed version: `6.0.1-rc.7+release.42383.32955d8d.gl`
- Bundled Python executable: `C:\isaacsim\kit\python\python.exe`
- Bundled Python: CPython `3.12.13`, 64-bit
- Isaac Sim Python package: importable from `C:\isaacsim\python_packages\isaacsim`
- NumPy: `2.3.1`
- `psutil`: `5.9.8`

`C:\isaacsim\python.bat` normally copies `python.exe` to `kit.exe` on first use for an NVIDIA driver profile workaround. The installation is outside this repository's writable sandbox, so the copy was denied during inspection. The existing `python.exe` runs correctly when the launcher environment (`PYTHONPATH`, `CARB_APP_PATH`, `ISAAC_PATH`, and `EXP_PATH`) is set. Project launchers use that non-mutating route.

## Isaac Lab compatibility decision

Isaac Lab was not installed at inspection time: neither `isaaclab` nor the legacy `omni.isaac.lab` namespace was importable, and no separate checkout was found in the inspected project locations.

Current official documentation states that the Isaac Lab 3.x development line uses Isaac Sim 6.0 and Python 3.12. NVIDIA's `v3.0.0-beta2.patch1` release specifically adds Isaac Sim 6.0.1 support. For a reproducible professor demo, this project pins that release instead of tracking the moving `develop` branch.

The official downloaded-binary workflow requires Isaac Sim's bundled Python and explicitly warns against combining a downloaded package with Conda, `uv`, or `venv`. The selected least-destructive workflow is therefore:

1. Keep the existing `C:\isaacsim` installation unchanged.
2. Clone Isaac Lab `v3.0.0-beta2.patch1` under the repository's ignored `external/IsaacLab` directory.
3. Create `external/IsaacLab/_isaac_sim` as a local junction to `C:\isaacsim`.
4. Install only the Isaac Lab source packages/dependencies required by the stock quadcopter and demo into the bundled Python.
5. Pin and document the exact revision used.

Official references:

- [Isaac Lab installation](https://isaac-sim.github.io/IsaacLab/develop/source/setup/installation/index.html)
- [Isaac Lab showroom demos](https://isaac-sim.github.io/IsaacLab/develop/source/overview/showroom.html)
- [Isaac Lab releases](https://github.com/isaac-sim/IsaacLab/releases)
- [Isaac Sim 6.0 Python environment](https://docs.isaacsim.omniverse.nvidia.com/6.0.0/installation/install_python.html)

## Relevant pre-install checks

- Isaac Lab: absent
- `torch`: absent from the bundled Python before Isaac Lab setup
- `gymnasium`: absent from the bundled Python before Isaac Lab setup
- Windows `LongPathsEnabled`: `0`
- Git `core.longpaths`: not set

The long-path setting may affect a full Isaac Lab checkout on Windows. The first attempt will use the pinned shallow checkout in the short workspace path without changing the registry. Administrator access will be requested only if a real long-path failure makes it unavoidable.

## Installed Isaac Lab

- Release: `v3.0.0-beta2.patch1`
- Commit: `ffff603eafc6b74264a5261cc0183d6a65390d78`
- Checkout: ignored local directory `external\IsaacLab`
- `isaaclab`: `6.1.14`
- `isaaclab_assets`: `0.3.4`
- `isaaclab_physx`: `1.1.3`
- `isaaclab_tasks`: `1.10.9`
- `torch`: `2.10.0+cu128`; CUDA available and RTX 5070 Laptop GPU visible
- Current NumPy: `2.5.2`
- Current `psutil`: `7.2.2`
- Stock task registered: `Isaac-Quadcopter-Direct-v0`
- Stock demo present: `external\IsaacLab\scripts\demos\quadcopter.py`

The minimal editable package subset was installed into the required bundled Python. No Isaac Sim reinstall, global PATH edit, CUDA/driver change, or registry change was performed.

## Runtime verification

The unmodified stock quadcopter demo loaded the Crazyflie, initialized all four propeller joints, applied forces, and entered its simulation loop. Isaac Lab 3.0's current headless form is `--viz none`; the deprecated `--headless` form conflicted with the demo's default Kit visualizer during the first attempt and was not reused.

The bounded project smoke test then verified:

- simulator launch;
- official Crazyflie asset load (mass `0.0282000005 kg`);
- readable initial/final pose;
- applied body thrust;
- 120 successful physics steps;
- vertical motion from about `0.138 m` to `1.963 m`;
- normal `SimulationApp.close()` with no remaining Isaac Python process.

Final acceptance runs 3, 4, and 5 each reached `COMPLETE`, visited all waypoints, performed the avoidance transition/detour, returned home, and landed with zero collisions. Each simulated 26.2 s and 1,310 steps. Observed performance was approximately 161–180 simulation steps/s, 3.21–3.60 real-time factor, and 2,224 MiB total GPU memory reported at summary time. GPU utilization at summary capture was about 13%.

The final visible Kit run was completed from clean commit `9b375cf`. The `kit`
visualizer registered, the Bennett five-point mission reached `COMPLETE`, and the
app shut down normally. It recorded 4,450 MiB peak GPU memory, four native
Kit-window captures, and four renderer-evidence panels; each PNG was inspected for
the dashboard and real renderer content. New summaries also record process CPU
time and normalized average host CPU utilization.

The final headless verification recorded 8.67 s of process CPU time over 7.95 s wall time, equivalent to about 6.82% of the 16-logical-CPU host, while maintaining 164.8 simulation steps/s and 3.30 real-time factor.
