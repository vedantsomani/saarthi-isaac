# Desktop simulator: compact project state

Branch `sim-desktop` (from `main` 2977ea4), not pushed. Updated in place; newest facts win.
Models: coordinator Claude Opus 5.5 (host default; a Haiku coordinator was not selectable). Three workers
were launched with the Agent tool's `model: haiku` setting (requested; the model actually served was not
independently verified): H1 research (simulator comparison) 103,764 tokens; H3 VAJRA/netsim 251,574 tokens;
H3 safety/parachute/SE050 285,915 tokens (totals reported by the host's task notifications). No Sonnet
escalations. Coordinator token usage and all costs: unknown (not observable).

## Confirmed facts (source)
- Laptop: Galaxy Book6 Ultra, Core Ultra 7 356H 16C, 31.4 GB RAM, RTX 5070 Laptop 8151 MiB, driver 616.92,
  Win 11 10.0.26320. Power alternated between battery and AC during measurements (recorded per run).
- Isaac Sim installed: 6.1.0-rc.26 (`C:\isaacsim`); repo docs still say 6.0.1-rc.7. Unreal Engine 5.8.4
  installed at `D:\UE_5.8`; VS 2026 Build Tools (MSVC 14.51) present, .NET Framework SDK absent.
- Blender 5.2.1 LTS, Autodesk Fusion (no Tarot/Saarthi mechanical CAD found), LLVM clang, MSYS2 gcc, CMake, Rust.
- Firmware: existing portable C11 `fc.c`; NEW `fcm.c` multi-sensor front end; NEW odometry input + innovation gate.
- PCB facts (PCB project docs/SPEC.md, DECISIONS.md D463/D464/D72, P2_parachute.md): H753 main (H743 alt), G474
  safety/IO owning all outputs and the parachute servo latch; IMUs ICM-45686/ISM330DHCX/BMI088 (H7) +
  ICM-42688-P (G474); baros ICP-20100/BMP581 (H7) + BMP390 (G474); mag MMC5983MA (H7 SPI5); SE050.
- VAJRA: Python implementation (external checkout; path in git-ignored `configs/local/paths.yaml`), 53/53 own
  tests pass; ML-KEM-768/X25519/ML-DSA-65/ChaCha20-Poly1305 verified in source. Rust implementation not found.

## Provisional assumptions (labelled in configs)
Airframe mass/inertia/propulsion/battery (Tarot 650-class estimates); sensor error parameters (datasheet-class,
unverified); G474 timeouts and airborne failsafe; parachute canopy/latency/envelope; companion compute timing;
TF-Luna rangefinder spec; nav-camera exposure gate thresholds; G474 IMU link latency.

## Missing inputs (exact)
Tarot CAD / measured mass, inertia, thrust stand, battery curves, flight logs; parachute latch servo part and
canopy data; SE050 applet configuration; Rust VAJRA (if it exists); ProVerif binary; authorised HIL bench.

## Decisions
- D-S1 Foundation: shared Python/C core + Panda3D/Qt frontend (FOUNDATION_DECISION.md); Unreal probe pending install.
- D-S2 Firmware changes are additive and labelled NEW (fcm.c, odometry input, gate).
- D-S3 Navigation: companion downward optical-flow VO + rangefinder (declared addition), not full VIO.
- D-S4 Mission-level land after 3 s without horizontal position (configurable; not firmware policy).

## Runnable commands
- Setup: `scripts\setup_sim.bat`; GUI: `scripts\saarthi_sim.bat`; headless: `.venv-sim\Scripts\python.exe scripts\sim_run.py <scenario.yaml>`
- Tests: `.venv-sim\Scripts\python.exe -m pytest -q -p no:cacheprovider tests\simcore tests\netsim` (147 incl. 6
  GPU-marked nav regressions); whole repo with Isaac's torch on PYTHONPATH: 657 passed, 10 skipped;
  firmware: `scripts\build_firmware.py --test` (FC + FCM pass); legacy SITL `scripts\run_sitl.py` (8/8);
  GUI: `scripts\saarthi_sim.bat --autostart --smoke` (19 steps PASS); nav suite: `scripts\run_nav_suite.py`.
- Benchmark: `... -m saarthi.app.main --autostart --benchmark 60 --world test_range --size 1920x1080`
- Blender asset: see ASSETS.md.

## Unreal view (added 2026-11-16)
UE 5.8.4 at `D:\UE_5.8`. Content-only project `unreal/SaarthiUE` driven by Unreal's Python plugin (no C++:
UBT needs the .NET Framework SDK, not installed). Levels generated from the physics worlds by
`scripts/ue_build.py`; run with `scripts\saarthi_unreal.bat`. Site-climate presets (Greater Noida) and wind
shear added to the core (opt-in; legacy presets unchanged). Details and measurements: UNREAL_VIEW.md.

## Physics fidelity profiles (added 2026-11-26)
`SimConfig.fidelity`: `baseline` (validated plant, default, bit-identical to before; trace fingerprints
checked) or `realistic`. Realistic adds momentum/blade-element rotor inflow, rotor H-force with
flapping moment, empirical vortex ring state, MIL-F-8785C Dryden turbulence, lumped battery thermal
and sensor warm-up, all with PROVISIONAL coefficients. Selectable in scenario YAML, `sim_run.py`,
the GUI Quick Start, and `saarthi_unreal`. New GPU-free scenarios: `realistic_route` (GNSS-aided)
and `vrs_throttle_chop`. Comparison: `scripts\fidelity_compare.bat`. Tests:
`tests/simcore/test_fidelity.py`. Details and measured effects: FIDELITY.md.

## Research evaluation (added 2026-11-26)
Code: `src/saarthi/research/` (paired statistics, Morris, force-model identification, campaign runner);
scripts: `validate_neurobem.py`, `fidelity_study.py`, `sensitivity_study.py`. Results and the
reproduction steps are in RESEARCH.md. Headline results:

* On NeuroBEM held-out flights, the realistic force structure cuts total force RMSE by
  0.24 N [0.08, 0.46] vs baseline.
* The realistic route uses 8.5 % less energy [7.9, 9.1] % (20 paired seeds).
* Energy uncertainty is dominated by mass, figure of merit and motor efficiency (Morris, 240 runs).

The NeuroBEM data is downloaded into the ignored `external/datasets/neurobem/` and is not redistributed.

## Next runnable actions
1. Unreal: 30-minute soak; hand test of keyboard/gamepad in the Unreal window; real tree assets (needs licensed
   assets or a modelling pass); fix the foliage wind-sway material; optional C++ module after installing the
   .NET Framework 4.8 SDK (admin).
2. Estimator-level VO/inertial consistency check (F-1) and rangefinder altitude fusion (F-6): owner decision on
   the firmware estimator design.
3. Move FPV post-processing to a GPU shader to reach a 30 fps FPV display (currently 25.5 fps).
4. Exercise keyboard/gamepad input by hand; test multi-sensor frames over the UDP SITL and serial links.
5. Hover-hold under gusts/disturbed sensors misses the ±0.30 m spec target (0.44 / 0.55 m): tune or improve VO.
6. Second-machine clean setup; 1440p evaluation on a display that can host it; Performance-preset anomaly.
