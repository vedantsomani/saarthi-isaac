# Desktop simulator: compact project state

Branch `sim-desktop` (from `main` 2977ea4). Updated in place; newest facts win.
Coordinator model: Claude Opus 5.5 (host default; Haiku coordinator not selectable). Workers: Haiku 5.5 via
`model: haiku`. Sonnet escalations: none. Token/cost totals: not observable by the coordinator → unknown.

## Confirmed facts (source)
- Laptop: Galaxy Book6 Ultra, Core Ultra 7 356H 16C, 31.4 GB RAM, RTX 5070 Laptop 8151 MiB, driver 616.92,
  Win 11 10.0.26320, 242 GB free on C:. (WMI, nvidia-smi, 2026-11-16)
- Isaac Sim installed: 6.1.0-rc.26 at `C:\isaacsim` (VERSION file); repo docs still say 6.0.1-rc.7.
- Blender 5.2, Autodesk Fusion (webdeploy), CMake, LLVM clang (MSVC target), MSYS2 gcc, Rust stable. No Unreal
  Engine yet (owner installing 2026-11-16), no ProVerif, no `gh`.
- Firmware: `firmware/src/fc.c` portable C11 "Saarthi flight-controller core", single IMU/baro/mag input, Mahony
  AHRS + complementary position filter; POS_HOLD/OFFBOARD require GPS.
- PCB (`C:\Projects\saarthi-v1-pcb`, docs/SPEC.md, DECISIONS.md): main STM32H753IIT6 (alt H743IIT6), safety/IO
  STM32G474VET6. IMUs: ICM-45686, ISM330DHCX, BMI088 (H7); ICM-42688-P (G474). Baros: ICP-20100, BMP581 (H7 SPI5);
  BMP390 (G474 I2C2). Onboard mag: MMC5983MA on H7 SPI5 CS PF10 (D463, v2 core). G474 owns all 12 outputs, RC,
  and the parachute servo latch (P2_parachute.md: joint H7+G474 arm, watchdog-latched failover, servo latch,
  no pyro). Secure element: NXP SE050 on I2C4 0x48; VAJRA keys wrapped by SE050. Declared nav additions in
  SPEC: PAA3905 optical-flow (DroneCAN), TF-Luna lidar modules, companion computer on Ethernet.
- VAJRA: `%USERPROFILE%\Documents\...\Vajra (local path in configs/local/paths.yaml)` — **Python** (cryptography 46.0.6,
  pqcrypto 0.4.0 ML-KEM-768/ML-DSA-65, X25519, ChaCha20-Poly1305, dissononce Noise), 2 ProVerif models,
  53/53 own tests pass in `.venv-sim`. Single commit 247a4ba. **Rust implementation not found** (local search;
  `gh` unavailable) — discrepancy with brief.

## Provisional assumptions (labelled PROVISIONAL in configs)
- Tarot Iron Man 650-class geometry/mass/props/battery: no CAD or measurements found.
- Sensor noise specs: datasheet-typical values, not calibrated units.

## Missing inputs (exact)
- Tarot frame CAD / measured mass, inertia, thrust-stand data, battery curves, flight logs.
- Parachute latch servo part, stall current, deploy pulse spec; canopy drag/opening data.
- SE050 applet/firmware configuration actually used; real VAJRA key provisioning flow.
- Rust VAJRA source (if it exists). ProVerif binary.
- Physical HIL bench (not authorised; never energise actuators).

## Baseline checks (2026-11-16)
- Repo pure tests (`.venv-sim`, not isaacsim): 473 passed, 10 skipped, 8 collection errors (modules needing torch).
- `scripts/build_firmware.py --test`: FC_TESTS_PASS with MSYS gcc and with LLVM clang (new MSVC `.def` path).
- `scripts/run_sitl.py --seeds 2`: 16/16 PASS (~7× real time).
- VAJRA pytest: 53 passed.

## Decisions
- D-S1 Foundation: shared Python/C core + Panda3D frontend (docs/sim/FOUNDATION_DECISION.md).
- D-S2 Keep `fc.c` behaviour; add clearly labelled NEW modules: multi-sensor redundancy front-end and external
  odometry input. These are new code written 2026-11-16, not pre-existing Saarthi behaviour.

## Environment / commands
- Env: `C:\isaacsim\kit\python\python.exe -m venv .venv-sim` then `pip install -r requirements-sim.lock`.
- Firmware: `.venv-sim\Scripts\python.exe scripts\build_firmware.py --test`

## Next runnable actions
1. simcore: frames, config, environment, battery, RK4 vehicle, 4 IMU/3 baro/mag instances, faults, tests.
2. Firmware: redundancy front-end + odometry input + C tests; Python bindings.
3. Headless scenarios, recorder, GPS-denied drift baseline.
