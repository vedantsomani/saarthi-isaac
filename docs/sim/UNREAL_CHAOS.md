# Unreal Chaos and environment upgrade

The Unreal launcher defaults to **reference-core physics with Unreal graphics**, the Bennett-inspired
campus, High graphics, a 60 FPS cap and a 2400 MB texture-streaming pool. These are
budget settings for the 8 GB laptop GPU, not measured performance guarantees.
`--physics chaos` explicitly selects experimental Unreal rigid-body physics. It is
not the default because the frame-coupled controller has unresolved stability issues.

```powershell
cd C:\Users\vedan\Downloads\isac
.\scripts\saarthi_unreal.bat
.\scripts\saarthi_unreal.bat --world test_range
.\scripts\saarthi_unreal.bat --world coastal
.\scripts\saarthi_unreal.bat --world indoor
```

Only run one launcher at a time (the bridge uses fixed loopback UDP ports).
The first launch builds the selected level. `--rebuild` regenerates its assets.
Build every environment without running a flight with `scripts\ue_build.bat --world all`.
Use `--quality epic` for higher settings, or `--quality performance` for a smaller rendering
budget. Chaos mode requires `--fps 60` or more (see "Coupling stability" below); for a lower cap use
`--physics core`, which selects the original Python rigid-body plant.
`scripts\saarthi_sim.bat` and the separate Isaac professor demo retain their backends.

## Controls

T takes off, L lands, 1-5 select modes, O requests the existing circle demo, C changes
camera, R resets, P pauses, Esc exits. W/S control altitude, A/D yaw, arrow keys tilt.
Position modes require the visual-odometry source. ALT_HOLD does not hold horizontal position.

## Physics ownership

Chaos integrates gravity, rigid-body motion and scene contact. The hidden 50 x 50 x 40 cm
drone collision proxy requests the configured airframe mass and inertia, and refuses
flight if readback differs by more than 1%. It is deliberately a
coarse proxy, not per-propeller collision geometry. The visible model follows that body.
The Python `ChaosVehicle` advances motors, battery and wind, computes rotor/aerodynamic
forces, and sends a wrench; it never integrates or overwrites the received aircraft pose.
Transforms are written in Unreal only for initial placement and an explicit reset.

The bridge returns Chaos position, velocity, quaternion and angular velocity to Python.
Ground-support status comes from a short Unreal downward trace and vertical velocity;
it is a proximity indicator, not a calibrated contact-force sensor. Contact force is
recorded as unavailable (NaN); per-prop strike and contact-impulse telemetry are not
implemented for this backend.
Acceleration for the sensor model is differentiated from measured velocity. The normal
noisy sensor suite feeds the C firmware; raw truth is not supplied to the controller.
SI/NED is used in Python; the boundary converts forces to kg*cm/s² and torques to
kg*cm²/s². Angular vectors require reflection parity, unlike position/force vectors.

Physics substepping is configured for up to eight 1/240 s steps. Wrenches and sensor
feedback are exchanged at frame rate, and measurements are held during host control
ticks. This is **not a 1 kHz Chaos/sensor loop** and is not a deterministic replacement
for the original research benchmark. Frame-rate sensitivity and closed-loop stability
must be validated independently. A bridge timeout above 250 ms freezes the simulated
body and displays a pause indication; this is a simulator safeguard, not a flight failsafe.

## Crash investigation (2026-11-17)

The retained coastal run `logs/bench/unreal_coastal_high_20261117_065523.json`
used Chaos and averaged 42.6 FPS despite a 60 FPS cap. Its startup inertia was
887.27 / 887.27 / 727.27 kg cm², rather than the configured 820 / 820 / 1500.
The runtime incorrectly treated `InertiaTensorScale` as a direct multiplier.
Installed UE 5.8 `BodyUtils.cpp` and `Chaos/Utilities.h` show that it scales equivalent
shape dimensions at fixed mass for an unwelded body. The runtime now inverts that
second-moment calculation and checks the resulting mass and inertia before flight.
The calculation assumes the current axis-aligned single-box collision proxy.

Both inertia mismatch and frame-delayed feedback are credible instability causes;
the saved report has no impact trace establishing the exact cause of this crash.
Reference physics is restored as the default, retaining Unreal graphics and scenery
colliders. This does not certify every reference flight as crash-free. The correction
has pure regression tests; no new simulator smoke or mission acceptance run was made.

## Coupling stability (offline emulation, 2026-11-16)

A Python stand-in for Chaos (free rigid body, gravity, 1/240 s substeps, flat-ground contact) exchanged the
bridge's real force/torque commands and feedback packets with the real host (firmware SITL, sensors,
`ChaosVehicle`), test range, one seed. This checks the frame-rate coupling only: Chaos itself, the runtime
inertia override, `add_force` across substeps, UDP jitter and frame-time variation were not modelled, and
because the stand-in uses the bridge's own unit/sign conversions, a conversion error would cancel out here.

Take-off, then ALT_HOLD hover, navigation off:

| Case | Result |
|---|---|
| reference core (1 kHz plant), calm / gusty | stable; 6.1 m; attitude ≤ 1.0° / 2.4° |
| emulated Chaos, calm, 120 / 60 / 30 FPS, no extra delay | stable |
| emulated Chaos, gusty, one frame transport delay, 120 / 60 / 45 / 40 FPS | stable; attitude ≤ 1.5° |
| emulated Chaos, calm or gusty, one frame delay, **30 FPS** | **diverges: runaway climb to 93–144 m, 21–22° attitude** |

Default flight path: VO navigation, take-off (hand-over to POS_HOLD), OFFBOARD circle from t = 15 s, calm:

| Case | Circle phase (t > 18 s) |
|---|---|
| reference core | OFFBOARD throughout; roll/pitch up to 20° / 23° (F-9); estimate error ≤ 1.6 m |
| emulated Chaos, 60 FPS, one frame delay | falls back to ALT_HOLD during the circle; up to 24° / 23°; estimate error ≤ 1.0 m |
| emulated Chaos, **45 FPS**, one frame delay | **navigation degrades: ALT_HOLD fallbacks, up to 31° / 34°, estimate error 18.8 m** |

The one frame of delay is in the real runtime: the Unreal Python tick runs after the physics step, applies the
latest force (acting in the next frame's physics) and then sends feedback, so a force computed from frame N
first acts during frame N+2. The launcher therefore refuses `--fps` below 60 with `--physics chaos`; even at
60 the default flight shows navigation fallbacks in emulation, and a frame-rate drop during a flight (shader
hitch, battery throttling) is not guarded beyond the 250 ms bridge timeout. **Not run: an actual Chaos flight.**
Until one passes, `--physics core` is the validated backend.

## Scenery geometry shared with the simulator (2026-11-17)

Scene version 2 added streetlights (6 m poles, lamp arms, luminaires), benches, curbs, window sunshades
(protruding ~74 cm), parapets and rooftop units with Unreal collision. They were initially absent from the
simulator `World`, so the reference plant flew through them and the rangefinder/navigation camera could not
see what Chaos could hit. `saarthi.ue.scenery_world.with_scenery()` now adds them to the World used by the
Unreal launcher (both backends): +290 solids on the test range, +3,236 on Bennett, +625 coastal, +32 indoor.
Facade trim within 0.30 m of a wall and below its roof (glazing bands, mullions) and surface decals are
left out; the base worlds, and the regression baselines measured on them, are unchanged.

The circle demo (O) now checks its route against this map with 3 m clearance and keeps the current height
(the visual odometry needs the 8 m-class rangefinder for scale: a circle climbed to 10 m to clear the
streetlights lost navigation, 43 m estimate error). It tries the circle centred east, south, west and north,
then smaller radii (7.5, 5, 4 m), and refuses if none is clear. Tests: `tests/ue/test_scenery_world.py`.
Headless VO flights with the scenery worlds, take-off + circle: test range, Bennett and coastal all flew
OFFBOARD to the end, max estimate error 2.7–3.9 m, no contact events. Reference-physics Unreal run, Bennett,
High, 1,800 frames: 58.8 FPS (60 cap), p95 17.2 ms, one 641 ms hitch, RTF 0.997, circle flown north of
the facade that blocked the default route.

## Environments

- Campus: existing approximate Bennett masses with glazing bands, mullions, sunshades,
  parapets, rooftop equipment, solar panels, road markings, curbs, benches and streetlights.
- Industrial: the existing test range with the same streetscape improvements.
- Coastal: a fictional hotel promenade, palm silhouettes, beach and animated reflective water.
- Indoor: the retained indoor course, with Chaos contact enabled.

Leaf silhouettes replace smooth canopy ellipsoids, while hidden canopy proxies provide
coarse collision. Ambient leaf sway is cosmetic; it is not a physical wind response.
All generated meshes, textures and maps remain ignored by Git. Procedural art is used;
there are no Rockstar/GTA assets, scanned environments or paid asset dependencies.
This is an incremental environment upgrade, not GTA 6 production quality.

The water is a visual surface: buoyancy, swimming and fluid simulation are not implemented.
The navigation camera still renders the Panda3D proxy scene, not the Unreal image. New
facade/street furniture detail is therefore not a validated perception dataset. Historical
navigation/physics evidence applies only to the reference backend and its original scene.
The Unreal Python runtime still requires editor binaries; packaged shipping builds need
a native runtime implementation.

## Verification

Pure tests cover state ownership, force/torque units, reflection parity, measured
acceleration, malformed/reordered feedback and deterministic scene generation. Engine
builds separately check material compilation, collision asset creation and saved maps.
Simulator smoke and full-mission acceptance remain separate opt-in integration runs
under AGENTS.md. A compiled map or passing unit test does not establish flight acceptance.

On 2026-11-16, the four environment builds completed with zero reported material
compile failures. The industrial build also verified one simple drone collision shape
and the presence of the required Unreal Python physics APIs. The complete non-GPU
test run reported **681 passed, 26 skipped, 7 deselected**. Runtime smoke and flight
acceptance were deliberately not run at the user's request; Chaos flight stability,
frame-rate sensitivity and performance remain unverified.

For a static asset preview without starting Play/Simulate or a flight bridge:
`scripts\ue_preview.bat --world coastal`. Images and receipts go to `logs/ue/previews`.
The coastal static editor preview was generated and visually inspected on this host.
It confirms procedural architecture, palms, road furniture and water render; it does
not establish flight behavior or real-time performance.

API references: [Epic's physics substepping documentation](https://dev.epicgames.com/documentation/en-us/unreal-engine/physics-sub-stepping-in-unreal-engine)
and [Unreal SystemLibrary trace API](https://dev.epicgames.com/documentation/en-us/unreal-engine/python-api/class/SystemLibrary).
