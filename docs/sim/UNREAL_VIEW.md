# Unreal Engine 5 view

**Current upgrade:** see [Unreal Chaos and environments](UNREAL_CHAOS.md) for the new
Chaos backend, three outdoor settings and launch commands. The measurements and
display-only architecture below describe the earlier reference-core version; they
do not validate the new Chaos mode.

Audience: people running the simulator with the Unreal view, and whoever maintains it.

## What it is

An Unreal Engine 5.8 window that shows the simulation with physically based lighting: Lumen global
illumination and reflections, virtual shadow maps, a physically based sky atmosphere with volumetric clouds,
height fog, and the real sun position over Bennett for the chosen date and time. The lighting is high-end;
the **geometry is not**: buildings are textured boxes, trees are smooth ellipsoids and the ground is a flat
textured plane (all generated from the physics world, no scanned or artist assets). It is not photoreal. The simulation itself is the same Python/C core
as the Qt GUI: Saarthi `fc.c` + `fcm.c` SITL, 8 sensor instances, the G474 and parachute models, companion
VO and VAJRA. Unreal **draws and reads the keyboard/gamepad; it never moves the aircraft**.

```
Python bridge (real time, 1 kHz plant)  --UDP JSON 127.0.0.1:47801, 120 Hz-->  Unreal (game mode)
          ^                                                                         |
          +------------------- UDP JSON 127.0.0.1:47802, input ---------------------+
```

The navigation camera that feeds VO is still the deterministic headless Panda3D renderer, not the Unreal
image (an Unreal-fed VO would break replay determinism and invalidate the navigation suite). The HUD says so.

## Run it

```
scripts\saarthi_unreal.bat                                   (test range, calm, Epic quality)
scripts\saarthi_unreal.bat --world bennett --environment noida_summer_afternoon
scripts\saarthi_unreal.bat --world bennett --quality cinematic --time 2026-12-21T08:00 --weather hazy
scripts\saarthi_unreal.bat --world indoor
```

The first launch of a world builds its Unreal level (about 1 minute) and the first start compiles shaders
(several minutes, once). Rebuild after changing a world: `.venv-sim\Scripts\python.exe scripts\ue_build.py --world all`.
Unreal 5.8 is found at `SAARTHI_UE_ROOT`, `D:\UE_5.8` or `C:\Program Files\Epic Games\UE_5.8`.

| Key | Action |
|---|---|
| T | take off (arms at zero throttle, climbs; hands over to POS_HOLD when airborne with VO) |
| L / 1-5 | land / modes STABILIZE, ALT_HOLD, POS_HOLD, LAND, OFFBOARD |
| W/S, arrows, A/D | throttle, roll/pitch, yaw (same mapping as the Qt GUI); gamepad: mode 2 sticks |
| O | fly the 20 m OFFBOARD circle |
| C | camera: chase, FPV, ground observer |
| G | parachute request |
| F1-F8 | faults: IMU2 bias, baro1 drift, mag interference, vibration, motor 0 failure, IMU0 freeze, H7 freeze, link loss |
| R / P / Esc | reset / pause / quit |

Cyan sphere = where the firmware believes the aircraft is (its estimate), so VO error is visible in 3D.

## Real-world environment

- **Sun:** NOAA solar-position algorithm for Bennett (28.450 N, 77.584 E) at the chosen IST date/time
  (`saarthi/ue/solar.py`, tested against solstice geometry). Visual only.
- **Site presets** (physics + matching sky): `noida_winter_morning` (10 °C, 1.5 m/s NW, hazy, 08:45 January),
  `noida_summer_afternoon` (41 °C, 4 m/s W, gusts σ 1.6 m/s, hazy, 15:00 May),
  `noida_monsoon_evening` (31 °C, 3.5 m/s E, overcast, 17:30 August). Temperature sets air density (41 °C is
  about 9 % thinner air: less thrust, more power); wind is specified at 10 m and scales with height by a
  power law (exponent 0.22), so near the ground the aircraft sees less wind. Typical seasonal values from
  public climate normals: PROVISIONAL, not site measurements, not a forecast.
- **Geometry:** every solid comes from the physics obstacle list; roads and pads are flat decals within 3 cm of
  the physics ground; the rendered ground extends 20 km so the horizon has no edge (finding F-5).

## How it is built

- `src/saarthi/ue/export.py`: world → `assets/generated/ue/<world>/manifest.json` (Unreal cm) + 2048 px albedo,
  normal and roughness maps from the same procedural patterns the nav camera uses (glass bays get low roughness).
- `unreal/scripts/build_world.py` (runs inside the editor): meshes via GeometryScript buffers with metre UVs,
  PBR master materials + instances, sky/sun/clouds/fog/post-process, the Blender `tarot650.glb` airframe with
  separate spinning props and translucent rotor-blur discs, cameras. Generated content is git-ignored.
- `unreal/SaarthiUE/Content/Python/init_unreal.py`: the in-game runtime, active only with `SAARTHI_UE_MODE=view`.
- Frame mapping (tested): Unreal X = north, Y = east, Z = up, cm; quaternion (w, x, y, z) → (w, −x, −y, z).

## Measured (RTX 5070 Laptop, 1920×1080 window, Epic, AC power; full simulation core running alongside)

| Run (evidence file in `logs/bench/`) | Frames | FPS | p50 / p95 / p99 ms | worst | > 50 ms | Sim RTF |
|---|---|---|---|---|---|---|
| test range, calm, take-off + circle (`unreal_test_range_epic_20261116_145302.json`) | 1,800 | 82.5 | 12.1 / 13.7 / 14.7 | 17.0 ms | 0 | 1.00 (min 0.995) |
| Bennett, summer preset, take-off + POS_HOLD + circle (`unreal_bennett_epic_20261116_145340.json`) | 1,800 | 80.3 | 12.5 / 13.8 / 14.4 | 15.7 ms | 0 | 1.00 (min 0.996) |
| test range, High, flown with real keypresses (`unreal_test_range_high_20261116_144601.json`, before the timing fix) | 4,161 | 128 | 7.8 / 9.1 / 9.8 | — | 0 | 1.00 |

Frame intervals are wall-clock (`perf_counter`) times between game-thread ticks after 240 warm-up frames
(the engine's own tick dt is clamped at 125 ms and was not used). Short runs; no 30-minute Unreal soak.

## Verified interactively (2026-11-16)

Launched through `scripts\saarthi_unreal.bat`; real key events sent to the focused Unreal window
(T, W held, O, C, C, Esc): the take-off armed and climbed, handed over to POS_HOLD, the OFFBOARD circle
started, the camera cycled chase → FPV → observer, Esc quit Unreal and the bridge cleanly. The HUD was
captured from the screen (it does not appear in Unreal `shot` screenshots). `--quality high` applied the
level-2 scalability groups (checked in the Unreal log). Gamepad input was not tested (no gamepad attached).

## Known limitations (honest list)

- No C++ module: Unreal's build tool needs the .NET Framework 4.x SDK, which is not installed on this machine
  (installing it needs admin rights). The view is driven from Unreal's Python plugin instead, which works in
  game mode with the editor binaries. A packaged/shipping build is therefore not possible as is.
- HUD = engine debug text (top-left), not a designed UI. Screenshots taken with `shot` omit it.
- Trees are lumpy ellipsoids inscribed in their physics cylinders (small black facets at the crown poles);
  wind sway is implemented but disabled because its material graph fails to compile on 5.8.
- Gamepad input not tested. Keyboard tested with synthetic key events, not by a person flying it.
- The 30 fps FPV requirement still refers to the Qt GUI's camera panel; the Unreal FPV is a full-screen view.
- The FPV view shows strong attitude oscillation in POS_HOLD/OFFBOARD on VO. That is real simulator
  behaviour (finding F-9 in VALIDATION.md), not a display error: the HUD prints sim-truth and Unreal-actor
  attitude, which agree.
- The parachute model reads the 10 m wind (it does not apply the new height shear), so under the site
  presets its drift is slightly overstated near the ground.
- Not exercised: Cinematic/Performance presets, the indoor world in a flight, monsoon/winter presets in Unreal.

## Disk use (this machine)

Unreal engine install ~30 GB (`D:\UE_5.8`). Project-generated, git-ignored: `unreal/SaarthiUE/Content` 36 MB,
`Intermediate` 119 MB, `Saved` 9 MB, `assets/generated/ue` 52 MB; Unreal's shared shader/derived-data cache
in `%LOCALAPPDATA%\UnrealEngine` ~0.6 GB. All regenerate with `scripts\ue_build.py`.
