# Unreal Engine 5 view

Audience: people running the simulator with the Unreal view, and whoever maintains it.

## What it is

An Unreal Engine 5.8 window that shows the simulation photorealistically: Lumen global illumination and
reflections, virtual shadow maps, a physically based sky atmosphere with volumetric clouds, height fog, and the
real sun position over Bennett for the chosen date and time. The simulation itself is the same Python/C core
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

| Run | Frames | FPS | p50 / p95 / p99 ms | > 50 ms | Sim RTF |
|---|---|---|---|---|---|
| test range, calm, flying circle | 1,800 | 81.7 | 12.1 / 13.6 / 14.7 | 3 | 0.999 |
| Bennett, summer preset, take-off + POS_HOLD + circle | 1,800 | 80.5 | 12.3 / 13.6 / 14.3 | 3 | 0.996 (min 0.84) |

Frame times are the game-thread tick interval measured by the runtime after 240 warm-up frames
(`logs/bench/unreal_*.json`). These are short runs; no 30-minute Unreal soak has been run.

## Known limitations (honest list)

- No C++ module: Unreal's build tool needs the .NET Framework 4.x SDK, which is not installed on this machine
  (installing it needs admin rights). The view is driven from Unreal's Python plugin instead, which works in
  game mode with the editor binaries. A packaged/shipping build is therefore not possible as is.
- HUD = engine debug text (top-left), not a designed UI. Screenshots taken with `shot` omit it.
- Trees are lumpy ellipsoids inscribed in their physics cylinders (small black facets at the crown poles);
  wind sway is implemented but disabled because its material graph fails to compile on 5.8.
- Keyboard/gamepad in the Unreal window have not been exercised by hand; the benchmark drives the pilot
  through the same `PilotInput` code the keys use.
- The 30 fps FPV requirement still refers to the Qt GUI's camera panel; the Unreal FPV is a full-screen view.
- Not exercised: Cinematic/Performance presets, the indoor world in a flight, monsoon/winter presets in Unreal.
