# Earth and GPS-denial experiments

The primary workflow is now the [original offline Unreal world](ORIGINAL_WORLD.md):
run `scripts\unreal_world.bat`. The Cesium workflow below is optional and separate.

This implements geographic scenario authoring, a seeded GPS receiver, and guarded
GPS/odometry firmware inputs. It is a research simulator, not certified flight firmware.
No claim of "world's best", surveyed terrain accuracy or real-aircraft readiness is made.

## Native Unreal setup

```powershell
.\scripts\unreal_earth.bat
```

The launcher opens the **Unreal Editor**, the Earth level, and a native **Saarthi Earth**
menu. It preserves an existing level rather than rebuilding over your edits. The old
browser prototype is no longer the primary workflow and its local server was stopped.

1. Use Unreal's **Cesium** panel to connect your ion account and choose a project token.
2. Choose **Saarthi Earth > Load terrain, imagery and buildings**. This enables Cesium
   World Terrain, aerial imagery, and available OSM buildings inside Unreal.
3. Choose **Select geographic origin (Details)**. Set longitude, latitude and ellipsoidal
   height in the native Details panel. Globe anchors keep regions geographically placed
   as you change the origin.
4. Choose **Add GPS-denied sphere at selection**. Move the selected sphere using the
   viewport gizmo. Scale it uniformly: a scale of 50 means a 25 m radius (the engine's
   unit sphere has radius 50 cm). Unequal axis scales are rejected on export.
5. Choose **Save GPS scenario**. This exports the spheres and saves the level; it does
   not start a drone flight.

Until a project token is configured, detailed layers are not instantiated and the viewport
uses coarse Natural Earth imagery over the ellipsoid. This fallback is not realistic
terrain. The native scene has Lumen lighting, atmospheric sky, automatic exposure,
and terrain collision-mesh generation configured. Each terrain/building tileset has
a 256 MB tile-cache budget; the project retains its 2400 MB texture pool for the 8 GB GPU.
These are budgets, not measured FPS guarantees. Provider coverage and accuracy vary.

The native Cesium project token stays in its generated Unreal data asset, outside Git;
the exporter never copies it into scenario JSON or logs. Internet access and the
appropriate dataset access are required for streamed imagery/terrain.

The editor saves `configs/local/gnss_unreal.json` (ignored by Git). To use those GPS regions
with the existing local flight simulator:

```powershell
.\scripts\saarthi_unreal.bat --gnss-scenario configs/local/gnss_unreal.json --seed 1
```

This command runs the **local Bennett test scene**, georeferenced at the selected launch
coordinates. It does not import the globe's terrain into flight physics or the VO camera.
Reference physics remains the default; Chaos remains experimental. The origin means
the vehicle's configured launch position even when the test scene has a nonzero NED
launch offset. The visible model dimensions remain in metres.

Red wire spheres display the denial areas in the flight view. GPS availability and the
active region names appear in the HUD. A sphere is a volume, so a drone can leave it
vertically. Overlapping spheres form a union. If the launch point is inside a sphere,
GPS starts denied; place the sphere away from launch for GPS → denial → recovery.

## Receiver and firmware

The receiver uses seeded position/velocity noise, a configurable sample rate, acquisition
delay, recovery delay and latency. Availability is evaluated from Earth-centred distances
between the vehicle and sphere centres. The sensor consumes truth, then sends only an
FCW GNSS fix (quantised latitude/longitude, height, noisy NED velocity and timestamp).
Entering denial clears queued fixes; leaving it requires the recovery delay. The firmware
may retain GPS_OK until its existing timeout expires. It continues to accept fresh VO
odometry; if both horizontal sources expire, existing mode fallback rules apply.

The multi-sensor firmware rejects untrusted, stale (>500 ms), future, replayed,
out-of-range-coordinate and non-finite fixes. These failures raise the existing
GNSS_UNTRUSTED event. This is input validation, **not** a spoofing detector or a
complete integrity-monitoring solution. Existing FSM names are unchanged.

The default receiver is intentionally a simplified model: no satellite constellation,
RF propagation, receiver hardware, multipath, surveyed magnetic field or urban-canyon
occlusion is simulated. The airframe still uses provisional parameters.

## Unreal globe asset

Cesium for Unreal 2.31.0 / UE 5.8 is pinned in `configs/sim/earth/cesium.lock.json`.
The downloaded archive's SHA-256 was verified against the release metadata. The plugin,
archive, request cache and generated assets are ignored by Git. On another machine:

```powershell
.\scripts\setup_earth.bat
.\scripts\ue_earth.bat --config configs/local/gnss_unreal.json
```

The build recreates `/Game/Saarthi/Maps/Saarthi_Earth`; use it explicitly when you want
to regenerate the level from a configuration. Ordinary `unreal_earth.bat` launches
preserve edits. The level contains a WGS84 globe, data layers, and editable denial regions.
Its build checks that a 1 m height change
maps to exactly 100 Unreal units at scale 100 percent. It does not enter Play/Simulate.
Open the project with `-EnablePlugins=CesiumForUnreal` when inspecting this level;
ordinary local-flight launches do not require the optional globe plugin.

The native tools now configure terrain, aerial imagery and building layers. **No data
connection was configured during verification**, so their streamed appearance and
collision geometry have not been verified. The fallback is an imagery-covered ellipsoid.
Earth coordinate precision is not the same as terrain/source accuracy. Heights are
WGS84 ellipsoidal; a geoid model is required to convert reliable mean-sea-level data.

## Replay and future RL

The existing `Scenario` format accepts an inline `gnss` object with the same schema as
`configs/sim/gnss/bennett_denial.yaml`. The same fixed-step sensor model is used in the
desktop host and offline scenario path. Preserve scenario JSON, seed, firmware binary
and software versions for reproducibility. Recorder columns include `gnss_state`
(-1 disabled, 0 acquiring, 1 available, 2 denied, 3 recovering) and `gnss_fix_age_s`;
events record denial/recovery transitions. These are evaluator diagnostics and must
not be fed to a learned policy as privileged truth.

The repository's existing RL environments are separate models. This work does not train
a policy or certify transfer to this firmware or a real aircraft. Before stability RL:
validate the baseline flight loop; define observation/action/reward contracts; ensure
sensor-only observations; calibrate actuator/latency/contact models; then use held-out
seeds and environments. Freeze dataset versions before comparing policies.

Remaining work: shared streamed-terrain collision and camera geometry, local-frame
handoff/rebasing for long-distance flight, calibrated vehicle/sensors, validated estimator
handover, and independently requested simulator smoke and mission acceptance runs.

## Verification on 2026-11-17

- C builds completed with `FC_TESTS_PASS` and `FCM_TESTS_PASS`.
- CPU suite: 714 passed, 26 skipped, 7 simulator/GPU tests deselected.
- After the final coordinate/configuration/report changes: 80 focused tests passed.
- Headless browser: globe loaded, regions added/removed, scenario saved/reloaded;
  no page errors. Screenshot: `logs/ue/previews/earth_setup.png`.
- Unreal editor asset build: WGS84 scale 100%, one metre = 100 Unreal units;
  receipt at `assets/generated/ue/earth/build.json`.
- No Unreal flight smoke, mission acceptance, hardware run or RL training performed.

Native-editor revision: the Unreal asset build also verified the Cesium imagery
component, data-layer asset IDs, native menu creation, and geographic/radius export
of the actual sphere actor. Detailed streamed graphics remain dependent on data access.

Sources: [Cesium Unreal quickstart](https://cesium.com/learn/unreal/unreal-quickstart/),
[globe object placement and local frames](https://cesium.com/learn/unreal/unreal-placing-objects/),
[CesiumJS terrain/data setup](https://cesium.com/learn/cesiumjs-learn/cesiumjs-quickstart/),
[PX4 visual-inertial navigation](https://docs.px4.io/v1.14/en/computer_vision/visual_inertial_odometry).
