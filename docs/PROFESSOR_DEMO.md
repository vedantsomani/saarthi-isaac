# Phase 20 professor demo

The Phase 20 runner is a real single-Crazyflie Isaac Sim mission, not a text
manifest generator. It loads the Bennett fallback world, creates a visible Kit
dashboard, feeds simulated measurements into the estimator, evaluates the
classical belief planner through the PRAHARI shield, applies controller and wind
forces through PhysX, records inspection findings, returns, lands, and reaches the
preserved `COMPLETE` FSM state. It never writes the vehicle pose.

## Launch modes

The default campus now includes the shared realistic presentation layer described
in [world graphics](WORLD_GRAPHICS.md): textured PBR surfaces, repeated facade
windows, roof detail, broadleaf crowns and softer daylight. Use `--graphics classic`
for the original look. Presentation changes do not validate a new flight run;
retain the separate smoke/acceptance boundaries below.

On the installed Isaac 6.1 runtime, the runner uses a 0.01-second physics step,
at least 8 position / 2 velocity contact-solver iterations, and initially resting
rotor joints. This prevents the unpowered startup contact from tipping the
vehicle. Smoke now checks that it remains upright as well as finite; the full
mission still requires all existing acceptance conditions.

Run the deterministic professor story in a Kit window:

```bat
scripts\run_prahari_demo.bat --run-id professor_demo --screenshot
```

The default auto-story calls the same `button_command`/`FlightCommandAPI` path as
the UI. It performs ARM, TAKEOFF, a brief MANUAL move, HOLD, AUTO, denial, gust,
recovery, RTL, and LAND deterministically. Dashboard controls are deliberately
locked in this mode so unrelated keyboard events cannot corrupt an acceptance run.

For a professor-operated story, enable the actual panel buttons and keyboard:

```bat
scripts\run_prahari_demo.bat --operator --run-id professor_operator
```

The operator must ARM/TAKEOFF, demonstrate MANUAL movement, select HOLD and AUTO,
and may then inject denial/gust/recovery or request RTL/LAND. Keyboard and buttons
only enqueue typed commands; neither path mutates the FSM, flight mode, or pose
directly.

Keys are `T` takeoff, `1` MANUAL, `2` or `H` HOLD, `3` AUTO, `WASD` horizontal
motion, `X/Z` climb/descent, `Q/E` yaw, `R` RTL, `L` LAND, and Space emergency
HOLD. The panel exposes ARM, TAKEOFF, MANUAL, HOLD, AUTO, TRIGGER GNSS DENIAL,
RESTORE GNSS, INJECT GUST, RETURN HOME, and LAND.

## Integration levels

Simulator smoke and full-mission acceptance are intentionally separate:

```bat
scripts\run_prahari_demo.bat --viz none --smoke-seconds 2 --run-id prahari_smoke
scripts\run_prahari_demo.bat --viz none --run-id prahari_headless_acceptance
scripts\run_prahari_demo.bat --viz none --run-id phase22_clean_headless
```

Smoke verifies app/scene/articulation startup, finite state, physics stepping, and
clean shutdown. Its JSON says `SIMULATOR_SMOKE_ONLY` and
`full_mission_claimed=false`; it cannot satisfy the professor-demo gate.

## Visible story and evidence

The window shows one official Isaac Lab Crazyflie at physical scale in a polished,
lightweight Bennett presentation environment. The locally generated scene combines
OSM-boundary-derived approximate building masses with rooflines, glass bands,
facade fins, landscaped trees and shrubs, a paved road with curbs and lane markings,
a launch plaza and portal, benches and streetlights, a detailed maintenance
pavilion, solar arrays, a utility mast, illuminated route guides, and a cinematic
follow camera. Warm key light, cool fill light, and restrained emissive accents keep
the route legible without external texture packs or asset downloads. The dashboard
reports FSM/mode/armed state, position and target, route progress, GNSS state,
covariance, estimator health, flow quality, shield decision/count, replay/live
weather, wind/gust, findings, and status.

The story includes a 16 s measurement-boundary GNSS denial, changing flow quality,
physical drag and gust force, and one controlled unsafe AUTO proposal. The shield
modifies that proposal for P5 flight-envelope compliance; the mission then
continues to all five route points, RTL, physical landing, and `COMPLETE`.

Each full run writes an ignored directory beneath
`logs\professor_demo\<run-id>\` containing:

- `summary.json` with independently evaluated acceptance booleans and measurements;
- `manifest.json` with commit/runtime/config hashes and the success result;
- `telemetry.csv` with truth (evaluation only), belief, GNSS, flow, weather force,
  shield, route, and finding fields;
- `inspection_report.json` and `inspection_findings.csv`;
- optional `viewport_denial.png`, `viewport_shield.png`,
  `viewport_inspection.png`, and `viewport_complete.png`.

The runner returns nonzero unless every acceptance predicate passes. A screenshot
or a reached terminal state alone cannot manufacture mission success. The batch
launcher also requires a unique completion receipt, so a premature Kit shutdown
cannot masquerade as success merely because Kit returned zero.

## Measured acceptance

The final clean windowed run is
`phase22_clean_windowed_printwindow_final4` on the RTX 5070 Laptop GPU. Its
manifest records commit `9b375cf` and `git_dirty=false`. It reached `COMPLETE`
after 161.22 simulated seconds with 5/5 route points, four findings, zero
collisions/safety violations, and exactly one `MODIFY` intervention. The denial
lasted 16.00 s, covariance grew by 0.608894 m^2, estimator RMSE was 0.217487 m,
final position error was 0.374231 m, path length was 167.942 m, and maximum
physical weather force was 0.042560 N. Peak VRAM was 4,450 MiB, below the
7,168 MiB target. The run recorded `native_capture_count=4`,
`renderer_panel_count=4`, and `viewport_capture_mode=`
`NATIVE_KIT_WINDOW_WITH_RENDERER_EVIDENCE_PANEL`. Direct inspection confirmed all
four PNGs contain the PRAHARI dashboard, Kit panels, and the real renderer frame
inside the labeled `KIT RENDERER FRAME - CAPTURED` panel.

The schema-2 manifest inventories 12 emitted artifacts by SHA-256. The launcher
receipt `_launcher_receipt_1905513403142374726.json` has exit code 0, matches the
manifest and summary hashes, and carries the eight PNG hashes.

The clean headless companion `phase22_clean_headless_postcommit_cuda_retry`
records the same mission metrics and `git_dirty=false` without desktop capture;
it is the reproducibility fallback when a GPU host is operated headlessly.

## Claim boundaries

- The Bennett provider uses the official local OSM campus boundary, but building
  masses are hand-aligned approximations, not surveyed/georeferenced structures.
- Architecture, landscaping, road furniture, and inspection props are lightweight
  procedural visual context. They do not claim asset-level photogrammetric fidelity
  and are deliberately non-colliding except for the existing building proxies and
  local ground surface. No Cesium/photogrammetry credentials were available.
- Replay weather is the deterministic default. `--weather configured` and
  `--weather live` are available; live service failure falls back honestly.
- The detector consumes deterministic typed synthetic evidence for known anomaly
  classes. It is not an open-world RGB/thermal perception model.
- The translational estimator uses simulated perfect attitude as a declared input;
  position/velocity remain sensor-estimated.
- The deterministic visual run captures the Kit window off-screen with Win32
  `PrintWindow(PW_RENDERFULLCONTENT)` and trims only DPI-generated outer black
  padding. This is evidence of rendered simulator UI on this host, not a
  physical display or native operator-control bridge. The live dashboard was
  constructed and updated (`ui_created=true`); `--operator` remains the path for
  real keyboard/button interaction.
- Acceptance is empirical for this simulator/configuration. It is not a real-world,
  unknown-obstacle, or arbitrary-weather safety guarantee.
