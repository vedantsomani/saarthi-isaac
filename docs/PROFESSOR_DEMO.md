# Phase 20 professor demo

The Phase 20 runner is a real single-Crazyflie Isaac Sim mission, not a text
manifest generator. It loads the Bennett fallback world, creates a visible Kit
dashboard, feeds simulated measurements into the estimator, evaluates the
classical belief planner through the PRAHARI shield, applies controller and wind
forces through PhysX, records inspection findings, returns, lands, and reaches the
preserved `COMPLETE` FSM state. It never writes the vehicle pose.

## Launch modes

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

The window shows one official Isaac Lab Crazyflie at physical scale, daylight,
materials, OSM-boundary-derived approximate campus masses, an inspection path,
maintenance pavilion, solar assets, a utility mast, route beacons, and a close
follow camera. The dashboard reports FSM/mode/armed state, position and target,
route progress, GNSS state, covariance, estimator health, flow quality, shield
decision/count, replay/live weather, wind/gust, findings, and status.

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

The historical validated windowed run was
`phase20_windowed_acceptance_final` on an RTX 5070 Laptop GPU. It reached
`COMPLETE` after 155.28 simulated seconds with 5/5 route points, four findings,
zero collisions, zero safety violations, and exactly one `MODIFY` intervention.
The denial lasted 16.00 s, covariance grew by 0.02154 m², estimator RMSE was
0.20131 m, final position error was 0.37425 m, path length was 151.347 m, and
maximum physical weather force was 0.03526 N. Peak windowed VRAM was 4,485 MiB,
below the 7,168 MiB target.

The current clean headless run is `phase22_clean_headless`. It reached `COMPLETE`
after 161.22 simulated seconds with 5/5 route points, four findings, zero
collisions/safety violations, one `MODIFY` intervention, 0.608894 m² covariance
growth, 0.217487 m estimator RMSE, 0.374231 m final position error, and 0.042560 N
maximum physical weather force. Its manifest records `git_dirty=false`. The
separate clean windowed retry `phase22_clean_acceptance` crashed in the host
PhysX CUDA shim before writing a completion receipt and is not counted as a
passing visual run. A bounded CPU/performance retry (`phase22_clean_acceptance_cpu`)
completed the mission and wrote four viewport images, but Kit again terminated
before the launcher receipt; those images are viewport-only and do not show the
dashboard, so this also does not satisfy the professional visual/UI gate.

## Claim boundaries

- The Bennett provider uses the official local OSM campus boundary, but building
  masses are hand-aligned approximations, not surveyed/georeferenced structures.
- Inspection props are lightweight visual context and do not claim asset-level
  reconstruction. No Cesium/photogrammetry credentials were available.
- Replay weather is the deterministic default. `--weather configured` and
  `--weather live` are available; live service failure falls back honestly.
- The detector consumes deterministic typed synthetic evidence for known anomaly
  classes. It is not an open-world RGB/thermal perception model.
- The translational estimator uses simulated perfect attitude as a declared input;
  position/velocity remain sensor-estimated.
- Viewport captures exclude docked Kit UI. The live dashboard was constructed and
  updated (`ui_created=true`), but desktop-level capture could not be collected
  because the in-app native control bridge was unavailable on this host.
- Acceptance is empirical for this simulator/configuration. It is not a real-world,
  unknown-obstacle, or arbitrary-weather safety guarantee.
