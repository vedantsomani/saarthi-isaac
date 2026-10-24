# Factory simulation and checked loops

The editable Blender factory now has a separate Isaac USD export with baked
textures and 592 static structural colliders. Visual props and vegetation are
not collision geometry. Generated scenes, textures, renders, recordings and
receipts stay in ignored `logs/`.

The factory runner uses a single Crazyflie, SI units, gravity, rigid-body mass
and inertia, commanded thrust/torque and PhysX contacts. Factory runs use a
0.01-second physics step and 8 position / 2 velocity solver iterations. The
factory mission renders every fourth step (25 frames per simulated second) to
reduce GPU work without reducing physics frequency. Rotors
start at rest to prevent the stock asset's initial spinning joints from tipping
the unpowered vehicle during startup. The original FSM names remain intact.

This is an approximate simulation, not a calibrated digital twin. Concrete
friction (static 0.7, dynamic 0.5) and restitution (0.05) are assumed. The
controller does not model full propeller aerodynamics, motor lag or battery
depletion. GPU dynamics uses discrete contacts; continuous collision detection
is disabled because that backend does not support it. A completed route and
the smoke drop test establish the tested operating case, not every possible
flight or collision. Mission `collision_count` measures the existing obstacle
geometry checks, rather than all physical contacts with factory meshes.

The bundled Isaac Python and matching bundled Torch/Warp are selected by
`scripts/isaac_runtime_env.bat`. The tested Isaac Lab checkout is the ignored
`external/IsaacLab` at `v3.0.0-EA`; launchers choose the installed base Python
experience unless an experience is explicitly supplied.

Run the separate smoke test:

```powershell
scripts/run_v01_regression.bat smoke --environment-usd logs/old_factory_isaac/factory_physics.usda --physics-dt 0.01
```

The smoke result includes a gravity trajectory comparison and a sphere settling
on the factory floor. It does not claim mission completion.

Run three checked full missions in the visible Isaac window:

```powershell
scripts/run_factory_loop.bat --iterations 3
```

Use `--headless` for unattended checks, `--minutes 10` for a bounded duration,
or `--forever` to continue until stopped. Each mission opens a fresh simulator,
flies at real-time pace, lands and exits before the next starts. Each run must
produce a fresh success summary with all waypoints and an observed avoidance
transition; any failure stops the loop. The loop prints its receipt and `STOP`
file path. Create that file to finish the current mission and stop before the
next. Closing the Isaac window ends the current mission and stops the loop.

The blackbox Isaac runner uses measured COM acceleration for impact detection.
It does not turn altitude/velocity proximity into a fabricated contact flag.
Its batch launcher checks a completion receipt written before Kit shutdown,
so a Python validation error cannot be hidden by Kit's fast process exit.
Normal recorder flights descend through a continuous 0.32 m/s altitude setpoint
instead of jumping from hover height directly to the ground. The C acceleration,
attitude and descent thresholds are unchanged.

Each run saves telemetry, an acceptance summary, a manifest and a renderer
screenshot. `loop_status.json` records accepted runs and hashes. No unbounded
loop starts by default. The professor campus demonstration retains its own
scene and acceptance criteria; the factory option is available in the main
mission and blackbox integration runners.

The source Blender project is `logs/old_factory_blender/old_factory.blend` and
its 4K render is `logs/old_factory_blender/factory_cinematic_4k.png`. Re-export
through Blender with:

```powershell
& 'C:/Program Files/Blender Foundation/Blender 5.2/blender.exe' --background logs/old_factory_blender/old_factory.blend --python tools/export_factory_isaac.py
```

Re-author the collision layer with `author_factory_collisions` from
`saarthi.sim.factory_scene` after a new export, then repeat both integration
checks. The export preserves metre/Z-up coordinates and does not overwrite the
Blender source.
