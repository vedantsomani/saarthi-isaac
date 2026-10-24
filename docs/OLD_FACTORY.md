# Old factory Blender environment

The original factory set is created locally in Blender 5.2, in metres with Z up.
It is shared presentation artwork for the Automata and C blackbox projects.
A separate baked USD export now supports Isaac flight and blackbox runs; see
[factory simulation](FACTORY_SIMULATION.md). It is an original environment,
not a surveyed reconstruction. Blender renders alone do not establish simulator
mission acceptance.

Generated files stay in ignored `logs/old_factory_blender`:

- `old_factory.blend`: editable architecture, machinery, courtyard props,
  procedural materials, atmospheric lighting and four cameras.
- `factory_preview.png`: 1280 × 720 composition check.
- `factory_cinematic_4k.png`: 3840 × 2160 establishing shot.
- `factory_courtyard_1440p.png`: 2560 × 1440 ground-level view.
- `preview_receipt.json`, `final_receipt.json`: dimensions, render-device identity,
  object/polygon totals and SHA-256 artifact hashes.

Open the `.blend` in Blender. Camera 01 is the main establishing shot; cameras
02, 03 and 04 provide courtyard, drone overview and machinery views. Numpad 0
switches into the active camera view; F12 renders it. Collections organize
architecture, windows, roofs, chimneys, machinery, props and vegetation.
Camera 01 also contains a ten-second camera rise over frames 1–240 at 24 fps.
The animation is editable in the timeline; no video render is claimed.

The set uses local procedural brick, erosion, roughness and rust shaders rather
than downloaded assets. Missing window panes reveal real interior trusses.
Rendering uses Cycles OptiX on the NVIDIA GPU, denoising and adaptive sampling;
the construction seed is 47. Scene generation is deterministic, although GPU
render results can differ with Blender/driver versions.

Rebuild with Blender's own executable and bundled Python:

```powershell
& 'C:/Program Files/Blender Foundation/Blender 5.2/blender.exe' --background --factory-startup --python tools/build_old_factory.py -- --phase preview
& 'C:/Program Files/Blender Foundation/Blender 5.2/blender.exe' --background --factory-startup --python tools/build_old_factory.py -- --phase final
```

The final phase loads the saved `.blend`, so manual edits can be preserved. Run
preview again only to regenerate the set. Blender's numbered backup preserves
the previous saved file. Interchange with Isaac requires baking procedural
materials, collision authoring, route/geofence alignment, and separate simulator
smoke and full-mission checks; a `.blend` render alone does not validate these.

The AI-generated image under `output/imagegen` is a separate concept reference;
the PNGs above are actual Blender Cycles renders of editable 3D geometry.
