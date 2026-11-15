# Aircraft and world assets

## Single dimensional source

`configs/sim/aircraft/tarot_ironman650_provisional.yaml` is the only source of aircraft dimensions:
rotor positions, hub height, prop diameter, gear contact points, collision radius, mass and inertia.
Physics (`simcore.vehicle`), the runtime procedural model (`render/aircraft.py`) and the Blender model
(`tools/blender/build_tarot_model.py`) all read it, so what you see is what is simulated. All values are
PROVISIONAL (no CAD, scale, pendulum or thrust-stand data exist yet). When CAD arrives, update the YAML
from it, set `status: CAD`, and rebuild; do not hand-edit meshes to change dimensions.

## Blender pipeline (Blender 5.2.1 LTS, installed)

```bat
"C:\Program Files\Blender Foundation\Blender 5.2\blender.exe" -b --factory-startup -P tools\blender\build_tarot_model.py -- ^
    --config configs\sim\aircraft\tarot_ironman650_provisional.yaml --out assets\generated
```
Outputs (git-ignored, regenerated on demand): `tarot650.blend` (editable source with named parts and PBR
materials: procedural carbon twill, aluminium, anodised red, plastic), `tarot650.glb` (LOD0, 2,464 triangles),
`tarot650_lod1.glb` (50 % decimated), `tarot650_collision.glb` (simplified proxy matching the physics collision
sphere), `build_report.json`.
Axes: Blender model +X = body forward, +Y = left, +Z = up (FRD → Blender = (x, −y, −z)); the glTF exporter
converts to glTF Y-up. Pivot = centre of mass. The FC enclosure, battery and camera are generic shapes:
they do not represent the real Saarthi PCB or wiring.

Fusion: Autodesk Fusion is installed but no Tarot or Saarthi mechanical CAD was found in the workspace. The
intended path is Fusion → STEP/OBJ export → dimensions copied into the YAML (+ mass properties from Fusion's
physical properties) → rebuild. Not exercised in this session (no source design).

## Runtime model

The interactive and headless renderers build the same model procedurally at start-up (no file I/O,
deterministic). Rendering mesh, collision geometry (gear points, prop tips, collision sphere in physics)
and inertial properties are separate by construction. Props spin from the simulated rotor speeds; above
~150 rad/s they are drawn as translucent discs (motion-blur representation).

## Worlds

| World | Source | Accuracy statement |
|---|---|---|
| Test range | synthetic | exact by construction |
| Bennett-inspired campus | 23 building footprints + 9 roads + 3 grounds traced from the university's published campus plan, scaled by its scale bar (130 m / 244 px) | footprints approximate; heights estimated from storeys; trees procedural; no terrain, imagery or survey; NOT an accurate reconstruction |
| Indoor course | synthetic 40 × 24 × 7 m hall | exact by construction |

Bennett identity: Bennett University, Greater Noida (≈28.45 N, 77.58 E; origin "Zero Point Circle" on the
plan). OpenStreetMap, elevation data, Cesium and licensed imagery were not used: the offline plan-based model
needs no network or credentials, and map/imagery licences (OSM ODbL attribution, imagery terms, offline tile
redistribution) would need separate review before shipping such data.

All obstacles exist once in `simcore/worlds.py`; physics collision, rangefinder ray-casts and rendering use that
list. Tree crowns are rendered as ellipsoids inscribed in their collision cylinders (collision is slightly
conservative near crown top and bottom).
