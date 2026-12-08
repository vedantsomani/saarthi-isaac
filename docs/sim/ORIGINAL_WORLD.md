# Original offline Unreal world

Open the native editor from the project folder:

```powershell
.\scripts\unreal_world.bat
```

This opens `/Game/Saarthi/Maps/Saarthi_foothills`, preserving existing edits.
The launcher uses Isaac's bundled Python, then starts Unreal Engine 5.8. No browser,
Cesium plugin, online terrain account, or downloaded asset library is required.
The first launch builds missing assets; later launches reuse them.

## Scene and assets

The original fictional North Indian foothill setting includes a 1,536 x 1,536 metre
terrain patch, a graded village, houses with individual windows and sunshades, market
awnings, a community hall, water tower, farm plots, roads, streetlights, benches,
trees, and the existing detailed Tarot drone. Terrain samples are 12 metres apart;
each cell uses two explicit triangles. Heights, footprint dimensions and GPS radii
are in metres internally, converted to centimetres at the Unreal boundary.

Terrain meshes, plaster/ground PBR textures, architecture, vegetation and detail
meshes are generated locally and reproducibly. Lumen, atmospheric sky, volumetric
clouds/fog and material roughness/normal maps use the existing Unreal pipeline.
Terrain is chunked, repeated trees share mesh assets, and details are batched by
material. These choices target the existing 8 GB GPU budget; flight FPS has not
been measured for this world.

This is a bounded, fictional environment at real scale. It is not a reconstruction
of India/Pakistan, a planet-wide terrain model, or a claim of GTA-level fidelity.
The WGS84 launch coordinate is an experiment anchor, not a claim that these buildings
exist there. The terrain joins the simulator's flat ground at its perimeter.

## Native GPS-region editing

1. Use **Saarthi World > Focus village** to orient the viewport.
   Hold the right mouse button and use WASD to move the editor camera.
2. Select the orange wire sphere in **Scenario/GPS denied regions** in the Outliner.
3. Move it with Unreal's translation gizmo and resize it uniformly. Scale 60 means
   a 30 metre radius; unequal scales are rejected. Sphere rotation is irrelevant.
4. **Add GPS-denied sphere at selection** adds another region. Delete a region in
   the Outliner to remove it. Overlapping regions form a union.
5. **Save GPS scenario** writes `configs/local/gnss_foothills.json` and saves the map.

The initial region is 65 metres north and 12 metres above the launch position, with
a 30 metre radius, so GPS is available at launch after receiver acquisition.
Region meshes have no collision, cast no shadows, and are hidden during play; the
runtime displays its own wire outlines from the exported configuration.
Saving a scenario does not start a flight. The geographic conversion includes the
world's nonzero launch offset and uses the same WGS84 frame as the GNSS receiver.

When a separate simulation run is wanted:

```powershell
.\scripts\saarthi_unreal.bat --world foothills --gnss-scenario configs/local/gnss_foothills.json --seed 1
```

The exported JSON must exist first. Reference physics is the default. `--physics chaos`
selects the experimental Unreal backend; it has not passed flight acceptance here.

## Builds and geometry boundaries

```powershell
.\scripts\unreal_world.bat --build-only
```

This explicitly regenerates the map and its original assets, replacing native map
edits. Save any desired edited level under a different name before rebuilding.
The build exports its default scenario under `assets/generated/ue/foothills/scenario.json`;
it does not overwrite your saved local GPS configuration. Generated meshes, textures,
maps and logs remain ignored by Git; the generators are source-controlled.

Terrain vertices and triangle diagonals are shared by Unreal collision, the reference
contact/range model and the Panda navigation camera. Buildings and substantial detail
solids share the existing obstacle pipeline. The navigation camera is still Panda,
not Unreal imagery; the Unreal lighting upgrade does not validate visual odometry.
Tree crowns retain conservative cylinder proxies, and the reference landing-gear
model uses vertical surface contacts. Thin surface markings remain visual decoration.

Move GPS regions in the editor. Changing building or terrain meshes manually does
not update the external reference physics/sensor scene; change the source generator
and rebuild to keep those geometries aligned.

Validation is limited to pure tests, asset compilation and static editor renders.
No takeoff, mission acceptance, RL training or hardware flight validation is implied.

The 2026-11-17 build completed with zero builder warnings: 29,070 terrain triangles,
733 base solids, 54 surface patches, 5,489 facade/streetscape elements in eight batches,
and 11 textured material instances. The CPU suite passed 734 tests (26 skipped,
7 integration/GPU tests deselected); after the final scenery/shading changes, the
27 focused terrain, GPS conversion, scenery and CPU navigation-mesh checks passed.
Build and preview receipts are under ignored `logs/ue` and generated map folders.
The checked overview is `logs/ue/previews/foothills.png`.

Static asset previews can be regenerated without Play/Simulate:

```powershell
.\scripts\ue_preview.bat --world foothills
.\scripts\ue_preview.bat --world foothills --detail
```
