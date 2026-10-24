# Bennett University reconstruction sources and intake

## Built campus scene

The default static Isaac scene is now a public-reference exterior reconstruction
of Bennett University. It uses the official scaled plan rather than the old four
invented building masses. Geometry is in metres, north is positive Y, and Zero
Point Circle is the local origin.

It contains 23 building groups: A/B/M/N, C2-C11 (C2/C3 share a traced footprint),
D1-D6, L1 cafeteria, guest house, sports complex and warehouse. Concave footprints
retain courtyards. Academic buildings use blue curtain walls and cream structural
portals; hostel buildings use white facades, small windows and colored panels.
Roads, sidewalks, lane paint, parking, the central roundabout, football markings
and goals, open grounds, 220 instanced trees, lamps and the campus perimeter are
included. Block signs have generated 1024-pixel nameplates; tiled ground materials
have 1024-pixel color, roughness and normal maps.

Building positions and outlines are manually traced from the published 2024 map.
Heights and several exterior details are estimated, and interiors are not modeled.
This is a source-based reconstruction, not a survey-verified 1:1 digital twin.

```powershell
# Open the actual 3D campus and keep the static viewer running until closed.
scripts\view_bennett.bat

# Export a 4K image and USD scene with a receipt.
scripts\preview_world.bat --scene bennett --view campus --resolution 4k --frames 120 --output-dir logs\bennett_preview_4k

# Other views: launch, architecture, hostels, sports; all captures all five.
scripts\preview_world.bat --scene bennett --view all --resolution 4k
```

Generated USD, pictures, textures and source documents remain under ignored
`logs/`. The default scene needs no external campus asset or survey file. The
original professor mission world remains available as `--scene legacy` in the
static preview. The flight-demo launcher retains its existing mission geometry;
no new flight acceptance is implied by these static renders.

## Official references inspected

- [2024 official land-use policy](https://www.bennett.edu.in/wp-content/uploads/2024/05/7.1.5_Policy.pdf),
  page 19: campus land-use map, north arrow, metre scale, entrance, Zero Point
  Circle, academic A/B/M/N, hostel C/D blocks, cafe, guest house and sports complex.
- [2023 official BUMUN brochure](https://www.bennett.edu.in/wp-content/uploads/2023/04/BUMUN2023.pdf),
  page 10: road map and block labels.

These establish useful layout references for their publication dates. They do not
provide surveyed elevations, facade dimensions, detailed roof geometry or evidence
that all buildings match the campus in October 2026. Neither is a source for
millimetre-accurate geometry. Academic G+3 storeys are listed in the [2019 UGC disclosure](https://www.bennett.edu.in/wp-content/uploads/2019/09/UGC_Mandatory_Disclosure_24.09.2019.pdf). Facade styles were checked against the [administrative block gallery](https://www.bennett.edu.in/Infrastructure/administrative-block-2/), [hostel gallery](https://www.bennett.edu.in/Infrastructure/air-conditioned-hostel-blocks/) and [2025 brochure aerial cover](https://www.bennett.edu.in/wp-content/uploads/2024/12/BU_Brochure-AY-2025.pdf). The documents are stored locally under ignored
`logs/bennett_references`, with contact sheets and SHA-256 source inventory generated
by `scripts/inspect_bennett_references.py`.

## Optional survey verification and replacement model

For measured accuracy beyond this reconstruction, use a campus BIM/CAD export with units and elevations, or a calibrated drone
photogrammetry survey with measured ground-control points and an orthophoto.
Independent measurements are needed to verify the estimated dimensions. Record capture dates,
coordinate origin, north direction, ground elevation and measurement accuracy.
An exactness claim needs independent measured control points and an agreed tolerance;
the importer deliberately does not turn file presence into a verification claim.

Keep source geometry, textures and survey data in ignored `external/bennett`.
Export to USD/USDA/USDC/USDZ with an authored default prim, `metersPerUnit` and
`upAxis`. Use relative texture paths or a self-contained USDZ. Export static geometry
and materials; remove scripts, moving objects and irrelevant interior detail.

## Preview supplied geometry at high resolution

```powershell
scripts\preview_world.bat --campus-usd external\bennett\campus.usdz --resolution 4k --view campus --frames 120 --output-dir logs\bennett_preview
```

The supplied model replaces the built-in reconstruction in this static preview. Its
geometry and materials are referenced without procedural facade substitutions.
Declared units are converted to metres and Y-up assets are rotated to Z-up; no
arbitrary visual resizing is applied. Missing dependencies, ambiguous units and
empty geometry are rejected. Cameras use the imported bounds. Captures must match
the selected resolution and pass a nonblank-image check.

Available resolutions: 720p (1280x720), 1080p (1920x1080, default), 1440p
(2560x1440), 4K (3840x2160). Receipts include source hash, physical bounds, image
hash and sampled total GPU memory. Source hash covers the root source file; package
external dependencies in USDZ for a single-file receipt.

The preview keeps the timeline stopped and performs zero physics steps. Importing
the real campus into the flight demo requires separately aligning the mission,
geofences and collision geometry with survey coordinates, then explicitly requested
simulator smoke and mission acceptance runs. This command does not perform those runs.
