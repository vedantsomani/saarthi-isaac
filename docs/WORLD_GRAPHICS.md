# Realistic world presentation

The default static preview now shows the [Bennett campus reconstruction](BENNETT_REPLICA.md).
Use `scripts\view_bennett.bat` to explore it in Isaac. The older presentation
layer described below is available with `--scene legacy`.

Both the Bennett professor-demo campus and the smaller Saarthi/C-blackbox arena
now use a shared USD presentation layer. The `realistic` style is the default;
`classic` keeps the original visual scene available for comparison.

## What changed

- Concrete, asphalt, grass, brick, paving and timber have deterministic tiled
  color, roughness and tangent-space normal maps, scaled in metres.
- Building facades have repeated dielectric glass windows, mullions, floor ledges,
  roof parapets and rooftop equipment. Large sets of details are batched into meshes.
- Broadleaf crowns replace the old cone-shaped campus trees. The crowns use
  smooth normals, fixed seeds, three foliage shades and modest polygon counts.
- Sidewalks, concrete curbs, lane paint, planters and foreground paving provide
  human-scale detail near the launch site and campus circulation spine.
- A generated daylight panorama lights the environment and reflections. A warm
  directional sun has a wider angular size for softer shadows.
- The small flight arena gets a concrete apron, expansion joints and perimeter trees.

The campus remains an OSM-boundary-derived approximation, not a surveyed digital
twin. The materials are procedural assets, not photographs of Bennett University.

## See the actual Isaac renderer

```powershell
scripts\preview_world.bat --scene legacy --view campus
scripts\preview_world.bat --scene legacy --view all
scripts\preview_world.bat --scene legacy --view architecture
scripts\preview_world.bat --scene legacy --view launch --window
scripts\preview_world.bat --scene legacy --view campus --resolution 4k
```

The preview uses the detected Isaac bundled Python directly; it does not require
Isaac Lab. It authors the same campus masses and shared realism layer in a static
USD scene, using a bounded renderer loop at selectable 720p through 4K resolution
(1080p by default). It does not create a drone,
dashboard or mission. The timeline stays stopped, and no physics steps or mission
acceptance are claimed.

Images, exported USD and per-view JSON receipts are written under
`logs/world_preview`. Receipts identify `STATIC_GRAPHICS_PREVIEW_ONLY`, renderer,
resolution, screenshot SHA-256 and sampled peak total GPU memory. Shader-cache
compilation may make the first preview slow.

The 2026-10-07 local static preview ran on the detected Isaac Sim
`6.1.0-rc.26` with the RTX 5070 Laptop GPU. All three renderer captures passed
the nonblank-image check and were visually inspected; sampled peak total GPU
memory was 1,529 MiB. The final pure verification passed 471 tests, including
twelve graphics tests. These measurements describe the static scene and offline
checks, not a newly accepted flight mission.

## Existing mission launchers

```powershell
scripts\run_prahari_demo.bat --graphics realistic
scripts\run_prahari_demo.bat --graphics classic
```

The Saarthi arena and real-Isaac blackbox runner use `graphics: realistic` in
`configs/simulation.yaml`. Set it to `classic` to use the original presentation.
Mission launchers still require the existing pinned Isaac Lab environment.

Simulator smoke and full-mission acceptance remain separate, explicitly requested
integration runs. A successful static renderer preview does not validate flight.

## Resource and physics boundaries

Six material sets use 512 × 512 maps, and the sky is 1024 × 512. The shared library
has nineteen generated PNGs. The base uncompressed RGB payload is about 15 MiB
before mipmaps, renderer conversion and driver allocations. Actual scene VRAM also
includes render targets, shader pipelines, acceleration structures and the drone;
use recorded GPU measurements rather than treating texture size as total usage.

Assets and metadata live under ignored `logs/world_visuals`; no downloaded Isaac
assets, generated textures, USD files or caches belong in Git. The layer makes no
network requests and uses no trained rendering models or multi-drone scenes.

Textured copies of selected cubes inherit the original local transforms. The
original collision prims retain their type, shape, transforms, physics material
and collision APIs, but are hidden from rendering. Decorations receive no rigid
body or collision APIs. The flight controller, FSM names, event routing, wind,
sensor stack and mission route are untouched.

## Offline verification

Install the `visuals` optional dependencies into the explicit pure-test environment
to enable offline OpenUSD tests. Isaac itself provides its own USD bindings; do not
install `usd-core` into the Isaac bundled interpreter.

```powershell
& '.\.venv-blackbox\Scripts\python.exe' -m pip install -e '.[blackbox,visuals]'
& '.\.venv-blackbox\Scripts\python.exe' -m pytest tests/test_world_visuals.py -q
```

The campus yaw helper now supplies XYZW quaternions, as required by the pinned
Isaac Lab shape spawner. The previous WXYZ helper could rotate scene props about
the wrong axis. This corrects the declared feature orientation when spawning the
world; controller quaternion conventions are unchanged. Existing flight evidence
does not validate this orientation correction.

The tests verify repeatable PNGs, decoded map channels, face winding, SI texture
scale, canopy size, USD shader binding, idempotent enrichment and preservation of
colliders/transforms. They run without launching Kit.

The Cube/Xform adaptation follows the project's pinned
[Isaac Lab shape spawner](https://github.com/isaac-sim/IsaacLab/blob/v3.0.0-beta2.patch1/source/isaaclab/isaaclab/sim/spawners/shapes/shapes.py).
