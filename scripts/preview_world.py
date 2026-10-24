"""Render a static campus graphics preview in Isaac Sim. No mission or physics steps."""
from __future__ import annotations

import argparse
import hashlib
import json
from pathlib import Path
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output-dir", type=Path, default=ROOT / "logs/world_preview")
    parser.add_argument("--frames", type=int, default=120)
    parser.add_argument("--view", choices=("launch", "campus", "architecture", "hostels", "sports", "all"), default="campus")
    parser.add_argument("--window", action="store_true", help="show the bounded preview in a Kit window")
    parser.add_argument("--interactive", action="store_true", help="keep the static Kit viewer open until closed; requires --window")
    parser.add_argument("--campus-usd", type=Path, help="external surveyed/BIM campus USD; replaces approximate geometry")
    parser.add_argument("--scene", choices=("bennett", "legacy"), default="bennett",
                        help="public-reference Bennett reconstruction or older demo approximation")
    parser.add_argument("--resolution", choices=("720p", "1080p", "1440p", "4k"), default="1080p")
    args = parser.parse_args()
    if not 30 <= args.frames <= 360:
        parser.error("--frames must be in [30,360]")
    if args.interactive and not args.window:
        parser.error("--interactive requires --window")
    if args.view in {"hostels", "sports"} and args.scene == "legacy" and args.campus_usd is None:
        parser.error("Hostel and sports cameras require the Bennett reconstruction")
    output = args.output_dir.resolve()
    output.mkdir(parents=True, exist_ok=True)
    width, height = {"720p": (1280,720), "1080p": (1920,1080),
                     "1440p": (2560,1440), "4k": (3840,2160)}[args.resolution]
    # Validate missing files before paying the Kit startup cost.
    if args.campus_usd is not None:
        args.campus_usd = args.campus_usd.resolve(strict=True)
    from isaacsim import SimulationApp
    app = SimulationApp({"headless": not args.window, "width": width, "height": height,
                         "renderer": "RaytracedLighting", "anti_aliasing": 1,
                         "multi_gpu": False, "display_options": 0, "enable_crashreporter": False})
    try:
        import omni.timeline
        import omni.usd
        from omni.kit.viewport.utility import capture_viewport_to_file, get_active_viewport
        from pxr import Gf, UsdGeom, UsdLux, UsdPhysics
        from saarthi.geospatial import BennettEnvironment
        from saarthi.sim.realism import apply_realism, hide_viewport_guides

        omni.timeline.get_timeline_interface().stop()
        stage = omni.usd.get_context().get_stage()
        UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
        UsdGeom.SetStageMetersPerUnit(stage, 1.0)
        root = UsdGeom.Xform.Define(stage, "/World")
        stage.SetDefaultPrim(root.GetPrim())
        source_metadata = None
        if args.campus_usd is not None:
            from saarthi.sim.campus_source import reference_campus_source
            source_metadata = reference_campus_source(stage, args.campus_usd)
            graphics = {"style": "source_materials", "source": source_metadata}
            UsdLux.DomeLight.Define(stage, "/World/SourceSky").CreateIntensityAttr(900)
            sun = UsdLux.DistantLight.Define(stage, "/World/SourceSun")
            sun.CreateIntensityAttr(2500)
            sun.AddRotateXYZOp().Set(Gf.Vec3f(35,-24,-32))
        elif args.scene == "bennett":
            from saarthi.sim.bennett_replica import create_bennett_replica
            graphics = create_bennett_replica(stage)
        else:
            environment = BennettEnvironment(seed=29)
            for feature in environment.features():
                box = UsdGeom.Cube.Define(stage, "/World/PRAHARI/Campus/" + feature.feature_id)
                box.CreateSizeAttr(1.0)
                box.AddTranslateOp().Set(Gf.Vec3d(*feature.center_enu_m))
                box.AddRotateZOp().Set(feature.yaw_deg)
                box.AddScaleOp().Set(Gf.Vec3d(*feature.size_enu_m))
                if feature.collision:
                    UsdPhysics.CollisionAPI.Apply(box.GetPrim())
            ground = UsdGeom.Cube.Define(stage, "/World/PRAHARI/Ground")
            ground.CreateSizeAttr(1.0)
            ground.AddTranslateOp().Set(Gf.Vec3d(0,0,-0.10))
            ground.AddScaleOp().Set(Gf.Vec3d(520,360,0.20))
            UsdPhysics.CollisionAPI.Apply(ground.GetPrim())
            sky = UsdLux.DomeLight.Define(stage, "/World/PRAHARI/Sky")
            sky.CreateIntensityAttr(900)
            sun = UsdLux.DistantLight.Define(stage, "/World/PRAHARI/Sun")
            sun.AddRotateXYZOp().Set(Gf.Vec3f(35,-24,-32))
            # Match the real world's primary presentation deck and inspection pavilion.
            for name, size, center, yaw in (
                ("Campus/MainRoadDeck", (420,10.5,0.06), (15,-5,0.15), -18),
                ("Campus/LaunchPlaza", (25,25,0.08), (-10,-135,0.18), 0),
                ("Inspection/MaintenancePavilion", (6.8,4.8,3.4), (-26,-105,1.84), 18),
            ):
                cube = UsdGeom.Cube.Define(stage, "/World/PRAHARI/" + name)
                cube.CreateSizeAttr(1)
                cube.AddTranslateOp().Set(Gf.Vec3d(*center))
                cube.AddRotateZOp().Set(yaw)
                cube.AddScaleOp().Set(Gf.Vec3d(*size))
            graphics = apply_realism(stage, scene="campus", features=environment.features(),
                                     output_dir=ROOT / "logs/world_visuals")
        cameras = {
            "launch": ((17,-166,17), (-10,-113,2)),
            "campus": ((175,-250,150), (-30,32,5)),
            "architecture": ((-50,-58,9), (-40,25,13)),
        }
        if args.campus_usd is None and args.scene == "bennett":
            cameras = {
                "campus": ((-500,-740,520), (55,-140,8)),
                "launch": ((-210,-163,7), (-2,-10,5)),
                "architecture": ((-90,-105,9), (0,-65,7)),
                "hostels": ((170,-30,14), (100,-65,13)),
                "sports": ((385,-275,38), (306,-112,7)),
            }
        if source_metadata is not None:
            low, high = source_metadata["bounds_m"]
            center = tuple((a+b)/2 for a,b in zip(low,high))
            span = max(high[0]-low[0], high[1]-low[1], high[2]-low[2], 1.0)
            # Whole-campus views derived from actual extents, without relocating the asset.
            cameras = {
                "campus": ((center[0]+span*3, center[1]-span*3, high[2]+span*2), center),
                "launch": ((center[0], low[1]-span*4, high[2]+span*2), center),
                "architecture": ((high[0]+span*4, center[1], high[2]+span*2), center),
            }
            for name in ("hostels", "sports"):
                cameras[name] = cameras["architecture"]
        camera = UsdGeom.Camera.Define(stage, "/World/PresentationCamera")
        camera_transform = camera.AddTransformOp()
        camera.CreateFocalLengthAttr(30)
        camera.CreateClippingRangeAttr(Gf.Vec2f(0.05, max(1200, span*5) if source_metadata else 1200))
        viewport = get_active_viewport()
        if viewport is None:
            raise RuntimeError("Isaac did not create a viewport for graphics preview")
        viewport.camera_path = str(camera.GetPath())
        viewport.resolution = (width,height)
        hide_viewport_guides(viewport)
        peak_gpu = None
        def sample_gpu():
            nonlocal peak_gpu
            try:
                result = subprocess.run(["nvidia-smi", "--query-gpu=memory.used", "--format=csv,noheader,nounits"],
                                        capture_output=True, text=True, timeout=5, check=True)
                used = max(int(line.strip()) for line in result.stdout.splitlines())
                peak_gpu = max(peak_gpu or used, used)
            except (OSError, ValueError, subprocess.SubprocessError):
                pass
        from PIL import Image, ImageStat
        for view in (cameras if args.view == "all" else [args.view]):
            eye, target = cameras[view]
            camera_transform.Set(Gf.Matrix4d().SetLookAt(Gf.Vec3d(*eye), Gf.Vec3d(*target), Gf.Vec3d(0,0,1)).GetInverse())
            for index in range(args.frames):
                app.update()
                if index % 30 == 0:
                    sample_gpu()
            image_path = output / f"{view}.png"
            image_path.unlink(missing_ok=True)
            capture_viewport_to_file(viewport, file_path=str(image_path))
            for _ in range(180):
                app.update()
                if image_path.exists() and image_path.stat().st_size > 1000:
                    break
            if not image_path.exists():
                raise RuntimeError("Kit failed to write the renderer preview")
            with Image.open(image_path) as image:
                image.load()
                if image.size != (width,height):
                    raise RuntimeError(f"Capture resolution {image.size} differs from requested {(width,height)}")
                if max(ImageStat.Stat(image.convert("RGB")).stddev) < 2:
                    raise RuntimeError("Renderer preview is blank or uniform")
            sample_gpu()
            stage.Export(str(output / f"{view}.usda"))
            summary = {"schema_version": 1, "scope": "STATIC_GRAPHICS_PREVIEW_ONLY",
                       "physics_steps": 0, "mission_acceptance_claimed": False,
                       "renderer": "RaytracedLighting", "resolution": [width,height],
                       "exact_replica_verified": False,
                       "view": view, "gpu_memory_sampled_peak_mib": peak_gpu,
                       "image_sha256": hashlib.sha256(image_path.read_bytes()).hexdigest(), "graphics": graphics}
            (output / f"{view}_preview.json").write_text(json.dumps(summary, indent=2) + "\n", encoding="utf-8")
            print(f"WORLD_PREVIEW_PASS image={image_path} peak_gpu_mib={peak_gpu}", flush=True)
        if args.interactive:
            print("Static campus viewer is open. Close the Kit window to exit; no physics runs.", flush=True)
            while app.is_running():
                app.update()
        return 0
    finally:
        app.close()


if __name__ == "__main__":
    raise SystemExit(main())
