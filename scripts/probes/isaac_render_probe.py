"""Foundation probe: Isaac Sim interactive render + onboard camera cost on this laptop.

Measures one workload only: a windowed 1920x1080 viewport on the existing Bennett
replica, a kinematically posed quad (no PhysX vehicle), and a 1280x720 onboard RGB
render product read back every other frame. Writes logs/probes/isaac_render_probe.json.
This is a selection probe, not an acceptance benchmark.
"""
from __future__ import annotations

import json
import math
from pathlib import Path
import subprocess
import sys
import time

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "src"))
T0 = time.perf_counter()


def gpu_mib() -> int | None:
    try:
        out = subprocess.run(["nvidia-smi", "--query-gpu=memory.used", "--format=csv,noheader,nounits"],
                             capture_output=True, text=True, timeout=5, check=True).stdout
        return int(out.split()[0])
    except Exception:
        return None


def pct(values, q):
    s = sorted(values)
    return s[min(len(s) - 1, int(round(q * (len(s) - 1))))] if s else None


def main() -> int:
    from isaacsim import SimulationApp
    app = SimulationApp({"headless": False, "width": 1920, "height": 1080, "renderer": "RaytracedLighting",
                         "anti_aliasing": 1, "multi_gpu": False, "enable_crashreporter": False})
    startup_s = time.perf_counter() - T0
    result: dict = {"probe": "isaac_render", "startup_s": round(startup_s, 2), "gpu_mib_after_start": gpu_mib()}
    try:
        import omni.usd
        import omni.replicator.core as rep
        from omni.kit.viewport.utility import get_active_viewport
        from pxr import Gf, UsdGeom
        from saarthi.sim.bennett_replica import create_bennett_replica

        stage = omni.usd.get_context().get_stage()
        UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
        UsdGeom.SetStageMetersPerUnit(stage, 1.0)
        stage.SetDefaultPrim(UsdGeom.Xform.Define(stage, "/World").GetPrim())
        create_bennett_replica(stage)
        quad = UsdGeom.Xform.Define(stage, "/World/Quad")
        body = UsdGeom.Cube.Define(stage, "/World/Quad/Body")
        body.CreateSizeAttr(1.0)
        body.AddScaleOp().Set(Gf.Vec3d(0.35, 0.35, 0.12))
        for i, (x, y) in enumerate(((0.32, 0.32), (-0.32, 0.32), (-0.32, -0.32), (0.32, -0.32))):
            rotor = UsdGeom.Cylinder.Define(stage, f"/World/Quad/Rotor{i}")
            rotor.CreateRadiusAttr(0.19)
            rotor.CreateHeightAttr(0.01)
            rotor.AddTranslateOp().Set(Gf.Vec3d(x, y, 0.08))
        quad_xf = quad.AddTransformOp()
        cam = UsdGeom.Camera.Define(stage, "/World/Quad/OnboardCam")
        cam.CreateFocalLengthAttr(18.0)
        cam.CreateHorizontalApertureAttr(20.955)
        cam.CreateClippingRangeAttr(Gf.Vec2f(0.05, 800))
        # USD camera looks down -Z with +Y up; rotate to look along body +X (FLU), slightly down.
        cam.AddTranslateOp().Set(Gf.Vec3d(0.25, 0, -0.02))
        cam.AddRotateXYZOp().Set(Gf.Vec3f(80, 0, -90))
        chase = UsdGeom.Camera.Define(stage, "/World/Chase")
        chase.CreateFocalLengthAttr(24)
        chase_xf = chase.AddTransformOp()
        viewport = get_active_viewport()
        viewport.camera_path = "/World/Chase"
        viewport.resolution = (1920, 1080)

        rp = rep.create.render_product("/World/Quad/OnboardCam", (1280, 720))
        rgb = rep.AnnotatorRegistry.get_annotator("rgb")
        rgb.attach([rp])

        def pose(t):
            x, y, z = 20 * math.cos(0.15 * t) - 10, 20 * math.sin(0.15 * t) - 60, 8 + math.sin(0.4 * t)
            yaw = 0.15 * t + math.pi / 2
            m = Gf.Matrix4d().SetRotate(Gf.Rotation(Gf.Vec3d(0, 0, 1), math.degrees(yaw)))
            m.SetTranslateOnly(Gf.Vec3d(x, y, z))
            quad_xf.Set(m)
            eye = Gf.Vec3d(x - 6 * math.cos(yaw), y - 6 * math.sin(yaw), z + 2.5)
            chase_xf.Set(Gf.Matrix4d().SetLookAt(eye, Gf.Vec3d(x, y, z), Gf.Vec3d(0, 0, 1)).GetInverse())

        warm, frames = 240, 1800
        dts, cam_ms, cam_ok, peak = [], [], 0, 0
        sim_t, last = 0.0, time.perf_counter()
        for i in range(warm + frames):
            pose(sim_t)
            sim_t += 1 / 60
            app.update()
            now = time.perf_counter()
            if i >= warm:
                dts.append((now - last) * 1000)
                if i % 2 == 0:
                    t = time.perf_counter()
                    data = rgb.get_data()
                    cam_ms.append((time.perf_counter() - t) * 1000)
                    if data is not None and getattr(data, "shape", (0,))[0] == 720:
                        cam_ok += 1
                if i % 120 == 0:
                    peak = max(peak, gpu_mib() or 0)
            last = time.perf_counter()
        wall = sum(dts) / 1000
        result.update({
            "viewport": [1920, 1080], "onboard_camera": [1280, 720], "renderer": "RaytracedLighting",
            "frames": frames, "warmup_frames": warm, "fps_mean": round(frames / wall, 1),
            "frame_ms_p50": round(pct(dts, .5), 2), "frame_ms_p95": round(pct(dts, .95), 2),
            "frame_ms_p99": round(pct(dts, .99), 2), "frame_ms_max": round(max(dts), 2),
            "stalls_over_50ms": sum(d > 50 for d in dts),
            "camera_reads": len(cam_ms), "camera_frames_valid": cam_ok,
            "camera_fps_effective": round(cam_ok / wall, 1),
            "camera_readback_ms_p95": round(pct(cam_ms, .95), 2),
            "gpu_mib_peak_sampled": peak, "total_wall_s": round(time.perf_counter() - T0, 1),
        })
        print("ISAAC_PROBE " + json.dumps(result), flush=True)
    except Exception as error:  # record the failure as evidence
        result["error"] = repr(error)
        print("ISAAC_PROBE_FAIL " + repr(error), flush=True)
    finally:
        out = ROOT / "logs" / "probes"
        out.mkdir(parents=True, exist_ok=True)
        (out / "isaac_render_probe.json").write_text(json.dumps(result, indent=2), encoding="utf-8")
        app.close()
    return 0 if "error" not in result else 2


if __name__ == "__main__":
    raise SystemExit(main())
