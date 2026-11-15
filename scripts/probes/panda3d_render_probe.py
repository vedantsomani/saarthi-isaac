"""Foundation probe: Panda3D render + onboard camera cost on the same Bennett plan geometry.

Same workload as isaac_render_probe.py: 1920x1080 window, kinematic quad on the same
circle, 1280x720 onboard RGB copied to RAM every other frame, 240 warm-up + 1800
measured frames, vsync off. Writes logs/probes/panda3d_render_probe.json.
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

from panda3d.core import loadPrcFileData  # noqa: E402

loadPrcFileData("", "win-size 1920 1080\nsync-video false\nframebuffer-multisample 1\nmultisamples 4\n"
                    "window-title Saarthi Panda3D probe\nshow-frame-rate-meter false")

from direct.showbase.ShowBase import ShowBase  # noqa: E402
from panda3d.core import (AmbientLight, DirectionalLight, FrameBufferProperties, Geom, GeomNode,  # noqa: E402
                          GeomTriangles, GeomVertexData, GeomVertexFormat, GeomVertexWriter, GraphicsOutput,
                          NodePath, Texture, Vec4, PerspectiveLens, AntialiasAttrib)
from saarthi.sim.bennett_replica import extruded_polygon, load_plan, triangulate  # noqa: E402


def gpu_mib():
    try:
        out = subprocess.run(["nvidia-smi", "--query-gpu=memory.used", "--format=csv,noheader,nounits"],
                             capture_output=True, text=True, timeout=5, check=True).stdout
        return int(out.split()[0])
    except Exception:
        return None


def pct(values, q):
    s = sorted(values)
    return s[min(len(s) - 1, int(round(q * (len(s) - 1))))] if s else None


def mesh(name, points, counts, indices, normals, color):
    vdata = GeomVertexData(name, GeomVertexFormat.get_v3n3c4(), Geom.UHStatic)
    vw, nw, cw = GeomVertexWriter(vdata, "vertex"), GeomVertexWriter(vdata, "normal"), GeomVertexWriter(vdata, "color")
    for p, n in zip(points, normals):
        vw.addData3(*p); nw.addData3(*n); cw.addData4(*color)
    tris = GeomTriangles(Geom.UHStatic)
    cursor = 0
    for c in counts:
        face = indices[cursor:cursor + c]
        for k in range(1, c - 1):
            tris.addVertices(face[0], face[k], face[k + 1])
        cursor += c
    geom = Geom(vdata); geom.addPrimitive(tris)
    node = GeomNode(name); node.addGeom(geom)
    return NodePath(node)


def flat(name, polygon, z, color):
    pts = [(x, y, z) for x, y in polygon]
    idx = [i for t in triangulate(polygon) for i in t]
    return mesh(name, pts, [3] * (len(idx) // 3), idx, [(0, 0, 1)] * len(pts), color)


class Probe(ShowBase):
    def __init__(self):
        super().__init__()
        self.disableMouse()
        self.setBackgroundColor(0.55, 0.7, 0.9)
        self.render.setShaderAuto()
        self.render.setAntialias(AntialiasAttrib.MMultisample)
        plan = load_plan()
        world = self.render.attachNewNode("world")
        ground = mesh("ground", [(-700, -700, 0), (700, -700, 0), (700, 700, 0), (-700, 700, 0)], [4], [0, 1, 2, 3],
                      [(0, 0, 1)] * 4, (0.35, 0.48, 0.3, 1))
        ground.reparentTo(world)
        for b in plan["buildings"]:
            p, c, i, n, _ = extruded_polygon(b["polygon_m"], b["height_m"])
            mesh(b["id"], p, c, i, n, (0.82, 0.8, 0.76, 1)).reparentTo(world)
        for g in plan["grounds"]:
            try:
                flat(g["id"], g["polygon_m"], 0.03, (0.3, 0.55, 0.3, 1)).reparentTo(world)
            except ValueError:
                pass
        for r in plan["roads"]:
            for a, b in zip(r["points_m"], r["points_m"][1:]):
                dx, dy = b[0] - a[0], b[1] - a[1]
                length = math.hypot(dx, dy); w = r["width_m"] / 2
                nx, ny = -dy / length * w, dx / length * w
                quad = [(a[0] + nx, a[1] + ny), (a[0] - nx, a[1] - ny), (b[0] - nx, b[1] - ny), (b[0] + nx, b[1] + ny)]
                pts = [(x, y, 0.05) for x, y in quad]
                mesh(r["id"], pts, [4], [0, 1, 2, 3], [(0, 0, 1)] * 4, (0.22, 0.22, 0.24, 1)).reparentTo(world)
        world.flattenStrong()
        sun = DirectionalLight("sun"); sun.setColor(Vec4(1.0, 0.96, 0.88, 1))
        sun.setShadowCaster(True, 2048, 2048)
        sun.getLens().setFilmSize(260, 260); sun.getLens().setNearFar(1, 600)
        sun_np = self.render.attachNewNode(sun); sun_np.setHpr(-32, -55, 0); sun_np.setPos(0, 0, 300)
        self.render.setLight(sun_np)
        amb = AmbientLight("amb"); amb.setColor(Vec4(0.35, 0.38, 0.45, 1))
        self.render.setLight(self.render.attachNewNode(amb))
        self.quad = self.render.attachNewNode("quad")
        body = mesh("body", *self._box(0.35, 0.35, 0.12), (0.15, 0.15, 0.17, 1)); body.reparentTo(self.quad)
        for x, y in ((0.32, 0.32), (-0.32, 0.32), (-0.32, -0.32), (0.32, -0.32)):
            r = mesh("rotor", *self._box(0.38, 0.38, 0.01), (0.1, 0.1, 0.1, 1)); r.reparentTo(self.quad); r.setPos(x, y, 0.08)
        self.sun_np = sun_np
        # Onboard camera: offscreen 1280x720 with RAM copy.
        fbp = FrameBufferProperties(); fbp.setRgbColor(True); fbp.setDepthBits(24)
        self.cam_tex = Texture()
        self.cam_buf = self.win.makeTextureBuffer("onboard", 1280, 720, self.cam_tex, to_ram=True, fbp=fbp)
        self.cam_buf.setClearColor((0.55, 0.7, 0.9, 1))
        lens = PerspectiveLens(); lens.setFov(90, 58.7); lens.setNearFar(0.05, 800)
        self.onboard = self.makeCamera(self.cam_buf, lens=lens)
        self.onboard.reparentTo(self.quad); self.onboard.setPos(0.25, 0, -0.02); self.onboard.setHpr(-90, -10, 0)
        self.camLens.setFov(70); self.camLens.setNearFar(0.1, 2000)

    @staticmethod
    def _box(sx, sy, sz):
        pts, normals, counts, idx = [], [], [], []
        for axis in range(3):
            for sign in (-1, 1):
                n = [0, 0, 0]; n[axis] = sign
                u, v = [(1, 2), (0, 2), (0, 1)][axis]
                s = [sx / 2, sy / 2, sz / 2]
                corners = []
                for a, b in ((-1, -1), (1, -1), (1, 1), (-1, 1)):
                    p = [0, 0, 0]; p[axis] = sign * s[axis]; p[u] = a * s[u]; p[v] = b * s[v]; corners.append(tuple(p))
                if sign < 0: corners.reverse()
                o = len(pts); pts += corners; normals += [tuple(n)] * 4; counts.append(4); idx += [o, o + 1, o + 2, o + 3]
        return pts, counts, idx, normals

    def pose(self, t):
        x, y, z = 20 * math.cos(0.15 * t) - 10, 20 * math.sin(0.15 * t) - 60, 8 + math.sin(0.4 * t)
        yaw = 0.15 * t + math.pi / 2
        self.quad.setPos(x, y, z); self.quad.setH(math.degrees(yaw))
        self.camera.setPos(x - 6 * math.cos(yaw), y - 6 * math.sin(yaw), z + 2.5); self.camera.lookAt(self.quad)
        self.sun_np.setPos(x, y, z + 300)


def main():
    app = Probe()
    result = {"probe": "panda3d_render", "startup_s": round(time.perf_counter() - T0, 2), "gpu_mib_after_start": gpu_mib()}
    warm, frames = 240, 1800
    dts, cam_ok, cam_ms, peak = [], 0, [], 0
    t, last = 0.0, time.perf_counter()
    for i in range(warm + frames):
        app.pose(t); t += 1 / 60
        app.taskMgr.step()
        now = time.perf_counter()
        if i >= warm:
            dts.append((now - last) * 1000)
            if i % 2 == 0:
                s = time.perf_counter()
                img = app.cam_tex.getRamImageAs("RGB")
                cam_ms.append((time.perf_counter() - s) * 1000)
                if img and len(img) == 1280 * 720 * 3:
                    cam_ok += 1
            if i % 120 == 0:
                peak = max(peak, gpu_mib() or 0)
        last = time.perf_counter()
    import numpy as np
    arr = np.frombuffer(bytes(app.cam_tex.getRamImageAs("RGB")), np.uint8)
    wall = sum(dts) / 1000
    result.update({
        "viewport": [1920, 1080], "onboard_camera": [1280, 720], "renderer": "Panda3D OpenGL auto-shader, 4xMSAA, 2048 shadow map",
        "frames": frames, "warmup_frames": warm, "fps_mean": round(frames / wall, 1),
        "frame_ms_p50": round(pct(dts, .5), 2), "frame_ms_p95": round(pct(dts, .95), 2),
        "frame_ms_p99": round(pct(dts, .99), 2), "frame_ms_max": round(max(dts), 2),
        "stalls_over_50ms": sum(d > 50 for d in dts), "camera_reads": len(cam_ms), "camera_frames_valid": cam_ok,
        "camera_fps_effective": round(cam_ok / wall, 1), "camera_readback_ms_p95": round(pct(cam_ms, .95), 2),
        "camera_last_frame_std": round(float(arr.std()), 2),
        "gpu_mib_peak_sampled": peak, "total_wall_s": round(time.perf_counter() - T0, 1),
    })
    print("PANDA_PROBE " + json.dumps(result), flush=True)
    out = ROOT / "logs" / "probes"; out.mkdir(parents=True, exist_ok=True)
    (out / "panda3d_render_probe.json").write_text(json.dumps(result, indent=2), encoding="utf-8")
    app.destroy()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
