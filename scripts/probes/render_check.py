"""Render still checks of each world: chase view, FPV camera and downward nav camera -> logs/render_check/."""
from __future__ import annotations

from pathlib import Path
import sys
import time

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "src"))

from panda3d.core import loadPrcFileData  # noqa: E402

loadPrcFileData("", "window-type offscreen\nwin-size 1280 720\nframebuffer-multisample 1\nmultisamples 4\naudio-library-name null")

from direct.showbase.ShowBase import ShowBase  # noqa: E402
from PIL import Image  # noqa: E402

from saarthi.render.aircraft import AircraftView  # noqa: E402
from saarthi.render.camera import FPV_SPEC, NAV_SPEC, OnboardCamera  # noqa: E402
from saarthi.render.scene import WorldView  # noqa: E402
from saarthi.simcore import worlds  # noqa: E402
from saarthi.simcore.vehicle import AircraftParams  # noqa: E402


def main():
    out = ROOT / "logs" / "render_check"
    out.mkdir(parents=True, exist_ok=True)
    poses = {"test_range": ((0, -112, 3.0), 0), "bennett": ((-20, -40, 12.0), 35), "indoor": ((-4, -8, 2.0), 20)}
    for name, (pos, heading) in poses.items():
        base = ShowBase()
        base.render.setShaderAuto()
        t0 = time.perf_counter()
        view = WorldView(base.render, worlds.load(name), {"sun_elevation_deg": 40})
        craft = AircraftView(base.render, AircraftParams.load())
        craft.update(pos, (heading, 0, 0), [400, 400, 400, 400], 0.0)
        view.follow_sun(pos[0], pos[1])
        base.win.setClearColor(view.sky_color())
        cams = [OnboardCamera(base, craft.root, base.render, s) for s in (FPV_SPEC, NAV_SPEC)]
        for c in cams:
            c.set_background(view.sky_color())
        base.camLens.setFov(60)
        base.camLens.setNearFar(0.05, 2000)
        import math
        h = math.radians(heading)
        base.camera.setPos(pos[0] + 2.2 * math.sin(h) - 0.0, pos[1] - 2.2 * math.cos(h), pos[2] + 0.9)
        base.camera.setPos(pos[0] - 1.8 * math.sin(-h), pos[1] - 1.8 * math.cos(h), pos[2] + 0.8)
        base.camera.lookAt(*pos)
        for _ in range(3):
            base.graphicsEngine.renderFrame()
        build_s = time.perf_counter() - t0
        tex = base.win.getScreenshot()
        from panda3d.core import Filename; tex.write(Filename.fromOsSpecific(str(out / f"{name}_chase.png")))
        for c in cams:
            f = c.read(0.0)
            Image.fromarray(f.image).save(out / f"{name}_{c.spec.name}.png")
        print(f"RENDER_CHECK {name} build+3 frames {build_s:.2f}s", flush=True)
        base.destroy()


if __name__ == "__main__":
    main()

