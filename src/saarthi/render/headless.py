"""One offscreen Panda3D context per process for headless camera rendering (tests, VO runs)."""
from __future__ import annotations

from panda3d.core import loadPrcFileData

from saarthi.simcore.frames import frd_ned_to_panda_hpr, ned_to_enu

_BASE = None


def base():
    global _BASE
    if _BASE is None:
        loadPrcFileData("", "window-type offscreen\nwin-size 64 64\naudio-library-name null\nsync-video false")
        from direct.showbase.ShowBase import ShowBase
        _BASE = ShowBase()
        _BASE.render.setShaderAuto()
    return _BASE


class HeadlessRenderer:
    def __init__(self, world, params, visual: dict | None = None, cameras=()) -> None:
        from .aircraft import AircraftView
        from .camera import OnboardCamera
        from .scene import WorldView
        b = base()
        self.base = b
        self.root = b.render.attachNewNode("headless_scene")
        self.view = WorldView(self.root, world, visual, shadow_size=1024)
        self.aircraft = AircraftView(self.root, params)
        self.cameras = {spec.name: OnboardCamera(b, self.aircraft.root, self.root, spec) for spec in cameras}
        for cam in self.cameras.values():
            cam.set_background(self.view.sky_color())
        b.win.setActive(False)

    def render(self, pos_ned, q, rotor_omega, dt: float) -> None:
        enu = ned_to_enu(pos_ned)
        self.aircraft.update(enu, frd_ned_to_panda_hpr(q), rotor_omega, dt)
        self.view.follow_sun(enu[0], enu[1])
        self.base.graphicsEngine.renderFrame()

    def destroy(self) -> None:
        for cam in self.cameras.values():
            self.base.graphicsEngine.removeWindow(cam.buffer)
        self.root.removeNode()
