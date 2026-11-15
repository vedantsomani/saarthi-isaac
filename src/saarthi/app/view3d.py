"""Panda3D view embedded in a Qt widget. Reads simulation state; never writes it.

Rendering interpolates nothing it does not know: it draws the latest completed plant state
(at most one plant step old) with the sim time of that state recorded as `last_render_t`,
which the companion uses as the nav-camera capture time.
"""
from __future__ import annotations

import math

from panda3d.core import (AntialiasAttrib, Filename, PerspectiveLens, WindowProperties, loadPrcFileData)

from saarthi.simcore.frames import frd_ned_to_panda_hpr, ned_to_enu, q_rotate

QUALITY = {
    # Graphics-only presets: never change physics, sensors, controller or camera research settings.
    "Performance": {"msaa": 0, "shadow": 1024, "shadows": True},
    "Balanced": {"msaa": 4, "shadow": 2048, "shadows": True},
    "Visual Quality": {"msaa": 8, "shadow": 4096, "shadows": True},
}
VIEWS = ("Chase", "Orbit", "FPV camera", "Ground observer", "Top down")


class View3D:
    def __init__(self, parent_handle: int, size: tuple[int, int], quality: str = "Balanced") -> None:
        q = QUALITY[quality]
        loadPrcFileData("", f"window-type none\naudio-library-name null\nsync-video false\n"
                            f"framebuffer-multisample {1 if q['msaa'] else 0}\nmultisamples {q['msaa']}\n"
                            "textures-power-2 none\nshow-frame-rate-meter false")
        from direct.showbase.ShowBase import ShowBase
        self.base = ShowBase()
        wp = WindowProperties()
        wp.setOrigin(0, 0)
        wp.setSize(*size)
        wp.setParentWindow(parent_handle)
        self.base.openDefaultWindow(props=wp)
        self.base.disableMouse()
        self.base.render.setShaderAuto()
        if q["msaa"]:
            self.base.render.setAntialias(AntialiasAttrib.MMultisample)
        self.quality = quality
        self.world_view = None
        self.aircraft = None
        self.cameras = {}
        self.view_mode = "Chase"
        self.orbit_angle = 0.0
        self.last_render_t = 0.0
        self.render_id = 0
        self.frame_count = 0
        self.observer = None
        lens = self.base.camLens
        lens.setFov(65)
        lens.setNearFar(0.05, 3000)

    def renderer_driver_string(self) -> str:
        gsg = self.base.win.getGsg()
        return f"{gsg.getDriverVendor()} | {gsg.getDriverRenderer()} | {gsg.getDriverVersion()}"

    def resize(self, w: int, h: int) -> None:
        if self.base.win is not None:
            wp = WindowProperties()
            wp.setOrigin(0, 0)
            wp.setSize(max(1, w), max(1, h))
            self.base.win.requestProperties(wp)

    def load(self, world, params, visual: dict) -> None:
        from saarthi.render.aircraft import AircraftView
        from saarthi.render.camera import FPV_SPEC, NAV_SPEC, OnboardCamera
        from saarthi.render.scene import WorldView
        if self.world_view is not None:
            self.base.render.getChildren().detach()
            self.base.render.clearLight()
            self.base.render.clearFog()
            for cam in self.cameras.values():
                self.base.graphicsEngine.removeWindow(cam.buffer)
            self.cameras = {}
        q = QUALITY[self.quality]
        self.world_view = WorldView(self.base.render, world, visual, shadows=q["shadows"], shadow_size=q["shadow"])
        self.aircraft = AircraftView(self.base.render, params)
        self.base.win.setClearColor(self.world_view.sky_color())
        for spec in (FPV_SPEC, NAV_SPEC):
            cam = OnboardCamera(self.base, self.aircraft.root, self.base.render, spec)
            cam.set_background(self.world_view.sky_color())
            self.cameras[spec.name] = cam
        self.base.camera.reparentTo(self.base.render)
        self.observer = None

    # The companion calls render(); in the interactive app frames are produced by draw().
    def render(self, pos_ned, q, rotor_omega, dt) -> None:
        return None

    def draw(self, sim, dt_wall: float, *, want_fpv: bool = False, want_nav: bool = True) -> None:
        """Render one frame. Camera buffers (synchronous GPU->RAM copies) render only when they
        will be read; `render_id`/`last_render_t` describe the latest NAV image for the companion."""
        v = sim.vehicle
        pos = ned_to_enu(v.s.pos)
        self.aircraft.update(pos, frd_ned_to_panda_hpr(v.s.q), v.rotor_omega, dt_wall)
        self.world_view.follow_sun(pos[0], pos[1])
        self._place_camera(v, pos, dt_wall)
        self.frame_count += 1
        nav_now = want_nav and (sim.t - self.last_render_t >= 1.0 / 30.0 - 1e-6 or self.render_id == 0)
        self.cameras["nav"].set_active(nav_now)
        # A buffer switched on for a single frame does not deliver its RAM copy that frame, so the
        # FPV buffer stays active while it is viewed (copy every frame); display is throttled to 30 Hz.
        self.cameras["fpv"].set_active(want_fpv)
        self.base.taskMgr.step()
        if nav_now:
            self.last_render_t = sim.t
            self.render_id += 1

    def _place_camera(self, v, pos, dt: float) -> None:
        cam = self.base.camera
        mode = self.view_mode
        yaw = math.atan2(*reversed(q_rotate(v.s.q, (1.0, 0.0, 0.0))[:2]))   # NED heading
        fwd = (math.sin(yaw), math.cos(yaw))                              # ENU x, y
        if mode == "Chase":
            cam.reparentTo(self.base.render)
            cam.setPos(pos[0] - 4.5 * fwd[0], pos[1] - 4.5 * fwd[1], pos[2] + 1.6)
            cam.lookAt(pos[0] + 2 * fwd[0], pos[1] + 2 * fwd[1], pos[2])
        elif mode == "Orbit":
            self.orbit_angle += 0.3 * dt
            cam.reparentTo(self.base.render)
            cam.setPos(pos[0] + 6 * math.cos(self.orbit_angle), pos[1] + 6 * math.sin(self.orbit_angle), pos[2] + 2.5)
            cam.lookAt(*pos)
        elif mode == "FPV camera":
            fpv = self.cameras["fpv"].np
            cam.reparentTo(fpv)
            cam.setPosHpr(0, 0, 0, 0, 0, 0)
        elif mode == "Ground observer":
            if self.observer is None:
                self.observer = (pos[0] + 12.0, pos[1] - 12.0, 1.7)
            cam.reparentTo(self.base.render)
            cam.setPos(*self.observer)
            cam.lookAt(*pos)
        else:  # Top down
            cam.reparentTo(self.base.render)
            cam.setPos(pos[0], pos[1] - 0.01, pos[2] + 40)
            cam.lookAt(*pos)

    def screenshot(self, path) -> None:
        self.base.win.saveScreenshot(Filename.fromOsSpecific(str(path)))
