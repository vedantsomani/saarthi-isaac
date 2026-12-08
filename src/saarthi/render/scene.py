"""Panda3D scene for a simcore World. Read-only consumer of simulation state.

World ENU maps directly to Panda coordinates (x east, y north, z up). Every obstacle in the
World is drawn; geometry is batched per material and flattened to keep draw calls low.
Tree crowns are drawn as ellipsoids inscribed in their collision cylinders, so the
collision proxy is slightly conservative near crown top/bottom (documented).
Lighting/fog/exposure presets are visual-only.
"""
from __future__ import annotations

import math

from panda3d.core import (AmbientLight, DirectionalLight, Fog, NodePath, PointLight, TransparencyAttrib, Vec3, Vec4)

from saarthi.simcore.world import Cylinder, Prism, World

from .geometry import MeshBuilder, cylinder, ellipsoid, prism
from .textures import texture


class WorldView:
    def __init__(self, parent: NodePath, world: World, visual: dict | None = None, *, shadows: bool = True,
                 shadow_size: int = 2048) -> None:
        self.world = world
        self.visual = dict(visual or {})
        self.root = parent.attachNewNode(f"world_{world.name}")
        self.indoor = world.name == "indoor" or self.visual.get("indoor", False)
        self._build_ground()
        self._build_obstacles()
        self.root.flattenStrong()
        self._build_lights(shadows and not self.indoor, shadow_size)

    # ------------------------------------------------------------------ geometry
    def _textured(self, mb: MeshBuilder, kind: str) -> NodePath:
        np_ = mb.node()
        np_.setTexture(texture(kind), 1)
        np_.reparentTo(self.root)
        return np_

    def _build_ground(self) -> None:
        # The physics ground plane is unbounded, so the rendered ground must not end where an aircraft can
        # fly: a finite 640 m quad let the nav camera see the void at the edge and VO diverged (soak,
        # 2026-11-16). 3 km half-size; UVs stay small enough for float32 precision at 6 m tiles.
        e = max(3000.0, self.world.extent_m * 1.6)
        kind = {"campus": "grass", "floor": "floor"}.get(self.world.ground_material, self.world.ground_material)
        tile = 6.0 if kind != "floor" else 3.0
        mb = MeshBuilder("ground")
        mb.quad((-e, -e, 0), (e, -e, 0), (e, e, 0), (-e, e, 0), (0, 0, 1),
                [(-e / tile, -e / tile), (e / tile, -e / tile), (e / tile, e / tile), (-e / tile, e / tile)])
        self._textured(mb, kind)
        if self.world.terrain is not None:
            terrain = MeshBuilder("terrain")
            field = self.world.terrain
            normals = field.vertex_normals()
            for j in range(len(field.heights)-1):
                for i in range(len(field.heights[0])-1):
                    a,b,c,d = normals[j][i],normals[j][i+1],normals[j+1][i+1],normals[j+1][i]
                    for tri,ns in zip(field.cell_triangles(i,j),((a,b,c),(a,c,d))):
                        if max(p[2] for p in tri)>0:
                            indices = [terrain.vertex(p,n,(p[0]/tile,p[1]/tile)) for p,n in zip(tri,ns)]
                            terrain.tris.addVertices(*indices)
            self._textured(terrain, self.world.terrain.material)
        if self.world.name == "foothills":
            from saarthi.ue.export import _flat_surfaces
            from saarthi.sim.bennett_replica import triangulate
            for i,s in enumerate(_flat_surfaces(self.world)):
                surface = MeshBuilder(f"village_surface_{i}")
                points = [(p[1]/100,p[0]/100) for p in s["points"]]
                z = s["z_cm"]/100
                if s["type"] == "polyline":
                    for (ax,ay),(bx,by) in zip(points,points[1:]):
                        length = math.hypot(bx-ax,by-ay)
                        nx,ny = -(by-ay)/length*s["width_cm"]/200,(bx-ax)/length*s["width_cm"]/200
                        surface.quad((ax-nx,ay-ny,z),(bx-nx,by-ny,z),(bx+nx,by+ny,z),(ax+nx,ay+ny,z),
                                     (0,0,1),[(0,0),(length/6,0),(length/6,s["width_cm"]/600),(0,s["width_cm"]/600)])
                else:
                    for indices in triangulate(points):
                        tri = [(points[k][0],points[k][1],z) for k in indices]
                        surface.triangle(*tri,(0,0,1),[(p[0]/6,p[1]/6) for p in tri])
                self._textured(surface,s["kind"])
        if self.world.name == "bennett":
            self._bennett_surfaces()
        if self.world.name in ("test_range", "indoor"):
            pad = MeshBuilder("pad")
            pad.quad((-2.5, -2.5, 0.01), (2.5, -2.5, 0.01), (2.5, 2.5, 0.01), (-2.5, 2.5, 0.01), (0, 0, 1),
                     [(0, 0), (1, 0), (1, 1), (0, 1)])
            p = self._textured(pad, "pad")
            if self.world.name == "test_range":
                p.setPos(0, -120, 0)   # matches the baseline scenario start (NED -120, 0)
            # Runway/taxi strip with markings for the range
        if self.world.name == "test_range":
            strip = MeshBuilder("strip")
            strip.quad((-6, -180, 0.02), (6, -180, 0.02), (6, 120, 0.02), (-6, 120, 0.02), (0, 0, 1),
                       [(0, -30), (2, -30), (2, 20), (0, 20)])
            self._textured(strip, "asphalt")

    def _bennett_surfaces(self) -> None:
        from saarthi.sim.bennett_replica import load_plan
        plan = load_plan()
        roads = MeshBuilder("roads")
        for road in plan["roads"]:
            pts, w = road["points_m"], road["width_m"] / 2
            for (ax, ay), (bx, by) in zip(pts, pts[1:]):
                L = math.hypot(bx - ax, by - ay)
                nx, ny = -(by - ay) / L * w, (bx - ax) / L * w
                roads.quad((ax - nx, ay - ny, 0.03), (bx - nx, by - ny, 0.03), (bx + nx, by + ny, 0.03), (ax + nx, ay + ny, 0.03),
                           (0, 0, 1), [(0, 0), (L / 6, 0), (L / 6, 2 * w / 6), (0, 2 * w / 6)])
        self._textured(roads, "asphalt")
        grounds = MeshBuilder("grounds")
        from saarthi.sim.bennett_replica import triangulate
        for g in plan["grounds"]:
            poly = g["polygon_m"]
            try:
                tris = triangulate(poly)
            except ValueError:
                continue
            for t in tris:
                pts = [poly[i] for i in t]
                grounds.triangle(*[(x, y, 0.02) for x, y in pts], (0, 0, 1), [(x / 8, y / 8) for x, y in pts],
                                 (0.85, 1.0, 0.85, 1) if g["kind"] != "parking" else (0.6, 0.6, 0.62, 1))
        self._textured(grounds, "grass")

    def _build_obstacles(self) -> None:
        builders: dict[str, MeshBuilder] = {}
        for ob in self.world.obstacles:
            kind = ob.material
            mb = builders.setdefault(kind, MeshBuilder(kind))
            if isinstance(ob, Prism):
                prism(mb, list(ob.polygon), ob.base, ob.top, tile=8.0 if ob.top > 6 else 2.5, roof=True, floor=ob.base > 0)
            elif isinstance(ob, Cylinder):
                if kind == "foliage":
                    h = (ob.top - ob.base) / 2
                    ellipsoid(mb, (ob.center[0], ob.center[1], ob.base + h), (ob.radius, ob.radius, h))
                else:
                    cylinder(mb, ob.center[0], ob.center[1], ob.radius, ob.base, ob.top, segments=12 if ob.radius < 0.5 else 20)
        for kind, mb in builders.items():
            np_ = self._textured(mb, kind)
            if kind == "foliage":
                np_.setTwoSided(True)

    # ------------------------------------------------------------------ lights
    def _build_lights(self, shadows: bool, shadow_size: int) -> None:
        elev = math.radians(self.visual.get("sun_elevation_deg", 50))
        exposure = float(self.visual.get("exposure", 1.0))
        warm = 1.0 if elev > math.radians(15) else 0.75
        sun = DirectionalLight("sun")
        sun.setColor(Vec4(1.05 * exposure, 0.98 * exposure * warm, 0.88 * exposure * warm ** 2, 1))
        if shadows:
            sun.setShadowCaster(True, shadow_size, shadow_size)
            sun.getLens().setFilmSize(120, 120)
            sun.getLens().setNearFar(10, 800)
        self.sun = self.root.getParent().attachNewNode(sun)
        self.sun.setHpr(-35, -math.degrees(elev), 0)
        self.root.getParent().setLight(self.sun)
        amb = AmbientLight("ambient")
        a = 0.42 * exposure if not self.indoor else 0.55
        amb.setColor(Vec4(a * 0.92, a * 0.96, a * 1.08, 1))
        self.ambient = self.root.getParent().attachNewNode(amb)
        self.root.getParent().setLight(self.ambient)
        if self.indoor:
            self.sun.node().setColor(Vec4(0.35, 0.35, 0.33, 1))
            for i, (x, y) in enumerate(((-12, -6), (0, -6), (12, -6), (-12, 6), (0, 6), (12, 6))):
                pl = PointLight(f"lamp{i}")
                pl.setColor(Vec4(0.9, 0.88, 0.8, 1))
                pl.setAttenuation(Vec3(1, 0.02, 0.004))
                lnp = self.root.getParent().attachNewNode(pl)
                lnp.setPos(x, y, 6.5)
                self.root.getParent().setLight(lnp)
        density = float(self.visual.get("fog_density", 0.0))
        self.fog = None
        if density > 0:
            fog = Fog("fog")
            fog.setColor(0.72, 0.74, 0.76)
            fog.setExpDensity(density)
            self.root.getParent().setFog(fog)
            self.fog = fog

    def sky_color(self) -> tuple:
        if self.indoor:
            return (0.1, 0.1, 0.11, 1)
        if self.fog is not None:
            return (0.72, 0.74, 0.76, 1)
        e = float(self.visual.get("exposure", 1.0))
        return (0.50 * e + 0.05, 0.66 * e + 0.05, 0.86 * e + 0.05, 1)

    def follow_sun(self, x: float, y: float) -> None:
        """Keep the shadow frustum centred on the area of interest (light placed up-sun)."""
        forward = self.sun.getQuat().getForward()
        self.sun.setPos(Vec3(x, y, 0) - forward * 400.0)
