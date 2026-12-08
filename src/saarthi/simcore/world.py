"""World geometry shared by physics, sensors and rendering.

One obstacle list per world: the renderer draws exactly these solids, the plant collides
with them and range sensors ray-cast against them, so visual, collision and sensor-visible
geometry cannot drift apart. Obstacles are vertical prisms (polygon footprint, base and
top heights) and vertical cylinders, with an optional shared triangle heightfield.
Coordinates: local ENU footprints (x east, y north),
heights up, metres. The plant asks in NED and this module converts.

Tunnelling bound: penalty contact is evaluated every plant step; at 1 kHz and 25 m/s the
vehicle moves 2.5 cm per step, far below the 0.45 m collision sphere and the thinnest
obstacle (0.2 m walls), so no swept test is needed inside the supported speed range.
"""
from __future__ import annotations

from dataclasses import dataclass, field
import math


@dataclass
class Prism:
    name: str
    polygon: list[tuple[float, float]]  # ENU x/y, counter-clockwise
    base: float
    top: float
    material: str = "concrete"
    bbox: tuple[float, float, float, float] = field(init=False)

    def __post_init__(self):
        xs = [p[0] for p in self.polygon]
        ys = [p[1] for p in self.polygon]
        self.bbox = (min(xs), min(ys), max(xs), max(ys))


@dataclass
class Cylinder:
    name: str
    center: tuple[float, float]
    radius: float
    base: float
    top: float
    material: str = "trunk"
    bbox: tuple[float, float, float, float] = field(init=False)

    def __post_init__(self):
        cx, cy = self.center
        self.bbox = (cx - self.radius, cy - self.radius, cx + self.radius, cy + self.radius)


def _inside(x, y, poly) -> bool:
    inside = False
    for (ax, ay), (bx, by) in zip(poly, poly[1:] + poly[:1]):
        if (ay > y) != (by > y) and x < (bx - ax) * (y - ay) / (by - ay) + ax:
            inside = not inside
    return inside


def _edge_closest(x, y, poly):
    """(distance, nx, ny) to the nearest polygon edge; normal points from edge to point."""
    best = (1e18, 0.0, 0.0)
    for (ax, ay), (bx, by) in zip(poly, poly[1:] + poly[:1]):
        dx, dy = bx - ax, by - ay
        L2 = dx * dx + dy * dy
        t = 0.0 if L2 == 0 else max(0.0, min(1.0, ((x - ax) * dx + (y - ay) * dy) / L2))
        cx, cy = ax + t * dx, ay + t * dy
        d = math.hypot(x - cx, y - cy)
        if d < best[0]:
            best = (d, (x - cx) / d if d > 1e-9 else 0.0, (y - cy) / d if d > 1e-9 else 0.0)
    return best


class World:
    MARGIN = 3.0   # grid cells include obstacles within this distance; must exceed any query radius (<= 2 m)

    def __init__(self, name: str, obstacles: list, *, extent_m: float = 400.0, label: str = "", ground_material="grass",
                 cell: float = 8.0, terrain=None) -> None:
        self.name = name
        self.label = label
        self.obstacles = obstacles
        self.extent_m = extent_m
        self.ground_material = ground_material
        self.cell = cell
        self.terrain = terrain
        self.grid: dict[tuple[int, int], list] = {}
        for ob in obstacles:
            x0, y0, x1, y1 = ob.bbox
            for i in range(math.floor((x0 - self.MARGIN) / cell), math.floor((x1 + self.MARGIN) / cell) + 1):
                for j in range(math.floor((y0 - self.MARGIN) / cell), math.floor((y1 + self.MARGIN) / cell) + 1):
                    self.grid.setdefault((i, j), []).append(ob)

    def _near(self, x, y):
        return self.grid.get((math.floor(x / self.cell), math.floor(y / self.cell)), ())

    # ------------------------------------------------------------------ queries
    def surface_height(self, x: float, y: float, z: float | None = None) -> float:
        """Height (up) of the walkable surface under ENU (x, y). Roofs count only for points
        at most 0.5 m below the roof, so a wall contact is not mistaken for a roof landing."""
        h = self.terrain.height(x, y) if self.terrain is not None else 0.0
        for ob in self._near(x, y):
            if isinstance(ob, Prism):
                inside = _inside(x, y, ob.polygon)
            else:
                inside = math.hypot(x - ob.center[0], y - ob.center[1]) <= ob.radius
            if inside and ob.top > h and (z is None or z >= ob.top - 0.5):
                h = ob.top
        return h

    def ground_down(self, north: float, east: float, down: float | None = None) -> float:
        return -self.surface_height(east, north, None if down is None else -down)

    def sphere_contact(self, pos_ned, radius: float):
        """Deepest penetration of a sphere into any obstacle: (depth, normal_ned) or None."""
        x, y, z = pos_ned[1], pos_ned[0], -pos_ned[2]
        best = self.terrain.sphere_contact(x, y, z, radius) if self.terrain is not None else None
        for ob in self._near(x, y):
            x0, y0, x1, y1 = ob.bbox
            if x < x0 - radius or x > x1 + radius or y < y0 - radius or y > y1 + radius:
                continue
            if z < ob.base - radius or z > ob.top + radius:
                continue
            if isinstance(ob, Prism):
                inside = _inside(x, y, ob.polygon)
                d_edge, nx, ny = _edge_closest(x, y, ob.polygon)
            else:
                cx, cy = ob.center
                dist = math.hypot(x - cx, y - cy)
                inside = dist <= ob.radius
                d_edge = abs(dist - ob.radius)
                nx, ny = ((x - cx) / dist, (y - cy) / dist) if dist > 1e-9 else (1.0, 0.0)
            dz = 0.0 if ob.base <= z <= ob.top else (z - ob.top if z > ob.top else z - ob.base)
            if inside and dz == 0.0:  # centre inside the solid: push out along the cheapest axis
                options = [(d_edge + radius, (nx, ny, 0.0)), (ob.top - z + radius, (0.0, 0.0, 1.0))]
                if ob.base > 0.0:
                    options.append((z - ob.base + radius, (0.0, 0.0, -1.0)))
                depth, n = min(options)
                if n[2] == 0.0:  # inside the footprint: edge normal points inward; flip outward
                    n = (-n[0], -n[1], 0.0)
            else:
                dh = 0.0 if inside else d_edge
                dist = math.hypot(dh, dz)
                if dist >= radius:
                    continue
                depth = radius - dist
                if dist < 1e-9:
                    n = (0.0, 0.0, 1.0)
                else:
                    n = ((nx * dh) / dist if not inside else 0.0, (ny * dh) / dist if not inside else 0.0, dz / dist)
            if best is None or depth > best[0]:
                best = (depth, n)
        if best is None:
            return None
        depth, (ex, ey, ez) = best
        return depth, (ey, ex, -ez)  # ENU normal -> NED

    def raycast_down(self, north: float, east: float, down: float, max_range: float) -> float | None:
        """Distance from a point straight down to the first surface, or None beyond max_range."""
        surface = self.ground_down(north, east, down)
        d = surface - down
        return d if 0.0 <= d <= max_range else None

    def raycast(self, origin_ned, direction_ned, max_range: float, step: float = 0.1) -> float | None:
        """Ray march (coarse, 0.1 m) for forward rangefinders. Exact against flat ground."""
        n, e, d = origin_ned
        dn, de, dd = direction_ned
        if dd > 1e-6:
            ground_hit = -d / dd
        else:
            ground_hit = None
        t = 0.0
        while t <= max_range:
            pn, pe, pd = n + dn * t, e + de * t, d + dd * t
            if pd >= 0.0:
                return ground_hit if ground_hit is not None and ground_hit <= max_range else t
            x, y, z = pe, pn, -pd
            if self.terrain is not None and z <= self.terrain.height(x, y):
                return t
            for ob in self._near(x, y):
                if ob.base <= z <= ob.top:
                    if isinstance(ob, Prism):
                        if _inside(x, y, ob.polygon):
                            return t
                    elif math.hypot(x - ob.center[0], y - ob.center[1]) <= ob.radius:
                        return t
            t += step
        return None
