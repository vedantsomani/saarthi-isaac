"""Bring the Unreal streetscape/facade detail into the simulator World.

`scenery.details()` adds streetlights, benches, curbs, sunshades, parapets and rooftop units to the
Unreal level, with collision. Without this module they exist only in Unreal: Chaos could strike a
streetlight that the rangefinder model and the navigation camera cannot see, and the reference
plant would fly through it. `with_scenery(world)` returns a World whose obstacle list also contains
every detail box that matters to flight, so physics, range sensors and both renderers agree.

Selection (geometric, so it follows the generator without sharing its constants):
- dropped: anything whose top is within 5 cm of the ground (road markings, sand, water);
- dropped: facade trim that stays within FLUSH_M of a building wall and below its roof (glazing
  bands, mullions): it changes the building outline by less than the aircraft's contact tolerance;
- kept: everything else (poles, lamp arms, luminaires, benches, curbs, sunshades, parapets, rooftop
  equipment, solar panels).
The base worlds (and the headless regression baselines measured on them) are not modified.
"""
from __future__ import annotations

import math

from saarthi.simcore.world import Prism, World, _edge_closest, _inside

FLUSH_M = 0.30   # mullions stand 27 cm proud of the wall; sunshades (74 cm) must stay
MATERIAL = {"ivory": "concrete", "white": "pole", "metal": "pole", "timber": "crate", "charcoal": "rack",
            "solar": "rack", "terracotta": "brick", "yellow": "gate", "glass": "academic_glass"}


def _corners_world(box) -> list[tuple[float, float]]:
    """Box footprint in World coordinates (x east, y north, metres), counter-clockwise."""
    x, y, _ = box["center"]                    # Unreal cm: X north, Y east
    sx, sy, _ = box["size"]
    a = math.radians(box["yaw"])
    ca, sa = math.cos(a), math.sin(a)
    pts = [((y + sa * u + ca * v) / 100.0, (x + ca * u - sa * v) / 100.0)
           for u, v in ((-sx / 2, -sy / 2), (sx / 2, -sy / 2), (sx / 2, sy / 2), (-sx / 2, sy / 2))]
    area = sum(ax * by - bx * ay for (ax, ay), (bx, by) in zip(pts, pts[1:] + pts[:1]))
    return pts if area > 0 else pts[::-1]


def _flush_with_building(pts, base, top, buildings) -> bool:
    for b in buildings:
        x0, y0, x1, y1 = b.bbox
        if top > b.top + 0.01 or any(not (x0 - 1 <= px <= x1 + 1 and y0 - 1 <= py <= y1 + 1) for px, py in pts):
            continue
        if all(_inside(px, py, b.polygon) or _edge_closest(px, py, b.polygon)[0] <= FLUSH_M for px, py in pts):
            return True
    return False


def scenery_obstacles(world: World) -> list[Prism]:
    from .export import manifest
    from .scenery import details
    buildings = [o for o in world.obstacles if isinstance(o, Prism)]
    out = []
    for i, box in enumerate(details(manifest(world))["boxes"]):
        zc, sz = box["center"][2] / 100.0, box["size"][2] / 100.0
        base, top = max(0.0, zc - sz / 2), zc + sz / 2
        if top <= 0.05 or box["kind"] in ("water", "sand"):
            continue
        pts = _corners_world(box)
        if _flush_with_building(pts, base, top, buildings):
            continue
        out.append(Prism(f"scenery_{box['kind']}_{i}", pts, base, top, MATERIAL.get(box["kind"], "concrete")))
    return out


def with_scenery(world: World) -> World:
    extra = scenery_obstacles(world)
    return World(world.name, list(world.obstacles) + extra, extent_m=world.extent_m,
                 label=world.label + f"; + {len(extra)} streetscape/facade solids shared with the Unreal scene",
                 ground_material=world.ground_material, cell=world.cell, terrain=world.terrain)
