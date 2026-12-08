"""Export a simcore World for the Unreal view: one manifest + textures, no hand-made geometry.

Everything solid in the manifest comes from the same `World.obstacles` list that physics
collides with and range sensors ray-cast against, so the Unreal view cannot show a building
or tree that the aircraft would fly through (or hide one it would hit). Flat surface
decoration (roads, pads, sports grounds) lies within 3 cm of the physics ground plane.
Coordinates in the manifest are already Unreal centimetres (X north, Y east, Z up).

Output: <out>/<world>/manifest.json and <out>/<world>/textures/T_<kind>_{albedo,normal,rough}.png.
Run: python -m saarthi.ue.export --world bennett   (default out: assets/generated/ue, git-ignored)
"""
from __future__ import annotations

import argparse
import json
import math
from pathlib import Path

import numpy as np

from saarthi.simcore import worlds as world_catalog
from saarthi.simcore.world import Cylinder, Prism, World

from .convert import world_xy_to_ue_cm

ROOT = Path(__file__).resolve().parents[3]
DEFAULT_OUT = ROOT / "assets" / "generated" / "ue"
TEX_SIZE = 2048

# Physically based surface parameters (roughness, metallic, specular, metres per texture tile).
# Values are typical published PBR ranges for the material class, not measurements of the site.
SURFACES = {
    "grass": (0.92, 0.0, 0.35, 6.0), "asphalt": (0.82, 0.0, 0.5, 6.0), "concrete": (0.78, 0.0, 0.5, 8.0),
    "brick": (0.85, 0.0, 0.5, 4.0), "foliage": (0.75, 0.0, 0.4, 3.0), "trunk": (0.9, 0.0, 0.4, 2.0),
    "pad": (0.7, 0.0, 0.5, 5.0), "pole": (0.35, 0.8, 0.5, 2.0), "gate": (0.45, 0.0, 0.5, 2.0),
    "floor": (0.5, 0.0, 0.5, 3.0), "wall": (0.8, 0.0, 0.5, 4.0), "drywall": (0.85, 0.0, 0.5, 4.0),
    "ceiling": (0.85, 0.0, 0.5, 4.0), "pillar": (0.7, 0.0, 0.5, 2.5), "rack": (0.4, 0.7, 0.5, 2.5),
    "crate": (0.8, 0.0, 0.4, 2.0), "hangar": (0.5, 0.6, 0.5, 8.0), "warehouse": (0.5, 0.5, 0.5, 8.0),
}
BUILDING_TILE_M = 8.0          # 512-px tile = 8 m: four 2 m window bays per tile, as in the nav renderer
GLASS_ROUGHNESS = 0.06


def surface(kind: str):
    if kind.startswith("container"):
        return (0.55, 0.35, 0.5, 2.5)
    return SURFACES.get(kind, (0.8, 0.0, 0.5, BUILDING_TILE_M))


# ---------------------------------------------------------------------- textures
def _normal_from_height(height: np.ndarray, strength: float) -> np.ndarray:
    """Tileable tangent-space normal map (DirectX/Unreal green convention), uint8 RGB."""
    dx = (np.roll(height, -1, 1) - np.roll(height, 1, 1)) * 0.5
    dy = (np.roll(height, -1, 0) - np.roll(height, 1, 0)) * 0.5
    nx, ny, nz = -dx * strength, dy * strength, np.ones_like(height)
    inv = 1.0 / np.sqrt(nx * nx + ny * ny + nz * nz)
    n = np.stack([nx * inv, ny * inv, nz * inv], -1)
    return np.clip((n * 0.5 + 0.5) * 255.0, 0, 255).astype(np.uint8)


def write_textures(kind: str, out_dir: Path, size: int = TEX_SIZE) -> dict:
    import cv2
    from saarthi.render.textures import window_mask, texture_rgb
    out_dir.mkdir(parents=True, exist_ok=True)
    rgb = np.clip(texture_rgb(kind, size), 0, 255).astype(np.float32)
    lum = rgb @ np.array([0.299, 0.587, 0.114], np.float32) / 255.0
    rough, metal, spec, tile = surface(kind)
    glass = window_mask(kind, size)
    strength = {"grass": 6.0, "foliage": 8.0, "asphalt": 5.0, "brick": 6.0, "trunk": 10.0}.get(kind, 3.0)
    pad = 16   # OpenCV has no wrap border for filters: pad periodically, blur, crop (keeps the map tileable)
    height = cv2.GaussianBlur(np.pad(lum, pad, mode="wrap"), (0, 0), 1.2 * size / 1024)[pad:-pad, pad:-pad]
    if glass.any():
        height = np.where(glass, height.mean() - 0.04, height)   # glazing set back from the facade
    normal = _normal_from_height(height * size / 64.0, strength / (size / 64.0))
    rough_map = np.clip(rough + (lum - lum.mean()) * 0.25, 0.02, 1.0)
    rough_map[glass] = GLASS_ROUGHNESS
    paths = {}
    for name, img in (("albedo", rgb.astype(np.uint8)), ("normal", normal),
                      ("rough", (rough_map * 255).astype(np.uint8))):
        p = out_dir / f"T_{kind}_{name}.png"
        cv2.imwrite(str(p), img[..., ::-1] if img.ndim == 3 else img)
        paths[name] = str(p)
    return {"textures": paths, "roughness": rough, "metallic": metal, "specular": spec, "tile_m": tile,
            "glass": bool(glass.any())}


# ---------------------------------------------------------------------- geometry
def _ccw(poly):
    area = sum(ax * by - bx * ay for (ax, ay), (bx, by) in zip(poly, poly[1:] + poly[:1]))
    return list(poly) if area > 0 else list(reversed(poly))


def _flat_surfaces(world: World) -> list[dict]:
    out = []
    if world.name == "foothills":
        from saarthi.simcore.foothills import ROADS, FIELDS
        for points, width in ROADS:
            out.append({"kind":"asphalt", "type":"polyline", "width_cm":width*100, "z_cm":3.,
                        "points":[world_xy_to_ue_cm(x,y)[:2] for x,y in points]})
        for x,y,w,h,kind in FIELDS + [(0.,-110.,14.,14.,"pad")]:
            out.append({"kind":kind,"type":"polygon","z_cm":2.,
                        "points":[world_xy_to_ue_cm(x+dx,y+dy)[:2]
                                  for dx,dy in ((-w/2,-h/2),(w/2,-h/2),(w/2,h/2),(-w/2,h/2))]})
        for ob in world.obstacles:
            if not isinstance(ob,Prism) or not ob.name.startswith(("house_","market_","community_")):
                continue
            x0,y0,x1,y1 = ob.bbox
            out.append({"kind":"concrete","type":"polygon","z_cm":2.5,
                        "points":[world_xy_to_ue_cm(x,y)[:2] for x,y in
                                  ((x0-3,y0-3),(x1+3,y0-3),(x1+3,y1+3),(x0-3,y1+3))]})
            cx,cy = (x0+x1)/2,(y0+y1)/2
            road_y = -65. if cy<0 else 45.
            lo,hi = sorted((cy,road_y))
            out.append({"kind":"concrete","type":"polygon","z_cm":2.4,
                        "points":[world_xy_to_ue_cm(x,y)[:2] for x,y in
                                  ((cx-1.2,lo),(cx+1.2,lo),(cx+1.2,hi),(cx-1.2,hi))]})
    if world.name == "bennett":
        from saarthi.sim.bennett_replica import load_plan
        plan = load_plan()
        for road in plan["roads"]:
            out.append({"kind": "asphalt", "type": "polyline", "width_cm": road["width_m"] * 100, "z_cm": 3.0,
                        "points": [world_xy_to_ue_cm(x, y)[:2] for x, y in road["points_m"]]})
        for g in plan["grounds"]:
            kind = {"parking": "asphalt", "football": "grass"}.get(g["kind"], "grass")
            out.append({"kind": kind, "type": "polygon", "z_cm": 2.0, "label": g["kind"],
                        "points": [world_xy_to_ue_cm(x, y)[:2] for x, y in _ccw(g["polygon_m"])]})
    if world.name == "test_range":
        out.append({"kind": "pad", "type": "polygon", "z_cm": 1.0, "label": "home_pad",
                    "points": [world_xy_to_ue_cm(x, y - 120.0)[:2] for x, y in ((-2.5, -2.5), (2.5, -2.5), (2.5, 2.5), (-2.5, 2.5))]})
        out.append({"kind": "asphalt", "type": "polyline", "z_cm": 2.0, "width_cm": 1200,
                    "points": [[-18000, 0], [12000, 0]]})
    if world.name == "coastal":
        out.append({"kind": "asphalt", "type": "polyline", "z_cm": 2., "width_cm": 1300,
                    "points": [[-22000, -1200], [22000, -1200]]})
    if world.name == "indoor":
        out.append({"kind": "pad", "type": "polygon", "z_cm": 1.0, "label": "home_pad",
                    "points": [world_xy_to_ue_cm(x, y)[:2] for x, y in ((-2.5, -2.5), (2.5, -2.5), (2.5, 2.5), (-2.5, 2.5))]})
    return out


def rotor_layout(aircraft_yaml: Path | None = None) -> dict:
    """Rotor hub positions (body FRD, metres), spin directions and prop radius from the airframe YAML."""
    import yaml
    from saarthi.simcore.vehicle import DEFAULT_AIRCRAFT
    cfg = yaml.safe_load(Path(aircraft_yaml or DEFAULT_AIRCRAFT).read_text(encoding="utf-8"))
    rot = cfg["rotors"]
    d = rot["prop_diameter_m"]
    d = d["value"] if isinstance(d, dict) else d
    return {"rotors": [{"x": r["x"], "y": r["y"], "z_hub": rot["hub_height_m"], "direction": r["direction"]}
                       for r in rot["layout"]],
            "prop_radius_m": d / 2}


def manifest(world: World) -> dict:
    solids = []
    for ob in world.obstacles:
        if isinstance(ob, Prism):
            solids.append({"type": "prism", "name": ob.name, "material": ob.material, "base_cm": ob.base * 100,
                           "top_cm": ob.top * 100, "points": [world_xy_to_ue_cm(x, y)[:2] for x, y in ob.polygon]})
        elif isinstance(ob, Cylinder):
            solids.append({"type": "cylinder", "name": ob.name, "material": ob.material,
                           "center": world_xy_to_ue_cm(*ob.center)[:2], "radius_cm": ob.radius * 100,
                           "base_cm": ob.base * 100, "top_cm": ob.top * 100})
        else:
            raise TypeError(f"unsupported obstacle {type(ob).__name__}")
    ground = {"campus": "grass"}.get(world.ground_material, world.ground_material)
    return {"schema": 1, "world": world.name, "label": world.label, "extent_m": world.extent_m,
            # 20 km half-size: the physics ground is unbounded and the horizon must not show an edge (F-5).
            "ground": {"material": ground, "half_size_cm": max(20000.0, world.extent_m * 1.6) * 100},
            "indoor": world.name == "indoor", "solids": solids, "surfaces": _flat_surfaces(world),
            "terrain": None if world.terrain is None else {
                "x0":world.terrain.x0,"y0":world.terrain.y0,"spacing":world.terrain.spacing,
                "heights":world.terrain.heights,"material":world.terrain.material,
                "normals_enu":world.terrain.vertex_normals()}}


def export(world_name: str, out_root: Path = DEFAULT_OUT, tex_size: int = TEX_SIZE) -> Path:
    world = world_catalog.load(world_name)
    m = manifest(world)
    from .scenery import details, leaf_triangles
    m["scenery"] = details(m)
    m["scenery"]["leaf_triangles"] = leaf_triangles(palm=world_name == "coastal")
    out = out_root / world_name
    kinds = sorted({s["material"] for s in m["solids"]} | {s["kind"] for s in m["surfaces"]} | {m["ground"]["material"]})
    m["materials"] = {k: write_textures(k, out / "textures", tex_size) for k in kinds}
    drone = ROOT / "assets" / "generated" / "tarot650.glb"
    m["drone_glb"] = str(drone) if drone.exists() else None
    m.update(rotor_layout())
    (out / "manifest.json").write_text(json.dumps(m, indent=1), encoding="utf-8")
    return out / "manifest.json"


def main(argv=None) -> None:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--world", default="all")
    ap.add_argument("--out", type=Path, default=DEFAULT_OUT)
    ap.add_argument("--tex-size", type=int, default=TEX_SIZE)
    a = ap.parse_args(argv)
    names = list(world_catalog.WORLDS) if a.world == "all" else [a.world]
    for n in names:
        print(export(n, a.out, a.tex_size))


if __name__ == "__main__":
    main()
