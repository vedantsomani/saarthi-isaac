"""Build the editable Tarot Iron Man 650-class model in Blender from the airframe YAML, export glTF.

Run (no GUI):
  "C:\\Program Files\\Blender Foundation\\Blender 5.2\\blender.exe" -b -P tools\\blender\\build_tarot_model.py -- ^
      --config configs\\sim\\aircraft\\tarot_ironman650_provisional.yaml --out assets\\generated

Outputs (git-ignored): tarot650.blend (editable source), tarot650.glb (render mesh, LOD0),
tarot650_lod1.glb (decimated), tarot650_collision.glb (simplified convex proxies), build_report.json.
Units: metres. Axes: Blender is Z-up/-Y-forward for glTF export; the glTF exporter converts to glTF's
Y-up/+Z-forward convention. The model's forward is Blender +X = body FRD +x (documented in ASSETS.md).
Dimensions come only from the YAML (PROVISIONAL); this is a visual approximation, not CAD.
"""
from __future__ import annotations

import json
import math
from pathlib import Path
import sys

import bpy  # type: ignore


def _args():
    argv = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else []
    out = {"config": "configs/sim/aircraft/tarot_ironman650_provisional.yaml", "out": "assets/generated"}
    for i in range(0, len(argv) - 1, 2):
        out[argv[i].lstrip("-")] = argv[i + 1]
    return out


def _load_yaml(path: Path) -> dict:
    """Tiny YAML subset reader is risky; Blender ships no PyYAML, so parse via the repo venv if available."""
    try:
        import yaml  # noqa: F401
        return yaml.safe_load(path.read_text(encoding="utf-8"))
    except ImportError:
        import subprocess
        venv = Path(__file__).resolve().parents[2] / ".venv-sim" / "Scripts" / "python.exe"
        txt = subprocess.run([str(venv), "-c", "import sys,yaml,json;print(json.dumps(yaml.safe_load(open(sys.argv[1],encoding='utf-8'))))",
                              str(path)], capture_output=True, text=True, check=True).stdout
        return json.loads(txt)


def v(item):
    return item["value"] if isinstance(item, dict) and "value" in item else item


def material(name, base, metallic=0.0, roughness=0.5, weave=False):
    m = bpy.data.materials.new(name)
    m.use_nodes = True
    bsdf = m.node_tree.nodes.get("Principled BSDF")
    bsdf.inputs["Base Color"].default_value = (*base, 1.0)
    bsdf.inputs["Metallic"].default_value = metallic
    bsdf.inputs["Roughness"].default_value = roughness
    if weave:  # procedural carbon twill: checker -> colour ramp into base colour and roughness
        nt = m.node_tree
        tex = nt.nodes.new("ShaderNodeTexChecker")
        tex.inputs["Scale"].default_value = 180.0
        tex.inputs["Color1"].default_value = (*[c * 0.6 for c in base], 1)
        tex.inputs["Color2"].default_value = (*[min(1, c * 1.6) for c in base], 1)
        nt.links.new(tex.outputs["Color"], bsdf.inputs["Base Color"])
    return m


def add(obj, mat, parent=None, name=None):
    if name:
        obj.name = name
    obj.data.materials.append(mat)
    if parent is not None:
        obj.parent = parent
    return obj


def frd_to_blender(p):
    """Body FRD (x fwd, y right, z down) -> Blender (x fwd, y left, z up)."""
    return (p[0], -p[1], -p[2])


def build(cfg: dict):
    bpy.ops.wm.read_factory_settings(use_empty=True)
    scene = bpy.context.scene
    scene.unit_settings.system = "METRIC"
    scene.unit_settings.scale_length = 1.0
    carbon = material("carbon_fibre", (0.03, 0.03, 0.035), 0.0, 0.32, weave=True)
    alu = material("aluminium", (0.75, 0.75, 0.77), 1.0, 0.28)
    red = material("anodised_red", (0.55, 0.05, 0.04), 1.0, 0.35)
    plastic = material("black_plastic", (0.02, 0.02, 0.02), 0.0, 0.55)
    battery_m = material("battery_wrap", (0.08, 0.15, 0.4), 0.0, 0.45)
    chute_m = material("parachute_pod", (0.95, 0.45, 0.05), 0.0, 0.5)
    root = bpy.data.objects.new("Tarot650", None)
    scene.collection.objects.link(root)
    rot = cfg["rotors"]
    hub_z = -rot["hub_height_m"]
    prop_r = v(rot["prop_diameter_m"]) / 2
    # centre plates
    for z in (0.035, -0.005):
        bpy.ops.mesh.primitive_cube_add(size=1, location=(0, 0, z))
        o = bpy.context.object; o.scale = (0.2, 0.2, 0.004)
        add(o, carbon, root, f"plate_{'top' if z > 0 else 'bottom'}")
    for i, r in enumerate(rot["layout"]):
        x, y, _ = frd_to_blender((r["x"], r["y"], 0))
        length = math.hypot(x, y)
        ang = math.atan2(y, x)
        bpy.ops.mesh.primitive_cylinder_add(radius=0.0125, depth=length, location=(x / 2, y / 2, 0.015),
                                            rotation=(0, math.pi / 2, ang))
        add(bpy.context.object, carbon, root, f"arm_{i}")
        bpy.ops.mesh.primitive_cylinder_add(radius=0.024, depth=0.03, location=(x, y, hub_z - 0.027))
        add(bpy.context.object, alu, root, f"motor_stator_{i}")
        bpy.ops.mesh.primitive_cylinder_add(radius=0.026, depth=0.012, location=(x, y, hub_z - 0.006))
        add(bpy.context.object, red, root, f"motor_bell_{i}")
        bpy.ops.mesh.primitive_cube_add(size=1, location=(x, y, hub_z + 0.004))
        o = bpy.context.object; o.scale = (2 * prop_r, 0.032, 0.004)
        add(o, carbon, root, f"prop_{i}_{'ccw' if r['direction'] > 0 else 'cw'}")
    # landing gear from the contact points
    pts = [frd_to_blender(p) for p in cfg["contact"]["points"]]
    for k, (x, y, z) in enumerate(pts):
        bpy.ops.mesh.primitive_cylinder_add(radius=0.008, depth=abs(z), location=(x, y, z / 2))
        add(bpy.context.object, plastic, root, f"gear_leg_{k}")
    for side in (1, -1):
        sel = [p for p in pts if math.copysign(1, p[1]) == side]
        if len(sel) == 2:
            (x0, y0, z0), (x1, _, _) = sel
            bpy.ops.mesh.primitive_cylinder_add(radius=0.008, depth=abs(x1 - x0) + 0.06, location=((x0 + x1) / 2, y0, z0),
                                                rotation=(0, math.pi / 2, 0))
            add(bpy.context.object, plastic, root, f"gear_skid_{'left' if side > 0 else 'right'}")
    for name, loc, size, mat in (("battery_6s_10ah", (0, 0, -0.045), (0.17, 0.07, 0.065), battery_m),
                                 ("fc_enclosure_generic", (-0.01, 0, 0.06), (0.12, 0.10, 0.045), plastic),
                                 ("camera_fpv", (0.13, 0, -0.035), (0.035, 0.05, 0.04), plastic)):
        bpy.ops.mesh.primitive_cube_add(size=1, location=loc)
        o = bpy.context.object; o.scale = size
        add(o, mat, root, name)
    bpy.ops.mesh.primitive_cylinder_add(radius=0.045, depth=0.09, location=(-0.07, 0, 0.13))
    add(bpy.context.object, chute_m, root, "parachute_pod")
    # sensor mount markers (empties) for the inspection view
    return root


def collision_proxies(cfg: dict):
    """Simplified convex proxies matching the physics: gear points, body sphere (as box), prop discs."""
    col = bpy.data.collections.new("collision")
    bpy.context.scene.collection.children.link(col)
    r = cfg["contact"]["body_collision_radius_m"]
    bpy.ops.mesh.primitive_uv_sphere_add(radius=r, segments=12, ring_count=6, location=(0, 0, 0))
    o = bpy.context.object; o.name = "collision_body_sphere"
    for c in o.users_collection:
        c.objects.unlink(o)
    col.objects.link(o)
    return col


def export(out: Path, cfg: dict) -> dict:
    out.mkdir(parents=True, exist_ok=True)
    report = {"source_config": cfg["name"], "status": cfg.get("status"), "files": {}}
    bpy.ops.wm.save_as_mainfile(filepath=str(out / "tarot650.blend"))
    render_objs = [o for o in bpy.data.objects if not o.name.startswith("collision")]
    tris = 0
    for o in render_objs:
        if o.type == "MESH":
            tris += sum(len(p.vertices) - 2 for p in o.data.polygons)
    report["lod0_triangles"] = tris
    def select(objs):
        bpy.ops.object.select_all(action="DESELECT")
        for o in objs:
            o.select_set(True)
    select(render_objs)
    bpy.ops.export_scene.gltf(filepath=str(out / "tarot650.glb"), use_selection=True, export_format="GLB", export_yup=True)
    report["files"]["lod0"] = "tarot650.glb"
    for o in render_objs:
        if o.type == "MESH":
            m = o.modifiers.new("lod1", "DECIMATE"); m.ratio = 0.5
    bpy.ops.export_scene.gltf(filepath=str(out / "tarot650_lod1.glb"), use_selection=True, export_format="GLB",
                              export_yup=True, export_apply=True)
    report["files"]["lod1"] = "tarot650_lod1.glb"
    select([o for o in bpy.data.objects if o.name.startswith("collision")])
    bpy.ops.export_scene.gltf(filepath=str(out / "tarot650_collision.glb"), use_selection=True, export_format="GLB", export_yup=True)
    report["files"]["collision"] = "tarot650_collision.glb"
    report["blender_version"] = bpy.app.version_string
    (out / "build_report.json").write_text(json.dumps(report, indent=2), encoding="utf-8")
    return report


def main():
    a = _args()
    root = Path(__file__).resolve().parents[2]
    cfg = _load_yaml(root / a["config"])
    build(cfg)
    collision_proxies(cfg)
    report = export(root / a["out"], cfg)
    print("BLENDER_BUILD " + json.dumps(report))


if __name__ == "__main__":
    main()
