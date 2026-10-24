"""Shared USD presentation layer; authored meshes never receive physics APIs."""
from __future__ import annotations

import json
import math
from pathlib import Path

from .visual_assets import SURFACES, asset_hashes, box_mesh, foliage_mesh, ensure_textures


def _material(stage, path, color, roughness, metallic=0.0, maps=None):
    from pxr import Gf, Sdf, UsdShade
    material = UsdShade.Material.Define(stage, path)
    shader = UsdShade.Shader.Define(stage, path + "/Surface")
    shader.CreateIdAttr("UsdPreviewSurface")
    shader.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*color))
    shader.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(roughness)
    shader.CreateInput("metallic", Sdf.ValueTypeNames.Float).Set(metallic)
    shader.CreateInput("ior", Sdf.ValueTypeNames.Float).Set(1.52)
    shader.CreateOutput("surface", Sdf.ValueTypeNames.Token)
    material.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(), "surface")
    if maps:
        reader = UsdShade.Shader.Define(stage, path + "/UV")
        reader.CreateIdAttr("UsdPrimvarReader_float2")
        reader.CreateInput("varname", Sdf.ValueTypeNames.Token).Set("st")
        reader.CreateOutput("result", Sdf.ValueTypeNames.Float2)
        for kind, file in maps.items():
            texture = UsdShade.Shader.Define(stage, path + "/" + kind)
            texture.CreateIdAttr("UsdUVTexture")
            texture.CreateInput("file", Sdf.ValueTypeNames.Asset).Set(str(file.resolve()))
            texture.CreateInput("sourceColorSpace", Sdf.ValueTypeNames.Token).Set("sRGB" if kind == "albedo" else "raw")
            texture.CreateInput("wrapS", Sdf.ValueTypeNames.Token).Set("repeat")
            texture.CreateInput("wrapT", Sdf.ValueTypeNames.Token).Set("repeat")
            texture.CreateInput("st", Sdf.ValueTypeNames.Float2).ConnectToSource(reader.ConnectableAPI(), "result")
            texture.CreateOutput("rgb", Sdf.ValueTypeNames.Float3)
            texture.CreateOutput("r", Sdf.ValueTypeNames.Float)
            if kind == "normal":
                texture.CreateInput("scale", Sdf.ValueTypeNames.Float4).Set(Gf.Vec4f(2,2,2,1))
                texture.CreateInput("bias", Sdf.ValueTypeNames.Float4).Set(Gf.Vec4f(-1,-1,-1,0))
                shader.CreateInput("normal", Sdf.ValueTypeNames.Normal3f).ConnectToSource(texture.ConnectableAPI(), "rgb")
            else:
                name, channel = ("diffuseColor", "rgb") if kind == "albedo" else ("roughness", "r")
                shader.GetInput(name).ConnectToSource(texture.ConnectableAPI(), channel)
    return material


def _mesh(stage, path, geometry, material):
    from pxr import Gf, Sdf, UsdGeom, UsdShade
    points, counts, indices, normals = geometry[:4]
    mesh = UsdGeom.Mesh.Define(stage, path)
    mesh.CreatePointsAttr([Gf.Vec3f(*p) for p in points])
    mesh.CreateFaceVertexCountsAttr(counts)
    mesh.CreateFaceVertexIndicesAttr(indices)
    mesh.CreateSubdivisionSchemeAttr(UsdGeom.Tokens.none)
    mesh.CreateNormalsAttr([Gf.Vec3f(*n) for n in normals])
    mesh.SetNormalsInterpolation(UsdGeom.Tokens.vertex)
    if len(geometry) >= 5 and geometry[4]:
        UsdGeom.PrimvarsAPI(mesh).CreatePrimvar("st", Sdf.ValueTypeNames.TexCoord2fArray,
                                             UsdGeom.Tokens.vertex).Set([Gf.Vec2f(*uv) for uv in geometry[4]])
    if len(geometry) == 6:
        mesh.CreateDisplayColorAttr([Gf.Vec3f(*color) for color in geometry[5]])
        UsdGeom.PrimvarsAPI(mesh).GetPrimvar("displayColor").SetInterpolation(UsdGeom.Tokens.vertex)
        mesh.CreateDoubleSidedAttr(True)
    mesh.CreateExtentAttr(UsdGeom.Mesh.ComputeExtent(mesh.GetPointsAttr().Get()))
    UsdShade.MaterialBindingAPI.Apply(mesh.GetPrim()).Bind(material)
    mesh.GetPrim().SetCustomDataByKey("presentationOnly", True)
    return mesh


def _box(stage, path, size, position, material, yaw=0.0):
    from pxr import Gf
    surface = SURFACES.get(material.GetPath().name)
    mesh = _mesh(stage, path, box_mesh(size, tile_m=surface.tile_m if surface else 1.0), material)
    mesh.AddTranslateOp().Set(Gf.Vec3d(*position))
    if yaw:
        mesh.AddRotateZOp().Set(yaw)
    return mesh


def _skin_cube(stage, prim, material, tile_m):
    """Copy only visual geometry/transforms; retain original collider and mass."""
    from pxr import Gf, UsdGeom
    cube = UsdGeom.Cube(prim)
    size = cube.GetSizeAttr().Get()
    matrix = UsdGeom.XformCache().GetLocalToWorldTransform(prim)
    physical = tuple(matrix.TransformDir(Gf.Vec3d(*(size if axis == i else 0 for axis in range(3)))).GetLength()
                     for i in range(3))
    path = str(prim.GetPath()) + "_Presentation"
    mesh = _mesh(stage, path, box_mesh((size, size, size), physical, tile_m), material)
    mesh.AddTransformOp().Set(UsdGeom.Xformable(prim).GetLocalTransformation())
    UsdGeom.Imageable(prim).CreateVisibilityAttr(UsdGeom.Tokens.invisible)


def _batch_boxes(stage, path, specs, material):
    points, counts, indices, normals, uv = [], [], [], [], []
    for size, center in specs:
        surface = SURFACES.get(material.GetPath().name)
        p, c, i, n, tex = box_mesh(size, tile_m=surface.tile_m if surface else 1.0)
        offset = len(points)
        points += [tuple(v + origin for v, origin in zip(point, center)) for point in p]
        counts += c
        indices += [index + offset for index in i]
        normals += n
        uv += tex
    if points:
        _mesh(stage, path, (points, counts, indices, normals, uv), material)


def _architecture(stage, root, materials, features):
    from pxr import Gf, UsdGeom
    for feature in features:
        if feature.kind != "building":
            continue
        sx, sy, sz = feature.size_enu_m
        local = f"{root}/Architecture/{feature.feature_id}"
        transform = UsdGeom.Xform.Define(stage, local)
        transform.AddTranslateOp().Set(Gf.Vec3d(*feature.center_enu_m))
        transform.AddRotateZOp().Set(feature.yaw_deg)
        windows, frames, ledges = [], [], []
        bays = max(3, int(sx / 5.2))
        floors = max(2, int(sz / 3.3))
        pitch = sx * 0.92 / bays
        for side in (-1, 1):
            for floor in range(floors):
                z = -sz / 2 + 1.8 + floor * 3.3
                for bay in range(bays):
                    x = -sx * 0.46 + pitch * (bay + 0.5)
                    windows.append(((pitch * 0.69, 0.07, 1.72), (x, side * (sy / 2 + 0.07), z)))
                    frames.append(((0.07, 0.09, 1.80), (x, side * (sy / 2 + 0.12), z)))
                ledges.append(((sx + 0.24, 0.28, 0.11), (0, side * (sy / 2 + 0.11), z - 1.03)))
        _batch_boxes(stage, local + "/Windows", windows, materials["glass"])
        _batch_boxes(stage, local + "/Mullions", frames, materials["metal"])
        _batch_boxes(stage, local + "/FloorLedges", ledges, materials["concrete"])
        parapets = [((sx, 0.25, 0.75), (0, side * sy / 2, sz / 2 + 0.40)) for side in (-1,1)]
        parapets += [((0.25, sy, 0.75), (side * sx / 2, 0, sz / 2 + 0.40)) for side in (-1,1)]
        _batch_boxes(stage, local + "/Parapets", parapets, materials["concrete"])
        _box(stage, local + "/Roof", (sx, sy, 0.10), (0,0,sz / 2 + 0.02), materials["metal"])
        for i in range(3):
            _box(stage, local + f"/HVAC{i}", (2.0,1.4,1.05), (-sx * 0.20 + i * 3.0, 0, sz / 2 + 0.57), materials["concrete"])


def _landscape(stage, root, materials, campus=True):
    from pxr import Gf, UsdGeom
    # Trees flank the circulation spine and launch plaza; no tree intersects the
    # fixed flight route. Every decorative tree remains visual-only.
    positions = [(x, y) for x in (-42,-30,10,22) for y in (-146,-124)]
    positions += [(-74,-60),(-61,-78),(40,-61),(56,-77),(-94,-106),(32,-108),(-82,46),(76,48)]
    if not campus:
        positions = [(-5,-4),(-5,5),(7,5),(7,-4)]
    for i, (x,y) in enumerate(positions):
        base = f"{root}/Landscape/Tree{i:02d}"
        trunk = UsdGeom.Cylinder.Define(stage, base + "/Trunk")
        trunk.CreateRadiusAttr(0.14)
        trunk.CreateHeightAttr(2.9)
        trunk.CreateAxisAttr(UsdGeom.Tokens.z)
        trunk.AddTranslateOp().Set(Gf.Vec3d(x,y,1.45))
        from pxr import UsdShade
        UsdShade.MaterialBindingAPI.Apply(trunk.GetPrim()).Bind(materials["wood"])
        for cluster, (dx,dy,dz,radius) in enumerate(((0,0,3.5,1.7),(-0.7,0.2,3.0,1.4),(0.7,-0.3,3.2,1.4))):
            mesh = _mesh(stage, base + f"/Crown{cluster}", foliage_mesh(29 + i * 7 + cluster, radius),
                         materials[f"leaf{i % 3}"])
            mesh.AddTranslateOp().Set(Gf.Vec3d(x+dx,y+dy,dz))
    if campus:
        # Shared pedestrian walk, concrete retaining edges and foreground pavers.
        _box(stage, root + "/LaunchPaving", (25,25,0.02), (-10,-135,0.231), materials["pavers"])
        for i, x in enumerate((-23.5,3.5)):
            _box(stage, root + f"/Planter{i}", (1.8,19,0.50), (x,-135,0.25), materials["concrete"])
        for i, y in enumerate((-149,-121)):
            _box(stage, root + f"/Walk{i}", (46,2.5,0.025), (-10,y,0.13), materials["pavers"])


def _street_details(stage, root, materials):
    from pxr import Gf, UsdGeom
    street = UsdGeom.Xform.Define(stage, root + "/Street")
    street.AddTranslateOp().Set(Gf.Vec3d(15,-5,0))
    street.AddRotateZOp().Set(-18)
    for i, side in enumerate((-1,1)):
        _box(stage, str(street.GetPath()) + f"/Sidewalk{i}", (420,2.5,0.075),
             (0, side * 6.95,0.19), materials["pavers"])
        _box(stage, str(street.GetPath()) + f"/Curb{i}", (420,0.24,0.16),
             (0, side * 5.60,0.20), materials["concrete"])
    paint = _material(stage, root + "/Looks/roadpaint", (0.73,0.72,0.64),0.78)
    dashes = [((5.0,0.13,0.005), (-195+i*15,0,0.184)) for i in range(27)]
    _batch_boxes(stage, str(street.GetPath()) + "/LanePaint", dashes, paint)


def apply_realism(stage, *, scene="campus", output_dir=None, features=()):
    """Enrich existing visual prims. Do not touch collider transforms or vehicle."""
    from pxr import Gf, Usd, UsdGeom, UsdLux
    if scene not in {"campus", "arena"}:
        raise ValueError("scene must be campus or arena")
    output_dir = Path(output_dir or Path(__file__).resolve().parents[3] / "logs/world_visuals")
    textures = ensure_textures(output_dir)
    scene_root = "/World/PRAHARI" if scene == "campus" else "/World/Arena"
    root = scene_root + "/Realism"
    if stage.GetPrimAtPath(root):
        return json.loads(stage.GetPrimAtPath(root).GetCustomDataByKey("graphicsMetadata"))
    visual_root = UsdGeom.Xform.Define(stage, root).GetPrim()
    materials = {}
    for name, surface in SURFACES.items():
        materials[name] = _material(stage, root + "/Looks/" + name, (0.5,0.5,0.5),
                                    surface.roughness, maps=textures[name])
    materials["glass"] = _material(stage, root + "/Looks/glass", (0.025,0.055,0.07), 0.14)
    materials["metal"] = _material(stage, root + "/Looks/metal", (0.27,0.29,0.30), 0.38, 0.65)
    for i, color in enumerate(((0.09,0.17,0.035),(0.13,0.22,0.05),(0.18,0.26,0.07))):
        materials[f"leaf{i}"] = _material(stage, root + f"/Looks/leaf{i}", color, 0.94)
        from pxr import Sdf, UsdShade
        reader = UsdShade.Shader.Define(stage, root + f"/Looks/leaf{i}/LeafColor")
        reader.CreateIdAttr("UsdPrimvarReader_float3")
        reader.CreateInput("varname", Sdf.ValueTypeNames.Token).Set("displayColor")
        reader.CreateInput("fallback", Sdf.ValueTypeNames.Float3).Set(Gf.Vec3f(*color))
        reader.CreateOutput("result", Sdf.ValueTypeNames.Float3)
        UsdShade.Shader(stage.GetPrimAtPath(root + f"/Looks/leaf{i}/Surface")).GetInput("diffuseColor").ConnectToSource(reader.ConnectableAPI(), "result")
    skinned = 0
    for prim in list(Usd.PrimRange(stage.GetPrimAtPath(scene_root))):
        if not prim.IsA(UsdGeom.Cube) or "/Realism/" in str(prim.GetPath()):
            continue
        name = str(prim.GetPath()).lower()
        kind = None
        if "ground" in name or "central_field" in name:
            kind = "grass" if scene == "campus" else "concrete"
        elif "mass_" in name and not any(word in name for word in ("band", "glass", "fin", "roof")):
            kind = "brick"
        elif "roaddeck" in name or "main_road" in name:
            kind = "asphalt"
        elif "curb" in name or "pavilion" in name and "roof" not in name and "window" not in name:
            kind = "concrete"
        elif "bench" in name and "seat" in name:
            kind = "wood"
        elif "path" in name and "edge" not in name or "launchplaza" in name and "inlay" not in name:
            kind = "pavers"
        if kind:
            _skin_cube(stage, prim, materials[kind], SURFACES[kind].tile_m)
            skinned += 1
    if scene == "campus":
        # Old conical trees are replaced by natural crowns, purely in presentation.
        old = stage.GetPrimAtPath(scene_root + "/Landscape")
        if old:
            UsdGeom.Imageable(old).CreateVisibilityAttr(UsdGeom.Tokens.invisible)
        _architecture(stage, root, materials, features)
        _street_details(stage, root, materials)
    else:
        # A thin visual deck over the existing infinite plane. No collision change.
        ground = stage.GetPrimAtPath(scene_root + "/Ground")
        if ground:
            UsdGeom.Imageable(ground).CreateVisibilityAttr(UsdGeom.Tokens.invisible)
        _box(stage, root + "/SurroundingTurf", (60,60,0.01), (1.5,1.5,-0.055), materials["grass"])
        _box(stage, root + "/ConcreteApron", (18,16,0.012), (1.5,1.5,-0.007), materials["concrete"])
        markings = [((0.025,14,0.004), (x,1.5,0.001)) for x in (-4.5,-1.5,1.5,4.5,7.5)]
        _batch_boxes(stage, root + "/ApronJoints", markings, materials["metal"])
    _landscape(stage, root, materials, scene == "campus")
    for name in ("Sky", "DomeLight"):
        light = stage.GetPrimAtPath(scene_root + "/" + name)
        if light and light.IsA(UsdLux.DomeLight):
            dome = UsdLux.DomeLight(light)
            dome.CreateTextureFileAttr(str(textures["sky"]["albedo"].resolve()))
            dome.CreateTextureFormatAttr("latlong")
            dome.CreateIntensityAttr(900.0)
            dome.CreateColorAttr(Gf.Vec3f(1,1,1))
    for name in ("Sun", "KeyLight"):
        light = stage.GetPrimAtPath(scene_root + "/" + name)
        if light and light.IsA(UsdLux.DistantLight):
            sun = UsdLux.DistantLight(light)
            sun.CreateAngleAttr(1.2)
            sun.CreateColorAttr(Gf.Vec3f(1.0,0.95,0.85))
            sun.CreateIntensityAttr(2800.0)
    metadata = {"schema_version": 1, "scene": scene, "texture_size": 512,
                "skinned_surfaces": skinned, "presentationOnly": True,
                "texture_sha256": asset_hashes(textures), "physics_modified": False}
    # USD customData cannot represent nested arbitrary JSON arrays reliably.
    visual_root.SetCustomDataByKey("presentationOnly", True)
    visual_root.SetCustomDataByKey("graphicsMetadata", json.dumps(metadata, sort_keys=True))
    output_dir.mkdir(parents=True, exist_ok=True)
    (output_dir / f"{scene}_graphics.json").write_text(json.dumps(metadata, indent=2) + "\n", encoding="utf-8")
    return metadata


def hide_viewport_guides(viewport):
    """Hide editor grids/axes in the current viewport using Kit's guide settings."""
    import carb.settings
    settings = carb.settings.get_settings()
    for guide in ("grid", "axis", "boundingBox", "selection"):
        settings.set_bool(f"/persistent/app/viewport/{viewport.id}/guide/{guide}/visible", False)


def configure_world_viewport():
    """Optional editor presentation; headless visualizers need no viewport."""
    try:
        from omni.kit.viewport.utility import get_active_viewport
    except ImportError:
        return
    viewport = get_active_viewport()
    if viewport is not None:
        hide_viewport_guides(viewport)
