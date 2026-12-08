"""Unreal editor-Python level builder for the Saarthi view (run inside UnrealEditor, not the sim venv).

Input : SAARTHI_MANIFEST = path to assets/generated/ue/<world>/manifest.json (saarthi.ue.export)
Output: /Game/Saarthi/Maps/Saarthi_<world>.umap + meshes/materials/textures under /Game/Saarthi,
        and a JSON report at SAARTHI_RESULT.
Launched by scripts/ue_build.py. Every solid comes from the manifest (= the physics obstacle list).
"""
import json
import math
import os
import traceback

import unreal

REPORT = {"steps": [], "warnings": []}
AT = unreal.AssetToolsHelpers.get_asset_tools()
EAL = unreal.EditorAssetLibrary
MEL = unreal.MaterialEditingLibrary
ROOT = "/Game/Saarthi"


def step(msg):
    REPORT["steps"].append(msg)
    unreal.log(f"[saarthi-build] {msg}")


def save(path):
    if not EAL.save_asset(path, only_if_is_dirty=False):
        REPORT["warnings"].append(f"save failed: {path}")


MATERIAL_VERSION = 6


def shared(path, make):
    return unreal.load_asset(path) if EAL.does_asset_exist(path) else make(path)


def guarded(name, fn):
    try:
        fn()
    except Exception:
        REPORT["warnings"].append(f"{name} FAILED: {traceback.format_exc()}")


def fresh(path):
    if EAL.does_asset_exist(path):
        EAL.delete_asset(path)


# ---------------------------------------------------------------------------------- textures
def import_texture(png, dest, kind):
    name = os.path.splitext(os.path.basename(png))[0]
    path = f"{dest}/{name}"
    t = unreal.AssetImportTask()
    t.filename, t.destination_path, t.destination_name = png, dest, name
    t.automated, t.replace_existing, t.save = True, True, False
    AT.import_asset_tasks([t])
    tex = unreal.load_asset(path)
    if tex is None:
        raise RuntimeError(f"texture import failed: {png}")
    if kind == "normal":
        tex.set_editor_property("compression_settings", unreal.TextureCompressionSettings.TC_NORMALMAP)
        tex.set_editor_property("srgb", False)
    elif kind == "rough":
        tex.set_editor_property("compression_settings", unreal.TextureCompressionSettings.TC_GRAYSCALE)
        tex.set_editor_property("srgb", False)
    tex.set_editor_property("lod_group", unreal.TextureGroup.TEXTUREGROUP_WORLD)
    save(path)
    return tex


# ---------------------------------------------------------------------------------- materials
def _expr(m, cls, x, y):
    return MEL.create_material_expression(m, cls, x, y)


def _param(m, cls, name, x, y, **props):
    e = _expr(m, cls, x, y)
    e.set_editor_property("parameter_name", name)
    for k, v in props.items():
        e.set_editor_property(k, v)
    return e


def _tex_param(m, name, x, y, sampler, default):
    e = _param(m, unreal.MaterialExpressionTextureSampleParameter2D, name, x, y)
    e.set_editor_property("sampler_type", sampler)
    e.set_editor_property("texture", unreal.load_asset(default))
    return e


def master_surface(path, foliage=False, wind_mpc=None):
    """PBR surface: tiled albedo/normal/roughness in metre UVs, low-frequency macro variation to hide
    tiling. Foliage variant: two-sided-foliage shading with transmission and wind sway (WPO) driven by
    the simulator's wind vector through a Material Parameter Collection."""
    fresh(path)
    pkg, name = path.rsplit("/", 1)
    m = AT.create_asset(name, pkg, unreal.Material, unreal.MaterialFactoryNew())
    uv = _expr(m, unreal.MaterialExpressionTextureCoordinate, -1400, 0)
    tiling = _param(m, unreal.MaterialExpressionScalarParameter, "Tiling", -1400, 140, default_value=1.0)
    uvt = _expr(m, unreal.MaterialExpressionMultiply, -1200, 40)
    MEL.connect_material_expressions(uv, "", uvt, "A")
    MEL.connect_material_expressions(tiling, "", uvt, "B")
    macro_k = _expr(m, unreal.MaterialExpressionConstant, -1200, 260)
    macro_k.set_editor_property("r", 0.061)
    uvm = _expr(m, unreal.MaterialExpressionMultiply, -1050, 220)
    MEL.connect_material_expressions(uvt, "", uvm, "A")
    MEL.connect_material_expressions(macro_k, "", uvm, "B")
    color = unreal.MaterialSamplerType.SAMPLERTYPE_COLOR
    albedo = _tex_param(m, "Albedo", -900, -200, color, "/Engine/EngineResources/WhiteSquareTexture")
    macro = _tex_param(m, "Albedo", -900, 300, color, "/Engine/EngineResources/WhiteSquareTexture")
    normal = _tex_param(m, "Normal", -900, 50, unreal.MaterialSamplerType.SAMPLERTYPE_NORMAL,
                        "/Engine/EngineMaterials/DefaultNormal")
    rough = _tex_param(m, "Roughness", -900, 560, unreal.MaterialSamplerType.SAMPLERTYPE_GRAYSCALE,
                       "/Engine/EngineResources/WhiteSquareTexture")
    for e, src in ((albedo, uvt), (normal, uvt), (rough, uvt), (macro, uvm)):
        MEL.connect_material_expressions(src, "", e, "UVs")
    # macro factor = lerp(1, 2.2 * macro.g, MacroStrength)
    two = _expr(m, unreal.MaterialExpressionConstant, -700, 420)
    two.set_editor_property("r", 2.2)
    mg = _expr(m, unreal.MaterialExpressionMultiply, -600, 340)
    MEL.connect_material_expressions(macro, "G", mg, "A")
    MEL.connect_material_expressions(two, "", mg, "B")
    one = _expr(m, unreal.MaterialExpressionConstant, -600, 260)
    one.set_editor_property("r", 1.0)
    strength = _param(m, unreal.MaterialExpressionScalarParameter, "MacroStrength", -600, 460, default_value=0.35)
    lerp = _expr(m, unreal.MaterialExpressionLinearInterpolate, -450, 300)
    MEL.connect_material_expressions(one, "", lerp, "A")
    MEL.connect_material_expressions(mg, "", lerp, "B")
    MEL.connect_material_expressions(strength, "", lerp, "Alpha")
    base = _expr(m, unreal.MaterialExpressionMultiply, -300, -150)
    MEL.connect_material_expressions(albedo, "RGB", base, "A")
    MEL.connect_material_expressions(lerp, "", base, "B")
    # View-only grade (the nav camera keeps the raw procedural texture): desaturate + brightness.
    desat = _expr(m, unreal.MaterialExpressionDesaturation, -150, -150)
    MEL.connect_material_expressions(base, "", desat, "")
    frac = _param(m, unreal.MaterialExpressionScalarParameter, "Desaturate", -300, -20, default_value=0.0)
    MEL.connect_material_expressions(frac, "", desat, "Fraction")
    bright = _param(m, unreal.MaterialExpressionScalarParameter, "Brightness", -150, -20, default_value=1.0)
    graded = _expr(m, unreal.MaterialExpressionMultiply, 0, -150)
    MEL.connect_material_expressions(desat, "", graded, "A")
    MEL.connect_material_expressions(bright, "", graded, "B")
    MEL.connect_material_property(graded, "", unreal.MaterialProperty.MP_BASE_COLOR)
    MEL.connect_material_property(normal, "RGB", unreal.MaterialProperty.MP_NORMAL)
    rs = _param(m, unreal.MaterialExpressionScalarParameter, "RoughnessScale", -600, 640, default_value=1.0)
    rmul = _expr(m, unreal.MaterialExpressionMultiply, -300, 600)
    MEL.connect_material_expressions(rough, "R", rmul, "A")
    MEL.connect_material_expressions(rs, "", rmul, "B")
    MEL.connect_material_property(rmul, "", unreal.MaterialProperty.MP_ROUGHNESS)
    metal = _param(m, unreal.MaterialExpressionScalarParameter, "Metallic", -300, 760, default_value=0.0)
    MEL.connect_material_property(metal, "", unreal.MaterialProperty.MP_METALLIC)
    spec = _param(m, unreal.MaterialExpressionScalarParameter, "Specular", -300, 860, default_value=0.5)
    MEL.connect_material_property(spec, "", unreal.MaterialProperty.MP_SPECULAR)
    if foliage:
        m.set_editor_property("two_sided", True)
        m.set_editor_property("shading_model", unreal.MaterialShadingModel.MSM_TWO_SIDED_FOLIAGE)
        sss = _expr(m, unreal.MaterialExpressionMultiply, -300, 960)
        MEL.connect_material_expressions(albedo, "RGB", sss, "A")
        k = _expr(m, unreal.MaterialExpressionConstant, -450, 1000)
        k.set_editor_property("r", 0.6)
        MEL.connect_material_expressions(k, "", sss, "B")
        MEL.connect_material_property(sss, "", unreal.MaterialProperty.MP_SUBSURFACE_COLOR)
        gentle_sway(m)
    MEL.layout_material_expressions(m)
    MEL.recompile_material(m)
    save(path)
    return m


def gentle_sway(m):
    """Small ambient canopy animation, independent of the physical wind model."""
    t = _expr(m, unreal.MaterialExpressionTime, -800, 1200)
    sine = _expr(m, unreal.MaterialExpressionSine, -600, 1200)
    sine.set_editor_property("period", 3.5)
    MEL.connect_material_expressions(t, "", sine, "")
    direction = _expr(m, unreal.MaterialExpressionConstant3Vector, -600, 1350)
    direction.set_editor_property("constant", unreal.LinearColor(2.0, 0.8, 0.0, 1.0))
    result = _expr(m, unreal.MaterialExpressionMultiply, -350, 1200)
    MEL.connect_material_expressions(sine, "", result, "A")
    MEL.connect_material_expressions(direction, "", result, "B")
    MEL.connect_material_property(result, "", unreal.MaterialProperty.MP_WORLD_POSITION_OFFSET)


def _wind_wpo(m, mpc):
    """Sway = WindXY(cm/s) * 0.004 * (LocalZ / 100) * (0.6 + 0.4 * sin(2.1 t + phase)); phase from world X+Y."""
    wind = _expr(m, unreal.MaterialExpressionCollectionParameter, -1400, 1200)
    wind.set_editor_property("collection", mpc)
    wind.set_editor_property("parameter_name", "Wind")
    t = _expr(m, unreal.MaterialExpressionTime, -1400, 1350)
    wp = _expr(m, unreal.MaterialExpressionWorldPosition, -1400, 1450)
    wpx = _expr(m, unreal.MaterialExpressionComponentMask, -1250, 1450)
    wpx.set_editor_property("r", True)
    MEL.connect_material_expressions(wp, "", wpx, "")
    k = _expr(m, unreal.MaterialExpressionConstant, -1250, 1350)
    k.set_editor_property("r", 2.1)
    tk = _expr(m, unreal.MaterialExpressionMultiply, -1100, 1350)
    MEL.connect_material_expressions(t, "", tk, "A")
    MEL.connect_material_expressions(k, "", tk, "B")
    ph = _expr(m, unreal.MaterialExpressionMultiply, -1100, 1450)
    MEL.connect_material_expressions(wpx, "", ph, "A")
    kp = _expr(m, unreal.MaterialExpressionConstant, -1250, 1550)
    kp.set_editor_property("r", 0.0013)
    MEL.connect_material_expressions(kp, "", ph, "B")
    arg = _expr(m, unreal.MaterialExpressionAdd, -950, 1400)
    MEL.connect_material_expressions(tk, "", arg, "A")
    MEL.connect_material_expressions(ph, "", arg, "B")
    s = _expr(m, unreal.MaterialExpressionSine, -800, 1400)
    s.set_editor_property("period", 6.283185)
    MEL.connect_material_expressions(arg, "", s, "")
    s4 = _expr(m, unreal.MaterialExpressionMultiply, -650, 1400)
    MEL.connect_material_expressions(s, "", s4, "A")
    k4 = _expr(m, unreal.MaterialExpressionConstant, -800, 1500)
    k4.set_editor_property("r", 0.4)
    MEL.connect_material_expressions(k4, "", s4, "B")
    gain = _expr(m, unreal.MaterialExpressionAdd, -500, 1400)
    MEL.connect_material_expressions(s4, "", gain, "A")
    k6 = _expr(m, unreal.MaterialExpressionConstant, -650, 1500)
    k6.set_editor_property("r", 0.6)
    MEL.connect_material_expressions(k6, "", gain, "B")
    lp = _expr(m, unreal.MaterialExpressionLocalPosition, -1400, 1650)
    lz = _expr(m, unreal.MaterialExpressionComponentMask, -1250, 1650)
    lz.set_editor_property("b", True)
    MEL.connect_material_expressions(lp, "", lz, "")
    kz = _expr(m, unreal.MaterialExpressionConstant, -1250, 1750)
    # Unit crown mesh: local z 0..0.92 (actor-scaled later). 5 m/s (500 cm/s) wind -> ~15 cm sway at the top.
    kz.set_editor_property("r", 0.033)
    hz = _expr(m, unreal.MaterialExpressionMultiply, -1100, 1650)
    MEL.connect_material_expressions(lz, "", hz, "A")
    MEL.connect_material_expressions(kz, "", hz, "B")
    amp = _expr(m, unreal.MaterialExpressionMultiply, -350, 1500)
    MEL.connect_material_expressions(gain, "", amp, "A")
    MEL.connect_material_expressions(hz, "", amp, "B")
    # The runtime writes Wind = (x, y, 0, 0) cm/s, so an RGB mask gives the horizontal sway vector directly.
    w3 = _expr(m, unreal.MaterialExpressionComponentMask, -1250, 1200)
    for ch in ("r", "g", "b"):
        w3.set_editor_property(ch, True)
    MEL.connect_material_expressions(wind, "", w3, "")
    off = _expr(m, unreal.MaterialExpressionMultiply, -200, 1300)
    MEL.connect_material_expressions(w3, "", off, "A")
    MEL.connect_material_expressions(amp, "", off, "B")
    MEL.connect_material_property(off, "", unreal.MaterialProperty.MP_WORLD_POSITION_OFFSET)


def master_prop_blur(path):
    """Translucent rotor disc; opacity from custom primitive data [0] set per frame from rotor speed."""
    fresh(path)
    pkg, name = path.rsplit("/", 1)
    m = AT.create_asset(name, pkg, unreal.Material, unreal.MaterialFactoryNew())
    m.set_editor_property("blend_mode", unreal.BlendMode.BLEND_TRANSLUCENT)
    m.set_editor_property("two_sided", True)
    c = _expr(m, unreal.MaterialExpressionConstant3Vector, -400, 0)
    c.set_editor_property("constant", unreal.LinearColor(0.02, 0.02, 0.025, 1))
    MEL.connect_material_property(c, "", unreal.MaterialProperty.MP_BASE_COLOR)
    op = _param(m, unreal.MaterialExpressionScalarParameter, "Opacity", -400, 200, default_value=0.0)
    op.set_editor_property("use_custom_primitive_data", True)
    op.set_editor_property("primitive_data_index", 0)
    MEL.connect_material_property(op, "", unreal.MaterialProperty.MP_OPACITY)
    MEL.recompile_material(m)
    save(path)
    return m


def wind_collection(path):
    if EAL.does_asset_exist(path):
        return unreal.load_asset(path)
    pkg, name = path.rsplit("/", 1)
    mpc = AT.create_asset(name, pkg, unreal.MaterialParameterCollection, unreal.MaterialParameterCollectionFactoryNew())
    p = unreal.CollectionVectorParameter()
    p.set_editor_property("parameter_name", "Wind")
    p.set_editor_property("default_value", unreal.LinearColor(0, 0, 0, 0))
    mpc.set_editor_property("vector_parameters", [p])
    save(path)
    return mpc


# Unreal-view colour grade per surface (desaturate fraction, brightness). The procedural textures were
# tuned for the nav camera's optical flow (strong contrast/saturation); real grass, foliage and asphalt
# are duller. Visual only.
VIEW_GRADE = {"grass": (0.35, 0.62), "foliage": (0.25, 0.55), "trunk": (0.2, 0.7), "asphalt": (0.3, 0.75),
              "concrete": (0.2, 0.85), "brick": (0.15, 0.85), "pad": (0.2, 0.8)}


def material_instance(path, parent, tex, spec):
    fresh(path)
    pkg, name = path.rsplit("/", 1)
    mi = AT.create_asset(name, pkg, unreal.MaterialInstanceConstant, unreal.MaterialInstanceConstantFactoryNew())
    mi.set_editor_property("parent", parent)
    MEL.set_material_instance_texture_parameter_value(mi, "Albedo", tex["albedo"])
    MEL.set_material_instance_texture_parameter_value(mi, "Normal", tex["normal"])
    MEL.set_material_instance_texture_parameter_value(mi, "Roughness", tex["rough"])
    MEL.set_material_instance_scalar_parameter_value(mi, "Tiling", 1.0 / spec["tile_m"])
    MEL.set_material_instance_scalar_parameter_value(mi, "Metallic", spec["metallic"])
    MEL.set_material_instance_scalar_parameter_value(mi, "Specular", spec["specular"])
    kind = name[3:]
    desat, bright = VIEW_GRADE.get(kind, (0.1, 0.9))
    MEL.set_material_instance_scalar_parameter_value(mi, "Desaturate", desat)
    MEL.set_material_instance_scalar_parameter_value(mi, "Brightness", bright)
    MEL.update_material_instance(mi)
    save(path)
    return mi


# ---------------------------------------------------------------------------------- meshes
def _ccw(pts):
    a = sum(ax * by - bx * ay for (ax, ay), (bx, by) in zip(pts, pts[1:] + pts[:1]))
    return pts if a > 0 else list(reversed(pts))


def _triangulate(poly):
    """Ear clipping on a CCW polygon (math orientation in the given XY)."""
    idx = list(range(len(poly)))
    tris = []

    def cross(o, a, b):
        return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])

    def inside(p, a, b, c):
        return cross(a, b, p) >= 0 and cross(b, c, p) >= 0 and cross(c, a, p) >= 0

    guard = 0
    while len(idx) > 3 and guard < 10000:
        guard += 1
        for k in range(len(idx)):
            i0, i1, i2 = idx[k - 1], idx[k], idx[(k + 1) % len(idx)]
            a, b, c = poly[i0], poly[i1], poly[i2]
            if cross(a, b, c) <= 1e-9:
                continue
            if any(inside(poly[j], a, b, c) for j in idx if j not in (i0, i1, i2)):
                continue
            tris.append((i0, i1, i2))
            idx.pop(k)
            break
        else:
            break
    if len(idx) == 3:
        tris.append(tuple(idx))
    return tris


class Buffers:
    """Vertex/triangle lists in Unreal cm. Triangle winding: Unreal front faces are clockwise when viewed
    from the front in its left-handed frame, i.e. counter-clockwise in (X, Y) math orientation seen from
    -Z... handled empirically by `flip` below (verified by the render check)."""

    def __init__(self):
        self.v, self.n, self.uv, self.t = [], [], [], []

    def tri(self, pts, normal, uvs, flip, normals=None):
        base = len(self.v)
        for index,(p, uv) in enumerate(zip(pts, uvs)):
            self.v.append(p)
            self.n.append(normals[index] if normals is not None else normal)
            self.uv.append(uv)
        self.t.append((base, base + 2, base + 1) if flip else (base, base + 1, base + 2))

    def quad(self, a, b, c, d, normal, uvs, flip):
        self.tri((a, b, c), normal, (uvs[0], uvs[1], uvs[2]), flip)
        self.tri((a, c, d), normal, (uvs[0], uvs[2], uvs[3]), flip)


FLIP = bool(int(os.environ.get("SAARTHI_FLIP", "1")))


def prism_buffers(b, pts, base, top, roof=True, floor=False):
    pts = _ccw([tuple(p) for p in pts])
    u = 0.0
    for (ax, ay), (bx, by) in zip(pts, pts[1:] + pts[:1]):
        L = math.hypot(bx - ax, by - ay)
        if L < 1e-3:
            continue
        nrm = ((by - ay) / L, -(bx - ax) / L, 0.0)          # outward for CCW (math orientation)
        uvs = [(u / 100, -base / 100), ((u + L) / 100, -base / 100), ((u + L) / 100, -top / 100), (u / 100, -top / 100)]
        b.quad((ax, ay, base), (bx, by, base), (bx, by, top), (ax, ay, top), nrm, uvs, FLIP)
        u += L
    tris = _triangulate(pts)
    if roof:
        for t in tris:
            p3 = [pts[i] for i in t]
            b.tri([(x, y, top) for x, y in p3], (0, 0, 1), [(x / 100, y / 100) for x, y in p3], FLIP)
    if floor:
        for t in tris:
            p3 = [pts[i] for i in reversed(t)]
            b.tri([(x, y, base) for x, y in p3], (0, 0, -1), [(x / 100, y / 100) for x, y in p3], FLIP)


def ring(cx, cy, r, n):
    return [(cx + r * math.cos(2 * math.pi * k / n), cy + r * math.sin(2 * math.pi * k / n)) for k in range(n)]


def to_dynamic_mesh(b):
    mesh = unreal.DynamicMesh()
    buf = unreal.GeometryScriptSimpleMeshBuffers()
    buf.set_editor_property("vertices", [unreal.Vector(*p) for p in b.v])
    buf.set_editor_property("normals", [unreal.Vector(*n) for n in b.n])
    buf.set_editor_property("uv0", [unreal.Vector2D(*uv) for uv in b.uv])
    buf.set_editor_property("triangles", [unreal.IntVector(*t) for t in b.t])
    unreal.GeometryScript_MeshEdits.append_buffers_to_mesh(mesh, buf)
    return mesh


def save_mesh(mesh, path, material, nanite=False, collision=False):
    fresh(path)
    opts = unreal.GeometryScriptCreateNewStaticMeshAssetOptions()
    opts.set_editor_property("enable_recompute_normals", False)
    opts.set_editor_property("enable_recompute_tangents", True)
    opts.set_editor_property("enable_nanite", nanite)
    opts.set_editor_property("enable_collision", collision)
    lib = getattr(unreal, "GeometryScript_NewAssetUtils", None) or unreal.GeometryScript_AssetUtils
    sm, outcome = lib.create_new_static_mesh_asset_from_mesh(mesh, path, opts)
    if sm is None:
        raise RuntimeError(f"static mesh creation failed: {path} ({outcome})")
    sm.set_material(0, material)
    if collision:
        body = sm.get_editor_property("body_setup")
        body.set_editor_property("collision_trace_flag", unreal.CollisionTraceFlag.CTF_USE_COMPLEX_AS_SIMPLE)
    save(path)
    return sm


def unit_mesh(kind, path, material):
    """Unit primitives instanced for cylinders: trunk/pole = 1 cm radius x 1 cm tall cylinder;
    crown = perturbed ellipsoid inscribed in a unit cylinder (stays inside the physics volume)."""
    b = Buffers()
    if kind == "crown":
        # Lumpy ellipsoid, pivot at the crown base: radial factor 0.86-0.98 (< 1) and z in [0.02, 0.98], so the
        # visible crown always lies inside the unit physics cylinder it is scaled to.
        rings, segs = 16, 28

        def pt(i, j):
            th, ph = math.pi * i / rings, 2 * math.pi * j / segs
            lump = 0.92 + 0.04 * math.sin(3 * ph + 1.3) * math.sin(2 * th) + 0.02 * math.sin(7 * ph + 5 * th)
            n = (math.sin(th) * math.cos(ph), math.sin(th) * math.sin(ph), math.cos(th))
            return (n[0] * lump, n[1] * lump, 0.5 + 0.48 * n[2] * lump / 0.98), n
        for i in range(rings):
            for j in range(segs):
                (a, na), (bq, nb), (c, nc), (d, nd) = pt(i, j), pt(i + 1, j), pt(i + 1, j + 1), pt(i, j + 1)
                uv = lambda q: (math.atan2(q[1], q[0]) * 1.5, q[2] * 3.0)
                for tri in ((a, bq, c, na), (a, c, d, na)):
                    p3 = tri[:3]
                    cx, cy, cz = (sum(q[k] for q in p3) / 3 for k in range(3))
                    L = math.sqrt(cx * cx + cy * cy + (cz - 0.5) ** 2) or 1.0
                    # theta runs top -> bottom, so this vertex order is the reverse of the prism walls'
                    b.tri([p3[0], p3[2], p3[1]], (cx / L, cy / L, (cz - 0.5) / L), [uv(p3[0]), uv(p3[2]), uv(p3[1])], FLIP)
    else:
        segs = 20
        rg = ring(0.0, 0.0, 1.0, segs)
        for k in range(segs):
            (ax, ay), (bx, by) = rg[k], rg[(k + 1) % segs]
            mid = 2 * math.pi * (k + 0.5) / segs
            u0, u1 = 2.0 * k / segs, 2.0 * (k + 1) / segs
            b.quad((ax, ay, 0), (bx, by, 0), (bx, by, 1), (ax, ay, 1), (math.cos(mid), math.sin(mid), 0),
                   [(u0, 0), (u1, 0), (u1, -1.5), (u0, -1.5)], FLIP)
            b.tri([(0, 0, 1), (ax, ay, 1), (bx, by, 1)], (0, 0, 1), [(0, 0), (ax, ay), (bx, by)], FLIP)
            b.tri([(0, 0, 0), (bx, by, 0), (ax, ay, 0)], (0, 0, -1), [(0, 0), (bx, by), (ax, ay)], FLIP)
    return save_mesh(to_dynamic_mesh(b), path, material, collision=True)


# ---------------------------------------------------------------------------------- level
def spawn_mesh(eas, sm, loc, label, scale=None, folder=None, rot=None):
    a = eas.spawn_actor_from_object(sm, unreal.Vector(*loc), rot or unreal.Rotator(0, 0, 0))
    a.set_actor_label(label)
    if scale is not None:
        a.set_actor_scale3d(unreal.Vector(*scale))
    if folder:
        a.set_folder_path(folder)
    return a


def lighting(eas, manifest):
    indoor = manifest["indoor"]
    sun = eas.spawn_actor_from_class(unreal.DirectionalLight, unreal.Vector(0, 0, 50000))
    sun.set_actor_label("Sun")
    sun.tags = ["saarthi_sun"]
    lc = sun.light_component
    lc.set_mobility(unreal.ComponentMobility.MOVABLE)
    lc.set_atmosphere_sun_light(True)
    lc.set_intensity(10.0 if not indoor else 1.5)          # lux, with extended luminance range: tuned in render check
    lc.set_editor_property("light_source_angle", 0.5357)   # angular diameter of the sun, degrees
    lc.set_editor_property("dynamic_shadow_distance_movable_light", 30000.0)
    lc.set_light_color(unreal.LinearColor(1.0, 0.96, 0.9, 1.0))
    # NB: unreal.Rotator's positional order is (roll, pitch, yaw); always use keywords.
    sun.set_actor_rotation(unreal.Rotator(roll=0.0, pitch=-45.0, yaw=135.0), False)
    sky = eas.spawn_actor_from_class(unreal.SkyAtmosphere, unreal.Vector(0, 0, 0))
    sky.set_actor_label("SkyAtmosphere")
    sky.tags = ["saarthi_sky"]
    sl = eas.spawn_actor_from_class(unreal.SkyLight, unreal.Vector(0, 0, 0))
    sl.set_actor_label("SkyLight")
    slc = sl.light_component
    slc.set_mobility(unreal.ComponentMobility.MOVABLE)
    slc.set_editor_property("real_time_capture", True)
    fog = eas.spawn_actor_from_class(unreal.ExponentialHeightFog, unreal.Vector(0, 0, 0))
    fog.set_actor_label("HeightFog")
    fog.tags = ["saarthi_fog"]
    fc = fog.component
    fc.set_editor_property("fog_density", 0.02)
    fc.set_editor_property("fog_height_falloff", 0.2)
    fc.set_editor_property("enable_volumetric_fog", True)
    fc.set_editor_property("volumetric_fog_extinction_scale", 0.6)
    if not indoor:
        cloud = eas.spawn_actor_from_class(unreal.VolumetricCloud, unreal.Vector(0, 0, 0))
        cloud.set_actor_label("VolumetricCloud")
        cloud.tags = ["saarthi_cloud"]
        cm = unreal.load_asset("/Engine/EngineSky/VolumetricClouds/m_SimpleVolumetricCloud_Inst")
        if cm is not None:
            cloud.get_component_by_class(unreal.VolumetricCloudComponent).set_material(cm)
        else:
            REPORT["warnings"].append("volumetric cloud material not found")
    pp = eas.spawn_actor_from_class(unreal.PostProcessVolume, unreal.Vector(0, 0, 0))
    pp.set_actor_label("PostProcess")
    pp.set_editor_property("unbound", True)
    s = pp.settings
    for k, v in (("override_auto_exposure_method", True), ("auto_exposure_method", unreal.AutoExposureMethod.AEM_HISTOGRAM),
                 ("override_auto_exposure_min_brightness", True), ("auto_exposure_min_brightness", -2.0),
                 ("override_auto_exposure_max_brightness", True), ("auto_exposure_max_brightness", 16.0),
                 ("override_auto_exposure_bias", True), ("auto_exposure_bias", 0.0),
                 ("override_motion_blur_amount", True), ("motion_blur_amount", 0.0),
                 ("override_lumen_final_gather_quality", True), ("lumen_final_gather_quality", 1.0),
                 ("override_lumen_scene_lighting_quality", True), ("lumen_scene_lighting_quality", 1.0),
                 ("override_ambient_occlusion_intensity", True), ("ambient_occlusion_intensity", 0.5),
                 ("override_bloom_intensity", True), ("bloom_intensity", 0.4)):
        try:
            s.set_editor_property(k, v)
        except Exception as e:
            REPORT["warnings"].append(f"post-process {k}: {e}")
    pp.set_editor_property("settings", s)
    if indoor:
        for i, (x, y) in enumerate(((-12, -6), (0, -6), (12, -6), (-12, 6), (0, 6), (12, 6))):
            lamp = eas.spawn_actor_from_class(unreal.RectLight, unreal.Vector(y * 100, x * 100, 680))
            lamp.set_actor_rotation(unreal.Rotator(roll=0.0, pitch=-90.0, yaw=0.0), False)
            lamp.set_actor_label(f"CeilingLamp{i}")
            lamp.light_component.set_intensity(60.0)
            lamp.light_component.set_editor_property("source_width", 120.0)
            lamp.light_component.set_editor_property("source_height", 60.0)


def import_drone(glb, dest):
    t = unreal.AssetImportTask()
    t.filename, t.destination_path = glb, dest
    t.automated, t.replace_existing, t.save = True, True, True
    AT.import_asset_tasks([t])
    meshes = {}
    for p in t.imported_object_paths:
        a = unreal.load_asset(str(p))
        if isinstance(a, unreal.StaticMesh):
            meshes[a.get_name()] = a
    return meshes


def _axis_frame(meshes):
    """Infer the imported drone axes from two known parts: FPV camera (forward, slightly down) and
    parachute pod (aft, up). Returns rotator that maps imported axes to actor X fwd / Z up."""
    def centre(name):
        bb = meshes[name].get_bounding_box()
        return [(bb.min.x + bb.max.x) / 2, (bb.min.y + bb.max.y) / 2, (bb.min.z + bb.max.z) / 2]
    cam, pod = centre("camera_fpv"), centre("parachute_pod")
    REPORT["drone_camera_centre_cm"], REPORT["drone_pod_centre_cm"] = cam, pod
    f_axis = max(range(3), key=lambda i: abs(cam[i]))
    u_axis = max((i for i in range(3) if i != f_axis), key=lambda i: abs(pod[i]))
    return f_axis, math.copysign(1, cam[f_axis]), u_axis, math.copysign(1, pod[u_axis])


def build_drone(eas, meshes, manifest, prop_mesh, disc_mesh, blur_mat):
    """Root (empty-mesh StaticMeshActor) + attached parts. Props are separate meshes with hub pivots so
    the runtime can spin them; the glTF props (pivot at the airframe origin) are not used."""
    root = eas.spawn_actor_from_class(unreal.StaticMeshActor, unreal.Vector(0, 0, 0))
    root.set_actor_label("SaarthiDrone")
    root.tags = ["saarthi_drone"]
    root.static_mesh_component.set_mobility(unreal.ComponentMobility.MOVABLE)
    # A hidden, simple collision proxy is the sole simulated rigid body. Render parts
    # remain attached and non-colliding; Chaos gravity/contact acts on this root.
    proxy = Buffers()
    prism_buffers(proxy, [(-25,-25),(25,-25),(25,25),(-25,25)], -20, 20, roof=True, floor=True)
    sm = save_mesh(to_dynamic_mesh(proxy), f"{ROOT}/Drone/SM_ChaosBody", prop_mesh.get_material(0))
    unreal.get_editor_subsystem(unreal.StaticMeshEditorSubsystem).add_simple_collisions(sm, unreal.ScriptCollisionShapeType.BOX)
    save(f"{ROOT}/Drone/SM_ChaosBody")
    root.static_mesh_component.set_static_mesh(sm)
    root.static_mesh_component.set_visibility(False, False)
    root.static_mesh_component.set_collision_profile_name("NoCollision")  # runtime opts into Chaos
    root.tags = ["saarthi_drone", "saarthi_chaos_ready"]
    required = ("set_simulate_physics", "get_inertia_tensor", "add_force", "add_torque_in_radians",
                "get_physics_linear_velocity", "get_physics_angular_velocity_in_radians",
                "set_physics_angular_velocity_in_radians", "set_mass_override_in_kg", "is_simulating_physics")
    missing = [name for name in required if not hasattr(root.static_mesh_component, name)]
    if missing:
        raise RuntimeError(f"installed Unreal Python API lacks Chaos methods: {missing}")
    REPORT["chaos_asset"] = {"simple_collision_count": unreal.get_editor_subsystem(
        unreal.StaticMeshEditorSubsystem).get_simple_collision_count(sm), "runtime_api_present": True}
    if REPORT["chaos_asset"]["simple_collision_count"] < 1:
        raise RuntimeError("drone has no simple Chaos collision")
    f_axis, f_sign, u_axis, u_sign = _axis_frame(meshes)
    REPORT["drone_axes"] = [f_axis, f_sign, u_axis, u_sign]
    # Build the rotation that takes imported basis to actor basis (X fwd, Z up) from axis indices.
    basis = [None, None, None]
    basis[f_axis] = ("x", f_sign)
    basis[u_axis] = ("z", u_sign)
    r_axis = 3 - f_axis - u_axis
    # Left-handed actor frame: Y = Z x X in Unreal (right). Determine sign via determinant of the mapping.
    m = [[0.0] * 3 for _ in range(3)]
    m[0][f_axis], m[2][u_axis] = f_sign, u_sign
    det_sign = 1.0
    for s in (1.0, -1.0):
        m[1][r_axis] = s
        det = (m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1]) - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0])
               + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0]))
        if det > 0:
            det_sign = s
            break
    m[1][r_axis] = det_sign
    REPORT["drone_axis_matrix"] = m
    parts = unreal.Actor
    for name, sm in sorted(meshes.items()):
        if name.startswith("prop_"):
            continue
        a = eas.spawn_actor_from_object(sm, unreal.Vector(0, 0, 0))
        a.set_actor_label(f"drone_{name}")
        a.static_mesh_component.set_mobility(unreal.ComponentMobility.MOVABLE)
        a.static_mesh_component.set_cast_shadow(True)
        a.static_mesh_component.set_collision_profile_name("NoCollision")
        a.attach_to_actor(root, "", unreal.AttachmentRule.KEEP_RELATIVE, unreal.AttachmentRule.KEEP_RELATIVE,
                          unreal.AttachmentRule.KEEP_RELATIVE, False)
        a.set_actor_relative_rotation(_matrix_to_rotator(m), False, False)
        a.tags = ["saarthi_drone_part"]
    for i, r in enumerate(manifest["rotors"]):
        x, y, z = r["x"] * 100, r["y"] * 100, -r["z_hub"] * 100      # FRD -> actor (Z up)
        for mesh, tag, label in ((prop_mesh, f"saarthi_prop_{i}", f"prop_{i}"), (disc_mesh, f"saarthi_disc_{i}", f"disc_{i}")):
            a = eas.spawn_actor_from_object(mesh, unreal.Vector(0, 0, 0))
            a.set_actor_label(label)
            a.static_mesh_component.set_mobility(unreal.ComponentMobility.MOVABLE)
            a.static_mesh_component.set_collision_profile_name("NoCollision")
            a.attach_to_actor(root, "", unreal.AttachmentRule.KEEP_RELATIVE, unreal.AttachmentRule.KEEP_RELATIVE,
                              unreal.AttachmentRule.KEEP_RELATIVE, False)
            a.set_actor_relative_location(unreal.Vector(x, y, z), False, False)
            a.tags = [tag, f"dir_{int(r['direction'])}"]
            if mesh is disc_mesh:
                a.static_mesh_component.set_material(0, blur_mat)
                a.static_mesh_component.set_cast_shadow(False)
    return root


def _matrix_to_rotator(m):
    """Rotation matrix rows (actor axes in imported coords) -> Rotator via Unreal's own Matrix helpers."""
    xa = unreal.Vector(m[0][0], m[0][1], m[0][2])
    za = unreal.Vector(m[2][0], m[2][1], m[2][2])
    # Imported -> actor rotation is the inverse (transpose) of rows-as-axes; express via MakeRotFromXZ on columns.
    xc = unreal.Vector(m[0][0], m[1][0], m[2][0])
    zc = unreal.Vector(m[0][2], m[1][2], m[2][2])
    del xa, za
    return unreal.MathLibrary.make_rot_from_xz(xc, zc)


def cameras(eas):
    chase = eas.spawn_actor_from_class(unreal.CameraActor, unreal.Vector(-800, 0, 400))
    chase.set_actor_label("ChaseCamera")
    chase.tags = ["saarthi_cam_chase"]
    chase.camera_component.set_editor_property("field_of_view", 75.0)
    chase.camera_component.set_editor_property("constrain_aspect_ratio", False)
    fpv = eas.spawn_actor_from_class(unreal.CameraActor, unreal.Vector(0, 0, 0))
    fpv.set_actor_label("FpvCamera")
    fpv.tags = ["saarthi_cam_fpv"]
    fpv.camera_component.set_editor_property("field_of_view", 95.0)
    fpv.camera_component.set_editor_property("constrain_aspect_ratio", False)


def detail_material(path, color, roughness, metallic, water=False):
    fresh(path)
    pkg, name = path.rsplit("/", 1)
    mat = AT.create_asset(name, pkg, unreal.Material, unreal.MaterialFactoryNew())
    color_node = _expr(mat, unreal.MaterialExpressionConstant3Vector, -400, 0)
    color_node.set_editor_property("constant", unreal.LinearColor(*color, 1))
    MEL.connect_material_property(color_node, "", unreal.MaterialProperty.MP_BASE_COLOR)
    for prop, value, y in ((unreal.MaterialProperty.MP_ROUGHNESS, roughness, 140),
                           (unreal.MaterialProperty.MP_METALLIC, metallic, 280)):
        node = _expr(mat, unreal.MaterialExpressionConstant, -400, y)
        node.set_editor_property("r", value)
        MEL.connect_material_property(node, "", prop)
    if water:
        # Two crossing travelling waves feed tangent-space normal XY; the water
        # is a rendered surface, with no buoyancy or fluid dynamics claim.
        wp = _expr(mat, unreal.MaterialExpressionWorldPosition, -1100, 500)
        clock = _expr(mat, unreal.MaterialExpressionTime, -1100, 750)
        waves = []
        for index, component in enumerate(("r", "g")):
            mask = _expr(mat, unreal.MaterialExpressionComponentMask, -950, 500+index*200)
            mask.set_editor_property(component, True)
            MEL.connect_material_expressions(wp, "", mask, "")
            scale = _expr(mat, unreal.MaterialExpressionMultiply, -800, 500+index*200)
            scale.set_editor_property("const_b", .008 if index == 0 else .011)
            MEL.connect_material_expressions(mask, "", scale, "A")
            add = _expr(mat, unreal.MaterialExpressionAdd, -650, 500+index*200)
            MEL.connect_material_expressions(scale, "", add, "A")
            MEL.connect_material_expressions(clock, "", add, "B")
            wave = _expr(mat, unreal.MaterialExpressionSine, -500, 500+index*200)
            MEL.connect_material_expressions(add, "", wave, "")
            amp = _expr(mat, unreal.MaterialExpressionMultiply, -350, 500+index*200)
            amp.set_editor_property("const_b", .12)
            MEL.connect_material_expressions(wave, "", amp, "A")
            waves.append(amp)
        xy = _expr(mat, unreal.MaterialExpressionAppendVector, -150, 500)
        for wave, pin in zip(waves, ("A", "B")):
            MEL.connect_material_expressions(wave, "", xy, pin)
        normal = _expr(mat, unreal.MaterialExpressionDeriveNormalZ, 0, 500)
        MEL.connect_material_expressions(xy, "", normal, "")
        MEL.connect_material_property(normal, "", unreal.MaterialProperty.MP_NORMAL)
    MEL.recompile_material(mat)
    save(path)
    return mat


def build_scenery(eas, manifest, wroot, mats):
    detail = manifest.get("scenery")
    if not detail:
        raise RuntimeError("old scene manifest: regenerate with ue_build.py")
    grouped = {}
    for item in detail["boxes"]:
        x,y,z = item["center"]
        sx,sy,sz = item["size"]
        angle = math.radians(item["yaw"])
        ca,sa = math.cos(angle), math.sin(angle)
        points = [(x+ca*a-sa*b, y+sa*a+ca*b) for a,b in
                  ((-sx/2,-sy/2),(sx/2,-sy/2),(sx/2,sy/2),(-sx/2,sy/2))]
        buf = grouped.setdefault(item["kind"], Buffers())
        prism_buffers(buf, points, z-sz/2, z+sz/2, roof=True, floor=True)
    for kind, buf in grouped.items():
        color, rough, metal = detail["palette"][kind]
        mat = detail_material(f"{wroot}/Materials/M_detail_{kind}", color, rough, metal, water=kind == "water")
        mesh = save_mesh(to_dynamic_mesh(buf), f"{wroot}/Meshes/SM_detail_{kind}", mat,
                         collision=kind not in ("water",), nanite=False)
        spawn_mesh(eas, mesh, (0,0,0), f"Detail_{kind}", folder="World/Detail")
    # The canopy is a set of individual leaf silhouettes with a two-sided material.
    leaves = Buffers()
    for a,b,c in detail["leaf_triangles"]:
        u,v = [b[i]-a[i] for i in range(3)], [c[i]-a[i] for i in range(3)]
        n = (u[1]*v[2]-u[2]*v[1],u[2]*v[0]-u[0]*v[2],u[0]*v[1]-u[1]*v[0])
        length = math.sqrt(sum(t*t for t in n)) or 1
        leaves.tri((a,b,c), tuple(t/length for t in n), ((0,0),(0,1),(1,1)), FLIP)
    if "foliage" in mats:
        mesh = save_mesh(to_dynamic_mesh(leaves), f"{wroot}/Meshes/SM_leaf_canopy", mats["foliage"])
        for solid in manifest["solids"]:
            if solid.get("material") != "foliage":
                continue
            x,y = solid["center"]
            r,h = solid["radius_cm"], solid["top_cm"]-solid["base_cm"]
            spawn_mesh(eas, mesh, (x,y,solid["base_cm"]), f"Leaves_{solid['name']}",
                       scale=(r,r,h), folder="World/Vegetation")
    REPORT["scenery"] = {"version": detail["version"], "style": detail["style"],
                         "detail_objects": len(detail["boxes"]), "batches": len(grouped)}
    step(f"{len(detail['boxes'])} architectural / streetscape details in {len(grouped)} batches")


def build(manifest_path):
    m = json.load(open(manifest_path, encoding="utf-8"))
    world = m["world"]
    wroot = f"{ROOT}/{world}"
    step(f"world {world}: {len(m['solids'])} solids, {len(m['surfaces'])} surfaces")
    les = unreal.get_editor_subsystem(unreal.LevelEditorSubsystem)
    eas = unreal.get_editor_subsystem(unreal.EditorActorSubsystem)
    mpc = wind_collection(f"{ROOT}/Materials/MPC_SaarthiWind")
    # Masters are shared by every world: never delete one that other worlds' instances depend on.
    # Changing a master graph = bump MATERIAL_VERSION (new asset names) and rebuild all worlds.
    v = MATERIAL_VERSION
    surf = shared(f"{ROOT}/Materials/M_SaarthiSurface_v{v}", lambda p: master_surface(p))
    foliage = shared(f"{ROOT}/Materials/M_SaarthiFoliage_v{v}", lambda p: master_surface(p, foliage=True, wind_mpc=mpc))
    blur = shared(f"{ROOT}/Materials/M_PropBlur_v{v}", master_prop_blur)
    for p in (f"{ROOT}/Materials/M_SaarthiSurface_v{v}", f"{ROOT}/Materials/M_SaarthiFoliage_v{v}"):
        REPORT.setdefault("materials", []).append(p)
    step("master materials compiled")
    mats = {}
    for kind, spec in m["materials"].items():
        tex = {k: import_texture(p, f"{wroot}/Textures", k) for k, p in spec["textures"].items()}
        mats[kind] = material_instance(f"{wroot}/Materials/MI_{kind}", foliage if kind == "foliage" else surf, tex, spec)
    step(f"{len(mats)} material instances")
    level = f"{ROOT}/Maps/Saarthi_{world}"
    if EAL.does_asset_exist(level):
        EAL.delete_asset(level)
    les.new_level(level)
    # ground
    g = m["ground"]
    e = g["half_size_cm"]
    east_edge = 5000 if world == "coastal" else e
    b = Buffers()
    b.quad((-e, -e, 0), (e, -e, 0), (e, east_edge, 0), (-e, east_edge, 0), (0, 0, 1),
           [(-e / 100, e / 100), (e / 100, e / 100), (e / 100, -e / 100), (-e / 100, -e / 100)], FLIP)
    gm = save_mesh(to_dynamic_mesh(b), f"{wroot}/Meshes/SM_ground", mats[g["material"]], collision=True)
    spawn_mesh(eas, gm, (0, 0, 0), "Ground", folder="World")
    if m.get("terrain"):
        t = m["terrain"]
        heights, spacing = t["heights"], t["spacing"]
        # Match the simulation's a-b-c / a-c-d diagonal exactly, then swap ENU axes.
        # 16-row chunks keep collision meshes and culling bounded.
        terrain_triangles = 0
        for row in range(0,len(heights)-1,16):
            bk = Buffers()
            for j in range(row,min(row+16,len(heights)-1)):
                for i in range(len(heights[0])-1):
                    def point(dx,dy):
                        return ((t["y0"]+(j+dy)*spacing)*100,
                                (t["x0"]+(i+dx)*spacing)*100,heights[j+dy][i+dx]*100)
                    a,b,c,d = point(0,0),point(1,0),point(1,1),point(0,1)
                    grid = t["normals_enu"]
                    def shade(dx,dy):
                        nx,ny,nz = grid[j+dy][i+dx]
                        return (ny,nx,nz)
                    na,nb,nc,nd = shade(0,0),shade(1,0),shade(1,1),shade(0,1)
                    for tri,ns in zip(((a,c,b),(a,d,c)),((na,nc,nb),(na,nd,nc))):
                        if max(p[2] for p in tri) <= 0:
                            continue  # avoid coplanar faces over the flat ground
                        u,v = ([tri[1][k]-tri[0][k] for k in range(3)], [tri[2][k]-tri[0][k] for k in range(3)])
                        n = (u[1]*v[2]-u[2]*v[1],u[2]*v[0]-u[0]*v[2],u[0]*v[1]-u[1]*v[0])
                        length = math.sqrt(sum(q*q for q in n))
                        bk.tri(tri,tuple(q/length for q in n),[(p[1]/100,p[0]/100) for p in tri],FLIP,normals=ns)
                        terrain_triangles += 1
            sm = save_mesh(to_dynamic_mesh(bk),f"{wroot}/Meshes/SM_terrain_{row}",mats[t["material"]],collision=True)
            spawn_mesh(eas,sm,(0,0,0),f"Terrain_{row}",folder="World/Terrain")
        REPORT["terrain_triangles"] = terrain_triangles
        step(f"shared terrain: {terrain_triangles} triangles, {spacing} metre samples")
    # flat surfaces grouped by material
    by_kind = {}
    for s in m["surfaces"]:
        bk = by_kind.setdefault(s["kind"], Buffers())
        z = s["z_cm"]
        if s["type"] == "polyline":
            pts, w = s["points"], s["width_cm"] / 2
            for (ax, ay), (bx, by) in zip(pts, pts[1:]):
                L = math.hypot(bx - ax, by - ay)
                nx, ny = -(by - ay) / L * w, (bx - ax) / L * w
                bk.quad((ax - nx, ay - ny, z), (bx - nx, by - ny, z), (bx + nx, by + ny, z), (ax + nx, ay + ny, z), (0, 0, 1),
                        [(0, 0), (L / 100, 0), (L / 100, 2 * w / 100), (0, 2 * w / 100)], FLIP)
        else:
            pts = _ccw([tuple(p) for p in s["points"]])
            for t in _triangulate(pts):
                p3 = [pts[i] for i in t]
                bk.tri([(x, y, z) for x, y in p3], (0, 0, 1), [(x / 100, y / 100) for x, y in p3], FLIP)
    for kind, bk in by_kind.items():
        sm = save_mesh(to_dynamic_mesh(bk), f"{wroot}/Meshes/SM_surface_{kind}", mats[kind])
        spawn_mesh(eas, sm, (0, 0, 0), f"Surface_{kind}", folder="World/Surfaces")
    # solids: prisms batched per material into chunks (keeps distance fields per-building-group sensible)
    prisms, cyls = {}, []
    for s in m["solids"]:
        if s["type"] == "prism":
            prisms.setdefault(s["material"], []).append(s)
        else:
            cyls.append(s)
    count = 0
    for kind, items in prisms.items():
        for chunk_i in range(0, len(items), 8):
            bk = Buffers()
            for s in items[chunk_i:chunk_i + 8]:
                prism_buffers(bk, s["points"], s["base_cm"], s["top_cm"], roof=True, floor=s["base_cm"] > 0)
                count += 1
            sm = save_mesh(to_dynamic_mesh(bk), f"{wroot}/Meshes/SM_{kind}_{chunk_i // 8}", mats[kind], collision=True)
            spawn_mesh(eas, sm, (0, 0, 0), f"{kind}_{chunk_i // 8}", folder="World/Structures")
    unit_cyl = {}
    for s in cyls:
        kind = s["material"]
        shape = "crown" if kind == "foliage" else "cyl"
        key = (shape, kind)
        if key not in unit_cyl:
            unit_cyl[key] = unit_mesh(shape, f"{wroot}/Meshes/SM_unit_{shape}_{kind}", mats[kind])
        r, h = s["radius_cm"], s["top_cm"] - s["base_cm"]
        cx, cy = s["center"]
        if shape == "crown":
            scale = (r, r, h)                      # unit crown: radius 0.92, height 0.92 -> inside the cylinder
        else:
            scale = (r, r, h)
        actor = spawn_mesh(eas, unit_cyl[key], (cx, cy, s["base_cm"]), s["name"], scale=scale,
                           folder="World/Vegetation" if kind in ("foliage", "trunk") else "World/Structures")
        if shape == "crown":
            actor.static_mesh_component.set_visibility(False, False)  # collision proxy only
        count += 1
    step(f"{count} solids placed")
    build_scenery(eas, m, wroot, mats)
    lighting(eas, m)
    step("lighting, atmosphere, clouds, fog, post-process")
    glb = m.get("drone_glb")
    if glb and os.path.exists(glb):
        def drone():
            meshes = import_drone(glb, f"{ROOT}/Drone")
            b = Buffers()
            pr = m["prop_radius_m"] * 100
            prism_buffers(b, [(-pr, -1.6), (pr, -1.6), (pr, 1.6), (-pr, 1.6)], -0.25, 0.25, roof=True, floor=True)
            carbon = unreal.load_asset(f"{ROOT}/Drone/tarot650/Materials/carbon_fibre") or surf
            prop = save_mesh(to_dynamic_mesh(b), f"{ROOT}/Drone/SM_prop_blade", carbon)
            disc_b = Buffers()
            rg = ring(0.0, 0.0, pr, 40)
            for k in range(40):
                (ax, ay), (bx, by) = rg[k], rg[(k + 1) % 40]
                disc_b.tri([(0, 0, 0), (ax, ay, 0), (bx, by, 0)], (0, 0, 1), [(0, 0), (0, 1), (1, 1)], FLIP)
            disc = save_mesh(to_dynamic_mesh(disc_b), f"{ROOT}/Drone/SM_prop_disc", blur)
            build_drone(eas, meshes, m, prop, disc, blur)
            step(f"drone: {len(meshes)} imported parts + {len(m['rotors'])} rotors")
        drone()
    else:
        raise RuntimeError("drone glb missing: run tools/blender/build_tarot_model.py")
    cameras(eas)
    if world == "foothills":
        import saarthi_world_editor
        saarthi_world_editor.create_zone()
        saarthi_world_editor.install()
        saarthi_world_editor.focus()
        # Export to the generated build folder only; preserve the user's saved scenario.
        path = saarthi_world_editor.export_scenario(os.path.join(os.path.dirname(manifest_path),"scenario.json"))
        REPORT["native_scenario"] = str(path)
        REPORT["data_source"] = "ORIGINAL_OFFLINE_PROCEDURAL"
        REPORT["flight_started"] = False

    def game_mode():
        ws = unreal.EditorLevelLibrary.get_editor_world().get_world_settings()
        ws.set_editor_property("default_game_mode", unreal.GameModeBase)
    guarded("game mode", game_mode)
    les.save_current_level()
    EAL.save_directory(ROOT, only_if_is_dirty=True, recursive=True)
    REPORT["level"] = level
    step("saved")


if __name__ == "__main__" or True:
    try:
        build(os.environ["SAARTHI_MANIFEST"])
        REPORT["ok"] = True
    except Exception:
        REPORT["ok"] = False
        REPORT["error"] = traceback.format_exc()
    with open(os.environ["SAARTHI_RESULT"], "w", encoding="utf-8") as fh:
        json.dump(REPORT, fh, indent=1)
    if os.environ.get("SAARTHI_QUIT", "1") == "1":
        unreal.SystemLibrary.quit_editor()
