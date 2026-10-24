"""Pure texture/geometry and offline USD checks; never starts Kit."""
import math

import pytest

from saarthi.sim.visual_assets import box_mesh, canopy_mesh, png_rgb, texture_maps


def test_texture_assets_are_repeatable_and_decodable():
    from PIL import Image
    import io
    first = texture_maps("brick", 32)
    assert first == texture_maps("brick", 32)
    assert set(first) == {"albedo", "roughness", "normal"}
    for data in first.values():
        image = Image.open(io.BytesIO(data))
        image.load()
        assert image.size == (32,32) and image.mode == "RGB"
    normal = Image.open(io.BytesIO(first["normal"]))
    assert normal.getextrema()[2][0] > 240  # shallow, outward tangent-space normals


def test_texture_profiles_and_invalid_requests():
    from saarthi.sim.visual_assets import SURFACES
    assert len({texture_maps(name,16)["albedo"] for name in SURFACES}) == len(SURFACES)
    with pytest.raises(ValueError):
        texture_maps("unknown")
    with pytest.raises(ValueError):
        png_rgb(2,2,b"invalid")


def test_box_winding_and_physical_texture_scale():
    points, counts, indices, normals, uv = box_mesh((2,4,6), (20,40,60), tile_m=2)
    assert len(points) == len(indices) == len(normals) == len(uv) == 24
    assert counts == [4] * 6
    for face in range(6):
        a,b,c = points[face*4:face*4+3]
        ab = [q-p for p,q in zip(a,b)]
        ac = [q-p for p,q in zip(a,c)]
        cross = (ab[1]*ac[2]-ab[2]*ac[1], ab[2]*ac[0]-ab[0]*ac[2], ab[0]*ac[1]-ab[1]*ac[0])
        assert sum(x*y for x,y in zip(cross,normals[face*4])) > 0
    assert max(u for u,v in uv) == 20
    assert max(v for u,v in uv) == 30
    with pytest.raises(ValueError):
        box_mesh((1,0,1))


def test_broadleaf_canopy_is_small_repeatable_and_seeded():
    assert canopy_mesh(29) == canopy_mesh(29)
    assert canopy_mesh(29) != canopy_mesh(30)
    points, counts, indices, normals = canopy_mesh(29)
    assert len(points) == len(normals) == 108
    assert len(counts) == 96 and max(indices) < len(points)
    assert all(math.isfinite(v) for p in points for v in p)


def test_leaf_silhouettes_have_valid_topology_and_color_channels():
    from saarthi.sim.visual_assets import foliage_mesh
    geometry = foliage_mesh(29)
    assert geometry == foliage_mesh(29)
    points, counts, indices, normals, uv, colors = geometry
    assert len(points) == len(normals) == len(colors) == 828
    assert len(counts) == 276 and max(indices) < len(points)
    assert all(0 <= c <= 1 for color in colors for c in color)


@pytest.mark.parametrize("yaw", [-180,-18,0,90,180])
def test_shape_quaternion_rotates_about_vertical_in_xyzw_order(yaw):
    pytest.importorskip("pxr")
    from pxr import Gf
    from saarthi.sim.visual_assets import yaw_xyzw
    x,y,z,w = yaw_xyzw(yaw)
    rotated = Gf.Rotation(Gf.Quatd(w,Gf.Vec3d(x,y,z))).TransformDir(Gf.Vec3d(1,0,0))
    assert tuple(rotated) == pytest.approx((math.cos(math.radians(yaw)), math.sin(math.radians(yaw)),0))


def test_usd_presentation_preserves_physics_and_reuses_assets(tmp_path, monkeypatch):
    pytest.importorskip("pxr")
    from pxr import Gf, Usd, UsdGeom, UsdPhysics, UsdShade
    from saarthi.geospatial import BennettEnvironment
    from saarthi.sim import realism
    from saarthi.sim.visual_assets import ensure_textures
    # Lower-resolution test fixtures retain the exact shader and mesh contract.
    monkeypatch.setattr(realism, "ensure_textures", lambda directory: ensure_textures(directory,32))
    stage = Usd.Stage.CreateInMemory()
    cube = UsdGeom.Cube.Define(stage, "/World/PRAHARI/Campus/academic_mass_a")
    cube.CreateSizeAttr(1)
    cube.AddTranslateOp().Set(Gf.Vec3d(-40,35,12))
    cube.AddRotateZOp().Set(-18)
    cube.AddScaleOp().Set(Gf.Vec3d(105,42,24))
    UsdPhysics.CollisionAPI.Apply(cube.GetPrim())
    before = cube.GetLocalTransformation()
    collider_paths = [str(p.GetPath()) for p in stage.Traverse() if p.HasAPI(UsdPhysics.CollisionAPI)]
    report = realism.apply_realism(stage, output_dir=tmp_path, features=BennettEnvironment().features())
    assert report["skinned_surfaces"] == 1 and not report["physics_modified"]
    assert cube.GetLocalTransformation() == before
    assert collider_paths == [str(p.GetPath()) for p in stage.Traverse() if p.HasAPI(UsdPhysics.CollisionAPI)]
    assert not any(p.HasAPI(UsdPhysics.RigidBodyAPI) for p in stage.Traverse())
    mesh = UsdGeom.Mesh(stage.GetPrimAtPath(str(cube.GetPath()) + "_Presentation"))
    assert mesh.GetLocalTransformation() == before
    assert len(UsdGeom.PrimvarsAPI(mesh).GetPrimvar("st").Get()) == 24
    material, _ = UsdShade.MaterialBindingAPI(mesh).ComputeBoundMaterial()
    assert material and material.GetPath().name == "brick"
    count = len(list(stage.Traverse()))
    assert realism.apply_realism(stage, output_dir=tmp_path) == report
    assert len(list(stage.Traverse())) == count
    assert len(report["texture_sha256"]) == 19


def test_arena_apron_replaces_only_plane_rendering(tmp_path, monkeypatch):
    pytest.importorskip("pxr")
    from pxr import Usd, UsdGeom, UsdPhysics
    from saarthi.sim import realism
    from saarthi.sim.visual_assets import ensure_textures
    monkeypatch.setattr(realism, "ensure_textures", lambda directory: ensure_textures(directory,16))
    stage = Usd.Stage.CreateInMemory()
    plane = UsdGeom.Mesh.Define(stage, "/World/Arena/Ground")
    plane.CreatePointsAttr([(-20,-20,0),(20,-20,0),(20,20,0),(-20,20,0)])
    plane.CreateFaceVertexCountsAttr([4])
    plane.CreateFaceVertexIndicesAttr([0,1,2,3])
    UsdPhysics.CollisionAPI.Apply(plane.GetPrim())
    points = plane.GetPointsAttr().Get()
    realism.apply_realism(stage, scene="arena", output_dir=tmp_path)
    assert plane.GetPointsAttr().Get() == points
    assert plane.GetPrim().HasAPI(UsdPhysics.CollisionAPI)
    assert plane.GetVisibilityAttr().Get() == "invisible"
    assert stage.GetPrimAtPath("/World/Arena/Realism/ConcreteApron")
    assert stage.GetPrimAtPath("/World/Arena/Realism/SurroundingTurf")
    assert len([p for p in stage.Traverse() if p.HasAPI(UsdPhysics.CollisionAPI)]) == 1
