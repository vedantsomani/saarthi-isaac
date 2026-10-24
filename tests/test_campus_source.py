"""Source intake checks with tiny synthetic assets, without launching Kit."""
import pytest

pytest.importorskip("pxr")
from pxr import Gf, Usd, UsdGeom
from saarthi.sim.campus_source import inspect_campus_source, reference_campus_source


def campus(path, *, axis="Z", units=1.0):
    stage = Usd.Stage.CreateNew(str(path))
    root = UsdGeom.Xform.Define(stage, "/Campus")
    stage.SetDefaultPrim(root.GetPrim())
    UsdGeom.SetStageMetersPerUnit(stage, units)
    UsdGeom.SetStageUpAxis(stage, axis)
    cube = UsdGeom.Cube.Define(stage, "/Campus/Building")
    cube.CreateSizeAttr(2)
    cube.AddTranslateOp().Set(Gf.Vec3d(10,20,30))
    stage.GetRootLayer().Save()
    return stage


@pytest.mark.parametrize("axis,units,expected", [
    ("Z",1, [[9,19,29],[11,21,31]]),
    ("Y",0.01, [[.09,-.31,.19],[.11,-.29,.21]]),
])
def test_reference_preserves_physical_scale_axis_and_source(tmp_path, axis, units, expected):
    path = tmp_path / "campus.usda"
    original = campus(path, axis=axis, units=units)
    original_bytes = path.read_bytes()
    target = Usd.Stage.CreateInMemory()
    metadata = reference_campus_source(target, path)
    for actual, wanted in zip(metadata["bounds_m"], expected):
        assert actual == pytest.approx(wanted)
    assert target.GetPrimAtPath("/World/SurveyedCampus/Source/Building")
    assert path.read_bytes() == original_bytes
    assert not metadata["exact_replica_verified"]
    assert len(metadata["source_sha256"]) == 64


def test_rejects_ambiguous_units_and_missing_default_prim(tmp_path):
    path = tmp_path / "campus.usda"
    stage = campus(path)
    stage.ClearMetadata("metersPerUnit")
    stage.GetRootLayer().Save()
    with pytest.raises(ValueError, match="explicitly declare"):
        inspect_campus_source(path)
    UsdGeom.SetStageMetersPerUnit(stage,1)
    stage.ClearDefaultPrim()
    stage.GetRootLayer().Save()
    with pytest.raises(ValueError, match="default prim"):
        inspect_campus_source(path)


def test_rejects_missing_references_and_empty_geometry(tmp_path):
    path = tmp_path / "campus.usda"
    stage = campus(path)
    stage.DefinePrim("/Campus/Missing").GetReferences().AddReference("missing.usda")
    stage.GetRootLayer().Save()
    with pytest.raises(ValueError, match="unresolved assets"):
        inspect_campus_source(path)
    stage.RemovePrim("/Campus/Missing")
    stage.RemovePrim("/Campus/Building")
    stage.GetRootLayer().Save()
    with pytest.raises(ValueError, match="no bounded"):
        inspect_campus_source(path)
