from pathlib import Path
import pytest

Usd=pytest.importorskip("pxr.Usd")
from pxr import UsdGeom, UsdPhysics
from saarthi.sim.factory_scene import author_factory_collisions, reference_factory


def test_factory_structures_collide_but_decorative_weeds_do_not(tmp_path):
    source=tmp_path/"visual.usda"; target=tmp_path/"physics.usda"
    stage=Usd.Stage.CreateNew(str(source))
    root=UsdGeom.Xform.Define(stage,"/Factory").GetPrim(); stage.SetDefaultPrim(root)
    UsdGeom.SetStageMetersPerUnit(stage,1); UsdGeom.SetStageUpAxis(stage,"Z")
    UsdGeom.Mesh.Define(stage,"/Factory/Uneven_concrete_slab")
    UsdGeom.Mesh.Define(stage,"/Factory/Weeds")
    stage.GetRootLayer().Save()
    metadata=author_factory_collisions(source,target)
    assert metadata["static_colliders"]==1
    physics=Usd.Stage.Open(str(target))
    assert physics.GetPrimAtPath("/Factory/Uneven_concrete_slab").HasAPI(UsdPhysics.CollisionAPI)
    assert not physics.GetPrimAtPath("/Factory/Weeds").HasAPI(UsdPhysics.CollisionAPI)
    assert not any(p.HasAPI(UsdPhysics.RigidBodyAPI) for p in physics.Traverse())
    world=Usd.Stage.CreateInMemory()
    assert reference_factory(world,target)["static_colliders"]==1


def test_factory_rejects_ambiguous_scale(tmp_path):
    source=tmp_path/"visual.usda"
    stage=Usd.Stage.CreateNew(str(source))
    stage.SetDefaultPrim(UsdGeom.Xform.Define(stage,"/Factory").GetPrim())
    stage.GetRootLayer().Save()
    with pytest.raises(ValueError,match="metres"):
        author_factory_collisions(source,tmp_path/"physics.usda")
