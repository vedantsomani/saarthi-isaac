"""Official-plan reconstruction geometry and offline USD checks; never launches Kit."""
import math

import pytest

from saarthi.sim.bennett_replica import extruded_polygon, load_plan, point_inside, signed_area, triangulate


def test_plan_scale_north_and_named_facilities():
    plan=load_plan()
    assert plan["metres_per_trace_pixel"]*244 == pytest.approx(130)
    assert plan["origin_label"] == "Zero Point Circle"
    ids={b["id"] for b in plan["buildings"]}
    assert {"Block_A","Block_B","Block_M","Block_N","Cafe_L1","Sports_Complex","Guest_House","Warehouse"} <= ids
    assert len(ids)==len(plan["buildings"])==23
    assert max(y for x,y in plan["boundary_m"])>250  # north arrow is positive Y
    assert plan["height_status"].startswith("ESTIMATED")
    assert {x["kind"] for x in plan["grounds"]}=={"football","open_ground","parking"}
    assert all(point_inside(point,plan["boundary_m"]) for g in plan["grounds"] for point in g["polygon_m"])


def test_concave_courtyard_roof_has_correct_area_and_outward_walls():
    polygon=[(0,0),(6,0),(6,6),(4,6),(4,2),(2,2),(2,6),(0,6)]
    triangles=triangulate(polygon)
    assert sum(signed_area([polygon[i] for i in t]) for t in triangles)==pytest.approx(signed_area(polygon))
    assert not point_inside((3,4),polygon)
    assert point_inside((1,4),polygon)
    points,counts,indices,normals,uv=extruded_polygon(polygon,12)
    assert len(points)==len(normals)==len(uv)
    assert sum(counts)==len(indices)
    for face in range(len(polygon)):
        a,b,c=points[face*4:face*4+3]
        ab=[q-p for p,q in zip(a,b)];ac=[q-p for p,q in zip(a,c)]
        cross=(ab[1]*ac[2]-ab[2]*ac[1],ab[2]*ac[0]-ab[0]*ac[2],ab[0]*ac[1]-ab[1]*ac[0])
        assert sum(x*y for x,y in zip(cross,normals[face*4]))>0


def test_all_building_roofs_preserve_the_traced_footprint():
    for building in load_plan()["buildings"]:
        polygon=building["polygon_m"]
        triangles=triangulate(polygon)
        assert len(triangles)==len(polygon)-2
        assert sum(signed_area([polygon[i] for i in t]) for t in triangles)==pytest.approx(signed_area(polygon))
        assert 0<building["height_m"]<40
        assert all(math.isfinite(x) for p in polygon for x in p)
    with pytest.raises(ValueError):
        triangulate([(0,0),(1,1),(0,1),(1,0)])


def test_leaf_crowns_are_repeatable_and_have_no_solid_canopy():
    from saarthi.sim.bennett_replica import leaf_crown
    first=leaf_crown(29,leaves=100)
    assert first==leaf_crown(29,leaves=100)
    assert first!=leaf_crown(30,leaves=100)
    assert len(first[0])==400 and len(first[1])==100
    assert max(first[2])==399
    assert all(math.isfinite(v) for p in first[0] for v in p)


def test_offline_replica_has_instanced_trees_and_explicit_provenance(tmp_path):
    pytest.importorskip("pxr")
    from pxr import Usd,UsdGeom,UsdPhysics
    from saarthi.sim.bennett_replica import create_bennett_replica
    stage=Usd.Stage.CreateInMemory()
    metadata=create_bennett_replica(stage,output_dir=tmp_path,texture_size=16)
    assert metadata["building_groups"]==23
    assert metadata["tree_instances"]>150
    assert not metadata["exact_replica_verified"]
    assert UsdGeom.GetStageMetersPerUnit(stage)==1
    assert UsdGeom.GetStageUpAxis(stage)=="Z"
    trees=stage.GetPrimAtPath("/World/BennettReplica/Trees").GetChildren()
    assert all(p.IsInstance() for p in trees)
    assert not any(p.HasAPI(UsdPhysics.CollisionAPI) for p in stage.Traverse())
    tree=UsdGeom.Xformable(trees[0]).GetOrderedXformOps()[0].Get()
    assert abs(tree[0])<500 and abs(tree[1])<500  # prototype translation is overridden
    assert stage.GetPrimAtPath("/World/BennettReplica/Buildings/Block_A/BlueGlass")
