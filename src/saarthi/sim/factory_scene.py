"""Portable static factory collision authoring. No Kit import is required."""
from pathlib import Path

STRUCTURAL_NAMES=("brick_course","facade_pier","side_buttress","gable",
    "interior_concrete_floor","aged_roof_sheet","Courtyard_concrete_base",
    "Uneven_concrete_slab","Site_boundary_wall","Boundary_pier","Rear_boundary_wall",
    "Service_annex","Chimney_stone_plinth","Tapered_masonry_smokestack",
    "Riveted_water_tank","Gantry_upright","Overhead_corroded_process_pipe")


def author_factory_collisions(source: str | Path, destination: str | Path) -> dict:
    """Reference metre/Z-up visual geometry and add static triangle collisions."""
    from pxr import Usd, UsdGeom, UsdPhysics, UsdShade
    source=Path(source).resolve(strict=True); destination=Path(destination).resolve()
    visual=Usd.Stage.Open(str(source))
    if not visual or not visual.GetDefaultPrim(): raise ValueError("Factory source needs a default prim")
    if (not visual.HasAuthoredMetadata("metersPerUnit") or
        UsdGeom.GetStageMetersPerUnit(visual)!=1 or UsdGeom.GetStageUpAxis(visual)!="Z"):
        raise ValueError("Factory source must explicitly use metres and Z up")
    destination.parent.mkdir(parents=True,exist_ok=True)
    stage=Usd.Stage.CreateNew(str(destination))
    UsdGeom.SetStageMetersPerUnit(stage,1); UsdGeom.SetStageUpAxis(stage,UsdGeom.Tokens.z)
    root=UsdGeom.Xform.Define(stage,"/Factory").GetPrim(); stage.SetDefaultPrim(root)
    import os
    root.GetReferences().AddReference(os.path.relpath(source,destination.parent).replace("\\","/"))
    contact=UsdShade.Material.Define(stage,"/Factory/PhysicsMaterials/AgedConcrete")
    physics=UsdPhysics.MaterialAPI.Apply(contact.GetPrim())
    physics.CreateStaticFrictionAttr().Set(.7); physics.CreateDynamicFrictionAttr().Set(.5)
    physics.CreateRestitutionAttr().Set(.05)
    count=0
    for prim in stage.Traverse():
        if not prim.IsA(UsdGeom.Mesh) or not any(name in prim.GetName() for name in STRUCTURAL_NAMES): continue
        UsdPhysics.CollisionAPI.Apply(prim).CreateCollisionEnabledAttr().Set(True)
        UsdPhysics.MeshCollisionAPI.Apply(prim).CreateApproximationAttr().Set("none")
        UsdShade.MaterialBindingAPI.Apply(prim).Bind(contact,materialPurpose="physics")
        count+=1
    if not count: raise ValueError("No factory structure could receive collisions")
    root.SetCustomDataByKey("factory_scope","ORIGINAL_APPROXIMATE_STATIC_COLLISIONS")
    stage.GetRootLayer().Save()
    return {"source":str(source),"physics_scene":str(destination),"static_colliders":count,
            "units":"metres","up_axis":"Z","decorations_are_visual_only":True,
            "friction_is_assumed_not_measured":True}


def reference_factory(stage, source: str | Path) -> dict:
    """Insert the validated factory asset at its original SI coordinates."""
    from pxr import Usd, UsdGeom, UsdPhysics, UsdUtils
    source=Path(source).resolve(strict=True)
    asset=Usd.Stage.Open(str(source))
    if (not asset or not asset.GetDefaultPrim() or not asset.HasAuthoredMetadata("metersPerUnit")
        or UsdGeom.GetStageMetersPerUnit(asset)!=1 or UsdGeom.GetStageUpAxis(asset)!="Z"):
        raise ValueError("Factory physics USD must have a default prim, metres and Z up")
    _,_,missing=UsdUtils.ComputeAllDependencies(str(source))
    if missing: raise ValueError("Factory dependencies missing: "+", ".join(map(str,missing)))
    count=sum(p.HasAPI(UsdPhysics.CollisionAPI) for p in asset.Traverse())
    if not count: raise ValueError("Factory scene has no static collision geometry")
    prim=UsdGeom.Xform.Define(stage,"/World/OldFactory").GetPrim()
    prim.GetReferences().AddReference(str(source))
    return {"source_path":str(source),"static_colliders":count,"units":"metres",
            "scope":"ORIGINAL_FACTORY_WITH_APPROXIMATE_STATIC_COLLISIONS"}
