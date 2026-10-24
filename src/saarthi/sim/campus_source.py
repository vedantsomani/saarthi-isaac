"""Inspect and reference externally supplied campus USD assets without starting Kit."""
from __future__ import annotations

import hashlib
import math
from pathlib import Path


def inspect_campus_source(path: str | Path) -> dict:
    from pxr import Usd, UsdGeom, UsdUtils

    path = Path(path).resolve(strict=True)
    if path.suffix.lower() not in {".usd", ".usda", ".usdc", ".usdz"}:
        raise ValueError("Campus source must be USD, USDA, USDC or USDZ")
    stage = Usd.Stage.Open(str(path))
    if stage is None or not stage.GetDefaultPrim():
        raise ValueError("Campus USD needs a valid default prim containing the campus")
    if not all(stage.HasAuthoredMetadata(key) for key in ("metersPerUnit", "upAxis")):
        raise ValueError("Campus USD must explicitly declare metersPerUnit and upAxis")
    units = UsdGeom.GetStageMetersPerUnit(stage)
    axis = str(UsdGeom.GetStageUpAxis(stage))
    if not math.isfinite(units) or units <= 0 or axis not in {"Y", "Z"}:
        raise ValueError("Campus must declare positive units and Y/Z up axis")
    _, _, unresolved = UsdUtils.ComputeAllDependencies(str(path))
    if unresolved:
        raise ValueError("Campus has unresolved assets: " + ", ".join(map(str, unresolved)))
    bbox = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_, UsdGeom.Tokens.render])
    bounds = bbox.ComputeWorldBound(stage.GetDefaultPrim()).ComputeAlignedRange()
    if bounds.IsEmpty():
        raise ValueError("Campus default prim contains no bounded render geometry")
    low, high = list(bounds.GetMin()), list(bounds.GetMax())
    if not all(math.isfinite(x) for x in low + high) or max(high[i]-low[i] for i in range(3)) <= 0:
        raise ValueError("Campus has invalid or zero-size bounds")
    return {"source_path": str(path), "source_sha256": hashlib.sha256(path.read_bytes()).hexdigest(),
            "default_prim": str(stage.GetDefaultPrim().GetPath()), "meters_per_unit": units,
            "up_axis": axis, "source_bounds": [low, high], "exact_replica_verified": False,
            "scope": "EXTERNAL_CAMPUS_GEOMETRY_STATIC_PREVIEW"}


def reference_campus_source(stage, path: str | Path) -> dict:
    """Preserve source geometry/materials; convert declared units and axis to SI/Z-up."""
    from pxr import Gf, Usd, UsdGeom

    metadata = inspect_campus_source(path)
    wrapper = UsdGeom.Xform.Define(stage, "/World/SurveyedCampus")
    if metadata["up_axis"] == "Y":
        wrapper.AddRotateXOp().Set(90.0)
    units = metadata["meters_per_unit"]
    wrapper.AddScaleOp().Set(Gf.Vec3d(units, units, units))
    source = stage.DefinePrim("/World/SurveyedCampus/Source")
    source.GetReferences().AddReference(metadata["source_path"])
    bounds = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_, UsdGeom.Tokens.render])
    extent = bounds.ComputeWorldBound(wrapper.GetPrim()).ComputeAlignedRange()
    metadata["bounds_m"] = [list(extent.GetMin()), list(extent.GetMax())]
    return metadata
