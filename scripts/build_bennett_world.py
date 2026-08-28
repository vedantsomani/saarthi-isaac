"""Generate the credential-free Bennett presentation/collision fallback USD."""
from __future__ import annotations

import argparse
import json
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))

from pxr import Gf, Usd, UsdGeom, UsdLux, UsdPhysics

from saarthi.geospatial import BennettEnvironment


COLORS = {
    "building": (0.55, 0.58, 0.62), "road": (0.12, 0.12, 0.13),
    "field": (0.20, 0.42, 0.16), "launch_zone": (0.15, 0.45, 0.75),
}


def build(output: Path, summary_path: Path) -> dict[str, object]:
    if output.exists() or summary_path.exists():
        raise RuntimeError("Bennett build outputs are immutable")
    output.parent.mkdir(parents=True, exist_ok=True)
    summary_path.parent.mkdir(parents=True, exist_ok=True)
    environment = BennettEnvironment()
    stage = Usd.Stage.CreateNew(str(output))
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    world = UsdGeom.Xform.Define(stage, "/World")
    stage.SetDefaultPrim(world.GetPrim())
    stage.SetMetadata("comment", "PRAHARI Bennett local fallback; OSM boundary way 547845046; masses are not surveyed")

    ground = UsdGeom.Cube.Define(stage, "/World/Physics/Ground")
    ground.CreateSizeAttr(1.0)
    ground.AddTranslateOp().Set(Gf.Vec3d(0.0, 0.0, -0.25))
    ground.AddScaleOp().Set(Gf.Vec3f(800.0, 800.0, 0.5))
    ground.CreateDisplayColorAttr([(0.28, 0.32, 0.22)])
    UsdPhysics.CollisionAPI.Apply(ground.GetPrim())

    boundary = environment.campus_boundary_enu()
    curve = UsdGeom.BasisCurves.Define(stage, "/World/Geospatial/CampusBoundary_OSM_547845046")
    points = [Gf.Vec3f(float(e), float(n), 0.15) for e, n, _ in (*boundary, boundary[0])]
    curve.CreateTypeAttr(UsdGeom.Tokens.linear)
    curve.CreateCurveVertexCountsAttr([len(points)])
    curve.CreatePointsAttr(points)
    curve.CreateWidthsAttr([1.5] * len(points))
    curve.CreateDisplayColorAttr([(0.95, 0.75, 0.10)])
    curve.GetPrim().SetCustomDataByKey("source", "OpenStreetMap way 547845046, ODbL")

    collision_features = 1  # ground
    for feature in environment.features():
        prim = UsdGeom.Cube.Define(stage, f"/World/Campus/{feature.feature_id}")
        prim.CreateSizeAttr(1.0)
        prim.AddTranslateOp().Set(Gf.Vec3d(*feature.center_enu_m))
        prim.AddRotateZOp().Set(feature.yaw_deg)
        prim.AddScaleOp().Set(Gf.Vec3f(*feature.size_enu_m))
        prim.CreateDisplayColorAttr([COLORS[feature.kind]])
        prim.GetPrim().SetCustomDataByKey("provenance", feature.provenance)
        prim.GetPrim().SetCustomDataByKey("geospatialKind", feature.kind)
        if feature.collision:
            UsdPhysics.CollisionAPI.Apply(prim.GetPrim())
            collision_features += 1

    light = UsdLux.DistantLight.Define(stage, "/World/Lighting/Sun")
    light.CreateIntensityAttr(3500.0)
    light.CreateAngleAttr(0.53)
    light.AddRotateXYZOp().Set(Gf.Vec3f(35.0, -25.0, -20.0))
    camera = UsdGeom.Camera.Define(stage, "/World/Camera")
    camera.AddTranslateOp().Set(Gf.Vec3d(-260.0, -320.0, 220.0))
    camera.AddRotateXYZOp().Set(Gf.Vec3f(58.0, 0.0, -38.0))
    camera.CreateFocalLengthAttr(32.0)
    stage.GetRootLayer().Save()

    summary: dict[str, object] = {
        "schema_version": 1, "provider": environment.provider_name,
        "origin_wgs84": {"latitude_deg": environment.origin.latitude_deg, "longitude_deg": environment.origin.longitude_deg},
        "osm_boundary_way_id": environment.osm_way_id,
        "feature_count": len(environment.features()), "collision_prim_count": collision_features,
        "credential_required": False, "survey_accuracy_claimed": False,
        "usd_path": str(output),
    }
    summary_path.write_text(json.dumps(summary, indent=2, sort_keys=True) + "\n", encoding="utf-8")
    return summary


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--output", type=Path, default=ROOT / "logs/bennett/bennett_fallback.usda")
    parser.add_argument("--summary", type=Path, default=ROOT / "logs/bennett/build_summary.json")
    args = parser.parse_args()
    print(json.dumps(build(args.output, args.summary), sort_keys=True))


if __name__ == "__main__":
    main()
