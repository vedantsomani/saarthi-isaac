"""Render-only overlays: planned route, flight trail, uncertainty ring and error line.

Everything here is plain USD geometry without collision or rigid-body schemas, so
the overlays can never influence the physics, sensors, or mission logic.
"""

from __future__ import annotations

from collections.abc import Sequence

import omni.usd
from pxr import Gf, Sdf, UsdGeom, UsdShade, Vt

from saarthi.demo.visual_model import TrailBuffer, covariance_ring_radius_m, fade_colors


Vector3 = tuple[float, float, float]

ROOT = "/World/PRAHARI/Overlays"
TRUTH_RGB = (0.10, 0.85, 1.00)
BELIEF_RGB = (1.00, 0.55, 0.10)
DENIED_RGB = (1.00, 0.18, 0.18)
ROUTE_RGB = (0.88, 0.92, 1.00)


def _glow_material(stage, path: str, opacity: float) -> UsdShade.Material:
    """Preview-surface material whose color and glow come from ``displayColor``."""

    material = UsdShade.Material.Define(stage, path)
    shader = UsdShade.Shader.Define(stage, path + "/Surface")
    shader.CreateIdAttr("UsdPreviewSurface")
    reader = UsdShade.Shader.Define(stage, path + "/Color")
    reader.CreateIdAttr("UsdPrimvarReader_float3")
    reader.CreateInput("varname", Sdf.ValueTypeNames.Token).Set("displayColor")
    reader.CreateOutput("result", Sdf.ValueTypeNames.Float3)
    for name in ("diffuseColor", "emissiveColor"):
        shader.CreateInput(name, Sdf.ValueTypeNames.Color3f).ConnectToSource(
            reader.ConnectableAPI(), "result",
        )
    shader.CreateInput("opacity", Sdf.ValueTypeNames.Float).Set(float(opacity))
    shader.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(0.6)
    shader.CreateOutput("surface", Sdf.ValueTypeNames.Token)
    material.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(), "surface")
    return material


def _bind(prim, material: UsdShade.Material) -> None:
    UsdShade.MaterialBindingAPI.Apply(prim).Bind(material)


def _vec3_array(points: Sequence[Sequence[float]]) -> Vt.Vec3fArray:
    return Vt.Vec3fArray([Gf.Vec3f(*(float(v) for v in point)) for point in points])


class _Polyline:
    """A linear BasisCurves prim whose vertices and per-vertex colors can be replaced."""

    def __init__(self, stage, path: str, material: UsdShade.Material, width_m: float) -> None:
        self._curves = UsdGeom.BasisCurves.Define(stage, path)
        self._curves.CreateTypeAttr("linear")
        self._curves.CreateWidthsAttr(Vt.FloatArray([float(width_m)]))
        self._curves.SetWidthsInterpolation(UsdGeom.Tokens.constant)
        self._color = self._curves.CreateDisplayColorPrimvar(UsdGeom.Tokens.vertex)
        _bind(self._curves.GetPrim(), material)

    def set(self, points: Sequence[Vector3], colors: Sequence[Vector3]) -> None:
        if len(points) < 2:
            return
        self._curves.GetCurveVertexCountsAttr().Set(Vt.IntArray([len(points)]))
        self._curves.GetPointsAttr().Set(_vec3_array(points))
        low = [min(p[i] for p in points) for i in range(3)]
        high = [max(p[i] for p in points) for i in range(3)]
        margin = 1.0
        self._curves.GetExtentAttr().Set(_vec3_array(
            [[v - margin for v in low], [v + margin for v in high]],
        ))
        self._color.Set(_vec3_array(colors))


class PrahariOverlays:
    """Planned route (static), truth trail, uncertainty ring, truth-to-belief error line."""

    def __init__(self, planned_route_enu_m: Sequence[Vector3]) -> None:
        stage = omni.usd.get_context().get_stage()
        UsdGeom.Xform.Define(stage, ROOT)
        glow = _glow_material(stage, ROOT + "/Looks/Glow", 1.0)
        haze = _glow_material(stage, ROOT + "/Looks/Haze", 0.30)
        self._trail = TrailBuffer(min_spacing_m=0.5, max_points=900)
        self._trail_line = _Polyline(stage, ROOT + "/FlightTrail", glow, 0.07)
        self._error_line = _Polyline(stage, ROOT + "/BeliefError", glow, 0.07)
        route = _Polyline(stage, ROOT + "/PlannedRoute", glow, 0.10)
        route.set(planned_route_enu_m, [ROUTE_RGB] * len(planned_route_enu_m))

        self._ring = UsdGeom.Cylinder.Define(stage, ROOT + "/BeliefRing")
        self._ring.CreateRadiusAttr(1.0)
        self._ring.CreateHeightAttr(0.05)
        self._ring.CreateAxisAttr("Z")
        self._ring_move = self._ring.AddTranslateOp()
        self._ring_scale = self._ring.AddScaleOp()
        self._ring_color = self._ring.CreateDisplayColorAttr()
        self._ring_color.Set(Vt.Vec3fArray([Gf.Vec3f(*BELIEF_RGB)]))
        _bind(self._ring.GetPrim(), haze)

    def update(
        self,
        truth_position: Vector3,
        belief_position: Vector3,
        variance_x_m2: float,
        variance_y_m2: float,
        *,
        gnss_denied: bool,
    ) -> None:
        """Push one display update; the trail keeps only points spaced far enough apart."""

        if self._trail.add(truth_position):
            points = self._trail.points
            self._trail_line.set(points, fade_colors(len(points), TRUTH_RGB))
        radius = covariance_ring_radius_m(variance_x_m2, variance_y_m2)
        rgb = DENIED_RGB if gnss_denied else BELIEF_RGB
        self._ring_move.Set(Gf.Vec3d(*belief_position))
        self._ring_scale.Set(Gf.Vec3d(radius, radius, 1.0))
        self._ring_color.Set(Vt.Vec3fArray([Gf.Vec3f(*rgb)]))
        self._error_line.set((truth_position, belief_position), (rgb, rgb))
