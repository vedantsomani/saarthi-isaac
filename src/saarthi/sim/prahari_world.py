"""Lightweight full-scale Bennett presentation world for the PRAHARI demo."""

from __future__ import annotations

import math
from typing import Iterable

import isaaclab.sim as sim_utils
from isaaclab.assets import Articulation
from isaaclab.sim import SimulationContext
from isaaclab_assets import CRAZYFLIE_CFG

from saarthi.geospatial import BennettEnvironment, CampusFeature


Vector3 = tuple[float, float, float]


class PrahariWorld:
    """One Crazyflie in the SI-scale, OSM-boundary Bennett fallback world."""

    def __init__(self, *, dt_s: float = 0.02, device: str = "cuda:0") -> None:
        self.dt = float(dt_s)
        self.environment = BennettEnvironment(seed=29)
        self.sim = SimulationContext(
            sim_utils.SimulationCfg(
                dt=self.dt,
                render_interval=1,
                device=device,
            )
        )
        self._spawn_campus(self.environment.features())
        self._spawn_route_markers(
            (
                (-10.0, -135.0, 6.0),
                (-20.0, -110.0, 6.0),
                (0.0, -95.0, 6.0),
                (15.0, -82.0, 6.0),
            )
        )
        self._spawn_inspection_props()
        robot_cfg = CRAZYFLIE_CFG.replace(prim_path="/World/PRAHARI/Crazyflie")
        robot_cfg.init_state.pos = (-10.0, -135.0, 0.15)
        robot_cfg.spawn.func(
            "/World/PRAHARI/Crazyflie",
            robot_cfg.spawn,
            translation=robot_cfg.init_state.pos,
        )
        self.robot = Articulation(robot_cfg)
        self.follow_camera((-10.0, -135.0, 0.15))

    @staticmethod
    def _feature_material(feature: CampusFeature) -> sim_utils.PreviewSurfaceCfg:
        colors = {
            "building": (0.72, 0.56, 0.38),
            "road": (0.12, 0.14, 0.17),
            "field": (0.13, 0.42, 0.16),
            "launch_zone": (0.04, 0.48, 0.75),
            "boundary": (0.95, 0.72, 0.18),
        }
        return sim_utils.PreviewSurfaceCfg(
            diffuse_color=colors[feature.kind],
            roughness=0.72,
            metallic=0.02,
        )

    @staticmethod
    def _yaw_quaternion(yaw_deg: float) -> tuple[float, float, float, float]:
        half = math.radians(yaw_deg) * 0.5
        return (math.cos(half), 0.0, 0.0, math.sin(half))

    def _spawn_campus(self, features: Iterable[CampusFeature]) -> None:
        sim_utils.create_prim("/World/PRAHARI", "Xform")
        ground = sim_utils.GroundPlaneCfg(
            color=(0.31, 0.34, 0.29),
            physics_material=sim_utils.RigidBodyMaterialCfg(
                static_friction=1.0,
                dynamic_friction=0.82,
                restitution=0.0,
            ),
        )
        ground.func("/World/PRAHARI/Ground", ground)
        dome = sim_utils.DomeLightCfg(
            intensity=950.0,
            color=(0.72, 0.82, 1.0),
        )
        dome.func("/World/PRAHARI/Sky", dome)
        sun = sim_utils.DistantLightCfg(
            intensity=3100.0,
            color=(1.0, 0.91, 0.74),
            angle=0.7,
        )
        sun.func(
            "/World/PRAHARI/Sun",
            sun,
            rotation=(38.0, -24.0, -32.0),
        )

        for feature in features:
            cfg = sim_utils.CuboidCfg(
                size=feature.size_enu_m,
                collision_props=(
                    sim_utils.CollisionPropertiesCfg() if feature.collision else None
                ),
                visual_material=self._feature_material(feature),
            )
            cfg.func(
                f"/World/PRAHARI/Campus/{feature.feature_id}",
                cfg,
                translation=feature.center_enu_m,
                orientation=self._yaw_quaternion(feature.yaw_deg),
            )

        # Sparse facade bands add scale cues without textures or external assets.
        facade = sim_utils.CuboidCfg(
            size=(105.2, 0.18, 1.2),
            visual_material=sim_utils.PreviewSurfaceCfg(
                diffuse_color=(0.08, 0.18, 0.28),
                metallic=0.12,
                roughness=0.30,
            ),
        )
        for index, height in enumerate((5.0, 10.5, 16.0, 21.5)):
            facade.func(
                f"/World/PRAHARI/Campus/academic_mass_a_band_{index}",
                facade,
                translation=(-40.0, 13.92, height),
                orientation=self._yaw_quaternion(-18.0),
            )

        # A physical-scale launch marker and wind arrow make weather direction legible.
        marker = sim_utils.CylinderCfg(
            radius=2.7,
            height=0.04,
            visual_material=sim_utils.PreviewSurfaceCfg(
                diffuse_color=(0.02, 0.74, 0.95),
                emissive_color=(0.0, 0.06, 0.12),
            ),
        )
        marker.func(
            "/World/PRAHARI/Campus/launch_marker",
            marker,
            translation=(-10.0, -135.0, 0.10),
        )
        wind_arrow = sim_utils.CuboidCfg(
            size=(5.0, 0.22, 0.22),
            visual_material=sim_utils.PreviewSurfaceCfg(
                diffuse_color=(0.96, 0.42, 0.06),
                emissive_color=(0.15, 0.025, 0.0),
            ),
        )
        wind_arrow.func(
            "/World/PRAHARI/Weather/WindArrow",
            wind_arrow,
            translation=(-10.0, -130.0, 2.2),
            orientation=self._yaw_quaternion(80.0),
        )

    @staticmethod
    def _spawn_route_markers(points: Iterable[Vector3]) -> None:
        colors = (
            (0.05, 0.85, 1.0),
            (1.0, 0.34, 0.12),
            (0.72, 0.20, 1.0),
            (1.0, 0.75, 0.05),
        )
        for index, point in enumerate(points, start=1):
            marker = sim_utils.SphereCfg(
                radius=0.12,
                visual_material=sim_utils.PreviewSurfaceCfg(
                    diffuse_color=colors[(index - 1) % len(colors)],
                    emissive_color=tuple(0.08 * value for value in colors[(index - 1) % len(colors)]),
                    opacity=0.88,
                ),
            )
            marker.func(
                f"/World/PRAHARI/Inspection/Route{index:02d}",
                marker,
                translation=point,
            )

    def _spawn_inspection_props(self) -> None:
        """Add lightweight campus-inspection context without external assets."""

        route_xy = (
            (-10.0, -135.0),
            (-20.0, -110.0),
            (0.0, -95.0),
            (15.0, -82.0),
        )
        path_material = sim_utils.PreviewSurfaceCfg(
            diffuse_color=(0.16, 0.18, 0.20),
            roughness=0.90,
        )
        for index, (start, end) in enumerate(zip(route_xy, route_xy[1:]), start=1):
            dx, dy = end[0] - start[0], end[1] - start[1]
            length = math.hypot(dx, dy)
            path = sim_utils.CuboidCfg(
                size=(length, 1.8, 0.035),
                visual_material=path_material,
            )
            path.func(
                f"/World/PRAHARI/Inspection/Path{index:02d}",
                path,
                translation=(
                    0.5 * (start[0] + end[0]),
                    0.5 * (start[1] + end[1]),
                    0.14,
                ),
                orientation=self._yaw_quaternion(math.degrees(math.atan2(dy, dx))),
            )

        # Maintenance pavilion near the thermal inspection stop.
        wall_material = sim_utils.PreviewSurfaceCfg(
            diffuse_color=(0.78, 0.68, 0.48),
            roughness=0.66,
        )
        glass_material = sim_utils.PreviewSurfaceCfg(
            diffuse_color=(0.06, 0.20, 0.31),
            metallic=0.16,
            roughness=0.24,
        )
        pavilion = sim_utils.CuboidCfg(
            size=(6.8, 4.8, 3.4),
            visual_material=wall_material,
        )
        pavilion.func(
            "/World/PRAHARI/Inspection/MaintenancePavilion",
            pavilion,
            translation=(-26.0, -105.0, 1.84),
            orientation=self._yaw_quaternion(18.0),
        )
        window_band = sim_utils.CuboidCfg(
            size=(6.9, 0.10, 0.85),
            visual_material=glass_material,
        )
        window_band.func(
            "/World/PRAHARI/Inspection/MaintenancePavilionWindow",
            window_band,
            translation=(-25.25, -107.27, 2.18),
            orientation=self._yaw_quaternion(18.0),
        )

        # A compact solar array gives the RGB inspection point a recognizable target.
        panel_material = sim_utils.PreviewSurfaceCfg(
            diffuse_color=(0.025, 0.10, 0.24),
            metallic=0.38,
            roughness=0.22,
        )
        support_material = sim_utils.PreviewSurfaceCfg(
            diffuse_color=(0.28, 0.31, 0.34),
            metallic=0.48,
            roughness=0.42,
        )
        for row in range(2):
            for column in range(3):
                x_m = -5.0 + column * 4.1
                y_m = -90.0 + row * 2.2
                panel = sim_utils.CuboidCfg(
                    size=(3.7, 1.7, 0.10),
                    visual_material=panel_material,
                )
                panel.func(
                    f"/World/PRAHARI/Inspection/SolarPanel_{row}_{column}",
                    panel,
                    translation=(x_m, y_m, 1.02),
                    orientation=self._yaw_quaternion(-8.0),
                )
                post = sim_utils.CylinderCfg(
                    radius=0.08,
                    height=0.90,
                    visual_material=support_material,
                )
                post.func(
                    f"/World/PRAHARI/Inspection/SolarPost_{row}_{column}",
                    post,
                    translation=(x_m, y_m, 0.57),
                )

        # A bright utility mast anchors the range/obstruction inspection stop.
        mast_material = sim_utils.PreviewSurfaceCfg(
            diffuse_color=(0.92, 0.64, 0.06),
            metallic=0.25,
            roughness=0.46,
        )
        mast = sim_utils.CylinderCfg(
            radius=0.24,
            height=5.5,
            visual_material=mast_material,
        )
        mast.func(
            "/World/PRAHARI/Inspection/UtilityMast",
            mast,
            translation=(20.0, -78.0, 2.84),
        )
        mast_cap = sim_utils.SphereCfg(
            radius=0.48,
            visual_material=sim_utils.PreviewSurfaceCfg(
                diffuse_color=(0.95, 0.20, 0.06),
                emissive_color=(0.18, 0.01, 0.0),
            ),
        )
        mast_cap.func(
            "/World/PRAHARI/Inspection/UtilityMastBeacon",
            mast_cap,
            translation=(20.0, -78.0, 5.72),
        )

    def follow_camera(self, position_enu_m: Vector3) -> None:
        """Use a stable presentation camera that keeps the small drone visible."""

        x_m, y_m, z_m = position_enu_m
        self.sim.set_camera_view(
            (x_m + 1.8, y_m - 2.5, z_m + 1.3),
            (x_m, y_m, max(0.15, z_m)),
        )

    @staticmethod
    def set_weather_visual(cloud_cover: float, precipitation_mm_h: float) -> None:
        """Adjust the real scene lights; panel and wind arrow provide the rest."""

        import omni.usd

        stage = omni.usd.get_context().get_stage()
        sky = stage.GetPrimAtPath("/World/PRAHARI/Sky")
        sun = stage.GetPrimAtPath("/World/PRAHARI/Sun")
        sky_intensity = max(320.0, 1050.0 * (1.0 - 0.48 * cloud_cover))
        sun_intensity = max(700.0, 3300.0 * (1.0 - 0.72 * cloud_cover))
        if precipitation_mm_h > 0.0:
            sun_intensity *= 0.82
        for prim, intensity in ((sky, sky_intensity), (sun, sun_intensity)):
            attribute = prim.GetAttribute("inputs:intensity")
            if attribute:
                attribute.Set(float(intensity))
