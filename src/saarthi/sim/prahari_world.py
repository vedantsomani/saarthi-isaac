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

    def __init__(
        self, *, dt_s: float = 0.01, device: str = "cuda:0", graphics: str = "realistic",
        drone_visual_scale: float = 1.0,
    ) -> None:
        if graphics not in {"classic", "realistic"}:
            raise ValueError("graphics must be classic or realistic")
        if not math.isfinite(drone_visual_scale) or not 1.0 <= drone_visual_scale <= 20.0:
            raise ValueError("drone_visual_scale must lie in [1, 20]")
        self.drone_visual_scale = float(drone_visual_scale)
        self.dt = float(dt_s)
        self.environment = BennettEnvironment(seed=29)
        from isaaclab_physx.physics import PhysxCfg
        self.sim = SimulationContext(
            sim_utils.SimulationCfg(
                dt=self.dt,
                render_interval=1,
                device=device,
                physics=PhysxCfg(min_position_iteration_count=8,
                                 min_velocity_iteration_count=2, deterministic=True),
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
        self._spawn_landscape()
        self._spawn_street_furniture()
        if graphics == "realistic":
            import omni.usd
            from .realism import apply_realism, configure_world_viewport
            self.graphics_metadata = apply_realism(
                omni.usd.get_context().get_stage(), scene="campus", features=self.environment.features(),
            )
            configure_world_viewport()
        else:
            self.graphics_metadata = {"scene": "campus", "style": "classic"}
        robot_cfg = CRAZYFLIE_CFG.replace(prim_path="/World/PRAHARI/Crazyflie")
        robot_cfg.init_state.joint_vel = {".*": 0.0}
        robot_cfg.init_state.pos = (-10.0, -135.0, 0.15)
        robot_cfg.spawn.func(
            "/World/PRAHARI/Crazyflie",
            robot_cfg.spawn,
            translation=robot_cfg.init_state.pos,
        )
        if self.drone_visual_scale > 1.0:
            self._attach_visual_drone("/World/PRAHARI/Crazyflie", self.drone_visual_scale)
            self.graphics_metadata = {
                **self.graphics_metadata, "drone_visual_scale": self.drone_visual_scale,
            }
        self.robot = Articulation(robot_cfg)
        self.follow_camera((-10.0, -135.0, 0.15))

    def _attach_visual_drone(self, robot_path: str, scale: float) -> None:
        """Parent an enlarged, render-only Crazyflie lookalike to the physical body.

        Mass, inertia, colliders, and thrust stay those of the 27 g Crazyflie; the
        proxy carries no collision or rigid-body schema, so only the picture grows.
        """

        import omni.usd
        from pxr import Usd, UsdGeom

        stage = omni.usd.get_context().get_stage()
        body_path = next(
            (str(prim.GetPath()) for prim in Usd.PrimRange(stage.GetPrimAtPath(robot_path))
             if prim.GetName() == "body"),
            None,
        )
        if body_path is None:
            raise RuntimeError("Crazyflie body prim not found for the visual proxy")
        root = f"{body_path}/VisualProxy"
        sim_utils.create_prim(root, "Xform")
        shell = sim_utils.PreviewSurfaceCfg(diffuse_color=(0.07, 0.08, 0.10), metallic=0.35, roughness=0.40)
        accent = sim_utils.PreviewSurfaceCfg(
            diffuse_color=(1.0, 0.45, 0.05), emissive_color=(0.30, 0.10, 0.0), roughness=0.35,
        )
        rotor = sim_utils.PreviewSurfaceCfg(
            diffuse_color=(0.30, 0.85, 1.0), emissive_color=(0.02, 0.10, 0.14), opacity=0.45,
        )
        mm = 0.001 * scale
        for index, yaw_deg in enumerate((45.0, -45.0)):
            arm = sim_utils.CuboidCfg(size=(92.0 * mm, 7.0 * mm, 5.0 * mm), visual_material=shell)
            arm.func(f"{root}/Arm{index}", arm, translation=(0.0, 0.0, 0.0),
                     orientation=self._yaw_quaternion(yaw_deg))
        hub = sim_utils.CuboidCfg(size=(34.0 * mm, 34.0 * mm, 12.0 * mm), visual_material=shell)
        hub.func(f"{root}/Hub", hub, translation=(0.0, 0.0, 0.0))
        nose = sim_utils.CuboidCfg(size=(10.0 * mm, 22.0 * mm, 8.0 * mm), visual_material=accent)
        nose.func(f"{root}/HeadingMarker", nose, translation=(21.0 * mm, 0.0, 0.0))
        blade_material = sim_utils.PreviewSurfaceCfg(
            diffuse_color=(0.92, 0.96, 1.0), emissive_color=(0.05, 0.06, 0.07), roughness=0.4,
        )
        self._rotor_spin_ops = []
        for index, (sx, sy) in enumerate(((1, 1), (-1, 1), (-1, -1), (1, -1))):
            x_m, y_m = sx * 32.5 * mm, sy * 32.5 * mm
            motor = sim_utils.CylinderCfg(radius=4.0 * mm, height=14.0 * mm, visual_material=accent)
            motor.func(f"{root}/Motor{index}", motor, translation=(x_m, y_m, 4.0 * mm))
            mount = f"{root}/Rotor{index}"
            sim_utils.create_prim(mount, "Xform", translation=(x_m, y_m, 12.0 * mm))
            disc = sim_utils.CylinderCfg(radius=22.5 * mm, height=0.6 * mm, visual_material=rotor)
            disc.func(f"{mount}/Disc", disc, translation=(0.0, 0.0, 0.0))
            # The blades sit on their own transform so only they turn; neighbours
            # counter-rotate like a real quad. Nothing here has a physics schema.
            spin = UsdGeom.Xform.Define(stage, f"{mount}/Spin")
            self._rotor_spin_ops.append((spin.AddRotateZOp(), 1.0 if (sx * sy) > 0 else -1.0))
            for blade_index, yaw_deg in enumerate((0.0, 90.0)):
                blade = sim_utils.CuboidCfg(
                    size=(40.0 * mm, 4.0 * mm, 0.8 * mm), visual_material=blade_material,
                )
                blade.func(f"{mount}/Spin/Blade{blade_index}", blade,
                           translation=(0.0, 0.0, 1.0 * mm),
                           orientation=self._yaw_quaternion(yaw_deg))

    def spin_rotors(self, phase_rad: float) -> None:
        """Turn the visual blades; no-op when the enlarged proxy is not attached."""

        for op, direction in getattr(self, "_rotor_spin_ops", ()):
            op.Set(math.degrees(direction * phase_rad))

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
        from .visual_assets import yaw_xyzw
        return yaw_xyzw(yaw_deg)

    @staticmethod
    def _local_to_world(
        center: Vector3,
        local_x_m: float,
        local_y_m: float,
        local_z_m: float,
        yaw_deg: float,
    ) -> Vector3:
        """Transform a feature-local point into the ENU presentation frame."""

        yaw = math.radians(yaw_deg)
        return (
            center[0] + math.cos(yaw) * local_x_m - math.sin(yaw) * local_y_m,
            center[1] + math.sin(yaw) * local_x_m + math.cos(yaw) * local_y_m,
            center[2] + local_z_m,
        )

    def _spawn_campus(self, features: Iterable[CampusFeature]) -> None:
        sim_utils.create_prim("/World/PRAHARI", "Xform")
        ground = sim_utils.CuboidCfg(
            size=(520.0, 360.0, 0.20),
            collision_props=sim_utils.CollisionPropertiesCfg(),
            visual_material=sim_utils.PreviewSurfaceCfg(
                diffuse_color=(0.19, 0.24, 0.20), roughness=0.96,
            ),
            physics_material=sim_utils.RigidBodyMaterialCfg(
                static_friction=1.0,
                dynamic_friction=0.82,
                restitution=0.0,
            ),
        )
        ground.func(
            "/World/PRAHARI/Ground", ground, translation=(0.0, 0.0, -0.10),
        )
        dome = sim_utils.DomeLightCfg(
            intensity=820.0,
            color=(0.70, 0.82, 1.0),
        )
        dome.func("/World/PRAHARI/Sky", dome)
        sun = sim_utils.DistantLightCfg(
            intensity=3900.0,
            color=(1.0, 0.88, 0.68),
            angle=0.45,
        )
        sun.func(
            "/World/PRAHARI/Sun",
            sun,
            rotation=(38.0, -24.0, -32.0),
        )
        fill = sim_utils.DistantLightCfg(
            intensity=520.0,
            color=(0.45, 0.62, 0.92),
            angle=1.8,
        )
        fill.func(
            "/World/PRAHARI/FillLight",
            fill,
            rotation=(-32.0, 18.0, 145.0),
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

        self._spawn_building_details(features)

        # A broad road deck, curbs, and lane dashes give the OSM boundary a
        # readable campus circulation spine without adding physics geometry.
        road_material = sim_utils.PreviewSurfaceCfg(
            diffuse_color=(0.07, 0.09, 0.12), roughness=0.92,
        )
        curb_material = sim_utils.PreviewSurfaceCfg(
            diffuse_color=(0.55, 0.58, 0.57), roughness=0.68,
        )
        lane_material = sim_utils.PreviewSurfaceCfg(
            diffuse_color=(0.96, 0.78, 0.24), emissive_color=(0.12, 0.07, 0.01),
            roughness=0.46,
        )
        road_deck = sim_utils.CuboidCfg(
            size=(420.0, 10.5, 0.06), visual_material=road_material,
        )
        road_deck.func(
            "/World/PRAHARI/Campus/MainRoadDeck", road_deck,
            translation=(15.0, -5.0, 0.15), orientation=self._yaw_quaternion(-18.0),
        )
        for side in (-1.0, 1.0):
            curb_label = "North" if side > 0 else "South"
            curb = sim_utils.CuboidCfg(
                size=(420.0, 0.34, 0.10), visual_material=curb_material,
            )
            curb.func(
                f"/World/PRAHARI/Campus/MainRoadCurb{curb_label}",
                curb,
                translation=self._local_to_world((15.0, -5.0, 0.0), 0.0, side * 5.55, 0.22, -18.0),
                orientation=self._yaw_quaternion(-18.0),
            )
        for index in range(15):
            dash = sim_utils.CuboidCfg(
                size=(9.0, 0.18, 0.035), visual_material=lane_material,
            )
            dash.func(
                f"/World/PRAHARI/Campus/MainRoadLaneDash{index:02d}",
                dash,
                translation=self._local_to_world(
                    (15.0, -5.0, 0.0), -182.0 + index * 26.0, 0.0, 0.255, -18.0,
                ),
                orientation=self._yaw_quaternion(-18.0),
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
            translation=(-10.0, -135.0, 0.25),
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

        # A presentation plaza makes the takeoff location feel intentional and
        # gives the camera a high-contrast foreground at the beginning of the story.
        plaza_material = sim_utils.PreviewSurfaceCfg(
            diffuse_color=(0.25, 0.29, 0.32), roughness=0.78, metallic=0.08,
        )
        plaza = sim_utils.CuboidCfg(
            size=(25.0, 25.0, 0.08), visual_material=plaza_material,
        )
        plaza.func(
            "/World/PRAHARI/Campus/LaunchPlaza", plaza,
            translation=(-10.0, -135.0, 0.18),
        )
        plaza_inlay = sim_utils.CylinderCfg(
            radius=7.9, height=0.04,
            visual_material=sim_utils.PreviewSurfaceCfg(
                diffuse_color=(0.04, 0.22, 0.32), emissive_color=(0.0, 0.025, 0.05),
                roughness=0.40,
            ),
        )
        plaza_inlay.func(
            "/World/PRAHARI/Campus/LaunchPlazaInlay", plaza_inlay,
            translation=(-10.0, -135.0, 0.24),
        )

    def _spawn_building_details(self, features: Iterable[CampusFeature]) -> None:
        """Add low-poly architectural detail while retaining the proxy masses."""

        roof_material = sim_utils.PreviewSurfaceCfg(
            diffuse_color=(0.07, 0.12, 0.17), metallic=0.16, roughness=0.38,
        )
        glass_material = sim_utils.PreviewSurfaceCfg(
            diffuse_color=(0.04, 0.19, 0.30), emissive_color=(0.0, 0.018, 0.035),
            metallic=0.30, roughness=0.20,
        )
        accent_material = sim_utils.PreviewSurfaceCfg(
            diffuse_color=(0.92, 0.48, 0.10), emissive_color=(0.035, 0.012, 0.0),
            metallic=0.10, roughness=0.40,
        )
        for feature in features:
            if feature.kind != "building":
                continue
            sx, sy, sz = feature.size_enu_m
            cx, cy, cz = feature.center_enu_m
            roof = sim_utils.CuboidCfg(
                size=(sx + 1.4, sy + 1.4, 0.30), visual_material=roof_material,
            )
            roof.func(
                f"/World/PRAHARI/Architecture/{feature.feature_id}_roof", roof,
                translation=(cx, cy, cz + sz * 0.5 + 0.16),
                orientation=self._yaw_quaternion(feature.yaw_deg),
            )
            for band_index, height_fraction in enumerate((0.25, 0.50, 0.75), start=1):
                band = sim_utils.CuboidCfg(
                    size=(sx * 0.84, 0.11, 1.05), visual_material=glass_material,
                )
                band.func(
                    f"/World/PRAHARI/Architecture/{feature.feature_id}_glass_{band_index}",
                    band,
                    translation=self._local_to_world(
                        feature.center_enu_m, 0.0, sy * 0.5 + 0.08,
                        -sz * 0.5 + sz * height_fraction, feature.yaw_deg,
                    ),
                    orientation=self._yaw_quaternion(feature.yaw_deg),
                )
            for fin_index, fraction in enumerate((-0.34, 0.0, 0.34), start=1):
                fin = sim_utils.CuboidCfg(
                    size=(0.34, 0.16, sz * 0.86), visual_material=accent_material,
                )
                fin.func(
                    f"/World/PRAHARI/Architecture/{feature.feature_id}_fin_{fin_index}",
                    fin,
                    translation=self._local_to_world(
                        feature.center_enu_m, sx * fraction, sy * 0.5 + 0.16, 0.0,
                        feature.yaw_deg,
                    ),
                    orientation=self._yaw_quaternion(feature.yaw_deg),
                )

    def _spawn_landscape(self) -> None:
        """Create a sparse, low-poly landscape layer for depth and scale."""

        trunk_material = sim_utils.PreviewSurfaceCfg(
            diffuse_color=(0.24, 0.12, 0.06), roughness=0.92,
        )
        canopy_materials = (
            sim_utils.PreviewSurfaceCfg(
                diffuse_color=(0.08, 0.28, 0.14), roughness=0.88,
            ),
            sim_utils.PreviewSurfaceCfg(
                diffuse_color=(0.12, 0.38, 0.18), roughness=0.84,
            ),
            sim_utils.PreviewSurfaceCfg(
                diffuse_color=(0.18, 0.45, 0.20), roughness=0.82,
            ),
        )
        tree_positions = (
            (-74.0, -60.0), (-61.0, -78.0), (40.0, -61.0), (56.0, -77.0),
            (-94.0, -106.0), (32.0, -108.0), (-82.0, 46.0), (76.0, 48.0),
            (-108.0, 148.0), (82.0, 115.0),
        )
        for index, (x_m, y_m) in enumerate(tree_positions):
            trunk = sim_utils.CylinderCfg(
                radius=0.16 if index % 3 else 0.20,
                height=1.8,
                visual_material=trunk_material,
            )
            trunk.func(
                f"/World/PRAHARI/Landscape/Tree{index:02d}_Trunk",
                trunk,
                translation=(x_m, y_m, 0.9),
            )
            canopy = sim_utils.ConeCfg(
                radius=1.55 + 0.16 * (index % 3),
                height=3.3 + 0.25 * (index % 2),
                visual_material=canopy_materials[index % len(canopy_materials)],
            )
            canopy.func(
                f"/World/PRAHARI/Landscape/Tree{index:02d}_Canopy",
                canopy,
                translation=(x_m, y_m, 2.65),
            )
            crown = sim_utils.SphereCfg(
                radius=0.72,
                visual_material=canopy_materials[(index + 1) % len(canopy_materials)],
            )
            crown.func(
                f"/World/PRAHARI/Landscape/Tree{index:02d}_Crown",
                crown,
                translation=(x_m, y_m, 3.85),
            )

        shrub_material = sim_utils.PreviewSurfaceCfg(
            diffuse_color=(0.20, 0.48, 0.20), roughness=0.90,
        )
        shrub_positions = (
            (-48.0, -68.0), (-44.0, -68.8), (-40.0, -69.0),
            (44.0, -70.0), (48.0, -70.4), (52.0, -71.0),
            (-54.0, 2.0), (-49.0, 1.6), (44.0, 3.0), (49.0, 2.6),
        )
        for index, (x_m, y_m) in enumerate(shrub_positions):
            shrub = sim_utils.SphereCfg(radius=0.48, visual_material=shrub_material)
            shrub.func(
                f"/World/PRAHARI/Landscape/Shrub{index:02d}",
                shrub,
                translation=(x_m, y_m, 0.46),
            )

    def _spawn_street_furniture(self) -> None:
        """Add compact lamps, benches, and an entry sign for visual wayfinding."""

        post_material = sim_utils.PreviewSurfaceCfg(
            diffuse_color=(0.10, 0.13, 0.16), metallic=0.50, roughness=0.30,
        )
        lamp_material = sim_utils.PreviewSurfaceCfg(
            diffuse_color=(1.0, 0.72, 0.30),
            emissive_color=(0.42, 0.16, 0.025),
            roughness=0.20,
        )
        for index, local_x_m in enumerate((-145.0, -95.0, -45.0, 5.0, 55.0, 105.0, 155.0)):
            for side in (-1.0, 1.0):
                label = "South" if side < 0.0 else "North"
                base = self._local_to_world(
                    (15.0, -5.0, 0.0), local_x_m, side * 7.4, 0.0, -18.0,
                )
                pole = sim_utils.CylinderCfg(
                    radius=0.075, height=4.4, visual_material=post_material,
                )
                pole.func(
                    f"/World/PRAHARI/Furniture/Lamp{index:02d}_{label}_Pole",
                    pole,
                    translation=(base[0], base[1], 2.2),
                )
                arm = sim_utils.CuboidCfg(
                    size=(1.0, 0.10, 0.10), visual_material=post_material,
                )
                arm.func(
                    f"/World/PRAHARI/Furniture/Lamp{index:02d}_{label}_Arm",
                    arm,
                    translation=self._local_to_world(
                        (15.0, -5.0, 0.0), local_x_m + 0.40, side * 7.4,
                        4.35, -18.0,
                    ),
                    orientation=self._yaw_quaternion(-18.0),
                )
                bulb = sim_utils.SphereCfg(radius=0.19, visual_material=lamp_material)
                bulb.func(
                    f"/World/PRAHARI/Furniture/Lamp{index:02d}_{label}_Bulb",
                    bulb,
                    translation=self._local_to_world(
                        (15.0, -5.0, 0.0), local_x_m + 0.85, side * 7.4,
                        4.32, -18.0,
                    ),
                )

        bench_material = sim_utils.PreviewSurfaceCfg(
            diffuse_color=(0.32, 0.18, 0.08), roughness=0.62,
        )
        bench_support = sim_utils.PreviewSurfaceCfg(
            diffuse_color=(0.12, 0.15, 0.18), metallic=0.35, roughness=0.35,
        )
        for index, (x_m, y_m) in enumerate(((-57.0, -64.0), (46.0, -64.0), (-52.0, 5.0), (48.0, 5.0))):
            seat = sim_utils.CuboidCfg(
                size=(2.8, 0.55, 0.16), visual_material=bench_material,
            )
            seat.func(
                f"/World/PRAHARI/Furniture/Bench{index:02d}_Seat",
                seat,
                translation=(x_m, y_m, 0.98),
            )
            for leg_index, offset_x_m in enumerate((-0.9, 0.9)):
                leg = sim_utils.CuboidCfg(
                    size=(0.14, 0.42, 0.92), visual_material=bench_support,
                )
                leg.func(
                    f"/World/PRAHARI/Furniture/Bench{index:02d}_Leg{leg_index}",
                    leg,
                    translation=(x_m + offset_x_m, y_m, 0.50),
                )

        # A compact entry portal anchors the launch plaza without claiming a
        # surveyed campus gate; all pieces are visual-only.
        sign_material = sim_utils.PreviewSurfaceCfg(
            diffuse_color=(0.05, 0.13, 0.20), metallic=0.22, roughness=0.30,
        )
        sign_accent = sim_utils.PreviewSurfaceCfg(
            diffuse_color=(0.98, 0.58, 0.14), emissive_color=(0.10, 0.025, 0.0),
            roughness=0.30,
        )
        for index, x_m in enumerate((-20.5, 0.5)):
            column = sim_utils.CuboidCfg(
                size=(0.70, 0.70, 4.8), visual_material=sign_material,
            )
            column.func(
                f"/World/PRAHARI/Furniture/EntryPortalColumn{index}",
                column,
                translation=(x_m, -143.0, 2.4),
            )
        header = sim_utils.CuboidCfg(
            size=(21.0, 0.72, 0.72), visual_material=sign_material,
        )
        header.func(
            "/World/PRAHARI/Furniture/EntryPortalHeader",
            header,
            translation=(-10.0, -143.0, 4.78),
        )
        sign_strip = sim_utils.CuboidCfg(
            size=(17.0, 0.08, 0.12), visual_material=sign_accent,
        )
        sign_strip.func(
            "/World/PRAHARI/Furniture/EntryPortalAccent",
            sign_strip,
            translation=(-10.0, -143.38, 4.78),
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
            color = colors[(index - 1) % len(colors)]
            pad = sim_utils.CylinderCfg(
                radius=0.55,
                height=0.06,
                visual_material=sim_utils.PreviewSurfaceCfg(
                    diffuse_color=(0.07, 0.10, 0.13), metallic=0.22, roughness=0.36,
                ),
            )
            pad.func(
                f"/World/PRAHARI/Inspection/Route{index:02d}_Pad",
                pad,
                translation=(point[0], point[1], 0.18),
            )
            stem = sim_utils.CylinderCfg(
                radius=0.035,
                height=max(0.25, point[2] - 0.30),
                visual_material=sim_utils.PreviewSurfaceCfg(
                    diffuse_color=color,
                    emissive_color=tuple(0.12 * value for value in color),
                    opacity=0.62,
                ),
            )
            stem.func(
                f"/World/PRAHARI/Inspection/Route{index:02d}_Stem",
                stem,
                translation=(point[0], point[1], point[2] * 0.5),
            )
            marker = sim_utils.SphereCfg(
                radius=0.18,
                visual_material=sim_utils.PreviewSurfaceCfg(
                    diffuse_color=color,
                    emissive_color=tuple(0.10 * value for value in color),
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
            diffuse_color=(0.20, 0.23, 0.26),
            roughness=0.82,
            metallic=0.05,
        )
        path_edge_material = sim_utils.PreviewSurfaceCfg(
            diffuse_color=(0.04, 0.46, 0.58),
            emissive_color=(0.0, 0.045, 0.07),
            roughness=0.48,
        )
        for index, (start, end) in enumerate(zip(route_xy, route_xy[1:]), start=1):
            dx, dy = end[0] - start[0], end[1] - start[1]
            length = math.hypot(dx, dy)
            yaw_deg = math.degrees(math.atan2(dy, dx))
            center = (0.5 * (start[0] + end[0]), 0.5 * (start[1] + end[1]), 0.0)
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
                orientation=self._yaw_quaternion(yaw_deg),
            )
            for edge_index, side in enumerate((-1.0, 1.0)):
                edge = sim_utils.CuboidCfg(
                    size=(length, 0.075, 0.045), visual_material=path_edge_material,
                )
                edge.func(
                    f"/World/PRAHARI/Inspection/Path{index:02d}_Edge{edge_index}",
                    edge,
                    translation=self._local_to_world(center, 0.0, side * 0.84, 0.16, yaw_deg),
                    orientation=self._yaw_quaternion(yaw_deg),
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
        pavilion_roof = sim_utils.CuboidCfg(
            size=(7.8, 5.8, 0.24),
            visual_material=sim_utils.PreviewSurfaceCfg(
                diffuse_color=(0.08, 0.14, 0.20), metallic=0.24, roughness=0.32,
            ),
        )
        pavilion_roof.func(
            "/World/PRAHARI/Inspection/MaintenancePavilionRoof",
            pavilion_roof,
            translation=(-26.0, -105.0, 3.66),
            orientation=self._yaw_quaternion(18.0),
        )
        pavilion_trim = sim_utils.CuboidCfg(
            size=(7.1, 0.14, 0.16),
            visual_material=sim_utils.PreviewSurfaceCfg(
                diffuse_color=(0.98, 0.55, 0.12), emissive_color=(0.08, 0.018, 0.0),
                roughness=0.35,
            ),
        )
        pavilion_trim.func(
            "/World/PRAHARI/Inspection/MaintenancePavilionTrim",
            pavilion_trim,
            translation=(-25.25, -107.34, 2.70),
            orientation=self._yaw_quaternion(18.0),
        )
        door_material = sim_utils.PreviewSurfaceCfg(
            diffuse_color=(0.03, 0.10, 0.16), metallic=0.22, roughness=0.28,
        )
        door = sim_utils.CuboidCfg(size=(1.05, 0.12, 2.12), visual_material=door_material)
        door.func(
            "/World/PRAHARI/Inspection/MaintenancePavilionDoor",
            door,
            translation=self._local_to_world((-26.0, -105.0, 0.0), 2.0, -2.47, 1.18, 18.0),
            orientation=self._yaw_quaternion(18.0),
        )
        pillar_material = sim_utils.PreviewSurfaceCfg(
            diffuse_color=(0.68, 0.54, 0.34), metallic=0.08, roughness=0.58,
        )
        for index, (local_x_m, local_y_m) in enumerate(
            ((-3.0, -2.32), (3.0, -2.32), (-3.0, 2.32), (3.0, 2.32)),
        ):
            pillar = sim_utils.CylinderCfg(
                radius=0.12, height=3.2, visual_material=pillar_material,
            )
            pillar.func(
                f"/World/PRAHARI/Inspection/MaintenancePavilionPillar{index}",
                pillar,
                translation=self._local_to_world(
                    (-26.0, -105.0, 0.0), local_x_m, local_y_m, 1.70, 18.0,
                ),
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
        panel_grid_material = sim_utils.PreviewSurfaceCfg(
            diffuse_color=(0.48, 0.60, 0.72),
            emissive_color=(0.015, 0.025, 0.04),
            metallic=0.28,
            roughness=0.30,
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
                for grid_index, local_x_m in enumerate((-1.15, 0.0, 1.15)):
                    grid_line = sim_utils.CuboidCfg(
                        size=(0.035, 1.52, 0.025), visual_material=panel_grid_material,
                    )
                    grid_line.func(
                        f"/World/PRAHARI/Inspection/SolarGridV_{row}_{column}_{grid_index}",
                        grid_line,
                        translation=self._local_to_world(
                            (x_m, y_m, 0.0), local_x_m, 0.0, 1.085, -8.0,
                        ),
                        orientation=self._yaw_quaternion(-8.0),
                    )
                grid_line = sim_utils.CuboidCfg(
                    size=(3.52, 0.035, 0.025), visual_material=panel_grid_material,
                )
                grid_line.func(
                    f"/World/PRAHARI/Inspection/SolarGridH_{row}_{column}",
                    grid_line,
                    translation=self._local_to_world(
                        (x_m, y_m, 0.0), 0.0, 0.0, 1.085, -8.0,
                    ),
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
        mast_arm = sim_utils.CuboidCfg(
            size=(4.8, 0.18, 0.18), visual_material=mast_material,
        )
        mast_arm.func(
            "/World/PRAHARI/Inspection/UtilityMastCrossArm",
            mast_arm,
            translation=(20.0, -78.0, 4.62),
        )
        for index, x_m in enumerate((17.7, 22.3)):
            mast_light = sim_utils.SphereCfg(
                radius=0.22,
                visual_material=sim_utils.PreviewSurfaceCfg(
                    diffuse_color=(0.98, 0.30, 0.08),
                    emissive_color=(0.20, 0.015, 0.0),
                ),
            )
            mast_light.func(
                f"/World/PRAHARI/Inspection/UtilityMastLight{index}",
                mast_light,
                translation=(x_m, -78.0, 4.78),
            )

    def follow_camera(self, position_enu_m: Vector3) -> None:
        """Use a cinematic, slightly elevated follow camera with campus context."""

        x_m, y_m, z_m = position_enu_m
        self.sim.set_camera_view(
            (x_m + 5.5, y_m - 10.5, z_m + 5.8),
            (x_m + 0.5, y_m + 2.5, max(0.85, z_m + 0.8)),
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
