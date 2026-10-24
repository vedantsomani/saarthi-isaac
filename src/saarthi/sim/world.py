"""Professional, lightweight Isaac Lab test arena."""

from __future__ import annotations

from typing import Any

import isaaclab.sim as sim_utils
from isaaclab.assets import Articulation
from isaaclab.sim import SimulationContext
from isaaclab_assets import CRAZYFLIE_CFG

from .obstacles import spawn_obstacles


class SaarthiWorld:
    def __init__(self, simulation_cfg: dict[str, Any], mission_cfg: dict[str, Any], vehicle_cfg: dict[str, Any]) -> None:
        self.dt = float(simulation_cfg["physics_dt"])
        sim_cfg = sim_utils.SimulationCfg(dt=self.dt, render_interval=int(simulation_cfg.get("render_interval", 1)), device=str(simulation_cfg["device"]))
        if simulation_cfg.get("environment_usd"):
            from isaaclab_physx.physics import PhysxCfg
            sim_cfg.physics = PhysxCfg(enable_ccd=False, min_position_iteration_count=8,
                                      min_velocity_iteration_count=2, deterministic=True)
        self.sim = SimulationContext(sim_cfg)
        camera = simulation_cfg["camera"]
        self.sim.set_camera_view(camera["eye"], camera["target"])

        self._spawn_arena(mission_cfg)
        self.factory_metadata = None
        if simulation_cfg.get("environment_usd"):
            import omni.usd
            from .factory_scene import reference_factory
            self.factory_metadata = reference_factory(omni.usd.get_context().get_stage(), simulation_cfg["environment_usd"])
        graphics = simulation_cfg.get("graphics", "realistic")
        if graphics not in {"classic", "realistic"}:
            raise ValueError("graphics must be classic or realistic")
        if self.factory_metadata is not None:
            from .realism import configure_world_viewport
            configure_world_viewport()
            self.graphics_metadata = {"scene": "factory", "style": "baked_blender"}
        elif graphics == "realistic":
            import omni.usd
            from .realism import apply_realism, configure_world_viewport
            self.graphics_metadata = apply_realism(omni.usd.get_context().get_stage(), scene="arena")
            configure_world_viewport()
        else:
            self.graphics_metadata = {"scene": "arena", "style": "classic"}
        robot_cfg = CRAZYFLIE_CFG.replace(prim_path="/World/SaarthiCrazyflie")
        # IDLE begins with unpowered motors. Stock ±200 rad/s rotor velocities
        # inject angular momentum during the initial ground contact on Sim 6.1.
        robot_cfg.init_state.joint_vel = {".*": 0.0}
        robot_cfg.init_state.pos = tuple(float(v) for v in vehicle_cfg["start_position"])
        robot_cfg.spawn.func(
            "/World/SaarthiCrazyflie",
            robot_cfg.spawn,
            translation=robot_cfg.init_state.pos,
        )
        self.robot = Articulation(robot_cfg)

    @staticmethod
    def _spawn_arena(mission_cfg: dict[str, Any]) -> None:
        sim_utils.create_prim("/World/Arena", "Xform")
        ground = sim_utils.GroundPlaneCfg(
            color=(0.16, 0.18, 0.20),
            physics_material=sim_utils.RigidBodyMaterialCfg(
                static_friction=1.0,
                dynamic_friction=0.8,
                restitution=0.0,
            ),
        )
        ground.func("/World/Arena/Ground", ground)
        sim_utils.DomeLightCfg(intensity=1200.0, color=(0.82, 0.86, 1.0)).func("/World/Arena/DomeLight", sim_utils.DomeLightCfg(intensity=1200.0, color=(0.82, 0.86, 1.0)))
        distant = sim_utils.DistantLightCfg(intensity=2600.0, color=(1.0, 0.92, 0.78))
        distant.func("/World/Arena/KeyLight", distant, translation=(4.0, -4.0, 8.0))

        home = sim_utils.CylinderCfg(
            radius=0.42,
            height=0.025,
            visual_material=sim_utils.PreviewSurfaceCfg(diffuse_color=(0.08, 0.68, 0.26)),
        )
        home.func("/World/Arena/Home", home, translation=(0.0, 0.0, 0.015))

        waypoint_materials = [(0.12, 0.55, 1.0), (0.72, 0.28, 1.0), (1.0, 0.65, 0.08)]
        all_waypoints = [{"name": "Takeoff", "position": mission_cfg["takeoff"]}, *mission_cfg["waypoints"]]
        for index, waypoint in enumerate(all_waypoints):
            sphere = sim_utils.SphereCfg(
                radius=0.10,
                visual_material=sim_utils.PreviewSurfaceCfg(
                    diffuse_color=waypoint_materials[index % len(waypoint_materials)],
                    opacity=0.85,
                ),
            )
            sphere.func(
                f"/World/Arena/Waypoints/{waypoint['name']}",
                sphere,
                translation=tuple(float(v) for v in waypoint["position"]),
            )

        # Low perimeter posts provide depth and scale without expensive scene assets.
        post_cfg = sim_utils.CylinderCfg(
            radius=0.045,
            height=1.0,
            visual_material=sim_utils.PreviewSurfaceCfg(diffuse_color=(0.32, 0.36, 0.42)),
        )
        for index, (x, y) in enumerate(((-1.5, -1.5), (4.5, -1.5), (4.5, 4.5), (-1.5, 4.5))):
            post_cfg.func(f"/World/Arena/ReferencePosts/Post{index}", post_cfg, translation=(x, y, 0.5))

        spawn_obstacles(mission_cfg["obstacles"])

