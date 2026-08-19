"""Arena obstacle spawning."""

from __future__ import annotations

from typing import Any

import isaaclab.sim as sim_utils


def spawn_obstacles(obstacle_configs: list[dict[str, Any]]) -> None:
    for obstacle in obstacle_configs:
        cfg = sim_utils.CuboidCfg(
            size=tuple(float(v) for v in obstacle["size"]),
            collision_props=sim_utils.CollisionPropertiesCfg(),
            visual_material=sim_utils.PreviewSurfaceCfg(diffuse_color=(0.72, 0.18, 0.12)),
        )
        name = str(obstacle["name"]).replace(" ", "_")
        cfg.func(
            f"/World/Arena/Obstacles/{name}",
            cfg,
            translation=tuple(float(v) for v in obstacle["center"]),
        )

