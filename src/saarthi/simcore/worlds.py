"""World catalogue. Each world is one obstacle list used by physics, sensors and rendering.

- test_range: compact offline range with containers, poles, gates and textured pads.
- bennett: BENNETT-INSPIRED campus. Building footprints are traced from Bennett University's
  published campus plan (configs/bennett_replica.json, scale bar 130 m / 244 px); heights
  are estimated from visible storeys, not surveyed; trees are procedurally placed (not
  mapped). It is not an accurate reconstruction or a survey; no imagery or elevation data
  was used. Origin: the plan's "Zero Point Circle".
- indoor: GPS-denied indoor course (hall with corridors, pillars, racks and a ceiling).
"""
from __future__ import annotations

import math
import random

from .world import Cylinder, Prism, World


def _box(name, cx, cy, sx, sy, base, top, yaw_deg=0.0, material="concrete") -> Prism:
    c, s = math.cos(math.radians(yaw_deg)), math.sin(math.radians(yaw_deg))
    pts = []
    for dx, dy in ((-sx / 2, -sy / 2), (sx / 2, -sy / 2), (sx / 2, sy / 2), (-sx / 2, sy / 2)):
        pts.append((cx + c * dx - s * dy, cy + s * dx + c * dy))
    return Prism(name, pts, base, top, material)


def test_range() -> World:
    obs = []
    rng = random.Random(4)
    colours = ["container_red", "container_blue", "container_green", "container_orange"]
    for i in range(10):
        x, y = -40 + 9 * i, 35 + rng.uniform(-3, 3)
        obs.append(_box(f"container_{i}", x, y, 6.1, 2.44, 0, 2.6, rng.uniform(-8, 8), colours[i % 4]))
        if i % 3 == 0:
            obs.append(_box(f"container_{i}_top", x, y, 6.1, 2.44, 2.6, 5.2, rng.uniform(-3, 3), colours[(i + 1) % 4]))
    for i in range(8):
        obs.append(Cylinder(f"pole_{i}", (30 + 6 * (i % 4), -20 - 8 * (i // 4)), 0.15, 0, 6.0, "pole"))
    for i, x in enumerate((-20, 0, 20)):  # gates: two posts and a top bar
        obs.append(_box(f"gate_{i}_l", x - 2.5, -30, 0.3, 0.3, 0, 4, material="gate"))
        obs.append(_box(f"gate_{i}_r", x + 2.5, -30, 0.3, 0.3, 0, 4, material="gate"))
        obs.append(_box(f"gate_{i}_top", x, -30, 5.3, 0.3, 4, 4.4, material="gate"))
    obs.append(_box("hangar", -55, -45, 24, 18, 0, 8, 0, "hangar"))
    obs.append(_box("control_hut", 12, 12, 5, 4, 0, 3, 15, "brick"))
    for i in range(12):
        x, y = rng.uniform(-90, 90), rng.uniform(55, 90)
        obs.append(Cylinder(f"tree_{i}_trunk", (x, y), 0.25, 0, 3.0, "trunk"))
        obs.append(Cylinder(f"tree_{i}_crown", (x, y), rng.uniform(1.8, 2.8), 2.5, rng.uniform(7, 10), "foliage"))
    return World("test_range", obs, extent_m=200, label="Offline test range (synthetic)", ground_material="grass")


def bennett(seed: int = 21) -> World:
    from saarthi.sim.bennett_replica import load_plan, point_inside
    plan = load_plan()
    obs = []
    for b in plan["buildings"]:
        obs.append(Prism(b["id"], [tuple(p) for p in b["polygon_m"]], 0.0, float(b["height_m"]), b["profile"]))
    rng = random.Random(seed)
    footprints = [b["polygon_m"] for b in plan["buildings"]]
    placed = 0
    for road in plan["roads"]:
        pts = road["points_m"]
        for (ax, ay), (bx, by) in zip(pts, pts[1:]):
            length = math.hypot(bx - ax, by - ay)
            nx, ny = -(by - ay) / length, (bx - ax) / length
            for k in range(int(length // 18)):
                f = (k + 0.5) * 18 / length
                for side in (-1, 1):
                    off = road["width_m"] / 2 + 4.0
                    x, y = ax + f * (bx - ax) + side * nx * off, ay + f * (by - ay) + side * ny * off
                    if any(point_inside((x, y), fp) for fp in footprints):
                        continue
                    if any(math.hypot(x - o.center[0], y - o.center[1]) < 6 for o in obs if isinstance(o, Cylinder)):
                        continue
                    r = rng.uniform(2.0, 3.2)
                    obs.append(Cylinder(f"tree_{placed}_trunk", (x, y), 0.3, 0, 3.0, "trunk"))
                    obs.append(Cylinder(f"tree_{placed}_crown", (x, y), r, 2.6, rng.uniform(8, 12), "foliage"))
                    placed += 1
    return World("bennett", obs, extent_m=520,
                 label="Bennett-inspired campus: footprints traced from the published campus plan; heights estimated; "
                       "trees procedural; not a survey", ground_material="campus")


def indoor() -> World:
    obs = []
    L, W, H, t = 40.0, 24.0, 7.0, 0.3
    obs += [_box("wall_s", 0, -W / 2, L + t, t, 0, H, material="wall"), _box("wall_n", 0, W / 2, L + t, t, 0, H, material="wall"),
            _box("wall_w", -L / 2, 0, t, W, 0, H, material="wall"), _box("wall_e", L / 2, 0, t, W, 0, H, material="wall")]
    obs.append(_box("ceiling", 0, 0, L + t, W + t, H, H + 0.3, material="ceiling"))
    # Corridor partitions with door gaps.
    obs += [_box("partition_a1", -8, -6, t, 10, 0, 4.5, material="drywall"), _box("partition_a2", -8, 7.5, t, 9, 0, 4.5, material="drywall"),
            _box("partition_b1", 6, -2, 16, t, 0, 4.5, material="drywall")]
    for i in range(4):
        for j in range(2):
            obs.append(Cylinder(f"pillar_{i}_{j}", (-15 + 10 * i, -6 + 12 * j), 0.35, 0, H, "pillar"))
    for i in range(3):
        obs.append(_box(f"rack_{i}", 10 + 3.2 * i, 7, 1.0, 6.0, 0, 3.5, material="rack"))
    obs.append(_box("crate_stack", -14, 6, 2.0, 2.0, 0, 2.0, 20, "crate"))
    return World("indoor", obs, extent_m=30, label="Indoor GPS-denied course (synthetic)", ground_material="floor")


def coastal() -> World:
    """Fictional coastal promenade; static solids are shared with the sensor renderer."""
    obs = []
    for i in range(9):
        y = -145 + i * 36
        obs.append(_box(f"coastal_hotel_{i}", -48, y, 24, 26, 0, 12 + (i % 4) * 4,
                        material="concrete"))
        for side in (-1, 1):
            x = 10 + side * 11
            obs.append(Cylinder(f"palm_{i}_{side}_trunk", (x, y), 0.28, 0, 8., "trunk"))
            obs.append(Cylinder(f"palm_{i}_{side}_crown", (x, y), 3.4, 7.2, 10.2, "foliage"))
    return World("coastal", obs, extent_m=320,
                 label="Fictional coastal promenade; procedural architecture; water is visual only",
                 ground_material="concrete")


from .foothills import build as foothills

WORLDS = {"test_range": test_range, "bennett": bennett, "indoor": indoor, "coastal": coastal, "foothills": foothills}


def load(name: str) -> World:
    try:
        return WORLDS[name]()
    except KeyError:
        raise ValueError(f"unknown world {name!r}; choose from {sorted(WORLDS)}") from None
