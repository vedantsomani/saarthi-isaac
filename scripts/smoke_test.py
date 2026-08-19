"""Bounded Isaac Lab smoke test for launch, Crazyflie, pose, wrench, stepping, and shutdown."""

from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))

from isaaclab.app import AppLauncher

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument("--steps", type=int, default=120)
AppLauncher.add_app_launcher_args(parser)
args = parser.parse_args()

app_launcher = AppLauncher(args)
simulation_app = app_launcher.app

from saarthi.config import load_project_config
from saarthi.sim.vehicle import CrazyflieVehicle
from saarthi.sim.world import SaarthiWorld


def main() -> int:
    config = load_project_config(ROOT)
    world = SaarthiWorld(config["simulation"], config["mission"], config["vehicle"])
    world.sim.reset()
    vehicle = CrazyflieVehicle(world.robot, str(config["simulation"]["device"]))
    vehicle.initialize()
    initial = vehicle.read_state()
    for step in range(args.steps):
        # Slightly super-hover thrust proves that an action changes the physical state.
        thrust_ratio = 1.10 if step < args.steps - 20 else 1.0
        vehicle.apply_body_wrench(vehicle.mass * 9.81 * thrust_ratio)
        world.sim.step()
        vehicle.update(world.dt)
    final = vehicle.read_state()
    finite = all(math.isfinite(value) for value in (*final.position, *final.velocity, *final.quaternion))
    moved = final.position[2] > initial.position[2] + 0.01
    result = {
        "simulator_launched": True,
        "asset_loaded": vehicle.mass > 0.0,
        "steps": args.steps,
        "initial_position": initial.position,
        "final_position": final.position,
        "position_readable": finite,
        "force_applied": moved,
        "mass_kg": vehicle.mass,
    }
    (ROOT / "logs").mkdir(exist_ok=True)
    (ROOT / "logs" / "smoke_result.json").write_text(json.dumps(result, indent=2), encoding="utf-8")
    print("SMOKE_PASS" if finite and moved else "SMOKE_FAIL", json.dumps(result), flush=True)
    return 0 if finite and moved else 1


try:
    exit_code = main()
finally:
    simulation_app.close()
raise SystemExit(exit_code)

