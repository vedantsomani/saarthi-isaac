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
parser.add_argument("--environment-usd",type=Path,default=None)
parser.add_argument("--physics-dt",type=float,default=None)
AppLauncher.add_app_launcher_args(parser)
args = parser.parse_args()
from saarthi.sim.runtime import select_installed_experience
select_installed_experience(args)

app_launcher = AppLauncher(args)
simulation_app = app_launcher.app

from saarthi.config import load_project_config
from saarthi.sim.vehicle import CrazyflieVehicle
from saarthi.sim.world import SaarthiWorld


def main() -> int:
    config = load_project_config(ROOT)
    if args.environment_usd is not None:
        config["simulation"]["environment_usd"]=str(args.environment_usd.resolve(strict=True))
    if args.physics_dt is not None:
        if not .002<=args.physics_dt<=.02: raise ValueError("Invalid physics step")
        config["simulation"]["physics_dt"]=args.physics_dt
    world = SaarthiWorld(config["simulation"], config["mission"], config["vehicle"])
    probe=None
    if args.environment_usd is not None:
        import isaaclab.sim as sim_utils
        from isaaclab.assets import RigidObject, RigidObjectCfg
        probe=RigidObject(RigidObjectCfg(prim_path="/World/FactoryGravityProbe",
            spawn=sim_utils.SphereCfg(radius=.05,
                rigid_props=sim_utils.RigidBodyPropertiesCfg(),
                collision_props=sim_utils.CollisionPropertiesCfg(),
                mass_props=sim_utils.MassPropertiesCfg(mass=.1)),
            init_state=RigidObjectCfg.InitialStateCfg(pos=(-2.2,-2.2,2))))
    world.sim.reset()
    vehicle = CrazyflieVehicle(world.robot, str(config["simulation"]["device"]))
    vehicle.initialize()
    initial = vehicle.read_state()
    probe_early=None
    probe_initial=(float(probe.data.root_pos_w.torch[0,2].item()),
                   float(probe.data.root_lin_vel_w.torch[0,2].item())) if probe else None
    for step in range(args.steps):
        # Slightly super-hover thrust proves that an action changes the physical state.
        thrust_ratio = 1.10 if step < args.steps - 20 else 1.0
        vehicle.apply_body_wrench(vehicle.mass * 9.81 * thrust_ratio)
        world.sim.step()
        vehicle.update(world.dt)
        if probe:
            probe.update(world.dt)
            if step==14: probe_early=float(probe.data.root_pos_w.torch[0,2].item())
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
        "physics_dt_s":world.dt,
    }
    physics_pass=True
    if probe:
        early_expected=probe_initial[0]+probe_initial[1]*(15*world.dt)-.5*9.81*(15*world.dt)**2
        rest=float(probe.data.root_pos_w.torch[0,2].item())
        speed=float(probe.data.root_lin_vel_w.torch[0].norm().item())
        physics_pass=(probe_early is not None and abs(probe_early-early_expected)<.04
                      and .07<rest<.15 and speed<.1)
        result["factory_physics"]={"gravity_expected_z_m":early_expected,
            "gravity_measured_z_m":probe_early,"resting_center_z_m":rest,
            "resting_speed_m_s":speed,"passed":physics_pass,
            "factory":world.factory_metadata}
    (ROOT / "logs").mkdir(exist_ok=True)
    (ROOT / "logs" / "smoke_result.json").write_text(json.dumps(result, indent=2), encoding="utf-8")
    print("SMOKE_PASS" if finite and moved and physics_pass else "SMOKE_FAIL", json.dumps(result), flush=True)
    return 0 if finite and moved and physics_pass else 1


try:
    exit_code = main()
finally:
    simulation_app.close()
raise SystemExit(exit_code)

