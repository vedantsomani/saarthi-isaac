"""Explicit single-drone blackbox integration using existing Isaac world/control.

Independent of the protected mission runner. --smoke-seconds is a separate bounded
integration run; default runs a takeoff/hover/move/fault or land scenario.
"""
import argparse
import math
import json
import os
from pathlib import Path
import sys
import traceback
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT/"src"))
from isaaclab.app import AppLauncher
parser=argparse.ArgumentParser(description=__doc__)
parser.add_argument("--scenario",choices=["normal","hard_impact","loss_of_control","rapid_altitude_loss","manual"],default="hard_impact")
parser.add_argument("--fault",default=None)
parser.add_argument("--output",type=Path,default=ROOT/"logs/blackbox_isaac")
parser.add_argument("--monitor",action="store_true")
parser.add_argument("--smoke-seconds",type=float,default=None)
parser.add_argument("--environment-usd",type=Path,default=None)
AppLauncher.add_app_launcher_args(parser);parser.set_defaults(visualizer=["kit"])
args=parser.parse_args()
from saarthi.sim.runtime import select_installed_experience
select_installed_experience(args)
launcher=AppLauncher(args);app=launcher.app
from saarthi.config import load_project_config
from saarthi.sim.world import SaarthiWorld
from saarthi.sim.vehicle import CrazyflieVehicle
from saarthi.control.controller import GeometricPositionController
from saarthi.blackbox.bridge import Recorder,Trigger
from saarthi.blackbox.telemetry_adapter import TelemetryAdapter,isaac_acceleration
from saarthi.blackbox.fault_injection import FaultInjector
from saarthi.blackbox.scenarios import SCENARIO_FAULT,EXPECTED,configuration
from saarthi.blackbox.isaac_scenario import flight_target
from saarthi.blackbox.decoder import decode,export_csv,report
from saarthi.blackbox.analysis import analyze
from saarthi.blackbox.monitor import display
def main():
    config=load_project_config(ROOT);sim=config["simulation"];sim["physics_dt"]=.01
    if args.environment_usd:
        sim["environment_usd"]=str(args.environment_usd.resolve(strict=True))
        sim["camera"]={"eye":[9,-14,7],"target":[1.5,1.5,1.2]}
    world=SaarthiWorld(sim,config["mission"],config["vehicle"]);world.sim.reset()
    vehicle=CrazyflieVehicle(world.robot,str(sim["device"]));vehicle.initialize()
    controller=GeometricPositionController(**{k:tuple(v) if isinstance(v,list) else v for k,v in config["vehicle"]["controller"].items()})
    recorder=Recorder(config=configuration(args.scenario));adapter=TelemetryAdapter()
    fault=FaultInjector(args.fault or SCENARIO_FAULT[args.scenario]);recorder.event(0,9)
    horizon=args.smoke_seconds if args.smoke_seconds is not None else 45.
    if not .01<=horizon<=120: raise ValueError("duration must be .01..120 seconds")
    for i in range(math.ceil(horizon*100)+1):
        if not app.is_running(): raise RuntimeError("Kit stopped before recording completion")
        t=i*.01;state=vehicle.read_state()
        target=flight_target(t)
        command=controller.compute(state.position,state.velocity,state.quaternion,state.angular_velocity_body,target,vehicle.mass)
        command,force=fault.command(t,command,vehicle.mass)
        # Altitude/velocity proximity is not a measured physical contact. The
        # real COM acceleration detects impact; reserve collision flags for a
        # contact sensor rather than inventing a pre-impact crash signal.
        collision=False
        acceleration=isaac_acceleration(vehicle)
        if i==0:
            print("Acceleration source: "+("Isaac body_com_lin_acc_w (ENU COM)" if acceleration is not None else "velocity finite difference (ACCEL_DERIVED flag)"))
        sample=adapter.collect(t,state,command,collision=collision,acceleration_enu=acceleration)
        measurement=fault.measurement(t,sample)
        if measurement is not None: recorder.push(measurement)
        if i==50: recorder.event(i*10,1)
        if i==80: recorder.event(i*10,3)
        if i==3200:
            recorder.event(i*10,10,0)
            if args.scenario=="manual": recorder.trigger()
        if i==3800: recorder.event(i*10,4)
        if i==4500 and args.scenario=="normal": recorder.event(i*10,2)
        recorder.tick(i*10)
        if args.monitor and i%100==0: display(recorder,sample)
        if recorder.frozen: break
        vehicle.apply_command(command,external_force_enu_n=force,quaternion_wxyz=state.quaternion)
        world.sim.step();vehicle.update(.01)
    path=recorder.save(args.output/f"blackbox_{args.scenario}_{i*10:010d}.bin")
    recording=decode(path);export_csv(recording,path.with_suffix(".csv"));print(report(recording));analyze(path)
    print(f"SOURCE: Isaac Crazyflie articulation | RAM {recorder.ram_bytes} bytes")
    if args.smoke_seconds is not None:
        if recorder.count<1: raise AssertionError("No real Isaac telemetry recorded")
    elif args.fault is None:
        if recorder.reason!=EXPECTED[args.scenario]: raise AssertionError(f"Expected {EXPECTED[args.scenario].name}, got {recorder.reason.name}")
        if recorder.reason and not recorder.frozen: raise AssertionError("Post-trigger capture incomplete")
    integration_result.update({"passed":True,"scenario":args.scenario,
        "smoke_only":args.smoke_seconds is not None,"recording":str(path.resolve()),
        "statistics":recording.statistics(),"source":"Isaac Crazyflie articulation"})
    return 0
integration_result={"passed":False,"exit_code":1,"scenario":args.scenario}
try:
    integration_result["exit_code"]=main()
except Exception as error:
    integration_result["error"]=f"{type(error).__name__}: {error}"
    traceback.print_exc()
finally:
    # Kit may terminate the process from close(). Persist the real result first.
    receipt=Path(os.environ.get("BLACKBOX_ISAAC_RECEIPT",str(args.output/"integration_result.json")))
    receipt.parent.mkdir(parents=True,exist_ok=True)
    receipt.write_text(json.dumps(integration_result,indent=2)+"\n",encoding="utf-8")
    app.close()
raise SystemExit(integration_result["exit_code"])
