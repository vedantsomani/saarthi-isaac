"""Reproducible software-only blackbox demo. Use --isaac for real Kit physics."""
import argparse
from pathlib import Path
import subprocess
import sys
ROOT=Path(__file__).resolve().parent
sys.path.insert(0,str(ROOT/"src"));sys.path.insert(0,str(ROOT/"scripts"))
def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--scenario",choices=["normal","hard_impact","loss_of_control","rapid_altitude_loss","manual"],default="hard_impact")
    parser.add_argument("--fault",choices=["none","motor_failure","imu_spike","sensor_noise","telemetry_dropout","control_loss","sudden_force","collision","battery_voltage_drop","free_fall"])
    parser.add_argument("--output",type=Path,default=ROOT/"logs/blackbox_demo")
    parser.add_argument("--monitor",action="store_true");parser.add_argument("--isaac",action="store_true")
    args=parser.parse_args()
    if args.isaac:
        command=[str(ROOT/"scripts/run_blackbox_isaac.bat"),"--scenario",args.scenario,"--output",str(args.output),"--viz","none"]
        if args.fault: command.extend(["--fault",args.fault])
        if args.monitor: command.append("--monitor")
        return subprocess.run(command,check=False).returncode
    from build_blackbox import build
    from saarthi.blackbox.scenarios import run_scenario
    from saarthi.blackbox.decoder import decode,export_csv,report
    from saarthi.blackbox.analysis import analyze
    build()
    path=run_scenario(args.scenario,args.fault,args.output,args.monitor)
    recording=decode(path);export_csv(recording,path.with_suffix(".csv"));print(report(recording))
    paths=analyze(path);print(f"Generated {len(paths)} plots in {paths[0].parent}")
    return 1 if recording.corrupt_samples or recording.corrupt_events else 0
if __name__=="__main__": raise SystemExit(main())
