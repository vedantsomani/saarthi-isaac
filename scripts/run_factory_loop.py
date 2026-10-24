"""Run checked single-drone factory missions sequentially; stop on any failure."""
from __future__ import annotations
import argparse
from datetime import datetime
import hashlib
import json
from pathlib import Path
import subprocess
import time

ROOT=Path(__file__).resolve().parents[1]


def accepted(summary: dict, run_id: str) -> bool:
    """Require the real mission's result, complete route and observed avoidance."""
    return (summary.get("run_id")==run_id and summary.get("mission_success") is True
            and summary.get("final_state")=="COMPLETE" and summary.get("collision_count")==0
            and summary.get("waypoint_success_rate")==1 and summary.get("obstacle_transition_observed") is True
            and summary.get("avoidance_count",0)>=1)


def main() -> int:
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--iterations",type=int,default=3)
    parser.add_argument("--minutes",type=float,default=None)
    parser.add_argument("--forever",action="store_true")
    parser.add_argument("--headless",action="store_true")
    parser.add_argument("--environment-usd",type=Path,default=ROOT/"logs/old_factory_isaac/factory_physics.usda")
    args=parser.parse_args()
    if not 1<=args.iterations<=1000: parser.error("iterations must be 1..1000")
    if args.minutes is not None and not 0<args.minutes<=1440: parser.error("minutes must be 0..1440")
    asset=args.environment_usd.resolve(strict=True)
    loop_id="factory_loop_"+datetime.now().strftime("%Y%m%d_%H%M%S")
    output=ROOT/"logs"/loop_id; output.mkdir()
    stop=output/"STOP"; status=output/"loop_status.json"
    receipt={"loop_id":loop_id,"environment_usd":str(asset),
             "environment_sha256":hashlib.sha256(asset.read_bytes()).hexdigest(),
             "status":"starting","runs":[],"stop_file":str(stop)}
    def write(): status.write_text(json.dumps(receipt,indent=2)+"\n",encoding="utf-8")
    started=time.monotonic(); index=0
    while not stop.exists():
        if args.minutes is not None and time.monotonic()-started>=args.minutes*60: break
        if not args.forever and args.minutes is None and index>=args.iterations: break
        index+=1; run_id=f"{loop_id}_{index:03d}"
        summary_file=ROOT/"logs"/f"{run_id}_summary.json"
        if summary_file.exists(): raise RuntimeError("Refusing to reuse a mission result")
        cmd=["cmd.exe","/d","/c",str(ROOT/"scripts/run_demo.bat"),"--viz",
             "none" if args.headless else "kit","--run-id",run_id,
             "--physics-dt","0.01","--real-time","--screenshot","--environment-usd",str(asset)]
        receipt["status"]="running"; receipt["current_run"]=run_id; write()
        print(f"FACTORY_LOOP_START run={run_id} stop_file={stop}",flush=True)
        with (output/f"{index:03d}_console.txt").open("w",encoding="utf-8") as stream:
            process=subprocess.Popen(cmd,cwd=ROOT,stdout=stream,stderr=subprocess.STDOUT,
                                     creationflags=subprocess.CREATE_NO_WINDOW)
            receipt["current_launcher_pid"]=process.pid; write()
            try:
                code=process.wait(timeout=600)
            except subprocess.TimeoutExpired:
                subprocess.run(["taskkill","/PID",str(process.pid),"/T","/F"],capture_output=True,check=False)
                receipt["status"]="failed_timeout"; write(); return 1
        summary=json.loads(summary_file.read_text()) if summary_file.exists() else {}
        passed=code==0 and accepted(summary,run_id)
        receipt["runs"].append({"run_id":run_id,"exit_code":code,"passed":passed,
            "summary":str(summary_file),"summary_sha256":hashlib.sha256(summary_file.read_bytes()).hexdigest() if summary_file.exists() else None,
            "mission_success":summary.get("mission_success"),"collision_count":summary.get("collision_count"),
            "mission_time_s":summary.get("total_mission_time_s"),"waypoints":summary.get("waypoints_reached")})
        write()
        print(f"FACTORY_LOOP_RESULT run={run_id} passed={passed}",flush=True)
        if not passed: receipt["status"]="failed"; write(); return 1
    receipt["status"]="stopped" if stop.exists() else "complete"
    receipt["elapsed_seconds"]=time.monotonic()-started
    receipt.pop("current_launcher_pid",None); write()
    print("FACTORY_LOOP_COMPLETE "+str(status),flush=True)
    return 0


if __name__=="__main__": raise SystemExit(main())
