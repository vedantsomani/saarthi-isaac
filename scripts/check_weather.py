"""Inspect configured, replay, or optional live Bennett weather."""
from __future__ import annotations
import argparse
from dataclasses import asdict
import json
from pathlib import Path
import sys
ROOT=Path(__file__).resolve().parents[1]; sys.path.insert(0,str(ROOT/"src"))
from saarthi.weather import LiveWeatherProvider, aerodynamic_drag_force_n, load_configured_weather, load_replay_weather

def main() -> None:
    parser=argparse.ArgumentParser(); parser.add_argument("--source",choices=("configured","replay","live"),default="configured"); parser.add_argument("--time-s",type=float,default=0.0); parser.add_argument("--output",type=Path,default=ROOT/"logs/weather/check.json"); args=parser.parse_args()
    configured=load_configured_weather(ROOT/"configs/weather/default.yaml")
    if args.source=="configured": provider=configured
    elif args.source=="replay": provider=load_replay_weather(ROOT/"configs/weather/demo_replay.json")
    else: provider=LiveWeatherProvider(28.4506430,77.5837983,configured)
    state=provider.sample(args.time_s); drag=aerodynamic_drag_force_n((0.0,0.0,0.0),state.wind_velocity_enu_mps)
    result={"state":asdict(state),"wind_velocity_enu_mps":state.wind_velocity_enu_mps,"hover_relative_drag_force_n":drag,"provider_error":getattr(provider,"last_error",None)}
    args.output.parent.mkdir(parents=True,exist_ok=True); args.output.write_text(json.dumps(result,indent=2,sort_keys=True)+"\n",encoding="utf-8"); print(json.dumps(result,sort_keys=True))
if __name__=="__main__": main()
