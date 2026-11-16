"""Fly the Saarthi simulator with the Unreal Engine 5 view.

  scripts\\saarthi_unreal.bat [--world bennett] [--quality epic] [--time 2026-11-16T10:30] [--weather hazy]
  scripts\\saarthi_unreal.bat --benchmark 1800      (scripted takeoff + OFFBOARD circle; frame stats to logs/bench)

The Python/C core (firmware SITL, sensors, G474 model, parachute, VO, VAJRA) runs here in real time;
Unreal is launched in game mode as the 3D view and sends keyboard/gamepad input back. Build the
level first with scripts\\ue_build.py (once per world, and after changing a world).
"""
from __future__ import annotations

import argparse
from datetime import datetime
import json
import os
from pathlib import Path
import subprocess
import sys
import time

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))

from saarthi.app.host import SessionConfig  # noqa: E402
from saarthi.simcore.scenario import PRESETS  # noqa: E402
from saarthi.ue.bridge import INPUT_PORT, STATE_PORT, UeBridge, ViewSettings  # noqa: E402
from saarthi.ue.paths import UPROJECT, editor_exe  # noqa: E402
from saarthi.ue.solar import IST  # noqa: E402

QUALITY = {"performance": 1, "high": 2, "epic": 3, "cinematic": 4}   # Unreal scalability groups (sg.*)


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description="Saarthi simulator with the Unreal Engine view")
    ap.add_argument("--world", default="test_range", choices=["test_range", "bennett", "indoor"])
    ap.add_argument("--environment", default="calm",
                    help="physics wind/temperature preset: calm, gusty, noida_winter_morning, noida_summer_afternoon, "
                         "noida_monsoon_evening, ... (saarthi.simcore.scenario.PRESETS)")
    ap.add_argument("--navigation", default="vo", choices=["vo", "none"])
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--quality", default="epic", choices=list(QUALITY))
    ap.add_argument("--res", default="1920x1080")
    ap.add_argument("--fullscreen", action="store_true")
    ap.add_argument("--time", default=None, help="local (IST) date/time for the sun position "
                    "(default: the site preset's, else 2026-03-20T10:30)")
    ap.add_argument("--weather", default=None, choices=["clear", "hazy", "overcast"])
    ap.add_argument("--no-vajra", action="store_true")
    ap.add_argument("--benchmark", type=int, default=0, help="measure N frames after 240 warm-up, then quit")
    a = ap.parse_args(argv)

    level = ROOT / "unreal" / "SaarthiUE" / "Content" / "Saarthi" / "Maps" / f"Saarthi_{a.world}.umap"
    if not level.exists():
        print(f"Unreal level for '{a.world}' not built yet: run  .venv-sim\\Scripts\\python.exe scripts\\ue_build.py "
              f"--world {a.world}")
        return 2
    cfg = SessionConfig(world=a.world, environment=a.environment, navigation=a.navigation, seed=a.seed,
                        vajra=not a.no_vajra)
    site = PRESETS[a.environment].get("ue", {})
    a.time = a.time or site.get("time", "2026-03-20T10:30")
    a.weather = a.weather or site.get("weather", "clear")
    when = datetime.fromisoformat(a.time)
    view = ViewSettings(when=when if when.tzinfo else when.replace(tzinfo=IST), weather=a.weather)
    print("starting simulation core ...")
    bridge = UeBridge(cfg, view)
    w, h = a.res.lower().split("x")
    stamp = time.strftime("%Y%m%d_%H%M%S")
    stats = ROOT / "logs" / "bench" / f"unreal_{a.world}_{a.quality}_{stamp}.json"
    stats.parent.mkdir(parents=True, exist_ok=True)
    env = dict(os.environ, SAARTHI_UE_MODE="view", SAARTHI_STATE_PORT=str(STATE_PORT), SAARTHI_INPUT_PORT=str(INPUT_PORT),
               SAARTHI_UE_STATS=str(stats), SAARTHI_UE_BENCH_FRAMES=str(a.benchmark))
    log = ROOT / "logs" / "ue" / f"view_{stamp}.log"
    log.parent.mkdir(parents=True, exist_ok=True)
    cmd = [str(editor_exe()), str(UPROJECT), f"/Game/Saarthi/Maps/Saarthi_{a.world}", "-game",
           "-fullscreen" if a.fullscreen else "-windowed", f"-resx={w}", f"-resy={h}", "-nosplash", "-nop4",
           f"-ExecCmds=scalability {QUALITY[a.quality]}", "-log", f"-abslog={log}"]
    print("launching Unreal view (first start compiles shaders; this can take several minutes) ...")
    ue = subprocess.Popen(cmd, env=env)
    bench = {"stage": "wait"}

    def scripted(b: UeBridge) -> None:
        """Benchmark pilot: wait for Unreal input traffic, take off, then fly the OFFBOARD circle."""
        if not a.benchmark or b.last_input_wall is None:
            return
        armed = bool(b.host.sim.actuator and b.host.sim.actuator.armed)
        if bench["stage"] == "wait":
            b.input.takeoff(); bench["stage"] = "climb"; bench["t"] = b.host.sim.t
        elif bench["stage"] == "climb" and armed and b.host.sim.t - bench["t"] > 7.0:
            b.input.start_demo(); bench["stage"] = "circle"

    rtf = []

    flight = {"armed_at_s": None, "max_agl_m": 0.0, "keys_seen": set(), "arm_denied_events": 0}

    def tick(b: UeBridge) -> None:
        scripted(b)
        sim = b.host.sim
        a = sim.actuator
        if a is not None and a.armed and flight["armed_at_s"] is None:
            flight["armed_at_s"] = round(sim.t, 2)
        if a is not None and a.has("ARM_DENIED"):
            flight["arm_denied_events"] += 1
        p = sim.vehicle.s.pos
        flight["max_agl_m"] = max(flight["max_agl_m"], sim.vehicle.ground_down(p[0], p[1], p[2]) - p[2])
        flight["keys_seen"] |= b.input.held
        if b.host.frames % 500 == 0:
            rtf.append(b.host.real_time_factor)

    try:
        bridge.run(should_stop=lambda: ue.poll() is not None, on_tick=tick)
    except KeyboardInterrupt:
        ue.terminate()
    finally:
        sim_t = bridge.host.sim.t
        bridge.close()
    if stats.exists():
        report = json.loads(stats.read_text(encoding="utf-8"))
        report.update(world=a.world, quality=a.quality, resolution=a.res, weather=a.weather, sun_time=a.time,
                      sim_time_s=round(sim_t, 1), rtf_mean=round(sum(rtf) / len(rtf), 3) if rtf else None,
                      rtf_min=round(min(rtf), 3) if rtf else None, benchmark_stage=bench["stage"],
                      flight={**flight, "max_agl_m": round(flight["max_agl_m"], 2),
                              "keys_seen": sorted(flight["keys_seen"])},
                      ui_events=bridge.host.ui_events[-10:], input_messages=bridge.input.messages[-10:],
                      note="Unreal view frame times (game thread tick dt) with the full simulation core running "
                           "in a separate process; nav camera = headless Panda3D renderer.")
        stats.write_text(json.dumps(report, indent=1), encoding="utf-8")
        print(json.dumps({k: v for k, v in report.items() if k != "log"}, indent=1))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
