"""Fly the Saarthi simulator with the Unreal Engine 5 view.

  scripts\\saarthi_unreal.bat [--world bennett] [--quality epic] [--time 2026-11-16T10:30] [--weather hazy]
  scripts\\saarthi_unreal.bat --benchmark 1800      (scripted takeoff + OFFBOARD circle; frame stats to logs/bench)

The reference Python/C plant owns motion by default, with Unreal rendering the world.
--physics chaos opts into experimental frame-coupled Unreal rigid-body physics.
Levels rebuild on scene-version changes.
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
from saarthi.ue.bridge import FAULT_KEYS, INPUT_PORT, STATE_PORT, UeBridge, ViewSettings  # noqa: E402
from saarthi.ue.paths import UPROJECT, editor_exe  # noqa: E402
from saarthi.ue.solar import IST  # noqa: E402
from saarthi.ue.scenery import SCENE_VERSION  # noqa: E402

QUALITY = {"performance": 1, "high": 2, "epic": 3, "cinematic": 4}   # Unreal scalability groups (sg.*)


def parse_args(argv=None):
    ap = argparse.ArgumentParser(description="Saarthi simulator with the Unreal Engine view")
    ap.add_argument("--world", default="bennett", choices=["test_range", "bennett", "coastal", "indoor", "foothills"])
    ap.add_argument("--physics", default="core", choices=["chaos", "core"],
                    help="core (default): reference plant with Unreal graphics; chaos: experimental frame-coupled physics")
    ap.add_argument("--environment", default="calm",
                    help="physics wind/temperature preset: calm, gusty, noida_winter_morning, noida_summer_afternoon, "
                         "noida_monsoon_evening, ... (saarthi.simcore.scenario.PRESETS)")
    ap.add_argument("--navigation", default="vo", choices=["vo", "none"])
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--fidelity", default="baseline", choices=["baseline", "realistic"],
                    help="physics-fidelity profile of the reference plant (docs/sim/FIDELITY.md)")
    ap.add_argument("--gnss-scenario", help="GPS receiver and editable geographic denial spheres (YAML/JSON)")
    ap.add_argument("--quality", default="high", choices=list(QUALITY))
    ap.add_argument("--fps", type=int, default=60, help="view frame-rate cap (30..120)")
    ap.add_argument("--rebuild", action="store_true", help="regenerate the selected Unreal environment")
    ap.add_argument("--res", default="1920x1080")
    ap.add_argument("--fullscreen", action="store_true")
    ap.add_argument("--time", default=None, help="local (IST) date/time for the sun position "
                    "(default: the site preset's, else 2026-03-20T10:30)")
    ap.add_argument("--weather", default=None, choices=["clear", "hazy", "overcast"])
    ap.add_argument("--no-vajra", action="store_true")
    ap.add_argument("--no-blackbox", action="store_true", help="disable the C flight blackbox (B key = manual trigger)")
    ap.add_argument("--benchmark", type=int, default=0, help="measure N frames after 240 warm-up, then quit")
    a = ap.parse_args(argv)
    if a.environment not in PRESETS:
        ap.error(f"unknown environment: choose from {', '.join(PRESETS)}")
    if not 30 <= a.fps <= 120:
        ap.error("--fps must be between 30 and 120")
    if a.physics == "chaos" and a.fps < 60:
        # Offline emulation of the Chaos coupling with one frame of transport delay (docs/sim/UNREAL_CHAOS.md):
        # ALT_HOLD hover diverges at 30 FPS; the default VO -> POS_HOLD -> circle flight loses navigation at
        # 45 FPS (18.8 m estimate error) and already falls back to ALT_HOLD at 60 FPS.
        ap.error("--physics chaos needs --fps >= 60 (below that the frame-rate force/state exchange destabilises "
                 "navigation and, near 30 FPS, the hover itself); use --physics core for a lower frame cap")
    return a


def report_blackbox(blackbox) -> None:
    """Save the final snapshot, then decode and plot every capture of this session."""
    from saarthi.blackbox.analysis import analyze
    from saarthi.blackbox.decoder import decode, export_csv, report
    blackbox.save("snapshot")
    for path in blackbox.saved:
        recording = decode(path)
        export_csv(recording, path.with_suffix(".csv"))
        print(report(recording))
        try:
            plots = analyze(path)
            print(f"{len(plots)} plots in {plots[0].parent}" if plots else "no plots")
        except Exception as exc:  # plotting is a convenience; the .bin/.csv are the record
            print(f"plotting skipped: {exc}")
    if not blackbox.saved:
        print("blackbox: no telemetry recorded")


def main(argv=None) -> int:
    a = parse_args(argv)
    if a.physics == "chaos":
        print("EXPERIMENTAL Chaos: frame-delayed control can lose navigation even at 60 FPS. "
              "The FPS cap does not guarantee the achieved frame rate. Flight stability is unvalidated.", flush=True)
    level = ROOT / "unreal" / "SaarthiUE" / "Content" / "Saarthi" / "Maps" / f"Saarthi_{a.world}.umap"
    receipt = level.with_suffix(".build.json")
    try:
        built = json.loads(receipt.read_text(encoding="utf-8"))
    except (OSError, ValueError):
        built = {}
    if a.rebuild or not level.exists() or built.get("scene_version") != SCENE_VERSION:
        from ue_build import build
        print(f"Building upgraded {a.world} environment (first launch after a scene update) ...", flush=True)
        result = build(a.world, 2048, 1800)
        if not result.get("ok"):
            print(json.dumps(result, indent=2))
            return 2
    cfg = SessionConfig(world=a.world, environment=a.environment, navigation=a.navigation, seed=a.seed,
                        vajra=not a.no_vajra, gnss_scenario=a.gnss_scenario, fidelity=a.fidelity)
    site = PRESETS[a.environment].get("ue", {})
    a.time = a.time or site.get("time", "2026-03-20T10:30")
    a.weather = a.weather or site.get("weather", "clear")
    when = datetime.fromisoformat(a.time)
    view = ViewSettings(when=when if when.tzinfo else when.replace(tzinfo=IST), weather=a.weather)
    print("starting simulation core ...")
    # Physics, range sensors and the navigation camera must contain the same solids as the Unreal level,
    # including its streetlights, sunshades and rooftop units (saarthi.ue.scenery_world).
    from saarthi.app.host import SimHost
    from saarthi.simcore import worlds
    from saarthi.ue.scenery_world import with_scenery
    bridge = UeBridge(cfg, view, physics=a.physics, host=SimHost(cfg, world=with_scenery(worlds.load(a.world))))
    w, h = a.res.lower().split("x")
    stamp = time.strftime("%Y%m%d_%H%M%S")
    blackbox = None
    if not a.no_blackbox:
        from build_blackbox import build as build_blackbox
        from saarthi.blackbox.live import LiveBlackbox
        if not (ROOT / "blackbox" / "build" / ("blackbox.dll" if os.name == "nt" else "libblackbox.so")).exists():
            build_blackbox()
        blackbox = LiveBlackbox(ROOT / "logs" / "blackbox_unreal" / stamp)
        print(f"C blackbox armed: 30 s ring at 100 Hz, {blackbox.recorder.ram_bytes} bytes RAM; "
              "B = manual trigger, F1..F8 faults are logged as events", flush=True)
        press = bridge.input.press

        def press_with_blackbox(key: str) -> None:
            t = bridge.host.sim.t
            if key == "B":
                blackbox.manual(t)
                bridge.input.messages.append(f"blackbox manual trigger at t={t:.2f} s")
            elif key == "R":
                blackbox.event(t, 9)
            elif key in FAULT_KEYS:
                blackbox.fault(t, FAULT_KEYS[key])
            press(key)

        bridge.input.press = press_with_blackbox
    stats = ROOT / "logs" / "bench" / f"unreal_{a.world}_{a.quality}_{stamp}.json"
    stats.parent.mkdir(parents=True, exist_ok=True)
    env = dict(os.environ, SAARTHI_UE_MODE="view", SAARTHI_STATE_PORT=str(STATE_PORT), SAARTHI_INPUT_PORT=str(INPUT_PORT),
               SAARTHI_UE_STATS=str(stats), SAARTHI_UE_BENCH_FRAMES=str(a.benchmark),
               SAARTHI_UE_PHYSICS=a.physics, SAARTHI_UE_FPS=str(a.fps))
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
        if blackbox is not None:
            saved = blackbox.update(sim)
            if saved is not None:
                b.input.messages.append(f"blackbox saved {saved.name}")
                print(f"BLACKBOX TRIGGER -> {saved}", flush=True)
        if b.host.frames % 500 == 0:
            rtf.append(b.host.real_time_factor)

    try:
        bridge.run(should_stop=lambda: ue.poll() is not None, on_tick=tick)
    except KeyboardInterrupt:
        ue.terminate()
    finally:
        sim_t = bridge.host.sim.t
        bridge.close()
        if blackbox is not None:
            report_blackbox(blackbox)
    if stats.exists():
        report = json.loads(stats.read_text(encoding="utf-8"))
        report.update(world=a.world, quality=a.quality, resolution=a.res, weather=a.weather, sun_time=a.time,
                      sim_time_s=round(sim_t, 1), rtf_mean=round(sum(rtf) / len(rtf), 3) if rtf else None,
                      rtf_min=round(min(rtf), 3) if rtf else None, benchmark_stage=bench["stage"],
                      flight={**flight, "max_agl_m": round(flight["max_agl_m"], 2),
                              "keys_seen": sorted(flight["keys_seen"])},
                      ui_events=bridge.host.ui_events[-10:], input_messages=bridge.input.messages[-10:],
                      physics_backend=a.physics,
                      gnss=bridge.host.sim.gnss.status() if bridge.host.sim.gnss else None,
                      gnss_events=bridge.host.sim.gnss.events if bridge.host.sim.gnss else [],
                      gnss_config=bridge.host.sim.config.gnss.to_dict() if bridge.host.sim.config.gnss else None,
                      seed=a.seed,
                      note="Unreal frame times; Chaos uses sampled feedback to firmware SITL. "
                           "Navigation camera remains the headless Panda3D proxy scene.")
        stats.write_text(json.dumps(report, indent=1), encoding="utf-8")
        print(json.dumps({k: v for k, v in report.items() if k != "log"}, indent=1))
        if report.get("runtime_error"):
            return 3
    else:
        print(f"Unreal exited without a completion report; inspect {log}", file=sys.stderr)
        return 3
    return 0 if ue.returncode == 0 else 3


if __name__ == "__main__":
    raise SystemExit(main())
