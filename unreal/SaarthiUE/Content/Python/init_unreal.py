"""Saarthi Unreal view runtime (starts only when SAARTHI_UE_MODE=view; editor sessions are untouched).

In Chaos mode Unreal owns aircraft motion and collision, receiving only forces/torques
and returning measured rigid-body state. In reference-core mode it displays poses from
the external plant. Controls and feedback use UDP 127.0.0.1:47802; commands arrive on 47801.
"""
import os

if os.environ.get("SAARTHI_UE_MODE") == "world_editor":
    import saarthi_world_editor
    saarthi_world_editor.start()

if os.environ.get("SAARTHI_UE_MODE") == "earth_editor":
    import unreal
    import saarthi_earth_editor
    saarthi_earth_editor.start()

if os.environ.get("SAARTHI_UE_MODE") == "asset_preview":
    import runpy
    runpy.run_path(os.environ["SAARTHI_PREVIEW_SCRIPT"])

if os.environ.get("SAARTHI_UE_MODE") == "view":
    import json
    import math
    import socket
    import time
    import traceback

    import unreal

    STATE_PORT = int(os.environ.get("SAARTHI_STATE_PORT", "47801"))
    INPUT_PORT = int(os.environ.get("SAARTHI_INPUT_PORT", "47802"))
    STATS_PATH = os.environ.get("SAARTHI_UE_STATS", "")
    BENCH_FRAMES = int(os.environ.get("SAARTHI_UE_BENCH_FRAMES", "0"))     # >0: measure then quit
    BENCH_WARMUP = int(os.environ.get("SAARTHI_UE_BENCH_WARMUP", "240"))
    SHOTS = [s for s in os.environ.get("SAARTHI_UE_SHOTS", "").split(",") if s]   # e.g. "900:chase,1200:fpv"
    KEYS = ["W", "A", "S", "D", "Up", "Down", "Left", "Right", "Enter", "BackSpace", "One", "Two", "Three", "Four", "Five",
            "T", "L", "P", "R", "G", "O", "C", "B", "Escape", "F1", "F2", "F3", "F4", "F5", "F6", "F7", "F8"]
    PAD_AXES = ["Gamepad_RightX", "Gamepad_RightY", "Gamepad_LeftX", "Gamepad_LeftY"]   # roll, pitch, yaw, throttle
    CAMERAS = ("chase", "fpv", "observer")

    S = {"frame": 0, "ready": False, "dts": [], "cam": 0, "msg": None, "msg_wall": 0.0, "prop_angle": [0.0] * 4,
         "prev_held": set(), "chase_pos": None, "log": [], "last_hud": "", "sun_set": None, "weather_set": None,
         "bench_t0": None, "packets": 0, "frame_times": []}

    def _key(name):
        k = unreal.Key()
        k.import_text(name)
        return k

    def log(msg):
        S["log"].append(msg)
        unreal.log(f"[saarthi-view] {msg}")

    DISABLED = set()

    def optional(name, fn):
        """Run a cosmetic feature; on its first failure log once and disable it (the view keeps running)."""
        if name in DISABLED:
            return
        try:
            fn()
        except Exception:
            DISABLED.add(name)
            log(f"feature '{name}' disabled: {traceback.format_exc(limit=2)}")

    def find_world():
        for w in unreal.ObjectIterator(unreal.World):
            try:
                if unreal.GameplayStatics.get_all_actors_with_tag(w, "saarthi_drone"):
                    return w
            except Exception:
                continue
        return None

    def tagged(tag):
        acts = unreal.GameplayStatics.get_all_actors_with_tag(S["world"], tag)
        return acts[0] if acts else None

    def setup():
        w = find_world()
        if w is None:
            return False
        S["world"] = w
        S["drone"] = tagged("saarthi_drone")
        if os.environ.get("SAARTHI_UE_PHYSICS", "core") == "chaos":
            from saarthi_chaos_runtime import ChaosBody
            S["chaos"] = ChaosBody(S["drone"], w, log)
        S["props"] = [tagged(f"saarthi_prop_{i}") for i in range(4)]
        S["discs"] = [tagged(f"saarthi_disc_{i}") for i in range(4)]
        S["dirs"] = []
        for p in S["props"]:
            d = 1
            for t in (p.tags if p else []):
                if str(t).startswith("dir_"):
                    d = int(str(t)[4:])
            S["dirs"].append(d)
        S["sun"] = tagged("saarthi_sun")
        S["sky"] = tagged("saarthi_sky")
        S["fog"] = tagged("saarthi_fog")
        S["cams"] = {"chase": tagged("saarthi_cam_chase"), "fpv": tagged("saarthi_cam_fpv"),
                     "observer": tagged("saarthi_cam_chase")}
        S["mpc"] = unreal.load_asset("/Game/Saarthi/Materials/MPC_SaarthiWind")
        S["mpc_lib"] = None
        for name in ("KismetMaterialLibrary", "MaterialLibrary", "MaterialParameterCollectionLibrary"):
            lib = getattr(unreal, name, None)
            if lib is not None and hasattr(lib, "set_vector_parameter_value"):
                S["mpc_lib"] = lib
                break
        if S["mpc_lib"] is None:
            cands = [n for n in dir(unreal) if "Material" in n and hasattr(getattr(unreal, n), "set_vector_parameter_value")]
            S["mpc_lib"] = getattr(unreal, cands[0]) if cands else None
            log(f"material parameter library: {cands or 'none (wind sway disabled)'}")
        S["pc"] = unreal.GameplayStatics.get_player_controller(w, 0)
        S["keys"] = {k: _key(k) for k in KEYS}
        S["axes"] = [_key(a) for a in PAD_AXES]
        S["rx"] = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        S["rx"].bind(("127.0.0.1", STATE_PORT))
        S["rx"].setblocking(False)
        S["tx"] = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        S["pc"].set_view_target_with_blend(S["cams"]["chase"], 0.0)
        for cmd in ("r.VSync 0", "t.MaxFPS " + os.environ.get("SAARTHI_UE_FPS", "60")):
            unreal.SystemLibrary.execute_console_command(w, cmd)
        log(f"ready: world {w.get_name()}, drone {S['drone'] is not None}, props {sum(p is not None for p in S['props'])}")
        return True

    def recv():
        latest = None
        while True:
            try:
                data, _ = S["rx"].recvfrom(65536)
            except (BlockingIOError, ConnectionResetError):
                break
            except OSError:
                break
            S["packets"] += 1
            try:
                latest = json.loads(data)
            except ValueError:
                pass
        if latest is not None:
            S["msg"], S["msg_wall"] = latest, time.perf_counter()

    def send_input(stats=None):
        pc = S["pc"]
        held = {k for k, key in S["keys"].items() if pc.is_input_key_down(key)}
        # edge = newly held, or pressed and released within one frame (a quick tap)
        tapped = {k for k, key in S["keys"].items() if pc.was_input_key_just_pressed(key)}
        pressed = sorted((held - S["prev_held"]) | tapped)
        S["prev_held"] = held
        pad = [pc.get_input_analog_key_state(k) for k in S["axes"]]
        out = {"held": sorted(held), "pressed": [p for p in pressed if p not in ("C", "Escape")], "pad": pad}
        if S.get("chaos"):
            out["physics"] = S["chaos"].feedback()
        if stats:
            out["stats"] = stats
        try:
            S["tx"].sendto(json.dumps(out).encode(), ("127.0.0.1", INPUT_PORT))
        except OSError:
            pass
        if "C" in pressed:
            S["cam"] = (S["cam"] + 1) % len(CAMERAS)
        if "Escape" in pressed:
            finish()

    def apply_state(dt):
        m = S["msg"]
        if m is None:
            unreal.SystemLibrary.print_string(S["world"], "Waiting for the Saarthi simulator bridge on UDP "
                                              f"{STATE_PORT} ...", True, False, unreal.LinearColor(1, 0.8, 0.2, 1),
                                              0.0, "saarthi_hud")
            return
        age = 0.0 if m.get("paused") else min(0.05, time.perf_counter() - S["msg_wall"])
        p = [m["pos"][i] + m["vel"][i] * age for i in range(3)]
        qw, qx, qy, qz = m["q"]
        rot = unreal.Quat(qx, qy, qz, qw).rotator()
        if S.get("chaos"):
            S["chaos"].apply(m["physics"], time.perf_counter() - S["msg_wall"], S["engine_dt"])
            loc = S["drone"].get_actor_location()
            p = [loc.x, loc.y, loc.z]
            rot = S["drone"].get_actor_rotation()
        else:
            S["drone"].set_actor_location_and_rotation(unreal.Vector(*p), rot, False, False)
        # rotors: +1 = CCW seen from above; Unreal yaw is clockwise seen from above
        for i, (prop, disc) in enumerate(zip(S["props"], S["discs"])):
            w = m["rotor"][i]
            S["prop_angle"][i] = (S["prop_angle"][i] - S["dirs"][i] * w * dt * 57.29578) % 360.0
            if prop:
                # unreal.Rotator positional order is (roll, pitch, yaw): always pass keywords
                prop.set_actor_relative_rotation(unreal.Rotator(roll=0.0, pitch=0.0, yaw=S["prop_angle"][i]),
                                                 False, False)
            if disc:
                optional("rotor blur", lambda: disc.static_mesh_component.set_custom_primitive_data_float(
                    0, min(1.0, w / 500.0) * 0.16))
        # wind (cm/s, Unreal frame) -> foliage sway
        if S["mpc"] is not None and S.get("mpc_lib") is not None:
            wx, wy, wz = m["wind"]
            optional("wind", lambda: S["mpc_lib"].set_vector_parameter_value(S["world"], S["mpc"], "Wind",
                                                                             unreal.LinearColor(wx, wy, wz, 0.0)))
        sun = (m["sun"]["azimuth"], m["sun"]["elevation"])
        if S["sun_set"] != sun and S["sun"] is not None:
            # light travels away from the sun: yaw = azimuth + 180 (X = north, Y = east), pitch = -elevation
            S["sun"].set_actor_rotation(unreal.Rotator(roll=0.0, pitch=-sun[1], yaw=(sun[0] + 180.0) % 360.0), False)
            fwd = unreal.MathLibrary.get_forward_vector(S["sun"].get_actor_rotation())
            log(f"sun az {sun[0]:.1f} el {sun[1]:.1f} -> light direction {fwd.x:.3f} {fwd.y:.3f} {fwd.z:.3f}")
            S["sun_set"] = sun
        wv = m.get("weather")
        if wv and S["weather_set"] != wv:
            skip = os.environ.get("SAARTHI_UE_SKIP", "")
            if S["sky"] is not None and "mie" not in skip:
                optional("haze", lambda: S["sky"].sky_atmosphere_component.set_mie_scattering_scale(
                    0.003996 * wv["mie_scale"]))
            if S["fog"] is not None and "fog" not in skip:
                optional("fog", lambda: S["fog"].component.set_fog_density(wv["fog_density"]))
            S["weather_set"] = wv
        cameras(m, p, rot, dt)
        if m.get("est") is not None:
            e = m["est"]
            optional("estimate marker", lambda: unreal.SystemLibrary.draw_debug_sphere(
                S["world"], unreal.Vector(*e), 25.0, 10, unreal.LinearColor(0.1, 0.9, 1.0, 1), 0.0, 1.0))
        for zone in m.get("denied_spheres", []):
            optional("denial region", lambda z=zone: unreal.SystemLibrary.draw_debug_sphere(
                S["world"], unreal.Vector(*z["center"]), z["radius_cm"], 32,
                unreal.LinearColor(1.0, 0.2, 0.08, 1), 0.0, 2.0))
        if "hud" in m:
            S["last_hud"] = m["hud"]
        cam = CAMERAS[S["cam"]]
        ar = S["drone"].get_actor_rotation()
        text = S["last_hud"] + f"\nattitude (Unreal actor) roll {ar.roll:+5.1f} pitch {ar.pitch:+5.1f} yaw {ar.yaw:+6.1f} deg" \
            + f"\ncamera: {cam}  (C to change)   view {S.get('fps', 0):.0f} FPS" \
            + ("\nChaos physics | firmware SITL | sampled sensor feedback" if S.get("chaos")
               else "\nReference physics core | Unreal view")
        optional("hud", lambda: unreal.SystemLibrary.print_string(
            S["world"], text, True, False, unreal.LinearColor(0.9, 0.95, 1.0, 1), 0.0, "saarthi_hud"))

    def cameras(m, p, rot, dt):
        mode = CAMERAS[S["cam"]]
        yaw = rot.yaw
        if mode == "fpv":
            cam = S["cams"]["fpv"]
            fwd = unreal.MathLibrary.get_forward_vector(rot)
            up = unreal.MathLibrary.get_up_vector(rot)
            # FPV camera under the front of the frame, below the rotor plane (as on the airframe model)
            loc = unreal.Vector(p[0] + fwd.x * 20 - up.x * 8, p[1] + fwd.y * 20 - up.y * 8, p[2] + fwd.z * 20 - up.z * 8)
            cam.set_actor_location_and_rotation(loc, rot, False, False)
        elif mode == "chase":
            cam = S["cams"]["chase"]
            yr = math.radians(yaw)
            target = unreal.Vector(p[0] - 650 * math.cos(yr), p[1] - 650 * math.sin(yr), p[2] + 230)
            cp = S["chase_pos"] or target
            k = 1.0 - math.exp(-dt / 0.35)
            cp = unreal.Vector(cp.x + (target.x - cp.x) * k, cp.y + (target.y - cp.y) * k, max(cp.z + (target.z - cp.z) * k, 60.0))
            S["chase_pos"] = cp
            look = unreal.MathLibrary.find_look_at_rotation(cp, unreal.Vector(p[0], p[1], p[2] + 40))
            cam.set_actor_location_and_rotation(cp, look, False, False)
        else:   # ground observer near the take-off point
            cam = S["cams"]["observer"]
            op = unreal.Vector(*m["observer"])        # obstacle-clear spot chosen by the bridge
            look = unreal.MathLibrary.find_look_at_rotation(op, unreal.Vector(*p))
            cam.set_actor_location_and_rotation(op, look, False, False)
        if S.get("view_cam") is not cam:
            S["pc"].set_view_target_with_blend(cam, 0.0)
            S["view_cam"] = cam

    def stats_snapshot():
        d = sorted(S["dts"][-600:])
        if not d:
            return None
        S["fps"] = len(d) / sum(d)
        return {"fps": round(S["fps"], 1), "p50_ms": round(d[len(d) // 2] * 1e3, 2),
                "p95_ms": round(d[int(len(d) * 0.95)] * 1e3, 2), "p99_ms": round(d[min(len(d) - 1, int(len(d) * 0.99))] * 1e3, 2),
                "packets": S["packets"]}

    def finish():
        if STATS_PATH:
            ft = S["frame_times"]
            out = {"frames": len(ft), "log": S["log"],
                   "physics_backend": "UNREAL_CHAOS" if S.get("chaos") else "REFERENCE_CORE",
                   "runtime_error": S.get("fatal_error")}
            if ft:
                s = sorted(ft)
                out.update(mean_fps=len(ft) / sum(ft), p50_ms=s[len(s) // 2] * 1e3, p95_ms=s[int(len(s) * 0.95)] * 1e3,
                           p99_ms=s[min(len(s) - 1, int(len(s) * 0.99))] * 1e3, max_ms=s[-1] * 1e3,
                           over_50ms=sum(1 for x in ft if x > 0.05), over_33ms=sum(1 for x in ft if x > 0.0333))
            with open(STATS_PATH, "w", encoding="utf-8") as fh:
                json.dump(out, fh, indent=1)
        unreal.SystemLibrary.execute_console_command(S.get("world"), "quit")

    def tick(engine_dt):
        try:
            # Frame interval from the wall clock: the engine's tick dt is clamped (max 0.125 s), which would
            # hide long stalls in the statistics.
            now = time.perf_counter()
            S["engine_dt"] = engine_dt
            dt = now - S["last_wall"] if S.get("last_wall") else engine_dt
            S["last_wall"] = now
            S["frame"] += 1
            if not S["ready"]:
                S["ready"] = setup()
                return
            S["dts"].append(dt)
            if len(S["dts"]) > 2000:
                del S["dts"][:1000]
            recv()
            apply_state(dt)
            if S["msg"] is not None:
                S["bench_t0"] = S["bench_t0"] or S["frame"]
                n = S["frame"] - S["bench_t0"]
                for spec in SHOTS:
                    at, cam = spec.split(":")
                    if n == int(at) - 3:
                        S["cam"] = CAMERAS.index(cam)
                    elif n == int(at):
                        unreal.SystemLibrary.execute_console_command(S["world"], "shot")
                        log(f"screenshot frame {n} camera {cam}")
                if n > BENCH_WARMUP:
                    S["frame_times"].append(dt)
                if BENCH_FRAMES and n >= BENCH_WARMUP + BENCH_FRAMES:
                    finish()
            stats = stats_snapshot() if S["frame"] % 60 == 0 else None
            send_input(stats)
        except Exception:
            S["fatal_error"] = traceback.format_exc()
            log(S["fatal_error"])
            if S.get("chaos"):
                S["chaos"].body.set_simulate_physics(False)
                finish()
            elif len(S["log"]) > 20:
                finish()

    S["handle"] = unreal.register_slate_post_tick_callback(tick)
