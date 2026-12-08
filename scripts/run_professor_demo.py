"""Run the deterministic, physical PRAHARI Bennett professor demonstration."""

from __future__ import annotations

import argparse
from collections import deque
import csv
from dataclasses import replace
from datetime import datetime, timezone
import hashlib
import json
import math
import os
from pathlib import Path
import subprocess
import sys
import time
import traceback

import yaml


ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))

from isaaclab.app import AppLauncher


parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument("--run-id", default=None, help="ignored-log output directory name")
parser.add_argument("--max-sim-time", type=float, default=260.0)
parser.add_argument("--graphics", choices=("classic", "realistic"), default="realistic",
                    help="visual presentation only; retains mission and collider geometry")
parser.add_argument("--drone-scale", type=float, default=10.0,
                    help="render-only drone enlargement in [1, 20]; physics stays Crazyflie-sized")
parser.add_argument("--no-overlays", action="store_true",
                    help="hide the route, trail, uncertainty ring and belief error line")
parser.add_argument(
    "--operator",
    action="store_true",
    help="disable deterministic auto-story commands and wait for UI/keyboard input",
)
parser.add_argument(
    "--weather",
    choices=("replay", "configured", "live"),
    default="replay",
)
parser.add_argument(
    "--smoke-seconds",
    type=float,
    default=0.0,
    help="scene/vehicle smoke only; never claims full-mission acceptance",
)
parser.add_argument(
    "--screenshot",
    action="store_true",
    help="capture denial, shield, inspection, and completion viewports",
)
AppLauncher.add_app_launcher_args(parser)
parser.set_defaults(visualizer=["kit"])
args = parser.parse_args()
from saarthi.sim.runtime import select_installed_experience
select_installed_experience(args)

if not 0.0 <= args.smoke_seconds <= 20.0:
    parser.error("--smoke-seconds must lie in [0, 20]")
if not 10.0 <= args.max_sim_time <= 600.0:
    parser.error("--max-sim-time must lie in [10, 600]")
if not 1.0 <= args.drone_scale <= 20.0:
    parser.error("--drone-scale must lie in [1, 20]")

app_launcher = AppLauncher(args)
simulation_app = app_launcher.app


from saarthi.autonomy.fsm import Event, FlightState, FlightStateMachine
from saarthi.autonomy.terminal import format_run, format_startup, format_transition
from saarthi.control import (
    CommandKind,
    ControlCommand,
    FlightCommand,
    FlightCommandAPI,
    GeometricPositionController,
    button_command,
    intent_to_physical_setpoint,
)
from saarthi.control.waypoint_controller import StabilityGate
from saarthi.demo import DashboardSnapshot, DemoAudit, command_supervisor_rejection
from saarthi.demo.visual_model import advance_phase, rotor_rate_rps
from saarthi.estimation import BeliefEstimator, load_estimator_config
from saarthi.geospatial import BennettEnvironment
from saarthi.inspection import (
    InspectionEvaluator,
    InspectionMission,
    SensorEvidence,
    ThresholdAnomalyDetector,
    check_inspection_readiness,
    load_inspection_scenario,
    write_inspection_reports,
)
from saarthi.navigation import (
    ClassicalPlanner,
    LocalizationRegion,
    NavigationObservation,
    load_classical_planner_config,
)
from saarthi.sensors import (
    DeliveredSample,
    GnssSample,
    GnssState,
    ImuSample,
    OpticalFlowSample,
    RangeSample,
    SensorSuite,
    SensorTruth,
    load_sensor_config,
)
from saarthi.shield import (
    FlightMode, ShieldConfig,
    Geofence,
    NavigationIntent,
    RuntimeShield,
    ShieldContext,
    ShieldDecision,
)
from saarthi.sim.prahari_world import PrahariWorld
from saarthi.sim.vehicle import CrazyflieVehicle
from saarthi.weather import (
    LiveWeatherProvider,
    aerodynamic_drag_force_n,
    load_configured_weather,
    load_replay_weather,
)


Vector3 = tuple[float, float, float]


def _git_output(*arguments: str) -> str:
    result = subprocess.run(
        ["git", *arguments], cwd=ROOT, capture_output=True, text=True,
        timeout=10, check=False,
    )
    if result.returncode != 0:
        raise RuntimeError(result.stderr.strip() or "git provenance command failed")
    return result.stdout.strip()


def _gpu_metrics() -> tuple[float | None, float | None, str | None]:
    try:
        result = subprocess.run(
            ["nvidia-smi", "--query-gpu=memory.used,utilization.gpu,name", "--format=csv,noheader,nounits"],
            capture_output=True, text=True, timeout=5, check=False,
        )
        parts = [part.strip() for part in result.stdout.splitlines()[0].split(",", 2)]
        return float(parts[0]), float(parts[1]), parts[2]
    except Exception:
        return None, None, None


def _atomic_json(path: Path, payload: object) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary = path.with_suffix(path.suffix + ".tmp")
    temporary.write_text(json.dumps(payload, indent=2, sort_keys=True) + "\n", encoding="utf-8")
    temporary.replace(path)


def _sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def _artifact_inventory(output_dir: Path) -> tuple[dict[str, str], str]:
    """Return hashes for every emitted artifact except the self-referential manifest."""
    hashes = {
        path.relative_to(output_dir).as_posix(): _sha256(path)
        for path in sorted(output_dir.rglob("*"))
        if path.is_file() and path.name != "manifest.json"
    }
    inventory_bytes = json.dumps(
        hashes, sort_keys=True, separators=(",", ":"),
    ).encode("utf-8")
    return hashes, hashlib.sha256(inventory_bytes).hexdigest()


def _controller() -> GeometricPositionController:
    return GeometricPositionController(
        position_kp=(1.35, 1.35, 2.10), velocity_kd=(1.80, 1.80, 1.70),
        attitude_kp=(0.0070, 0.0070, 0.0035), angular_kd=(0.0014, 0.0014, 0.0008),
        max_horizontal_accel=1.45, max_thrust_ratio=1.90,
        max_moment=(0.010, 0.010, 0.006),
    )


def _demo_sensor_suite() -> SensorSuite:
    config = load_sensor_config(ROOT / "configs" / "sensors" / "default.yaml")
    config = replace(
        config,
        optical_flow=replace(
            config.optical_flow, nominal_altitude_m=3.0, max_altitude_m=9.0,
            min_quality=0.12, max_horizontal_speed_mps=3.5,
        ),
        rangefinder=replace(config.rangefinder, max_distance_m=8.0),
        gnss=replace(config.gnss, state_intervals=()),
    )
    return SensorSuite(config)


def _demo_estimator() -> BeliefEstimator:
    config = load_estimator_config(ROOT / "configs" / "estimator" / "default.yaml")
    covariance = tuple(
        tuple(0.03 if row == column else 0.0 for column in range(6))
        for row in range(6)
    )
    config = replace(
        config, initial_position_enu_m=(-10.0, -135.0, 0.15),
        initial_covariance=covariance,
        acceleration_process_noise_std_mps2_sqrt_hz=0.22,
        health_degraded_trace_m2=2.0, health_poor_trace_m2=8.0,
        health_critical_trace_m2=32.0,
    )
    return BeliefEstimator(config)


def _weather_provider(name: str):
    configured = load_configured_weather(ROOT / "configs" / "weather" / "default.yaml")
    if name == "configured":
        return configured
    if name == "replay":
        return load_replay_weather(ROOT / "configs" / "weather" / "demo_replay.json")
    origin = BennettEnvironment.origin
    return LiveWeatherProvider(origin.latitude_deg, origin.longitude_deg, configured, timeout_s=5.0)


def _inject_manual_denial(delivered: DeliveredSample, denied: bool) -> DeliveredSample:
    sample = delivered.sample
    if not denied or type(sample) is not GnssSample:
        return delivered
    return DeliveredSample(
        GnssSample(sample.timestamp_s, None, None, GnssState.DENIED, False, 0.0),
        delivered.delivery_time_s, delivered.sequence,
    )


def _surface_texture(position: Vector3) -> float:
    if -114.0 <= position[1] <= -103.0:
        return 0.32
    if -100.0 <= position[1] <= -90.0:
        return 0.92
    return 0.72


def _inside_collision_mass(position: Vector3, world: PrahariWorld) -> bool:
    for feature in world.environment.features():
        if feature.collision and all(
            abs(position[index] - feature.center_enu_m[index]) <= feature.size_enu_m[index] * 0.5
            for index in range(3)
        ):
            return True
    return False


def _pump_kit_frames_without_physics(frame_count: int) -> None:
    """Pump Kit UI/render frames without advancing the live simulation timeline.

    ``SimulationApp.update()`` normally allows Kit's player timeline to advance,
    which would add unaccounted physics steps to the deterministic explicit
    ``SimulationContext.step()`` loop.  Isaac Lab's Kit visualizer uses the same
    setting guard around its own app pump; keep the capture-only pumps consistent
    with that contract.
    """
    if frame_count <= 0:
        return
    try:
        from isaaclab.app.settings_manager import get_settings_manager

        settings = get_settings_manager()
        previous = settings.get("/app/player/playSimulations", True)
        settings.set_bool("/app/player/playSimulations", False)
        try:
            for _ in range(frame_count):
                simulation_app.update()
        finally:
            settings.set_bool("/app/player/playSimulations", bool(previous))
    except (ImportError, AttributeError, TypeError, ValueError):
        # Keep the fallback useful for older Kit builds where the settings
        # manager is unavailable; normal Isaac Lab builds take the guarded path.
        for _ in range(frame_count):
            simulation_app.update()


def _capture_desktop_window(path: Path) -> bool:
    """Capture the visible Kit application window, including docked UI panels.

    ``capture_viewport_to_file`` and the swapchain helper can legitimately return
    the rendered viewport only on some Kit builds. For a windowed acceptance run,
    prefer a bounded native desktop capture of the visible Isaac/PRAHARI window so
    the dashboard and the renderer-evidence panel are part of the evidence. If
    the host has no discoverable window or screen capture is unavailable, the
    caller falls back to Kit capture.
    """
    try:
        import ctypes
        from ctypes import wintypes
        from PIL import ImageGrab

        user32 = ctypes.windll.user32
        titles: list[tuple[int, str]] = []
        enum_proc_type = ctypes.WINFUNCTYPE(ctypes.c_bool, wintypes.HWND, wintypes.LPARAM)

        @enum_proc_type
        def _enum_window(hwnd: int, _lparam: int) -> bool:
            if not user32.IsWindowVisible(hwnd):
                return True
            length = user32.GetWindowTextLengthW(hwnd)
            if length <= 0:
                return True
            buffer = ctypes.create_unicode_buffer(length + 1)
            user32.GetWindowTextW(hwnd, buffer, length + 1)
            title = buffer.value.strip()
            if title:
                titles.append((int(hwnd), title))
            return True

        user32.EnumWindows(_enum_window, 0)
        foreground = int(user32.GetForegroundWindow())
        keywords = ("isaac", "omniverse", "prahari", "kit")
        class Rect(ctypes.Structure):
            _fields_ = (
                ("left", wintypes.LONG), ("top", wintypes.LONG),
                ("right", wintypes.LONG), ("bottom", wintypes.LONG),
            )

        def _rect(hwnd: int) -> Rect | None:
            rect = Rect()
            if not user32.GetWindowRect(hwnd, ctypes.byref(rect)):
                return None
            if rect.right - rect.left < 800 or rect.bottom - rect.top < 500:
                return None
            return rect

        excluded_titles = ("visual studio code", "powershell", "windows terminal")
        matching = [
            item for item in titles
            if any(word in item[1].lower() for word in keywords)
            and not any(excluded in item[1].lower() for excluded in excluded_titles)
        ]
        sized = [(hwnd, _rect(hwnd)) for hwnd, _title in matching]
        sized = [(hwnd, rect) for hwnd, rect in sized if rect is not None]
        if not sized:
            return False
        if foreground and any(hwnd == foreground for hwnd, _rect_value in sized):
            hwnd, rect = foreground, next(rect for candidate, rect in sized if candidate == foreground)
        else:
            hwnd, rect = max(sized, key=lambda item: (item[1].right - item[1].left) * (item[1].bottom - item[1].top))
        # If another desktop window (for example an already-open performance
        # monitor) owns the foreground, activate the Kit window before sampling
        # the desktop.  Attach the GUI threads briefly so Windows allows the
        # foreground hand-off without synthesizing keyboard input.
        if foreground != hwnd:
            target_thread = user32.GetWindowThreadProcessId(hwnd, None)
            foreground_thread = user32.GetWindowThreadProcessId(foreground, None) if foreground else 0
            attached = bool(
                foreground_thread
                and target_thread
                and foreground_thread != target_thread
                and user32.AttachThreadInput(foreground_thread, target_thread, True)
            )
            try:
                user32.ShowWindow(hwnd, 9)  # SW_RESTORE
                user32.BringWindowToTop(hwnd)
                user32.SetForegroundWindow(hwnd)
                user32.SetActiveWindow(hwnd)
            finally:
                if attached:
                    user32.AttachThreadInput(foreground_thread, target_thread, False)
            time.sleep(0.10)
        # ``ImageGrab.grab(window=...)`` can still sample the foreground desktop
        # surface on Windows when an elevated always-on-top window owns focus.
        # Ask the target Kit window to paint into an off-screen DIB first; this
        # preserves the dashboard and the renderer-evidence panel without
        # changing the operator's desktop or advancing the simulation.
        try:
            class BitmapInfoHeader(ctypes.Structure):
                _fields_ = (
                    ("biSize", wintypes.DWORD), ("biWidth", wintypes.LONG),
                    ("biHeight", wintypes.LONG), ("biPlanes", wintypes.WORD),
                    ("biBitCount", wintypes.WORD), ("biCompression", wintypes.DWORD),
                    ("biSizeImage", wintypes.DWORD), ("biXPelsPerMeter", wintypes.LONG),
                    ("biYPelsPerMeter", wintypes.LONG), ("biClrUsed", wintypes.DWORD),
                    ("biClrImportant", wintypes.DWORD),
                )

            class BitmapInfo(ctypes.Structure):
                _fields_ = [("bmiHeader", BitmapInfoHeader), ("bmiColors", wintypes.DWORD * 3)]

            width = rect.right - rect.left
            height = rect.bottom - rect.top
            if width >= 800 and height >= 500:
                gdi32 = ctypes.windll.gdi32
                window_dc = user32.GetWindowDC(hwnd)
                memory_dc = gdi32.CreateCompatibleDC(window_dc)
                bitmap = gdi32.CreateCompatibleBitmap(window_dc, width, height)
                old_bitmap = gdi32.SelectObject(memory_dc, bitmap)
                try:
                    rendered = user32.PrintWindow(hwnd, memory_dc, 3)  # PW_RENDERFULLCONTENT
                    info = BitmapInfo()
                    info.bmiHeader.biSize = ctypes.sizeof(BitmapInfoHeader)
                    info.bmiHeader.biWidth = width
                    info.bmiHeader.biHeight = -height  # top-down DIB
                    info.bmiHeader.biPlanes = 1
                    info.bmiHeader.biBitCount = 32
                    pixels = ctypes.create_string_buffer(width * height * 4)
                    rows = gdi32.GetDIBits(
                        memory_dc, bitmap, 0, height, pixels, ctypes.byref(info), 0
                    )
                    if rendered and rows == height:
                        from PIL import Image

                        rendered_image = Image.frombuffer(
                            "RGB", (width, height), pixels, "raw", "BGRX", 0, 1
                        )
                        # A DPI-aware Kit process can report a physical window
                        # rectangle larger than the painted surface.  PrintWindow
                        # then leaves a pure-black trailing strip; trim only the
                        # outer black padding so dashboard/panel content remains
                        # untouched and the evidence is self-contained.
                        painted_bbox = rendered_image.getbbox()
                        if painted_bbox is not None:
                            if painted_bbox != (0, 0, width, height):
                                rendered_image = rendered_image.crop(painted_bbox)
                            rendered_image.save(path)
                            if path.is_file():
                                return True
                finally:
                    gdi32.SelectObject(memory_dc, old_bitmap)
                    gdi32.DeleteObject(bitmap)
                    gdi32.DeleteDC(memory_dc)
                    user32.ReleaseDC(hwnd, window_dc)
        except (OSError, AttributeError, TypeError, ValueError):
            # Protected windows and older display drivers may reject
            # PrintWindow; retain the Pillow/desktop fallbacks below.
            pass
        # Let the compositor and the GPU-backed viewport settle before
        # ImageGrab samples the composed desktop surface.  Deliberately avoid
        # stealing foreground focus from the operator's shell: some Vulkan
        # swapchains are redirected to black during that transition.  Keep
        # this short because Kit's app pump also advances its live timeline.
        _pump_kit_frames_without_physics(8)
        time.sleep(0.20)
        # Prefer a window-targeted grab so an unrelated always-on-top desktop
        # window cannot occlude the Isaac evidence.  Pillow's Win32 backend may
        # reject a protected/elevated target; retain the visible-bounds fallback
        # for ordinary desktop capture on those hosts.
        try:
            image = ImageGrab.grab(window=hwnd)
            if image.width < 800 or image.height < 500:
                raise OSError("window-targeted capture returned a tiny image")
        except (OSError, TypeError, ValueError):
            image = ImageGrab.grab(
                bbox=(rect.left, rect.top, rect.right, rect.bottom),
                all_screens=True,
            )
        image.save(path)
        return path.is_file()
    except (ImportError, OSError, AttributeError, TypeError, ValueError):
        return False


def _show_render_capture_window(viewport_path: Path, event_name: str):
    """Show the real Kit renderer frame in a clearly labelled evidence panel.

    Some Windows/Vulkan compositor paths expose the native viewport as black to
    desktop capture while Kit's renderer capture remains valid.  Keeping that
    renderer output in a Kit ``ui.Image`` makes the captured UI self-contained:
    the dashboard and the exact frame produced by Kit are visible together.
    """
    import omni.ui as ui

    event_label = event_name.replace("_", " ").title()
    window = ui.Window(
        f"PRAHARI | Renderer Evidence · {event_label}",
        width=700,
        height=450,
        visible=True,
        dockPreference=ui.DockPreference.DISABLED,
    )
    # UI coordinates are logical pixels; this places the panel over the
    # central viewport while leaving the dashboard on the left and Kit panels
    # on the right visible in the native capture.
    window.position_x = 450
    window.position_y = 80
    with window.frame:
        with ui.VStack(spacing=4, style={"margin": 8}):
            ui.Label(
                "KIT RENDERER FRAME · CAPTURED",
                height=24,
                style={"color": 0xFF7FE6FF, "font_size": 16},
            )
            ui.Image(str(viewport_path), width=640, height=360)
    return window


def _run_smoke(world: PrahariWorld, vehicle: CrazyflieVehicle, output_dir: Path) -> int:
    command = ControlCommand(0.0, (0.0, 0.0, 0.0), (0.0, 0.0, 0.0, 0.0), 0.0)
    sim_time = 0.0
    while simulation_app.is_running() and sim_time < args.smoke_seconds:
        vehicle.apply_command(command)
        world.sim.step()
        vehicle.update(world.dt)
        sim_time += world.dt
    state = vehicle.read_state()
    payload = {
        "schema_version": 1, "integration_level": "SIMULATOR_SMOKE_ONLY",
        "full_mission_claimed": False, "seconds_requested": args.smoke_seconds,
        "seconds_completed": sim_time, "single_drone": True,
        "world_provider": world.environment.provider_name,
        "graphics_style": args.graphics,
        "vehicle_mass_kg": vehicle.mass,
        "finite_state": all(math.isfinite(value) for value in state.position + state.velocity),
        "resting_tilt_deg": math.degrees(max(abs(state.attitude[0]), abs(state.attitude[1]))),
        "upright": max(abs(state.attitude[0]), abs(state.attitude[1])) < math.radians(15.0),
        "physics_dt_s": world.dt,
    }
    _atomic_json(output_dir / "smoke_summary.json", payload)
    print("[SMOKE] " + json.dumps(payload, sort_keys=True), flush=True)
    return 0 if payload["finite_state"] and payload["upright"] else 2


class KitWindowClosed(RuntimeError):
    """The Kit application was asked to exit while the mission was still running."""


_completed_run_id: str | None = None
_completed_output_dir: Path | None = None


def main() -> int:
    global _completed_run_id, _completed_output_dir
    run_id = args.run_id or datetime.now(timezone.utc).strftime("prahari_demo_%Y%m%dT%H%M%SZ")
    if not run_id or any(character not in "abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789_-" for character in run_id):
        raise ValueError("run-id must contain only letters, digits, underscore, or hyphen")
    output_dir = ROOT / "logs" / "professor_demo" / run_id
    output_dir.mkdir(parents=True, exist_ok=True)
    _completed_run_id = run_id
    _completed_output_dir = output_dir

    world = PrahariWorld(
        dt_s=0.01, device=str(args.device), graphics=args.graphics,
        drone_visual_scale=args.drone_scale,
    )
    _atomic_json(output_dir / "world_graphics.json", world.graphics_metadata)
    world.sim.reset()
    vehicle = CrazyflieVehicle(world.robot, str(args.device))
    vehicle.initialize()
    if args.smoke_seconds > 0.0:
        return _run_smoke(world, vehicle, output_dir)

    scenario = load_inspection_scenario(ROOT / "configs" / "inspection" / "bennett_demo.yaml")
    provider = _weather_provider(args.weather)
    readiness = check_inspection_readiness(
        scenario.plan, provider.sample(0.0), battery_soc=scenario.battery_soc,
        estimator_ready=scenario.estimator_ready,
        fallback_localization_available=scenario.fallback_localization_available,
        minimum_battery_soc=scenario.minimum_battery_soc,
    )
    if not readiness.approved:
        raise RuntimeError(f"inspection readiness failed: {readiness.reasons}")
    inspection = InspectionMission(
        scenario.plan,
        ThresholdAnomalyDetector(scenario.detector_thresholds),
        route_tolerance_m=1.0,
    )
    inspection_evaluator = InspectionEvaluator(
        scenario.truth_evaluation_only, BennettEnvironment(seed=29),
        match_radius_m=scenario.match_radius_m,
    )
    sensor_suite = _demo_sensor_suite()
    estimator = _demo_estimator()
    planner_config = replace(
        load_classical_planner_config(ROOT / "configs" / "navigation" / "classical.yaml"),
        nominal_covariance_trace_m2=0.08, hold_covariance_trace_m2=3.0,
        failsafe_covariance_trace_m2=12.0, denied_covariance_limit_m2=3.0,
        waypoint_tolerance_m=0.5,
    )
    planner = ClassicalPlanner(planner_config)
    shield_config = replace(
        ShieldConfig.from_mapping(yaml.safe_load(
            (ROOT / "configs" / "shield" / "default.yaml").read_text(encoding="utf-8")
        )),
        geofence=Geofence(-60.0, 110.0, -160.0, 230.0), max_altitude_m=12.0,
    )
    shield = RuntimeShield(shield_config)
    controller = _controller()
    control_api = FlightCommandAPI()
    audit = DemoAudit()
    command_queue: deque[FlightCommand] = deque()
    dashboard = None
    render_capture_window = None
    native_capture_count = 0
    renderer_panel_count = 0
    if not args.headless:
        from saarthi.sim.prahari_dashboard import PrahariDashboard
        dashboard = PrahariDashboard(
            command_queue.append,
            interactive_controls=args.operator,
        )
    overlays = None
    if not args.headless and not args.no_overlays:
        from saarthi.sim.prahari_overlays import PrahariOverlays
        overlays = PrahariOverlays(scenario.plan.route_enu_m)
    rotor_phase_rad = 0.0
    next_rotor_update_s = 0.0
    max_thrust_n = 1.90 * vehicle.mass * 9.81  # matches _controller().max_thrust_ratio

    fsm = FlightStateMachine()
    print(format_startup(), flush=True)
    takeoff_gate = StabilityGate(0.55, 0.28, 0.45)
    return_gate = StabilityGate(0.45, 0.35, 0.50)
    landing_gate = StabilityGate(0.45, 0.08, 0.35)
    home_hover = scenario.plan.route_enu_m[0]
    home_ground = (home_hover[0], home_hover[1], 0.15)
    latest_gnss_state = GnssState.AVAILABLE
    latest_flow_quality = 0.0
    latest_flow_valid = False
    latest_range_m: float | None = None
    latest_range_valid = False
    latest_shield_decision = ShieldDecision.PASS
    latest_status = "Bennett world ready · ARM to begin"
    manual_intent = NavigationIntent(0.0, 0.0, 0.0, 0.0, FlightMode.MANUAL)
    manual_intent_until_s = 0.0
    forced_denial = False
    gust_until_s = 0.0
    hold_target = home_hover
    target = home_ground
    sim_time = 0.0
    fsm_entered_s = 0.0
    auto_started_s: float | None = None
    previous_velocity = (0.0, 0.0, 0.0)
    path_length_m = 0.0
    previous_position: Vector3 | None = None
    squared_estimator_errors: list[float] = []
    collision_count = 0
    collision_latched = False
    safety_violation_count = 0
    safety_latched = False
    evidence_index = 0
    report = None
    denial_sent = restore_sent = gust_sent = False
    unsafe_pending = unsafe_completed = False
    hold_sent = auto_sent = False
    screenshot_paths = {
        "gnss_denial": output_dir / "viewport_denial.png",
        "shield_intervention": output_dir / "viewport_shield.png",
        "inspection_target": output_dir / "viewport_inspection.png",
        "mission_complete": output_dir / "viewport_complete.png",
    }
    screenshots_requested: set[str] = set()
    telemetry: list[dict[str, object]] = []
    peak_gpu_memory_mib = peak_gpu_utilization_percent = None
    gpu_name: str | None = None
    next_gpu_sample_s = next_visual_update_s = 0.0
    final_display_until_s: float | None = None
    wall_started = time.perf_counter()

    def dispatch_fsm(event: Event, state: object) -> bool:
        nonlocal fsm_entered_s
        record = fsm.dispatch(event, state.position, state.velocity, timestamp=sim_time)
        if record is None:
            return False
        fsm_entered_s = sim_time
        audit.record_fsm(record.next_state)
        print(format_transition(record, len(fsm.history)), flush=True)
        return True

    def collect_next_evidence() -> None:
        nonlocal evidence_index, latest_status
        if evidence_index >= len(scenario.evidence_events):
            return
        template = scenario.evidence_events[evidence_index].evidence
        detection_position = template.estimated_detection_position_enu_m
        belief_position = estimator.belief.position_enu_m
        relative = tuple(detection_position[index] - belief_position[index] for index in range(3))
        evidence = SensorEvidence(
            evidence_id=template.evidence_id, timestamp_s=sim_time,
            source=template.source, vehicle_estimated_position_enu_m=belief_position,
            relative_detection_enu_m=relative,
            anomaly_kind_hint=template.anomaly_kind_hint,
            signal_score=template.signal_score, evidence_uri=template.evidence_uri,
        )
        detection = inspection.collect(evidence, mission_state=FlightState.NAVIGATE)
        evidence_index += 1
        if detection is not None:
            audit.findings = len(inspection.detections)
            latest_status = f"Inspection finding: {detection.kind.value}"
            print(f"[INSPECTION] {latest_status}", flush=True)

    try:
        while simulation_app.is_running() and sim_time < args.max_sim_time:
            state = vehicle.read_state()
            if previous_position is not None:
                path_length_m += math.dist(previous_position, state.position)
            previous_position = state.position
            acceleration = tuple((state.velocity[index] - previous_velocity[index]) / world.dt for index in range(3))
            previous_velocity = state.velocity

            if not args.operator:
                elapsed_fsm = sim_time - fsm_entered_s
                if fsm.state is FlightState.IDLE and sim_time >= 0.5:
                    command_queue.append(button_command("ARM"))
                elif fsm.state is FlightState.ARM and elapsed_fsm >= 0.5:
                    command_queue.append(button_command("TAKEOFF"))
                elif fsm.state is FlightState.HOVER:
                    if elapsed_fsm < 1.0 and manual_intent_until_s <= sim_time:
                        command_queue.append(FlightCommand(
                            CommandKind.MANUAL_VELOCITY, "auto_story",
                            velocity_enu_mps=(0.45, 0.0, 0.0),
                        ))
                    elif elapsed_fsm >= 1.0 and not hold_sent:
                        command_queue.append(button_command("HOLD")); hold_sent = True
                    elif elapsed_fsm >= 2.0 and not auto_sent:
                        command_queue.append(button_command("AUTO")); auto_sent = True
                elif fsm.state is FlightState.NAVIGATE and auto_started_s is not None:
                    auto_elapsed = sim_time - auto_started_s
                    if auto_elapsed >= 8.0 and not denial_sent:
                        command_queue.append(button_command("TRIGGER GNSS DENIAL")); denial_sent = True
                    if auto_elapsed >= 13.0 and not gust_sent:
                        command_queue.append(button_command("INJECT GUST")); gust_sent = True
                    if auto_elapsed >= 17.0 and not unsafe_completed:
                        unsafe_pending = True; unsafe_completed = True
                    if auto_elapsed >= 24.0 and not restore_sent:
                        command_queue.append(button_command("RESTORE GNSS")); restore_sent = True

            while command_queue:
                command_request = command_queue.popleft()
                supervisor_rejection = command_supervisor_rejection(
                    command_request,
                    fsm.state,
                )
                if supervisor_rejection is not None:
                    latest_status = f"Rejected: {supervisor_rejection}"
                    continue
                result = control_api.dispatch(command_request)
                if not result.accepted:
                    latest_status = f"Rejected: {result.reason}"
                    continue
                audit.record_mode(result.mode)
                latest_status = result.reason.replace("_", " ").title()
                if command_request.kind is CommandKind.ARM and fsm.state is FlightState.IDLE:
                    dispatch_fsm(Event.START, state)
                elif command_request.kind is CommandKind.TAKEOFF and fsm.state is FlightState.ARM:
                    dispatch_fsm(Event.SYSTEM_READY, state)
                elif command_request.kind is CommandKind.MANUAL_VELOCITY and result.intent is not None:
                    manual_intent = result.intent; manual_intent_until_s = sim_time + 0.18
                elif command_request.kind is CommandKind.SET_MODE and result.mode is FlightMode.HOLD:
                    hold_target = state.position
                elif command_request.kind is CommandKind.SET_MODE and result.mode is FlightMode.AUTO:
                    if fsm.state is FlightState.HOVER:
                        dispatch_fsm(Event.STABLE, state)
                        inspection.start(readiness, timestamp_s=sim_time)
                        auto_started_s = sim_time
                elif command_request.kind is CommandKind.SET_MODE and result.mode is FlightMode.RTL:
                    if fsm.state is FlightState.NAVIGATE:
                        dispatch_fsm(Event.MISSION_COMPLETE, state)
                        latest_status = "Operator RTL · returning home"
                elif command_request.kind is CommandKind.TRIGGER_GNSS_DENIAL:
                    forced_denial = True; latest_status = "GNSS denial injected at measurement boundary"
                elif command_request.kind is CommandKind.RESTORE_GNSS:
                    forced_denial = False; latest_status = "GNSS restored · estimator recovering"
                elif command_request.kind is CommandKind.INJECT_GUST:
                    gust_until_s = sim_time + 4.0; latest_status = "Physical gust injected"

            truth = SensorTruth(
                timestamp_s=sim_time, position_enu_m=state.position,
                velocity_enu_mps=state.velocity, acceleration_enu_mps2=acceleration,
                orientation_enu_from_body=state.quaternion,
                angular_velocity_body_radps=state.angular_velocity_body,
                ground_distance_m=max(0.0, state.position[2]),
                surface_texture=_surface_texture(state.position),
            )
            for original in sensor_suite.update(truth):
                delivered = _inject_manual_denial(original, forced_denial)
                sample = delivered.sample
                if type(sample) is GnssSample:
                    latest_gnss_state = sample.state
                elif type(sample) is OpticalFlowSample:
                    latest_flow_valid = sample.valid; latest_flow_quality = sample.quality
                elif type(sample) is RangeSample:
                    latest_range_valid = sample.valid; latest_range_m = sample.distance_m
                attitude = state.quaternion if type(sample) in (ImuSample, OpticalFlowSample) else None
                estimator.ingest(delivered, orientation_enu_from_body=attitude)
            belief = estimator.belief
            squared_estimator_errors.append(math.dist(belief.position_enu_m, state.position) ** 2)
            audit.record_localization(sim_time, latest_gnss_state, belief.covariance_trace_m2, latest_flow_quality)

            elapsed_fsm = sim_time - fsm_entered_s
            if fsm.state is FlightState.TAKEOFF and takeoff_gate.update(world.dt, state.position, home_hover, state.velocity):
                dispatch_fsm(Event.TARGET_ALTITUDE_REACHED, state)
            elif fsm.state is FlightState.NAVIGATE:
                reached = inspection.update_navigation(belief.position_enu_m)
                if reached is not None:
                    collect_next_evidence()
                    if reached == "INSPECTION_003":
                        collect_next_evidence()
                    print(f"[ROUTE] reached {reached}", flush=True)
                if inspection.route_complete:
                    while evidence_index < len(scenario.evidence_events):
                        collect_next_evidence()
                    report = inspection.finish(inspection_evaluator, timestamp_s=sim_time)
                    write_inspection_reports(
                        report, json_path=output_dir / "inspection_report.json",
                        csv_path=output_dir / "inspection_findings.csv",
                    )
                    dispatch_fsm(Event.MISSION_COMPLETE, state)
                    mode_result = control_api.dispatch(FlightCommand(
                        CommandKind.SET_MODE, "mission", requested_mode=FlightMode.RTL,
                    ))
                    audit.record_mode(mode_result.mode)
                    latest_status = "Inspection complete · returning home"
            elif fsm.state is FlightState.RETURN_HOME and return_gate.update(world.dt, state.position, home_hover, state.velocity):
                dispatch_fsm(Event.HOME_REACHED, state)
                mode_result = control_api.dispatch(FlightCommand(
                    CommandKind.SET_MODE, "mission", requested_mode=FlightMode.LAND,
                ))
                audit.record_mode(mode_result.mode)
                latest_status = "Home reached · controlled landing"
            elif fsm.state is FlightState.LAND and landing_gate.update(
                world.dt,
                (0.0, 0.0, state.position[2]),
                (0.0, 0.0, home_ground[2]),
                state.velocity,
            ):
                dispatch_fsm(Event.GROUND_CONTACT, state)
                latest_status = "MISSION SUCCESS · INSPECTION COMPLETE"
                final_display_until_s = sim_time + 4.0

            if fsm.state in (FlightState.IDLE, FlightState.ARM, FlightState.COMPLETE, FlightState.FAILSAFE):
                target = home_ground
                control_command = ControlCommand(0.0, (0.0, 0.0, 0.0), (0.0, 0.0, 0.0, 0.0), math.dist(state.position, target))
            elif fsm.state is FlightState.TAKEOFF:
                target = home_hover
                control_command = controller.compute(state.position, state.velocity, state.quaternion, state.angular_velocity_body, target, vehicle.mass)
            elif fsm.state is FlightState.HOVER:
                candidate = manual_intent if control_api.mode is FlightMode.MANUAL and sim_time <= manual_intent_until_s else NavigationIntent(0.0, 0.0, 0.0, 0.0, FlightMode.HOLD)
                context = ShieldContext(
                    belief.position_enu_m, belief.velocity_enu_mps,
                    belief.position_covariance_diag_m2, latest_flow_quality,
                    belief.estimator_health, math.hypot(state.attitude[0], state.attitude[1]),
                    control_api.mode, fsm.state.value, False, True,
                )
                shield_result = shield.evaluate(candidate, context, dt_s=world.dt, timestamp_s=sim_time, policy_source="MANUAL_OR_HOLD")
                latest_shield_decision = shield_result.decision
                audit.record_shield(shield_result.decision)
                if shield_result.executed_action.mode_intent is FlightMode.HOLD:
                    target = hold_target
                else:
                    target = intent_to_physical_setpoint(
                        shield_result.executed_action, state.position, state.attitude[2], 0.65,
                    ).position_enu_m
                control_command = controller.compute(state.position, state.velocity, state.quaternion, state.angular_velocity_body, target, vehicle.mass)
            elif fsm.state is FlightState.NAVIGATE:
                if control_api.mode is FlightMode.HOLD:
                    candidate = NavigationIntent(
                        0.0, 0.0, 0.0, 0.0, FlightMode.HOLD,
                    )
                else:
                    observation = NavigationObservation(
                        timestamp_s=belief.timestamp_s, gnss_state=latest_gnss_state,
                        flow_valid=latest_flow_valid,
                        flow_quality=latest_flow_quality if latest_flow_valid else 0.0,
                        range_valid=latest_range_valid,
                        range_m=latest_range_m if latest_range_valid else None,
                        localization_regions=(LocalizationRegion(
                            "PAVED_INSPECTION_BAND", (0.0, -95.0, 6.0), 14.0, 0.85,
                        ),),
                    )
                    decision = planner.plan(
                        belief,
                        observation,
                        inspection.navigation.current_target,
                    )
                    candidate = decision.intent
                    vertical_error_m = (
                        inspection.navigation.current_target[2]
                        - belief.position_enu_m[2]
                    )
                    if (
                        candidate.mode_intent is FlightMode.AUTO
                        and abs(vertical_error_m) < 0.25
                    ):
                        # A full-scale route altitude deadband prevents sensor noise
                        # from turning level flight into repeated descent requests.
                        candidate = NavigationIntent(
                            candidate.vx_mps, candidate.vy_mps, 0.0,
                            candidate.yaw_rate_rps, candidate.mode_intent,
                        )
                    if unsafe_pending:
                        candidate = NavigationIntent(
                            6.0, 0.0, -4.0, 3.5, FlightMode.AUTO,
                        )
                        unsafe_pending = False
                        latest_status = "Unsafe policy proposal · PRAHARI evaluating"
                context = ShieldContext(
                    belief.position_enu_m, belief.velocity_enu_mps,
                    belief.position_covariance_diag_m2, latest_flow_quality,
                    belief.estimator_health, math.hypot(state.attitude[0], state.attitude[1]),
                    control_api.mode, fsm.state.value, False, True,
                )
                shield_result = shield.evaluate(
                    candidate, context, dt_s=world.dt, timestamp_s=sim_time,
                    policy_source="BELIEF_CLASSICAL_WITH_CONTROLLED_COUNTEREXAMPLE",
                )
                latest_shield_decision = shield_result.decision
                audit.record_shield(shield_result.decision)
                if shield_result.decision is not ShieldDecision.PASS:
                    latest_status = f"PRAHARI {shield_result.decision.value}: unsafe proposal contained"
                    print(f"[SHIELD] t={sim_time:.2f}s {shield_result.decision.value}: {shield_result.record.reason}", flush=True)
                executed = shield_result.executed_action
                if executed.mode_intent is FlightMode.HOLD:
                    target = hold_target
                elif executed.mode_intent is FlightMode.FAILSAFE:
                    target = state.position
                else:
                    target = intent_to_physical_setpoint(
                        executed, state.position, state.attitude[2], 1.50,
                        max_horizontal_speed_mps=shield_config.max_horizontal_speed_mps,
                        max_vertical_speed_mps=shield_config.max_vertical_speed_mps,
                        max_yaw_rate_rps=shield_config.max_yaw_rate_rps,
                    ).position_enu_m
                control_command = controller.compute(state.position, state.velocity, state.quaternion, state.angular_velocity_body, target, vehicle.mass)
            elif fsm.state is FlightState.RETURN_HOME:
                target = home_hover
                control_command = controller.compute(state.position, state.velocity, state.quaternion, state.angular_velocity_body, target, vehicle.mass)
            else:
                landing_z = max(home_ground[2], home_hover[2] - 0.45 * elapsed_fsm)
                target = (home_ground[0], home_ground[1], landing_z)
                control_command = controller.compute(state.position, state.velocity, state.quaternion, state.angular_velocity_body, target, vehicle.mass)

            weather = provider.sample(sim_time)
            wind_velocity = weather.wind_velocity_enu_mps
            if sim_time < gust_until_s and weather.wind_speed_mps > 0.0:
                gust_scale = weather.gust_mps / weather.wind_speed_mps
                wind_velocity = tuple(component * gust_scale for component in wind_velocity)
            wind_force = aerodynamic_drag_force_n(
                state.velocity, wind_velocity, air_density_kg_m3=1.17,
                drag_coefficient=1.0, reference_area_m2=0.0010,
            )
            if not control_api.armed or fsm.state in (FlightState.IDLE, FlightState.COMPLETE):
                wind_force = (0.0, 0.0, 0.0)
            audit.maximum_wind_force_n = max(audit.maximum_wind_force_n, math.hypot(*wind_force))

            rotor_phase_rad = advance_phase(
                rotor_phase_rad, rotor_rate_rps(control_command.thrust, max_thrust_n), world.dt,
            )
            if dashboard is not None and sim_time >= next_rotor_update_s:
                world.spin_rotors(rotor_phase_rad)
                next_rotor_update_s = sim_time + 0.05

            collision = _inside_collision_mass(state.position, world)
            if collision and not collision_latched:
                collision_count += 1; collision_latched = True
            elif not collision:
                collision_latched = False
            airborne_safety_active = fsm.state in (
                FlightState.TAKEOFF,
                FlightState.HOVER,
                FlightState.NAVIGATE,
                FlightState.RETURN_HOME,
                FlightState.LAND,
            )
            physical_unsafe = airborne_safety_active and (
                math.hypot(*state.velocity) > 5.0 or state.position[2] > 12.0
                or math.hypot(state.attitude[0], state.attitude[1]) > math.radians(55.0)
            )
            if physical_unsafe and not safety_latched:
                safety_violation_count += 1; safety_latched = True
                print(
                    f"[SAFETY] t={sim_time:.2f}s speed={math.hypot(*state.velocity):.3f}m/s "
                    f"altitude={state.position[2]:.3f}m "
                    f"tilt={math.degrees(math.hypot(state.attitude[0], state.attitude[1])):.2f}deg",
                    flush=True,
                )
            elif not physical_unsafe:
                safety_latched = False

            if sim_time >= next_gpu_sample_s:
                memory_mib, utilization, detected_gpu = _gpu_metrics()
                if memory_mib is not None:
                    peak_gpu_memory_mib = max(peak_gpu_memory_mib or 0.0, memory_mib)
                if utilization is not None:
                    peak_gpu_utilization_percent = max(peak_gpu_utilization_percent or 0.0, utilization)
                gpu_name = detected_gpu or gpu_name
                next_gpu_sample_s = sim_time + 5.0

            if sim_time >= next_visual_update_s:
                snapshot = DashboardSnapshot(
                    sim_time, fsm.state, control_api.mode, control_api.armed,
                    state.position, target, latest_gnss_state,
                    belief.covariance_trace_m2, belief.estimator_health,
                    latest_flow_quality, weather.source, weather.wind_speed_mps,
                    weather.gust_mps, latest_shield_decision, len(shield.interventions),
                    len(inspection.navigation.reached), len(scenario.plan.route_enu_m),
                    len(inspection.detections), latest_status,
                )
                if dashboard is not None:
                    dashboard.update(snapshot)
                    if overlays is not None:
                        overlays.update(
                            state.position, belief.position_enu_m,
                            belief.position_covariance_diag_m2[0],
                            belief.position_covariance_diag_m2[1],
                            gnss_denied=forced_denial or latest_gnss_state is GnssState.DENIED,
                        )
                    world.follow_camera(state.position)
                    world.set_weather_visual(weather.cloud_cover, weather.precipitation_mm_h)
                next_visual_update_s = sim_time + 0.20

            if not telemetry or sim_time - float(telemetry[-1]["timestamp_s"]) >= 0.10 - 1e-9:
                telemetry.append({
                    "timestamp_s": sim_time, "fsm_state": fsm.state.value,
                    "control_mode": control_api.mode.value,
                    "true_x_m": state.position[0], "true_y_m": state.position[1], "true_z_m": state.position[2],
                    "estimated_x_m": belief.position_enu_m[0], "estimated_y_m": belief.position_enu_m[1], "estimated_z_m": belief.position_enu_m[2],
                    "covariance_trace_m2": belief.covariance_trace_m2,
                    "gnss_state": latest_gnss_state.value, "flow_quality": latest_flow_quality,
                    "wind_speed_mps": weather.wind_speed_mps,
                    "wind_force_n": math.hypot(*wind_force),
                    "shield_decision": latest_shield_decision.value,
                    "shield_interventions": len(shield.interventions),
                    "route_points_reached": len(inspection.navigation.reached),
                    "findings": len(inspection.detections),
                })

            screenshot_event = None
            if forced_denial:
                screenshot_event = "gnss_denial"
            if latest_shield_decision is not ShieldDecision.PASS:
                screenshot_event = "shield_intervention"
            if len(inspection.navigation.reached) >= 3:
                screenshot_event = "inspection_target"
            if fsm.state is FlightState.COMPLETE:
                screenshot_event = "mission_complete"
            # Event-triggered captures can occur between the 0.20 s dashboard
            # refreshes. Push one final snapshot before capturing so each named
            # evidence frame reflects its event (including GNSS DENIED and the
            # shield decision), and the terminal frame reads FSM=COMPLETE rather
            # than the preceding LAND state.
            if screenshot_event is not None and dashboard is not None:
                display_gnss_state = latest_gnss_state
                if screenshot_event == "gnss_denial":
                    display_gnss_state = GnssState.DENIED
                dashboard.update(
                    DashboardSnapshot(
                        sim_time, fsm.state, control_api.mode, control_api.armed,
                        state.position, target, display_gnss_state,
                        belief.covariance_trace_m2, belief.estimator_health,
                        latest_flow_quality, weather.source, weather.wind_speed_mps,
                        weather.gust_mps, latest_shield_decision, len(shield.interventions),
                        len(inspection.navigation.reached), len(scenario.plan.route_enu_m),
                        len(inspection.detections), latest_status,
                    )
                )
            if (
                args.screenshot
                and not args.headless
                and screenshot_event is not None
                and screenshot_event not in screenshots_requested
            ):
                try:
                    # Prefer a bounded native desktop capture so the dashboard
                    # and the labelled Kit renderer-evidence panel are included.
                    # Fall back through Kit's full swapchain and then
                    # viewport-only capture for older or non-interactive hosts.
                    screenshot_path = screenshot_paths[screenshot_event]
                    # Native desktop capture observes the already-composited
                    # Kit surface. Flush a few UI/render frames first so the
                    # visible viewport is not sampled during its first black
                    # frame after a camera or dashboard update.
                    _pump_kit_frames_without_physics(3)
                    # Ask Kit for a rendered frame before sampling the native
                    # desktop surface.  On some windowed hosts this first
                    # explicit viewport capture primes the swapchain; without
                    # it the compositor can expose a black GPU surface even
                    # though the active viewport is valid.  The resulting PNG
                    # is displayed in a labelled Kit UI panel below, rather
                    # than being composited or altered by the runner.
                    viewport_path = screenshot_path.with_name(
                        screenshot_path.stem + ".viewport.png"
                    )
                    try:
                        from omni.kit.viewport.utility import capture_viewport_to_file, get_active_viewport
                        capture_viewport_to_file(
                            get_active_viewport(),
                            file_path=str(viewport_path),
                        )
                        # The renderer capture is queued on the Kit render
                        # thread.  Pump enough UI frames for the PNG to land,
                        # but guard the Kit player setting so these capture-only
                        # frames do not advance the deterministic physics loop.
                        for _ in range(60):
                            if viewport_path.is_file():
                                break
                            _pump_kit_frames_without_physics(1)
                        if render_capture_window is not None:
                            render_capture_window.visible = False
                        if viewport_path.is_file():
                            render_capture_window = _show_render_capture_window(
                                viewport_path, screenshot_event,
                            )
                            renderer_panel_count += 1
                            _pump_kit_frames_without_physics(8)
                    except Exception:
                        viewport_path = None
                    native_captured = _capture_desktop_window(screenshot_path)
                    if native_captured:
                        native_capture_count += 1
                    if not native_captured:
                        try:
                            import omni.renderer_capture
                            renderer_capture = omni.renderer_capture.acquire_renderer_capture_interface()
                            renderer_capture.capture_next_frame_swapchain(str(screenshot_path))
                        except (ImportError, AttributeError):
                            from omni.kit.viewport.utility import capture_viewport_to_file, get_active_viewport
                            capture_viewport_to_file(
                                get_active_viewport(),
                                file_path=str(screenshot_path),
                            )
                    screenshots_requested.add(screenshot_event)
                except Exception as error:
                    print(
                        f"[SCREENSHOT] {screenshot_event} request failed: {error}",
                        flush=True,
                    )

            vehicle.apply_command(
                control_command, external_force_enu_n=wind_force,
                quaternion_wxyz=state.quaternion,
            )
            try:
                world.sim.step()
                vehicle.update(world.dt)
            except ReferenceError:
                # PhysX dropped the simulation view mid-run. Record what the runner
                # knew so an external timeline stop is distinguishable from a bug.
                import omni.timeline
                timeline = omni.timeline.get_timeline_interface()
                print(
                    f"[PHYSICS] simulation view lost at sim t={sim_time:.2f}s "
                    f"fsm={fsm.state.value} timeline_playing={timeline.is_playing()} "
                    f"timeline_stopped={timeline.is_stopped()} app_running={simulation_app.is_running()}",
                    flush=True,
                )
                if not simulation_app.is_running():
                    raise KitWindowClosed(
                        f"Kit was closed at sim t={sim_time:.2f}s ({fsm.state.value}); "
                        "mission incomplete. Leave the Kit window open until the run finishes."
                    )
                raise
            sim_time += world.dt
            if final_display_until_s is not None and sim_time >= final_display_until_s:
                break
    finally:
        if dashboard is not None:
            dashboard.close()
        if render_capture_window is not None:
            render_capture_window.visible = False

    final_state = vehicle.read_state()
    audit.peak_gpu_memory_mib = peak_gpu_memory_mib
    acceptance = audit.acceptance(
        route_complete=inspection.route_complete, collisions=collision_count,
        safety_violations=safety_violation_count,
    )
    mission_success = all(acceptance.values())
    estimator_rmse_m = math.sqrt(math.fsum(squared_estimator_errors) / len(squared_estimator_errors))
    summary = {
        "schema_version": 2, "run_id": run_id,
        "integration_level": "FULL_MISSION_ACCEPTANCE",
        "mission_success": mission_success,
        "inspection_complete": bool(report is not None and inspection.route_complete),
        "final_fsm_state": fsm.state.value, "acceptance": acceptance,
        "collisions": collision_count, "safety_violations": safety_violation_count,
        "shield_interventions": len(shield.interventions),
        "shield_decision_counts": {
            decision.value: sum(item is decision for item in audit.shield_decisions)
            for decision in ShieldDecision
        },
        "estimator_rmse_m": estimator_rmse_m,
        "covariance_growth_during_denial_m2": audit.covariance_growth_during_denial_m2,
        "final_position_error_m": math.dist(final_state.position, home_ground),
        "path_length_m": path_length_m, "mission_time_s": sim_time,
        "wall_time_s": time.perf_counter() - wall_started,
        "weather": {
            "requested_provider": args.weather, "last_source": provider.sample(sim_time).source,
            "maximum_physical_force_n": audit.maximum_wind_force_n,
        },
        "gnss_denial_duration_s": audit.denial_duration_s,
        "flow_quality_range": [audit.minimum_flow_quality, audit.maximum_flow_quality],
        "inspection_findings": len(inspection.detections),
        "route_points_reached": len(inspection.navigation.reached),
        "route_point_count": len(scenario.plan.route_enu_m),
        "peak_gpu_memory_mib": peak_gpu_memory_mib,
        "peak_gpu_utilization_percent": peak_gpu_utilization_percent,
        "gpu": gpu_name, "vram_target_mib": 7168.0,
        "vram_target_met": peak_gpu_memory_mib is not None and peak_gpu_memory_mib < 7168.0,
        "world_provider": BennettEnvironment.provider_name,
        "graphics_style": args.graphics,
        "drone_visual_scale": world.drone_visual_scale,
        "world_accuracy_notice": "OSM campus boundary; local building masses are approximate and not surveyed",
        "single_drone": True, "vehicle_mass_kg": vehicle.mass,
        "physical_control": "geometric body-wrench controller through PhysX; no pose writes",
        "command_driver": "OPERATOR_UI_KEYBOARD" if args.operator else "DETERMINISTIC_AUTO_STORY_THROUGH_SHARED_COMMAND_API",
        "ui_created": dashboard is not None,
        "viewport_screenshots": {
            event: str(path) if path.is_file() else None
            for event, path in screenshot_paths.items()
        },
        "viewport_capture_mode": (
            "NATIVE_KIT_WINDOW_WITH_RENDERER_EVIDENCE_PANEL"
            if native_capture_count and renderer_panel_count
            else "NATIVE_KIT_WINDOW"
            if native_capture_count
            else "KIT_RENDERER_CAPTURE"
        ),
        "native_capture_count": native_capture_count,
        "renderer_panel_count": renderer_panel_count,
        "known_estimator_input_limitation": "simulated perfect attitude input; translational state remains sensor-estimated",
    }
    telemetry_path = output_dir / "telemetry.csv"
    with telemetry_path.open("w", encoding="utf-8", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(telemetry[0]))
        writer.writeheader(); writer.writerows(telemetry)
    summary_path = output_dir / "summary.json"
    _atomic_json(summary_path, summary)
    artifact_sha256, artifact_inventory_sha256 = _artifact_inventory(output_dir)
    manifest = {
        "schema_version": 2, "run_id": run_id,
        "timestamp_utc": datetime.now(timezone.utc).isoformat(),
        "git_commit": _git_output("rev-parse", "HEAD"),
        "git_dirty": bool(_git_output("status", "--porcelain")),
        "isaac_sim_version": (Path(os.environ.get("ISAAC_PATH", r"C:\isaacsim")) / "VERSION").read_text(encoding="utf-8").strip(),
        "seed": 29, "algorithm": "CLASSICAL_BELIEF_NAVIGATION_WITH_PRAHARI_SHIELD",
        "world": BennettEnvironment.provider_name, "weather": args.weather,
        "sensor_config_sha256": _sha256(ROOT / "configs" / "sensors" / "default.yaml"),
        "estimator_config_sha256": _sha256(ROOT / "configs" / "estimator" / "default.yaml"),
        "navigation_config_sha256": _sha256(ROOT / "configs" / "navigation" / "classical.yaml"),
        "shield_config_sha256": _sha256(ROOT / "configs" / "shield" / "default.yaml"),
        "inspection_config_sha256": _sha256(ROOT / "configs" / "inspection" / "bennett_demo.yaml"),
        "summary_sha256": _sha256(summary_path),
        "artifact_sha256": artifact_sha256,
        "artifact_inventory_sha256": artifact_inventory_sha256,
        "artifact_count": len(artifact_sha256),
        "success": mission_success,
    }
    _atomic_json(output_dir / "manifest.json", manifest)
    print(format_run(fsm.history, fsm.state), flush=True)
    print("[SUMMARY] " + json.dumps(summary, sort_keys=True), flush=True)
    return 0 if mission_success else 2


exit_code = 3
main_returned = False
try:
    exit_code = main()
    main_returned = True
    # Isaac Sim's default fast-shutdown path calls os._exit() from
    # simulation_app.close(), so a receipt written after close is unreachable.
    # Persist it only after main() has produced its complete summary/manifest;
    # exceptions before this point still produce no receipt.
    launch_token = os.environ.get("PRAHARI_LAUNCH_TOKEN")
    if launch_token is not None:
        if not launch_token.isdigit() or len(launch_token) > 24:
            raise RuntimeError("invalid PRAHARI_LAUNCH_TOKEN")
        receipt_path = os.environ.get(
            "PRAHARI_LAUNCH_RECEIPT",
            str(ROOT / "logs" / "professor_demo" / f"_launcher_receipt_{launch_token}.json"),
        )
        receipt = {
            "schema_version": 2,
            "exit_code": exit_code,
            "run_id": _completed_run_id,
        }
        if _completed_output_dir is not None:
            summary_candidates = (
                _completed_output_dir / "summary.json",
                _completed_output_dir / "smoke_summary.json",
            )
            for candidate in summary_candidates:
                if candidate.is_file():
                    receipt["summary_file"] = candidate.name
                    receipt["summary_sha256"] = _sha256(candidate)
                    break
            manifest_path = _completed_output_dir / "manifest.json"
            if manifest_path.is_file():
                manifest_payload = json.loads(manifest_path.read_text(encoding="utf-8"))
                receipt.update({
                    "manifest_sha256": _sha256(manifest_path),
                    "artifact_inventory_sha256": manifest_payload.get("artifact_inventory_sha256"),
                    "artifact_count": manifest_payload.get("artifact_count"),
                    "png_sha256": {
                        name: digest
                        for name, digest in manifest_payload.get("artifact_sha256", {}).items()
                        if name.lower().endswith(".png")
                    },
                })
        _atomic_json(Path(receipt_path), receipt)
except KitWindowClosed as error:
    print(f"[ABORT] {error}", flush=True)
    exit_code = 4
except BaseException:
    # Kit's fast shutdown can terminate the interpreter before Python prints an
    # unhandled exception. Emit it explicitly so launcher failures remain
    # diagnosable from the professor-demo console.
    traceback.print_exc()
finally:
    # Preserve the mission/smoke return code through Kit's fast-shutdown path.
    simulation_app.close(exit_code=exit_code)
raise SystemExit(exit_code)
