"""Run the complete Saarthi autonomous mission in Isaac Sim."""

from __future__ import annotations

import argparse
from datetime import datetime
import importlib.metadata as metadata
import math
import os
from pathlib import Path
import subprocess
import sys
import time

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))

from isaaclab.app import AppLauncher

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument("--run-id", default=None, help="Log filename prefix")
parser.add_argument("--max-sim-time", type=float, default=None)
parser.add_argument("--environment-usd", type=Path, help="Metre/Z-up factory USD with static collisions")
parser.add_argument("--physics-dt", type=float, default=None, help="Physics step in seconds")
parser.add_argument("--real-time", action="store_true", help="Pace physics to wall-clock time")
parser.add_argument("--screenshot", action="store_true", help="Capture the actual Isaac viewport after completion")
AppLauncher.add_app_launcher_args(parser)
parser.set_defaults(visualizer=["kit"])
args = parser.parse_args()
from saarthi.sim.runtime import select_installed_experience
select_installed_experience(args)

app_launcher = AppLauncher(args)
simulation_app = app_launcher.app

from saarthi.autonomy.fsm import Event, FlightState, FlightStateMachine
from saarthi.autonomy.terminal import format_run, format_startup, format_transition
from saarthi.autonomy.mission import MissionManager, Waypoint
from saarthi.autonomy.safety import SafetyMonitor
from saarthi.config import load_project_config
from saarthi.control.controller import ControlCommand, GeometricPositionController
from saarthi.control.waypoint_controller import StabilityGate
from saarthi.metrics.mission_metrics import MissionMetrics
from saarthi.reproducibility import (
    RunManifest,
    hash_config,
    utc_now_timestamp,
    validate_run_id,
    write_manifest,
)
from saarthi.sensors.obstacle_detector import Obstacle, ObstacleDetector
from saarthi.sim.vehicle import CrazyflieVehicle
from saarthi.sim.world import SaarthiWorld
from saarthi.telemetry.logger import TelemetryLogger


def vector(values: list[float]) -> tuple[float, float, float]:
    return tuple(float(value) for value in values)  # type: ignore[return-value]


def host_metrics() -> dict[str, float | None]:
    result: dict[str, float | None] = {"gpu_memory_used_mib": None, "gpu_utilization_percent": None}
    try:
        query = subprocess.run(
            ["nvidia-smi", "--query-gpu=memory.used,utilization.gpu", "--format=csv,noheader,nounits"],
            capture_output=True,
            text=True,
            timeout=10,
            check=False,
        )
        memory, utilization = query.stdout.strip().split(",")[:2]
        result.update(gpu_memory_used_mib=float(memory), gpu_utilization_percent=float(utilization))
    except Exception:
        pass
    return result


def command_output(command: list[str], *, allow_empty: bool = False) -> str:
    """Return stripped output from a required provenance command."""

    try:
        result = subprocess.run(
            command,
            cwd=ROOT,
            capture_output=True,
            text=True,
            timeout=10,
            check=False,
        )
    except (OSError, subprocess.SubprocessError) as error:
        raise RuntimeError(f"provenance command failed: {command[0]}") from error
    output = result.stdout.strip()
    if result.returncode != 0 or (not output and not allow_empty):
        detail = result.stderr.strip() or f"exit code {result.returncode}"
        raise RuntimeError(f"provenance command failed: {command!r}: {detail}")
    return output


def build_manifest(
    *,
    run_id: str,
    success: bool,
    failure_reason: str | None,
    sim_cfg: dict[str, object],
    mission_cfg: dict[str, object],
) -> RunManifest:
    """Build provenance for the preserved deterministic v0.1 baseline run."""

    import torch

    git_commit = command_output(["git", "rev-parse", "HEAD"])
    git_status = command_output(["git", "status", "--porcelain"], allow_empty=True)
    git_dirty = bool(git_status)
    isaac_path = Path(os.environ.get("ISAAC_PATH", r"C:\isaacsim"))
    isaac_version_path = isaac_path / "VERSION"
    if not isaac_version_path.is_file():
        raise RuntimeError(f"Isaac Sim VERSION file not found: {isaac_version_path}")
    gpu_report = command_output(
        [
            "nvidia-smi",
            "--query-gpu=name,driver_version",
            "--format=csv,noheader",
        ]
    ).splitlines()[0]
    gpu_parts = [part.strip() for part in gpu_report.split(",", maxsplit=1)]
    gpu_name = gpu_parts[0]
    driver = gpu_parts[1] if len(gpu_parts) == 2 else "unavailable"
    sensor_identity = {
        "model": "configured_geometric_v01",
        "obstacles": mission_cfg["obstacles"],
        "safety_distance": mission_cfg["obstacle_safety_distance"],
        "corridor_radius": mission_cfg["obstacle_corridor_radius"],
    }
    shield_identity = {
        "runtime_shield": "none",
        "v01_flight_envelope": sim_cfg["safety"],
    }
    return RunManifest(
        run_id=run_id,
        timestamp=utc_now_timestamp(),
        git_commit=git_commit,
        git_dirty=git_dirty,
        isaac_sim_version=isaac_version_path.read_text(encoding="utf-8").strip(),
        isaac_lab_version=metadata.version("isaaclab"),
        python_version=sys.version.split()[0],
        torch_version=str(torch.__version__),
        cuda_version=str(torch.version.cuda or "unavailable"),
        gpu=gpu_name,
        driver=driver,
        algorithm="V01_CLASSICAL_BASELINE",
        checkpoint_hash=None,
        scenario="V01_DETERMINISTIC_MISSION",
        seed=0,
        sensor_config_hash=hash_config(sensor_identity),
        weather_config_hash=hash_config({"provider": "none"}),
        shield_config_hash=hash_config(shield_identity),
        denial_schedule=(),
        world="V01_PRIMITIVE_ARENA",
        success=success,
        failure_reason=failure_reason,
    )


def main() -> int:
    config = load_project_config(ROOT)
    if args.environment_usd is not None:
        config["simulation"]["environment_usd"] = str(args.environment_usd.resolve(strict=True))
        config["simulation"]["camera"] = {"eye": [17.0, -25.0, 15.0], "target": [1.0, 6.0, 3.0]}
        config["simulation"]["render_interval"] = 4
    if args.physics_dt is not None:
        if not 0.002 <= args.physics_dt <= 0.02:
            raise ValueError("physics-dt must be between 0.002 and 0.02 seconds")
        config["simulation"]["physics_dt"] = args.physics_dt
    sim_cfg, mission_cfg, vehicle_cfg = config["simulation"], config["mission"], config["vehicle"]
    if args.max_sim_time is not None:
        sim_cfg["max_sim_time"] = args.max_sim_time
    run_id = validate_run_id(args.run_id or datetime.now().strftime("mission_%Y%m%d_%H%M%S"))

    mission = MissionManager(
        [Waypoint(item["name"], vector(item["position"]), float(item["tolerance"])) for item in mission_cfg["waypoints"]],
        home_hover=vector(mission_cfg["home_hover"]),
        land=vector(mission_cfg["home_ground"]),
    )
    obstacles = [
        Obstacle(item["name"], vector(item["center"]), float(item["radius"]), float(item["height"]))
        for item in mission_cfg["obstacles"]
    ]
    detector = ObstacleDetector(
        obstacles,
        safety_distance=float(mission_cfg["obstacle_safety_distance"]),
        corridor_radius=float(mission_cfg["obstacle_corridor_radius"]),
    )
    control_cfg = vehicle_cfg["controller"]
    controller = GeometricPositionController(
        position_kp=vector(control_cfg["position_kp"]),
        velocity_kd=vector(control_cfg["velocity_kd"]),
        attitude_kp=vector(control_cfg["attitude_kp"]),
        angular_kd=vector(control_cfg["angular_kd"]),
        max_horizontal_accel=float(control_cfg["max_horizontal_accel"]),
        max_thrust_ratio=float(control_cfg["max_thrust_ratio"]),
        max_moment=vector(control_cfg["max_moment"]),
    )
    safety_cfg = sim_cfg["safety"]
    safety = SafetyMonitor(
        max_horizontal_distance=float(safety_cfg["max_horizontal_distance"]),
        max_altitude=float(safety_cfg["max_altitude"]),
        max_speed=float(safety_cfg["max_speed"]),
        max_tilt_radians=math.radians(float(safety_cfg["max_tilt_degrees"])),
    )
    metrics = MissionMetrics(total_waypoints=len(mission.waypoints))

    world = SaarthiWorld(sim_cfg, mission_cfg, vehicle_cfg)
    world.sim.reset()
    vehicle = CrazyflieVehicle(world.robot, str(sim_cfg["device"]))
    vehicle.initialize()
    dt = world.dt
    sim_time = 0.0
    state_entered = 0.0
    avoidance_target: tuple[float, float, float] | None = None
    avoidance_completed = False
    avoidance_count = 0
    obstacle_transition_observed = False
    collision_latched = False
    hover_gate = StabilityGate(
        required_time=float(sim_cfg["hover_duration"]),
        position_tolerance=float(mission_cfg["position_tolerance"]),
        speed_tolerance=float(mission_cfg["speed_tolerance"]),
    )
    takeoff_gate = StabilityGate(0.35, float(mission_cfg["position_tolerance"]), float(mission_cfg["speed_tolerance"]))
    start_wall = time.perf_counter()
    start_process_cpu = time.process_time()
    failure_reason: str | None = None

    with TelemetryLogger(ROOT / "logs", run_id) as logger:
        def on_transition(record: object) -> None:
            logger.log_transition(record)
            metrics.transition_count += 1
            print(format_transition(record, len(fsm.history)), flush=True)

        fsm = FlightStateMachine([on_transition])
        print(format_startup(), flush=True)

        def transition(event: Event, state: object) -> bool:
            nonlocal state_entered
            record = fsm.dispatch(event, state.position, state.velocity, timestamp=sim_time)
            if record is not None:
                state_entered = sim_time
                return True
            return False

        last_command = ControlCommand(0.0, (0.0, 0.0, 0.0), (0.0, 0.0, 0.0, 0.0), 0.0)
        try:
            while simulation_app.is_running() and not fsm.terminal and sim_time < float(sim_cfg["max_sim_time"]):
                state = vehicle.read_state()
                elapsed = sim_time - state_entered

                if fsm.state not in {FlightState.IDLE, FlightState.ARM, FlightState.LAND}:
                    violation = safety.violation(state.position, state.velocity, state.attitude)
                    if violation:
                        print(f"[SAFETY] {violation}", flush=True)
                        transition(Event.UNSAFE_CONDITION, state)

                if not fsm.terminal and elapsed > float(sim_cfg["state_timeout"]):
                    print(f"[TIMEOUT] state={fsm.state.value}", flush=True)
                    transition(Event.TIMEOUT, state)

                if fsm.state is FlightState.IDLE and sim_time >= float(sim_cfg["idle_duration"]):
                    transition(Event.START, state)
                elif fsm.state is FlightState.ARM and elapsed >= float(sim_cfg["arm_duration"]):
                    transition(Event.SYSTEM_READY, state)
                elif fsm.state is FlightState.TAKEOFF:
                    if takeoff_gate.update(dt, state.position, vector(mission_cfg["takeoff"]), state.velocity):
                        transition(Event.TARGET_ALTITUDE_REACHED, state)
                elif fsm.state is FlightState.HOVER:
                    if hover_gate.update(dt, state.position, vector(mission_cfg["takeoff"]), state.velocity):
                        transition(Event.STABLE, state)
                elif fsm.state is FlightState.NAVIGATE:
                    if not avoidance_completed and mission.current is not None:
                        avoid, _, obstacle = detector.should_avoid(state.position, mission.current_target)
                        if avoid and obstacle is not None:
                            avoidance_target = detector.avoidance_waypoint(state.position, mission.current_target, obstacle)
                            avoidance_count += 1
                            obstacle_transition_observed = True
                            transition(Event.OBSTACLE_DETECTED, state)
                    if fsm.state is FlightState.NAVIGATE:
                        reached = mission.update(state.position)
                        if reached:
                            metrics.reached_waypoints = len(mission.reached)
                            print(f"[MISSION] reached {reached}", flush=True)
                        if mission.complete:
                            transition(Event.MISSION_COMPLETE, state)
                elif fsm.state is FlightState.AVOID_OBSTACLE and avoidance_target is not None:
                    if math.dist(state.position, avoidance_target) <= 0.25 and math.sqrt(sum(v * v for v in state.velocity)) <= 0.45:
                        avoidance_completed = True
                        transition(Event.PATH_CLEAR, state)
                elif fsm.state is FlightState.RETURN_HOME:
                    if math.dist(state.position, mission.home_hover) <= 0.22 and math.sqrt(sum(v * v for v in state.velocity)) <= 0.4:
                        transition(Event.HOME_REACHED, state)
                elif fsm.state is FlightState.LAND:
                    speed = math.sqrt(sum(v * v for v in state.velocity))
                    if state.position[2] <= float(mission_cfg["landing_altitude"]) + 0.04 and speed <= float(mission_cfg["landing_speed_tolerance"]):
                        transition(Event.GROUND_CONTACT, state)

                if fsm.state in {FlightState.IDLE, FlightState.ARM, FlightState.FAILSAFE, FlightState.COMPLETE}:
                    target = vector(mission_cfg["home_ground"])
                    command = ControlCommand(0.0, (0.0, 0.0, 0.0), (0.0, 0.0, 0.0, 0.0), math.dist(state.position, target))
                elif fsm.state in {FlightState.TAKEOFF, FlightState.HOVER}:
                    target = vector(mission_cfg["takeoff"])
                    command = controller.compute(state.position, state.velocity, state.quaternion, state.angular_velocity_body, target, vehicle.mass)
                elif fsm.state is FlightState.NAVIGATE:
                    target = mission.current_target
                    command = controller.compute(state.position, state.velocity, state.quaternion, state.angular_velocity_body, target, vehicle.mass)
                elif fsm.state is FlightState.AVOID_OBSTACLE:
                    target = avoidance_target or mission.current_target
                    command = controller.compute(state.position, state.velocity, state.quaternion, state.angular_velocity_body, target, vehicle.mass)
                elif fsm.state is FlightState.RETURN_HOME:
                    target = mission.home_hover
                    command = controller.compute(state.position, state.velocity, state.quaternion, state.angular_velocity_body, target, vehicle.mass)
                else:  # LAND
                    landing_z = max(
                        mission.land[2],
                        mission.home_hover[2] - float(mission_cfg["landing_rate"]) * elapsed,
                    )
                    target = (mission.land[0], mission.land[1], landing_z)
                    command = controller.compute(state.position, state.velocity, state.quaternion, state.angular_velocity_body, target, vehicle.mass)

                nearest_distance, _ = detector.nearest_distance(state.position)
                if nearest_distance <= -0.03 and not collision_latched:
                    collision_latched = True
                    metrics.collision_count += 1
                    print("[COLLISION] obstacle penetration detected", flush=True)
                    transition(Event.UNSAFE_CONDITION, state)

                metrics.record_error(command.position_error)
                if metrics.simulation_steps % int(sim_cfg["telemetry_decimation"]) == 0:
                    logger.log_sample({
                        "timestamp": sim_time, "fsm_state": fsm.state.value,
                        "x": state.position[0], "y": state.position[1], "z": state.position[2],
                        "vx": state.velocity[0], "vy": state.velocity[1], "vz": state.velocity[2],
                        "roll": state.attitude[0], "pitch": state.attitude[1], "yaw": state.attitude[2],
                        "target_x": target[0], "target_y": target[1], "target_z": target[2],
                        "position_error": command.position_error,
                        "obstacle_distance": nearest_distance if math.isfinite(nearest_distance) else 999.0,
                        "control_1": command.motors[0], "control_2": command.motors[1],
                        "control_3": command.motors[2], "control_4": command.motors[3],
                    })
                last_command = command
                vehicle.apply_command(command)
                world.sim.step(render=metrics.simulation_steps % int(sim_cfg.get("render_interval", 1)) == 0)
                vehicle.update(dt)
                sim_time += dt
                if args.real_time:
                    time.sleep(max(0.0, sim_time - (time.perf_counter() - start_wall)))
        except Exception as error:
            error_text = " ".join(str(error).split()) or "no exception message"
            failure_reason = f"{type(error).__name__}: {error_text}"[:2048]
            state = vehicle.read_state()
            transition(Event.UNSAFE_CONDITION, state)
            raise
        finally:
            wall_time = time.perf_counter() - start_wall
            process_cpu_time = time.process_time() - start_process_cpu
            success = (
                fsm.state is FlightState.COMPLETE
                and obstacle_transition_observed
                and metrics.collision_count == 0
                and mission.complete
            )
            if not success and failure_reason is None:
                failure_reason = f"mission ended in {fsm.state.value}"
            manifest = build_manifest(
                run_id=run_id,
                success=success,
                failure_reason=failure_reason,
                sim_cfg=sim_cfg,
                mission_cfg=mission_cfg,
            )
            manifest_path = write_manifest(manifest, ROOT / "logs" / run_id)
            summary = metrics.summary(success, sim_time, wall_time)
            summary.update({
                "run_id": run_id,
                "final_state": fsm.state.value,
                "avoidance_count": avoidance_count,
                "obstacle_transition_observed": obstacle_transition_observed,
                "waypoints_reached": mission.reached,
                "telemetry_csv": str(logger.telemetry_path),
                "transitions_csv": str(logger.transitions_path),
                "manifest_json": str(manifest_path),
                "process_cpu_time_s": process_cpu_time,
                "average_host_cpu_utilization_percent": (
                    100.0 * process_cpu_time / (wall_time * (os.cpu_count() or 1)) if wall_time > 0 else 0.0
                ),
                **host_metrics(),
            })
            if args.screenshot and success:
                from omni.kit.viewport.utility import capture_viewport_to_file, get_active_viewport
                import hashlib
                viewport = get_active_viewport()
                if viewport is None:
                    raise RuntimeError("No viewport available for requested renderer evidence")
                picture = ROOT / "logs" / f"{run_id}_renderer.png"
                capture_viewport_to_file(viewport, file_path=str(picture))
                for _ in range(180):
                    simulation_app.update()
                    if picture.exists() and picture.stat().st_size > 1000:
                        break
                if not picture.exists():
                    raise RuntimeError("Isaac did not write requested renderer evidence")
                summary["renderer_png"] = str(picture)
                summary["renderer_sha256"] = hashlib.sha256(picture.read_bytes()).hexdigest()
            summary["factory_scene"] = world.factory_metadata
            logger.write_summary(summary)
            print(format_run(fsm.history, fsm.state), flush=True)
            print(f"[SUMMARY] {summary}", flush=True)

    return 0 if summary["mission_success"] else 2


try:
    exit_code = main()
finally:
    simulation_app.close()
raise SystemExit(exit_code)
