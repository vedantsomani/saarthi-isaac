"""Continuous single-drone factory patrol in ONE Isaac session with operator takeover.

Each lap is one word of the preserved flight FSM (IDLE ... COMPLETE). After a
lap lands, a fresh FSM starts the next lap in the same simulator, so the patrol
session is a word of L(M)*. The operator can take control at any time through
the shared command authority (HOLD then MANUAL), fly with the keyboard inside a
geofenced envelope, and hand back with AUTO. The PRAHARI Theory-of-Computation
panel shows the live DFA, epsilon-NFA, Kleene equivalence, pumping witness,
Kleene-star membership and Mealy command machine.
"""

from __future__ import annotations

import argparse
from collections import deque
import csv
from datetime import datetime
import hashlib
import json
import math
import os
from pathlib import Path
import subprocess
import sys
import time
import traceback

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))

from isaaclab.app import AppLauncher

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument("--run-id", default=None, help="output folder under logs/factory_patrol")
parser.add_argument("--laps", type=int, default=0, help="stop after this many laps; 0 = until the window closes")
parser.add_argument("--max-minutes", type=float, default=None, help="stop after the current lap once exceeded")
parser.add_argument("--lap-pause", type=float, default=3.0, help="seconds on the pad between laps")
parser.add_argument("--demo-takeover", type=int, default=0, metavar="LAP",
                    help="scripted operator takeover in this lap (deterministic demo/test); 0 = off")
parser.add_argument("--environment-usd", type=Path, default=ROOT / "logs/old_factory_isaac/factory_physics.usda")
parser.add_argument("--no-real-time", action="store_true", help="run physics as fast as possible")
AppLauncher.add_app_launcher_args(parser)
parser.set_defaults(visualizer=["kit"])
# AppLauncher reserves the name "headless"; accept it as an alias for --visualizer none.
if "--headless" in sys.argv:
    sys.argv = [value for value in sys.argv if value != "--headless"] + ["--visualizer", "none"]
args = parser.parse_args()
HEADLESS = not args.visualizer  # Isaac Lab parses "--visualizer none" to None
from saarthi.sim.runtime import select_installed_experience
select_installed_experience(args)
if not 0 <= args.laps <= 10000:
    parser.error("--laps must lie in [0, 10000]")
if args.max_minutes is not None and not 0.0 < args.max_minutes <= 1440.0:
    parser.error("--max-minutes must lie in (0, 1440]")
if not 0.5 <= args.lap_pause <= 60.0:
    parser.error("--lap-pause must lie in [0.5, 60]")
if HEADLESS and args.laps == 0 and args.max_minutes is None:
    parser.error("headless patrol needs --laps or --max-minutes")

app_launcher = AppLauncher(args)
simulation_app = app_launcher.app

from saarthi.autonomy.fsm import Event, FlightState, FlightStateMachine
from saarthi.autonomy.mission import MissionManager, Waypoint
from saarthi.autonomy.patrol import EnvelopeDecision, ManualEnvelope, held_velocity
from saarthi.autonomy.safety import SafetyMonitor
from saarthi.autonomy.terminal import format_run, format_startup, format_transition
from saarthi.autonomy.toc import AutomataSession, command_symbol
from saarthi.config import load_project_config
from saarthi.control import CommandKind, ControlCommand, FlightCommand, FlightCommandAPI, GeometricPositionController, keyboard_command
from saarthi.control.waypoint_controller import StabilityGate
from saarthi.demo import command_supervisor_rejection
from saarthi.sensors.obstacle_detector import Obstacle, ObstacleDetector
from saarthi.shield import FlightMode
from saarthi.sim.vehicle import CrazyflieVehicle
from saarthi.sim.world import SaarthiWorld


Vector3 = tuple[float, float, float]
AIRBORNE = {FlightState.TAKEOFF, FlightState.HOVER, FlightState.NAVIGATE,
            FlightState.AVOID_OBSTACLE, FlightState.RETURN_HOME, FlightState.LAND}
MANUAL_STATES = {FlightState.HOVER, FlightState.NAVIGATE, FlightState.AVOID_OBSTACLE, FlightState.RETURN_HOME}
AUTOPILOT_MODES = {FlightMode.AUTO, FlightMode.RTL, FlightMode.LAND}
ENVELOPE_MIN, ENVELOPE_MAX = (-3.0, -3.0, 0.5), (7.0, 5.0, 4.0)
MANUAL_LEASH_M = 0.8
OVERVIEW_EYE, OVERVIEW_TARGET = (9.0, -12.0, 8.0), (1.5, 1.5, 1.5)
TELEMETRY_FIELDS = [
    "timestamp", "lap", "fsm_state", "control_mode", "x", "y", "z", "vx", "vy", "vz",
    "roll", "pitch", "yaw", "target_x", "target_y", "target_z", "position_error",
    "obstacle_distance", "envelope", "held_keys", "nfa_active_states", "word_in_prefix_language",
    "control_1", "control_2", "control_3", "control_4",
]
COMMAND_FIELDS = ["timestamp", "lap", "source", "symbol", "fsm_state", "mode_before", "output",
                  "mode_after", "accepted", "reason", "mealy_conforms"]


def vector(values) -> Vector3:
    return tuple(float(value) for value in values)  # type: ignore[return-value]


def sha256(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def atomic_json(path: Path, payload: object) -> None:
    temporary = path.with_suffix(path.suffix + ".tmp")
    temporary.write_text(json.dumps(payload, indent=2, sort_keys=True) + "\n", encoding="utf-8")
    temporary.replace(path)


def gpu_metrics() -> tuple[float | None, str | None]:
    try:
        result = subprocess.run(["nvidia-smi", "--query-gpu=memory.used,name", "--format=csv,noheader,nounits"],
                                capture_output=True, text=True, timeout=5, check=False)
        memory, name = (part.strip() for part in result.stdout.splitlines()[0].split(",", 1))
        return float(memory), name
    except Exception:
        return None, None


class Lap:
    def __init__(self, number: int, started_s: float) -> None:
        self.number = number
        self.started_s = started_s
        self.ended_s: float | None = None
        self.avoidances = 0
        self.manual_s = self.hold_s = 0.0
        self.envelope_clamps = 0
        self.collisions = 0
        self.safety_violation: str | None = None
        self.operator_rtl = False
        self.waypoints: list[str] = []

    def record(self, word: list[str], accepted: bool, final_state: str, pumping: str | None, route_points: int) -> dict:
        return {
            "lap": self.number, "start_s": round(self.started_s, 3), "end_s": round(self.ended_s or 0.0, 3),
            "duration_s": round((self.ended_s or 0.0) - self.started_s, 3), "final_state": final_state,
            "word": word, "word_length": len(word), "accepted": accepted, "pumping": pumping,
            "waypoints_reached": self.waypoints, "route_complete": len(self.waypoints) == route_points,
            "avoidances": self.avoidances, "manual_time_s": round(self.manual_s, 2),
            "hold_time_s": round(self.hold_s, 2), "envelope_clamps": self.envelope_clamps,
            "operator_rtl": self.operator_rtl, "collisions": self.collisions,
            "safety_violation": self.safety_violation,
        }


def main() -> int:
    config = load_project_config(ROOT)
    sim_cfg, mission_cfg, vehicle_cfg = config["simulation"], config["mission"], config["vehicle"]
    sim_cfg.update(environment_usd=str(args.environment_usd.resolve(strict=True)), physics_dt=0.01,
                   render_interval=4, camera={"eye": list(OVERVIEW_EYE), "target": list(OVERVIEW_TARGET)})
    run_id = args.run_id or datetime.now().strftime("patrol_%Y%m%d_%H%M%S")
    if any(character not in "abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789_-" for character in run_id):
        raise ValueError("run-id must contain only letters, digits, underscore, or hyphen")
    output = ROOT / "logs" / "factory_patrol" / run_id
    output.mkdir(parents=True, exist_ok=False)
    stop_file = output / "STOP"

    waypoints = [Waypoint(item["name"], vector(item["position"]), float(item["tolerance"])) for item in mission_cfg["waypoints"]]
    mission = MissionManager(waypoints, home_hover=vector(mission_cfg["home_hover"]), land=vector(mission_cfg["home_ground"]))
    obstacles = tuple(Obstacle(item["name"], vector(item["center"]), float(item["radius"]), float(item["height"]))
                      for item in mission_cfg["obstacles"])
    detector = ObstacleDetector(obstacles, safety_distance=float(mission_cfg["obstacle_safety_distance"]),
                                corridor_radius=float(mission_cfg["obstacle_corridor_radius"]))
    envelope = ManualEnvelope(ENVELOPE_MIN, ENVELOPE_MAX, obstacles)
    gains = vehicle_cfg["controller"]
    controller = GeometricPositionController(
        position_kp=vector(gains["position_kp"]), velocity_kd=vector(gains["velocity_kd"]),
        attitude_kp=vector(gains["attitude_kp"]), angular_kd=vector(gains["angular_kd"]),
        max_horizontal_accel=float(gains["max_horizontal_accel"]), max_thrust_ratio=float(gains["max_thrust_ratio"]),
        max_moment=vector(gains["max_moment"]),
    )
    limits = sim_cfg["safety"]
    safety = SafetyMonitor(float(limits["max_horizontal_distance"]), float(limits["max_altitude"]),
                           float(limits["max_speed"]), math.radians(float(limits["max_tilt_degrees"])))
    takeoff_point, home_ground = vector(mission_cfg["takeoff"]), vector(mission_cfg["home_ground"])
    state_timeout = float(sim_cfg["state_timeout"])

    world = SaarthiWorld(sim_cfg, mission_cfg, vehicle_cfg)
    world.sim.reset()
    vehicle = CrazyflieVehicle(world.robot, str(sim_cfg["device"]))
    vehicle.initialize()
    dt = world.dt

    requests: deque[FlightCommand | str] = deque()
    dashboard = None
    if not HEADLESS:
        from saarthi.sim.patrol_dashboard import PatrolDashboard
        dashboard = PatrolDashboard(requests.append)
    api = FlightCommandAPI()
    toc = AutomataSession()
    print(format_startup(), flush=True)
    print(f"[PATROL] logs: {output}", flush=True)
    print(f"[PATROL] stop after the current lap by creating: {stop_file}", flush=True)

    telemetry_stream = (output / "telemetry.csv").open("w", newline="", encoding="utf-8")
    transitions_stream = (output / "transitions.csv").open("w", newline="", encoding="utf-8")
    commands_stream = (output / "commands.csv").open("w", newline="", encoding="utf-8")
    telemetry = csv.DictWriter(telemetry_stream, fieldnames=TELEMETRY_FIELDS)
    transitions = csv.DictWriter(transitions_stream, fieldnames=["timestamp", "lap", "previous_state", "event", "next_state",
                                                                 "x", "y", "z", "vx", "vy", "vz"])
    commands = csv.DictWriter(commands_stream, fieldnames=COMMAND_FIELDS)
    for writer in (telemetry, transitions, commands):
        writer.writeheader()

    sim_time = 0.0
    wall_start = time.perf_counter()
    lap = Lap(1, 0.0)
    lap_records: list[dict] = []
    stop_reason: str | None = None
    stop_after_lap = False
    chase_camera = False
    status = "Patrol starting"
    envelope_decision = EnvelopeDecision.PASS
    hold_target: Vector3 = takeoff_point
    manual_target: Vector3 | None = None
    scripted_keys: set[str] = set()
    takeover_events: list[tuple[float, object]] = []
    takeover_armed = False
    peak_gpu_mib, gpu_name = None, None
    next_gpu_s = next_ui_s = 0.0
    step_count = 0

    fsm: FlightStateMachine
    state_entered = 0.0
    landed_at: float | None = None
    avoidance_target: Vector3 | None = None
    avoidance_completed = False
    collision_latched = False
    autopilot_sent: set[str] = set()
    hover_gate = StabilityGate(float(sim_cfg["hover_duration"]), float(mission_cfg["position_tolerance"]), float(mission_cfg["speed_tolerance"]))
    takeoff_gate = StabilityGate(0.35, float(mission_cfg["position_tolerance"]), float(mission_cfg["speed_tolerance"]))

    def on_transition(record) -> None:
        transitions.writerow({"timestamp": round(record.timestamp, 4), "lap": lap.number,
                              "previous_state": record.previous_state.value, "event": record.event.value,
                              "next_state": record.next_state.value,
                              **{axis: record.position[i] for i, axis in enumerate("xyz")},
                              **{f"v{axis}": record.velocity[i] for i, axis in enumerate("xyz")}})
        transitions_stream.flush()
        toc.observe_event(record.previous_state.value, record.event.value, record.next_state.value)
        print(f"[LAP {lap.number}] " + format_transition(record, len(fsm.history)), flush=True)

    def new_lap_fsm() -> None:
        nonlocal fsm, state_entered, avoidance_target, avoidance_completed, collision_latched, landed_at
        fsm = FlightStateMachine([on_transition])
        mission.reset(); hover_gate.reset(); takeoff_gate.reset()
        state_entered = sim_time
        avoidance_target, avoidance_completed, collision_latched, landed_at = None, False, False, None
        autopilot_sent.clear()

    new_lap_fsm()

    def transition(event: Event, state) -> bool:
        nonlocal state_entered
        if fsm.dispatch(event, state.position, state.velocity, timestamp=sim_time) is None:
            return False
        state_entered = sim_time
        hover_gate.reset(); takeoff_gate.reset()
        return True

    def autopilot(tag: str, *items: FlightCommand) -> None:
        if tag not in autopilot_sent:
            autopilot_sent.add(tag)
            requests.extend(items)

    def operator_rejection(command: FlightCommand) -> str | None:
        if command.source == "autopilot":
            return None
        if command.kind in {CommandKind.ARM, CommandKind.DISARM, CommandKind.TAKEOFF, CommandKind.RESET}:
            return "AUTOPILOT_OWNS_LAP_SEQUENCE"
        if command.kind in {CommandKind.TRIGGER_GNSS_DENIAL, CommandKind.RESTORE_GNSS, CommandKind.INJECT_GUST}:
            return "NOT_MODELLED_IN_FACTORY_PATROL"
        if command.kind is CommandKind.SET_MODE and command.requested_mode is FlightMode.MANUAL and fsm.state not in MANUAL_STATES:
            return "MANUAL_REQUIRES_AIRBORNE_MISSION_STATE"
        if command.kind in {CommandKind.SET_MODE, CommandKind.EMERGENCY_HOLD} and fsm.state not in AIRBORNE:
            return "VEHICLE_NOT_AIRBORNE"
        return command_supervisor_rejection(command, fsm.state)

    def handle(command: FlightCommand, state) -> None:
        nonlocal status, hold_target, manual_target
        mode_before = api.mode
        rejection = operator_rejection(command)
        row = {"timestamp": round(sim_time, 3), "lap": lap.number, "source": command.source,
               "symbol": command_symbol(command), "fsm_state": fsm.state.value, "mode_before": mode_before.value}
        if rejection is not None:
            commands.writerow({**row, "output": "SUPERVISOR_REJECTED", "mode_after": mode_before.value,
                               "accepted": False, "reason": rejection, "mealy_conforms": ""})
            status = f"Rejected by supervisor: {rejection}"
            return
        result = api.dispatch(command)
        step = toc.observe_command(sim_time, command, result.event, api.mode)
        commands.writerow({**row, "output": result.event, "mode_after": api.mode.value, "accepted": result.accepted,
                           "reason": result.reason, "mealy_conforms": step.conforms})
        if not result.accepted:
            if command.source != "autopilot":
                hint = " (go through HOLD: press M)" if command.requested_mode is FlightMode.MANUAL else ""
                status = f"Rejected: {step.describe()}{hint}"
            return
        if command.source != "autopilot" and command.kind is not CommandKind.MANUAL_VELOCITY:
            status = f"Operator: {step.describe()}"
        if command.kind is CommandKind.ARM and fsm.state is FlightState.IDLE:
            transition(Event.START, state)
        elif command.kind is CommandKind.TAKEOFF and fsm.state is FlightState.ARM:
            transition(Event.SYSTEM_READY, state)
        elif api.mode is FlightMode.HOLD and mode_before is not FlightMode.HOLD:
            hold_target = state.position
        elif api.mode is FlightMode.MANUAL and mode_before is not FlightMode.MANUAL:
            manual_target = hold_target if mode_before is FlightMode.HOLD else state.position
        elif (command.kind is CommandKind.SET_MODE and command.requested_mode is FlightMode.RTL
              and command.source != "autopilot" and fsm.state is FlightState.NAVIGATE):
            lap.operator_rtl = True
            transition(Event.MISSION_COMPLETE, state)
            status = "Operator RTL: mission_complete, returning home"

    def finish_lap(state) -> None:
        nonlocal lap, status
        lap.ended_s = sim_time
        lap.waypoints = list(mission.reached)
        language = toc.finish_lap()
        record = lap.record(language.word, language.accepted, fsm.state.value, language.pumping, len(mission.waypoints))
        lap_records.append(record)
        for stream in (telemetry_stream, transitions_stream, commands_stream):
            stream.flush()
        with (output / "laps.jsonl").open("a", encoding="utf-8") as stream:
            stream.write(json.dumps(record, sort_keys=True) + "\n")
        print(format_run(fsm.history, fsm.state).replace("[DFA]", f"[LAP {lap.number}]"), flush=True)
        if language.pumping:
            print(f"[LAP {lap.number}] pumping: {language.pumping}", flush=True)
        write_summary(None)
        status = f"Lap {lap.number} {'ACCEPTED' if language.accepted else 'REJECTED'}"

    def write_summary(final_reason: str | None) -> dict:
        finished = [record for record in lap_records if not record.get("interrupted")]
        accepted = sum(record["accepted"] for record in finished)
        summary = {
            "schema_version": 1, "run_id": run_id, "integration_level": "FACTORY_PATROL_SESSION",
            "single_drone": True, "single_simulator_session": True,
            "laps_completed": len(finished), "laps_accepted": accepted,
            "laps_interrupted": len(lap_records) - len(finished),
            "all_laps_accepted": bool(finished) and accepted == len(finished),
            "session_in_star_language": toc.session_nfa.accepting,
            "laps": lap_records, "stop_reason": final_reason or "running",
            "operator_inputs": len(toc.mealy_steps), "mealy_rejections": toc.mealy_rejections,
            "mealy_nonconforming": toc.mealy_nonconforming,
            "manual_time_s": round(sum(record["manual_time_s"] for record in lap_records), 2),
            "collisions": sum(record["collisions"] for record in lap_records),
            "sim_time_s": round(sim_time, 3), "wall_time_s": round(time.perf_counter() - wall_start, 3),
            "real_time": not args.no_real_time, "physics_dt_s": dt, "demo_takeover_lap": args.demo_takeover or None,
            "peak_gpu_memory_mib": peak_gpu_mib, "gpu": gpu_name,
            "manual_envelope_m": {"min": ENVELOPE_MIN, "max": ENVELOPE_MAX, "keep_out_margin": envelope.keep_out_margin_m},
            "factory_scene": world.factory_metadata,
            "boundary": "Approximate simulation; factory friction assumed; manual envelope is a setpoint clamp, not a physics guarantee.",
        }
        atomic_json(output / "summary.json", summary)
        atomic_json(output / "toc_report.json", toc.to_report())
        return summary

    def lap_should_stop() -> str | None:
        if stop_after_lap or stop_file.exists():
            return "operator_stop"
        if args.laps and len(lap_records) >= args.laps:
            return "lap_limit"
        if args.max_minutes is not None and time.perf_counter() - wall_start >= args.max_minutes * 60.0:
            return "time_limit"
        return None

    try:
        while simulation_app.is_running():
            state = vehicle.read_state()
            elapsed = sim_time - state_entered

            # Scripted takeover: same request path as the panel and keyboard.
            if args.demo_takeover == lap.number and not takeover_armed and "WP2" in mission.reached:
                takeover_armed = True
                takeover_events = [(sim_time + 0.5, "TAKE_CONTROL"), (sim_time + 1.2, ("press", "X")),
                                   (sim_time + 2.2, ("release", "X")), (sim_time + 2.3, ("press", "A")),
                                   (sim_time + 3.8, ("release", "A")), (sim_time + 5.0, keyboard_command("3")),
                                   # Raw MANUAL from AUTO: the Mealy machine must output MODE_REJECTED.
                                   (sim_time + 5.5, keyboard_command("1"))]
            while takeover_events and takeover_events[0][0] <= sim_time:
                _, item = takeover_events.pop(0)
                if isinstance(item, tuple):
                    action, key = item
                    if action == "press":
                        scripted_keys.add(key); requests.append(keyboard_command(key))
                    else:
                        scripted_keys.discard(key)
                else:
                    requests.append(item)

            # Autopilot owns the lap sequence; the operator owns modes.
            if fsm.state is FlightState.IDLE and elapsed >= float(sim_cfg["idle_duration"]):
                autopilot("arm", FlightCommand(CommandKind.ARM, "autopilot"))
            elif fsm.state is FlightState.ARM and elapsed >= float(sim_cfg["arm_duration"]):
                autopilot("takeoff", FlightCommand(CommandKind.TAKEOFF, "autopilot"),
                          FlightCommand(CommandKind.SET_MODE, "autopilot", requested_mode=FlightMode.AUTO))

            while requests:
                item = requests.popleft()
                if item == "TAKE_CONTROL":
                    if fsm.state not in MANUAL_STATES:
                        status = "Take control: available in HOVER, NAVIGATE, AVOID_OBSTACLE, RETURN_HOME"
                        continue
                    sequence = [] if api.mode in {FlightMode.HOLD, FlightMode.MANUAL} else [FlightMode.HOLD]
                    for mode in (*sequence, FlightMode.MANUAL):
                        handle(FlightCommand(CommandKind.SET_MODE, "operator", requested_mode=mode), state)
                elif item == "CAMERA":
                    chase_camera = not chase_camera
                    if not chase_camera:
                        world.sim.set_camera_view(OVERVIEW_EYE, OVERVIEW_TARGET)
                elif item == "STOP_AFTER_LAP":
                    stop_after_lap = True; status = "Stopping after this lap"
                else:
                    handle(item, state)

            autopilot_active = api.mode in AUTOPILOT_MODES
            if fsm.state in AIRBORNE and not autopilot_active:
                state_entered += dt  # operator time does not count toward the autonomous state timeout
                elapsed = sim_time - state_entered
                if api.mode is FlightMode.MANUAL:
                    lap.manual_s += dt
                elif api.mode is FlightMode.HOLD:
                    lap.hold_s += dt

            if fsm.state in AIRBORNE and fsm.state is not FlightState.LAND:
                violation = safety.violation(state.position, state.velocity, state.attitude)
                if violation:
                    lap.safety_violation = violation
                    print(f"[SAFETY] {violation}", flush=True)
                    transition(Event.UNSAFE_CONDITION, state)
            if fsm.state in AIRBORNE and autopilot_active and elapsed > state_timeout:
                print(f"[TIMEOUT] state={fsm.state.value}", flush=True)
                transition(Event.TIMEOUT, state)

            if autopilot_active:
                if fsm.state is FlightState.TAKEOFF and takeoff_gate.update(dt, state.position, takeoff_point, state.velocity):
                    transition(Event.TARGET_ALTITUDE_REACHED, state)
                elif fsm.state is FlightState.HOVER and hover_gate.update(dt, state.position, takeoff_point, state.velocity):
                    transition(Event.STABLE, state)
                elif fsm.state is FlightState.NAVIGATE:
                    if not avoidance_completed and mission.current is not None:
                        avoid, _, obstacle = detector.should_avoid(state.position, mission.current_target)
                        if avoid and obstacle is not None:
                            avoidance_target = detector.avoidance_waypoint(state.position, mission.current_target, obstacle)
                            lap.avoidances += 1
                            transition(Event.OBSTACLE_DETECTED, state)
                    if fsm.state is FlightState.NAVIGATE:
                        reached = mission.update(state.position)
                        if reached:
                            print(f"[LAP {lap.number}] reached {reached}", flush=True)
                        if mission.complete:
                            transition(Event.MISSION_COMPLETE, state)
                            autopilot("rtl", FlightCommand(CommandKind.SET_MODE, "autopilot", requested_mode=FlightMode.RTL))
                elif fsm.state is FlightState.AVOID_OBSTACLE and avoidance_target is not None:
                    if math.dist(state.position, avoidance_target) <= 0.25 and math.hypot(*state.velocity) <= 0.45:
                        avoidance_completed = True
                        transition(Event.PATH_CLEAR, state)
                elif fsm.state is FlightState.RETURN_HOME:
                    if math.dist(state.position, mission.home_hover) <= 0.22 and math.hypot(*state.velocity) <= 0.4:
                        transition(Event.HOME_REACHED, state)
                        autopilot("land", FlightCommand(CommandKind.SET_MODE, "autopilot", requested_mode=FlightMode.LAND))
                elif fsm.state is FlightState.LAND:
                    if (state.position[2] <= float(mission_cfg["landing_altitude"]) + 0.04
                            and math.hypot(*state.velocity) <= float(mission_cfg["landing_speed_tolerance"])):
                        transition(Event.GROUND_CONTACT, state)
                        to_land = [] if api.mode is FlightMode.LAND else [
                            FlightCommand(CommandKind.SET_MODE, "autopilot", requested_mode=FlightMode.LAND)]
                        autopilot("disarm", *to_land, FlightCommand(CommandKind.DISARM, "autopilot"))

            # Setpoint selection: the controller always flies physically through PhysX.
            envelope_decision = EnvelopeDecision.PASS
            if fsm.state not in AIRBORNE:
                target = home_ground
                command = ControlCommand(0.0, (0.0, 0.0, 0.0), (0.0, 0.0, 0.0, 0.0), math.dist(state.position, target))
            else:
                if api.mode is FlightMode.MANUAL:
                    manual_target = manual_target or state.position
                    keys = (dashboard.held_keys if dashboard is not None else set()) | scripted_keys
                    velocity = held_velocity(keys)
                    if any(velocity) and math.dist(manual_target, state.position) <= MANUAL_LEASH_M:
                        manual_target, envelope_decision = envelope.advance(manual_target, velocity, dt)
                        if envelope_decision is not EnvelopeDecision.PASS:
                            lap.envelope_clamps += 1
                    target = manual_target
                elif api.mode is FlightMode.HOLD:
                    target = hold_target
                elif fsm.state in {FlightState.TAKEOFF, FlightState.HOVER}:
                    target = takeoff_point
                elif fsm.state is FlightState.NAVIGATE:
                    target = mission.current_target
                elif fsm.state is FlightState.AVOID_OBSTACLE:
                    target = avoidance_target or mission.current_target
                elif fsm.state is FlightState.RETURN_HOME:
                    target = mission.home_hover
                else:
                    landing_z = max(mission.land[2], mission.home_hover[2] - float(mission_cfg["landing_rate"]) * elapsed)
                    target = (mission.land[0], mission.land[1], landing_z)
                command = controller.compute(state.position, state.velocity, state.quaternion,
                                             state.angular_velocity_body, target, vehicle.mass)

            nearest, _ = detector.nearest_distance(state.position)
            if nearest <= -0.03 and not collision_latched:
                collision_latched = True
                lap.collisions += 1
                print("[COLLISION] obstacle penetration detected", flush=True)
                transition(Event.UNSAFE_CONDITION, state)

            # Lap boundaries: a landed lap restarts in the same session.
            if fsm.terminal and lap.ended_s is None:
                if fsm.state is FlightState.FAILSAFE:
                    finish_lap(state)
                    stop_reason = "failsafe"
                    status = "FAILSAFE is absorbing: lap word rejected, patrol halted. Close the window to finish."
                    if dashboard is None:
                        break
                landed_at = landed_at if landed_at is not None else sim_time
                if api.mode is FlightMode.DISARMED and sim_time - landed_at >= args.lap_pause:
                    finish_lap(state)
                    stop_reason = lap_should_stop()
                    if stop_reason:
                        break
                    lap = Lap(lap.number + 1, sim_time)
                    toc.start_lap()
                    new_lap_fsm()
                    hold_target, manual_target = takeoff_point, None
                    status = f"Lap {lap.number} starting"

            if step_count % 5 == 0:
                keys = sorted((dashboard.held_keys if dashboard is not None else set()) | scripted_keys)
                telemetry.writerow({
                    "timestamp": round(sim_time, 3), "lap": lap.number, "fsm_state": fsm.state.value,
                    "control_mode": api.mode.value,
                    **{axis: state.position[i] for i, axis in enumerate("xyz")},
                    **{f"v{axis}": state.velocity[i] for i, axis in enumerate("xyz")},
                    "roll": state.attitude[0], "pitch": state.attitude[1], "yaw": state.attitude[2],
                    "target_x": target[0], "target_y": target[1], "target_z": target[2],
                    "position_error": command.position_error,
                    "obstacle_distance": nearest if math.isfinite(nearest) else 999.0,
                    "envelope": envelope_decision.value, "held_keys": "".join(keys),
                    "nfa_active_states": len(toc.lap_nfa.active), "word_in_prefix_language": toc.lap_nfa.alive,
                    "control_1": command.motors[0], "control_2": command.motors[1],
                    "control_3": command.motors[2], "control_4": command.motors[3],
                })

            if sim_time >= next_gpu_s:
                memory, name = gpu_metrics()
                if memory is not None:
                    peak_gpu_mib = max(peak_gpu_mib or 0.0, memory)
                gpu_name = name or gpu_name
                next_gpu_s = sim_time + 5.0

            if dashboard is not None and sim_time >= next_ui_s:
                keys = sorted(dashboard.held_keys | scripted_keys)
                flight = {
                    "LAP": f"{lap.number}   (accepted {toc.accepted_laps} of {len(lap_records)} finished)",
                    "FSM": fsm.state.value, "MODE": api.mode.value, "ARMED": "YES" if api.armed else "NO",
                    "WAYPOINTS": f"{len(mission.reached)} / {len(mission.waypoints)}  {' '.join(mission.reached)}",
                    "AVOIDANCES": str(lap.avoidances),
                    "POSITION": "{:.2f}, {:.2f}, {:.2f} m".format(*state.position),
                    "TARGET": "{:.2f}, {:.2f}, {:.2f} m".format(*target),
                    "SPEED": f"{math.hypot(*state.velocity):.2f} m/s",
                    "OBSTACLE": f"{nearest:.2f} m" if math.isfinite(nearest) else "-",
                    "ENVELOPE": envelope_decision.value, "CAMERA": "CHASE" if chase_camera else "OVERVIEW",
                    "KEYS": " ".join(keys) or "-", "STATUS": status,
                }
                dashboard.update(flight, toc.panel_lines(), visited=toc.visited, current=toc.dfa_state)
                next_ui_s = sim_time + 0.1

            vehicle.apply_command(command)
            render = step_count % 4 == 0
            if render and chase_camera:
                p = state.position
                world.sim.set_camera_view((p[0] - 2.6, p[1] - 3.4, p[2] + 1.6), p)
            world.sim.step(render=render)
            vehicle.update(dt)
            sim_time += dt
            step_count += 1
            if not args.no_real_time:
                time.sleep(max(0.0, sim_time - (time.perf_counter() - wall_start)))
        else:
            stop_reason = stop_reason or "window_closed"
    except Exception:
        stop_reason = "exception"
        raise
    finally:
        if dashboard is not None:
            dashboard.close()
        if lap.ended_s is None and fsm.history:
            lap.ended_s = sim_time
            language = toc.lap
            language.final_state = fsm.state.value
            lap_records.append({**lap.record(language.word, False, fsm.state.value, None, len(mission.waypoints)),
                                "interrupted": True})
        summary = write_summary(stop_reason or "unknown")
        for stream in (telemetry_stream, transitions_stream, commands_stream):
            stream.close()
        hashes = {path.name: sha256(path) for path in sorted(output.iterdir())
                  if path.is_file() and path.name not in {"manifest.json", "STOP"}}
        atomic_json(output / "manifest.json", {
            "schema_version": 1, "run_id": run_id, "timestamp": datetime.now().isoformat(timespec="seconds"),
            "environment_usd": sim_cfg["environment_usd"], "environment_sha256": sha256(Path(sim_cfg["environment_usd"])),
            "artifact_sha256": hashes,
        })
        print(f"[PATROL] stop_reason={summary['stop_reason']} laps={summary['laps_completed']} "
              f"accepted={summary['laps_accepted']} session_in_L*={summary['session_in_star_language']}", flush=True)
        print(f"[PATROL] logs: {output}", flush=True)

    ok = (bool(lap_records) and summary["all_laps_accepted"] and summary["collisions"] == 0
          and summary["mealy_nonconforming"] == 0)
    return 0 if ok else 2


exit_code = 3
try:
    exit_code = main()
except BaseException:
    traceback.print_exc()
finally:
    # Kit's fast shutdown exits inside close(); pass the code through it.
    simulation_app.close(exit_code=exit_code)
raise SystemExit(exit_code)
