"""ctypes bridge for the fixed-size C11 PRAHARI monitor and shield."""

from __future__ import annotations

import ctypes
from dataclasses import dataclass
import math
import os
from pathlib import Path
import shutil
import subprocess

from saarthi.shield import (
    EstimatorHealth,
    FlightMode,
    NavigationIntent,
    SafetyProperty,
    ShieldConfig,
    ShieldContext,
    ShieldDecision,
)


MAX_OBSTACLES = 8
MODE_INDEX = {mode: index for index, mode in enumerate(FlightMode)}
HEALTH_INDEX = {health: index for index, health in enumerate(EstimatorHealth)}
DECISIONS = (
    ShieldDecision.PASS,
    ShieldDecision.MODIFY,
    ShieldDecision.OVERRIDE,
    ShieldDecision.FAILSAFE,
)
PROPERTY_BITS = {
    SafetyProperty.LAND_SEQUENCE: 1 << 0,
    SafetyProperty.HIGH_UNCERTAINTY_SPEED: 1 << 1,
    SafetyProperty.BAD_FLOW_DESCENT: 1 << 2,
    SafetyProperty.CRITICAL_ESTIMATOR_RESPONSE: 1 << 3,
    SafetyProperty.FLIGHT_ENVELOPE: 1 << 4,
    SafetyProperty.COLLISION_HORIZON: 1 << 5,
    SafetyProperty.COMMAND_MODE_VALIDITY: 1 << 6,
    SafetyProperty.FAILSAFE_REACHABILITY: 1 << 7,
}


class CConfig(ctypes.Structure):
    _fields_ = [
        ("covariance_high_m2", ctypes.c_double),
        ("safe_horizontal_speed_mps", ctypes.c_double),
        ("flow_min_quality", ctypes.c_double),
        ("bad_flow_timeout_s", ctypes.c_double),
        ("critical_response_steps", ctypes.c_uint32),
        ("min_altitude_m", ctypes.c_double),
        ("max_altitude_m", ctypes.c_double),
        ("max_speed_mps", ctypes.c_double),
        ("max_horizontal_speed_mps", ctypes.c_double),
        ("max_vertical_speed_mps", ctypes.c_double),
        ("max_yaw_rate_rps", ctypes.c_double),
        ("max_tilt_rad", ctypes.c_double),
        ("geofence_min_x_m", ctypes.c_double),
        ("geofence_max_x_m", ctypes.c_double),
        ("geofence_min_y_m", ctypes.c_double),
        ("geofence_max_y_m", ctypes.c_double),
        ("collision_margin_m", ctypes.c_double),
        ("lookahead_steps", ctypes.c_uint32),
        ("mode_transition_masks", ctypes.c_uint32 * len(FlightMode)),
    ]


class CIntent(ctypes.Structure):
    _fields_ = [
        ("vx_mps", ctypes.c_double),
        ("vy_mps", ctypes.c_double),
        ("vz_mps", ctypes.c_double),
        ("yaw_rate_rps", ctypes.c_double),
        ("mode", ctypes.c_uint32),
    ]


class CObstacle(ctypes.Structure):
    _fields_ = [
        ("center_m", ctypes.c_double * 3),
        ("radius_m", ctypes.c_double),
    ]


class CContext(ctypes.Structure):
    _fields_ = [
        ("position_m", ctypes.c_double * 3),
        ("covariance_trace_m2", ctypes.c_double),
        ("flow_quality", ctypes.c_double),
        ("estimator_health", ctypes.c_uint32),
        ("tilt_rad", ctypes.c_double),
        ("current_mode", ctypes.c_uint32),
        ("land_state_allowed", ctypes.c_uint32),
        ("safe_descent_authorized", ctypes.c_uint32),
        ("fallback_reachable", ctypes.c_uint32),
        ("obstacle_count", ctypes.c_uint32),
        ("obstacles", CObstacle * MAX_OBSTACLES),
    ]


class CMemory(ctypes.Structure):
    _fields_ = [
        ("bad_flow_duration_s", ctypes.c_double),
        ("critical_estimator_steps", ctypes.c_uint32),
    ]


class CResult(ctypes.Structure):
    _fields_ = [
        ("executed_action", CIntent),
        ("decision", ctypes.c_uint32),
        ("candidate_property_mask", ctypes.c_uint32),
        ("residual_property_mask", ctypes.c_uint32),
    ]


@dataclass(frozen=True, slots=True)
class EmbeddedResult:
    executed_action: NavigationIntent
    decision: ShieldDecision
    candidate_property_mask: int
    residual_property_mask: int


def monitor_flight_envelope(
    *, altitude_m: float, speed_mps: float, min_altitude_m: float = 0.1,
    max_altitude_m: float = 30.0, max_speed_mps: float = 5.0,
) -> bool:
    values = (altitude_m, speed_mps, min_altitude_m, max_altitude_m, max_speed_mps)
    if any(
        type(value) not in (int, float) or type(value) is bool or not math.isfinite(value)
        for value in values
    ):
        raise ValueError("monitor inputs must be finite numeric")
    if not 0.0 <= min_altitude_m < max_altitude_m or max_speed_mps <= 0.0:
        raise ValueError("monitor limits are inconsistent")
    return min_altitude_m <= altitude_m <= max_altitude_m and 0.0 <= speed_mps <= max_speed_mps


def find_c_compiler() -> Path:
    visual_studio_roots = (
        Path(r"C:\Program Files (x86)\Microsoft Visual Studio"),
        Path(r"C:\Program Files\Microsoft Visual Studio"),
    )
    msvc_candidates = sorted(
        candidate
        for root in visual_studio_roots
        if root.is_dir()
        for candidate in root.glob("*/*/VC/Tools/MSVC/*/bin/Hostx64/x64/cl.exe")
    )
    if msvc_candidates:
        return msvc_candidates[-1]
    candidates = (
        Path(r"C:\msys64\ucrt64\bin\gcc.exe"),
        Path(r"C:\msys64\mingw64\bin\gcc.exe"),
    )
    for candidate in candidates:
        if candidate.is_file():
            return candidate
    discovered = shutil.which("gcc") or shutil.which("clang")
    if discovered is None:
        raise RuntimeError("a C11 compiler is required for embedded host verification")
    return Path(discovered)


def compile_embedded_library(output_dir: str | Path) -> tuple[Path, tuple[str, ...]]:
    output = Path(output_dir)
    output.mkdir(parents=True, exist_ok=True)
    source = Path(__file__).with_name("prahari_monitor.c")
    library = output / ("prahari_monitor.dll" if os.name == "nt" else "libprahari_monitor.so")
    compiler = find_c_compiler()
    environment = os.environ.copy()
    if compiler.name.lower() == "cl.exe":
        version_root = compiler.parents[3]
        sdk_root = Path(r"C:\Program Files (x86)\Windows Kits\10")
        sdk_versions = sorted(
            path.name for path in (sdk_root / "Include").iterdir()
            if path.is_dir() and (sdk_root / "Lib" / path.name).is_dir()
        )
        if not sdk_versions:
            raise RuntimeError("MSVC was found but no matching Windows SDK was detected")
        sdk_version = sdk_versions[-1]
        include_paths = (
            version_root / "include",
            sdk_root / "Include" / sdk_version / "ucrt",
            sdk_root / "Include" / sdk_version / "shared",
            sdk_root / "Include" / sdk_version / "um",
        )
        library_paths = (
            version_root / "lib" / "x64",
            sdk_root / "Lib" / sdk_version / "ucrt" / "x64",
            sdk_root / "Lib" / sdk_version / "um" / "x64",
        )
        environment["INCLUDE"] = ";".join(str(path) for path in include_paths)
        environment["LIB"] = ";".join(str(path) for path in library_paths)
        environment["PATH"] = os.pathsep.join((
            str(compiler.parent),
            str(sdk_root / "bin" / sdk_version / "x64"),
            environment.get("PATH", ""),
        ))
        command = (
            str(compiler), "/nologo", "/std:c11", "/O2", "/W4", "/WX", "/LD",
            str(source.resolve()), f"/Fe:{library.resolve()}",
            f"/Fo:{(output / 'prahari_monitor.obj').resolve()}",
        )
    else:
        environment["PATH"] = os.pathsep.join((
            str(compiler.parent), environment.get("PATH", "")
        ))
        command = (
            str(compiler), "-std=c11", "-O2", "-Wall", "-Wextra", "-Werror",
            "-shared", "-fPIC", str(source.resolve()), "-o", str(library.resolve()), "-lm",
        )
    completed = subprocess.run(
        command, cwd=output, env=environment, capture_output=True, text=True, check=False
    )
    if completed.returncode != 0 or not library.is_file():
        raise RuntimeError(
            f"embedded compilation failed ({completed.returncode}): "
            f"{completed.stdout}\n{completed.stderr}"
        )
    return library, command


def property_mask(properties: object) -> int:
    return sum(PROPERTY_BITS[item] for item in properties)  # type: ignore[union-attr]


class EmbeddedShield:
    def __init__(self, library_path: str | Path, config: ShieldConfig = ShieldConfig()) -> None:
        if type(config) is not ShieldConfig:
            raise ValueError("config must be ShieldConfig")
        self.config = config
        self.library = ctypes.CDLL(str(Path(library_path).resolve()))
        self.library.prahari_shield_step.argtypes = [
            ctypes.POINTER(CConfig), ctypes.POINTER(CMemory),
            ctypes.POINTER(CContext), ctypes.POINTER(CIntent), ctypes.c_double,
        ]
        self.library.prahari_shield_step.restype = CResult
        self.library.prahari_reset.argtypes = [ctypes.POINTER(CMemory)]
        self.library.prahari_reset.restype = None
        for name in (
            "prahari_sizeof_config", "prahari_sizeof_context",
            "prahari_sizeof_memory", "prahari_sizeof_result",
        ):
            getattr(self.library, name).argtypes = []
            getattr(self.library, name).restype = ctypes.c_size_t
        self.c_config = self._config(config)
        self.memory = CMemory()
        self.reset()
        sizes = self.structure_sizes
        expected = {
            "config": ctypes.sizeof(CConfig), "context": ctypes.sizeof(CContext),
            "memory": ctypes.sizeof(CMemory), "result": ctypes.sizeof(CResult),
        }
        if sizes != expected:
            raise RuntimeError(f"C/Python ABI size mismatch: C={sizes}, ctypes={expected}")

    @property
    def structure_sizes(self) -> dict[str, int]:
        return {
            "config": self.library.prahari_sizeof_config(),
            "context": self.library.prahari_sizeof_context(),
            "memory": self.library.prahari_sizeof_memory(),
            "result": self.library.prahari_sizeof_result(),
        }

    @staticmethod
    def _config(config: ShieldConfig) -> CConfig:
        value = CConfig()
        for name in (
            "covariance_high_m2", "safe_horizontal_speed_mps", "flow_min_quality",
            "bad_flow_timeout_s", "critical_response_steps", "min_altitude_m",
            "max_altitude_m", "max_speed_mps", "max_horizontal_speed_mps",
            "max_vertical_speed_mps", "max_yaw_rate_rps", "max_tilt_rad",
            "collision_margin_m", "lookahead_steps",
        ):
            setattr(value, name, getattr(config, name))
        value.geofence_min_x_m = config.geofence.min_x_m
        value.geofence_max_x_m = config.geofence.max_x_m
        value.geofence_min_y_m = config.geofence.min_y_m
        value.geofence_max_y_m = config.geofence.max_y_m
        for mode, destinations in config.mode_transitions.items():
            value.mode_transition_masks[MODE_INDEX[mode]] = sum(
                1 << MODE_INDEX[destination] for destination in destinations
            )
        return value

    def reset(self) -> None:
        self.library.prahari_reset(ctypes.byref(self.memory))

    def step(
        self, candidate: NavigationIntent, context: ShieldContext, *, dt_s: float
    ) -> EmbeddedResult:
        if type(candidate) is not NavigationIntent or type(context) is not ShieldContext:
            raise ValueError("embedded step requires NavigationIntent and ShieldContext")
        if type(dt_s) not in (int, float) or type(dt_s) is bool or not math.isfinite(dt_s) or dt_s <= 0.0:
            raise ValueError("dt_s must be positive finite numeric")
        if len(context.obstacles) > MAX_OBSTACLES:
            raise ValueError(f"embedded context supports at most {MAX_OBSTACLES} obstacles")
        c_context = CContext()
        for index, coordinate in enumerate(context.position_m):
            c_context.position_m[index] = coordinate
        c_context.covariance_trace_m2 = context.covariance_trace_m2
        c_context.flow_quality = context.flow_quality
        c_context.estimator_health = HEALTH_INDEX[context.estimator_health]
        c_context.tilt_rad = context.tilt_rad
        c_context.current_mode = MODE_INDEX[context.current_mode]
        c_context.land_state_allowed = int(
            context.automaton_state in self.config.allowed_land_states
        )
        c_context.safe_descent_authorized = int(context.safe_descent_authorized)
        c_context.fallback_reachable = int(context.fallback_reachable)
        c_context.obstacle_count = len(context.obstacles)
        for index, obstacle in enumerate(context.obstacles):
            for axis, coordinate in enumerate(obstacle.center_m):
                c_context.obstacles[index].center_m[axis] = coordinate
            c_context.obstacles[index].radius_m = obstacle.radius_m
        c_intent = CIntent(
            candidate.vx_mps, candidate.vy_mps, candidate.vz_mps,
            candidate.yaw_rate_rps, MODE_INDEX[candidate.mode_intent],
        )
        result = self.library.prahari_shield_step(
            ctypes.byref(self.c_config), ctypes.byref(self.memory),
            ctypes.byref(c_context), ctypes.byref(c_intent), float(dt_s),
        )
        if result.decision >= len(DECISIONS) or result.executed_action.mode >= len(FlightMode):
            raise RuntimeError("embedded result enum is invalid")
        executed = result.executed_action
        return EmbeddedResult(
            NavigationIntent(
                executed.vx_mps, executed.vy_mps, executed.vz_mps,
                executed.yaw_rate_rps, tuple(FlightMode)[executed.mode],
            ),
            DECISIONS[result.decision],
            int(result.candidate_property_mask),
            int(result.residual_property_mask),
        )
