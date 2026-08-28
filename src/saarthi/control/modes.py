"""Shared operator/UI mode and command contract; never writes vehicle pose."""

from __future__ import annotations

from dataclasses import dataclass
from enum import Enum
import math

from saarthi.shield import FlightMode, NavigationIntent


ControlMode = FlightMode


class CommandKind(str, Enum):
    ARM = "ARM"
    DISARM = "DISARM"
    TAKEOFF = "TAKEOFF"
    SET_MODE = "SET_MODE"
    MANUAL_VELOCITY = "MANUAL_VELOCITY"
    EMERGENCY_HOLD = "EMERGENCY_HOLD"
    TRIGGER_GNSS_DENIAL = "TRIGGER_GNSS_DENIAL"
    RESTORE_GNSS = "RESTORE_GNSS"
    INJECT_GUST = "INJECT_GUST"
    RESET = "RESET"


@dataclass(frozen=True, slots=True)
class FlightCommand:
    kind: CommandKind
    source: str
    requested_mode: ControlMode | None = None
    velocity_enu_mps: tuple[float, float, float] = (0.0, 0.0, 0.0)
    yaw_rate_rps: float = 0.0

    def __post_init__(self) -> None:
        if type(self.kind) is not CommandKind or type(self.source) is not str or not self.source.strip():
            raise ValueError("command kind/source is invalid")
        if self.requested_mode is not None and type(self.requested_mode) is not FlightMode:
            raise ValueError("requested_mode must be FlightMode")
        if len(self.velocity_enu_mps) != 3 or any(type(value) not in (int, float) or type(value) is bool or not math.isfinite(value) for value in self.velocity_enu_mps):
            raise ValueError("manual velocity must be a finite ENU triple")
        if type(self.yaw_rate_rps) not in (int, float) or type(self.yaw_rate_rps) is bool or not math.isfinite(self.yaw_rate_rps):
            raise ValueError("yaw rate must be finite numeric")
        if self.kind is CommandKind.SET_MODE and self.requested_mode is None:
            raise ValueError("SET_MODE requires requested_mode")
        if self.kind is not CommandKind.SET_MODE and self.requested_mode is not None:
            raise ValueError("requested_mode is exclusive to SET_MODE")
        if self.kind is not CommandKind.MANUAL_VELOCITY and (self.velocity_enu_mps != (0.0, 0.0, 0.0) or self.yaw_rate_rps != 0.0):
            raise ValueError("only MANUAL_VELOCITY carries motion")


@dataclass(frozen=True, slots=True)
class ModeCommand:
    mode: ControlMode
    source: str = "operator"

    def __post_init__(self) -> None:
        if type(self.mode) is not FlightMode:
            raise ValueError("mode must be FlightMode")
        if type(self.source) is not str or not self.source.strip():
            raise ValueError("source must be non-empty")


@dataclass(frozen=True, slots=True)
class CommandResult:
    accepted: bool
    mode: ControlMode
    armed: bool
    intent: NavigationIntent | None
    event: str
    reason: str


TRANSITIONS: dict[ControlMode, frozenset[ControlMode]] = {
    ControlMode.DISARMED: frozenset({ControlMode.DISARMED, ControlMode.MANUAL, ControlMode.FAILSAFE}),
    ControlMode.MANUAL: frozenset({ControlMode.MANUAL, ControlMode.HOLD, ControlMode.AUTO, ControlMode.RTL, ControlMode.LAND, ControlMode.FAILSAFE}),
    ControlMode.HOLD: frozenset({ControlMode.MANUAL, ControlMode.HOLD, ControlMode.AUTO, ControlMode.RTL, ControlMode.LAND, ControlMode.FAILSAFE}),
    ControlMode.AUTO: frozenset({ControlMode.AUTO, ControlMode.HOLD, ControlMode.RTL, ControlMode.LAND, ControlMode.FAILSAFE}),
    ControlMode.RTL: frozenset({ControlMode.RTL, ControlMode.HOLD, ControlMode.LAND, ControlMode.FAILSAFE}),
    ControlMode.LAND: frozenset({ControlMode.LAND, ControlMode.HOLD, ControlMode.DISARMED, ControlMode.FAILSAFE}),
    ControlMode.FAILSAFE: frozenset({ControlMode.FAILSAFE, ControlMode.HOLD, ControlMode.LAND, ControlMode.DISARMED}),
}


def validate_mode_transition(current: ControlMode, requested: ControlMode) -> bool:
    if type(current) is not FlightMode or type(requested) is not FlightMode:
        raise ValueError("mode transition values must be FlightMode")
    return requested in TRANSITIONS[current]


KEY_COMMANDS: dict[str, FlightCommand] = {
    "1": FlightCommand(CommandKind.SET_MODE, "keyboard", requested_mode=ControlMode.MANUAL),
    "2": FlightCommand(CommandKind.SET_MODE, "keyboard", requested_mode=ControlMode.HOLD),
    "3": FlightCommand(CommandKind.SET_MODE, "keyboard", requested_mode=ControlMode.AUTO),
    "T": FlightCommand(CommandKind.TAKEOFF, "keyboard"),
    "H": FlightCommand(CommandKind.SET_MODE, "keyboard", requested_mode=ControlMode.HOLD),
    "R": FlightCommand(CommandKind.SET_MODE, "keyboard", requested_mode=ControlMode.RTL),
    "L": FlightCommand(CommandKind.SET_MODE, "keyboard", requested_mode=ControlMode.LAND),
    "W": FlightCommand(CommandKind.MANUAL_VELOCITY, "keyboard", velocity_enu_mps=(0.6, 0.0, 0.0)),
    "S": FlightCommand(CommandKind.MANUAL_VELOCITY, "keyboard", velocity_enu_mps=(-0.6, 0.0, 0.0)),
    "A": FlightCommand(CommandKind.MANUAL_VELOCITY, "keyboard", velocity_enu_mps=(0.0, 0.6, 0.0)),
    "D": FlightCommand(CommandKind.MANUAL_VELOCITY, "keyboard", velocity_enu_mps=(0.0, -0.6, 0.0)),
    "Q": FlightCommand(CommandKind.MANUAL_VELOCITY, "keyboard", yaw_rate_rps=0.5),
    "E": FlightCommand(CommandKind.MANUAL_VELOCITY, "keyboard", yaw_rate_rps=-0.5),
    "Z": FlightCommand(CommandKind.MANUAL_VELOCITY, "keyboard", velocity_enu_mps=(0.0, 0.0, -0.35)),
    "X": FlightCommand(CommandKind.MANUAL_VELOCITY, "keyboard", velocity_enu_mps=(0.0, 0.0, 0.35)),
    "SPACE": FlightCommand(CommandKind.EMERGENCY_HOLD, "keyboard"),
}


BUTTON_COMMANDS: dict[str, FlightCommand] = {
    "ARM": FlightCommand(CommandKind.ARM, "ui"),
    "TAKEOFF": FlightCommand(CommandKind.TAKEOFF, "ui"),
    "MANUAL": FlightCommand(CommandKind.SET_MODE, "ui", requested_mode=ControlMode.MANUAL),
    "HOLD": FlightCommand(CommandKind.SET_MODE, "ui", requested_mode=ControlMode.HOLD),
    "AUTO": FlightCommand(CommandKind.SET_MODE, "ui", requested_mode=ControlMode.AUTO),
    "TRIGGER GNSS DENIAL": FlightCommand(CommandKind.TRIGGER_GNSS_DENIAL, "ui"),
    "RESTORE GNSS": FlightCommand(CommandKind.RESTORE_GNSS, "ui"),
    "INJECT GUST": FlightCommand(CommandKind.INJECT_GUST, "ui"),
    "RETURN HOME": FlightCommand(CommandKind.SET_MODE, "ui", requested_mode=ControlMode.RTL),
    "LAND": FlightCommand(CommandKind.SET_MODE, "ui", requested_mode=ControlMode.LAND),
    "RESET": FlightCommand(CommandKind.RESET, "ui"),
}


def keyboard_command(key: str) -> FlightCommand:
    normalized = key.upper() if key != " " else "SPACE"
    if normalized not in KEY_COMMANDS:
        raise ValueError(f"unmapped control key: {key!r}")
    return KEY_COMMANDS[normalized]


def button_command(label: str) -> FlightCommand:
    normalized = label.strip().upper()
    if normalized not in BUTTON_COMMANDS:
        raise ValueError(f"unmapped control button: {label!r}")
    return BUTTON_COMMANDS[normalized]


class FlightCommandAPI:
    """Single stateful command authority shared by keyboard and UI callbacks."""

    def __init__(self) -> None:
        self.mode = ControlMode.DISARMED
        self.armed = False

    def dispatch(self, command: FlightCommand) -> CommandResult:
        if type(command) is not FlightCommand:
            raise ValueError("command must be FlightCommand")
        if command.kind is CommandKind.RESET:
            self.mode, self.armed = ControlMode.DISARMED, False
            return CommandResult(True, self.mode, self.armed, None, "RESET", "RESET_ACCEPTED")
        if command.kind is CommandKind.ARM:
            if self.mode is not ControlMode.DISARMED:
                return CommandResult(False, self.mode, self.armed, None, "ARM_REJECTED", "NOT_DISARMED")
            self.armed, self.mode = True, ControlMode.MANUAL
            return CommandResult(True, self.mode, self.armed, None, "ARM", "ARMED_MANUAL")
        if command.kind is CommandKind.DISARM:
            if self.mode not in {ControlMode.DISARMED, ControlMode.LAND, ControlMode.FAILSAFE}:
                return CommandResult(False, self.mode, self.armed, None, "DISARM_REJECTED", "AIRBORNE_MODE")
            self.armed, self.mode = False, ControlMode.DISARMED
            return CommandResult(True, self.mode, self.armed, None, "DISARM", "DISARMED")
        if command.kind is CommandKind.TAKEOFF:
            if self.mode is ControlMode.DISARMED and not self.armed:
                self.armed, self.mode = True, ControlMode.MANUAL
            elif not self.armed or self.mode is not ControlMode.MANUAL:
                return CommandResult(False, self.mode, self.armed, None, "TAKEOFF_REJECTED", "NOT_DISARMED_OR_MANUAL")
            intent = NavigationIntent(0.0, 0.0, 0.35, 0.0, ControlMode.MANUAL)
            return CommandResult(True, self.mode, self.armed, intent, "TAKEOFF", "MANUAL_CLIMB_SETPOINT")
        if command.kind is CommandKind.EMERGENCY_HOLD:
            if not self.armed or self.mode is ControlMode.DISARMED:
                return CommandResult(False, self.mode, self.armed, None, "HOLD_REJECTED", "NOT_ARMED")
            if not validate_mode_transition(self.mode, ControlMode.HOLD):
                return CommandResult(False, self.mode, self.armed, None, "HOLD_REJECTED", "INVALID_TRANSITION")
            self.mode = ControlMode.HOLD
            return CommandResult(True, self.mode, self.armed, NavigationIntent(0.0, 0.0, 0.0, 0.0, ControlMode.HOLD), "HOLD", "EMERGENCY_HOLD")
        if command.kind is CommandKind.SET_MODE:
            requested = command.requested_mode
            assert requested is not None
            if requested is not ControlMode.DISARMED and not self.armed:
                return CommandResult(False, self.mode, self.armed, None, "MODE_REJECTED", "NOT_ARMED")
            if not validate_mode_transition(self.mode, requested):
                return CommandResult(False, self.mode, self.armed, None, "MODE_REJECTED", "INVALID_TRANSITION")
            self.mode = requested
            if requested is ControlMode.DISARMED:
                self.armed = False
            intent = NavigationIntent(0.0, 0.0, 0.0, 0.0, requested) if requested in {ControlMode.HOLD, ControlMode.RTL, ControlMode.LAND, ControlMode.FAILSAFE} else None
            return CommandResult(True, self.mode, self.armed, intent, "MODE_CHANGED", requested.value)
        if command.kind is CommandKind.MANUAL_VELOCITY:
            if not self.armed or self.mode is not ControlMode.MANUAL:
                return CommandResult(False, self.mode, self.armed, None, "MANUAL_REJECTED", "NOT_ARMED_MANUAL")
            intent = NavigationIntent(*command.velocity_enu_mps, command.yaw_rate_rps, ControlMode.MANUAL)
            return CommandResult(True, self.mode, self.armed, intent, "MANUAL_SETPOINT", "VELOCITY_INTENT")
        # Fault/weather commands deliberately carry no flight motion and are
        # forwarded by the orchestrator through this same authority.
        return CommandResult(True, self.mode, self.armed, None, command.kind.value, "FORWARDED")
