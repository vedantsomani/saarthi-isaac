"""Executable deterministic finite-state machine for the flight mission."""

from __future__ import annotations

from dataclasses import dataclass
from enum import Enum
import time
from typing import Callable, Iterable


class FlightState(str, Enum):
    IDLE = "IDLE"
    ARM = "ARM"
    TAKEOFF = "TAKEOFF"
    HOVER = "HOVER"
    NAVIGATE = "NAVIGATE"
    AVOID_OBSTACLE = "AVOID_OBSTACLE"
    RETURN_HOME = "RETURN_HOME"
    LAND = "LAND"
    COMPLETE = "COMPLETE"
    FAILSAFE = "FAILSAFE"


class Event(str, Enum):
    START = "start"
    SYSTEM_READY = "system_ready"
    TARGET_ALTITUDE_REACHED = "target_altitude_reached"
    STABLE = "stable"
    OBSTACLE_DETECTED = "obstacle_detected"
    PATH_CLEAR = "path_clear"
    MISSION_COMPLETE = "mission_complete"
    HOME_REACHED = "home_reached"
    GROUND_CONTACT = "ground_contact"
    UNSAFE_CONDITION = "unsafe_condition"
    TIMEOUT = "timeout"


@dataclass(frozen=True)
class TransitionRecord:
    timestamp: float
    previous_state: FlightState
    event: Event
    next_state: FlightState
    position: tuple[float, float, float]
    velocity: tuple[float, float, float]


TransitionListener = Callable[[TransitionRecord], None]


class FlightStateMachine:
    """A deterministic, table-driven FSM with explicit invalid-event behavior."""

    TRANSITIONS: dict[tuple[FlightState, Event], FlightState] = {
        (FlightState.IDLE, Event.START): FlightState.ARM,
        (FlightState.ARM, Event.SYSTEM_READY): FlightState.TAKEOFF,
        (FlightState.TAKEOFF, Event.TARGET_ALTITUDE_REACHED): FlightState.HOVER,
        (FlightState.HOVER, Event.STABLE): FlightState.NAVIGATE,
        (FlightState.NAVIGATE, Event.OBSTACLE_DETECTED): FlightState.AVOID_OBSTACLE,
        (FlightState.AVOID_OBSTACLE, Event.PATH_CLEAR): FlightState.NAVIGATE,
        (FlightState.NAVIGATE, Event.MISSION_COMPLETE): FlightState.RETURN_HOME,
        (FlightState.RETURN_HOME, Event.HOME_REACHED): FlightState.LAND,
        (FlightState.LAND, Event.GROUND_CONTACT): FlightState.COMPLETE,
    }

    def __init__(self, listeners: Iterable[TransitionListener] = ()) -> None:
        self.state = FlightState.IDLE
        self._listeners = list(listeners)
        self.history: list[TransitionRecord] = []

    @property
    def terminal(self) -> bool:
        return self.state in {FlightState.COMPLETE, FlightState.FAILSAFE}

    def dispatch(
        self,
        event: Event | str,
        position: tuple[float, float, float] = (0.0, 0.0, 0.0),
        velocity: tuple[float, float, float] = (0.0, 0.0, 0.0),
        timestamp: float | None = None,
    ) -> TransitionRecord | None:
        event = Event(event)
        if self.terminal:
            return None

        if event in {Event.UNSAFE_CONDITION, Event.TIMEOUT}:
            next_state = FlightState.FAILSAFE
        else:
            next_state = self.TRANSITIONS.get((self.state, event))
        if next_state is None:
            return None

        record = TransitionRecord(
            timestamp=time.time() if timestamp is None else float(timestamp),
            previous_state=self.state,
            event=event,
            next_state=next_state,
            position=tuple(float(v) for v in position),
            velocity=tuple(float(v) for v in velocity),
        )
        self.state = next_state
        self.history.append(record)
        for listener in self._listeners:
            listener(record)
        return record

