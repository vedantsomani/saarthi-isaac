"""Kit-free math behind the demo overlays: rotors, trails, belief ring, automaton view."""

from __future__ import annotations

from dataclasses import dataclass
from enum import Enum
import math

from saarthi.autonomy.fsm import Event, FlightState, FlightStateMachine


Vector3 = tuple[float, float, float]


def _finite(value: float, name: str) -> float:
    value = float(value)
    if not math.isfinite(value):
        raise ValueError(f"{name} must be finite")
    return value


def rotor_rate_rps(thrust_n: float, max_thrust_n: float, max_rate_rps: float = 3.0) -> float:
    """Visual rotor speed in rev/s of sim time; rotor lift scales with speed squared.

    The rate is capped far below the real rotor speed so the blades stay legible
    at the overlay update rate (no wagon-wheel aliasing).
    """

    thrust_n = _finite(thrust_n, "thrust_n")
    max_thrust_n = _finite(max_thrust_n, "max_thrust_n")
    max_rate_rps = _finite(max_rate_rps, "max_rate_rps")
    if max_thrust_n <= 0.0 or max_rate_rps <= 0.0:
        raise ValueError("max thrust and max rate must be positive")
    return max_rate_rps * math.sqrt(min(max(thrust_n, 0.0) / max_thrust_n, 1.0))


def advance_phase(phase_rad: float, rate_rps: float, dt_s: float) -> float:
    """Advance a rotor phase, wrapped to [0, 2π) to keep float precision."""

    return (_finite(phase_rad, "phase_rad") + 2.0 * math.pi * _finite(rate_rps, "rate_rps")
            * _finite(dt_s, "dt_s")) % (2.0 * math.pi)


def covariance_ring_radius_m(
    variance_x_m2: float, variance_y_m2: float, *, sigma: float = 2.0,
    minimum_m: float = 0.5, maximum_m: float = 40.0,
) -> float:
    """Horizontal ``sigma``-radius of the belief, clamped so it stays drawable."""

    variance_x_m2 = _finite(variance_x_m2, "variance_x_m2")
    variance_y_m2 = _finite(variance_y_m2, "variance_y_m2")
    if variance_x_m2 < 0.0 or variance_y_m2 < 0.0:
        raise ValueError("variances must be non-negative")
    radius = _finite(sigma, "sigma") * math.sqrt(0.5 * (variance_x_m2 + variance_y_m2))
    return min(max(radius, minimum_m), maximum_m)


class TrailBuffer:
    """Bounded polyline that only grows when the vehicle has moved far enough."""

    def __init__(self, min_spacing_m: float = 0.5, max_points: int = 800) -> None:
        if not math.isfinite(min_spacing_m) or min_spacing_m <= 0.0:
            raise ValueError("min_spacing_m must be positive and finite")
        if max_points < 2:
            raise ValueError("max_points must be at least 2")
        self._spacing = float(min_spacing_m)
        self._max = int(max_points)
        self._points: list[Vector3] = []

    def add(self, point: Vector3) -> bool:
        point = tuple(_finite(v, "point") for v in point)
        if len(point) != 3:
            raise ValueError("point must have three components")
        if self._points and math.dist(self._points[-1], point) < self._spacing:
            return False
        self._points.append(point)
        if len(self._points) > self._max:
            del self._points[0]
        return True

    @property
    def points(self) -> tuple[Vector3, ...]:
        return tuple(self._points)


def fade_colors(
    count: int, rgb: tuple[float, float, float], *, floor: float = 0.12,
) -> list[tuple[float, float, float]]:
    """Per-vertex colors: the oldest vertex is dim, the newest is full intensity."""

    if count < 0:
        raise ValueError("count must be non-negative")
    if not 0.0 <= floor <= 1.0:
        raise ValueError("floor must lie in [0, 1]")
    if count == 1:
        return [rgb]
    return [
        tuple(channel * (floor + (1.0 - floor) * index / (count - 1)) for channel in rgb)
        for index in range(count)
    ]


class NodeStatus(str, Enum):
    CURRENT = "CURRENT"
    VISITED = "VISITED"
    PENDING = "PENDING"
    FAULT = "FAULT"


@dataclass(frozen=True)
class AutomatonRow:
    state: FlightState
    entry: str
    indent: int


def _entry_text(events: list[str]) -> str:
    return " | ".join(events)


def automaton_rows() -> tuple[AutomatonRow, ...]:
    """Dashboard rows derived from ``FlightStateMachine.TRANSITIONS``.

    The mainline follows the transition table from IDLE. A successor that has an
    edge back to its predecessor is a branch (AVOID_OBSTACLE) and is indented under
    that predecessor. FAILSAFE is the absorbing sink reached by the universal
    ``unsafe_condition`` and ``timeout`` events.
    """

    table = FlightStateMachine.TRANSITIONS
    successors: dict[FlightState, list[tuple[Event, FlightState]]] = {}
    for (state, event), target in table.items():
        successors.setdefault(state, []).append((event, target))

    def returns_to(branch: FlightState, origin: FlightState) -> bool:
        return any(target is origin for _event, target in successors.get(branch, ()))

    rows = [AutomatonRow(FlightState.IDLE, "initial", 0)]
    state, seen = FlightState.IDLE, {FlightState.IDLE}
    while True:
        branches = [(e, t) for e, t in successors.get(state, ()) if returns_to(t, state)]
        mainline = [(e, t) for e, t in successors.get(state, ()) if (e, t) not in branches]
        for branch_event, branch in branches:
            back = next(e for e, t in successors[branch] if t is state)
            rows.append(AutomatonRow(branch, f"{branch_event.value} <-> {back.value}", 1))
            seen.add(branch)
        if not mainline or mainline[0][1] in seen:
            break
        event, target = mainline[0]
        rows.append(AutomatonRow(target, event.value, 0))
        seen.add(target)
        state = target
    rows.append(AutomatonRow(
        FlightState.FAILSAFE,
        _entry_text([Event.UNSAFE_CONDITION.value, Event.TIMEOUT.value]) + " (any state)", 0,
    ))
    return tuple(rows)


def node_status(state: FlightState, current: FlightState, visited: frozenset[FlightState]) -> NodeStatus:
    if state is current:
        return NodeStatus.FAULT if state is FlightState.FAILSAFE else NodeStatus.CURRENT
    return NodeStatus.VISITED if state in visited else NodeStatus.PENDING


def transition_text(previous: FlightState, current: FlightState) -> str:
    """The delta(q, a) = q' line for the last observed change of state."""

    if previous is current:
        return "no transition yet"
    for (state, event), target in FlightStateMachine.TRANSITIONS.items():
        if state is previous and target is current:
            return f"delta({previous.value}, {event.value}) = {current.value}"
    if current is FlightState.FAILSAFE:
        return f"delta({previous.value}, unsafe_condition | timeout) = FAILSAFE"
    return f"{previous.value} -> {current.value}"
