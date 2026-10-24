"""Plain-ASCII terminal views of the flight DFA for live demos.

ASCII only: the Isaac console on Windows may not be UTF-8, so formal symbols
are spelled out (Sigma, delta, q0) instead of printed as Greek letters.
"""

from __future__ import annotations

from typing import Sequence

from .audit import audit_flight_machine
from .fsm import Event, FlightState, FlightStateMachine, TransitionRecord

ACCEPTING_STATES = frozenset({FlightState.COMPLETE})
FAILSAFE_EVENTS = (Event.UNSAFE_CONDITION, Event.TIMEOUT)


def _set(values: Sequence[str]) -> str:
    return "{" + ", ".join(values) + "}"


def format_definition() -> str:
    """Return the formal 5-tuple and transition table as printable lines."""
    states = [state.value for state in FlightState]
    events = [event.value for event in Event]
    rows = [
        (f"delta({state.value}, {event.value})", target.value)
        for (state, event), target in FlightStateMachine.TRANSITIONS.items()
    ]
    width = max(len(left) for left, _ in rows)
    lines = [
        "[DFA] ===== Flight mission automaton M = (Q, Sigma, delta, q0, F) =====",
        f"[DFA] Q     = {_set(states)}  ({len(states)} states)",
        f"[DFA] Sigma = {_set(events)}  ({len(events)} events)",
        f"[DFA] q0    = {FlightState.IDLE.value}",
        f"[DFA] F     = {_set([s.value for s in FlightState if s in ACCEPTING_STATES])}"
        f"  ({FlightState.FAILSAFE.value} is absorbing and rejecting)",
        "[DFA] delta (transition function):",
    ]
    lines += [f"[DFA]   {left.ljust(width)} = {target}" for left, target in rows]
    lines += [
        f"[DFA]   delta(q, {FAILSAFE_EVENTS[0].value}) = delta(q, {FAILSAFE_EVENTS[1].value})"
        f" = {FlightState.FAILSAFE.value} for every nonterminal q",
        "[DFA]   any other (q, a): no transition, state unchanged",
    ]
    return "\n".join(lines)


def format_audit(report: dict) -> str:
    """Summarize ``audit_flight_machine`` output on one line."""
    verdict = "PASS" if report["passed"] else "FAIL"
    unreachable = ", ".join(report["unreachable_states"]) or "none"
    dead = ", ".join(report["language_dead_states"]) or "none"
    line = (
        f"[DFA] Audit {verdict}: {report['checked_state_event_pairs']} (state, event) pairs checked;"
        f" unreachable states: {unreachable}; dead states: {dead};"
        f" minimal DFA: {report['minimized_state_count']} states,"
        f" language-equivalent: {report['minimized_language_equivalent']}"
    )
    if report["failures"]:
        line += "\n" + "\n".join(f"[DFA]   failure: {failure}" for failure in report["failures"])
    return line


def format_startup() -> str:
    """Definition plus a fresh structural audit, printed before the mission."""
    return format_definition() + "\n" + format_audit(audit_flight_machine())


def format_transition(record: TransitionRecord, step: int) -> str:
    """One live transition, e.g. ``[FSM] #3  t=  12.40s  delta(TAKEOFF, ...) = HOVER``."""
    return (
        f"[FSM] #{step:<2} t={record.timestamp:7.2f}s  "
        f"delta({record.previous_state.value}, {record.event.value}) = {record.next_state.value}"
    )


def format_run(history: Sequence[TransitionRecord], final_state: FlightState) -> str:
    """The input word consumed, the state path, and the accept/reject verdict."""
    word = " ".join(record.event.value for record in history) or "(empty word)"
    path = [FlightState.IDLE.value] + [record.next_state.value for record in history]
    accepted = final_state in ACCEPTING_STATES
    verdict = "in F  => word ACCEPTED" if accepted else "not in F  => word REJECTED"
    return "\n".join([
        "[DFA] ===== Run result =====",
        f"[DFA] Input word w = {word}  (|w| = {len(history)})",
        f"[DFA] State path   = {' -> '.join(path)}",
        f"[DFA] Final state  = {final_state.value}  {verdict}",
    ])
