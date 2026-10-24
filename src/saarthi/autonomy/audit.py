"""Simulator-free formal audit of the deployed flight state machine.

The operational DFA models ignored known events as self-loops. This describes
runtime execution, whereas a strict mission protocol would reject invalid words.
No physical safety or mission-completion guarantee follows from this audit.
"""

from __future__ import annotations

from collections import deque
import json
from pathlib import Path

from saarthi.automata import DFA, are_equivalent, minimize
from .fsm import Event, FlightState, FlightStateMachine


def operational_dfa() -> DFA[str, str]:
    """Project the dispatch contract without executing or changing the mission."""
    transitions = {}
    for state in FlightState:
        for event in Event:
            if state in {FlightState.COMPLETE, FlightState.FAILSAFE}:
                target = state
            elif event in {Event.UNSAFE_CONDITION, Event.TIMEOUT}:
                target = FlightState.FAILSAFE
            else:
                target = FlightStateMachine.TRANSITIONS.get((state, event), state)
            transitions[state.value, event.value] = target.value
    return DFA(
        states=[state.value for state in FlightState],
        alphabet=[event.value for event in Event],
        transitions=transitions,
        initial_state=FlightState.IDLE.value,
        accepting_states=[FlightState.COMPLETE.value],
        require_total=True,
    )


def shortest_witnesses(machine: DFA[str, str]) -> dict[str, tuple[str, ...]]:
    """Find a reproducible shortest event sequence to every reachable state."""
    words = {machine.initial_state: ()}
    queue = deque([machine.initial_state])
    while queue:
        state = queue.popleft()
        for event in sorted(machine.alphabet):
            target = machine.step(state, event)
            if target not in words:
                words[target] = words[state] + (event,)
                queue.append(target)
    return words


def audit_flight_machine() -> dict:
    """Exhaust all state/event pairs and check structural flight invariants."""
    model = operational_dfa()
    failures = []
    checked = 0
    # Compare the formal projection with dispatch, including history semantics.
    for state in FlightState:
        for event in Event:
            fsm = FlightStateMachine()
            fsm.state = state
            record = fsm.dispatch(event, timestamp=0.0)
            expected = model.step(state.value, event.value)
            should_record = expected != state.value
            checked += 1
            if (fsm.state.value != expected or (record is not None) != should_record
                    or len(fsm.history) != int(should_record)):
                failures.append(f"runtime mismatch: {state.value}/{event.value}")
    witnesses = shortest_witnesses(model)
    unreachable = sorted(model.states - witnesses.keys())
    if unreachable:
        failures.append(f"unreachable states: {unreachable}")
    for terminal in (FlightState.COMPLETE.value, FlightState.FAILSAFE.value):
        if any(model.step(terminal, event) != terminal for event in model.alphabet):
            failures.append(f"terminal state is not absorbing: {terminal}")
    for state in model.states - {"COMPLETE", "FAILSAFE"}:
        for event in (Event.UNSAFE_CONDITION.value, Event.TIMEOUT.value):
            if model.step(state, event) != "FAILSAFE":
                failures.append(f"missing failsafe transition: {state}/{event}")
    minimal = minimize(model)
    equivalent = are_equivalent(model, minimal)
    if not equivalent:
        failures.append("minimized language differs from operational DFA")
    return {
        "schema_version": 1,
        "passed": not failures,
        "semantics": "known ignored events self-loop; terminal states absorb events",
        "state_count": len(model.states),
        "event_count": len(model.alphabet),
        "checked_state_event_pairs": checked,
        "shortest_witnesses": {state: list(witnesses[state]) for state in sorted(witnesses)},
        "unreachable_states": unreachable,
        "language_dead_states": sorted(model.dead_states()),
        "minimized_state_count": len(minimal.states),
        "minimized_language_equivalent": equivalent,
        "failures": failures,
        "boundary": "Discrete FSM only; no simulator, dynamics, or physical safety claim.",
    }


def write_audit(output_dir: Path) -> dict:
    """Write deterministic JSON, a professor-readable report, and Graphviz DOT."""
    output_dir = Path(output_dir)
    output_dir.mkdir(parents=True, exist_ok=True)
    report = audit_flight_machine()
    machine = operational_dfa()
    for name, value in (("flight_audit.json", report), ("flight_dfa.json", machine.to_dict())):
        (output_dir / name).write_text(json.dumps(value, indent=2, sort_keys=True) + "\n", encoding="utf-8")
    lines = ["# Flight Automata audit", "", f"Result: {'PASS' if report['passed'] else 'FAIL'}", "",
             f"Checked {report['checked_state_event_pairs']} state/event pairs against executable dispatch.",
             "", report["semantics"] + ".", "", "## Shortest reachability witnesses", "",
             "| State | Events from IDLE |", "|---|---|"]
    for state, word in report["shortest_witnesses"].items():
        lines.append(f"| {state} | {' → '.join(word) if word else '(empty word)'} |")
    lines += ["", f"Language-dead states: {', '.join(report['language_dead_states'])}.",
              f"Minimal operational DFA: {report['minimized_state_count']} states; "
              f"language equivalent: {report['minimized_language_equivalent']}.", "",
              "Minimization is an analysis artifact; deployed state/event names are preserved.",
              "", "## Evidence boundary", "", report["boundary"], ""]
    if report["failures"]:
        lines += ["## Failures", "", *[f"- {failure}" for failure in report["failures"]], ""]
    (output_dir / "flight_audit.md").write_text("\n".join(lines), encoding="utf-8")
    # Omit ignored-event loops for legibility, but include all named mission edges.
    dot = ['digraph FlightFSM {', '  rankdir=LR;', '  entry [shape=point];', '  entry -> IDLE;']
    for state in FlightState:
        shape = "doublecircle" if state is FlightState.COMPLETE else "box" if state is FlightState.FAILSAFE else "ellipse"
        dot.append(f'  {state.value} [shape={shape}];')
    for (source, event), target in sorted(machine.transitions.items()):
        if source != target:
            dot.append(f'  {source} -> {target} [label="{event}"];')
    dot += ['  label="Ignored known events self-loop; terminal states absorb all events.";', '}']
    (output_dir / "flight_fsm.dot").write_text("\n".join(dot) + "\n", encoding="utf-8")
    return report
