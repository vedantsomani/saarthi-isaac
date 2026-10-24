from saarthi.autonomy.fsm import Event, FlightState, FlightStateMachine
from saarthi.autonomy.terminal import format_definition, format_run, format_startup, format_transition

ACCEPTED_WORD = (
    Event.START, Event.SYSTEM_READY, Event.TARGET_ALTITUDE_REACHED, Event.STABLE,
    Event.OBSTACLE_DETECTED, Event.PATH_CLEAR, Event.MISSION_COMPLETE,
    Event.HOME_REACHED, Event.GROUND_CONTACT,
)


def test_definition_lists_every_state_event_and_transition():
    text = format_definition()
    for state in FlightState:
        assert state.value in text
    for event in Event:
        assert event.value in text
    for (state, event), target in FlightStateMachine.TRANSITIONS.items():
        assert f"delta({state.value}, {event.value})" in text
        assert any(line.endswith(f"= {target.value}") for line in text.splitlines()
                   if f"delta({state.value}, {event.value})" in line)
    assert "q0    = IDLE" in text
    assert "F     = {COMPLETE}" in text


def test_startup_output_is_ascii_and_reports_passing_audit():
    text = format_startup()
    text.encode("ascii")
    assert "[DFA] Audit PASS: 110 (state, event) pairs checked" in text
    assert "failure:" not in text


def test_accepted_run_prints_word_path_and_verdict():
    fsm = FlightStateMachine()
    lines = []
    for event in ACCEPTED_WORD:
        record = fsm.dispatch(event, timestamp=1.5)
        lines.append(format_transition(record, len(fsm.history)))
    assert lines[2] == "[FSM] #3  t=   1.50s  delta(TAKEOFF, target_altitude_reached) = HOVER"
    text = format_run(fsm.history, fsm.state)
    text.encode("ascii")
    assert "Input word w = " + " ".join(e.value for e in ACCEPTED_WORD) + "  (|w| = 9)" in text
    assert "State path   = IDLE -> ARM -> TAKEOFF -> HOVER -> NAVIGATE -> AVOID_OBSTACLE" in text
    assert "Final state  = COMPLETE  in F  => word ACCEPTED" in text


def test_failsafe_and_empty_runs_are_rejected():
    fsm = FlightStateMachine()
    fsm.dispatch(Event.START, timestamp=0.0)
    fsm.dispatch(Event.TIMEOUT, timestamp=1.0)
    assert "FAILSAFE  not in F  => word REJECTED" in format_run(fsm.history, fsm.state)
    empty = format_run([], FlightState.IDLE)
    assert "(empty word)  (|w| = 0)" in empty
    assert "word REJECTED" in empty
