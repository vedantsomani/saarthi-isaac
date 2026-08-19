from saarthi.autonomy.fsm import Event, FlightState, FlightStateMachine


def test_valid_transition() -> None:
    fsm = FlightStateMachine()
    record = fsm.dispatch(Event.START, timestamp=0.0)
    assert record is not None
    assert record.previous_state is FlightState.IDLE
    assert fsm.state is FlightState.ARM


def test_invalid_event_does_not_change_state() -> None:
    fsm = FlightStateMachine()
    assert fsm.dispatch(Event.PATH_CLEAR) is None
    assert fsm.state is FlightState.IDLE
    assert not fsm.history


def test_failsafe_from_nonterminal_state() -> None:
    fsm = FlightStateMachine()
    fsm.dispatch(Event.START)
    fsm.dispatch(Event.UNSAFE_CONDITION)
    assert fsm.state is FlightState.FAILSAFE
    assert fsm.terminal


def test_complete_mission_sequence_with_avoidance() -> None:
    fsm = FlightStateMachine()
    events = [
        Event.START,
        Event.SYSTEM_READY,
        Event.TARGET_ALTITUDE_REACHED,
        Event.STABLE,
        Event.OBSTACLE_DETECTED,
        Event.PATH_CLEAR,
        Event.MISSION_COMPLETE,
        Event.HOME_REACHED,
        Event.GROUND_CONTACT,
    ]
    for index, event in enumerate(events):
        assert fsm.dispatch(event, timestamp=float(index)) is not None
    assert fsm.state is FlightState.COMPLETE
    assert len(fsm.history) == len(events)


def test_terminal_state_is_absorbing() -> None:
    fsm = FlightStateMachine()
    fsm.dispatch(Event.UNSAFE_CONDITION)
    assert fsm.dispatch(Event.START) is None
    assert fsm.state is FlightState.FAILSAFE

