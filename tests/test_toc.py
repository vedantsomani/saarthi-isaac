import pytest

from saarthi.autonomy.fsm import Event, FlightStateMachine
from saarthi.autonomy.patrol import EnvelopeDecision, ManualEnvelope, held_velocity, normalize_key
from saarthi.autonomy.toc import (
    COMMAND_ALPHABET,
    MISSION_REGEX,
    AutomataSession,
    LiveNFA,
    ThompsonNFA,
    command_mealy,
    command_symbol,
    kleene_report,
    pumping_witness,
    star_regex,
    strict_mission_dfa,
    tokenize,
)
from saarthi.control import FlightCommandAPI, button_command, keyboard_command
from saarthi.sensors.obstacle_detector import Obstacle
from saarthi.shield import FlightMode

PREFIX = ("start", "system_ready", "target_altitude_reached", "stable")
SUFFIX = ("mission_complete", "home_reached", "ground_contact")
ONE_AVOIDANCE = PREFIX + ("obstacle_detected", "path_clear") + SUFFIX


def test_tokenizer_separates_operators_from_symbols():
    assert tokenize("(a b)*c|d") == ("(", "a", "b", ")", "*", "c", "|", "d")


def test_regex_language_equals_deployed_fsm_language():
    report = kleene_report()
    assert report.equivalent_to_fsm
    assert report.distinguishing_word is None
    assert report.shortest_accepted == PREFIX + SUFFIX
    # IDLE..COMPLETE plus one merged rejecting class (FAILSAFE + dead).
    assert report.minimal_dfa_states == 10
    assert report.subset_dfa_states >= report.minimal_dfa_states


def test_a_wrong_regex_is_caught_with_a_distinguishing_word():
    report = kleene_report(MISSION_REGEX.replace(")*", ")+"))
    assert not report.equivalent_to_fsm
    assert report.distinguishing_word == PREFIX + SUFFIX


@pytest.mark.parametrize("bad", ["start (", "start )", "start nonsense", "* start"])
def test_malformed_regex_is_rejected(bad):
    with pytest.raises(ValueError):
        ThompsonNFA(bad)


def test_live_nfa_tracks_prefix_membership_and_expectations():
    live = LiveNFA(ThompsonNFA(MISSION_REGEX))
    for symbol in PREFIX:
        live.read(symbol)
    assert live.alive and not live.accepting
    assert live.expected() == ("mission_complete", "obstacle_detected")
    assert "[stable]" in live.marked_regex()
    for symbol in ("obstacle_detected", "path_clear") + SUFFIX:
        live.read(symbol)
    assert live.accepting
    assert live.marked_regex().endswith("[ground_contact]")
    live.read("start")
    assert not live.alive


def test_failsafe_word_leaves_prefix_language():
    live = LiveNFA(ThompsonNFA(MISSION_REGEX))
    live.read("start")
    live.read("unsafe_condition")
    assert not live.alive
    assert not strict_mission_dfa().accepts(("start", "unsafe_condition"))


def test_pumping_witness_uses_the_avoidance_loop():
    witness = pumping_witness(PREFIX + ("obstacle_detected", "path_clear") * 2 + SUFFIX)
    assert witness is not None
    assert witness.y == ("obstacle_detected", "path_clear")
    assert witness.repeated_state == "NAVIGATE"
    assert witness.all_pumped_accepted
    assert witness.pumping_length == 10
    assert pumping_witness(PREFIX + SUFFIX) is None  # no loop taken
    assert pumping_witness(("start",)) is None  # not accepted


def test_star_language_accepts_consecutive_laps():
    live = LiveNFA(ThompsonNFA(star_regex(MISSION_REGEX)))
    assert live.accepting  # epsilon is in L*
    for symbol in ONE_AVOIDANCE + PREFIX + SUFFIX:
        live.read(symbol)
    assert live.accepting


def test_mealy_machine_matches_command_api_exhaustively():
    mealy = command_mealy()
    assert set(mealy.alphabet) == set(COMMAND_ALPHABET)
    assert mealy.step("AUTO", "SET_MODE(MANUAL)") == ("AUTO", "MODE_REJECTED")
    assert mealy.step("HOLD", "SET_MODE(MANUAL)") == ("MANUAL", "MODE_CHANGED")
    assert mealy.step("DISARMED", "ARM") == ("MANUAL", "ARM")
    api = FlightCommandAPI()
    state = mealy.initial_state
    for label in ("ARM", "TAKEOFF", "AUTO", "MANUAL", "HOLD", "MANUAL", "AUTO", "RETURN HOME", "LAND"):
        command = button_command(label)
        result = api.dispatch(command)
        state, output = mealy.step(state, command_symbol(command))
        assert (state, output) == (api.mode.value, result.event)


def test_session_records_laps_mealy_conformance_and_panel_text():
    session = AutomataSession()
    fsm = FlightStateMachine()
    for event in ONE_AVOIDANCE:
        record = fsm.dispatch(Event(event), timestamp=0.0)
        session.observe_event(record.previous_state.value, record.event.value, record.next_state.value)
    lap = session.finish_lap()
    assert lap.accepted and lap.pumping is not None
    session.start_lap()
    api = FlightCommandAPI()
    for command in (button_command("ARM"), button_command("MANUAL"), button_command("AUTO"), button_command("MANUAL")):
        result = api.dispatch(command)
        session.observe_command(1.0, command, result.event, api.mode)
    assert session.mealy_nonconforming == 0
    assert session.mealy_rejections == 1
    lines = session.panel_lines()
    assert "PROVED" in lines["EQUIVALENCE"]
    assert "laps accepted 1/2" in lines["STAR"]
    assert lines["MEALY_LAST"] == "lambda(AUTO, SET_MODE(MANUAL)) = MODE_REJECTED"
    for text in lines.values():
        text.encode("ascii")
    report = session.to_report()
    assert report["laps"][0]["accepted"] is True


def test_key_normalization_and_shared_keyboard_table():
    assert normalize_key("KEY_1") == "1"
    assert normalize_key("NUMPAD_3") == "3"
    assert normalize_key("SPACE") == "SPACE"
    assert keyboard_command(normalize_key("KEY_2")).requested_mode is FlightMode.HOLD


def test_held_velocity_is_saturated():
    vx, vy, vz = held_velocity({"W", "A", "X", "Q"})
    assert abs((vx * vx + vy * vy) ** 0.5 - 0.6) < 1e-9
    assert vz == pytest.approx(0.35)
    assert held_velocity(()) == (0.0, 0.0, 0.0)


def test_manual_envelope_clamps_geofence_and_obstacles():
    envelope = ManualEnvelope((-1.0, -1.0, 0.5), (4.0, 4.0, 3.0), (Obstacle("p", (1.5, 0.0, 1.5), 0.38, 3.0),))
    point, decision = envelope.constrain((10.0, 0.0, 2.0))
    assert point == (4.0, 0.0, 2.0) and decision is EnvelopeDecision.CLAMP_GEOFENCE
    point, decision = envelope.constrain((1.5, 0.1, 2.0))
    assert decision is EnvelopeDecision.CLAMP_OBSTACLE
    assert ((point[0] - 1.5) ** 2 + point[1] ** 2) ** 0.5 == pytest.approx(0.68)
    point, decision = envelope.advance((0.0, 0.0, 2.0), (0.6, 0.0, 0.0), 0.5)
    assert point == pytest.approx((0.3, 0.0, 2.0)) and decision is EnvelopeDecision.PASS
    with pytest.raises(ValueError):
        ManualEnvelope((0.0, 0.0, 0.0), (0.0, 1.0, 1.0), ())
