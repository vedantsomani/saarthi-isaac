"""Formal mission contract checks, requiring neither Kit nor the C library."""
import json

from saarthi.autonomy.audit import audit_flight_machine, operational_dfa, write_audit
from saarthi.autonomy.fsm import Event, FlightState, FlightStateMachine
from saarthi.automata import DFA, are_equivalent


def test_audit_exhausts_dispatch_and_reaches_all_named_states():
    report = audit_flight_machine()
    assert report["passed"], report["failures"]
    assert report["checked_state_event_pairs"] == 110
    assert report["state_count"] == 10 and report["event_count"] == 11
    assert set(report["shortest_witnesses"]) == {state.value for state in FlightState}
    assert report["language_dead_states"] == ["FAILSAFE"]
    assert report["minimized_language_equivalent"]
    for target, word in report["shortest_witnesses"].items():
        fsm = FlightStateMachine()
        for index, event in enumerate(word):
            fsm.dispatch(event, timestamp=float(index))
        assert fsm.state.value == target


def test_shortest_success_word_preserves_course_event_names():
    word = audit_flight_machine()["shortest_witnesses"]["COMPLETE"]
    assert word == ["start", "system_ready", "target_altitude_reached", "stable",
                    "mission_complete", "home_reached", "ground_contact"]
    model = operational_dfa()
    assert model.accepts(word)
    assert model.accepts(["path_clear", *word, "timeout"])
    assert not model.accepts(["unsafe_condition", *word])


def test_audit_detects_executable_drift(monkeypatch):
    original = FlightStateMachine.dispatch

    def broken_dispatch(self, event, **kwargs):
        if self.state is FlightState.ARM and event is Event.SYSTEM_READY:
            return None
        return original(self, event, **kwargs)

    monkeypatch.setattr(FlightStateMachine, "dispatch", broken_dispatch)
    report = audit_flight_machine()
    assert not report["passed"]
    assert "runtime mismatch: ARM/system_ready" in report["failures"]


def test_audit_detects_unreachable_completion(monkeypatch):
    table = dict(FlightStateMachine.TRANSITIONS)
    table[FlightState.LAND, Event.GROUND_CONTACT] = FlightState.FAILSAFE
    monkeypatch.setattr(FlightStateMachine, "TRANSITIONS", table)
    report = audit_flight_machine()
    assert not report["passed"]
    assert "COMPLETE" in report["unreachable_states"]


def test_artifacts_are_repeatable_and_model_roundtrips(tmp_path):
    first, second = tmp_path / "first", tmp_path / "second"
    write_audit(first)
    write_audit(second)
    assert sorted(p.name for p in first.iterdir()) == [
        "flight_audit.json", "flight_audit.md", "flight_dfa.json", "flight_fsm.dot"]
    for artifact in first.iterdir():
        assert artifact.read_bytes() == (second / artifact.name).read_bytes()
    restored = DFA.from_dict(json.loads((first / "flight_dfa.json").read_text()))
    assert are_equivalent(operational_dfa(), restored)
