from __future__ import annotations

import itertools

import pytest

from saarthi.automata import (
    DFA,
    MachineValidationError,
    UndefinedTransitionError,
)


def ending_01_dfa(*, include_unreachable: bool = False) -> DFA[str, str]:
    states = {"q0", "q1", "q2"}
    if include_unreachable:
        states.add("unreachable")
    transitions = {
        ("q0", "0"): "q1",
        ("q0", "1"): "q0",
        ("q1", "0"): "q1",
        ("q1", "1"): "q2",
        ("q2", "0"): "q1",
        ("q2", "1"): "q0",
    }
    if include_unreachable:
        transitions.update(
            {
                ("unreachable", "0"): "unreachable",
                ("unreachable", "1"): "unreachable",
            }
        )
    return DFA(
        states=states,
        alphabet={"0", "1"},
        transitions=transitions,
        initial_state="q0",
        accepting_states={"q2"},
        require_total=True,
    )


@pytest.mark.parametrize(
    "word, expected",
    [
        ("", False),
        ("01", True),
        ("101", True),
        ("010", False),
        ("011", False),
    ],
)
def test_dfa_acceptance(word: str, expected: bool) -> None:
    assert ending_01_dfa().accepts(word) is expected


def test_dfa_trace_is_deterministic_and_indexed() -> None:
    machine = ending_01_dfa()
    trace = machine.trace("101")

    assert [(step.index, step.state, step.symbol, step.next_state) for step in trace] == [
        (0, "q0", "1", "q0"),
        (1, "q0", "0", "q1"),
        (2, "q1", "1", "q2"),
    ]
    assert machine.run("101") == "q2"


def test_partial_dfa_rejects_undefined_words_and_direct_step_raises() -> None:
    machine = DFA(
        states={"idle", "done"},
        alphabet={"go", "wait"},
        transitions={("idle", "go"): "done"},
        initial_state="idle",
        accepting_states={"done"},
    )

    assert machine.accepts(["go"])
    assert not machine.accepts(["wait"])
    assert not machine.accepts(["go", "go"])
    with pytest.raises(UndefinedTransitionError):
        machine.step("idle", "wait")


def test_reachable_unreachable_and_language_dead_states() -> None:
    machine = ending_01_dfa(include_unreachable=True)

    assert machine.reachable_states() == frozenset({"q0", "q1", "q2"})
    assert machine.unreachable_states() == frozenset({"unreachable"})
    assert machine.dead_states() == frozenset({"unreachable"})


def test_dead_state_detection_includes_non_sink_states_that_cannot_accept() -> None:
    machine = DFA(
        states={"start", "live", "dead1", "dead2", "accept"},
        alphabet={"x"},
        transitions={
            ("start", "x"): "live",
            ("live", "x"): "accept",
            ("accept", "x"): "accept",
            ("dead1", "x"): "dead2",
            ("dead2", "x"): "dead2",
        },
        initial_state="start",
        accepting_states={"accept"},
        require_total=True,
    )

    assert machine.dead_states() == frozenset({"dead1", "dead2"})


def test_completion_adds_one_rejecting_sink_and_preserves_language() -> None:
    partial = DFA(
        states={0, 1},
        alphabet={"a", "b"},
        transitions={(0, "a"): 1},
        initial_state=0,
        accepting_states={1},
    )
    total = partial.completed()

    assert total.is_total
    assert len(total.states) == 3
    assert len(total.dead_states()) == 1
    for length in range(4):
        for word in itertools.product(("a", "b"), repeat=length):
            assert total.accepts(word) == partial.accepts(word)


def test_state_none_remains_a_valid_generic_state() -> None:
    machine = DFA(
        states={None, "accept"},
        alphabet={"go"},
        transitions={(None, "go"): "accept", ("accept", "go"): "accept"},
        initial_state=None,
        accepting_states={"accept"},
        require_total=True,
    )

    assert machine.reachable_states() == frozenset({None, "accept"})
    assert machine.accepts(["go"])


@pytest.mark.parametrize(
    "kwargs",
    [
        {"states": set(), "initial_state": "q"},
        {"states": {"q"}, "initial_state": "missing"},
        {"states": {"q"}, "initial_state": "q", "accepting_states": {"missing"}},
    ],
)
def test_dfa_validation_rejects_invalid_state_sets(kwargs: dict[str, object]) -> None:
    defaults: dict[str, object] = {
        "states": {"q"},
        "alphabet": {"a"},
        "transitions": {},
        "initial_state": "q",
        "accepting_states": set(),
    }
    defaults.update(kwargs)
    with pytest.raises(MachineValidationError):
        DFA(**defaults)  # type: ignore[arg-type]


def test_dfa_validation_rejects_unknown_transition_parts_and_reserved_symbol() -> None:
    with pytest.raises(MachineValidationError):
        DFA(
            states={"q"},
            alphabet={"a"},
            transitions={("missing", "a"): "q"},
            initial_state="q",
            accepting_states=set(),
        )
    with pytest.raises(MachineValidationError):
        DFA(
            states={"q"},
            alphabet={None},
            transitions={},
            initial_state="q",
            accepting_states=set(),
        )
    with pytest.raises(MachineValidationError, match="total DFA is missing"):
        DFA(
            states={"q"},
            alphabet={"a"},
            transitions={},
            initial_state="q",
            accepting_states=set(),
            require_total=True,
        )

