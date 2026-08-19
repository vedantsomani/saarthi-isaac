from __future__ import annotations

import itertools

import pytest

from saarthi.automata import MachineValidationError, NFA, are_equivalent


def a_star_b_nfa() -> NFA[int, str]:
    return NFA(
        states={0, 1, 2},
        alphabet={"a", "b"},
        transitions={
            (0, None): {1},
            (1, "a"): {1},
            (1, "b"): {2},
        },
        initial_state=0,
        accepting_states={2},
    )


def test_epsilon_closure_move_and_acceptance() -> None:
    machine = a_star_b_nfa()

    assert machine.epsilon_closure({0}) == frozenset({0, 1})
    assert machine.move({0, 1}, "a") == frozenset({1})
    assert machine.accepts("b")
    assert machine.accepts("aaab")
    assert not machine.accepts("")
    assert not machine.accepts("aaa")


def test_epsilon_cycles_terminate() -> None:
    machine = NFA(
        states={0, 1, 2},
        alphabet={"x"},
        transitions={(0, None): {1}, (1, None): {0, 2}},
        initial_state=0,
        accepting_states={2},
    )

    assert machine.epsilon_closure({0}) == frozenset({0, 1, 2})
    assert machine.accepts("")


def test_epsilon_closure_after_final_symbol_can_accept() -> None:
    machine = NFA(
        states={0, 1, 2},
        alphabet={"a"},
        transitions={(0, "a"): {1}, (1, None): {2}},
        initial_state=0,
        accepting_states={2},
    )

    assert machine.accepts("a")


def test_nfa_trace_records_deterministic_sets() -> None:
    trace = a_star_b_nfa().trace("ab")

    assert trace[0].state == frozenset({0, 1})
    assert trace[0].next_state == frozenset({1})
    assert trace[1].next_state == frozenset({2})


def test_subset_construction_is_total_and_language_equivalent() -> None:
    nfa = a_star_b_nfa()
    dfa = nfa.determinize()

    assert dfa.is_total
    assert dfa.initial_state == frozenset({0, 1})
    for length in range(5):
        for word in itertools.product(("a", "b"), repeat=length):
            assert dfa.accepts(word) == nfa.accepts(word)


def test_nondeterministic_branching_determinizes() -> None:
    nfa = NFA(
        states={0, 1, 2},
        alphabet={"a", "b"},
        transitions={
            (0, "a"): {0, 1},
            (0, "b"): {0},
            (1, "b"): {2},
        },
        initial_state=0,
        accepting_states={2},
    )
    dfa = nfa.determinize()

    assert nfa.accepts("aab")
    assert dfa.accepts("aab")
    assert not nfa.accepts("baa")


def test_nfa_reachability_and_dead_states_include_epsilon_edges() -> None:
    machine = NFA(
        states={0, 1, 2, 3, 4},
        alphabet={"a"},
        transitions={(0, None): {1}, (1, "a"): {2}, (3, "a"): {4}},
        initial_state=0,
        accepting_states={2},
    )

    assert machine.reachable_states() == frozenset({0, 1, 2})
    assert machine.unreachable_states() == frozenset({3, 4})
    assert machine.dead_states() == frozenset({3, 4})


def test_nfa_validation_rejects_unknown_destinations_and_symbols() -> None:
    with pytest.raises(MachineValidationError):
        NFA(
            states={0},
            alphabet={"a"},
            transitions={(0, "a"): {1}},
            initial_state=0,
            accepting_states=set(),
        )
    with pytest.raises(MachineValidationError):
        NFA(
            states={0},
            alphabet={"a"},
            transitions={(0, "b"): {0}},
            initial_state=0,
            accepting_states=set(),
        )
