from __future__ import annotations

import itertools
import random

from saarthi.automata import (
    DFA,
    NFA,
    are_equivalent,
    complement,
    intersection,
    minimize,
    union,
)


ALPHABET = ("a", "b")
WORDS = [
    word
    for length in range(5)
    for word in itertools.product(ALPHABET, repeat=length)
]


def random_dfa(rng: random.Random, state_count: int) -> DFA[int, str]:
    states = set(range(state_count))
    transitions = {
        (state, symbol): rng.randrange(state_count)
        for state in states
        for symbol in ALPHABET
    }
    accepting = {state for state in states if rng.choice((False, True))}
    return DFA(
        states=states,
        alphabet=ALPHABET,
        transitions=transitions,
        initial_state=rng.randrange(state_count),
        accepting_states=accepting,
        require_total=True,
    )


def test_seeded_dfa_constructions_preserve_boolean_language_semantics() -> None:
    rng = random.Random(20260820)
    for _ in range(40):
        left = random_dfa(rng, rng.randint(1, 6))
        right = random_dfa(rng, rng.randint(1, 6))
        minimized = minimize(left)
        inverse = complement(left)
        either = union(left, right)
        both = intersection(left, right)

        assert are_equivalent(left, minimized)
        for word in WORDS:
            left_accepts = left.accepts(word)
            right_accepts = right.accepts(word)
            assert minimized.accepts(word) == left_accepts
            assert inverse.accepts(word) != left_accepts
            assert either.accepts(word) == (left_accepts or right_accepts)
            assert both.accepts(word) == (left_accepts and right_accepts)


def random_nfa(rng: random.Random, state_count: int) -> NFA[int, str]:
    states = set(range(state_count))
    transitions: dict[tuple[int, str | None], set[int]] = {}
    for state in states:
        for symbol in (None, *ALPHABET):
            destinations = {
                destination for destination in states if rng.random() < 0.28
            }
            if destinations:
                transitions[(state, symbol)] = destinations
    accepting = {state for state in states if rng.choice((False, True))}
    return NFA(
        states=states,
        alphabet=ALPHABET,
        transitions=transitions,
        initial_state=rng.randrange(state_count),
        accepting_states=accepting,
    )


def test_seeded_subset_construction_matches_epsilon_nfa_language() -> None:
    rng = random.Random(7531901)
    for _ in range(50):
        nfa = random_nfa(rng, rng.randint(1, 5))
        dfa = nfa.determinize()

        assert dfa.is_total
        for word in WORDS:
            assert dfa.accepts(word) == nfa.accepts(word)
