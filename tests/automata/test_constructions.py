from __future__ import annotations

import itertools

from saarthi.automata import (
    DFA,
    are_equivalent,
    complement,
    intersection,
    minimize,
    shortest_distinguishing_string,
    synchronous_product,
    union,
)


def exactly_one(symbol: str) -> DFA[int, str]:
    return DFA(
        states={0, 1, 2},
        alphabet={symbol},
        transitions={(0, symbol): 1, (1, symbol): 2, (2, symbol): 2},
        initial_state=0,
        accepting_states={1},
        require_total=True,
    )


def parity_machine() -> DFA[str, str]:
    return DFA(
        states={"even_a", "odd_a", "even_b", "odd_b", "unreachable"},
        alphabet={"x"},
        transitions={
            ("even_a", "x"): "odd_a",
            ("odd_a", "x"): "even_a",
            ("even_b", "x"): "odd_b",
            ("odd_b", "x"): "even_b",
            ("unreachable", "x"): "unreachable",
        },
        initial_state="even_a",
        accepting_states={"even_a", "even_b"},
        require_total=True,
    )


def test_complement_totalizes_partial_dfa_before_flipping_acceptance() -> None:
    only_a = DFA(
        states={0, 1},
        alphabet={"a"},
        transitions={(0, "a"): 1},
        initial_state=0,
        accepting_states={1},
    )
    inverse = complement(only_a)

    assert inverse.accepts("")
    assert not inverse.accepts("a")
    assert inverse.accepts("aa")


def test_union_and_intersection_handle_different_alphabets() -> None:
    one_a = exactly_one("a")
    one_b = exactly_one("b")
    either = union(one_a, one_b)
    both = intersection(one_a, one_b)

    assert either.accepts("a")
    assert either.accepts("b")
    assert not either.accepts("ab")
    assert not both.accepts("a")
    assert not both.accepts("b")
    assert not both.accepts("")


def test_synchronous_product_uses_requested_acceptance_predicate() -> None:
    product = synchronous_product(
        exactly_one("a"), exactly_one("a"), accepting=lambda left, right: left != right
    )

    assert product.is_total
    assert not any(product.accepts(word) for word in ("", "a", "aa", "aaa"))


def test_minimization_removes_unreachable_and_merges_equivalent_states() -> None:
    source = parity_machine()
    minimized = minimize(source)

    assert len(minimized.states) == 2
    assert all("unreachable" not in block for block in minimized.states)
    assert are_equivalent(source, minimized)
    for length in range(8):
        word = "x" * length
        assert source.accepts(word) == minimized.accepts(word)


def test_minimization_handles_empty_and_universal_languages() -> None:
    empty = DFA(
        states={0, 1},
        alphabet={"a"},
        transitions={(0, "a"): 1, (1, "a"): 1},
        initial_state=0,
        accepting_states=set(),
        require_total=True,
    )
    universal = DFA(
        states={0, 1},
        alphabet={"a"},
        transitions={(0, "a"): 1, (1, "a"): 1},
        initial_state=0,
        accepting_states={0, 1},
        require_total=True,
    )

    assert len(minimize(empty).states) == 1
    assert len(minimize(universal).states) == 1


def test_equivalence_and_shortest_distinguishing_word() -> None:
    minimized = minimize(parity_machine())
    assert are_equivalent(parity_machine(), minimized)
    assert shortest_distinguishing_string(parity_machine(), minimized) is None

    exactly_two = DFA(
        states={0, 1, 2, 3},
        alphabet={"x"},
        transitions={(0, "x"): 1, (1, "x"): 2, (2, "x"): 3, (3, "x"): 3},
        initial_state=0,
        accepting_states={2},
        require_total=True,
    )
    exactly_three = DFA(
        states={0, 1, 2, 3, 4},
        alphabet={"x"},
        transitions={
            (0, "x"): 1,
            (1, "x"): 2,
            (2, "x"): 3,
            (3, "x"): 4,
            (4, "x"): 4,
        },
        initial_state=0,
        accepting_states={3},
        require_total=True,
    )

    assert shortest_distinguishing_string(exactly_two, exactly_three) == ("x", "x")


def test_empty_word_is_returned_when_initial_acceptance_differs() -> None:
    accepting = DFA(
        states={0},
        alphabet=set(),
        transitions={},
        initial_state=0,
        accepting_states={0},
        require_total=True,
    )
    rejecting = DFA(
        states={0},
        alphabet=set(),
        transitions={},
        initial_state=0,
        accepting_states=set(),
        require_total=True,
    )

    assert shortest_distinguishing_string(accepting, rejecting) == ()


def test_minimized_language_matches_exhaustive_words() -> None:
    source = parity_machine()
    target = minimize(source)

    for length in range(7):
        for word in itertools.product(("x",), repeat=length):
            assert source.accepts(word) == target.accepts(word)

