"""Synchronous product construction for deterministic automata."""

from __future__ import annotations

from typing import Callable, Hashable, TypeVar

from .dfa import DFA
from .machine import SymbolT, ordered


LeftStateT = TypeVar("LeftStateT", bound=Hashable)
RightStateT = TypeVar("RightStateT", bound=Hashable)


def synchronous_product(
    left: DFA[LeftStateT, SymbolT],
    right: DFA[RightStateT, SymbolT],
    *,
    accepting: Callable[[bool, bool], bool],
) -> DFA[tuple[Hashable, Hashable], SymbolT]:
    """Build the reachable synchronous product over the union alphabet."""

    alphabet = left.alphabet | right.alphabet
    left_total = left.completed(alphabet=alphabet)
    right_total = right.completed(alphabet=alphabet)
    initial = (left_total.initial_state, right_total.initial_state)
    states: set[tuple[Hashable, Hashable]] = {initial}
    accepting_states: set[tuple[Hashable, Hashable]] = set()
    transitions: dict[
        tuple[tuple[Hashable, Hashable], SymbolT], tuple[Hashable, Hashable]
    ] = {}
    queue = [initial]
    cursor = 0
    symbols = ordered(alphabet)
    while cursor < len(queue):
        state = queue[cursor]
        cursor += 1
        left_state, right_state = state
        if accepting(
            left_state in left_total.accepting_states,
            right_state in right_total.accepting_states,
        ):
            accepting_states.add(state)
        for symbol in symbols:
            destination = (
                left_total.step(left_state, symbol),
                right_total.step(right_state, symbol),
            )
            transitions[(state, symbol)] = destination
            if destination not in states:
                states.add(destination)
                queue.append(destination)
    return DFA(
        states=states,
        alphabet=alphabet,
        transitions=transitions,
        initial_state=initial,
        accepting_states=accepting_states,
        require_total=True,
    )

