"""DFA language equivalence and shortest distinguishing words."""

from __future__ import annotations

from collections import deque
from typing import Hashable, TypeVar

from .dfa import DFA
from .machine import SymbolT, ordered


LeftStateT = TypeVar("LeftStateT", bound=Hashable)
RightStateT = TypeVar("RightStateT", bound=Hashable)


def shortest_distinguishing_string(
    left: DFA[LeftStateT, SymbolT], right: DFA[RightStateT, SymbolT]
) -> tuple[SymbolT, ...] | None:
    """Return a shortest word accepted by exactly one DFA, or ``None``."""

    alphabet = left.alphabet | right.alphabet
    left_total = left.completed(alphabet=alphabet)
    right_total = right.completed(alphabet=alphabet)
    initial = (left_total.initial_state, right_total.initial_state)
    queue: deque[tuple[Hashable, Hashable]] = deque([initial])
    words: dict[tuple[Hashable, Hashable], tuple[SymbolT, ...]] = {initial: ()}
    symbols = ordered(alphabet)
    while queue:
        left_state, right_state = queue.popleft()
        pair = (left_state, right_state)
        word = words[pair]
        if (left_state in left_total.accepting_states) != (
            right_state in right_total.accepting_states
        ):
            return word
        for symbol in symbols:
            destination = (
                left_total.step(left_state, symbol),
                right_total.step(right_state, symbol),
            )
            if destination not in words:
                words[destination] = word + (symbol,)
                queue.append(destination)
    return None


def are_equivalent(
    left: DFA[LeftStateT, SymbolT], right: DFA[RightStateT, SymbolT]
) -> bool:
    return shortest_distinguishing_string(left, right) is None

