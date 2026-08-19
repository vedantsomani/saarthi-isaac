"""Language-preserving DFA constructions."""

from __future__ import annotations

from typing import Hashable, TypeVar

from .dfa import DFA
from .machine import SymbolT
from .product import synchronous_product


StateT = TypeVar("StateT", bound=Hashable)
OtherStateT = TypeVar("OtherStateT", bound=Hashable)


def complement(machine: DFA[StateT, SymbolT]) -> DFA[Hashable, SymbolT]:
    """Return the language complement, totalizing the DFA first."""

    total = machine.completed()
    return DFA(
        states=total.states,
        alphabet=total.alphabet,
        transitions=total.transitions,
        initial_state=total.initial_state,
        accepting_states=total.states - total.accepting_states,
        require_total=True,
    )


def union(
    left: DFA[StateT, SymbolT], right: DFA[OtherStateT, SymbolT]
) -> DFA[tuple[Hashable, Hashable], SymbolT]:
    return synchronous_product(left, right, accepting=lambda a, b: a or b)


def intersection(
    left: DFA[StateT, SymbolT], right: DFA[OtherStateT, SymbolT]
) -> DFA[tuple[Hashable, Hashable], SymbolT]:
    return synchronous_product(left, right, accepting=lambda a, b: a and b)


def difference(
    left: DFA[StateT, SymbolT], right: DFA[OtherStateT, SymbolT]
) -> DFA[tuple[Hashable, Hashable], SymbolT]:
    return synchronous_product(left, right, accepting=lambda a, b: a and not b)

