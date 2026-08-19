"""Deterministic partition-refinement DFA minimization."""

from __future__ import annotations

from typing import Hashable, TypeVar

from .dfa import DFA
from .machine import SymbolT, ordered, stable_key


StateT = TypeVar("StateT", bound=Hashable)


def minimize(machine: DFA[StateT, SymbolT]) -> DFA[frozenset[Hashable], SymbolT]:
    """Return a reachable, total, language-equivalent minimal DFA.

    States in the result are equivalence classes represented as ``frozenset`` values,
    which preserves an auditable mapping back to the source machine.
    """

    total = machine.completed()
    reachable = total.reachable_states()
    accepting = reachable & total.accepting_states
    rejecting = reachable - accepting
    partitions: list[frozenset[Hashable]] = [
        block for block in (frozenset(accepting), frozenset(rejecting)) if block
    ]
    symbols = ordered(total.alphabet)

    changed = True
    while changed:
        changed = False
        block_index = {
            state: index for index, block in enumerate(partitions) for state in block
        }
        refined: list[frozenset[Hashable]] = []
        for block in partitions:
            groups: dict[tuple[int, ...], set[Hashable]] = {}
            for state in block:
                signature = tuple(
                    block_index[total.step(state, symbol)] for symbol in symbols
                )
                groups.setdefault(signature, set()).add(state)
            if len(groups) > 1:
                changed = True
            refined.extend(
                frozenset(group)
                for _, group in sorted(groups.items(), key=lambda item: item[0])
            )
        partitions = refined

    partitions.sort(key=lambda block: tuple(stable_key(value) for value in ordered(block)))
    state_to_block = {
        state: block for block in partitions for state in block
    }
    transitions: dict[
        tuple[frozenset[Hashable], SymbolT], frozenset[Hashable]
    ] = {}
    for block in partitions:
        representative = ordered(block)[0]
        for symbol in symbols:
            transitions[(block, symbol)] = state_to_block[
                total.step(representative, symbol)
            ]
    accepting_blocks = {
        block for block in partitions if block & total.accepting_states
    }
    return DFA(
        states=partitions,
        alphabet=total.alphabet,
        transitions=transitions,
        initial_state=state_to_block[total.initial_state],
        accepting_states=accepting_blocks,
        require_total=True,
    )

