"""Executable finite-state safety monitors."""

from __future__ import annotations

from dataclasses import dataclass
from typing import Generic, Hashable, Iterable, TypeVar

from .dfa import DFA
from .machine import SymbolT, TraceStep


StateT = TypeVar("StateT", bound=Hashable)


@dataclass(frozen=True, slots=True)
class MonitorResult(Generic[StateT, SymbolT]):
    final_state: StateT
    violated: bool
    first_violation_index: int | None
    trace: tuple[TraceStep[StateT, SymbolT], ...]


class DFASafetyMonitor(Generic[StateT, SymbolT]):
    """Stateful wrapper that marks explicit DFA states as safety violations."""

    def __init__(
        self, machine: DFA[StateT, SymbolT], *, violation_states: Iterable[StateT]
    ) -> None:
        self.machine = machine
        self.violation_states = frozenset(violation_states)
        if not self.violation_states <= self.machine.states:
            raise ValueError("violation_states must be a subset of machine states")
        self.reset()

    def reset(self) -> None:
        self.state = self.machine.initial_state
        self.violated = self.state in self.violation_states
        self.first_violation_index: int | None = -1 if self.violated else None
        self._trace: list[TraceStep[StateT, SymbolT]] = []

    def observe(self, symbol: SymbolT) -> TraceStep[StateT, SymbolT]:
        index = len(self._trace)
        next_state = self.machine.step(self.state, symbol)
        step = TraceStep(index, self.state, symbol, next_state)
        self._trace.append(step)
        self.state = next_state
        if not self.violated and self.state in self.violation_states:
            self.violated = True
            self.first_violation_index = index
        return step

    def result(self) -> MonitorResult[StateT, SymbolT]:
        return MonitorResult(
            final_state=self.state,
            violated=self.violated,
            first_violation_index=self.first_violation_index,
            trace=tuple(self._trace),
        )

    def run(self, word: Iterable[SymbolT]) -> MonitorResult[StateT, SymbolT]:
        self.reset()
        for symbol in word:
            self.observe(symbol)
        return self.result()

