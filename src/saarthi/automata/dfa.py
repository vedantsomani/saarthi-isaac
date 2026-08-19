"""Deterministic finite automata with explicit partial-machine semantics."""

from __future__ import annotations

from collections import deque
from types import MappingProxyType
from typing import Any, Generic, Hashable, Iterable, Mapping, TypeVar

from .machine import (
    Decoder,
    Encoder,
    GeneratedDeadState,
    MachineValidationError,
    SymbolT,
    TraceStep,
    UndefinedTransitionError,
    ensure_alphabet,
    ensure_distinct,
    freeze_hashables,
    ensure_hashable,
    ensure_nonempty_states,
    decode_json_value,
    encode_json_value,
    ordered,
    require_exact_fields,
    stable_key,
)


StateT = TypeVar("StateT", bound=Hashable)


class DFA(Generic[StateT, SymbolT]):
    """A validated deterministic finite automaton.

    Partial transition functions are permitted by default because the executable
    mission automaton intentionally leaves invalid state/event pairs undefined.
    Undefined transitions reject a word in :meth:`accepts` and raise during direct
    execution. Language constructions totalize the machine first.
    """

    SCHEMA_VERSION = 1

    def __init__(
        self,
        *,
        states: Iterable[StateT],
        alphabet: Iterable[SymbolT],
        transitions: Mapping[tuple[StateT, SymbolT], StateT],
        initial_state: StateT,
        accepting_states: Iterable[StateT],
        require_total: bool = False,
    ) -> None:
        self.states = freeze_hashables(states, "state")
        self.alphabet = freeze_hashables(alphabet, "alphabet symbol")
        self.initial_state = initial_state
        self.accepting_states = freeze_hashables(accepting_states, "accepting state")
        self.transitions = MappingProxyType(dict(transitions))
        if type(require_total) is not bool:
            raise MachineValidationError("require_total must be boolean")
        self.require_total = require_total
        self.validate()

    def validate(self) -> None:
        ensure_nonempty_states(self.states, self.initial_state)
        ensure_alphabet(self.alphabet)
        if not self.accepting_states <= self.states:
            raise MachineValidationError("accepting_states must be a subset of states")
        for state in self.states:
            ensure_hashable(state, "state")
        for (state, symbol), destination in self.transitions.items():
            if state not in self.states:
                raise MachineValidationError(f"transition source is unknown: {state!r}")
            if symbol not in self.alphabet:
                raise MachineValidationError(f"transition symbol is unknown: {symbol!r}")
            if destination not in self.states:
                raise MachineValidationError(
                    f"transition destination is unknown: {destination!r}"
                )
        if self.require_total and self.missing_transitions:
            raise MachineValidationError(
                f"total DFA is missing {len(self.missing_transitions)} transitions"
            )

    @property
    def missing_transitions(self) -> frozenset[tuple[StateT, SymbolT]]:
        return frozenset(
            (state, symbol)
            for state in self.states
            for symbol in self.alphabet
            if (state, symbol) not in self.transitions
        )

    @property
    def is_total(self) -> bool:
        return not self.missing_transitions

    def step(self, state: StateT, symbol: SymbolT) -> StateT:
        if state not in self.states:
            raise MachineValidationError(f"unknown state: {state!r}")
        if symbol not in self.alphabet:
            raise MachineValidationError(f"unknown symbol: {symbol!r}")
        try:
            return self.transitions[(state, symbol)]
        except KeyError as error:
            raise UndefinedTransitionError(
                f"undefined DFA transition for ({state!r}, {symbol!r})"
            ) from error

    def run(self, word: Iterable[SymbolT]) -> StateT:
        state = self.initial_state
        for symbol in word:
            state = self.step(state, symbol)
        return state

    def trace(self, word: Iterable[SymbolT]) -> tuple[TraceStep[StateT, SymbolT], ...]:
        state = self.initial_state
        trace: list[TraceStep[StateT, SymbolT]] = []
        for index, symbol in enumerate(word):
            next_state = self.step(state, symbol)
            trace.append(TraceStep(index, state, symbol, next_state))
            state = next_state
        return tuple(trace)

    def accepts(self, word: Iterable[SymbolT]) -> bool:
        try:
            return self.run(word) in self.accepting_states
        except UndefinedTransitionError:
            return False

    def reachable_states(self) -> frozenset[StateT]:
        reached: set[StateT] = {self.initial_state}
        queue: deque[StateT] = deque([self.initial_state])
        symbols = ordered(self.alphabet)
        while queue:
            state = queue.popleft()
            for symbol in symbols:
                key = (state, symbol)
                if key not in self.transitions:
                    continue
                destination = self.transitions[key]
                if destination not in reached:
                    reached.add(destination)
                    queue.append(destination)
        return frozenset(reached)

    def unreachable_states(self) -> frozenset[StateT]:
        return self.states - self.reachable_states()

    def dead_states(self) -> frozenset[StateT]:
        """Return states from which no accepting state is reachable."""

        reverse: dict[StateT, set[StateT]] = {state: set() for state in self.states}
        for (source, _), destination in self.transitions.items():
            reverse[destination].add(source)
        live: set[StateT] = set(self.accepting_states)
        queue: deque[StateT] = deque(ordered(self.accepting_states))
        while queue:
            state = queue.popleft()
            for predecessor in ordered(reverse[state]):
                if predecessor not in live:
                    live.add(predecessor)
                    queue.append(predecessor)
        return self.states - live

    def completed(
        self,
        *,
        alphabet: Iterable[SymbolT] | None = None,
        dead_state: Hashable | None = None,
    ) -> "DFA[Hashable, SymbolT]":
        """Return an equivalent total DFA, adding one rejecting sink if needed."""

        target_alphabet = frozenset(self.alphabet if alphabet is None else alphabet)
        ensure_alphabet(target_alphabet)
        if not self.alphabet <= target_alphabet:
            raise MachineValidationError("completion alphabet cannot remove symbols")
        missing = {
            (state, symbol)
            for state in self.states
            for symbol in target_alphabet
            if (state, symbol) not in self.transitions
        }
        transitions: dict[tuple[Hashable, SymbolT], Hashable] = dict(self.transitions)
        states: set[Hashable] = set(self.states)
        if missing:
            if dead_state is None:
                index = 0
                candidate: Hashable = GeneratedDeadState(index)
                while candidate in states:
                    index += 1
                    candidate = GeneratedDeadState(index)
                dead_state = candidate
            ensure_hashable(dead_state, "dead_state")
            if dead_state in states:
                raise MachineValidationError("generated dead_state collides with a state")
            states.add(dead_state)
            for key in missing:
                transitions[key] = dead_state
            for symbol in target_alphabet:
                transitions[(dead_state, symbol)] = dead_state
        return DFA(
            states=states,
            alphabet=target_alphabet,
            transitions=transitions,
            initial_state=self.initial_state,
            accepting_states=self.accepting_states,
            require_total=True,
        )

    def to_dict(
        self,
        *,
        encode_state: Encoder = encode_json_value,
        encode_symbol: Encoder = encode_json_value,
    ) -> dict[str, Any]:
        encoded_states = [(state, encode_state(state)) for state in self.states]
        encoded_symbols = [(symbol, encode_symbol(symbol)) for symbol in self.alphabet]
        ensure_distinct((value for _, value in encoded_states), "encoded states")
        ensure_distinct((value for _, value in encoded_symbols), "encoded alphabet")
        state_values = [value for _, value in sorted(encoded_states, key=lambda item: stable_key(item[1]))]
        symbol_values = [value for _, value in sorted(encoded_symbols, key=lambda item: stable_key(item[1]))]
        transition_values = [
            {
                "state": encode_state(state),
                "symbol": encode_symbol(symbol),
                "next_state": encode_state(destination),
            }
            for (state, symbol), destination in sorted(
                self.transitions.items(),
                key=lambda item: (stable_key(encode_state(item[0][0])), stable_key(encode_symbol(item[0][1]))),
            )
        ]
        return {
            "schema_version": self.SCHEMA_VERSION,
            "machine_type": "dfa",
            "states": state_values,
            "alphabet": symbol_values,
            "transitions": transition_values,
            "initial_state": encode_state(self.initial_state),
            "accepting_states": sorted(
                (encode_state(state) for state in self.accepting_states), key=stable_key
            ),
            "require_total": self.require_total,
        }

    @classmethod
    def from_dict(
        cls,
        data: Any,
        *,
        decode_state: Decoder = decode_json_value,
        decode_symbol: Decoder = decode_json_value,
    ) -> "DFA[Any, Any]":
        obj = require_exact_fields(
            data,
            {
                "schema_version",
                "machine_type",
                "states",
                "alphabet",
                "transitions",
                "initial_state",
                "accepting_states",
                "require_total",
            },
            "DFA",
        )
        if obj["schema_version"] != cls.SCHEMA_VERSION or obj["machine_type"] != "dfa":
            raise MachineValidationError("unsupported DFA schema or machine_type")
        if type(obj["states"]) is not list or type(obj["alphabet"]) is not list:
            raise MachineValidationError("DFA states and alphabet must be arrays")
        if type(obj["transitions"]) is not list or type(obj["accepting_states"]) is not list:
            raise MachineValidationError("DFA transitions and accepting_states must be arrays")
        if type(obj["require_total"]) is not bool:
            raise MachineValidationError("DFA require_total must be boolean")
        decoded_states = [decode_state(value) for value in obj["states"]]
        decoded_symbols = [decode_symbol(value) for value in obj["alphabet"]]
        decoded_accepting = [decode_state(value) for value in obj["accepting_states"]]
        ensure_distinct(decoded_states, "decoded states")
        ensure_distinct(decoded_symbols, "decoded alphabet")
        ensure_distinct(decoded_accepting, "decoded accepting_states")
        transitions: dict[tuple[Any, Any], Any] = {}
        for raw in obj["transitions"]:
            entry = require_exact_fields(raw, {"state", "symbol", "next_state"}, "DFA transition")
            key = (decode_state(entry["state"]), decode_symbol(entry["symbol"]))
            if key in transitions:
                raise MachineValidationError(f"duplicate DFA transition: {key!r}")
            transitions[key] = decode_state(entry["next_state"])
        return cls(
            states=decoded_states,
            alphabet=decoded_symbols,
            transitions=transitions,
            initial_state=decode_state(obj["initial_state"]),
            accepting_states=decoded_accepting,
            require_total=obj["require_total"],
        )
