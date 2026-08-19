"""Nondeterministic finite automata with epsilon transitions."""

from __future__ import annotations

from collections import deque
from types import MappingProxyType
from typing import Any, Generic, Hashable, Iterable, Mapping, TypeVar

from .dfa import DFA
from .machine import (
    Decoder,
    Encoder,
    MachineValidationError,
    SymbolT,
    TraceStep,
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


class NFA(Generic[StateT, SymbolT]):
    """A validated epsilon-NFA. ``None`` denotes epsilon."""

    SCHEMA_VERSION = 1
    EPSILON = None

    def __init__(
        self,
        *,
        states: Iterable[StateT],
        alphabet: Iterable[SymbolT],
        transitions: Mapping[tuple[StateT, SymbolT | None], Iterable[StateT]],
        initial_state: StateT,
        accepting_states: Iterable[StateT],
    ) -> None:
        self.states = freeze_hashables(states, "state")
        self.alphabet = freeze_hashables(alphabet, "alphabet symbol")
        self.initial_state = initial_state
        self.accepting_states = freeze_hashables(accepting_states, "accepting state")
        normalized = {key: frozenset(destinations) for key, destinations in transitions.items()}
        self.transitions = MappingProxyType(normalized)
        self.validate()

    def validate(self) -> None:
        ensure_nonempty_states(self.states, self.initial_state)
        ensure_alphabet(self.alphabet)
        if not self.accepting_states <= self.states:
            raise MachineValidationError("accepting_states must be a subset of states")
        for state in self.states:
            ensure_hashable(state, "state")
        for (state, symbol), destinations in self.transitions.items():
            if state not in self.states:
                raise MachineValidationError(f"transition source is unknown: {state!r}")
            if symbol is not None and symbol not in self.alphabet:
                raise MachineValidationError(f"transition symbol is unknown: {symbol!r}")
            if not destinations <= self.states:
                raise MachineValidationError("NFA transition contains an unknown destination")

    def epsilon_closure(self, states: Iterable[StateT]) -> frozenset[StateT]:
        closure = set(states)
        if not closure <= self.states:
            raise MachineValidationError("epsilon closure contains an unknown state")
        queue: deque[StateT] = deque(ordered(closure))
        while queue:
            state = queue.popleft()
            for destination in ordered(self.transitions.get((state, None), frozenset())):
                if destination not in closure:
                    closure.add(destination)
                    queue.append(destination)
        return frozenset(closure)

    def move(self, states: Iterable[StateT], symbol: SymbolT) -> frozenset[StateT]:
        if symbol not in self.alphabet:
            raise MachineValidationError(f"unknown symbol: {symbol!r}")
        sources = frozenset(states)
        if not sources <= self.states:
            raise MachineValidationError("move contains an unknown state")
        destinations: set[StateT] = set()
        for state in sources:
            destinations.update(self.transitions.get((state, symbol), frozenset()))
        return frozenset(destinations)

    def step(self, states: Iterable[StateT], symbol: SymbolT) -> frozenset[StateT]:
        return self.epsilon_closure(self.move(self.epsilon_closure(states), symbol))

    def run(self, word: Iterable[SymbolT]) -> frozenset[StateT]:
        current = self.epsilon_closure({self.initial_state})
        for symbol in word:
            current = self.step(current, symbol)
        return current

    def trace(
        self, word: Iterable[SymbolT]
    ) -> tuple[TraceStep[frozenset[StateT], SymbolT], ...]:
        current = self.epsilon_closure({self.initial_state})
        trace: list[TraceStep[frozenset[StateT], SymbolT]] = []
        for index, symbol in enumerate(word):
            next_states = self.step(current, symbol)
            trace.append(TraceStep(index, current, symbol, next_states))
            current = next_states
        return tuple(trace)

    def accepts(self, word: Iterable[SymbolT]) -> bool:
        return bool(self.run(word) & self.accepting_states)

    def reachable_states(self) -> frozenset[StateT]:
        reached: set[StateT] = {self.initial_state}
        queue: deque[StateT] = deque([self.initial_state])
        while queue:
            state = queue.popleft()
            destinations: set[StateT] = set()
            for (source, _), targets in self.transitions.items():
                if source == state:
                    destinations.update(targets)
            for destination in ordered(destinations):
                if destination not in reached:
                    reached.add(destination)
                    queue.append(destination)
        return frozenset(reached)

    def unreachable_states(self) -> frozenset[StateT]:
        return self.states - self.reachable_states()

    def dead_states(self) -> frozenset[StateT]:
        reverse: dict[StateT, set[StateT]] = {state: set() for state in self.states}
        for (source, _), destinations in self.transitions.items():
            for destination in destinations:
                reverse[destination].add(source)
        live: set[StateT] = set(self.accepting_states)
        queue: deque[StateT] = deque(ordered(live))
        while queue:
            state = queue.popleft()
            for predecessor in ordered(reverse[state]):
                if predecessor not in live:
                    live.add(predecessor)
                    queue.append(predecessor)
        return self.states - live

    def determinize(self) -> DFA[frozenset[StateT], SymbolT]:
        initial = self.epsilon_closure({self.initial_state})
        states: set[frozenset[StateT]] = {initial}
        accepting: set[frozenset[StateT]] = set()
        transitions: dict[tuple[frozenset[StateT], SymbolT], frozenset[StateT]] = {}
        queue: deque[frozenset[StateT]] = deque([initial])
        symbols = ordered(self.alphabet)
        while queue:
            subset = queue.popleft()
            if subset & self.accepting_states:
                accepting.add(subset)
            for symbol in symbols:
                destination = self.step(subset, symbol)
                transitions[(subset, symbol)] = destination
                if destination not in states:
                    states.add(destination)
                    queue.append(destination)
        return DFA(
            states=states,
            alphabet=self.alphabet,
            transitions=transitions,
            initial_state=initial,
            accepting_states=accepting,
            require_total=True,
        )

    def to_dict(
        self,
        *,
        encode_state: Encoder = encode_json_value,
        encode_symbol: Encoder = encode_json_value,
    ) -> dict[str, Any]:
        encoded_states = [encode_state(state) for state in self.states]
        encoded_symbols = [encode_symbol(symbol) for symbol in self.alphabet]
        ensure_distinct(encoded_states, "encoded states")
        ensure_distinct(encoded_symbols, "encoded alphabet")
        if any(symbol is None for symbol in encoded_symbols):
            raise MachineValidationError("encoded NFA alphabet cannot use epsilon null")
        transitions = [
            {
                "state": encode_state(state),
                "symbol": None if symbol is None else encode_symbol(symbol),
                "next_states": sorted(
                    (encode_state(destination) for destination in destinations), key=stable_key
                ),
            }
            for (state, symbol), destinations in sorted(
                self.transitions.items(),
                key=lambda item: (
                    stable_key(encode_state(item[0][0])),
                    ("", "", "") if item[0][1] is None else stable_key(encode_symbol(item[0][1])),
                ),
            )
        ]
        return {
            "schema_version": self.SCHEMA_VERSION,
            "machine_type": "nfa",
            "states": sorted(encoded_states, key=stable_key),
            "alphabet": sorted(encoded_symbols, key=stable_key),
            "transitions": transitions,
            "initial_state": encode_state(self.initial_state),
            "accepting_states": sorted(
                (encode_state(state) for state in self.accepting_states), key=stable_key
            ),
        }

    @classmethod
    def from_dict(
        cls,
        data: Any,
        *,
        decode_state: Decoder = decode_json_value,
        decode_symbol: Decoder = decode_json_value,
    ) -> "NFA[Any, Any]":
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
            },
            "NFA",
        )
        if obj["schema_version"] != cls.SCHEMA_VERSION or obj["machine_type"] != "nfa":
            raise MachineValidationError("unsupported NFA schema or machine_type")
        for field in ("states", "alphabet", "transitions", "accepting_states"):
            if type(obj[field]) is not list:
                raise MachineValidationError(f"NFA {field} must be an array")
        decoded_states = [decode_state(value) for value in obj["states"]]
        decoded_symbols = [decode_symbol(value) for value in obj["alphabet"]]
        decoded_accepting = [decode_state(value) for value in obj["accepting_states"]]
        ensure_distinct(decoded_states, "decoded states")
        ensure_distinct(decoded_symbols, "decoded alphabet")
        ensure_distinct(decoded_accepting, "decoded accepting_states")
        transitions: dict[tuple[Any, Any | None], frozenset[Any]] = {}
        for raw in obj["transitions"]:
            entry = require_exact_fields(raw, {"state", "symbol", "next_states"}, "NFA transition")
            if type(entry["next_states"]) is not list:
                raise MachineValidationError("NFA next_states must be an array")
            symbol = None if entry["symbol"] is None else decode_symbol(entry["symbol"])
            key = (decode_state(entry["state"]), symbol)
            if key in transitions:
                raise MachineValidationError(f"duplicate NFA transition: {key!r}")
            transitions[key] = frozenset(decode_state(value) for value in entry["next_states"])
        return cls(
            states=decoded_states,
            alphabet=decoded_symbols,
            transitions=transitions,
            initial_state=decode_state(obj["initial_state"]),
            accepting_states=decoded_accepting,
        )
