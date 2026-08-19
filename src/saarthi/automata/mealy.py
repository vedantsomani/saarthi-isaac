"""Output-producing deterministic Mealy machines."""

from __future__ import annotations

from types import MappingProxyType
from typing import Any, Generic, Hashable, Iterable, Mapping, TypeVar

from .machine import (
    Decoder,
    Encoder,
    MachineValidationError,
    MealyTraceStep,
    SymbolT,
    UndefinedTransitionError,
    ensure_alphabet,
    ensure_distinct,
    freeze_hashables,
    ensure_hashable,
    ensure_nonempty_states,
    decode_json_value,
    encode_json_value,
    require_exact_fields,
    stable_key,
)


StateT = TypeVar("StateT", bound=Hashable)
OutputT = TypeVar("OutputT")


class MealyMachine(Generic[StateT, SymbolT, OutputT]):
    """A deterministic transducer with transition function δ and output λ."""

    SCHEMA_VERSION = 1

    def __init__(
        self,
        *,
        states: Iterable[StateT],
        alphabet: Iterable[SymbolT],
        transitions: Mapping[tuple[StateT, SymbolT], tuple[StateT, OutputT]],
        initial_state: StateT,
        require_total: bool = False,
    ) -> None:
        self.states = freeze_hashables(states, "state")
        self.alphabet = freeze_hashables(alphabet, "alphabet symbol")
        self.initial_state = initial_state
        self.transitions = MappingProxyType(dict(transitions))
        if type(require_total) is not bool:
            raise MachineValidationError("require_total must be boolean")
        self.require_total = require_total
        self.validate()

    def validate(self) -> None:
        ensure_nonempty_states(self.states, self.initial_state)
        ensure_alphabet(self.alphabet)
        for state in self.states:
            ensure_hashable(state, "state")
        for (state, symbol), transition in self.transitions.items():
            if state not in self.states:
                raise MachineValidationError(f"transition source is unknown: {state!r}")
            if symbol not in self.alphabet:
                raise MachineValidationError(f"transition symbol is unknown: {symbol!r}")
            if type(transition) is not tuple or len(transition) != 2:
                raise MachineValidationError("Mealy transition must be (next_state, output)")
            if transition[0] not in self.states:
                raise MachineValidationError(f"transition destination is unknown: {transition[0]!r}")
        if self.require_total and self.missing_transitions:
            raise MachineValidationError(
                f"total Mealy machine is missing {len(self.missing_transitions)} transitions"
            )

    @property
    def missing_transitions(self) -> frozenset[tuple[StateT, SymbolT]]:
        return frozenset(
            (state, symbol)
            for state in self.states
            for symbol in self.alphabet
            if (state, symbol) not in self.transitions
        )

    def step(self, state: StateT, symbol: SymbolT) -> tuple[StateT, OutputT]:
        if state not in self.states:
            raise MachineValidationError(f"unknown state: {state!r}")
        if symbol not in self.alphabet:
            raise MachineValidationError(f"unknown symbol: {symbol!r}")
        try:
            return self.transitions[(state, symbol)]
        except KeyError as error:
            raise UndefinedTransitionError(
                f"undefined Mealy transition for ({state!r}, {symbol!r})"
            ) from error

    def trace(
        self, word: Iterable[SymbolT]
    ) -> tuple[MealyTraceStep[StateT, SymbolT, OutputT], ...]:
        state = self.initial_state
        trace: list[MealyTraceStep[StateT, SymbolT, OutputT]] = []
        for index, symbol in enumerate(word):
            next_state, output = self.step(state, symbol)
            trace.append(MealyTraceStep(index, state, symbol, next_state, output))
            state = next_state
        return tuple(trace)

    def transduce(self, word: Iterable[SymbolT]) -> tuple[OutputT, ...]:
        return tuple(step.output for step in self.trace(word))

    def run(self, word: Iterable[SymbolT]) -> StateT:
        state = self.initial_state
        for symbol in word:
            state, _ = self.step(state, symbol)
        return state

    def to_dict(
        self,
        *,
        encode_state: Encoder = encode_json_value,
        encode_symbol: Encoder = encode_json_value,
        encode_output: Encoder = encode_json_value,
    ) -> dict[str, Any]:
        encoded_states = [encode_state(state) for state in self.states]
        encoded_symbols = [encode_symbol(symbol) for symbol in self.alphabet]
        ensure_distinct(encoded_states, "encoded states")
        ensure_distinct(encoded_symbols, "encoded alphabet")
        transitions = [
            {
                "state": encode_state(state),
                "symbol": encode_symbol(symbol),
                "next_state": encode_state(destination),
                "output": encode_output(output),
            }
            for (state, symbol), (destination, output) in sorted(
                self.transitions.items(),
                key=lambda item: (stable_key(encode_state(item[0][0])), stable_key(encode_symbol(item[0][1]))),
            )
        ]
        return {
            "schema_version": self.SCHEMA_VERSION,
            "machine_type": "mealy",
            "states": sorted(encoded_states, key=stable_key),
            "alphabet": sorted(encoded_symbols, key=stable_key),
            "transitions": transitions,
            "initial_state": encode_state(self.initial_state),
            "require_total": self.require_total,
        }

    @classmethod
    def from_dict(
        cls,
        data: Any,
        *,
        decode_state: Decoder = decode_json_value,
        decode_symbol: Decoder = decode_json_value,
        decode_output: Decoder = decode_json_value,
    ) -> "MealyMachine[Any, Any, Any]":
        obj = require_exact_fields(
            data,
            {
                "schema_version",
                "machine_type",
                "states",
                "alphabet",
                "transitions",
                "initial_state",
                "require_total",
            },
            "Mealy machine",
        )
        if obj["schema_version"] != cls.SCHEMA_VERSION or obj["machine_type"] != "mealy":
            raise MachineValidationError("unsupported Mealy schema or machine_type")
        for field in ("states", "alphabet", "transitions"):
            if type(obj[field]) is not list:
                raise MachineValidationError(f"Mealy {field} must be an array")
        if type(obj["require_total"]) is not bool:
            raise MachineValidationError("Mealy require_total must be boolean")
        decoded_states = [decode_state(value) for value in obj["states"]]
        decoded_symbols = [decode_symbol(value) for value in obj["alphabet"]]
        ensure_distinct(decoded_states, "decoded states")
        ensure_distinct(decoded_symbols, "decoded alphabet")
        transitions: dict[tuple[Any, Any], tuple[Any, Any]] = {}
        for raw in obj["transitions"]:
            entry = require_exact_fields(
                raw, {"state", "symbol", "next_state", "output"}, "Mealy transition"
            )
            key = (decode_state(entry["state"]), decode_symbol(entry["symbol"]))
            if key in transitions:
                raise MachineValidationError(f"duplicate Mealy transition: {key!r}")
            transitions[key] = (
                decode_state(entry["next_state"]),
                decode_output(entry["output"]),
            )
        return cls(
            states=decoded_states,
            alphabet=decoded_symbols,
            transitions=transitions,
            initial_state=decode_state(obj["initial_state"]),
            require_total=obj["require_total"],
        )
