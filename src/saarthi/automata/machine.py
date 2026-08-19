"""Shared types and validation helpers for finite-state machines."""

from __future__ import annotations

from dataclasses import dataclass, fields, is_dataclass
from enum import Enum
import json
import math
from typing import Any, Callable, Generic, Hashable, Iterable, TypeVar


StateT = TypeVar("StateT", bound=Hashable)
SymbolT = TypeVar("SymbolT", bound=Hashable)
OutputT = TypeVar("OutputT")


class AutomatonError(ValueError):
    """Base class for invalid machines and invalid machine operations."""


class MachineValidationError(AutomatonError):
    """Raised when a finite machine is internally inconsistent."""


class UndefinedTransitionError(AutomatonError):
    """Raised when execution encounters a transition outside a partial machine."""


@dataclass(frozen=True, slots=True)
class TraceStep(Generic[StateT, SymbolT]):
    """One deterministic transition in an execution trace."""

    index: int
    state: StateT
    symbol: SymbolT
    next_state: StateT


@dataclass(frozen=True, slots=True)
class MealyTraceStep(Generic[StateT, SymbolT, OutputT]):
    """One output-producing transition in a Mealy execution trace."""

    index: int
    state: StateT
    symbol: SymbolT
    next_state: StateT
    output: OutputT


@dataclass(frozen=True, slots=True)
class GeneratedDeadState:
    """Collision-resistant generated state used to totalize a partial DFA."""

    index: int = 0


def identity(value: Any) -> Any:
    """Default serialization codec."""

    return value


_TAG = "__saarthi_automata_type__"


def encode_json_value(value: Any) -> Any:
    """Encode built-in finite-machine values into unambiguous JSON values.

    Scalars remain readable. Tuple, frozenset, and generated dead states receive
    explicit tags so product, subset-construction, minimization, and completion
    results round-trip through JSON without caller-provided codecs.
    """

    if value is None or type(value) in (bool, int, str):
        return value
    if type(value) is float:
        if not math.isfinite(value):
            raise MachineValidationError("non-finite values are not JSON serializable")
        return value
    if type(value) is tuple:
        return {_TAG: "tuple", "items": [encode_json_value(item) for item in value]}
    if type(value) is frozenset:
        encoded = [encode_json_value(item) for item in value]
        return {_TAG: "frozenset", "items": sorted(encoded, key=stable_key)}
    if type(value) is GeneratedDeadState:
        return {_TAG: "generated_dead_state", "index": value.index}
    if type(value) is list:
        return [encode_json_value(item) for item in value]
    if type(value) is dict:
        if _TAG in value:
            raise MachineValidationError(f"mapping key {_TAG!r} is reserved by the codec")
        if any(type(key) is not str for key in value):
            raise MachineValidationError("JSON mapping keys must be strings")
        return {key: encode_json_value(item) for key, item in value.items()}
    raise MachineValidationError(
        f"default JSON codec does not support {type(value).__name__}; supply a codec"
    )


def decode_json_value(value: Any) -> Any:
    """Decode values produced by :func:`encode_json_value`."""

    if type(value) is list:
        return [decode_json_value(item) for item in value]
    if type(value) is not dict:
        return value
    if _TAG not in value:
        return {key: decode_json_value(item) for key, item in value.items()}
    tag = value[_TAG]
    if tag in {"tuple", "frozenset"}:
        require_exact_fields(value, {_TAG, "items"}, "tagged JSON value")
        if type(value["items"]) is not list:
            raise MachineValidationError("tagged JSON items must be an array")
        decoded = [decode_json_value(item) for item in value["items"]]
        if tag == "tuple":
            return tuple(decoded)
        try:
            return frozenset(decoded)
        except TypeError as error:
            raise MachineValidationError(
                "tagged frozenset items must decode to hashable values"
            ) from error
    if tag == "generated_dead_state":
        require_exact_fields(value, {_TAG, "index"}, "generated dead state")
        if type(value["index"]) is not int or value["index"] < 0:
            raise MachineValidationError("generated dead-state index must be non-negative")
        return GeneratedDeadState(value["index"])
    raise MachineValidationError(f"unknown tagged JSON value: {tag!r}")


def stable_key(value: Any) -> tuple[str, str, str]:
    """Return a deterministic ordering key for heterogeneous hashable values."""

    value_type = type(value)
    if isinstance(value, frozenset):
        rendered = json.dumps(sorted((stable_key(item) for item in value)))
        return value_type.__module__, value_type.__qualname__, rendered
    if isinstance(value, tuple):
        rendered = json.dumps([stable_key(item) for item in value])
        return value_type.__module__, value_type.__qualname__, rendered
    if type(value) is bytes:
        return value_type.__module__, value_type.__qualname__, value.hex()
    if isinstance(value, Enum):
        return value_type.__module__, value_type.__qualname__, value.name
    if is_dataclass(value) and not isinstance(value, type):
        rendered = json.dumps(
            [(field.name, stable_key(getattr(value, field.name))) for field in fields(value)]
        )
        return value_type.__module__, value_type.__qualname__, rendered
    try:
        rendered = json.dumps(
            value, ensure_ascii=False, sort_keys=True, separators=(",", ":")
        )
    except (TypeError, ValueError) as error:
        raise MachineValidationError(
            f"{value_type.__qualname__} has no deterministic structural ordering; "
            "use scalars, tuples, frozensets, bytes, enums, or frozen dataclasses"
        ) from error
    return value_type.__module__, value_type.__qualname__, rendered


def ordered(values: Iterable[StateT]) -> tuple[StateT, ...]:
    """Return values in a stable order independent of set/dict iteration."""

    return tuple(sorted(values, key=stable_key))


def ensure_hashable(value: Any, field: str) -> None:
    """Raise a domain-specific error when *value* cannot be a state/symbol."""

    try:
        hash(value)
    except TypeError as error:
        raise MachineValidationError(f"{field} must be hashable: {value!r}") from error


def freeze_hashables(values: Iterable[StateT], field: str) -> frozenset[StateT]:
    """Validate and freeze a generic state/alphabet iterable."""

    try:
        items = tuple(values)
    except TypeError as error:
        raise MachineValidationError(f"{field} must be iterable") from error
    for value in items:
        ensure_hashable(value, field)
    return frozenset(items)


def ensure_distinct(values: Iterable[Any], field: str) -> None:
    """Reject duplicate/equal serialized values, including unhashable JSON values."""

    items = list(values)
    for index, value in enumerate(items):
        for previous in items[:index]:
            try:
                duplicate = value == previous
            except Exception as error:
                raise MachineValidationError(
                    f"{field} values must support equality comparison"
                ) from error
            if type(duplicate) is not bool:
                raise MachineValidationError(
                    f"{field} equality must produce a boolean"
                )
            if duplicate:
                raise MachineValidationError(f"{field} contains duplicate values")


def ensure_nonempty_states(states: frozenset[StateT], initial_state: StateT) -> None:
    if not states:
        raise MachineValidationError("states must not be empty")
    if initial_state not in states:
        raise MachineValidationError("initial_state must belong to states")


def ensure_alphabet(alphabet: frozenset[SymbolT]) -> None:
    if None in alphabet:
        raise MachineValidationError("None is reserved for epsilon and cannot be a symbol")
    for symbol in alphabet:
        ensure_hashable(symbol, "alphabet symbol")


def require_exact_fields(data: Any, expected: set[str], context: str) -> dict[str, Any]:
    """Validate an exact JSON object schema and return the object."""

    if type(data) is not dict:
        raise MachineValidationError(f"{context} must be an object")
    actual = set(data)
    if actual != expected:
        missing = sorted(expected - actual)
        unknown = sorted(actual - expected)
        raise MachineValidationError(
            f"invalid {context} fields; missing={missing}, unknown={unknown}"
        )
    return data


Encoder = Callable[[Any], Any]
Decoder = Callable[[Any], Any]
