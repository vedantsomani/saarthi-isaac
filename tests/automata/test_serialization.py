from __future__ import annotations

import json
import os
from pathlib import Path
import subprocess
import sys

import pytest

from saarthi.automata import (
    DFA,
    MachineValidationError,
    MealyMachine,
    NFA,
    are_equivalent,
    minimize,
    shortest_distinguishing_string,
    union,
)


def test_dfa_serialization_round_trip_is_stable_json() -> None:
    machine = DFA(
        states={"b", "a"},
        alphabet={1, 0},
        transitions={("a", 0): "a", ("a", 1): "b", ("b", 0): "a", ("b", 1): "b"},
        initial_state="a",
        accepting_states={"b"},
        require_total=True,
    )

    encoded = machine.to_dict()
    restored = DFA.from_dict(json.loads(json.dumps(encoded)))

    assert restored.to_dict() == encoded
    assert restored.accepts([1])
    assert not restored.accepts([0, 0])


def test_dfa_custom_codec_round_trips_tuple_states() -> None:
    machine = DFA(
        states={(0, "a"), (1, "b")},
        alphabet={"go"},
        transitions={((0, "a"), "go"): (1, "b"), ((1, "b"), "go"): (1, "b")},
        initial_state=(0, "a"),
        accepting_states={(1, "b")},
        require_total=True,
    )
    encoded = machine.to_dict(encode_state=list)
    restored = DFA.from_dict(encoded, decode_state=tuple)

    assert restored.accepts(["go"])


def test_default_codec_round_trips_product_subset_and_minimized_states() -> None:
    left = DFA(
        states={0, 1},
        alphabet={"a"},
        transitions={(0, "a"): 1, (1, "a"): 1},
        initial_state=0,
        accepting_states={1},
        require_total=True,
    )
    product = union(left, left)
    subset = NFA(
        states={0, 1},
        alphabet={"a"},
        transitions={(0, "a"): {0, 1}},
        initial_state=0,
        accepting_states={1},
    ).determinize()
    minimized = minimize(left)

    for machine in (product, subset, minimized):
        payload = json.loads(json.dumps(machine.to_dict()))
        restored = DFA.from_dict(payload)
        assert are_equivalent(machine, restored)


def test_nfa_serialization_preserves_epsilon_transitions() -> None:
    machine = NFA(
        states={0, 1},
        alphabet={"x"},
        transitions={(0, None): {1}, (1, "x"): {1}},
        initial_state=0,
        accepting_states={1},
    )
    encoded = machine.to_dict()
    restored = NFA.from_dict(json.loads(json.dumps(encoded)))

    assert any(entry["symbol"] is None for entry in encoded["transitions"])
    assert restored.accepts("")
    assert restored.accepts("xxx")


def test_serialization_rejects_non_injective_codecs_and_epsilon_collision() -> None:
    dfa = DFA(
        states={0, 1},
        alphabet={"a", "b"},
        transitions={
            (0, "a"): 1,
            (0, "b"): 0,
            (1, "a"): 1,
            (1, "b"): 0,
        },
        initial_state=0,
        accepting_states={1},
        require_total=True,
    )
    with pytest.raises(MachineValidationError, match="encoded states"):
        dfa.to_dict(encode_state=lambda _: "same")
    with pytest.raises(MachineValidationError, match="encoded alphabet"):
        dfa.to_dict(encode_symbol=lambda _: "same")

    nfa = NFA(
        states={0},
        alphabet={"a"},
        transitions={(0, "a"): {0}},
        initial_state=0,
        accepting_states={0},
    )
    with pytest.raises(MachineValidationError, match="epsilon null"):
        nfa.to_dict(encode_symbol=lambda _: None)


def test_mealy_serialization_preserves_outputs() -> None:
    machine = MealyMachine(
        states={0},
        alphabet={"tick"},
        transitions={(0, "tick"): (0, {"command": "hold"})},
        initial_state=0,
        require_total=True,
    )
    encoded = machine.to_dict()
    restored = MealyMachine.from_dict(json.loads(json.dumps(encoded)))

    assert restored.transduce(["tick"]) == ({"command": "hold"},)


@pytest.mark.parametrize(
    "mutate",
    [
        lambda data: {**data, "unknown": 1},
        lambda data: {**data, "schema_version": 2},
        lambda data: {**data, "machine_type": "nfa"},
    ],
)
def test_dfa_deserialization_rejects_schema_changes(mutate) -> None:
    data = DFA(
        states={0},
        alphabet=set(),
        transitions={},
        initial_state=0,
        accepting_states=set(),
        require_total=True,
    ).to_dict()

    with pytest.raises(MachineValidationError):
        DFA.from_dict(mutate(data))


def test_deserialization_rejects_duplicate_transition_entries() -> None:
    data = DFA(
        states={0},
        alphabet={"a"},
        transitions={(0, "a"): 0},
        initial_state=0,
        accepting_states={0},
        require_total=True,
    ).to_dict()
    data["transitions"].append(dict(data["transitions"][0]))

    with pytest.raises(MachineValidationError, match="duplicate DFA transition"):
        DFA.from_dict(data)


def test_deserialization_rejects_duplicate_decoded_states() -> None:
    data = DFA(
        states={0},
        alphabet=set(),
        transitions={},
        initial_state=0,
        accepting_states=set(),
        require_total=True,
    ).to_dict()
    data["states"].append(data["states"][0])

    with pytest.raises(MachineValidationError, match="decoded states"):
        DFA.from_dict(data)


def test_dfa_constructor_rejects_non_boolean_require_total() -> None:
    with pytest.raises(MachineValidationError, match="boolean"):
        DFA(
            states={0},
            alphabet=set(),
            transitions={},
            initial_state=0,
            accepting_states=set(),
            require_total=[],  # type: ignore[arg-type]
        )


def test_shortest_witness_is_stable_across_python_hash_seeds() -> None:
    root = Path(__file__).resolve().parents[2]
    script = """
import json
from saarthi.automata import DFA, shortest_distinguishing_string
from saarthi.automata.machine import encode_json_value
x = frozenset({'a', 'z'})
y = frozenset({'b', 'y'})
left = DFA(states={0, 1}, alphabet={x, y}, transitions={(0, x): 1, (0, y): 1, (1, x): 1, (1, y): 1}, initial_state=0, accepting_states={1}, require_total=True)
right = DFA(states={0}, alphabet={x, y}, transitions={(0, x): 0, (0, y): 0}, initial_state=0, accepting_states=set(), require_total=True)
print(json.dumps(encode_json_value(shortest_distinguishing_string(left, right)[0]), sort_keys=True))
"""
    outputs = []
    for seed in ("1", "777"):
        environment = os.environ.copy()
        environment["PYTHONHASHSEED"] = seed
        environment["PYTHONPATH"] = str(root / "src")
        result = subprocess.run(
            [sys.executable, "-c", script],
            cwd=root,
            env=environment,
            capture_output=True,
            text=True,
            check=True,
        )
        outputs.append(result.stdout.strip())
    assert outputs[0] == outputs[1]


def test_generic_automata_imports_do_not_load_isaac_or_omni() -> None:
    assert "isaaclab" not in sys.modules
    assert not any(name == "omni" or name.startswith("omni.") for name in sys.modules)
