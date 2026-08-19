from __future__ import annotations

import pytest

from saarthi.automata import (
    DFA,
    DFASafetyMonitor,
    MachineValidationError,
    MealyMachine,
    SafetyGame,
    UndefinedTransitionError,
)


def turnstile() -> MealyMachine[str, str, str]:
    return MealyMachine(
        states={"LOCKED", "UNLOCKED"},
        alphabet={"coin", "push"},
        transitions={
            ("LOCKED", "coin"): ("UNLOCKED", "unlock"),
            ("LOCKED", "push"): ("LOCKED", "alarm"),
            ("UNLOCKED", "coin"): ("UNLOCKED", "refund"),
            ("UNLOCKED", "push"): ("LOCKED", "lock"),
        },
        initial_state="LOCKED",
        require_total=True,
    )


def test_mealy_outputs_and_trace() -> None:
    machine = turnstile()
    word = ["push", "coin", "coin", "push"]

    assert machine.transduce(word) == ("alarm", "unlock", "refund", "lock")
    assert machine.run(word) == "LOCKED"
    trace = machine.trace(word)
    assert trace[1].state == "LOCKED"
    assert trace[1].next_state == "UNLOCKED"
    assert trace[1].output == "unlock"


def test_mealy_total_validation_and_partial_execution() -> None:
    with pytest.raises(MachineValidationError):
        MealyMachine(
            states={0},
            alphabet={"a"},
            transitions={},
            initial_state=0,
            require_total=True,
        )
    with pytest.raises(MachineValidationError, match="boolean"):
        MealyMachine(
            states={0},
            alphabet=set(),
            transitions={},
            initial_state=0,
            require_total=0,  # type: ignore[arg-type]
        )


def test_dfa_safety_monitor_latches_first_violation() -> None:
    machine = DFA(
        states={"SAFE", "WARN", "BAD"},
        alphabet={"ok", "warn", "violate"},
        transitions={
            ("SAFE", "ok"): "SAFE",
            ("SAFE", "warn"): "WARN",
            ("SAFE", "violate"): "BAD",
            ("WARN", "ok"): "SAFE",
            ("WARN", "warn"): "WARN",
            ("WARN", "violate"): "BAD",
            ("BAD", "ok"): "BAD",
            ("BAD", "warn"): "BAD",
            ("BAD", "violate"): "BAD",
        },
        initial_state="SAFE",
        accepting_states={"SAFE", "WARN"},
        require_total=True,
    )
    monitor = DFASafetyMonitor(machine, violation_states={"BAD"})
    result = monitor.run(["warn", "violate", "ok"])

    assert result.violated
    assert result.first_violation_index == 1
    assert result.final_state == "BAD"
    assert len(result.trace) == 3
    assert not monitor.run(["warn", "ok"]).violated


def test_monitor_can_start_in_a_violation_state() -> None:
    machine = DFA(
        states={"BAD"},
        alphabet=set(),
        transitions={},
        initial_state="BAD",
        accepting_states=set(),
        require_total=True,
    )
    result = DFASafetyMonitor(machine, violation_states={"BAD"}).run([])

    assert result.violated
    assert result.first_violation_index == -1


def test_partial_monitor_propagates_undefined_transition() -> None:
    machine = DFA(
        states={"safe"},
        alphabet={"event"},
        transitions={},
        initial_state="safe",
        accepting_states={"safe"},
    )

    with pytest.raises(UndefinedTransitionError):
        DFASafetyMonitor(machine, violation_states=set()).observe("event")


def test_safety_game_greatest_fixed_point_and_controller_policy() -> None:
    game = SafetyGame(
        states={"controller", "environment", "bad"},
        controller_states={"controller", "bad"},
        environment_states={"environment"},
        actions={"stay", "enter", "return", "crash"},
        transitions={
            ("controller", "stay"): "controller",
            ("controller", "enter"): "environment",
            ("environment", "return"): "controller",
            ("environment", "crash"): "bad",
            ("bad", "crash"): "bad",
        },
        unsafe_states={"bad"},
    )
    solution = game.solve()

    assert solution.winning_states == frozenset({"controller"})
    assert solution.policy["controller"] == ("stay",)


def test_safety_game_environment_state_wins_only_if_all_choices_stay_safe() -> None:
    game = SafetyGame(
        states={"c", "e", "bad"},
        controller_states={"c", "bad"},
        environment_states={"e"},
        actions={"to_e", "back", "loop"},
        transitions={
            ("c", "to_e"): "e",
            ("e", "back"): "c",
            ("e", "loop"): "e",
            ("bad", "loop"): "bad",
        },
        unsafe_states={"bad"},
    )

    assert game.solve().winning_states == frozenset({"c", "e"})


def test_safety_game_losing_region_cascades_across_multiple_iterations() -> None:
    game = SafetyGame(
        states={"c0", "e1", "c2", "bad"},
        controller_states={"c0", "c2", "bad"},
        environment_states={"e1"},
        actions={"forward", "safe", "crash"},
        transitions={
            ("c0", "forward"): "e1",
            ("e1", "forward"): "c2",
            ("e1", "crash"): "bad",
            ("c2", "safe"): "c2",
            ("bad", "crash"): "bad",
        },
        unsafe_states={"bad"},
    )

    assert game.solve().winning_states == frozenset({"c2"})


def test_safety_game_validation_rejects_deadlocks_and_ownership_overlap() -> None:
    with pytest.raises(MachineValidationError, match="deadlocks"):
        SafetyGame(
            states={"c"},
            controller_states={"c"},
            environment_states=set(),
            actions={"a"},
            transitions={},
            unsafe_states=set(),
        )
    with pytest.raises(MachineValidationError, match="disjoint"):
        SafetyGame(
            states={"x"},
            controller_states={"x"},
            environment_states={"x"},
            actions={"a"},
            transitions={("x", "a"): "x"},
            unsafe_states=set(),
        )
