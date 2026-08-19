"""Finite turn-based safety-game fixed-point solver."""

from __future__ import annotations

from dataclasses import dataclass
from types import MappingProxyType
from typing import Generic, Hashable, Iterable, Mapping, TypeVar

from .machine import MachineValidationError, ensure_hashable, ordered, stable_key


StateT = TypeVar("StateT", bound=Hashable)
ActionT = TypeVar("ActionT", bound=Hashable)


@dataclass(frozen=True, slots=True)
class SafetyGameSolution(Generic[StateT, ActionT]):
    winning_states: frozenset[StateT]
    policy: Mapping[StateT, tuple[ActionT, ...]]


class SafetyGame(Generic[StateT, ActionT]):
    """A total finite game with controller and adversarial environment states."""

    def __init__(
        self,
        *,
        states: Iterable[StateT],
        controller_states: Iterable[StateT],
        environment_states: Iterable[StateT],
        actions: Iterable[ActionT],
        transitions: Mapping[tuple[StateT, ActionT], StateT],
        unsafe_states: Iterable[StateT],
    ) -> None:
        self.states = frozenset(states)
        self.controller_states = frozenset(controller_states)
        self.environment_states = frozenset(environment_states)
        self.actions = frozenset(actions)
        self.transitions = MappingProxyType(dict(transitions))
        self.unsafe_states = frozenset(unsafe_states)
        self.validate()

    def validate(self) -> None:
        if not self.states:
            raise MachineValidationError("safety game states must not be empty")
        if self.controller_states & self.environment_states:
            raise MachineValidationError("controller/environment states must be disjoint")
        if self.controller_states | self.environment_states != self.states:
            raise MachineValidationError("every state must have exactly one owner")
        if not self.unsafe_states <= self.states:
            raise MachineValidationError("unsafe_states must be a subset of states")
        for state in self.states:
            ensure_hashable(state, "game state")
        for action in self.actions:
            ensure_hashable(action, "game action")
        enabled: dict[StateT, int] = {state: 0 for state in self.states}
        for (state, action), destination in self.transitions.items():
            if state not in self.states or destination not in self.states:
                raise MachineValidationError("game transition references an unknown state")
            if action not in self.actions:
                raise MachineValidationError("game transition references an unknown action")
            enabled[state] += 1
        deadlocks = [state for state, count in enabled.items() if count == 0]
        if deadlocks:
            raise MachineValidationError(f"safety game must be total; deadlocks={deadlocks!r}")

    def successors(self, state: StateT) -> tuple[tuple[ActionT, StateT], ...]:
        if state not in self.states:
            raise MachineValidationError(f"unknown game state: {state!r}")
        return tuple(
            sorted(
                (
                    (action, destination)
                    for (source, action), destination in self.transitions.items()
                    if source == state
                ),
                key=lambda item: (stable_key(item[0]), stable_key(item[1])),
            )
        )

    def solve(self) -> SafetyGameSolution[StateT, ActionT]:
        """Compute the greatest controlled-invariant subset of safe states."""

        winning = set(self.states - self.unsafe_states)
        changed = True
        while changed:
            changed = False
            remove: set[StateT] = set()
            for state in ordered(winning):
                successors = self.successors(state)
                if state in self.controller_states:
                    keep = any(destination in winning for _, destination in successors)
                else:
                    keep = all(destination in winning for _, destination in successors)
                if not keep:
                    remove.add(state)
            if remove:
                winning -= remove
                changed = True
        policy = {
            state: tuple(
                action
                for action, destination in self.successors(state)
                if destination in winning
            )
            for state in ordered(self.controller_states & winning)
        }
        return SafetyGameSolution(
            winning_states=frozenset(winning),
            policy=MappingProxyType(policy),
        )
