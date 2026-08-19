"""Generic finite automata and formal runtime-assurance primitives."""

from .dfa import DFA, GeneratedDeadState
from .constructions import complement, difference, intersection, union
from .equivalence import are_equivalent, shortest_distinguishing_string
from .machine import (
    AutomatonError,
    MachineValidationError,
    MealyTraceStep,
    TraceStep,
    UndefinedTransitionError,
)
from .mealy import MealyMachine
from .minimization import minimize
from .monitor import DFASafetyMonitor, MonitorResult
from .nfa import NFA
from .product import synchronous_product
from .safety_game import SafetyGame, SafetyGameSolution

__all__ = [
    "AutomatonError",
    "DFA",
    "DFASafetyMonitor",
    "GeneratedDeadState",
    "MachineValidationError",
    "MealyMachine",
    "MealyTraceStep",
    "MonitorResult",
    "NFA",
    "SafetyGame",
    "SafetyGameSolution",
    "TraceStep",
    "UndefinedTransitionError",
    "are_equivalent",
    "complement",
    "difference",
    "intersection",
    "minimize",
    "shortest_distinguishing_string",
    "synchronous_product",
    "union",
]
