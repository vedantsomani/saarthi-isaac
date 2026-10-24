"""Live Theory-of-Computation views of the deployed flight automata.

Every value shown in the PRAHARI patrol UI is computed here from the executable
machines; nothing is a hand-written illustration:

* Kleene's theorem: the mission regular expression is compiled to an
  epsilon-NFA (Thompson), determinized (subset construction), minimized
  (partition refinement, i.e. Myhill-Nerode classes) and proved
  language-equivalent to the strict deployed FSM.
* NFA simulation: the live event word drives the epsilon-NFA, exposing the
  active state set, the regex position just read and the expected next symbols.
* Pumping: the first repeated DFA state in an accepted lap gives x . y . z with
  x y^i z checked for membership.
* Kleene star: the patrol session word is tracked by an NFA for L(M)*.
* Mealy machine: the shared command authority is enumerated exhaustively into
  a Mealy transducer, and live operator/autopilot commands are checked for
  conformance against it.

Pure Python; no simulator import. ASCII-only text so it renders in Kit fonts.
"""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass, field
from itertools import count
from typing import Iterable

from saarthi.automata import DFA, MealyMachine, NFA, are_equivalent, minimize, shortest_distinguishing_string
from saarthi.control import CommandKind, FlightCommand, FlightCommandAPI
from saarthi.shield import FlightMode

from .fsm import Event, FlightState, FlightStateMachine


MISSION_REGEX = (
    "start system_ready target_altitude_reached stable "
    "( obstacle_detected path_clear )* "
    "mission_complete home_reached ground_contact"
)
ALPHABET = tuple(event.value for event in Event)
OPERATORS = frozenset("()*|+?")


# --------------------------------------------------------------------------- regex


def tokenize(regex: str) -> tuple[str, ...]:
    """Split a whitespace-separated symbol regex; operators may touch symbols."""
    spaced = regex
    for operator in OPERATORS:
        spaced = spaced.replace(operator, f" {operator} ")
    return tuple(spaced.split())


@dataclass(frozen=True, slots=True)
class _Fragment:
    start: int
    end: int


class ThompsonNFA:
    """Thompson construction over symbol tokens; ``None`` labels epsilon edges.

    ``positions`` records, for every symbol occurrence in the regex (left to
    right), the NFA state entered after reading it. The UI uses it to mark the
    occurrence(s) the NFA has just consumed.
    """

    def __init__(self, regex: str, alphabet: Iterable[str] = ALPHABET) -> None:
        self.regex = regex
        self.alphabet = frozenset(alphabet)
        self.tokens = tokenize(regex)
        self._ids = count()
        self._edges: dict[tuple[int, str | None], set[int]] = {}
        self.positions: list[tuple[str, int]] = []
        self._cursor = 0
        fragment = self._expression()
        if self._cursor != len(self.tokens):
            raise ValueError(f"unexpected token {self.tokens[self._cursor]!r} in regex")
        state_count = next(self._ids)
        self.nfa: NFA[int, str] = NFA(
            states=range(state_count),
            alphabet=self.alphabet,
            transitions=self._edges,
            initial_state=fragment.start,
            accepting_states=[fragment.end],
        )
        self.epsilon_edge_count = sum(len(v) for (_, symbol), v in self._edges.items() if symbol is None)

    def _new(self) -> int:
        return next(self._ids)

    def _edge(self, source: int, symbol: str | None, target: int) -> None:
        self._edges.setdefault((source, symbol), set()).add(target)

    def _peek(self) -> str | None:
        return self.tokens[self._cursor] if self._cursor < len(self.tokens) else None

    def _expression(self) -> _Fragment:
        branches = [self._concatenation()]
        while self._peek() == "|":
            self._cursor += 1
            branches.append(self._concatenation())
        if len(branches) == 1:
            return branches[0]
        start, end = self._new(), self._new()
        for branch in branches:
            self._edge(start, None, branch.start)
            self._edge(branch.end, None, end)
        return _Fragment(start, end)

    def _concatenation(self) -> _Fragment:
        parts: list[_Fragment] = []
        while (token := self._peek()) is not None and token not in {"|", ")"}:
            parts.append(self._factor())
        if not parts:
            state = self._new()
            return _Fragment(state, state)
        for left, right in zip(parts, parts[1:]):
            self._edge(left.end, None, right.start)
        return _Fragment(parts[0].start, parts[-1].end)

    def _factor(self) -> _Fragment:
        fragment = self._atom()
        while (token := self._peek()) in {"*", "+", "?"}:
            self._cursor += 1
            start, end = self._new(), self._new()
            self._edge(start, None, fragment.start)
            self._edge(fragment.end, None, end)
            if token in {"*", "?"}:
                self._edge(start, None, end)
            if token in {"*", "+"}:
                self._edge(fragment.end, None, fragment.start)
            fragment = _Fragment(start, end)
        return fragment

    def _atom(self) -> _Fragment:
        token = self._peek()
        if token is None:
            raise ValueError("regex ended unexpectedly")
        self._cursor += 1
        if token == "(":
            inner = self._expression()
            if self._peek() != ")":
                raise ValueError("unbalanced parenthesis in regex")
            self._cursor += 1
            return inner
        if token in OPERATORS:
            raise ValueError(f"unexpected operator {token!r} in regex")
        if token not in self.alphabet:
            raise ValueError(f"regex symbol is not in the alphabet: {token!r}")
        start, end = self._new(), self._new()
        self._edge(start, token, end)
        self.positions.append((token, end))
        return _Fragment(start, end)


def star_regex(regex: str) -> str:
    return f"( {regex} )*"


# --------------------------------------------------------------------------- DFAs


def strict_mission_dfa() -> DFA[str, str]:
    """The deployed FSM read as a language acceptor: undefined moves reject.

    Unlike the operational DFA (ignored events self-loop) this is the protocol
    view: the mission language is exactly the words the runtime accepts as a
    complete lap.
    """
    return DFA(
        states=[state.value for state in FlightState],
        alphabet=ALPHABET,
        transitions={
            (state.value, event.value): target.value
            for (state, event), target in FlightStateMachine.TRANSITIONS.items()
        },
        initial_state=FlightState.IDLE.value,
        accepting_states=[FlightState.COMPLETE.value],
    )


def shortest_accepted_word(machine: DFA) -> tuple[str, ...] | None:
    total = machine.completed()
    words = {total.initial_state: ()}
    queue = deque([total.initial_state])
    while queue:
        state = queue.popleft()
        if state in total.accepting_states:
            return words[state]
        for symbol in sorted(total.alphabet):
            target = total.step(state, symbol)
            if target not in words:
                words[target] = words[state] + (symbol,)
                queue.append(target)
    return None


@dataclass(frozen=True, slots=True)
class KleeneReport:
    regex: str
    nfa_states: int
    nfa_epsilon_edges: int
    subset_dfa_states: int
    minimal_dfa_states: int
    strict_fsm_states: int
    equivalent_to_fsm: bool
    distinguishing_word: tuple[str, ...] | None
    shortest_accepted: tuple[str, ...]
    session_nfa_states: int

    def to_dict(self) -> dict[str, object]:
        return {
            "regex": self.regex,
            "thompson_nfa_states": self.nfa_states,
            "thompson_epsilon_edges": self.nfa_epsilon_edges,
            "subset_construction_dfa_states": self.subset_dfa_states,
            "minimal_dfa_states_myhill_nerode_classes": self.minimal_dfa_states,
            "strict_fsm_states": self.strict_fsm_states,
            "regex_language_equals_fsm_language": self.equivalent_to_fsm,
            "distinguishing_word": list(self.distinguishing_word) if self.distinguishing_word else None,
            "shortest_accepted_word": list(self.shortest_accepted),
            "session_star_nfa_states": self.session_nfa_states,
        }


def kleene_report(regex: str = MISSION_REGEX) -> KleeneReport:
    thompson = ThompsonNFA(regex)
    subset = thompson.nfa.determinize()
    minimal = minimize(subset)
    strict = strict_mission_dfa()
    witness = shortest_distinguishing_string(minimal, strict)
    shortest = shortest_accepted_word(strict) or ()
    return KleeneReport(
        regex=regex,
        nfa_states=len(thompson.nfa.states),
        nfa_epsilon_edges=thompson.epsilon_edge_count,
        subset_dfa_states=len(subset.states),
        minimal_dfa_states=len(minimal.states),
        strict_fsm_states=len(strict.states),
        equivalent_to_fsm=witness is None and are_equivalent(subset, strict),
        distinguishing_word=witness,
        shortest_accepted=tuple(shortest),
        session_nfa_states=len(ThompsonNFA(star_regex(regex)).nfa.states),
    )


# --------------------------------------------------------------------------- live NFA


class LiveNFA:
    """Simulate an epsilon-NFA one symbol at a time (the textbook on-the-fly run)."""

    def __init__(self, thompson: ThompsonNFA) -> None:
        self.thompson = thompson
        self.reset()

    def reset(self) -> None:
        nfa = self.thompson.nfa
        self.active: frozenset[int] = nfa.epsilon_closure({nfa.initial_state})

    def read(self, symbol: str) -> frozenset[int]:
        self.active = self.thompson.nfa.step(self.active, symbol)
        return self.active

    @property
    def alive(self) -> bool:
        """The word read so far is a prefix of some word in the language."""
        return bool(self.active)

    @property
    def accepting(self) -> bool:
        return bool(self.active & self.thompson.nfa.accepting_states)

    def expected(self) -> tuple[str, ...]:
        transitions = self.thompson.nfa.transitions
        return tuple(sorted({
            symbol for (state, symbol) in transitions
            if symbol is not None and state in self.active
        }))

    def marked_regex(self) -> str:
        """Regex text with the occurrence(s) just consumed wrapped in [ ]."""
        just_read = {index for index, (_, state) in enumerate(self.thompson.positions) if state in self.active}
        output: list[str] = []
        occurrence = 0
        for token in self.thompson.tokens:
            if token in OPERATORS:
                output.append(token)
                continue
            output.append(f"[{token}]" if occurrence in just_read else token)
            occurrence += 1
        text = " ".join(output)
        return text.replace("( ", "(").replace(" )", ")")


# --------------------------------------------------------------------------- pumping


@dataclass(frozen=True, slots=True)
class PumpingWitness:
    x: tuple[str, ...]
    y: tuple[str, ...]
    z: tuple[str, ...]
    repeated_state: str
    pumping_length: int
    checked_powers: tuple[int, ...]
    all_pumped_accepted: bool

    def describe(self) -> str:
        y = " ".join(self.y)
        verdict = "all in L" if self.all_pumped_accepted else "NOT all in L"
        powers = ",".join(str(power) for power in self.checked_powers)
        return f"y = ({y}) loops at {self.repeated_state}; x y^i z for i={powers}: {verdict}"


def pumping_witness(word: Iterable[str], machine: DFA | None = None, powers: tuple[int, ...] = (0, 1, 2, 3)) -> PumpingWitness | None:
    """Split an accepted word at the first repeated DFA state (pigeonhole)."""
    machine = machine or strict_mission_dfa()
    word = tuple(word)
    if not machine.accepts(word):
        return None
    seen = {machine.initial_state: 0}
    state = machine.initial_state
    for index, symbol in enumerate(word, start=1):
        state = machine.step(state, symbol)
        if state in seen:
            start = seen[state]
            x, y, z = word[:start], word[start:index], word[index:]
            accepted = all(machine.accepts(x + y * power + z) for power in powers)
            return PumpingWitness(x, y, z, str(state), len(minimize(machine).states), powers, accepted)
        seen[state] = index
    return None


# --------------------------------------------------------------------------- Mealy


def command_symbol(command: FlightCommand) -> str:
    """Input-alphabet symbol for the command-authority Mealy machine."""
    if command.kind is CommandKind.SET_MODE:
        assert command.requested_mode is not None
        return f"SET_MODE({command.requested_mode.value})"
    return command.kind.value


def _representative(symbol: str) -> FlightCommand:
    if symbol.startswith("SET_MODE("):
        return FlightCommand(CommandKind.SET_MODE, "toc", requested_mode=FlightMode(symbol[9:-1]))
    kind = CommandKind(symbol)
    if kind is CommandKind.MANUAL_VELOCITY:
        return FlightCommand(kind, "toc", velocity_enu_mps=(0.1, 0.0, 0.0))
    return FlightCommand(kind, "toc")


COMMAND_ALPHABET = tuple(
    [kind.value for kind in CommandKind if kind is not CommandKind.SET_MODE]
    + [f"SET_MODE({mode.value})" for mode in FlightMode]
)


def command_mealy() -> MealyMachine[str, str, str]:
    """Enumerate FlightCommandAPI over (mode, command) into a total Mealy machine.

    State = control mode. ``armed`` is not separate state because every path
    keeps ``armed == (mode != DISARMED)``; this is asserted while enumerating.
    Output lambda = the API event, e.g. MODE_CHANGED or MODE_REJECTED.
    """
    transitions: dict[tuple[str, str], tuple[str, str]] = {}
    for mode in FlightMode:
        for symbol in COMMAND_ALPHABET:
            api = FlightCommandAPI()
            api.mode, api.armed = mode, mode is not FlightMode.DISARMED
            result = api.dispatch(_representative(symbol))
            if api.armed != (api.mode is not FlightMode.DISARMED):
                raise AssertionError(f"armed invariant broken by {mode.value}/{symbol}")
            transitions[mode.value, symbol] = (api.mode.value, result.event)
    return MealyMachine(
        states=[mode.value for mode in FlightMode],
        alphabet=COMMAND_ALPHABET,
        transitions=transitions,
        initial_state=FlightMode.DISARMED.value,
        require_total=True,
    )


@dataclass(frozen=True, slots=True)
class MealyStep:
    timestamp_s: float
    source: str
    symbol: str
    state_before: str
    output: str
    state_after: str
    conforms: bool

    def describe(self) -> str:
        return f"lambda({self.state_before}, {self.symbol}) = {self.output}"


# --------------------------------------------------------------------------- session


STATE_ORDER = tuple(state.value for state in FlightState)


@dataclass
class LapLanguageRecord:
    lap: int
    word: list[str] = field(default_factory=list)
    accepted: bool = False
    final_state: str = FlightState.IDLE.value
    pumping: str | None = None


class AutomataSession:
    """Everything the ToC panel shows, updated from runtime events only."""

    def __init__(self, regex: str = MISSION_REGEX) -> None:
        self.report = kleene_report(regex)
        self.strict = strict_mission_dfa()
        self.lap_nfa = LiveNFA(ThompsonNFA(regex))
        self.session_nfa = LiveNFA(ThompsonNFA(star_regex(regex)))
        self.mealy = command_mealy()
        self.mealy_state = self.mealy.initial_state
        self.mealy_steps: list[MealyStep] = []
        self.mealy_rejections = 0
        self.mealy_nonconforming = 0
        self.laps: list[LapLanguageRecord] = []
        self.visited: set[str] = {FlightState.IDLE.value}
        self.dfa_state = FlightState.IDLE.value
        self.last_delta = "(no input yet)"
        self.start_lap()

    # lap words --------------------------------------------------------------
    def start_lap(self) -> None:
        self.laps.append(LapLanguageRecord(len(self.laps) + 1))
        self.lap_nfa.reset()
        self.visited = {FlightState.IDLE.value}
        self.dfa_state = FlightState.IDLE.value
        self.last_delta = "(no input yet)"

    @property
    def lap(self) -> LapLanguageRecord:
        return self.laps[-1]

    def observe_event(self, previous: str, event: str, following: str) -> None:
        self.lap.word.append(event)
        self.lap.final_state = following
        self.lap_nfa.read(event)
        self.session_nfa.read(event)
        self.dfa_state = following
        self.visited.add(following)
        self.last_delta = f"delta({previous}, {event}) = {following}"

    def finish_lap(self) -> LapLanguageRecord:
        lap = self.lap
        lap.accepted = self.strict.accepts(lap.word)
        witness = pumping_witness(lap.word, self.strict) if lap.accepted else None
        lap.pumping = witness.describe() if witness else None
        return lap

    @property
    def accepted_laps(self) -> int:
        return sum(lap.accepted for lap in self.laps)

    def session_word(self) -> list[str]:
        return [symbol for lap in self.laps for symbol in lap.word]

    # Mealy ------------------------------------------------------------------
    def observe_command(self, timestamp_s: float, command: FlightCommand, api_event: str, api_mode: FlightMode) -> MealyStep:
        symbol = command_symbol(command)
        before = self.mealy_state
        after, output = self.mealy.step(before, symbol)
        conforms = output == api_event and after == api_mode.value
        if not conforms:
            self.mealy_nonconforming += 1
        if output.endswith("_REJECTED"):
            self.mealy_rejections += 1
        # Track the real authority even if the model disagreed, so one
        # discrepancy is reported once instead of cascading.
        self.mealy_state = api_mode.value
        step = MealyStep(timestamp_s, command.source, symbol, before, output, api_mode.value, conforms)
        self.mealy_steps.append(step)
        return step

    # display ----------------------------------------------------------------
    def panel_lines(self) -> dict[str, str]:
        lap = self.lap
        word = " ".join(lap.word) or "(empty word, epsilon)"
        tail = word if len(word) <= 150 else "... " + word[-146:]
        expects = ", ".join(self.lap_nfa.expected()) or "nothing (dead or final)"
        nfa_status = (
            "w in L (accepting)" if self.lap_nfa.accepting
            else "w in Prefix(L)" if self.lap_nfa.alive
            else "w not in Prefix(L): rejected"
        )
        session = (
            "in L(M)*" if self.session_nfa.accepting
            else "in Prefix(L(M)*)" if self.session_nfa.alive
            else "NOT in Prefix(L(M)*)"
        )
        last_mealy = self.mealy_steps[-1].describe() if self.mealy_steps else "(no command yet)"
        report = self.report
        finished = [item for item in self.laps if item is not lap or item.final_state in {"COMPLETE", "FAILSAFE"}]
        pumping = next((item.pumping for item in reversed(finished) if item.pumping), None)
        return {
            "DFA_STATE": self.dfa_state,
            "DELTA": self.last_delta,
            "WORD": f"w = {tail}   |w| = {len(lap.word)}",
            "NFA_ACTIVE": f"S = eps-closure: {len(self.lap_nfa.active)} active states  ->  {nfa_status}",
            "NFA_REGEX": self.lap_nfa.marked_regex(),
            "NFA_EXPECTS": expects,
            "KLEENE": (
                f"Thompson eps-NFA {report.nfa_states} states ({report.nfa_epsilon_edges} eps-edges) -> "
                f"subset DFA {report.subset_dfa_states} -> minimal {report.minimal_dfa_states} "
                f"(Myhill-Nerode classes)"
            ),
            "EQUIVALENCE": (
                "L(regex) = L(deployed FSM): PROVED (no distinguishing word)"
                if report.equivalent_to_fsm
                else f"L(regex) != L(FSM): witness {' '.join(report.distinguishing_word or ())}"
            ),
            "PUMPING": pumping or f"pumping length p = {report.minimal_dfa_states}; waiting for an accepted lap",
            "STAR": f"laps accepted {self.accepted_laps}/{len(self.laps)}; session word |w| = {len(self.session_word())} {session}",
            "MEALY_STATE": self.mealy_state,
            "MEALY_LAST": last_mealy,
            "MEALY_STATS": (
                f"{len(self.mealy_steps)} inputs, {self.mealy_rejections} rejected by lambda, "
                f"conformance {len(self.mealy_steps) - self.mealy_nonconforming}/{len(self.mealy_steps)}"
            ),
        }

    def to_report(self) -> dict[str, object]:
        mealy_table = {
            f"{state}|{symbol}": list(self.mealy.transitions[state, symbol])
            for state in sorted(self.mealy.states) for symbol in COMMAND_ALPHABET
        }
        return {
            "schema_version": 1,
            "kleene": self.report.to_dict(),
            "chomsky_level": "Type-3 regular: L(M) and the patrol session L(M)* (regular languages are closed under Kleene star)",
            "laps": [
                {"lap": lap.lap, "word": lap.word, "accepted": lap.accepted,
                 "final_state": lap.final_state, "pumping": lap.pumping}
                for lap in self.laps
            ],
            "session_word_length": len(self.session_word()),
            "session_in_star_language": self.session_nfa.accepting,
            "mealy": {
                "states": sorted(self.mealy.states),
                "input_alphabet": list(COMMAND_ALPHABET),
                "table_state_symbol_to_next_output": mealy_table,
                "inputs_observed": len(self.mealy_steps),
                "rejections": self.mealy_rejections,
                "nonconforming": self.mealy_nonconforming,
            },
            "boundary": "Discrete language facts about the deployed automata; no physical safety claim.",
        }
