"""Step-recording finite-automata algorithms for the CSET302 simulator.

Five topics, each a pure function that returns its result *and* the ordered list of
intermediate steps the UI replays:

* Topic 4  - :func:`thompson`            regular expression -> epsilon-NFA
* Topic 2  - :func:`subset_construction` epsilon-NFA / NFA -> DFA (covers topic 1)
* Topic 3  - :func:`minimize`            DFA minimization (unreachable removal +
                                         partition refinement)
* Topic 7  - :func:`simulate`            DFA / NFA string processing trace
* Topic 15 - :func:`closure`             union, intersection, difference, complement

Documented semantic rules (the guide asks for these to be explicit):

* epsilon is written ``eps``, ``epsilon`` or ``ε`` in definitions, ``ε`` or ``#``
  in regular expressions; it is never an alphabet symbol.
* A DFA may be *partial*.  Simulation of an undefined transition halts and
  REJECTS (no hidden trap state).  Minimization and closure operations need a
  total DFA, so they add an explicit, visible trap state named ``TRAP`` and say so.
* Subset construction keeps the empty set as an explicit DFA state ``∅`` when it
  is reached, which makes the generated DFA total.
* An input string with spaces is split on whitespace (multi-character symbols);
  otherwise each character is one symbol.  ``ε`` or an empty box is the empty word.

No simulator, Kit or GUI import: unit-testable on its own.
"""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass, field
from typing import Any

EPS_WORDS = {"eps", "epsilon", "ε"}
TRAP = "TRAP"
EMPTY = "∅"


class InputError(ValueError):
    """User input is malformed; the message is shown verbatim in the UI."""


# ----------------------------------------------------------------------------- model


@dataclass
class Automaton:
    """A finite automaton; ``delta[(state, symbol)]`` is a list of targets.

    ``symbol`` is ``None`` for an epsilon edge.  A DFA has at most one target per
    key and no ``None`` symbols.
    """

    kind: str  # "DFA" or "NFA"
    states: list[str]
    alphabet: list[str]
    start: str
    accept: list[str]
    delta: dict[tuple[str, str | None], list[str]] = field(default_factory=dict)

    def edges(self) -> list[tuple[str, str | None, str]]:
        return [(s, a, t) for (s, a), ts in self.delta.items() for t in ts]

    def to_json(self) -> dict[str, Any]:
        return {
            "kind": self.kind,
            "states": self.states,
            "alphabet": self.alphabet,
            "start": self.start,
            "accept": self.accept,
            "edges": [[s, "ε" if a is None else a, t] for s, a, t in self.edges()],
            "text": self.to_text(),
        }

    def to_text(self) -> str:
        """Serialize to the same text format :func:`parse_automaton` reads."""
        lines = [
            f"states: {' '.join(self.states)}",
            f"alphabet: {' '.join(self.alphabet)}",
            f"start: {self.start}",
            f"accept: {' '.join(self.accept)}",
        ]
        lines += [f"{s} {'eps' if a is None else a} {t}" for s, a, t in self.edges()]
        return "\n".join(lines)

    def is_total(self) -> bool:
        return all((q, a) in self.delta for q in self.states for a in self.alphabet)


def _names_ok(tokens: list[str], what: str, line_no: int) -> None:
    for token in tokens:
        if token.lower() in EPS_WORDS:
            raise InputError(f"line {line_no}: '{token}' is reserved for epsilon and cannot be a {what}")


def parse_automaton(text: str, kind: str) -> Automaton:
    """Parse the text definition used throughout the UI.

    Format::

        states: q0 q1 q2
        alphabet: a b
        start: q0
        accept: q2          (may be empty)
        q0 a q1             (one transition per line; '#' starts a comment)
        q1 eps q2           (NFA only)

    Raises:
        InputError: unknown state or symbol, epsilon in a DFA, a DFA with two
            targets for one (state, symbol), duplicate declarations, or missing
            header fields.
    """
    kind = kind.upper()
    if kind not in {"DFA", "NFA"}:
        raise InputError("kind must be DFA or NFA")
    header: dict[str, list[str]] = {}
    rows: list[tuple[int, list[str]]] = []
    for line_no, raw in enumerate(text.splitlines(), 1):
        line = raw.split("#", 1)[0].strip()
        if not line:
            continue
        if ":" in line:
            key, _, value = line.partition(":")
            key = key.strip().lower()
            if key not in {"states", "alphabet", "start", "accept"}:
                raise InputError(f"line {line_no}: unknown field '{key}' (use states/alphabet/start/accept)")
            if key in header:
                raise InputError(f"line {line_no}: '{key}' declared twice")
            header[key] = [t.strip(",") for t in value.split() if t.strip(",")]
            continue
        parts = [t for t in line.split() if t != "->"]
        if len(parts) != 3:
            raise InputError(f"line {line_no}: a transition needs 3 parts 'from symbol to', got '{line}'")
        rows.append((line_no, parts))
    for key in ("states", "alphabet", "start"):
        if not header.get(key):
            raise InputError(f"missing '{key}:' line")
    states, alphabet = header["states"], header["alphabet"]
    _names_ok(states, "state name", 0)
    _names_ok(alphabet, "symbol", 0)
    for name, values in (("state", states), ("symbol", alphabet)):
        dupes = sorted({v for v in values if values.count(v) > 1})
        if dupes:
            raise InputError(f"duplicate {name}(s): {', '.join(dupes)}")
    if len(header["start"]) != 1:
        raise InputError("exactly one start state is required")
    start = header["start"][0]
    if start not in states:
        raise InputError(f"start state '{start}' is not in states")
    accept = header.get("accept", [])
    for q in accept:
        if q not in states:
            raise InputError(f"accepting state '{q}' is not in states")
    delta: dict[tuple[str, str | None], list[str]] = {}
    for line_no, (src, sym, dst) in rows:
        for q in (src, dst):
            if q not in states:
                raise InputError(f"line {line_no}: unknown state '{q}'")
        symbol: str | None = None if sym.lower() in EPS_WORDS else sym
        if symbol is None and kind == "DFA":
            raise InputError(f"line {line_no}: a DFA cannot have epsilon transitions (use NFA)")
        if symbol is not None and symbol not in alphabet:
            raise InputError(f"line {line_no}: symbol '{sym}' is not in the alphabet")
        targets = delta.setdefault((src, symbol), [])
        if dst in targets:
            continue
        if kind == "DFA" and targets:
            raise InputError(
                f"line {line_no}: DFA is not deterministic: δ({src}, {sym}) = {targets[0]} and {dst}"
            )
        targets.append(dst)
    return Automaton(kind, list(states), list(alphabet), start, list(dict.fromkeys(accept)), delta)


def parse_word(text: str, alphabet: list[str]) -> list[str]:
    """Split an input string into symbols and validate them against the alphabet."""
    text = text.strip()
    if text in {"", *EPS_WORDS}:
        return []
    word = text.split() if any(c.isspace() for c in text) else list(text)
    unknown = [s for s in word if s not in alphabet]
    if unknown:
        raise InputError(f"symbol(s) not in alphabet {{{', '.join(alphabet)}}}: {', '.join(dict.fromkeys(unknown))}")
    return word


# ----------------------------------------------------------------------------- topic 7


def eps_closure(aut: Automaton, states: set[str] | frozenset[str]) -> frozenset[str]:
    """All states reachable from ``states`` using only epsilon edges (DFS)."""
    stack, seen = list(states), set(states)
    while stack:
        q = stack.pop()
        for t in aut.delta.get((q, None), []):
            if t not in seen:
                seen.add(t)
                stack.append(t)
    return frozenset(seen)


def move(aut: Automaton, states: frozenset[str], symbol: str) -> frozenset[str]:
    return frozenset(t for q in states for t in aut.delta.get((q, symbol), []))


def _order(aut: Automaton, states: frozenset[str] | set[str]) -> list[str]:
    rank = {q: i for i, q in enumerate(aut.states)}
    return sorted(states, key=lambda q: rank.get(q, len(rank)))


def simulate(aut: Automaton, word: list[str]) -> dict[str, Any]:
    """Run ``word`` and return every configuration.

    DFA: one active state; an undefined transition halts and rejects.
    NFA: the active set is epsilon-closed after every symbol; the word is
    accepted iff the final set meets the accepting states.
    """
    steps: list[dict[str, Any]] = []
    if aut.kind == "DFA":
        current = aut.start
        steps.append({"index": 0, "symbol": None, "active": [current], "note": f"start in {current}"})
        for i, symbol in enumerate(word, 1):
            targets = aut.delta.get((current, symbol))
            if not targets:
                steps.append({"index": i, "symbol": symbol, "active": [], "halted": True,
                              "note": f"δ({current}, {symbol}) is undefined: machine halts, string REJECTED"})
                return {"accepted": False, "steps": steps, "reason": f"no transition δ({current}, {symbol})"}
            nxt = targets[0]
            steps.append({"index": i, "symbol": symbol, "active": [nxt], "edges": [[current, symbol, nxt]],
                          "note": f"δ({current}, {symbol}) = {nxt}"})
            current = nxt
        ok = current in aut.accept
        return {"accepted": ok, "steps": steps,
                "reason": f"ended in {current}, which is {'' if ok else 'not '}accepting"}
    current_set = eps_closure(aut, {aut.start})
    steps.append({"index": 0, "symbol": None, "active": _order(aut, current_set),
                  "note": f"ε-closure({{{aut.start}}}) = {{{', '.join(_order(aut, current_set))}}}"})
    for i, symbol in enumerate(word, 1):
        moved = move(aut, current_set, symbol)
        closed = eps_closure(aut, moved)
        edges = [[q, symbol, t] for q in current_set for t in aut.delta.get((q, symbol), [])]
        note = (f"move({{{', '.join(_order(aut, current_set))}}}, {symbol}) = {{{', '.join(_order(aut, moved))}}}; "
                f"ε-closure = {{{', '.join(_order(aut, closed))}}}")
        current_set = closed
        steps.append({"index": i, "symbol": symbol, "active": _order(aut, closed), "edges": edges, "note": note})
        if not current_set:
            steps[-1]["note"] += "  (empty set: no computation path survives)"
            steps[-1]["halted"] = True
            return {"accepted": False, "steps": steps, "reason": "every computation path died"}
    hit = sorted(set(current_set) & set(aut.accept))
    return {"accepted": bool(hit), "steps": steps,
            "reason": f"final set contains accepting {', '.join(hit)}" if hit
            else "final set contains no accepting state"}


# ----------------------------------------------------------------------------- topic 4


class _Thompson:
    """Recursive-descent parser that builds the NFA and logs every construction.

    Grammar (lowest to highest precedence)::

        expr   := concat ('|' concat)*
        concat := factor factor*                 (juxtaposition)
        factor := atom ('*' | '+' | '?')*
        atom   := symbol | 'ε' | '#' | '(' expr ')'
    """

    def __init__(self, regex: str) -> None:
        self.src = regex
        self.tokens = [c for c in regex if not c.isspace()]
        if not self.tokens:
            raise InputError("empty regular expression (write ε for the empty string)")
        self.pos = 0
        self.n = 0
        self.edges: list[tuple[str, str | None, str]] = []
        self.steps: list[dict[str, Any]] = []
        self.symbols: list[str] = []

    def new(self) -> str:
        name = f"q{self.n}"
        self.n += 1
        return name

    def edge(self, s: str, a: str | None, t: str) -> None:
        self.edges.append((s, a, t))

    def log(self, rule: str, text: str, start: str, end: str, before: int) -> None:
        self.steps.append({"rule": rule, "text": text, "start": start, "end": end,
                           "edges_total": len(self.edges), "new_edges": [
                               [s, "ε" if a is None else a, t] for s, a, t in self.edges[before:]],
                           "states_total": self.n})

    def peek(self) -> str | None:
        return self.tokens[self.pos] if self.pos < len(self.tokens) else None

    def build(self) -> tuple[str, str]:
        frag = self.expr()
        if self.pos != len(self.tokens):
            c = self.tokens[self.pos]
            raise InputError(f"unexpected '{c}' at position {self.pos + 1}"
                             + (" (unbalanced ')')" if c == ")" else ""))
        return frag

    def expr(self) -> tuple[str, str]:
        start_pos = self.pos
        branches = [self.concat()]
        while self.peek() == "|":
            self.pos += 1
            branches.append(self.concat())
        if len(branches) == 1:
            return branches[0]
        before = len(self.edges)
        s, e = self.new(), self.new()
        for bs, be in branches:
            self.edge(s, None, bs)
            self.edge(be, None, e)
        self.log("union", "".join(self.tokens[start_pos:self.pos]), s, e, before)
        return s, e

    def concat(self) -> tuple[str, str]:
        start_pos = self.pos
        parts = []
        while (c := self.peek()) is not None and c not in "|)":
            parts.append(self.factor())
        if not parts:
            where = "start" if self.pos == 0 else f"position {self.pos + 1}"
            raise InputError(f"missing operand at {where} (empty side of '|' or '()')")
        if len(parts) == 1:
            return parts[0]
        before = len(self.edges)
        for (_, le), (rs, _) in zip(parts, parts[1:]):
            self.edge(le, None, rs)
        self.log("concatenation", "".join(self.tokens[start_pos:self.pos]), parts[0][0], parts[-1][1], before)
        return parts[0][0], parts[-1][1]

    def factor(self) -> tuple[str, str]:
        start_pos = self.pos
        fs, fe = self.atom()
        while (op := self.peek()) in ("*", "+", "?"):
            self.pos += 1
            before = len(self.edges)
            s, e = self.new(), self.new()
            self.edge(s, None, fs)
            self.edge(fe, None, e)
            if op in "*?":
                self.edge(s, None, e)
            if op in "*+":
                self.edge(fe, None, fs)
            rule = {"*": "Kleene star", "+": "one-or-more (r r*)", "?": "optional (r | ε)"}[op]
            self.log(rule, "".join(self.tokens[start_pos:self.pos]), s, e, before)
            fs, fe = s, e
        return fs, fe

    def atom(self) -> tuple[str, str]:
        c = self.peek()
        if c is None:
            raise InputError("regular expression ends unexpectedly")
        if c in "*+?":
            raise InputError(f"'{c}' at position {self.pos + 1} has nothing to repeat")
        if c == ")":
            raise InputError(f"unbalanced ')' at position {self.pos + 1}")
        if c == "(":
            self.pos += 1
            frag = self.expr()
            if self.peek() != ")":
                raise InputError("missing ')' (unbalanced parentheses)")
            self.pos += 1
            return frag
        self.pos += 1
        before = len(self.edges)
        s, e = self.new(), self.new()
        if c in "ε#":
            self.edge(s, None, e)
            self.log("epsilon", "ε", s, e, before)
        else:
            if not c.isalnum():
                raise InputError(f"'{c}' is not a valid symbol (use letters/digits; operators are | * + ? ( ))")
            self.edge(s, c, e)
            if c not in self.symbols:
                self.symbols.append(c)
            self.log("symbol", c, s, e, before)
        return s, e


def thompson(regex: str) -> dict[str, Any]:
    """Thompson's construction: one ε-NFA fragment per operator, logged in build order."""
    t = _Thompson(regex)
    start, end = t.build()
    delta: dict[tuple[str, str | None], list[str]] = {}
    for s, a, d in t.edges:
        delta.setdefault((s, a), []).append(d)
    aut = Automaton("NFA", [f"q{i}" for i in range(t.n)], sorted(t.symbols), start, [end], delta)
    return {"automaton": aut, "steps": t.steps}


# ----------------------------------------------------------------------------- topic 2


def _set_name(aut: Automaton, states: frozenset[str]) -> str:
    return "{" + ",".join(_order(aut, states)) + "}" if states else EMPTY


def subset_construction(nfa: Automaton) -> dict[str, Any]:
    """Determinize an (ε-)NFA with the subset construction.

    Each DFA state is the ε-closure of a set of NFA states.  The empty set is kept
    as an explicit (dead) DFA state when reached, so the DFA is total.
    """
    names: dict[frozenset[str], str] = {}

    def label(S: frozenset[str]) -> str:
        """DFA states are named A, B, C ... in discovery order (Dragon-book style); ∅ stays ∅."""
        if not S:
            return EMPTY
        k = sum(1 for x in names if x)
        return chr(ord("A") + k) if k < 26 else f"D{k}"

    start = eps_closure(nfa, {nfa.start})
    names[start] = label(start)
    queue = deque([start])
    delta: dict[tuple[str, str | None], list[str]] = {}
    steps: list[dict[str, Any]] = [{"kind": "start", "dstate": names[start], "note":
                                    f"start state {names[start]} = ε-closure({{{nfa.start}}}) = "
                                    f"{_set_name(nfa, start)}"}]
    rows: list[dict[str, Any]] = []
    while queue:
        T = queue.popleft()
        row = {"dstate": names[T], "subset": _set_name(nfa, T), "accepting": bool(T & set(nfa.accept)),
               "moves": {}}
        for a in nfa.alphabet:
            m = move(nfa, T, a)
            U = eps_closure(nfa, m)
            fresh = U not in names
            if fresh:
                names[U] = label(U)
                queue.append(U)
            delta[(names[T], a)] = [names[U]]
            row["moves"][a] = names[U]
            steps.append({"kind": "move", "dstate": names[T], "symbol": a, "target": names[U], "new": fresh,
                          "note": f"{names[T]}: move({_set_name(nfa, T)}, {a}) = {_set_name(nfa, m)};  "
                                  f"ε-closure = {_set_name(nfa, U)}"
                                  + (f"  → NEW DFA state {names[U]}" if fresh else f"  = existing {names[U]}")})
        rows.append(row)
    accept = [names[S] for S in names if S & set(nfa.accept)]
    dfa = Automaton("DFA", list(names.values()), list(nfa.alphabet), names[start], accept, delta)
    steps.append({"kind": "done", "note": f"no unmarked states left: DFA has {len(names)} states; accepting = "
                                          f"sets containing an NFA final state: {', '.join(accept) or 'none'}"})
    return {"automaton": dfa, "steps": steps, "table": rows,
            "subsets": {n: _set_name(nfa, S) for S, n in names.items()}}


# ----------------------------------------------------------------------------- topic 3


def reachable(aut: Automaton) -> list[str]:
    seen, queue = {aut.start}, deque([aut.start])
    while queue:
        q = queue.popleft()
        for (s, _a), ts in aut.delta.items():
            if s == q:
                for t in ts:
                    if t not in seen:
                        seen.add(t)
                        queue.append(t)
    return _order(aut, seen)


def complete(dfa: Automaton) -> tuple[Automaton, bool]:
    """Return a total copy of ``dfa`` with an explicit TRAP state if one is needed."""
    if dfa.is_total():
        return dfa, False
    trap = TRAP
    while trap in dfa.states:
        trap += "'"
    delta = {k: list(v) for k, v in dfa.delta.items()}
    for q in [*dfa.states, trap]:
        for a in dfa.alphabet:
            delta.setdefault((q, a), [trap])
    return Automaton("DFA", [*dfa.states, trap], list(dfa.alphabet), dfa.start, list(dfa.accept), delta), True


def minimize(dfa: Automaton) -> dict[str, Any]:
    """Minimize a DFA: drop unreachable states, totalize, then refine partitions.

    Partition refinement (Moore): start from {F, Q-F}; split a block whenever two
    of its states go, on some symbol, to different blocks; stop when a round
    makes no split.  The blocks are the Myhill-Nerode equivalence classes.
    """
    if dfa.kind != "DFA":
        raise InputError("minimization needs a DFA (convert the NFA first)")
    steps: list[dict[str, Any]] = []
    keep = reachable(dfa)
    removed = [q for q in dfa.states if q not in keep]
    delta = {k: v for k, v in dfa.delta.items() if k[0] in keep}
    work = Automaton("DFA", keep, list(dfa.alphabet), dfa.start, [q for q in dfa.accept if q in keep], delta)
    steps.append({"kind": "unreachable", "removed": removed,
                  "note": f"unreachable from {dfa.start}: {', '.join(removed)} (removed)" if removed
                  else "every state is reachable from the start state"})
    work, added = complete(work)
    if added:
        steps.append({"kind": "trap", "note": f"DFA was partial: added explicit trap state {work.states[-1]} "
                                              f"for the missing transitions"})
    F = [q for q in work.states if q in work.accept]
    NF = [q for q in work.states if q not in work.accept]
    blocks = [b for b in (F, NF) if b]
    steps.append({"kind": "round", "round": 0, "blocks": [list(b) for b in blocks],
                  "note": "P0: split into accepting and non-accepting states"})
    rnd = 0
    while True:
        rnd += 1
        index = {q: i for i, b in enumerate(blocks) for q in b}
        new_blocks: list[list[str]] = []
        splits: list[str] = []
        for b in blocks:
            groups: dict[tuple[int, ...], list[str]] = {}
            for q in b:
                sig = tuple(index[work.delta[(q, a)][0]] for a in work.alphabet)
                groups.setdefault(sig, []).append(q)
            if len(groups) > 1:
                splits.append("{" + ",".join(b) + "} → " + " | ".join("{" + ",".join(g) + "}" for g in groups.values()))
            new_blocks.extend(groups.values())
        if len(new_blocks) == len(blocks):
            steps.append({"kind": "round", "round": rnd, "blocks": [list(b) for b in blocks], "stable": True,
                          "note": f"P{rnd}: no block splits, partition is stable"})
            break
        blocks = new_blocks
        steps.append({"kind": "round", "round": rnd, "blocks": [list(b) for b in blocks],
                      "note": f"P{rnd}: " + ";  ".join(splits)})
    name = {q: ("{" + ",".join(b) + "}" if len(b) > 1 else b[0]) for b in blocks for q in b}
    mdelta = {}
    for b in blocks:
        for a in work.alphabet:
            mdelta[(name[b[0]], a)] = [name[work.delta[(b[0], a)][0]]]
    states = [name[b[0]] for b in blocks]
    order = {q: i for i, q in enumerate(work.states)}
    states.sort(key=lambda n: min(order[q] for b in blocks if name[b[0]] == n for q in b))
    mini = Automaton("DFA", states, list(work.alphabet), name[work.start],
                     list(dict.fromkeys(name[q] for q in work.accept)), mdelta)
    steps.append({"kind": "done", "note": f"minimal DFA: {len(dfa.states)} → {len(states)} states"})
    return {"automaton": mini, "steps": steps, "removed": removed, "trap_added": added}


# ----------------------------------------------------------------------------- topic 15


def closure(op: str, a: Automaton, b: Automaton | None) -> dict[str, Any]:
    """Union / intersection / difference by the product construction; complement by swap.

    Both inputs are DFAs.  They are first extended to the union alphabet and
    totalized (explicit TRAP), because complement and product are only correct on
    total DFAs.
    """
    op = op.lower()
    if op not in {"union", "intersection", "difference", "complement"}:
        raise InputError("operation must be union, intersection, difference or complement")
    for m in (a, b):
        if m is not None and m.kind != "DFA":
            raise InputError("closure operations need DFAs (convert NFAs first)")
    steps: list[dict[str, Any]] = []
    sigma = list(dict.fromkeys([*a.alphabet, *((b.alphabet) if b else [])]))

    def widen(m: Automaton, tag: str) -> Automaton:
        w = Automaton("DFA", list(m.states), sigma, m.start, list(m.accept), {k: list(v) for k, v in m.delta.items()})
        w, added = complete(w)
        if added:
            steps.append({"note": f"{tag}: added explicit trap state {w.states[-1]} to make it total over "
                                  f"{{{', '.join(sigma)}}}"})
        return w

    A = widen(a, "A")
    if op == "complement":
        acc = [q for q in A.states if q not in A.accept]
        steps.append({"note": f"complement: swap accepting and non-accepting states → F' = {{{', '.join(acc)}}}"})
        return {"automaton": Automaton("DFA", A.states, sigma, A.start, acc, A.delta), "steps": steps, "table": []}
    if b is None:
        raise InputError(f"{op} needs a second DFA B")
    B = widen(b, "B")
    rule = {"union": "p∈F_A or q∈F_B", "intersection": "p∈F_A and q∈F_B", "difference": "p∈F_A and q∉F_B"}[op]
    name = lambda p, q: f"({p},{q})"  # noqa: E731
    start = (A.start, B.start)
    seen, queue, rows, delta = {start}, deque([start]), [], {}
    order = [start]
    while queue:
        p, q = queue.popleft()
        row = {"state": name(p, q), "moves": {}}
        for s in sigma:
            nxt = (A.delta[(p, s)][0], B.delta[(q, s)][0])
            delta[(name(p, q), s)] = [name(*nxt)]
            row["moves"][s] = name(*nxt)
            if nxt not in seen:
                seen.add(nxt)
                order.append(nxt)
                queue.append(nxt)
        rows.append(row)
    fa, fb = set(A.accept), set(B.accept)
    test = {"union": lambda p, q: p in fa or q in fb, "intersection": lambda p, q: p in fa and q in fb,
            "difference": lambda p, q: p in fa and q not in fb}[op]
    accept = [name(p, q) for p, q in order if test(p, q)]
    for r, (p, q) in zip(rows, order):
        r["accepting"] = test(p, q)
    steps.append({"note": f"product construction from {name(*start)}: {len(order)} reachable pair states"})
    steps.append({"note": f"{op}: (p,q) is accepting iff {rule} → {', '.join(accept) or 'none'}"})
    return {"automaton": Automaton("DFA", [name(*s) for s in order], sigma, name(*start), accept, delta),
            "steps": steps, "table": rows}


# ----------------------------------------------------------------------------- cross-check


def to_library(aut: Automaton):
    """Convert to the independently tested ``saarthi.automata`` classes."""
    from saarthi.automata import DFA, NFA

    if aut.kind == "DFA":
        return DFA(states=aut.states, alphabet=aut.alphabet,
                   transitions={k: v[0] for k, v in aut.delta.items()},
                   initial_state=aut.start, accepting_states=aut.accept)
    return NFA(states=aut.states, alphabet=aut.alphabet, transitions=aut.delta,
               initial_state=aut.start, accepting_states=aut.accept)


def library_equivalent(x: Automaton, y: Automaton) -> bool:
    """Language equivalence decided by the separate ``saarthi.automata`` engine."""
    from saarthi.automata import are_equivalent

    def as_dfa(m: Automaton):
        lib = to_library(m)
        return lib if m.kind == "DFA" else lib.determinize()

    dx, dy = as_dfa(x), as_dfa(y)
    sigma = sorted(set(x.alphabet) | set(y.alphabet))
    if set(dx.alphabet) != set(sigma) or set(dy.alphabet) != set(sigma):
        widen = lambda d: type(d)(states=d.states, alphabet=sigma, transitions=dict(d.transitions),  # noqa: E731
                                  initial_state=d.initial_state, accepting_states=d.accepting_states)
        dx, dy = widen(dx), widen(dy)
    return are_equivalent(dx, dy)


def flight_fsm_text() -> str:
    """The deployed drone mission DFA (src/saarthi/autonomy/fsm.py) in simulator format."""
    from saarthi.autonomy.fsm import Event, FlightState, FlightStateMachine

    lines = [f"states: {' '.join(s.value for s in FlightState)}",
             f"alphabet: {' '.join(e.value for e in Event)}",
             "start: IDLE", "accept: COMPLETE",
             "# partial DFA: undefined state/event pairs are rejected (dispatch returns None)"]
    lines += [f"{s.value} {e.value} {t.value}" for (s, e), t in FlightStateMachine.TRANSITIONS.items()]
    lines.append("# dispatch(): unsafe_condition / timeout from any nonterminal state -> FAILSAFE")
    for s in FlightState:
        if s not in (FlightState.COMPLETE, FlightState.FAILSAFE):
            lines += [f"{s.value} {e.value} FAILSAFE" for e in (Event.UNSAFE_CONDITION, Event.TIMEOUT)]
    return "\n".join(lines)
