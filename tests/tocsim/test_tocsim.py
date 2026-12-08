"""CSET302 simulator test cases T01-T30 (IDs match the report's test table).

Each algorithm is checked against hand-worked expectations and, where possible,
cross-checked against the separately tested ``saarthi.automata`` engine.
"""

from itertools import product

import pytest

from saarthi.tocsim import core
from saarthi.tocsim.core import InputError, parse_automaton, parse_word
from saarthi.tocsim import server

EVEN_A = "states: e o\nalphabet: a b\nstart: e\naccept: e\ne a o\no a e\ne b e\no b o"
ENDS_01 = "states: p q r\nalphabet: 0 1\nstart: p\naccept: r\np 0 p\np 1 p\np 0 q\nq 1 r"
A_STAR_B_STAR = "states: 0 1\nalphabet: a b\nstart: 0\naccept: 1\n0 a 0\n0 eps 1\n1 b 1"
PARTIAL_AB = "states: s t\nalphabet: a b\nstart: s\naccept: s\ns a t\nt b s"
REDUNDANT = ("states: A B C D E F G\nalphabet: 0 1\nstart: A\naccept: C\nA 0 B\nA 1 F\nB 0 G\nB 1 C\n"
             "C 0 A\nC 1 C\nD 0 C\nD 1 G\nE 0 B\nE 1 F\nF 0 C\nF 1 G\nG 0 G\nG 1 E")


def words(alphabet, n):
    for k in range(n + 1):
        yield from (list(w) for w in product(alphabet, repeat=k))


def run(text, kind, w):
    return core.simulate(parse_automaton(text, kind), parse_word(w, parse_automaton(text, kind).alphabet))


# ---------------------------------------------------------------- topic 7: string processing
def test_T01_dfa_accepts():
    assert run(EVEN_A, "DFA", "baab")["accepted"]


def test_T02_dfa_rejects():
    r = run(EVEN_A, "DFA", "ab")
    assert not r["accepted"] and "not accepting" in r["reason"]


def test_T03_unknown_symbol_is_validation_error():
    with pytest.raises(InputError, match="not in alphabet"):
        parse_word("abc", ["a", "b"])


def test_T04_empty_string_depends_on_start_state():
    assert run(EVEN_A, "DFA", "")["accepted"]          # start e is accepting
    assert not run(ENDS_01, "NFA", "ε")["accepted"]    # start p is not


def test_T05_missing_transition_halts_and_rejects():
    r = run(PARTIAL_AB, "DFA", "aa")
    assert not r["accepted"] and r["steps"][-1].get("halted") and "δ(t, a)" in r["reason"]


def test_T06_nfa_and_epsilon_nfa_runs():
    assert run(ENDS_01, "NFA", "1101")["accepted"] and not run(ENDS_01, "NFA", "110")["accepted"]
    assert run(A_STAR_B_STAR, "NFA", "aabbb")["accepted"] and not run(A_STAR_B_STAR, "NFA", "ba")["accepted"]


def test_T07_drone_mission_fsm():
    text = core.flight_fsm_text()
    ok = "start system_ready target_altitude_reached stable obstacle_detected path_clear mission_complete home_reached ground_contact"
    assert run(text, "DFA", ok)["accepted"]
    assert not run(text, "DFA", "start system_ready timeout")["accepted"]     # FAILSAFE is rejecting
    assert not run(text, "DFA", "start stable")["accepted"]                  # undefined: rejected


# ---------------------------------------------------------------- topic 4: Thompson
@pytest.mark.parametrize("regex,yes,no", [
    ("(a|b)*abb", ["abb", "aabb", "babb"], ["", "ab", "abba"]),
    ("a(b|c)*", ["a", "abcb"], ["", "b", "ba"]),
    ("(ab)+", ["ab", "abab"], ["", "a", "aba"]),
    ("a?b*", ["", "a", "bbb", "abb"], ["aa", "ba"]),
    ("ε", [""], []),
])
def test_T08_thompson_language(regex, yes, no):
    nfa = core.thompson(regex)["automaton"]
    for w in yes:
        assert core.simulate(nfa, list(w))["accepted"], w
    for w in no:
        assert not core.simulate(nfa, list(w))["accepted"], w


def test_T09_thompson_sizes_are_textbook():
    # one symbol: 2 states 1 edge; union adds 2 states 4 ε-edges; star adds 2 states 4 ε-edges
    assert len(core.thompson("a")["automaton"].states) == 2
    r = core.thompson("(a|b)*")
    assert len(r["automaton"].states) == 8 and [s["rule"] for s in r["steps"]] == ["symbol", "symbol", "union", "Kleene star"]


@pytest.mark.parametrize("bad", ["", "(a|b", "a)", "a||b", "*a", "()", "a&b"])
def test_T10_thompson_invalid(bad):
    with pytest.raises(InputError):
        core.thompson(bad)


# ---------------------------------------------------------------- topic 2: subset construction
def test_T11_subset_textbook_regex_gives_5_states():
    nfa = core.thompson("(a|b)*abb")["automaton"]
    dfa = core.subset_construction(nfa)["automaton"]
    assert len(dfa.states) == 5 and dfa.start == "A" and dfa.is_total()


def test_T12_subset_equivalent_on_all_short_words():
    for text in (ENDS_01, A_STAR_B_STAR):
        nfa = parse_automaton(text, "NFA")
        dfa = core.subset_construction(nfa)["automaton"]
        for w in words(nfa.alphabet, 6):
            assert core.simulate(nfa, w)["accepted"] == core.simulate(dfa, w)["accepted"], w
        assert core.library_equivalent(nfa, dfa)


def test_T13_subset_keeps_empty_set_state():
    dfa = core.subset_construction(parse_automaton(ENDS_01, "NFA"))["automaton"]
    assert core.EMPTY not in dfa.states  # p loops on both symbols: ∅ never reached
    dfa2 = core.subset_construction(parse_automaton("states: 0 1\nalphabet: a b\nstart: 0\naccept: 1\n0 a 1", "NFA"))["automaton"]
    assert core.EMPTY in dfa2.states and dfa2.is_total()


def test_T14_dfa_rejects_epsilon_and_nondeterminism():
    with pytest.raises(InputError, match="epsilon"):
        parse_automaton(A_STAR_B_STAR, "DFA")
    with pytest.raises(InputError, match="not deterministic"):
        parse_automaton("states: 1 2\nalphabet: a\nstart: 1\naccept: 2\n1 a 1\n1 a 2", "DFA")


# ---------------------------------------------------------------- topic 3: minimization
def test_T15_minimize_removes_unreachable_and_merges():
    r = core.minimize(parse_automaton(REDUNDANT, "DFA"))
    assert r["removed"] == ["D"]
    assert len(r["automaton"].states) == 5          # {A,E} and {B,H}-style merges: 7 -> 5
    assert core.library_equivalent(parse_automaton(REDUNDANT, "DFA"), r["automaton"])


def test_T16_minimize_partial_adds_trap():
    r = core.minimize(parse_automaton(PARTIAL_AB, "DFA"))
    assert r["trap_added"] and len(r["automaton"].states) == 3


def test_T17_already_minimal_and_all_equivalent():
    assert len(core.minimize(parse_automaton(EVEN_A, "DFA"))["automaton"].states) == 2
    one = core.minimize(parse_automaton("states: x y z\nalphabet: a\nstart: x\naccept: x y z\nx a y\ny a z\nz a x", "DFA"))
    assert len(one["automaton"].states) == 1


def test_T18_minimize_matches_library_state_count():
    from saarthi.automata import minimize as lib_min
    for text in (REDUNDANT, EVEN_A, PARTIAL_AB):
        dfa = parse_automaton(text, "DFA")
        ours = core.minimize(dfa)["automaton"]
        assert len(ours.states) == len(lib_min(core.to_library(core.complete(dfa)[0])).states)


def test_T19_minimize_needs_dfa():
    with pytest.raises(InputError):
        core.minimize(parse_automaton(ENDS_01, "NFA"))


# ---------------------------------------------------------------- topic 15: closure
B_ODD_B = "states: r0 r1\nalphabet: a b\nstart: r0\naccept: r1\nr0 b r1\nr1 b r0\nr0 a r0\nr1 a r1"


@pytest.mark.parametrize("op,rule", [
    ("union", lambda x, y: x or y), ("intersection", lambda x, y: x and y), ("difference", lambda x, y: x and not y)])
def test_T20_product_operations(op, rule):
    A, B = parse_automaton(EVEN_A, "DFA"), parse_automaton(B_ODD_B, "DFA")
    res = core.closure(op, A, B)["automaton"]
    for w in words(["a", "b"], 6):
        assert core.simulate(res, w)["accepted"] == rule(core.simulate(A, w)["accepted"], core.simulate(B, w)["accepted"])


def test_T21_complement_of_partial_dfa_uses_trap():
    A = parse_automaton(PARTIAL_AB, "DFA")
    res = core.closure("complement", A, None)
    assert "TRAP" in res["automaton"].states
    for w in words(["a", "b"], 5):
        assert core.simulate(res["automaton"], w)["accepted"] != core.simulate(A, w)["accepted"]


def test_T22_different_alphabets_are_merged():
    A = parse_automaton("states: s t\nalphabet: a\nstart: s\naccept: t\ns a t", "DFA")
    B = parse_automaton("states: u v\nalphabet: b\nstart: u\naccept: u\nu b v\nv b u", "DFA")
    res = core.closure("union", A, B)["automaton"]
    assert set(res.alphabet) == {"a", "b"}
    assert core.simulate(res, ["a"])["accepted"] and core.simulate(res, [])["accepted"]
    assert not core.simulate(res, ["b"])["accepted"]


def test_T23_closure_invalid():
    with pytest.raises(InputError):
        core.closure("xor", parse_automaton(EVEN_A, "DFA"), None)
    with pytest.raises(InputError):
        core.closure("union", parse_automaton(EVEN_A, "DFA"), None)


# ---------------------------------------------------------------- input validation + API
@pytest.mark.parametrize("text,msg", [
    ("alphabet: a\nstart: q", "missing 'states:'"),
    ("states: a\nalphabet: x\nstart: b", "start state 'b'"),
    ("states: a\nalphabet: x\nstart: a\naccept: z", "accepting state 'z'"),
    ("states: a\nalphabet: x\nstart: a\na x b", "unknown state 'b'"),
    ("states: a\nalphabet: x\nstart: a\na y a", "not in the alphabet"),
    ("states: a a\nalphabet: x\nstart: a", "duplicate"),
    ("states: a\nalphabet: eps\nstart: a", "reserved"),
    ("states: a\nalphabet: x\nstart: a\na x", "3 parts"),
])
def test_T24_malformed_definitions(text, msg):
    with pytest.raises(InputError, match=msg):
        parse_automaton(text, "DFA")


def test_T25_api_round_trip_and_cross_check():
    t = server.op_thompson({"regex": "(a|b)*abb"})
    d = server.op_subset({"text": t["automaton"]["text"]})
    m = server.op_minimize({"text": d["automaton"]["text"]})
    assert d["verified"]["ok"] and m["verified"]["ok"] and len(m["automaton"]["states"]) == 4
    for op in ("union", "intersection", "difference", "complement"):
        assert server.op_closure({"op": op, "a": EVEN_A, "b": B_ODD_B})["verified"]["ok"]
    runs = server.op_simulate({"text": EVEN_A, "kind": "DFA", "words": ["aa", "abc"]})["runs"]
    assert runs[0]["accepted"] and "error" in runs[1]
