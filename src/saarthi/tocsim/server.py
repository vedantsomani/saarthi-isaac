"""Local web server for the CSET302 automata simulator (Python standard library only).

``GET /`` serves the single-page UI; ``POST /api/<operation>`` takes JSON and
returns JSON.  Every result that has an equivalent in the independently tested
``saarthi.automata`` engine is cross-checked and the verdict is returned as
``verified`` so the UI can show it.
"""

from __future__ import annotations

import json
import sys
import threading
import webbrowser
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from typing import Any, Callable

from . import core
from .core import InputError, parse_automaton, parse_word

PAGE = Path(__file__).with_name("index.html")


def _verify(fn: Callable[[], bool]) -> dict[str, Any]:
    try:
        return {"ok": bool(fn()), "by": "saarthi.automata (independent engine)"}
    except Exception as exc:  # the check is evidence, never a reason to fail the request
        return {"ok": None, "by": "saarthi.automata", "error": str(exc)}


def _sample_words(aut: core.Automaton, limit: int = 4) -> list[str]:
    """Shortest words in lexicographic order, for spot-checking two machines agree."""
    words, frontier = [""], [""]
    sep = " " if any(len(a) > 1 for a in aut.alphabet) else ""
    for _ in range(limit):
        frontier = [w + (sep if w and sep else "") + a for w in frontier for a in aut.alphabet][:200]
        words += frontier
    return words[:300]


def op_thompson(req: dict[str, Any]) -> dict[str, Any]:
    res = core.thompson(req.get("regex", ""))
    aut = res["automaton"]
    return {"automaton": aut.to_json(), "steps": res["steps"]}


def op_subset(req: dict[str, Any]) -> dict[str, Any]:
    nfa = parse_automaton(req.get("text", ""), "NFA")
    res = core.subset_construction(nfa)
    dfa = res["automaton"]
    return {"input": nfa.to_json(), "automaton": dfa.to_json(), "steps": res["steps"], "table": res["table"],
            "subsets": res["subsets"], "verified": _verify(lambda: core.library_equivalent(nfa, dfa))}


def op_minimize(req: dict[str, Any]) -> dict[str, Any]:
    dfa = parse_automaton(req.get("text", ""), "DFA")
    res = core.minimize(dfa)
    mini = res["automaton"]

    def check() -> bool:
        from saarthi.automata import minimize as lib_min
        same = core.library_equivalent(dfa, mini)
        lib_states = len(lib_min(core.to_library(core.complete(dfa)[0])).states)
        return same and lib_states == len(mini.states)

    return {"input": dfa.to_json(), "automaton": mini.to_json(), "steps": res["steps"],
            "removed": res["removed"], "trap_added": res["trap_added"], "verified": _verify(check)}


def op_simulate(req: dict[str, Any]) -> dict[str, Any]:
    aut = parse_automaton(req.get("text", ""), req.get("kind", "DFA"))
    out: dict[str, Any] = {"input": aut.to_json(), "runs": []}
    for raw in req.get("words", []):
        try:
            word = parse_word(raw, aut.alphabet)
        except InputError as exc:
            out["runs"].append({"word": raw, "error": str(exc)})
            continue
        res = core.simulate(aut, word)
        lib = _verify(lambda: core.to_library(aut).accepts(word) == res["accepted"])
        out["runs"].append({"word": raw, "symbols": word, **res, "verified": lib})
    return out


def op_closure(req: dict[str, Any]) -> dict[str, Any]:
    op = req.get("op", "union")
    a = parse_automaton(req.get("a", ""), "DFA")
    b = None if op == "complement" else parse_automaton(req.get("b", ""), "DFA")
    res = core.closure(op, a, b)
    result = res["automaton"]

    def check() -> bool:
        from saarthi.automata import complement, difference, intersection, union
        lib_a, lib_b = core.to_library(a), core.to_library(b) if b else None
        lib = {"union": union, "intersection": intersection, "difference": difference}.get(op)
        expected = complement(lib_a) if op == "complement" else lib(lib_a, lib_b)
        for w in _sample_words(result):
            word = parse_word(w, result.alphabet)
            if expected.accepts(word) != core.simulate(result, word)["accepted"]:
                return False
        return True

    return {"inputs": [a.to_json(), b.to_json() if b else None], "automaton": result.to_json(),
            "steps": res["steps"], "table": res["table"], "verified": _verify(check)}


def op_presets(_req: dict[str, Any]) -> dict[str, Any]:
    try:
        flight = core.flight_fsm_text()
    except Exception as exc:  # pragma: no cover - only if the drone package is missing
        flight = f"# drone FSM unavailable: {exc}"
    return {"flight": flight}


OPS: dict[str, Callable[[dict[str, Any]], dict[str, Any]]] = {
    "thompson": op_thompson, "subset": op_subset, "minimize": op_minimize,
    "simulate": op_simulate, "closure": op_closure, "presets": op_presets,
}


class Handler(BaseHTTPRequestHandler):
    def _send(self, code: int, body: bytes, ctype: str) -> None:
        self.send_response(code)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self) -> None:  # noqa: N802
        if self.path.split("?", 1)[0] in ("/", "/index.html"):
            self._send(200, PAGE.read_bytes(), "text/html; charset=utf-8")
        else:
            self._send(404, b"not found", "text/plain")

    def do_POST(self) -> None:  # noqa: N802
        name = self.path.removeprefix("/api/")
        fn = OPS.get(name)
        if fn is None:
            self._send(404, b'{"error":"unknown operation"}', "application/json")
            return
        try:
            req = json.loads(self.rfile.read(int(self.headers.get("Content-Length", 0))) or b"{}")
            body, code = fn(req), 200
        except InputError as exc:
            body, code = {"error": str(exc)}, 200
        except Exception as exc:  # report, never crash the demo
            body, code = {"error": f"internal error: {type(exc).__name__}: {exc}"}, 200
        self._send(code, json.dumps(body, ensure_ascii=False).encode("utf-8"), "application/json; charset=utf-8")

    def log_message(self, fmt: str, *args: Any) -> None:
        sys.stderr.write("[tocsim] " + fmt % args + "\n")


def main(argv: list[str] | None = None) -> int:
    import argparse

    p = argparse.ArgumentParser(description="CSET302 automata simulator (local web UI)")
    p.add_argument("--port", type=int, default=8765)
    p.add_argument("--no-browser", action="store_true")
    a = p.parse_args(argv)
    server = ThreadingHTTPServer(("127.0.0.1", a.port), Handler)
    url = f"http://127.0.0.1:{a.port}/"
    print(f"Automata simulator running at {url}  (Ctrl+C to stop)")
    if not a.no_browser:
        threading.Timer(0.6, lambda: webbrowser.open(url)).start()
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
