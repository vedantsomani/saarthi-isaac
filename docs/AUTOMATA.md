# PRAHARI automata engine and flight machine

## Generic engine

`src/saarthi/automata/` is simulator-independent and imports neither Isaac Lab nor
Omniverse. It provides:

- validated partial or total DFAs, deterministic execution traces, reachability,
  unreachable-state detection, and language-dead-state detection;
- epsilon-NFAs, epsilon closure, nondeterministic execution, and total subset
  construction;
- totalization, complement, union, intersection, difference, and reachable
  synchronous products over the union alphabet;
- reachable-state partition-refinement minimization;
- equivalence checking and a breadth-first shortest distinguishing word;
- output-producing Mealy machines;
- strict versioned serialization with tagged tuple/frozenset/generated-dead-state
  codecs and collision detection;
- executable DFA safety monitors and a greatest-fixed-point finite safety-game
  solver.

The in-memory representation accepts generic hashable states and symbols. `None` is
reserved as the NFA epsilon marker and therefore is not an alphabet symbol. The
default JSON codec supports finite scalars plus the tuple/frozenset states produced by
product, subset, completion, and minimization. Other application-specific values must
use explicit injective codecs. Operations that must choose a canonical order support
scalars, tuples, frozensets, bytes, enums, and frozen dataclasses; they reject opaque
objects with address- or hash-seed-dependent representations instead of producing a
non-reproducible witness or policy order.

Partial DFA semantics are deliberate: direct execution raises on an undefined
transition, while language membership treats the undefined path as rejection. All
language complement/product/equivalence/minimization operations totalize first, so
their formal language semantics do not silently flip missing transitions.

For a Mealy machine,

\[
\delta: Q \times \Sigma \rightarrow Q,
\qquad
\lambda: Q \times \Sigma \rightarrow \Lambda.
\]

The mission controller is output-producing in deployment because each accepted event
also selects mission/control behavior. It is therefore naturally modeled as a Mealy
machine. Its underlying transition structure can be analyzed as a DFA when outputs
are ignored.

The seeded property tests exercise randomly generated total DFAs and epsilon-NFAs in
addition to explicit edge cases. They compare construction results exhaustively over
bounded words and repeat witness ordering under different `PYTHONHASHSEED` values.

## Executable v0.1 flight automaton

### Reproducible operational audit

Run `scripts\verify_projects.bat` to audit the flight machine, demonstrate the
paired shield counterexample, build/test the C recorder, and run all pure tests.
The standalone audit is `scripts/audit_automata.py` with the selected project
Python and `src` on `PYTHONPATH`; it needs neither Kit nor the recorder library.

The audit exhausts all 110 state/event pairs against executable `dispatch`,
finds deterministic shortest reachability witnesses, checks absorbing terminal
states and failsafe routing, and verifies language equivalence after minimization.
It writes `flight_audit.md`, `flight_audit.json`, `flight_dfa.json`, and
`flight_fsm.dot` under `logs/project_verification/automata`.

This **operational DFA** makes ignored known events self-loops and terminal states
absorbing, matching runtime state evolution. It differs from the **partial
protocol DFA** below, in which an invalid event word is rejected. The operational
language includes ignored events before or after success. The report preserves
this distinction; minimization never replaces the deployed state names.
The audit proves discrete structural properties only, not physical safety or
eventual completion in the simulator.

The implemented mission controller is the deterministic finite automaton

\[
M=(Q,\Sigma,\delta,q_0,F)
\]

## States \(Q\)

\[
Q=\{\text{IDLE},\text{ARM},\text{TAKEOFF},\text{HOVER},\text{NAVIGATE},
\text{AVOID\_OBSTACLE},\text{RETURN\_HOME},\text{LAND},\text{COMPLETE},\text{FAILSAFE}\}
\]

Every element maps one-to-one to `FlightState` in `src/saarthi/autonomy/fsm.py`; states are executable, not display labels.

## Alphabet \(\Sigma\)

\[
\Sigma=\{\text{start},\text{system\_ready},\text{target\_altitude\_reached},\text{stable},
\text{obstacle\_detected},\text{path\_clear},\text{mission\_complete},
\text{home\_reached},\text{ground\_contact},\text{unsafe\_condition},\text{timeout}\}
\]

Events are generated from elapsed time, stability gates, waypoint completion, geometric proximity, landing state, or the safety monitor.

## Initial and accepting states

\[
q_0=\text{IDLE}
\]

\[
F=\{\text{COMPLETE}\}
\]

`FAILSAFE` is terminal but rejecting. Both terminal states are absorbing in the implementation: further events do not change them.

## Transition function \(\delta\)

| Current state | Event | Next state |
|---|---|---|
| IDLE | start | ARM |
| ARM | system_ready | TAKEOFF |
| TAKEOFF | target_altitude_reached | HOVER |
| HOVER | stable | NAVIGATE |
| NAVIGATE | obstacle_detected | AVOID_OBSTACLE |
| AVOID_OBSTACLE | path_clear | NAVIGATE |
| NAVIGATE | mission_complete | RETURN_HOME |
| RETURN_HOME | home_reached | LAND |
| LAND | ground_contact | COMPLETE |
| any nonterminal state | unsafe_condition | FAILSAFE |
| any nonterminal state | timeout | FAILSAFE |

For all other state/event pairs, \(\delta\) is undefined; `dispatch` returns `None`, records nothing, and preserves the current state. This explicit behavior is unit-tested.

## Determinism

For each \((q,\sigma)\), at most one next state exists. Obstacle avoidance returns to `NAVIGATE`, preserving the mission manager's current waypoint rather than advancing it. The completed sequence observed in acceptance runs is:

```text
IDLE --start--> ARM --system_ready--> TAKEOFF
TAKEOFF --target_altitude_reached--> HOVER --stable--> NAVIGATE
NAVIGATE --obstacle_detected--> AVOID_OBSTACLE --path_clear--> NAVIGATE
NAVIGATE --mission_complete--> RETURN_HOME --home_reached--> LAND
LAND --ground_contact--> COMPLETE
```

## Traceability

Every successful transition creates a `TransitionRecord` containing simulation timestamp, previous state, event, next state, position, and velocity. Records are written immediately to `<run_id>_transitions.csv`. The acceptance trace contains nine transitions, including the avoidance cycle, and terminates at `COMPLETE`.
