# Formal Flight Automaton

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

