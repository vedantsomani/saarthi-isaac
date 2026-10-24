# Factory patrol: one session, operator takeover, live Theory of Computation

`scripts/run_factory_patrol.bat` flies the single Crazyflie around the old-factory
courtyard route (WP2, WP3, WP4) **lap after lap inside one Isaac window**. It does
not restart Kit between laps, unlike `run_factory_loop.bat`. Each lap is one run
of the preserved flight FSM (`IDLE … COMPLETE`). After landing, the drone stays
on the pad for `--lap-pause` seconds, then a fresh FSM starts the next lap.

```powershell
# Visible patrol until the window is closed
scripts\run_factory_patrol.bat

# Bounded runs
scripts\run_factory_patrol.bat --laps 5
scripts\run_factory_patrol.bat --max-minutes 10

# Deterministic scripted takeover in lap 2 (useful for a hands-free demo)
scripts\run_factory_patrol.bat --laps 3 --demo-takeover 2

# Unattended check (headless needs --laps or --max-minutes)
scripts\run_factory_patrol.bat --headless --laps 2 --demo-takeover 2 --no-real-time
```

To stop after the current lap, press **STOP AFTER LAP** or create the `STOP`
file printed at startup. Closing the window ends the session immediately and
marks the open lap `interrupted`.

## Manual control

Two PRAHARI windows open next to the viewport:

- **Factory Patrol**: flight state, controls and status.
- **Theory of Computation**: the live automata.

| Key / button | Effect |
|---|---|
| `M` / TAKE CONTROL | `SET_MODE(HOLD)` then `SET_MODE(MANUAL)` |
| `W A S D` | move the setpoint ±x / ±y at 0.6 m/s while held |
| `X` / `Z` | climb / descend at 0.35 m/s while held |
| `3` / RESUME AUTO | hand back; the autopilot continues the same lap |
| `2`, `H` / HOLD, `Space` | hold the current position |
| `1` / MANUAL | raw MANUAL request: **rejected from AUTO** by the mode contract |
| `R` / RETURN HOME | operator RTL (`mission_complete` from NAVIGATE) |
| `L` / LAND | only during RETURN_HOME or LAND |
| `C` / CAMERA | toggle overview ↔ chase camera |

The operator moves a **position setpoint**; the geometric controller still flies
the vehicle through PhysX and never writes its pose. The setpoint is clamped to a
courtyard box (x ∈ [−3, 7] m, y ∈ [−3, 5] m, z ∈ [0.5, 4] m). It is also pushed
out of each obstacle's keep-out cylinder (radius + 0.30 m) and kept within 0.8 m
of the vehicle. The panel shows `CLAMP_GEOFENCE` or `CLAMP_OBSTACLE` when this
happens. This is a setpoint clamp, not a physical safety guarantee. While the
operator holds authority, the autonomous state timeout is paused and the FSM
does not advance. The flight envelope check still applies, so overspeed or
excessive tilt still trips `FAILSAFE`.

The autopilot owns `ARM`, `TAKEOFF` and `DISARM` for each lap. Operator requests
for those, and for GNSS or gust injection, are recorded as `SUPERVISOR_REJECTED`.

## Theory of Computation panel

Every line is computed from the executable machines in
`src/saarthi/autonomy/toc.py`:

| Topic | What is shown live |
|---|---|
| DFA | `M = (Q, Σ, δ, IDLE, {COMPLETE})` state strip (current, visited, unvisited), the last `δ(q, a) = q'`, and the lap word `w` |
| Regular expression | `start system_ready target_altitude_reached stable (obstacle_detected path_clear)* mission_complete home_reached ground_contact` |
| ε-NFA simulation | Thompson ε-NFA run on `w`: active-set size, `w ∈ L` / `w ∈ Prefix(L)` / rejected, the regex symbol just read in `[brackets]`, expected next symbols |
| Kleene's theorem | regex → Thompson ε-NFA (20 states, 12 ε-edges) → subset-construction DFA (11 states) → minimal DFA (10 Myhill–Nerode classes), checked equal to the deployed FSM's language by a product search for a distinguishing word |
| Pumping lemma | For each accepted lap, splits `w = x y z` at the first repeated DFA state (`y = obstacle_detected path_clear` at `NAVIGATE`) and checks `x yⁱ z ∈ L` for i = 0..3 |
| Kleene star | The patrol session word is run on an NFA for `L(M)*`: laps accepted, and whether the session is in `L(M)*` |
| Mealy machine | The command authority (`FlightCommandAPI`) enumerated over 7 modes × 16 commands into a total Mealy machine. Every live command shows `λ(mode, command) = output` and is checked for conformance with the real API |
| Chomsky hierarchy | Both languages are Type-3 (regular); a finite monitor suffices |

Try `1` while the patrol is in AUTO: the panel shows
`λ(AUTO, SET_MODE(MANUAL)) = MODE_REJECTED`. That is why TAKE CONTROL goes
through HOLD.

The "strict" FSM used for the language view is the deployed transition table
where undefined moves reject. The runtime itself ignores such events (see
`AUTOMATA.md`). FSM state and event names are unchanged.

## Logs

Each session writes to `logs/factory_patrol/<run_id>/` (ignored by Git):

| File | Contents |
|---|---|
| `telemetry.csv` | 20 Hz: lap, FSM state, control mode, pose, velocity, attitude, setpoint, obstacle distance, envelope decision, held keys, NFA active-set size, prefix membership, motor commands |
| `transitions.csv` | every FSM transition with its lap |
| `commands.csv` | every command: source, Mealy input symbol, mode before/after, output, reason, conformance |
| `laps.jsonl` | one line per finished lap: word, accepted, pumping witness, waypoints, avoidances, manual/hold seconds, clamps, collisions |
| `summary.json` | rewritten after every lap and at the end |
| `toc_report.json` | Kleene pipeline facts, per-lap words, star membership, full Mealy table |
| `manifest.json` | SHA-256 of every artifact and the factory USD |

Checked run (`--headless --laps 2 --demo-takeover 2 --no-real-time`, 2026-10-15):

- Both laps were accepted, with no collisions, and the session word is in `L(M)*`.
- Lap 1 reproduced the accepted factory-loop word and timing.
- In lap 2 the operator took over after WP2, climbed 0.39 m and moved 0.6 m along +y in MANUAL, then resumed AUTO and finished the route.
- `λ(AUTO, SET_MODE(MANUAL)) = MODE_REJECTED` was observed.
- All 18 commands conformed to the Mealy model.
- Peak GPU memory was 4.2 GB.

The exit code is 0 only if at least one lap finished, every finished lap was
accepted, there were no collisions, and every command matched the Mealy model.
