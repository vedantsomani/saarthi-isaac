# Two course projects: demonstration and verification

| Project | Main question | Core implementation | Demonstration evidence |
|---|---|---|---|
| Automata: Saarthi/PRAHARI | How do finite machines govern mission progress and intervene on modeled unsafe actions? | Preserved flight FSM, DFA/NFA engine, Mealy outputs, safety monitor and runtime shield | Exhaustive dispatch audit, shortest witnesses, equivalent minimized DFA, paired shield counterexample |
| C: flight blackbox | How can a drone preserve recent telemetry around a fault with bounded RAM? | C11 ring buffer, trigger detection, post-event capture, CRC and explicit binary serialization | C assertions and benchmark, five software scenarios, fault captures, binary decoder and plots |

## One verification command

From the repository root in PowerShell:

```powershell
scripts\verify_projects.bat
```

On a host where Isaac Python lacks the pure-test dependencies but the existing
isolated environment is installed:

```powershell
$env:PROJECTS_PYTHON = "$PWD\.venv-blackbox\Scripts\python.exe"
scripts\verify_projects.bat
```

Unless `PROJECTS_PYTHON` is explicitly set, the launcher prefers the detected Isaac bundled Python, then the existing explicit
`.venv-blackbox` interpreter for simulator-free work. Set `PROJECTS_PYTHON` to an
explicit Python 3.12 executable if neither is installed. It never selects a global
Python from PATH. The environment needs the editable project, pytest, matplotlib,
and CPU PyTorch for the existing RL unit tests. The C build needs GCC/Clang C11;
`BLACKBOX_CC` selects the compiler. See the README setup commands.

Success prints `PROJECTS_PASS`. Outputs are kept in ignored
`logs/project_verification`:

- `verification.json`: overall status, per-stage checks, source SHA-256 hashes,
  generated artifact hashes, selected interpreter and test totals.
- `tests.xml`: machine-readable pure-test results.
- `c/`: C assertions and measured desktop benchmark output.
- `automata/flight_audit.md`: shortest witnesses for all named states and formal checks.
- `automata/flight_dfa.json`: validated total operational DFA, ready for reloading.
- `automata/flight_fsm.dot`: Graphviz diagram source; ignored-event self-loops are
  omitted visually and explicitly documented.
- `shield/`: matched shielded/unshielded traces and summaries.

The command exits nonzero on a failed stage or if source/configuration changes
during verification. Run it with a stable working tree. Reports bind to actual
file contents, including local changes; a Git commit is not required.

## Five-minute Automata presentation

1. Explain `Q`, the eleven-symbol alphabet, initial `IDLE`, accepting `COMPLETE`,
   and rejecting terminal `FAILSAFE` using [the formal specification](AUTOMATA.md).
2. Open the generated audit. Show all 110 state/event pairs checked against runtime
   dispatch and a shortest seven-event path to `COMPLETE`.
3. Explain the distinction between the partial mission protocol (invalid words
   reject) and operational execution (ignored events self-loop).
4. Show the avoidance loop `NAVIGATE -> AVOID_OBSTACLE -> NAVIGATE`. The shortest
   success witness omits avoidance because no obstacle event is required.
5. Compare shielded and unshielded counterexample summaries with identical
   scenario and action traces. Use the recorded collision/intervention counts.

The counterexample is a finite constant-velocity abstraction. A physical drone
demo is a separate integration run using [the professor demo guide](PROFESSOR_DEMO.md).
Pure verification does not start Isaac Sim or require GPU memory.

## Five-minute C presentation

```powershell
$env:BLACKBOX_PYTHON = "$PWD\.venv-blackbox\Scripts\python.exe"
scripts\blackbox.bat --scenario hard_impact
scripts\blackbox.bat --scenario normal --fault telemetry_dropout
```

Use the interpreter already selected for your project if the isolated environment
is absent. The launcher prefers Isaac bundled Python when installed.

1. Explain the 100 Hz recorder, 3,000-record history, up to five seconds of
   post-trigger capture and bounded 323,692-byte recorder on the measured desktop ABI.
2. Show the impact capture report, trigger marker and telemetry plots.
3. Show the watchdog capture: no fabricated samples fill the dropout.
4. Explain chronological ring export, the fixed-size little-endian BBX1 wire format,
   and CRC-16 checks for headers, samples and events.
5. Run the tests and show the C benchmark. Threshold regression tests include
   extreme finite values; decoder tests distinguish unavailable telemetry from
   malformed valid measurements.

Software scenarios are labeled synthetic. Desktop benchmark timings are not MCU
worst-case execution times. See [blackbox validation](BLACKBOX_VALIDATION.md) and
[embedded port boundaries](EMBEDDED_PORT.md) before making hardware claims.
