# Contributing to Saarthi / PRAHARI

Thanks for helping. The project is licensed under [Apache-2.0](LICENSE); by sending a
contribution you agree it is offered under the same licence.

## You do not need a GPU to contribute

Almost everything is testable without Isaac Sim: the finite-state machine and its
audit, controller, estimator, sensors, shield, planner, inspection logic, metrics,
the C flight recorder and the visual-overlay math.

```powershell
python -m venv .venv-blackbox
.venv-blackbox\Scripts\python.exe -m pip install -e ".[blackbox,visuals]"
.venv-blackbox\Scripts\python.exe -m pip install torch==2.10.0 --index-url https://download.pytorch.org/whl/cpu
.venv-blackbox\Scripts\python.exe -m pytest -q          # about 75 s, 500+ tests
scripts\verify_projects.bat                              # tests + automata audit + C build
```

On Linux or macOS, run `python scripts/verify_projects.py` with `PYTHONPATH=src`
(this is what CI does; see `.github/workflows/pure-verification.yml`).

The simulator demo needs Windows, an NVIDIA GPU (8 GB is the target) and Isaac Sim 6.x
with Isaac Lab 3.0; see the README. Treat simulator runs as separate integration checks.

## Ground rules (they exist for the Automata coursework and for reproducibility)

- **Keep FSM state and event names unchanged.** They are part of the graded Automata
  deliverable. If you must change the table, update `docs/AUTOMATA.md` and the audit.
- **Use SI units internally** (metres, seconds, newtons, radians).
- **Keep the demo deterministic, single-drone and light** enough for an 8 GB laptop GPU.
- **Pure logic goes in simulator-free modules** with unit tests. Keep `omni`, `carb` and
  `isaaclab` imports inside the thin `saarthi/sim` adapters.
- **Never commit** Isaac assets, caches, trained models, build output or generated logs.
  `.gitignore` already covers `logs/`, `external/`, `blackbox/build/`, `*.pt`.
- Keep smoke runs and full-mission acceptance runs separate and clearly labelled.
- State claim boundaries honestly (see `docs/LIMITATIONS.md`): simulation is not
  hardware evidence.

## Making a change

1. Open an issue or comment on one first for anything larger than a small fix.
2. Branch from `main`; keep commits focused, with a message that says why.
3. Add or update tests; run the pure suite before opening the pull request.
4. In the pull request, say what you ran (pure suite, and simulator run if relevant)
   and what you did not.

## Good first contributions

- A new inspection anomaly type and its detector thresholds (`saarthi/inspection`).
- Another shield property with a paired counterexample (`saarthi/shield`, `docs/SHIELD.md`).
- A second scenario (wind-heavy, low battery) behind a `--scenario` flag.
- Camera smoothing and chase/FPV modes in `saarthi/sim`.
- Hardware-in-the-loop work toward a real flight controller (`docs/HIL.md`).

## Reporting problems

Open an issue with the command you ran, the Isaac Sim and driver versions, your GPU,
and the console output. For simulator crashes include any `[PHYSICS] simulation view
lost ...` line.
