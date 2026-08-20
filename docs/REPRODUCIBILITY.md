# PRAHARI reproducibility contract

PRAHARI treats provenance as part of a result, not as optional metadata. A training
or evaluation outcome is eligible for a research claim only when its manifest and
referenced artifacts validate.

## Run layout

Research runs use one directory per run:

```text
runs/<run_id>/
    manifest.json
    metrics.json
    telemetry.csv
    events.csv
    transitions.csv
```

Training runs additionally record the training configuration, reward components,
optimizer/PPO parameters, environment count, seed, curriculum, step count, checkpoint
hash, selection rule, runtime versions, and Git state. Checkpoints and ordinary run
directories are generated artifacts and are ignored by Git. Curated evidence may be
copied into a deliberately versioned publication-artifact area in a later phase.

The preserved v0.1 runner predates this directory contract and writes prefixed files
under `logs/`. PRAHARI integrations must not use that historical naming exception as
the research-result format.

## Manifest identity

Every manifest records at least:

- schema version, run ID, and timezone-aware UTC creation timestamp;
- Git commit and dirty-worktree flag;
- Isaac Sim, Isaac Lab, Python, Torch, CUDA, GPU, and driver identity;
- algorithm (`C`, `P`, `B`, `BS`, or an explicitly documented auxiliary baseline);
- scenario, deterministic seed, world, and denial schedule;
- sensor, weather, and shield configuration SHA-256 identities;
- checkpoint SHA-256 when a learned policy is evaluated;
- success/failure status and failure reason where applicable.

Mappings are encoded as sorted, whitespace-independent canonical JSON before hashing.
Files are hashed as bytes. Manifest writes are atomic within the destination directory
so an interrupted write does not leave a valid-looking partial JSON document.

## Determinism and fairness

- Algorithms compared in an ablation receive the same evaluation seeds, sensor
  traces, denial schedules, disturbance traces, world, initial conditions, and mission
  targets unless that factor is the explicit independent variable.
- P and B use matched network capacity and training budget wherever feasible. The
  direct B/BS ablation uses the same belief-policy checkpoint.
- Simulator ground truth is excluded from navigation-policy inputs and the fault
  injector. It remains available to the simulator, evaluator, metrics, and explicitly
  labeled debugging/visualization. Fault injection operates on typed measurements;
  during GNSS denial only the evaluator retains truth access outside simulation.
- The manifest denial schedule is the coalesced union of upstream GNSS denial/dropout
  and the injected fault plan. Canonical fault-plan JSON plus plan/configuration hashes
  remain run provenance even though the current manifest schema has no dedicated
  fault-plan hash field.
- Failed and `FAILSAFE` runs remain in aggregates. Checkpoints and seeds are not
  selected because a trajectory looks compelling.
- Development begins at 10 paired trials per condition. Final evaluation targets at
  least 30 paired trials per condition when computationally practical; any reduction
  must record the measured compute constraint.

## Baseline reproduction

Run the stages independently from the repository root:

```bat
scripts\check_environment.bat
scripts\run_v01_regression.bat pure
scripts\run_v01_regression.bat smoke
scripts\run_v01_regression.bat mission --run-id v01_regression
```

The smoke and full mission are separate integration runs by project policy. Use the
`all` stage only when the combined integration pipeline was explicitly requested.

## Evidence discipline

Formal verification claims are limited to properties proved over documented finite
abstractions under stated assumptions. Simulation and HIL runs are empirical. Real
HIL requires bytes to cross the physical Saarthi H7 interface; host-side mock tests do
not establish that claim. A result without a valid manifest cannot appear in final
figures, tables, statistics, or conclusions.
