# Phase 21 final evaluation

## Claim status

The current implementation produced a 30-seed matrix and publication bundle,
but Phase 22 review found hard validity failures. The bundle at
`logs/final_evaluation/final_466f5ab` is retained as a negative surrogate dataset,
not accepted final research evidence.
The main worktree could not create `.git/index.lock` under the managed
filesystem, so this local snapshot is the authoritative clean-commit provenance
until Git metadata becomes writable.

The measured surrogate result is negative for broad autonomy claims: six of 1,680 S0-S13
trials succeeded (all P, seed 35, in S1/S2/S3/S11/S12/S13). C, B, and BS had no
successes. Mission-success rates were C=0.000, P=0.0143, B=0.000, BS=0.000;
safety-violation rates were C=1.000, P=0.8952, B=1.000, BS=1.000. Paired
B-minus-P terminal error was +0.213401 m (95% CI [0.152737, 0.274066]); paired
BS-minus-B safety violation was exactly 0. No superiority claim is made.

For S0-S13, `safety_violation` is the operational terminal outcome
`collision OR boundary` emitted by the lightweight evaluation core. It is not a
count of executed P1-P8 shield-property violations; those property decisions
are evaluated separately in the shield/counterexample and S16 evidence. Likewise,
the lightweight core carries a deterministic belief-variance state for the
ablation, while Phase 5 estimator mathematics is covered by its own tests and
the S16 integration boundary. These are explicit model boundaries, not hidden
claims of full-estimator or formal-shield equivalence.

The generator never contains result constants. It reads per-trial artifacts,
recomputes statistics including failures, writes the exact source rows behind
each figure, and records SHA-256 hashes for inputs and outputs. A missing trial,
duplicate seed, dirty final batch, stale source hash, altered manifest, unmatched
checkpoint, malformed telemetry schema, non-finite number, or incomplete
S0-S16 specialized evidence makes the command fail before creating plots.

## Frozen protocol

S0-S13 use algorithms C/P/B/BS in that order and paired seeds 29-58. Each of
the 1,680 trials runs in the Kit-free Phase 8 evaluation core and writes:

- `manifest.json`
- `metrics.json`
- `telemetry.csv`
- `events.csv`
- `transitions.csv`

The final runner compiles each scenario into an exact half-open denial
schedule. S11 has four explicit intermittent windows totaling 8 s. S13 exposes
the scheduled recovery interval. Recovery time is measured against the last
pre-denial covariance trace and is explicitly right-censored when the threshold
is not reached. Failed missions retain their episode duration with
`time_to_goal_censored=1`; they are never reported as successful completion
times.

S14 is supplied by the matched deterministic finite-abstraction counterexample,
S15 by the infrastructure inspection report, and S16 by the full Bennett
professor acceptance. Their documented abstraction and provenance boundaries
remain in the limitations table; they are not silently translated into the
lightweight core.

## Exact commands

Run only from a clean commit, using the bundled Isaac Python through the batch
launcher:

```powershell
.\scripts\run_experiments.bat `
  --evidence-tier final `
  --algorithms C P B BS `
  --scenarios S0 S1 S2 S3 S4 S5 S6 S7 S8 S9 S10 S11 S12 S13 `
  --seeds 29 30 31 32 33 34 35 36 37 38 39 40 41 42 43 44 45 46 47 48 49 50 51 52 53 54 55 56 57 58 `
  --output logs\experiments\final_matrix

& 'C:\isaacsim\kit\python\python.exe' scripts\run_information_experiment.py `
  --evidence-tier final `
  --algorithms C P B BS `
  --seeds 29 30 31 32 33 34 35 36 37 38 39 40 41 42 43 44 45 46 47 48 49 50 51 52 53 54 55 56 57 58 `
  --output logs\experiments\information_matrix_final.json

& 'C:\isaacsim\kit\python\python.exe' scripts\final_evaluation.py `
  --matrix-directory logs\experiments\final_matrix `
  --information logs\experiments\information_matrix_final.json `
  --counterexample-directory logs\phase3_counterexample `
  --inspection-report logs\inspection\phase17_20260829_final\inspection_report.json `
  --professor-summary logs\professor_demo\phase20_windowed_acceptance_final\summary.json `
  --output logs\final_evaluation\final
```

All output paths are immutable. Select a new run ID rather than overwriting an
existing batch.

## Generated research artifacts

The final command generates exactly 16 SVG figures plus 220 dpi PNG copies:

1. success vs GNSS denial duration
2. terminal error vs denial duration
3. estimator RMSE vs denial duration
4. safety violations by algorithm
5. path length by algorithm
6. time-to-goal/episode duration by algorithm
7. shield intervention rate
8. covariance vs time
9. true vs estimated trajectory
10. P vs B trajectory
11. matched B vs BS adverse trace
12. localization quality vs surface texture
13. route-choice information gathering
14. wind robustness
15. unseen denial generalization
16. safety-efficiency tradeoff

Every figure has a same-named CSV under `figure_data/`. The seven CSV tables
cover algorithm comparison, scenario comparison, paired ablations,
hardware/performance, formal properties, sensor models, and limitations.
`evaluation_report.json` records descriptive and paired effects without
automatic superiority claims or p-value theater. `output_manifest.json` hashes
all 16 source CSVs, 32 image files, seven tables, and the report.

## Final evidence record

The batch manifest records 1,680 retained trial artifacts across C/P/B/BS,
S0-S13, and seeds 29-58, with no retries or reseeding. The information run
records 60 control and 120 algorithm trials and is a controlled route
experiment; it does not establish active-localization superiority. S14
prevented the modeled finite-abstraction violation, S15 measured precision
0.75 and recall 1.0, and the single S16 Bennett integration run passed all
recorded acceptance predicates. These specialized results remain bounded by
the limitations table.

`output_manifest.json` records hashes for generated outputs; however, the audit
found that the batch manifest does not yet bind every per-run artifact, SVG output
contains wall-clock metadata, and the tables omit required median/std/min/max
descriptives. The synthetic-shaped publication test is structural only and is not
research evidence.
