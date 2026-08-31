# Phase 21 final evaluation

## Claim status

The repaired implementation now has a generated, loader-accepted 30-seed matrix
and claim-clean publication bundle at `logs/final_evaluation/final_repaired_claimclean_postaudit`.
The matrix contains 1,680 S0-S13 trials, uses the integrated bounded EKF belief
state, records symmetric P1-P8 candidate/residual safety metrics, and binds
8,402 per-run artifacts by SHA-256. The publication bundle contains 56 outputs;
all output hashes validate. The older `final_466f5ab` bundle remains retained as
historical surrogate evidence and is not used for current conclusions.

The generated repaired result is negative for learned-policy autonomy claims:
mission-success rates are C=0.812, P=0.002, B=0.000, BS=0.000 (420 trials per
algorithm). P1-P8 residual safety-violation rates are C=0.712, P=0.931,
B=0.686, BS=0.076. The shield therefore reduces residual violations in this
lightweight core (BS-minus-B = -0.610, 95% CI [-0.656, -0.563]) but does not
rescue the learned policies' mission completion. Paired B-minus-P terminal error
is +0.282 m (95% CI [+0.262, +0.302]). No superiority claim is made.

For the historical surrogate only, `safety_violation` was the operational terminal outcome
`collision OR boundary` emitted by the lightweight evaluation core. The repaired
matrix instead reports residual executed P1-P8 property violations as
`safety_violation`, while terminal `collision OR boundary` remains separately
recorded as `terminal_safety_*`. Belief observations now come from the bounded
diagonal EKF predict/update path in the evaluator and Isaac adapter; covariance
growth, flow/range updates, and denial/recovery behavior are covered by tests and
generated metrics.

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
  --point-checkpoint checkpoints\rl\repair_full_p\policy.pt `
  --belief-checkpoint checkpoints\rl\repair_full_b\policy.pt `
  --output logs\experiments\final_repaired_2b56bff

& 'C:\isaacsim\kit\python\python.exe' scripts\run_information_experiment.py `
  --evidence-tier final `
  --algorithms C P B BS `
  --seeds 29 30 31 32 33 34 35 36 37 38 39 40 41 42 43 44 45 46 47 48 49 50 51 52 53 54 55 56 57 58 `
  --point-checkpoint checkpoints\rl\repair_full_p\policy.pt `
  --belief-checkpoint checkpoints\rl\repair_full_b\policy.pt `
  --output logs\experiments\information_matrix_final_exact_lf_2b56bff.json

& 'C:\isaacsim\kit\python\python.exe' scripts\final_evaluation.py `
  --matrix-directory logs\experiments\final_repaired_2b56bff `
  --information logs\experiments\information_matrix_final_exact_lf_2b56bff.json `
  --counterexample-directory logs\phase3_counterexample `
  --inspection-report logs\professor_demo\phase22_clean_headless\inspection_report.json `
  --professor-summary logs\professor_demo\phase22_clean_headless\summary.json `
  --output logs\final_evaluation\final_repaired_claimclean
```

All output paths are immutable. Select a new run ID rather than overwriting an
existing batch. The retained final matrix is anchored to commit `2b56bff`; for
an exact information-manifest reproduction, use a clean checkout of that commit
with `core.autocrlf=false` (the relevant source bytes are otherwise identical in
the descendant repair commits).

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

The repaired batch manifest records 1,680 retained trial artifacts across C/P/B/BS,
S0-S13, and seeds 29-58, with no retries or reseeding. Its artifact inventory
contains 8,402 files and independently re-hashes with zero mismatches. The exact
information run records 60 control and 120 algorithm trials and shares the matrix
commit/source hashes. S14 prevented the modeled finite-abstraction violation, S15
measured precision 0.75 and recall 1.0, and the clean headless S16 Bennett
integration run passed all recorded acceptance predicates with `git_dirty=false`.
The companion clean windowed S16 run
`phase22_clean_windowed_printwindow_final4` also records `git_dirty=false`, all
twelve predicates true, four native Kit-window captures, and four inspected
dashboard-plus-renderer evidence panels at 4,450 MiB peak VRAM. Its schema-2
manifest inventories 12 artifacts by SHA-256; the launcher receipt binds the
run, summary, manifest, and eight PNG hashes.

`output_manifest.json` records hashes for all 56 generated outputs. Tables include
median/std/min/max fields and Wilson intervals for binary rates. The historical
surrogate findings remain in the audit record, but are not mixed into the repaired
result. A second claim-clean regeneration at
`logs/final_evaluation/final_repaired_claimclean_postaudit` produced the same 56
output hashes byte-for-byte and independently revalidated every output hash.
