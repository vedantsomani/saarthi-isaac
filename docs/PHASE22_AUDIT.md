# Phase 22 independent audit record

Audit scope: source, tests, logs, metrics, plots, documentation, and clean-snapshot
commits for Phases 0-21. The independent reviewer is read-only; this record does
not convert missing evidence into a pass.

## Evidence ledger

| Criterion | Evidence | Result |
|---|---|---|
| Preserved v0.1 baseline and FSM names | `docs/AUTOMATA.md`, `docs/ARCHITECTURE.md`, baseline tag `saarthi-v0.1-verified` | PASS |
| Pure unit gate | Bundled Python `pytest -q tests -m 'not isaacsim'`: 410 passed, 1 deselected | PASS |
| Matched final matrix | `logs/phase21_snapshot_repo/logs/experiments/final_matrix_b923046/batch_manifest.json`, 1,680 artifacts, clean evidence commit `b923046` | SURROGATE ONLY |
| Information experiment | `information_matrix_final_b923046.json`, 60 control + 120 algorithm trials, final tier | PASS |
| Fail-closed publication loader | `scripts/final_evaluation.py` returned `COMPLETE_FINAL_EVIDENCE` | INSUFFICIENT (loader contract gaps below) |
| Publication outputs | `final_466f5ab/output_manifest.json`: 16 SVG, 16 PNG, 16 source CSV, 7 tables, report; 56/56 hashes valid | PASS |
| Plot inspection | Representative figures 02, 03, 07, 08, 09, 11, 13, 16 rendered and visually read; Figure 7 numeric ordering regression tested | PASS |
| S14 counterexample | matched finite abstraction: shielded modeled collision steps 0, unshielded 4 | PASS (bounded) |
| S15 inspection | 3 targets, precision 0.75, recall 1.0, mean geotag error 0.24037 m | PASS (evaluation-only) |
| S16 Bennett mission | all 12 recorded acceptance booleans true; 4 findings; zero collision/safety violations | PASS (single dirty-provenance run) |
| Clean main checkout | Main checkout is clean at repair/audit commit `6b2b1f7`; S16 evidence itself remains dirty-provenance | PASS (repository), FAIL (S16 provenance) |
| Real clean-commit Kit rerun | Existing S16 evidence is accepted but dirty; rerun awaits writable Git/Kit user directories | BLOCKED |

## Hard findings preventing Phase 21 closure

1. The audited matrix used a hand-tuned variance surrogate. A bounded diagonal
   predict/update EKF helper has since been integrated in both RL adapters, but it
   is not yet reflected in a retrained or regenerated final matrix. Regression
   coverage now asserts covariance growth under predict-only denial and nominal
   C completion, but this does not substitute for the required rerun.
2. The audited matrix’s `safety_violation_count` meant terminal
   collision-or-boundary. The runner now passively evaluates the same P1-P8 suite
   for all algorithms and records residual violations, but the old matrix must be
   regenerated.
   The strict loader now requires the new fields and definition tag, so the old
   surrogate cannot be relabeled as final evidence.
3. The audited batch manifest lacks a cryptographic digest inventory for every run’s
   metrics/telemetry/events/transitions, so numeric artifacts can change without
   changing the recorded batch hash.
4. The audited publication tables omitted required median, standard deviation,
   minimum, and maximum fields, and SVGs embedded wall-clock/unstable metadata.
   Source repairs now add full descriptives, Wilson rate intervals, and a fixed
   SVG hash salt/date; deterministic-generation regression coverage passes, but
   the final bundle must be regenerated.
5. The audited matrix’s C comparator recorded zero nominal successes. A subsequent
   bounded planner-bridge repair reached S0, S2, and S3 for seed 29 and achieved
   22/28 successes across S0-S13 for seeds 29-30; this is provisional smoke
   evidence only until the full paired matrix is regenerated.
6. The Bennett screenshots do not substantiate the required professional campus
   visual/UI gate; the physical mission behavior is separate evidence.

The S0-S13 matrix intentionally measures terminal operational safety
(`collision OR boundary`) in the separate lightweight Phase 8 evaluation core;
it does not relabel that metric as P1-P8 property-execution coverage. The core’s
belief input is a deterministic variance state for the matched ablation, while
Phase 5 estimator mathematics is tested and integrated separately. Both
boundaries are recorded in the final-evaluation limitations and prevent broader
formal or estimator claims.

## Claim audit

- RL did not demonstrate superiority: only P succeeded, 6/1,680 total.
- Covariance input did not improve the paired terminal-error metric: B-minus-P
  was +0.213401 m.
- The shield did not reduce aggregate violations: BS and B were both 1.000.
- Efficiency and intervention costs are reported in the generated tables; no
  unmeasured benefit is inferred.
- S14 is a bounded modeled counterexample, not a flight-safety guarantee.
- Bennett visuals and S16 integration are not substituted for S0-S13 research data.

## Reproduction decision

Phases 0-9, 13-14, 18-19 are substantially evidenced within their stated
boundaries. Phases 10-12, 20, and 21 remain failed or partial until the hard
findings are repaired. Phase 22 documentation is in progress; the final response
must name both internal validity failures and external environment blockers.

## Independent reviewer verdict

The read-only reviewer returned **FAIL — PRAHARI v1.0 is not yet complete**. In
addition to the hard findings above, it classified the final classical comparator
as non-diagnostic (0/420 nominal C successes), the Phase 20 viewport/UI evidence
as below the professional AQ gate, and the dirty S16 run as non-reproducible.
It independently reran the complete pure suite (410 passed, 1 deselected) and
focused automata/estimator/sensor/shield suites (182 passed). Those green tests
do not override the failed research-contract criteria.

After that review, the bundled Isaac smoke launcher also returned `SMOKE_PASS`
(120 steps; asset loaded; force applied; readable initial/final positions). This
confirms simulator launchability only and is not full-mission acceptance.
