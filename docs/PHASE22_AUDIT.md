# Phase 22 independent audit record

Audit scope: source, tests, logs, metrics, plots, documentation, and clean-snapshot
commits for Phases 0-21. The independent reviewer is read-only; this record does
not convert missing evidence into a pass.

## Evidence ledger

| Criterion | Evidence | Result |
|---|---|---|
| Preserved v0.1 baseline and FSM names | `docs/AUTOMATA.md`, `docs/ARCHITECTURE.md`, baseline tag `saarthi-v0.1-verified` | PASS |
| Pure unit gate | Bundled Python `pytest -q tests -m 'not isaacsim'`: 410 passed, 1 deselected | PASS |
| Matched final matrix | `logs/experiments/final_repaired_2b56bff/batch_manifest.json`, 1,680 artifacts, clean evidence commit `2b56bff` | PASS (repaired) |
| Information experiment | `information_matrix_final_exact_lf_2b56bff.json`, 60 control + 120 algorithm trials, final tier | PASS (paired commit) |
| Fail-closed publication loader | `scripts/final_evaluation.py` returned `COMPLETE_FINAL_EVIDENCE` on repaired inputs | PASS |
| Publication outputs | claim-clean regenerated bundle `final_repaired_claimclean_postaudit/output_manifest.json`: 16 SVG, 16 PNG, 16 source CSV, 7 tables, report; 56/56 hashes valid | PASS |
| Plot inspection | Representative figures 02, 03, 07, 08, 09, 11, 13, 16 rendered and visually read; Figure 7 numeric ordering regression tested | PASS |
| S14 counterexample | matched finite abstraction: shielded modeled collision steps 0, unshielded 4 | PASS (bounded) |
| S15 inspection | 3 targets, precision 0.75, recall 1.0, mean geotag error 0.24037 m | PASS (evaluation-only) |
| S16 Bennett mission | all 12 recorded acceptance booleans true; 4 findings; zero collision/safety violations | PASS (clean headless and windowed runs) |
| Clean main checkout | Main checkout is clean after the post-repair documentation updates; repaired matrix/publication commits are ancestors | PASS |
| Windowed visual run | `phase22_clean_windowed_printwindow_final4`, commit `9b375cf`, `git_dirty=false`; all 12 predicates true; four dashboard-plus-renderer-panel PNGs inspected; 4,450 MiB peak VRAM; schema-2 manifest and receipt bind 12 artifacts and eight PNG hashes | PASS |

## Historical hard findings from the initial review

The findings below describe the pre-repair snapshot. Their resolution is recorded
in the repair follow-up section at the end of this document; they remain retained
for audit traceability and are not current matrix conclusions.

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

## Initial claim audit (historical snapshot)

- RL did not demonstrate superiority: only P succeeded, 6/1,680 total.
- Covariance input did not improve the paired terminal-error metric: B-minus-P
  was +0.213401 m.
- The shield did not reduce aggregate violations: BS and B were both 1.000.
- Efficiency and intervention costs are reported in the generated tables; no
  unmeasured benefit is inferred.
- S14 is a bounded modeled counterexample, not a flight-safety guarantee.
- Bennett visuals and S16 integration are not substituted for S0-S13 research data.

## Initial reproduction decision (historical snapshot)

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

## Repair follow-up (2026-08-31)

The hard Phase 21 findings were rerun rather than relabeled:

- The canonical repaired matrix completed all 1,680 rows (C/P/B/BS × S0-S13 ×
  seeds 29-58). The matrix manifest now inventories 8,402 files; a byte-level
  recheck found zero mismatches.
- The matrix uses the integrated bounded diagonal EKF path and records the
  explicit P1-P8 residual safety definition. Generated mission-success rates
  were C=0.812, P=0.002, B=0.000, BS=0.000; residual safety-violation rates
  were C=0.712, P=0.931, B=0.686, BS=0.076.
- The exact-commit information rerun contains 60 controls and 120 algorithm
  rows and shares the matrix commit/source hashes.
- Publication regeneration returned `COMPLETE_FINAL_EVIDENCE`; all 56 output
  hashes validate, and the generated tables contain median/std/min/max fields
  with Wilson intervals for binary rates.
- A second claim-clean publication regeneration at
  `logs/final_evaluation/final_repaired_claimclean_postaudit` matched all 56
  output hashes byte-for-byte and independently revalidated them. The hardware
  table and limitations now identify S16 as clean headless integration; they do
  not label it as windowed or visual acceptance.
- The clean headless Bennett run `phase22_clean_headless` records commit
  `2cb1d84`, `git_dirty=false`, all 12 acceptance predicates true, five route
  points, four findings, zero collisions, covariance growth, weather force,
  shield intervention, RTL, LAND, and final FSM state `COMPLETE`.

At that historical checkpoint, the overall release gate remained **FAIL** rather than complete: P/B/BS do not
demonstrate mission autonomy, the windowed visual rerun crashes in the host
CUDA/PhysX shim before a receipt, and the professional visual/UI gate therefore
remains unproven. These are negative or external-boundary findings, not hidden
success claims.

## Final post-repair read-only audit (2026-09-01)

The independent follow-up audit rechecked the claim-clean publication generator,
both regenerated bundles, all input/output hashes, S16 measurements and docs,
the pure regression gate, and Git provenance. It returned **PASS** for the
Phase 21 evidence/publication criteria: both claim-clean bundles are
`COMPLETE_FINAL_EVIDENCE` with 16 figures, seven tables, 56/56 valid and
byte-identical output hashes; the retained matrix has 1,680 trials and valid
input bindings; and the source tree is clean. It also confirmed that the
hardware/limitations claims said clean headless integration, not windowed or
visual acceptance, and that Phase 20 was explicitly partial/blocked external
before the final visual rerun.

The final clean windowed run `phase22_clean_windowed_printwindow_final4` was then
executed from committed source `9b375cf` with `git_dirty=false`. It reached
`COMPLETE` at 161.22 simulated seconds, passed all twelve acceptance predicates,
and wrote the required schema-2 launcher receipt. The receipt matches the
manifest and summary SHA-256 values and carries all eight PNG hashes. Four
off-screen Win32 `PrintWindow`
captures were inspected: each contains the PRAHARI dashboard, Kit panels, and a
real renderer frame inside the labeled evidence panel; the run reports four
native captures and four renderer panels at 4,450 MiB peak VRAM. The visual/UI
gate is therefore **PASS** within the host-rendering boundary.

The overall PRAHARI v1.0 evidence release is **VERIFIED WITH DOCUMENTED
LIMITATIONS**. The negative P/B/BS learned-policy result, approximate Bennett
masses, synthetic detector, simulated perfect attitude input, and host/mock HIL
boundary remain explicit; no superiority, physical-flight, or MCU claim is made.

## Final independent audit after hash-bound rerun (2026-09-01)

The read-only reviewer rechecked clean HEAD `032c7ab`, the final4 manifest and
receipt, all 12 artifact hashes and the inventory digest, all four composite
PNG states, the pure gate, and documentation consistency. It returned **PASS**:
the denial frame is labeled and supported by 160 DENIED telemetry samples; the
shield frame visibly shows `MODIFY` and `INTERVENTIONS 1`; the inspection frame
shows route `3/5`; and the completion frame shows `FSM COMPLETE` and route `5/5`.
The remaining limitations are the documented negative P/B/BS learned-policy
result, approximate Bennett masses, synthetic detector, simulated perfect
attitude input, host/mock HIL, and absence of MCU/WCET or real-flight evidence.
