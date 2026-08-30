# PRAHARI paper outline

This is a paper-ready outline grounded only in the repository’s recorded evidence.
It intentionally contains no manufactured citations; related-work references must
be added by the authors from primary sources before submission.

## Abstract

PRAHARI studies shielded belief-space navigation for a single autonomous drone
under GNSS denial. The system combines a typed sensor/fault boundary, covariance-
carrying estimation, classical and PPO navigation baselines, and a finite-state
runtime shield. In the final Kit-free matched matrix (C/P/B/BS, S0-S13, 30 paired
seeds), six of 1,680 trials succeeded, all from P at seed 35; C, B, and BS had no
successes. The shielded ablation did not reduce aggregate violation rate. A
finite abstraction counterexample was prevented, while one Bennett integration
mission passed its stated predicates. These results support a reproducible
evaluation boundary, not a claim that belief or shielding improves flight
reliability.

## Introduction

GNSS denial couples state uncertainty, navigation, and safety supervision. The
research question is whether explicit estimator belief improves navigation over a
strong classical comparator and point-estimate PPO, and whether a runtime shield
reduces modeled violations at an acceptable efficiency cost.

## Related Work

Discuss belief-space planning, uncertainty-aware control, runtime assurance,
reinforcement learning for quadrotors, and GNSS-denied navigation using verified
primary literature. No citation is asserted by this repository.

## System Architecture

Describe the preserved Saarthi v0.1 FSM, typed sensors and fault injector, belief
estimator, classical planner, P/B policies, controller, shield, inspection mission,
and Bennett fallback world. Keep the FSM state/event names unchanged.

## Formal Safety Layer

State the finite-state invariants and shield properties under their documented
assumptions. The S14 result is a deterministic constant-velocity finite abstraction,
not a continuous-dynamics or PhysX proof.

## Belief Estimation

Describe covariance propagation/update, GNSS denial and recovery, optical-flow
quality, covariance growth, and recovery censoring. Report estimator RMSE as a
measured metric, not as a calibration guarantee.

## Navigation Baselines

Define C (classical), P (point PPO), B (belief PPO), and BS (belief PPO plus shield),
including common scenarios, paired seeds, sensor traces, denial schedules, and
failure retention.

## Learning Method

Record matched network capacity, checkpoint identity, training budget, environment
contract, and the fact that one checkpoint/training seed is evaluated across varied
environment seeds. Do not imply training-seed uncertainty was estimated.

## Experimental Setup

S0-S13 are the Kit-free Phase 8 core; S11 has four intermittent denial windows and
S13 exposes recovery. The final matrix contains 1,680 trials and the information
experiment contains 60 controls plus 120 algorithm trials. S14-S16 are separate
specialized evidence sources.

## Results

Mission success rates C/P/B/BS are 0.000/0.0143/0.000/0.000; safety-violation
rates are 1.000/0.8952/1.000/1.000. Mean terminal errors are 2.1476, 1.7426,
1.9560, and 1.9662 m respectively. The paired B-minus-P terminal-error delta is
 +0.213401 m (95% CI [0.152737, 0.274066]). Include the 16 generated figures and
their retained source CSVs from the final publication directory.

## Ablations

Report the B/P and BS/B paired effects, including the exact zero BS-minus-B safety
delta and the small BS terminal-error change. Treat the result as a negative
ablation, not evidence of shield superiority.

## HIL

Separate host UDP/mock transport evidence from a real Saarthi H7 claim. The current
record supports the former only; embedded monitor equivalence is host-side.

## Limitations

State the eight limitations in `evaluation_report.json`: lightweight-core versus
PhysX boundary, one checkpoint/training seed, single S16 mission, confounded S12,
finite S14 abstraction, mock HIL, approximate Bennett masses, and dirty provenance
of the accepted S16 run.

## Conclusion

PRAHARI delivers a deterministic, inspectable research platform and a fail-closed
evidence pipeline. The final measurements do not support claims that belief input
or the shield improved mission success or safety in this setup. Future work should
strengthen the classical comparator, calibrate belief, repeat training seeds, and
validate physical/HIL boundaries before making broader claims.
