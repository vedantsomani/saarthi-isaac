# PRAHARI paper outline

This is a paper-ready outline grounded only in the repository’s recorded evidence.
It intentionally contains no manufactured citations; related-work references must
be added by the authors from primary sources before submission.

## Abstract

PRAHARI studies shielded belief-space navigation for a single autonomous drone
under GNSS denial. The system combines a typed sensor/fault boundary, covariance-
carrying estimation, classical and PPO navigation baselines, and a finite-state
runtime shield. In the repaired final Kit-free matched matrix (C/P/B/BS, S0-S13,
30 paired seeds), mission success was 0.812/0.002/0.000/0.000 and residual
P1-P8 violation rate was 0.712/0.931/0.686/0.076. The shield reduced residual
violations but did not rescue learned-policy mission completion. A finite
abstraction counterexample was prevented, and clean headless and windowed Bennett
integration missions passed their stated predicates; the windowed run also
produced inspected dashboard-plus-renderer evidence. These results support a
reproducible evaluation boundary, not a claim that belief or learning improves
flight reliability.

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

Mission success rates C/P/B/BS are 0.812/0.002/0.000/0.000; residual P1-P8
violation rates are 0.712/0.931/0.686/0.076. Mean terminal errors are 0.6017,
1.2812, 1.5630, and 1.6124 m respectively. The paired B-minus-P terminal-error
delta is +0.281727 m (95% CI [+0.261515, +0.301940]); paired BS-minus-B
residual safety delta is -0.609524 (95% CI [-0.656237, -0.562810]). Include the
16 generated figures and
their retained source CSVs from the final publication directory.

## Ablations

Report the B/P and BS/B paired effects, including the positive B-minus-P error
delta and the negative BS-minus-B residual safety delta. Treat the result as a
negative learned-policy ablation; the shield's modeled safety reduction is not
evidence of mission-success superiority.

## HIL

Separate host UDP/mock transport evidence from a real Saarthi H7 claim. The current
record supports the former only; embedded monitor equivalence is host-side.

## Limitations

State the documented limitations: lightweight-core versus PhysX boundary, one
checkpoint/training seed, single S16 mission, confounded S12, finite S14
abstraction, mock HIL, approximate Bennett masses, synthetic detector, and
simulated-attitude assumptions. The windowed UI gate is verified on the host with
four clean dashboard-plus-renderer captures; it is not physical-display or
hardware evidence.

## Conclusion

PRAHARI delivers a deterministic, inspectable research platform and a fail-closed
evidence pipeline. The final measurements do not support claims that belief input
or the shield improved mission success or safety in this setup. Future work should
strengthen the classical comparator, calibrate belief, repeat training seeds, and
validate physical/HIL boundaries before making broader claims.
