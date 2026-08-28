# Phase 13 information-gathering experiment

The controlled route-choice world places a featureless band on the shortest
route and high-texture support on a longer detour. Position, path length, flow
quality, and covariance evolve step by step; values are measured from the
rollout rather than selected from a hard-coded result table. A scalarized
predict/quality-weighted covariance equation makes its assumptions explicit.

The runner first checks direct/detour controls, then evaluates C/P/B/BS under
the same seed. P uses the exact point prefix, B and BS use the identical belief
checkpoint, and BS alone passes intents through the shield. It reports route
choice, path penalty, time in high texture, mean flow quality, covariance
before/after, terminal error, mission success, and interventions.

```powershell
.\scripts\run_information_experiment.py --seeds 29 30 31 32 33 34 35 36 37 38
```

This is a controlled active-localization analysis harness, not physical Isaac
flight evidence and not a claim about real-world perception.

The clean `information_matrix_9bb610c` run used paired seeds 29–38. Both
scripted controls succeeded 10/10: the direct route measured 2.94 m and no
covariance reduction; the high-texture detour measured 3.36 m and a mean
0.092435 m² covariance reduction. C/P/B/BS all achieved 0/10 mission success.
P, B, and BS crossed the detour threshold 10/10, while C did not. Because P has
no covariance input and the learned variants failed to reach the goal, this is
not evidence that belief conditioning caused active localization. BS made no
interventions, so B and BS were identical in this controlled condition.
