# Experiment Methodology

## Objective

Compare C, P, B, and BS under identical missions and perturbations. The arena,
physics timestep, waypoint definitions, safety envelope, estimator, inner
controller, logger, and success criteria remain fixed across variants. The
Phase 8 procedural vector world is training infrastructure, not final mission
evidence.

## Baseline protocol

1. Run the simulator smoke test and pure unit tests before each batch.
2. Record Git, Isaac Sim/Lab, driver, GPU, YAML hashes, algorithm, and seed.
3. Execute at least 30 missions per condition with paired seeds.
4. Retain failed and `FAILSAFE` runs; report mean, standard deviation, median,
   95% confidence interval, and per-seed outcomes.

## Outcomes

Primary outcomes are mission success, collision, waypoint, `FAILSAFE`, and
modeled safety-violation rates. Secondary outcomes include completion time,
clearance, covariance growth/recovery, shield intervention cost, FSM
transitions, and resource metrics.

## Fairness controls

Learned variants use the same high-level bounds, inner controller, estimator
authority, and physics. P excludes covariance magnitude; B includes it; BS uses
the identical B checkpoint. Policy inference and simulator time are reported
separately, final seeds are frozen before comparison, and no checkpoint is
selected only for success.

## Phase 12 framework

The framework adds a deterministic S0–S16 registry, explicit C/P/B/BS labels, a
seed/checkpoint-addressed manifest, and finite numeric aggregation with sample
counts and standard deviations. It is Kit-free and does not synthesize missing
evidence. Use `scripts/run_experiment_manifest.py` to generate the ignored
manifest under `logs/experiments/`.
