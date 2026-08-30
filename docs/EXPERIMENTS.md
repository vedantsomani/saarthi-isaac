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

The framework defines the exact S0–S16 scenario names and explicit condition
fields for GNSS, flow, surface, wind, noise, latency, inspection, and world.
`scripts/run_experiments.bat` executes paired C/P/B/BS trials in the lightweight
evaluation core for S0–S13. Every trial writes `manifest.json`, `metrics.json`,
`telemetry.csv`, `events.csv`, and `transitions.csv`; failed missions remain in
the aggregate. S14–S16 deliberately require their counterexample, inspection,
and Bennett integration runners instead of being silently approximated.

Aggregation reports n, failures, mean, median, sample standard deviation,
minimum, maximum, and two-sided 95% Student-t confidence intervals. The runner
rejects dirty worktrees and immutable output-directory reuse. `--evidence-tier
final` additionally requires canonical C/P/B/BS, every S0-S13 scenario, and at
least 30 unique paired seeds. It records the evaluation-contract version, exact
trial count, Git commit, checkpoint hashes, and runner/core/config hashes in a
content-hashed batch manifest. This Kit-free matrix is economical development
evidence; physical Isaac mission runs remain a separate acceptance gate.

```powershell
.\scripts\run_experiments.bat --scenarios S0 S1 S4 S7 S12 --seeds 29 30 31
```

The clean development batch `development_0b6e3f6` ran S0, S1, S4, S7, and S12
for paired seeds 29–38: 200 total trials and 200 complete run manifests. All
four systems achieved 0/50 mission successes. C recorded one collision; P, B,
and BS recorded none. B and BS each ended with a modeled boundary violation in
50/50 trials, while P had 37/50 modeled violations and otherwise timed out. BS
intervened on 1.3692% of actions on average without improving success. These
are negative development results from the lightweight core, not final
physical-Isaac conclusions.

The seven legacy development SVGs are generated directly from `runs.csv` with:

```powershell
.\scripts\generate_experiment_figures.py logs\experiments\development_0b6e3f6\runs.csv logs\experiments\development_0b6e3f6\figures
```

Phase 21 uses the stricter 16-figure generator documented in
[Final evaluation](FINAL_EVALUATION.md). It reads per-run metrics and telemetry
instead of trusting a manually prepared summary CSV. Failed runs and censored
recovery/completion times remain visible in the output.
