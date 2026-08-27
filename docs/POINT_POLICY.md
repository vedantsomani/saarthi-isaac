# Phase 9 point-estimate PPO policy

Policy **P** is a high-level navigation policy trained with clipped PPO in the
separate Phase 8 physical vector world. It never commands motors, thrust, or
attitude. Its three tanh-bounded outputs are local ENU navigation intents; the
deterministic geometric controller remains the only body-wrench authority.

## Matched ablation contract

P receives the 28-field `point` observation declared in `RL_ENVIRONMENT.md`:
estimated environment-local position/velocity, goal-relative vector, processed
flow and quality, range, GNSS validity, gyro/projected gravity, noisy obstacle
products, recent action, and episode fraction. It receives no covariance,
uncertainty magnitude, hidden fault schedule, or simulator truth.

Fixed SI-aware scaling maps those 28 fields into the first 28 entries of a
32-entry model input. The final four entries are constant zeros. The actor and
critic each use two 64-unit tanh layers. Phase 10 uses the identical 32-input,
64x64 architecture and matched optimization budget, replacing only those four
constants with the declared belief summaries. This makes network capacity
identical without leaking belief into P.

The actor is a tanh-squashed diagonal Gaussian. Training uses terminal-aware
generalized advantage estimation, clipped policy and value losses, entropy
regularization, gradient clipping, a KL stop, and the deterministic three-level
fault/wind curriculum. The tracked configuration declares the complete budget;
CLI reductions are for smoke diagnosis and produce different hashes.

## Reproducible run and artifacts

The launcher refuses a dirty worktree and an existing run ID by default. It
uses only Isaac Sim's bundled Python, starts Kit before importing the physical
adapter, atomically writes metrics/checkpoints, and performs strict weights-only
checkpoint readback before reporting success.

```powershell
.\scripts\train_point_policy.bat --run-id point_seed29
```

Generated artifacts remain ignored by Git:

- `logs/rl_training/<run-id>/config_snapshot.json` and exact source YAML copies;
- `logs/rl_training/<run-id>/training_metrics.jsonl` and `training_summary.json`;
- `checkpoints/rl/<run-id>/policy.pt` plus bounded interval checkpoints.

The summary/checkpoint retain seed, full Git commit and dirty flag, runtime and
GPU/driver versions, Isaac Lab source revision, exact environment/training
config hashes, observation/model metadata, budget, checkpoint SHA-256, and
deterministic evaluation metrics. A smoke run proves plumbing only; the full
tracked-budget run is required for the Phase 9 training gate.
