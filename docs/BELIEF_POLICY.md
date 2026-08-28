# Phase 10 belief-conditioned PPO policy

Policy **B** uses the same high-level action space, physical Phase 8 world,
seed, curriculum, optimizer, network (`32 -> 64 -> 64` actor/critic), and
983,040-environment-step budget as P. Its 32-field observation is the complete
point prefix plus belief position trace and three position standard deviations.
Unlike P, those four entries are not constant padding. The checkpoint schema
labels the algorithm `B` and retains the exact observation names, hashes, Git
commit, runtime versions, and strict weights-only readback metadata.

The clean seed-29 run (`belief_seed29_19aae7d`) completed 120 updates in 301.24
s. Fixed level-2 evaluation completed 128 episodes: 1 success (0.781%), 11
collisions, 92 horizontal boundaries, 0 altitude boundaries, 24 timeouts, and
2.2543 m mean terminal distance. Under the matched seed/budget, this is a
negative covariance-ablation result relative to P's 4/128 successes; it does
not support a claim that covariance improves this task.

```powershell
.\scripts\train_belief_policy.bat --run-id belief_seed29_19aae7d
```

Generated artifacts are ignored under `logs/rl_training/` and
`checkpoints/rl/`. The verified checkpoint is
`checkpoints/rl/belief_seed29_19aae7d/policy.pt` with SHA-256
`c2e7ab724cc5bb9402b6b70a4a41b141e868e53e783953e8e1bb735d456701c4` and
training-config hash
`9d191823efe79ca0581df5eaf82f8bf514941ec77c95c9eaf99bf46c975f42a6`.
