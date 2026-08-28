# Phase 11 shielded belief-policy ablation

The trained belief checkpoint **B** is evaluated without retraining in two
deterministic variants: direct B actions and B actions passed through the
PRAHARI runtime shield. Both use seed 29, level-2 curriculum, the same
checkpoint SHA-256, and the same evaluator. The shield receives SI navigation
intent, constructs a bounded `ShieldContext` from the belief observation, and
records every non-PASS decision.

The full 128-episode run (`shielded_belief_seed29_19aae7d`) used 32 vector
environments. Direct B completed 0/128 successes, 7 collisions, and 121
horizontal boundaries. Shielded B completed 0/128 successes, 6 collisions,
and 122 horizontal boundaries. The shield evaluated 12,704 intents, passed
11,958, and intervened 746 times (5.872%); mean decision latency was 57.92 us,
maximum 985.3 us. There were 331 bounded modifications, 282 overrides, 133
failsafe decisions, and 133 residual monitor violations. This is measured
intervention telemetry and a small collision reduction, not a mission-success
claim or a formal guarantee over unmodelled dynamics.

```powershell
.\scripts\evaluate_shielded_policy.bat --run-id shielded_belief_seed29_19aae7d
```

Artifacts are written under `logs/rl_shield/` (ignored by Git), with
`summary.json` and non-PASS `interventions.csv`. The shared B checkpoint is
`checkpoints/rl/belief_seed29_19aae7d/policy.pt`, SHA-256
`c2e7ab724cc5bb9402b6b70a4a41b141e868e53e783953e8e1bb735d456701c4`.
