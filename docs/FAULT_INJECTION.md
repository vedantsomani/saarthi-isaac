# PRAHARI GNSS fault injection

Phase 6 adds deterministic GNSS fault plans between the Phase 4 measurement source
and the Phase 5 estimator. `GnssFaultInjector` accepts exactly `GnssSample`; it has no
`SensorTruth` input and cannot read simulator pose, velocity, or RF ground truth.

## Fault configuration and plan semantics

`configs/faults/default.yaml` contains a finite run horizon, an unsigned 64-bit seed,
scheduled faults, seeded random fault placements, periodic intermittent faults,
payload-free recovery delay, and additional degraded-measurement noise. All intervals
are half-open
`[start_s, end_s)` and use seconds from run start. Values use SI units.

The compiler realizes every declaration into a bounded immutable `FaultPlan`.
Overlapping intervals are resolved by:

1. larger signed 32-bit priority;
2. severity order `DENIED`, `RECOVERING`, `DEGRADED`, `AVAILABLE`;
3. stable declaration order.

An explicit high-priority `AVAILABLE` interval can override a lower-priority injected
fault. It cannot restore a GNSS sample already denied by the upstream sensor source.
Random `count` denotes realized candidate intervals; candidates may overlap and their
effective state spans may therefore merge. Intermittent schedules begin in their
active state and alternate configured on/off durations until `end_s`.
After each effective injected denial span, the compiler adds a bounded `RECOVERING`
interval for `recovery_delay_s`. It is invalid and payload-free, representing receiver
reacquisition rather than a fabricated measurement.

## Injection behavior

The injector operates only at the typed measurement boundary:

| Source/sample condition | Effective behavior |
|---|---|
| Source is `DENIED` | Preserve denial; never reconstruct stripped values. |
| Plan requests `DENIED` | Emit canonical invalid denial with no position or velocity. |
| Source/plan is `RECOVERING` | Emit/preserve a canonical invalid payload-free reacquisition sample. |
| Source is otherwise invalid | Preserve the invalid source sample. |
| Plan requests `DEGRADED` | Add configured Gaussian position/velocity error and scale quality. |
| Plan requests `AVAILABLE` | Pass the source sample through unchanged. |

Finite input samples always produce finite degraded values; representational overflow
is saturated to the largest finite float. This is a numerical safety rule, not a
physical receiver model.

Every completed call appends an immutable `InjectionDecision` containing input,
requested, and output states; validity; selected interval source; reason; and effective
recovery. `recovered` means the previous effective output was unusable and the current
output is valid `AVAILABLE` or `DEGRADED`; a quality improvement from valid degraded to
available is not a reacquisition. Failed calls do not advance time, random state, or
the audit trail.

## Determinism, replay, and provenance

Plan placement and degraded-noise generation use separate seeded PRNG streams. The
injector consumes six hidden noise draws at every accepted acquisition, including
available and denied acquisitions, so changing an earlier fault interval does not
shift later paired-noise samples.

`reset()` repeats the active seed and preserves an explicitly loaded replay plan.
`reset(new_seed)` recompiles the plan and establishes a new repeatable stream.
Configuration and plans have distinct canonical-JSON SHA-256 identities. A plan
records its configuration hash, and an injector accepts replay only when recompiling
the supplied configuration and seed yields the exact same plan. Strict JSON/YAML
loaders reject duplicate keys, non-finite values, unknown fields, unbounded schedules,
and malformed replay data.

`manifest_denial_schedule(plan, gnss_config)` merges plan-selected denial with the
Phase 4 GNSS state and dropout schedules, then coalesces adjacent/overlapping spans.
This merged schedule is the value for `RunManifest.denial_schedule`; using only the
injected plan would omit upstream denial. The current manifest schema has no separate
fault-plan hash field, so the later experiment orchestrator must retain the canonical
plan JSON plus its plan/configuration hashes as run artifacts or metrics provenance.

## Claim boundary

Phase 6 establishes deterministic boundary-level scheduled, random, intermittent,
degraded, denied, and recovery behavior. It does not simulate antennas, satellite
geometry, jamming power, multipath, urban-canyon propagation, receiver firmware,
spoofing physics, or a calibrated physical GNSS module. Such effects require a later
validated sensor/environment model and must not be inferred from these state faults.
