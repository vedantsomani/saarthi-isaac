# PRAHARI bounded runtime shield

`RuntimeShield` is the final finite decision layer between a navigation policy and the
existing inner flight controller. Its action is
`(vx_mps, vy_mps, vz_mps, yaw_rate_rps, mode_intent)`; it never writes motor commands,
vehicle pose, or simulator state.

For each candidate, the shield advances temporal monitor state once and applies this
deterministic order:

1. `PASS` when the candidate satisfies P1-P8.
2. `FAILSAFE` immediately for a bounded critical-estimator response failure (P4) or
   loss of a supervisor route to fallback (P8).
3. `MODIFY` by projecting numeric rates into uncertainty, flow, envelope, geofence,
   altitude, and speed limits when that produces a property-clean intent.
4. `OVERRIDE` with HOLD when projection cannot resolve a semantic or collision
   violation and HOLD satisfies all properties.
5. `FAILSAFE` when neither projection nor HOLD produces a property-clean action.

Residual properties are retained in the decision record. They indicate a violation in
the observed/current context that an action choice cannot erase, such as an already
excessive tilt. A FAILSAFE action therefore must not be described as making the
physical state safe instantaneously.

## Intervention evidence

Every evaluation produces an `InterventionRecord`. Non-PASS records can be written by
`InterventionLogger` with timestamp and control interval, policy source, supervisor
state, the complete P1-P8 context, temporal monitor memory, the full shield
configuration, active property IDs, candidate and executed actions, decision, reason,
lookahead, predicted violation step, residual properties, and measured computation
time. A record therefore contains the inputs needed to reconstruct its monitor suite
and replay the candidate property decision.

`ShieldMetrics` reports decision counts, intervention rate, candidate and residual
violation counts, measured mean/max latency, and a speed-reduction efficiency proxy.
`avoidable_interventions` remains zero until a later experiment supplies a valid
counterfactual classifier; Phase 3 does not claim to measure false interventions.

## Deterministic paired counterexample

Run:

```bat
scripts\run_counterexample_demo.bat --output-dir logs\phase3_counterexample
```

The launcher uses Isaac Sim's bundled Python but does not launch Kit. It runs the same
seed, initial state, spherical world, candidate-action sequence, GNSS-denied schedule,
and exogenous health trace twice. The unshielded variant executes the unsafe intent;
the shielded variant applies the runtime shield. It writes exactly:

- `counterexample_unshielded_telemetry.csv`
- `counterexample_unshielded_events.csv`
- `counterexample_unshielded_summary.json`
- `counterexample_shielded_telemetry.csv`
- `counterexample_shielded_events.csv`
- `counterexample_shielded_summary.json`

The summaries embed matching scenario, realized exogenous-trace, realized candidate-
policy, and shield-configuration hashes. Each telemetry file contains 20 action rows
aligned with the pre-action state and one terminal state row at 2.0 s. The reference
trace realizes four collision samples without shielding and zero with shielding; the
unsafe policy repeatedly proposes the same collision course, so 20 HOLD interventions
are expected. Computation time is an observed performance measurement and therefore
is not byte-deterministic across machines; decisions, trajectories, property IDs, and
outcomes are deterministic.

This counterexample proves only that the shield prevents the modeled violation in the
documented constant-velocity finite abstraction. It is not a PhysX collision test,
closed-loop mission-success claim, or evidence for unknown-obstacle perception.
