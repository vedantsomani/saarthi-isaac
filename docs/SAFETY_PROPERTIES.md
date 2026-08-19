# PRAHARI safety properties P1-P8

PRAHARI's executable properties are restricted finite-state and bounded-lookahead
monitors over navigation intent. They operate in SI units and consume an estimator
belief summary, flight-mode state, supervisor state, and obstacle hypotheses. They do
not prove safety of continuous, unmodeled vehicle dynamics.

| ID | Executable condition | Monitor response trigger |
|---|---|---|
| P1 | LAND is legal only when safe descent is authorized and the supervisor is in an allowed landing state. | Unauthorized LAND intent. |
| P2 | High position uncertainty limits horizontal speed. | Covariance trace exceeds `covariance_high_m2` while horizontal intent exceeds `safe_horizontal_speed_mps`. |
| P3 | Sustained low optical-flow quality prohibits descent. | Flow remains below `flow_min_quality` for longer than `bad_flow_timeout_s` and vertical intent is negative. |
| P4 | Critical estimator health requires a fallback response within a finite step bound. | A non-fallback mode persists for `critical_response_steps`. |
| P5 | Intent remains inside speed, yaw-rate, tilt, altitude, ground-mode, and XY-geofence limits over the finite horizon. | A current or predicted envelope exit, airborne DISARMED request, or moving DISARMED request. |
| P6 | Every swept constant-velocity segment in the intent horizon avoids each spherical obstacle plus safety margin. | First analytic segment-sphere intersection within `lookahead_steps`. |
| P7 | The requested mode transition belongs to the configured mode-transition relation. | An undefined current-mode/requested-mode edge. |
| P8 | Operational supervisor states retain a finite route to a safe fallback. | The reachability flag is false and the intent is not immediate FAILSAFE. |

P1 and P5 deliberately distinguish normal flight from ground lifecycle. An authorized
LAND may descend below the normal `min_altitude_m` floor toward zero altitude, while a
lookahead that goes below zero remains a P5 violation. LAND and FAILSAFE may transition
to a stationary DISARMED action inside the ground band; DISARMED is a P4-safe terminal
mode. An airborne or moving DISARMED request remains a P5 violation. Stationary
HOLD/FAILSAFE and vertical ascent recovery are permitted inside the ground band so
takeoff and recovery do not deadlock on the normal flight floor.

## State and timing semantics

`SafetyMonitorSuite.update(context, dt_s)` advances the two temporal memories once per
control step: consecutive low-flow duration and consecutive critical-estimator steps.
`evaluate(intent, context, dt_s)` is side-effect free and may be called repeatedly for
candidate, modified, HOLD, and FAILSAFE actions without double-counting time.

Fallback reachability can be derived from a finite DFA with
`states_with_fallback_route`. The calculation is graph reachability over all defined
transitions. Runtime integrations are responsible for setting `fallback_reachable`
from their current supervisor abstraction.

## Assumptions and limits

- P5 uses constant velocity over a finite horizon; acceleration and vehicle lag are
  outside this abstraction.
- P6 analytically checks the swept line segment between every pair of lookahead
  samples, rather than checking sample points alone. It still uses supplied spherical
  obstacle hypotheses and is only as sound as their coverage, geometry, timestamps,
  and frame alignment.
- Estimator health, covariance, flow quality, supervisor state, and descent
  authorization must come from the trusted integration path. The Phase 3 pure demo
  uses deterministic synthetic values and is not sensor or estimator evidence.
- Equality is conservative for collision boundaries and inclusive for configured
  geofence and altitude bounds.
- Simulator and HIL evidence remain empirical; they do not enlarge the formal claim.

The default thresholds live in `configs/shield/default.yaml`. Configuration parsing
rejects non-finite values, invalid bounds, incomplete mode tables, malformed state
sets, and any mode relation that omits an immediate FAILSAFE edge. The latter keeps
P7 mode validity satisfiable when P4 or P8 requires FAILSAFE.
