# Classical uncertainty-aware navigation baseline

## Scope and trust boundary

Phase 7 supplies the strong classical policy used as PRAHARI's comparison
controller. It is a deterministic, bounded, pure-Python high-level local
planner. It emits an ENU velocity `NavigationIntent`; it does not command
motors, integrate vehicle physics, or alter pose. The validated geometric
low-level controller remains authoritative for converting later position or
velocity targets into a physical wrench, the runtime shield remains
authoritative for safety intervention, and PhysX remains authoritative for
motion in simulation.

The policy accepts only:

- `BeliefState`: the Phase 5 estimated ENU position, velocity, covariance
  trace, and estimator health;
- `NavigationObservation`: GNSS availability state, measured optical-flow
  validity/quality, measured down-range validity/value, upstream local
  obstacle products, and explicitly identified map priors;
- an ENU mission target; and
- optionally, the previous high-level intent for the control-effort term.

It has no reference-pose, ground-truth, Isaac, or physics API. `SensorTruth`
is deliberately absent from the navigation package. Replaying the same values
produces an equal immutable decision.

`intent_to_position_setpoint` is the strict common bridge into the existing
`GeometricPositionController`: it integrates a bounded `AUTO` ENU velocity over
a configured lookahead and maps only zero `HOLD` to the current estimated
position. `FAILSAFE` remains a distinct FSM/execution path and is rejected here,
as are other modes or yaw semantics that need a dedicated executor. A
cross-package pure test passes a real planner decision through this bridge and
the existing controller and checks its bounded finite physical command. This
proves interface composition only. Closed-loop wrench application and PhysX
motion remain Phase 16/20 integration evidence, not a Phase 7 claim.

`detected_obstacles` are geometric `SphereObstacle` products provided by an
upstream perception/detection adapter. Obstacle centres supplied to this
planner must already be in ENU; body/local detections are transformed upstream
using estimated pose only, never truth. Their centres and radii are not claimed
to be simulator truth or Phase 7 perception evidence. `mapped_obstacles` are
configured ENU mission-map priors. The two namespaces must have disjoint,
stripped IDs. `LocalizationRegion` is also map-prior metadata (for example, an
area of expected floor texture); it is not a hidden truth query. Later learned
and hybrid policies receive the same ENU obstacle products and the same
observation/belief boundary for a fair comparison.

## Decision logic

Conservative gates run before local planning:

1. `CRITICAL` estimator health or covariance at/above the failsafe threshold
   emits zero `FAILSAFE`.
2. `POOR` health, covariance at/above the HOLD threshold, or a stale
   observation emits zero `HOLD`.
3. `DENIED` and `RECOVERING` GNSS are both unavailable. Mission continuation
   requires valid optical flow at/above the quality threshold, valid range
   inside the configured inclusive envelope, and covariance at/below the
   stricter denial limit. Otherwise the result is zero `HOLD`.
4. A target inside the inclusive waypoint tolerance emits explicit zero
   `HOLD` with reason `TARGET_REACHED`.

When motion is allowed, covariance continuously scales horizontal and vertical
speed. Degraded estimator health, degraded GNSS, and unavailable GNSS apply
additional conservative factors. Optical-flow quality directly affects the
denial speed. The configured horizontal motion floor prevents a far-away
target from degenerating into arbitrarily small progress; a target closer than
one horizon is capped at the target to avoid overshoot. Vertical speed uses the
same uncertainty, GNSS, and candidate scales and has no independent bypass.

The planner evaluates a fixed Cartesian grid of at most 64 heading/speed
candidates. Environment work is additionally bounded by configured obstacle
and localization-region counts. Candidate order is stable and its index is the
final tie-breaker.

For each candidate the implemented objective is

```text
J = w_path * path_length
  + w_uncertainty * predicted_localization_uncertainty
  + w_obstacle * collision_risk
  + w_control * control_effort
```

Here `path_length` is the straight-line route length remaining at the planning
horizon. This finite-horizon cost-to-go both retains a physical path-length
meaning and rewards progress; using flown-segment plus remaining distance
would make every collinear speed tie. Predicted uncertainty starts from the
estimator trace, adds a bounded motion/horizon growth heuristic, and subtracts
only configured flow, usable-range, and route-specific localization-prior
credits. This predicted value ranks candidates only; it never replaces or
feeds back into the estimator covariance.

Obstacle risk uses minimum three-dimensional distance from each obstacle
centre to the full swept candidate segment, minus obstacle radius, vehicle
radius, and collision margin. Intersecting candidates are marked blocked and
cannot be selected. Near-clearance risk is continuous and capped. With no
obstacles, minimum clearance is explicitly `None` rather than a fabricated
distance.

An observability region contributes only when a candidate segment intersects
it, so the active-localization term can select a real detour rather than adding
the same decorative scalar to every route. Every raw term, weighted term,
total, endpoint, clearance, observability gain, block flag, and selected index
is retained in `ClassicalDecision` for audit.

## Configuration and boundedness

[`configs/navigation/classical.yaml`](../configs/navigation/classical.yaml)
uses SI units and a 14-candidate default grid (seven headings by two speed
scales), small enough for laptop execution. The loader rejects duplicate or
unknown YAML keys. The frozen configuration rejects booleans masquerading as
numbers, non-finite values, overflow-prone derived values, inconsistent
thresholds, speed scales below the declared motion floor, duplicate candidates,
and excessive candidate/environment bounds. Runtime geometry and weighted
arithmetic are checked for representability before a decision is returned; the
stateless planner cannot be partially mutated by a rejected call.

## Evidence and limitations

The pure tests cover objective arithmetic, route-changing active localization,
swept obstacle avoidance, stable ties, unavailable-GNSS continuation and exact
support boundaries, HOLD/FAILSAFE/staleness equalities, future timestamps,
uncertainty speed scaling and the motion floor, vertical scaling, target-near
behavior, strict configuration, forged-audit rejection, absurd geometry,
bounded inputs, exact replay, and a deterministic evaluator-only denied-GNSS
kinematic rollout.

The rollout proves only high-level deterministic mission progress across this
pure interface. It is not an Isaac smoke test, a full-mission acceptance run,
an estimator accuracy result, or evidence that an upstream obstacle detector
achieves a particular precision/recall. Phase 7 also uses a local finite
horizon, spherical obstacle abstractions, a flat-ground down-range assumption,
and configured observability priors; it does not claim global optimality.
