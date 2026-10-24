# PRAHARI architecture

The optional C flight recorder architecture and diagnostic truth boundary are
documented in [BLACKBOX_ARCHITECTURE.md](BLACKBOX_ARCHITECTURE.md). It reuses the
simulator adapter/controller in a separate runner; all mission and shield interfaces
retain their existing behavior.

## Research architecture and trust boundary

PRAHARI extends, rather than replaces, the verified Saarthi v0.1 physical-flight
baseline. The target execution path is:

```text
simulated environment + disturbances
                 |
              sensors
                 |
              estimator
                 |
             belief state
                 |
       +---------+---------+
       |         |         |
 classical   point RL   belief RL
       +---------+---------+
                 |
       proposed navigation intent
                 |
          PRAHARI shield
                 |
       safe navigation setpoint
                 |
     classical inner controller
                 |
               PhysX
                 |
               drone
```

Navigation policies may consume simulated sensor messages, estimator outputs, mission
context, and configured safety context. They must not consume simulator ground-truth
position during research evaluation. Ground truth is reserved for the simulator,
evaluator, metrics, and visualization/debugging explicitly labeled as ground truth.
The GNSS fault injector consumes only typed sensor measurements and cannot read truth.
The v0.1 geometric obstacle detector uses configured obstacle geometry;
it remains valid only as baseline plumbing and must not be used as PRAHARI research
perception evidence.

The runtime shield owns bounded safety decisions over navigation intent (`vx`, `vy`,
vertical/altitude rate, yaw rate, and mode intent). It does not command motor PWM.
The existing deterministic controller continues to produce physical body wrench, and
PhysX remains the only mechanism for mission movement.

Formal claims apply only to explicit finite abstractions and their documented
assumptions. Simulator and future HIL results are empirical validation, not guarantees
for unmodeled dynamics, unknown obstacles, estimator mismatch, arbitrary weather,
hardware timing, or physical-world perception.

## v0.1 design goals

v0.1 prioritizes deterministic behavior, inspectable state transitions, real PhysX movement, laptop performance, and clean separation between simulator-dependent and simulator-independent code.

```text
YAML configuration
       |
       v
Mission runner ---> deterministic FSM ---> transition CSV
       |                  |
       |                  v
       |           target selection <--- mission manager
       |                  ^                    |
       |                  |                    v
       |           obstacle detector ---> avoidance waypoint
       |                  |
       v                  v
geometric controller --> body thrust/moment
                               |
                               v
                  Isaac Lab Crazyflie articulation
                               |
                               v
                    PhysX state (pose/velocity)
                               |
                  +------------+-------------+
                  |                          |
             safety monitor             telemetry/metrics
```

## Components

### Simulation

`saarthi.sim.world.SaarthiWorld` creates a single `SimulationContext`, ground plane, modest dome/distant lighting, green home pad, colored waypoint markers, scale-reference posts, three static colliders, a fixed classroom camera, and the official `CRAZYFLIE_CFG` asset.

`saarthi.sim.vehicle.CrazyflieVehicle` is the narrow Isaac Lab boundary. It reads the articulation's root pose and velocities and applies aggregate body thrust/moment through `permanent_wrench_composer.set_forces_and_torques_index`, matching the stock direct quadcopter task's actuation abstraction. It also converts Isaac Lab 3.0's XYZW quaternion buffer to the controller's WXYZ convention.

### Control

`GeometricPositionController` computes:

1. position/velocity feedback in the world frame;
2. a bounded desired acceleration and body-z direction;
3. desired roll/pitch with fixed yaw reference;
4. attitude and angular-rate feedback moment;
5. bounded collective thrust and body moment.

The four `control_*` telemetry fields are the equivalent X-configuration motor mix. PhysX receives the aggregate wrench, exactly as the stock Isaac Lab direct environment does; the vehicle is never teleported during the mission.

### Autonomy

`FlightStateMachine` is a table-driven deterministic automaton. `MissionManager` owns only navigation waypoint order. `StabilityGate` requires position and speed tolerances to remain satisfied for a duration, preventing single-sample state changes. `SafetyMonitor` enforces finite values, geofence, altitude, speed, and tilt limits.

### Sensing and estimation

The Phase 4 `SensorSuite` converts caller-supplied `SensorTruth`, intended for a
later simulator adapter, into delayed immutable IMU, processed-flow, range, and GNSS
messages. Research policies never receive that truth input. The Phase 5
`BeliefEstimator` consumes delivered messages plus
a separately estimated world-from-body attitude and produces a six-state ENU belief,
full covariance, position-covariance trace, and shield-compatible estimator health.
Its bounded fixed-lag queue orders acquisition times without applying measurements
retrospectively. Detailed assumptions and claim boundaries are in `SENSORS.md` and
`ESTIMATION.md`.

The Phase 6 `GnssFaultInjector` sits after GNSS measurement generation and before the
estimator. It applies a finite hashed plan without accepting `SensorTruth`, records an
immutable decision for every accepted acquisition, and strips numeric payloads during
denial/recovery. Effective manifest denial is the union of upstream Phase 4 GNSS
denial and the injected plan. Detailed resolution, replay, and claim boundaries are
in `FAULT_INJECTION.md`.

### Strong classical navigation

The Phase 7 `ClassicalPlanner` is algorithm **C**, the strong classical research
comparator. It consumes only the Phase 5 `BeliefState`, measurement-derived
`NavigationObservation`, explicit ENU map priors, the mission target, and an optional
previous intent. A bounded deterministic candidate grid evaluates the required path
length, predicted localization uncertainty, swept collision risk, and control-effort
terms. Uncertainty scales all-axis motion; unavailable GNSS permits continuation only
with usable optical flow, range, and covariance. Route-specific observability priors
can produce an auditable active-localization detour.

The shared `intent_to_position_setpoint` bridge feeds bounded AUTO/HOLD decisions to
the unchanged `GeometricPositionController`. FAILSAFE and other FSM modes remain
distinct executor paths. This pure composition does not itself prove closed-loop
PhysX behavior; later runner/demo phases provide that evidence. The exact trust and
claim boundary is in `CLASSICAL_BASELINE.md`.

### Lightweight RL training world

Phase 8 provides a separate vectorized Isaac Lab `DirectRLEnv` for learning
high-level navigation. It uses an asset-free 30 g procedural rigid body, floor,
static spherical obstacle, randomized starts/goals, textured and untextured
observability regions, bounded wind/gust, GNSS denial, degraded/dropout flow,
and sensor noise. A stateless key over seed, environment, episode, step, and
field makes resets and fault products independent of reset order, vector count,
and Torch's global RNG.

The policy controls only a bounded ENU local velocity/local-goal intent. A Torch
port with scalar parity to `GeometricPositionController` recomputes aggregate
body thrust/moment every physics substep. The point observation schema excludes
covariance; the belief schema appends four declared covariance summaries to the
unchanged point prefix. Ground truth remains private to physics and evaluators.
The procedural body is lightweight training infrastructure, not a substitute
for the official Crazyflie professor/evaluation plant. Configuration, measured
capacity, and claim boundaries are documented in `RL_ENVIRONMENT.md`.

### Obstacle event

`ObstacleDetector` is a deterministic geometric proximity sensor. It projects configured obstacles into the current forward corridor. At the configured safety distance it generates an avoidance waypoint on the left side of the blocking obstacle. The controller physically flies to that waypoint; reaching it emits `path_clear` and restores the interrupted mission target.

This is deliberately simple for v0.1. A raycast or depth-camera implementation can later replace the detector without changing FSM events.

### Telemetry and metrics

`TelemetryLogger` writes one flight sample per configured decimation step and a separate transition CSV. `MissionMetrics` computes success, mission time, collisions, waypoint rate, trajectory error statistics, transition count, simulation FPS, and real-time factor. The summary additionally captures `nvidia-smi` GPU memory/utilization when available.

### Infrastructure assessment

Phase 17 adds an application layer without changing the flight FSM names. An
operator-selected ENU area and configured weather pass a readiness gate, then the
inspection route uses the existing `MissionManager`. A replaceable detector consumes
only typed sensor evidence and current `FlightState`. Simulator anomaly truth is
isolated in a post-detection evaluator that performs one-to-one matching, produces
clearly labeled evaluation metrics, and geotags estimated/truth positions through
the Bennett WGS84 transform. Final JSON/CSV reports retain confidence, evidence
references, source, timestamp, mission state, and geotag error.

### Professor-demo integration

Phase 20 composes the verified layers in a separate single-drone runner. The official
Crazyflie articulation is driven only by the geometric controller's body thrust and
moment, with world-frame weather drag rotated into the measured body frame before the
combined wrench reaches PhysX. Simulator truth terminates at sensor generation,
evaluation, collision/safety metrics, and visualization; the classical planner sees
the translational belief and measurement-derived navigation observation.

The visible `omni.ui` dashboard and `carb.input` keyboard adapter only enqueue typed
commands into the same `FlightCommandAPI`. Deterministic acceptance locks external
controls; `--operator` enables both UI and keyboard without duplicating state logic.
The orchestration preserves every FSM state/event name and physically executes the
inspection route, denial/recovery, weather/gust, controlled unsafe proposal, shield
containment, RTL, and landing. `DemoAudit` derives success from observed modes, FSM
states, sensor/belief changes, applied force, intervention records, findings, route,
collisions, and safety metrics rather than from the story schedule.

The Bennett scene is an explicitly labeled OSM-boundary/approximate-mass fallback
with lightweight presentation props; it is not a surveyed campus model. Inspection
evidence is deterministic and typed, not open-world visual perception. Detailed
integration evidence and limitations are in `PROFESSOR_DEMO.md`.

## Runtime sequence

1. `AppLauncher` starts Kit with `kit` visualization or `none` for headless.
2. The arena and official Crazyflie spawn; `SimulationContext.reset()` initializes PhysX.
3. The runner samples state, evaluates safety/FSM events, selects a target, computes a bounded command, logs telemetry, applies the command, steps physics, and updates articulation buffers.
4. On `COMPLETE`, `FAILSAFE`, or maximum mission time, summary files are flushed and `SimulationApp.close()` performs normal shutdown.

## PRAHARI research variants

- **C — Classical:** the Phase 7 uncertainty-aware local planner.
- **P — Point RL:** PPO receives point-estimate navigation observations without covariance magnitude.
- **B — Belief RL:** matched PPO additionally receives the declared covariance/health features.
- **BS — Belief RL + shield:** the identical B checkpoint is passed through the PRAHARI runtime shield.
- **CS — Classical + shield (optional):** C through the same shield, used only when measuring policy-independent shield effects.

All research variants share sensor/fault scenarios, estimator, mission target,
high-level action bounds, intent-to-setpoint semantics, inner controller, physics, and
evaluation seeds unless a declared ablation changes one item. The preserved v0.1
controller/FSM run remains plumbing evidence, not algorithm C.
