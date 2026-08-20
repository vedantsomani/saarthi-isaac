# PRAHARI translational belief estimator

Phase 5 provides a deterministic, simulator-independent estimator between the
Phase 4 sensor boundary and navigation/shield consumers. It estimates the local
ENU translational state

```text
[east, north, up, velocity_east, velocity_north, velocity_up]
```

and a full symmetric 6 by 6 covariance matrix. `BeliefState` also exposes the
position-covariance trace and maps that trace to the shield's `EstimatorHealth`
enum. All public values use SI units and reject non-finite inputs.

## Trust and frame boundary

`BeliefEstimator` consumes only immutable `DeliveredSample` sensor messages and a
caller-supplied world-from-body attitude quaternion. It has no simulator-truth
parameter. The attitude must come from an estimator or other explicitly trusted
navigation source in a research run; using the simulator pose would violate the
ground-truth isolation contract. Attitude estimation itself is outside this phase.

World values use east/north/up. Body values use forward/left/up. Quaternions are
normalized on use and ordered w/x/y/z. The optical-flow input is the Phase 4
processed body-plane ground-velocity abstraction, not raw image flow.

## Prediction and covariance

The motion model is constant acceleration over each prediction interval. Body
specific force is rotated into ENU and gravity is subtracted from the up axis. The
state transition is the exact discrete constant-velocity transition. Covariance is
propagated as

```text
P_next = F P F' + Q
```

where `Q` is the exact interval integral for independent white-acceleration noise.
An IMU sample acquired at time `t` becomes a causal zero-order hold beginning at
`t`; it is never applied backward over the interval that ended at `t`. During an
invalid IMU sample, the last valid hold continues and the dropout is recorded.

The initial state and full covariance are versioned in
`configs/estimator/default.yaml`. The covariance is validated as positive
semidefinite, not fabricated from a confidence heuristic.

## Measurement updates

- AVAILABLE/DEGRADED GNSS updates three position and three velocity components.
  DENIED, RECOVERING, or invalid GNSS carries no values and produces no update.
- Processed optical flow constrains the measured body forward/left projections
  of ENU velocity through the attitude rotation. It does not invent a missing
  body-up measurement under roll or pitch.
- Down range constrains ENU altitude under the explicit local-flat-ground,
  near-level down-sensor assumption (`ground z = 0`).

Updates use scalar normalized-innovation gates and the Joseph covariance form.
Reported measurement quality increases the configured variance as quality falls.
The separate degraded-GNSS multiplier is deliberately conservative in addition to
quality weighting; it can be tuned in matched experiments but must remain identical
across compared policies. Estimator noise defaults are research choices informed by,
but not automatically coupled to, the Phase 4 generator configuration.

## Acquisition and delivery time

Sensor timestamps are acquisition times. Delivery timestamps are availability
times. A fixed-lag heap orders released samples by acquisition time, sensor priority,
external sequence, and local ingest order. Equal external sequence values therefore
remain deterministic and never require sensor objects to be orderable.

The watermark is `latest_delivery_time - reorder_lag_s`. Only acquisitions strictly
before it are released; an acquisition exactly on the boundary waits so all
contract-compliant equal-time deliveries can enter the heap before sensor priority is
applied. The configured 0.15 s lag covers the largest 0.10 s latency in the versioned
Phase 4 defaults. A sample delivered later than acquisition plus the configured lag is
counted and discarded. This is a bounded-latency assumption, not a general
out-of-sequence Kalman smoother. `flush()` is only for end of stream, once no earlier
acquisition can still arrive.

## Metrics and plots

`EstimatorMetrics` is an immutable snapshot containing prediction, accepted,
rejected, dropout, and out-of-sequence counts, covariance-trace history, and scalar
innovation decisions. Mutable lists are internal so per-step recording remains
linear rather than repeatedly copying the full history.

Truth is introduced only through evaluator-owned `EvaluationSample`. `rmse()` reports
root-mean-square Euclidean position and velocity vector error over trajectory samples.
`trace_plot_data()` exports deterministic table-ready points and `trace_svg()` renders
a dependency-free SVG; neither is used by filter math.

## Claim boundary

This phase establishes finite deterministic translational filtering, uncertainty
growth during measurement denial, sensor restoration updates, fixed-lag ordering,
and shield-compatible health. It is not a calibrated vehicle navigation stack. It
does not estimate attitude or IMU bias, model terrain/tilted range geometry, process
raw optical images, implement a retrospective smoother, or establish physical-flight
accuracy. Simulator integration and research trajectory results belong to later
acceptance phases.
