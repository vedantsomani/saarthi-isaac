# Phase 17 infrastructure assessment

PRAHARI's v1 application layer performs deterministic infrastructure assessment
over known/simulated anomalies. It validates an operator-selected area and weather,
exposes its route through the existing `MissionManager`, collects typed sensor
evidence, records lightweight threshold detections, geotags findings, and writes
final JSON and CSV reports.

## Workflow and interfaces

The pure mission path is:

`selected area -> readiness -> route progression -> SensorEvidence -> AnomalyDetector -> finding -> report`

Readiness checks battery state, estimator availability, a GNSS-denial localization
fallback, wind, gust, precipitation, and visibility. Route points must lie inside
the selected ENU area and its altitude limits. A report cannot be finalized until
all route points have progressed through the preserved mission manager.

`ThresholdAnomalyDetector` is replaceable through the `AnomalyDetector` protocol.
It accepts only evidence and the preserved `FlightState`; its signature contains no
simulator truth. Evidence stores an ID, timestamp, estimated vehicle position,
relative detected position, anomaly hint/score, sensor source, and optional evidence
URI. The initial kinds cover thermal hotspots, damaged-panel markers, blocked routes,
standing water, damaged rooftop objects, and unexpected obstructions.

## Evaluation trust boundary

`GroundTruthAnomaly` is passed only to `InspectionEvaluator` after detections have
been produced. The evaluator performs one-to-one, same-kind, bounded-radius matching
and computes false positives, misses, precision, recall, and ENU geotag error. JSON
and CSV fields derived from truth are named `_evaluation_only`.

Both estimated and evaluator-only positions are recorded in local ENU metres and as
WGS84 latitude/longitude/altitude through the Phase 14 Bennett transform. Findings
also store confidence, source, evidence reference, timestamp, and exact FSM state.

## Deterministic Bennett trial

Run:

```bat
scripts\run_inspection_trial.bat --output-dir logs\inspection\phase17
```

The configured scenario is `configs/inspection/bennett_demo.yaml`. It contains five
logical route points, three known evaluator targets, five sensor-evidence events,
one intentionally sub-threshold event, and one intentional false positive. Reports
are written as `inspection_report.json` and `inspection_findings.csv` under the
ignored output directory.

The verified trial produced four detections: three matches, one false positive, no
misses, 0.75 evaluator precision, 1.0 evaluator recall, and 0.240370 m mean matched
geotag error. These numbers validate the reporting/evaluation path; they are not an
open-world detector benchmark.

## Claim boundary

The Phase 17 launcher advances route points logically and does not claim physical
flight. Phase 20 must traverse the same route through PhysX, adapt through the
existing localization/weather/obstacle layers, return, and land. The configured
anomaly-kind hints are synthetic marker/measurement products, not learned RGB or
thermal recognition. `sim://` evidence URIs are stable simulator references, not
curated image files. No open-world perception, surveyed campus defects, or real
infrastructure condition is claimed.
