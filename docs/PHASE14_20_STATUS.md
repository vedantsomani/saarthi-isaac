# Phases 14–20 implementation status

Phases 14–20 now close the PRAHARI application/integration path while retaining
strict claim boundaries:

- Bennett ENU/WGS84 transforms and an OSM-boundary fallback with approximate local
  masses are tested; surveyed buildings and streamed photogrammetry are not claimed.
- Configured, replayable, and best-effort live weather share one SI force contract;
  the demo applies drag/gust force physically through the Crazyflie body wrench.
- MANUAL/HOLD/AUTO/RTL/LAND keyboard and button commands share one validated API.
- The infrastructure-assessment mission produces typed, geotagged findings and
  truth-labeled evaluator reports; the detector is deterministic synthetic evidence,
  not open-world perception.
- HIL provides CRC-checked memory/UDP/optional-serial transport plus a mock FC; no
  connected H7 or physical serial evidence is claimed.
- The complete fixed-size C11 P1–P8 monitor/shield matches Python over 10,000 host
  steps; host DLL size/latency are not MCU resource or WCET measurements.
- The Phase 20 single-drone Kit demo physically flies the five-point Bennett
  inspection story, demonstrates denial, uncertainty, flow, weather, shield
  containment, return, landing, and `COMPLETE`; the clean headless rerun records
  all predicates with `git_dirty=false`. The clean windowed retry is separately
  blocked by the host PhysX CUDA shim before receipt.

The historical windowed acceptance used 4,485 MiB peak GPU memory on the
validated 8 GB laptop GPU and passed its mission predicates. The clean headless
acceptance is the current reproducibility artifact. Exact commands, measurements,
artifacts, and visualization limitations are in `PROFESSOR_DEMO.md` and
`PRAHARI_STATUS.md`. Generated simulator logs, screenshots, reports, caches, and
models remain ignored by Git.
