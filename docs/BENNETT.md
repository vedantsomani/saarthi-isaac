# Phase 14 Bennett georeferenced world

## Verified location and source

The local tangent-frame origin is Bennett University, TechZone II, Greater
Noida: WGS84 `28.4506430, 77.5837983`. The former fallback coordinate
`37.3352, -79.5186` was in Virginia, USA and was rejected by regression tests.
The campus outline comes from OpenStreetMap way `547845046` (OpenStreetMap
contributors, ODbL), whose recorded bounds are 28.4476976–28.4535884 N and
77.5794402–77.5881565 E.

`BennettEnvironment` performs WGS84 geodetic ↔ ECEF ↔ local ENU conversion,
including altitude. The round trip is tested to 10 micrometres over the local
mission scale. It exposes the OSM campus boundary plus clearly labelled local
approximate building masses, road, field, and launch zone.

## Provider and physics layers

The installed Isaac Sim contains NVIDIA's
`omni.usd.schema.geospatial-0.0.1`, but no installed Cesium for Omniverse
extension was found. Live Cesium streaming also requires an ion token. The
credential-free provider therefore generates a local USD with two distinct
layers:

- visual campus boundary and presentation masses;
- dependable ground/building collision proxies near the mission area.

Approximate masses are never described as surveyed buildings or a digital
twin. The output is a georeferenced autonomous-flight simulation fallback.

```powershell
.\scripts\build_bennett_world.bat
```

Generated USD and build summary are ignored under `logs/bennett/`.

## Current official API references

- NVIDIA geospatial schema overview: https://docs.omniverse.nvidia.com/kit/docs/omni.usd.schema.geospatial/latest/Overview.html
- Cesium for Omniverse quickstart: https://cesium.com/learn/omniverse/omniverse-quickstart/
- Cesium for Omniverse downloads/compatibility: https://cesium.com/downloads
- OpenStreetMap object API: https://api.openstreetmap.org/api/0.6/way/547845046/full.json

Cesium v0.29.0 supports Kit 110 / Isaac Sim 6-class applications, but it is an
optional local installation and token-backed service. Core PRAHARI operation
does not depend on it.
