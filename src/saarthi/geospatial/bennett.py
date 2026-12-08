"""WGS84 Bennett University provider and collision-proxy fallback world."""

from __future__ import annotations

from dataclasses import dataclass
import math
from pathlib import Path
from typing import Protocol


WGS84_A_M = 6_378_137.0
WGS84_E2 = 6.69437999014e-3


@dataclass(frozen=True, slots=True)
class GeoPoint:
    latitude_deg: float
    longitude_deg: float
    altitude_m: float = 0.0

    def __post_init__(self) -> None:
        for name in ("latitude_deg", "longitude_deg", "altitude_m"):
            value = getattr(self, name)
            if type(value) not in (int, float) or type(value) is bool or not math.isfinite(value):
                raise ValueError(f"{name} must be finite numeric")
        if not -90.0 <= self.latitude_deg <= 90.0 or not -180.0 <= self.longitude_deg <= 180.0:
            raise ValueError("invalid WGS84 latitude/longitude")


@dataclass(frozen=True, slots=True)
class CampusFeature:
    feature_id: str
    kind: str
    center_enu_m: tuple[float, float, float]
    size_enu_m: tuple[float, float, float]
    yaw_deg: float
    collision: bool
    provenance: str

    def __post_init__(self) -> None:
        if not self.feature_id or self.kind not in {"building", "road", "field", "launch_zone", "boundary"}:
            raise ValueError("invalid campus feature identity")
        if len(self.center_enu_m) != 3 or len(self.size_enu_m) != 3 or any(value <= 0.0 for value in self.size_enu_m):
            raise ValueError("campus feature dimensions must be positive ENU triples")
        if type(self.collision) is not bool or not self.provenance:
            raise ValueError("campus feature provenance/collision fields are required")


@dataclass(frozen=True, slots=True)
class GeospatialCapability:
    geospatial_schema_installed: bool
    cesium_extension_installed: bool
    cesium_token_available: bool

    @property
    def live_streaming_available(self) -> bool:
        return self.cesium_extension_installed and self.cesium_token_available


class GeospatialProvider(Protocol):
    provider_name: str
    origin: GeoPoint
    def features(self) -> tuple[CampusFeature, ...]: ...


def haversine_m(a: GeoPoint, b: GeoPoint) -> float:
    radius = 6_371_000.0
    lat1, lat2 = math.radians(a.latitude_deg), math.radians(b.latitude_deg)
    dlat, dlon = lat2 - lat1, math.radians(b.longitude_deg - a.longitude_deg)
    h = math.sin(dlat / 2) ** 2 + math.cos(lat1) * math.cos(lat2) * math.sin(dlon / 2) ** 2
    return 2 * radius * math.asin(math.sqrt(min(1.0, h)))


def _ecef(point: GeoPoint) -> tuple[float, float, float]:
    latitude, longitude = math.radians(point.latitude_deg), math.radians(point.longitude_deg)
    sin_lat, cos_lat = math.sin(latitude), math.cos(latitude)
    radius = WGS84_A_M / math.sqrt(1.0 - WGS84_E2 * sin_lat * sin_lat)
    return (
        (radius + point.altitude_m) * cos_lat * math.cos(longitude),
        (radius + point.altitude_m) * cos_lat * math.sin(longitude),
        (radius * (1.0 - WGS84_E2) + point.altitude_m) * sin_lat,
    )


def _geodetic(x: float, y: float, z: float) -> GeoPoint:
    if not all(math.isfinite(v) for v in (x, y, z)) or math.hypot(x, y, z) < 1.0:
        raise ValueError("ECEF point must be finite and outside Earth's centre")
    longitude = math.atan2(y, x)
    horizontal = math.hypot(x, y)
    if horizontal < 1e-8:
        return GeoPoint(math.copysign(90., z), 0., abs(z) - WGS84_A_M * math.sqrt(1 - WGS84_E2))
    latitude = math.atan2(z, horizontal * (1.0 - WGS84_E2))
    altitude = 0.0
    for _ in range(10):
        sin_lat = math.sin(latitude)
        radius = WGS84_A_M / math.sqrt(1.0 - WGS84_E2 * sin_lat * sin_lat)
        altitude = (horizontal / math.cos(latitude) - radius if abs(math.cos(latitude)) > .5
                    else z / math.sin(latitude) - radius * (1 - WGS84_E2))
        next_latitude = math.atan2(z, horizontal * (1.0 - WGS84_E2 * radius / (radius + altitude)))
        if abs(next_latitude - latitude) < 1e-14:
            latitude = next_latitude
            break
        latitude = next_latitude
    return GeoPoint(math.degrees(latitude), math.degrees(longitude), altitude)


class BennettEnvironment:
    """Correctly georeferenced local fallback for Bennett University.

    The campus boundary is OpenStreetMap way 547845046 (ODbL). Building masses
    are explicitly marked local approximations because OSM currently exposes
    the university boundary but not surveyed building footprints.
    """

    provider_name = "LOCAL_OSM_BOUNDARY_APPROXIMATE_MASSES"
    origin = GeoPoint(28.4506430, 77.5837983, 0.0)
    osm_way_id = 547845046
    campus_boundary_wgs84 = (
        GeoPoint(28.4476976, 77.5823917), GeoPoint(28.4493920, 77.5854001),
        GeoPoint(28.4486270, 77.5859856), GeoPoint(28.4497780, 77.5881565),
        GeoPoint(28.4535884, 77.5854652), GeoPoint(28.4514437, 77.5824893),
        GeoPoint(28.4519084, 77.5821396), GeoPoint(28.4515367, 77.5815054),
        GeoPoint(28.4523373, 77.5805541), GeoPoint(28.4517225, 77.5794402),
    )

    def __init__(self, *, seed: int = 29) -> None:
        if type(seed) is not int or seed < 0:
            raise ValueError("seed must be non-negative")
        self.seed = seed
        self._origin_ecef = _ecef(self.origin)
        self._latitude = math.radians(self.origin.latitude_deg)
        self._longitude = math.radians(self.origin.longitude_deg)

    def geo_to_local(self, point: GeoPoint) -> tuple[float, float, float]:
        x, y, z = _ecef(point)
        dx, dy, dz = x - self._origin_ecef[0], y - self._origin_ecef[1], z - self._origin_ecef[2]
        sin_lat, cos_lat = math.sin(self._latitude), math.cos(self._latitude)
        sin_lon, cos_lon = math.sin(self._longitude), math.cos(self._longitude)
        east = -sin_lon * dx + cos_lon * dy
        north = -sin_lat * cos_lon * dx - sin_lat * sin_lon * dy + cos_lat * dz
        up = cos_lat * cos_lon * dx + cos_lat * sin_lon * dy + sin_lat * dz
        return east, north, up

    def local_to_geo(self, east_m: float, north_m: float, up_m: float = 0.0) -> GeoPoint:
        if any(type(value) not in (int, float) or type(value) is bool or not math.isfinite(value) for value in (east_m, north_m, up_m)):
            raise ValueError("local ENU coordinates must be finite numeric")
        sin_lat, cos_lat = math.sin(self._latitude), math.cos(self._latitude)
        sin_lon, cos_lon = math.sin(self._longitude), math.cos(self._longitude)
        dx = -sin_lon * east_m - sin_lat * cos_lon * north_m + cos_lat * cos_lon * up_m
        dy = cos_lon * east_m - sin_lat * sin_lon * north_m + cos_lat * sin_lon * up_m
        dz = cos_lat * north_m + sin_lat * up_m
        return _geodetic(self._origin_ecef[0] + dx, self._origin_ecef[1] + dy, self._origin_ecef[2] + dz)

    def campus_boundary_enu(self) -> tuple[tuple[float, float, float], ...]:
        return tuple(self.geo_to_local(point) for point in self.campus_boundary_wgs84)

    def features(self) -> tuple[CampusFeature, ...]:
        # Approximate masses are presentation/collision fallback only. Their
        # labels avoid asserting surveyed building identity.
        approximation = "LOCAL_APPROXIMATION_NOT_SURVEYED"
        return (
            CampusFeature("academic_mass_a", "building", (-40.0, 35.0, 12.0), (105.0, 42.0, 24.0), -18.0, True, approximation),
            CampusFeature("academic_mass_b", "building", (65.0, 85.0, 15.0), (85.0, 35.0, 30.0), -18.0, True, approximation),
            CampusFeature("hostel_mass_a", "building", (-135.0, 130.0, 18.0), (105.0, 32.0, 36.0), -12.0, True, approximation),
            CampusFeature("hostel_mass_b", "building", (-135.0, 185.0, 18.0), (105.0, 32.0, 36.0), -12.0, True, approximation),
            CampusFeature("central_field", "field", (35.0, -80.0, 0.05), (150.0, 95.0, 0.1), 0.0, False, approximation),
            CampusFeature("main_road", "road", (15.0, -5.0, 0.06), (420.0, 10.0, 0.12), -18.0, False, approximation),
            CampusFeature("launch_zone", "launch_zone", (-10.0, -135.0, 0.08), (18.0, 18.0, 0.16), 0.0, False, approximation),
        )


def detect_geospatial_capability(extension_roots: tuple[str | Path, ...], *, token: str | None) -> GeospatialCapability:
    names: list[str] = []
    for root in extension_roots:
        path = Path(root)
        if path.is_dir():
            names.extend(child.name.lower() for child in path.iterdir() if child.is_dir())
    return GeospatialCapability(
        geospatial_schema_installed=any("schema.geospatial" in name for name in names),
        cesium_extension_installed=any(name.startswith("cesium.omniverse") for name in names),
        cesium_token_available=bool(token and token.strip()),
    )
