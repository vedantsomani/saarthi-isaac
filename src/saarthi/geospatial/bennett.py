"""Asset-free Bennett geospatial fallback with deterministic local coordinates."""
from __future__ import annotations
from dataclasses import dataclass
import math

@dataclass(frozen=True, slots=True)
class GeoPoint:
    latitude_deg: float
    longitude_deg: float

def haversine_m(a: GeoPoint, b: GeoPoint) -> float:
    radius = 6371000.0; lat1, lat2 = math.radians(a.latitude_deg), math.radians(b.latitude_deg)
    dlat, dlon = lat2-lat1, math.radians(b.longitude_deg-a.longitude_deg)
    h = math.sin(dlat/2)**2 + math.cos(lat1)*math.cos(lat2)*math.sin(dlon/2)**2
    return 2*radius*math.asin(math.sqrt(min(1.0, h)))

class BennettEnvironment:
    """Recognizable-coordinate fallback; no external tiles or assets required."""
    origin = GeoPoint(37.3352, -79.5186)
    def __init__(self, *, seed: int = 29) -> None:
        if type(seed) is not int or seed < 0: raise ValueError("seed must be non-negative")
        self.seed = seed
    def local_to_geo(self, east_m: float, north_m: float) -> GeoPoint:
        return GeoPoint(self.origin.latitude_deg + north_m/111320.0, self.origin.longitude_deg + east_m/(111320.0*math.cos(math.radians(self.origin.latitude_deg))))
    def geo_to_local(self, point: GeoPoint) -> tuple[float, float]:
        return ((point.longitude_deg-self.origin.longitude_deg)*111320.0*math.cos(math.radians(self.origin.latitude_deg)), (point.latitude_deg-self.origin.latitude_deg)*111320.0)
