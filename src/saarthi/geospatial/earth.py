"""Double-precision WGS84 Earth coordinates, metres, ellipsoidal heights.

This supplies global positioning; it does not turn a local flat-ground plant into
a planet-wide flight dynamics or surveyed terrain model.
"""
import math

from .bennett import GeoPoint, _ecef, _geodetic


class EarthFrame:
    def __init__(self, origin: GeoPoint):
        self.origin = origin
        self._origin_ecef = _ecef(origin)
        lat, lon = math.radians(origin.latitude_deg), math.radians(origin.longitude_deg)
        s, c, sl, cl = math.sin(lat), math.cos(lat), math.sin(lon), math.cos(lon)
        self._axes = ((-s*cl, -s*sl, c), (-sl, cl, 0.), (-c*cl, -c*sl, -s))

    def ned_to_geo(self, north, east, down):
        ned = (north, east, down)
        if any(type(v) not in (int, float) or not math.isfinite(v) for v in ned):
            raise ValueError("NED coordinates must be finite numbers")
        return _geodetic(*(self._origin_ecef[i] + sum(ned[j] * self._axes[j][i] for j in range(3))
                           for i in range(3)))

    def geo_to_ned(self, point):
        delta = tuple(v - o for v, o in zip(_ecef(point), self._origin_ecef))
        return tuple(sum(v*a for v, a in zip(delta, axis)) for axis in self._axes)


geodetic_to_ecef = _ecef
ecef_to_geodetic = _geodetic
