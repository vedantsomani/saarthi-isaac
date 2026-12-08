"""Dependency-light conversion for the native offline Unreal scenario editor.

Unreal uses centimetres X north / Y east / Z up. GPS origin is the launch point,
not world zero. A fictional local scene can be positioned in WGS84 without
claiming its generated buildings are real buildings at that location.
"""
import math

from saarthi.geospatial.bennett import GeoPoint
from saarthi.geospatial.earth import EarthFrame
from saarthi.simcore.foothills import ORIGIN, START_NED


def scenario_from_zones(zones):
    frame = EarthFrame(GeoPoint(**ORIGIN))
    denied = []
    names = set()
    if len(zones)>64:
        raise ValueError("Use at most 64 GPS-denied regions")
    for zone in zones:
        name,location,scale = zone["name"],zone["location_cm"],zone["scale"]
        if not isinstance(name,str) or not name.strip() or len(name)>100 or name in names:
            raise ValueError("Use unique nonempty region labels of at most 100 characters")
        names.add(name)
        if len(location)!=3 or len(scale)!=3 or any(type(v) not in (int,float) or not math.isfinite(v) for v in (*location,*scale)):
            raise ValueError(f"{name}: position and scale must contain three finite numbers")
        if min(scale)<=0 or not all(math.isclose(scale[0],s,rel_tol=1e-5) for s in scale):
            raise ValueError(f"{name}: use uniform positive scale for a spherical region")
        point = frame.ned_to_geo(location[0]/100-START_NED[0], location[1]/100-START_NED[1],
                                 -location[2]/100-START_NED[2])
        denied.append({"name":name,"radius_m":scale[0]/2,
                       "center":{"latitude_deg":point.latitude_deg,"longitude_deg":point.longitude_deg,
                                 "altitude_m":point.altitude_m}})
    return {"schema":"saarthi.gnss.v1","origin":dict(ORIGIN),"receiver":{},"denied":denied}
