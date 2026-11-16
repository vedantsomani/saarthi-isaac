"""Solar position (NOAA spreadsheet algorithm; ~0.01 deg in 1800-2100, ignoring refraction < 1 deg
near the horizon). Used to place the Unreal sun for a chosen date/time over the site, so lighting
and shadows match the real sky at that place and time. Visual only: no sensor uses it.
"""
from __future__ import annotations

from datetime import datetime, timedelta, timezone
import math

# Bennett University, Greater Noida (approximate campus centroid from public maps; not surveyed).
BENNETT_LAT_DEG = 28.450
BENNETT_LON_DEG = 77.584
IST = timezone(timedelta(hours=5, minutes=30))


def sun_position(when: datetime, lat_deg: float = BENNETT_LAT_DEG, lon_deg: float = BENNETT_LON_DEG):
    """(azimuth deg clockwise from true north, elevation deg above horizon). `when` must be tz-aware."""
    if when.tzinfo is None:
        raise ValueError("timezone-aware datetime required")
    utc = when.astimezone(timezone.utc)
    jd = (utc - datetime(2000, 1, 1, 12, tzinfo=timezone.utc)).total_seconds() / 86400.0 + 2451545.0
    jc = (jd - 2451545.0) / 36525.0
    l0 = (280.46646 + jc * (36000.76983 + jc * 0.0003032)) % 360
    m = 357.52911 + jc * (35999.05029 - 0.0001537 * jc)
    e = 0.016708634 - jc * (0.000042037 + 0.0000001267 * jc)
    mr = math.radians(m)
    c = (math.sin(mr) * (1.914602 - jc * (0.004817 + 0.000014 * jc)) + math.sin(2 * mr) * (0.019993 - 0.000101 * jc)
         + math.sin(3 * mr) * 0.000289)
    true_long = l0 + c
    omega = 125.04 - 1934.136 * jc
    app_long = true_long - 0.00569 - 0.00478 * math.sin(math.radians(omega))
    eps0 = 23 + (26 + (21.448 - jc * (46.815 + jc * (0.00059 - jc * 0.001813))) / 60) / 60
    eps = eps0 + 0.00256 * math.cos(math.radians(omega))
    decl = math.degrees(math.asin(math.sin(math.radians(eps)) * math.sin(math.radians(app_long))))
    y = math.tan(math.radians(eps / 2)) ** 2
    l0r = math.radians(l0)
    eq_time = 4 * math.degrees(y * math.sin(2 * l0r) - 2 * e * math.sin(mr) + 4 * e * y * math.sin(mr) * math.cos(2 * l0r)
                               - 0.5 * y * y * math.sin(4 * l0r) - 1.25 * e * e * math.sin(2 * mr))
    minutes = utc.hour * 60 + utc.minute + utc.second / 60 + utc.microsecond / 6e7
    true_solar = (minutes + eq_time + 4 * lon_deg) % 1440
    hour_angle = true_solar / 4 - 180 if true_solar >= 0 else true_solar / 4 + 180
    lat, dec, ha = math.radians(lat_deg), math.radians(decl), math.radians(hour_angle)
    cos_zen = math.sin(lat) * math.sin(dec) + math.cos(lat) * math.cos(dec) * math.cos(ha)
    zen = math.degrees(math.acos(max(-1.0, min(1.0, cos_zen))))
    az = math.degrees(math.atan2(math.sin(ha), math.cos(ha) * math.sin(lat) - math.tan(dec) * math.cos(lat))) + 180
    return az % 360, 90 - zen


def sun_direction_ue(azimuth_deg: float, elevation_deg: float):
    """Unit vector in Unreal world (X north, Y east, Z up) pointing FROM the ground TO the sun."""
    a, el = math.radians(azimuth_deg), math.radians(elevation_deg)
    return (math.cos(el) * math.cos(a), math.cos(el) * math.sin(a), math.sin(el))
