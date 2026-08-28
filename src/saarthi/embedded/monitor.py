from __future__ import annotations
def monitor_flight_envelope(*, altitude_m: float, speed_mps: float, min_altitude_m: float = .1, max_altitude_m: float = 30., max_speed_mps: float = 5.) -> bool:
    values = (altitude_m, speed_mps, min_altitude_m, max_altitude_m, max_speed_mps)
    if any(not isinstance(v, (int,float)) for v in values): raise ValueError("monitor inputs must be numeric")
    return min_altitude_m <= altitude_m <= max_altitude_m and 0 <= speed_mps <= max_speed_mps
