"""SI setpoints for the physical recorder demonstration; no simulator imports."""


def flight_target(time_s: float) -> tuple[float, float, float]:
    """Take off, translate, return and descend at 0.32 metres per second."""
    if time_s < 0.5:
        altitude = 0.08
    elif time_s < 38.0:
        altitude = 2.0
    else:
        altitude = max(0.08, 2.0 - 0.32 * (time_s - 38.0))
    return (1.0 if 10.0 <= time_s < 28.0 else 0.0, 0.0, altitude)
