from __future__ import annotations
from dataclasses import dataclass
import math
@dataclass(frozen=True, slots=True)
class WeatherSample:
    wind_force_n: tuple[float,float,float]
    visibility_m: float
    precipitation: float
class DeterministicWeather:
    def __init__(self, seed: int = 29):
        if type(seed) is not int or seed < 0: raise ValueError("seed must be non-negative")
        self.seed = seed
    def sample(self, time_s: float) -> WeatherSample:
        if not math.isfinite(time_s) or time_s < 0: raise ValueError("time_s must be finite and non-negative")
        phase = self.seed * .17 + time_s / 2.5
        return WeatherSample((.035*math.sin(phase), .025*math.cos(.7*phase), 0.0), 1000.0, 0.0)
