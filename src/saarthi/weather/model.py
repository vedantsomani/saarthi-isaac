"""Deterministic configured/replay weather and optional live fallback provider."""

from __future__ import annotations

from dataclasses import dataclass, replace
import json
import math
from pathlib import Path
from typing import Any, Callable, Mapping, Protocol
from urllib.parse import urlencode
from urllib.request import Request, urlopen

import yaml


Vector3 = tuple[float, float, float]


def _finite(value: Any, field: str) -> float:
    if type(value) not in (int, float) or type(value) is bool or not math.isfinite(float(value)):
        raise ValueError(f"{field} must be finite numeric")
    return float(value)


@dataclass(frozen=True, slots=True)
class WeatherState:
    timestamp_s: float
    source: str
    temperature_c: float
    pressure_pa: float
    wind_speed_mps: float
    wind_from_deg: float
    gust_mps: float
    precipitation_mm_h: float
    cloud_cover: float
    visibility_m: float
    weather_code: int
    stale: bool = False

    def __post_init__(self) -> None:
        for field in (
            "timestamp_s", "temperature_c", "pressure_pa", "wind_speed_mps",
            "wind_from_deg", "gust_mps", "precipitation_mm_h", "cloud_cover", "visibility_m",
        ):
            object.__setattr__(self, field, _finite(getattr(self, field), field))
        if self.timestamp_s < 0.0 or self.pressure_pa <= 0.0 or self.wind_speed_mps < 0.0 or self.gust_mps < 0.0:
            raise ValueError("weather time/pressure/wind fields are out of range")
        if self.precipitation_mm_h < 0.0 or not 0.0 <= self.cloud_cover <= 1.0 or self.visibility_m <= 0.0:
            raise ValueError("weather precipitation/cloud/visibility fields are out of range")
        object.__setattr__(self, "wind_from_deg", self.wind_from_deg % 360.0)
        if type(self.source) is not str or not self.source.strip() or type(self.weather_code) is not int or type(self.stale) is not bool:
            raise ValueError("weather source/code/status fields are invalid")

    @property
    def wind_velocity_enu_mps(self) -> Vector3:
        # Meteorological direction is where wind comes from. ENU velocity points
        # toward the opposite direction.
        radians = math.radians(self.wind_from_deg)
        return (-self.wind_speed_mps * math.sin(radians), -self.wind_speed_mps * math.cos(radians), 0.0)


class WeatherProvider(Protocol):
    provider_name: str
    def sample(self, time_s: float) -> WeatherState: ...


class ConfiguredWeatherProvider:
    provider_name = "CONFIGURED"

    def __init__(self, base: WeatherState, *, seed: int = 29, turbulence_mps: float = 0.0, gust_period_s: float = 8.0) -> None:
        if type(base) is not WeatherState or type(seed) is not int or seed < 0:
            raise ValueError("configured weather base/seed is invalid")
        self.base, self.seed = base, seed
        self.turbulence_mps = _finite(turbulence_mps, "turbulence_mps")
        self.gust_period_s = _finite(gust_period_s, "gust_period_s")
        if self.turbulence_mps < 0.0 or self.gust_period_s <= 0.0:
            raise ValueError("turbulence/period values are invalid")

    def sample(self, time_s: float) -> WeatherState:
        time_s = _finite(time_s, "time_s")
        if time_s < 0.0:
            raise ValueError("time_s must be non-negative")
        phase = 2.0 * math.pi * time_s / self.gust_period_s + self.seed * 0.173
        turbulence = self.turbulence_mps * (0.65 * math.sin(phase) + 0.35 * math.sin(2.37 * phase + 0.4))
        speed = max(0.0, self.base.wind_speed_mps + turbulence)
        gust = max(speed, self.base.gust_mps + max(0.0, turbulence))
        return replace(self.base, timestamp_s=time_s, source=self.provider_name, wind_speed_mps=speed, gust_mps=gust, stale=False)


class ReplayWeatherProvider:
    provider_name = "REPLAY"

    def __init__(self, samples: tuple[WeatherState, ...]) -> None:
        if not samples or any(type(sample) is not WeatherState for sample in samples):
            raise ValueError("replay requires WeatherState samples")
        if tuple(sample.timestamp_s for sample in samples) != tuple(sorted({sample.timestamp_s for sample in samples})):
            raise ValueError("replay timestamps must be strictly increasing")
        self.samples = samples

    def sample(self, time_s: float) -> WeatherState:
        time_s = _finite(time_s, "time_s")
        if time_s < 0.0:
            raise ValueError("time_s must be non-negative")
        selected = self.samples[0]
        for sample in self.samples:
            if sample.timestamp_s > time_s:
                break
            selected = sample
        return replace(selected, timestamp_s=time_s, source=self.provider_name, stale=time_s > self.samples[-1].timestamp_s)


LiveFetcher = Callable[[float, float, float], Mapping[str, Any]]


class LiveWeatherProvider:
    """Optional demo-only live provider with deterministic fallback."""

    provider_name = "LIVE_OPEN_METEO"

    def __init__(self, latitude_deg: float, longitude_deg: float, fallback: WeatherProvider, *, fetcher: LiveFetcher | None = None, timeout_s: float = 5.0) -> None:
        self.latitude_deg = _finite(latitude_deg, "latitude_deg")
        self.longitude_deg = _finite(longitude_deg, "longitude_deg")
        self.timeout_s = _finite(timeout_s, "timeout_s")
        if not -90 <= self.latitude_deg <= 90 or not -180 <= self.longitude_deg <= 180 or self.timeout_s <= 0.0:
            raise ValueError("live weather location/timeout is invalid")
        self.fallback, self.fetcher = fallback, fetcher or fetch_open_meteo
        self.last_error: str | None = None

    def sample(self, time_s: float) -> WeatherState:
        time_s = _finite(time_s, "time_s")
        try:
            data = self.fetcher(self.latitude_deg, self.longitude_deg, self.timeout_s)
            state = weather_from_open_meteo(data, timestamp_s=time_s)
        except Exception as exc:  # network/schema failure must not break core demo
            self.last_error = f"{type(exc).__name__}: {exc}"
            fallback = self.fallback.sample(time_s)
            return replace(fallback, source=f"FALLBACK:{fallback.source}", stale=True)
        self.last_error = None
        return state


def weather_from_open_meteo(payload: Mapping[str, Any], *, timestamp_s: float) -> WeatherState:
    current = payload.get("current")
    if type(current) is not dict:
        raise ValueError("Open-Meteo response omitted current weather")
    return WeatherState(
        timestamp_s=timestamp_s, source="LIVE_OPEN_METEO",
        temperature_c=_finite(current.get("temperature_2m"), "temperature_2m"),
        pressure_pa=100.0 * _finite(current.get("surface_pressure"), "surface_pressure"),
        wind_speed_mps=_finite(current.get("wind_speed_10m"), "wind_speed_10m"),
        wind_from_deg=_finite(current.get("wind_direction_10m"), "wind_direction_10m"),
        gust_mps=_finite(current.get("wind_gusts_10m"), "wind_gusts_10m"),
        precipitation_mm_h=_finite(current.get("precipitation"), "precipitation"),
        cloud_cover=_finite(current.get("cloud_cover"), "cloud_cover") / 100.0,
        visibility_m=_finite(current.get("visibility"), "visibility"),
        weather_code=int(current.get("weather_code")), stale=False,
    )


def fetch_open_meteo(latitude_deg: float, longitude_deg: float, timeout_s: float) -> Mapping[str, Any]:
    parameters = {
        "latitude": latitude_deg, "longitude": longitude_deg,
        "current": "temperature_2m,surface_pressure,wind_speed_10m,wind_direction_10m,wind_gusts_10m,precipitation,cloud_cover,visibility,weather_code",
        "wind_speed_unit": "ms", "timezone": "UTC",
    }
    request = Request("https://api.open-meteo.com/v1/forecast?" + urlencode(parameters), headers={"User-Agent": "PRAHARI-research/1.0"})
    with urlopen(request, timeout=timeout_s) as response:
        value = json.loads(response.read().decode("utf-8"))
    if type(value) is not dict:
        raise ValueError("Open-Meteo returned a non-object")
    return value


def aerodynamic_drag_force_n(
    drone_velocity_enu_mps: Vector3, wind_velocity_enu_mps: Vector3,
    *, air_density_kg_m3: float = 1.225, drag_coefficient: float = 1.0,
    reference_area_m2: float = 0.08,
) -> Vector3:
    """Return ``-0.5 rho Cd A |v_rel| v_rel`` in ENU newtons."""

    if len(drone_velocity_enu_mps) != 3 or len(wind_velocity_enu_mps) != 3:
        raise ValueError("velocities must be ENU triples")
    rho, coefficient, area = (_finite(air_density_kg_m3, "air_density_kg_m3"), _finite(drag_coefficient, "drag_coefficient"), _finite(reference_area_m2, "reference_area_m2"))
    if rho <= 0.0 or coefficient <= 0.0 or area <= 0.0:
        raise ValueError("aerodynamic parameters must be positive")
    relative = tuple(_finite(drone_velocity_enu_mps[i], "drone_velocity") - _finite(wind_velocity_enu_mps[i], "wind_velocity") for i in range(3))
    speed = math.sqrt(sum(value * value for value in relative))
    scale = -0.5 * rho * coefficient * area * speed
    return tuple(scale * value for value in relative)  # type: ignore[return-value]


def load_configured_weather(path: str | Path) -> ConfiguredWeatherProvider:
    data = yaml.safe_load(Path(path).read_text(encoding="utf-8"))
    if type(data) is not dict or set(data) != {"seed", "turbulence_mps", "gust_period_s", "weather"} or type(data["weather"]) is not dict:
        raise ValueError("configured weather schema mismatch")
    weather = WeatherState(timestamp_s=0.0, source="CONFIGURED", **data["weather"])
    return ConfiguredWeatherProvider(weather, seed=data["seed"], turbulence_mps=data["turbulence_mps"], gust_period_s=data["gust_period_s"])


def load_replay_weather(path: str | Path) -> ReplayWeatherProvider:
    data = json.loads(Path(path).read_text(encoding="utf-8"))
    if type(data) is not list:
        raise ValueError("weather replay root must be an array")
    return ReplayWeatherProvider(tuple(WeatherState(source="REPLAY", **item) for item in data))
