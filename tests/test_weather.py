import math
from pathlib import Path

import pytest

from saarthi.weather import (
    LiveWeatherProvider, WeatherState, aerodynamic_drag_force_n,
    load_configured_weather, load_replay_weather, weather_from_open_meteo,
)


ROOT = Path(__file__).resolve().parents[1]


def test_configured_turbulence_is_seed_and_time_reproducible():
    provider = load_configured_weather(ROOT / "configs/weather/default.yaml")
    assert provider.sample(3.2) == provider.sample(3.2)
    assert provider.sample(3.2) != provider.sample(4.2)


def test_meteorological_wind_direction_converts_to_enu():
    state = load_configured_weather(ROOT / "configs/weather/default.yaml").sample(0.0)
    east, north, up = state.wind_velocity_enu_mps
    # Wind from west (270 deg) moves toward east.
    assert east > 0.0 and abs(north) < 1e-12 and up == 0.0


def test_replay_is_stepwise_deterministic_and_marks_stale():
    provider = load_replay_weather(ROOT / "configs/weather/demo_replay.json")
    assert provider.sample(11.9).wind_speed_mps == 2.0
    assert provider.sample(12.0).wind_speed_mps == 5.0
    assert provider.sample(100.0).stale


def test_live_schema_and_fallback_are_explicit():
    payload = {"current": {"temperature_2m": 31.0, "surface_pressure": 999.0, "wind_speed_10m": 4.0, "wind_direction_10m": 180.0, "wind_gusts_10m": 6.0, "precipitation": 0.2, "cloud_cover": 40.0, "visibility": 9000.0, "weather_code": 2}}
    state = weather_from_open_meteo(payload, timestamp_s=4.0)
    assert state.pressure_pa == 99900.0 and state.cloud_cover == 0.4
    fallback = load_configured_weather(ROOT / "configs/weather/default.yaml")
    live = LiveWeatherProvider(28.450643, 77.5837983, fallback, fetcher=lambda *_: (_ for _ in ()).throw(OSError("offline")))
    recovered = live.sample(4.0)
    assert recovered.source.startswith("FALLBACK:") and recovered.stale
    assert "offline" in (live.last_error or "")


def test_drag_force_opposes_relative_air_velocity():
    force = aerodynamic_drag_force_n((5.0, 0.0, 0.0), (1.0, 0.0, 0.0), air_density_kg_m3=1.225, drag_coefficient=1.0, reference_area_m2=0.08)
    assert force[0] < 0.0 and force[1:] == (0.0, 0.0)
    assert math.isclose(force[0], -0.5 * 1.225 * 0.08 * 4.0 * 4.0)


def test_weather_rejects_invalid_ranges():
    with pytest.raises(ValueError):
        WeatherState(0.0, "bad", 20.0, 100000.0, 1.0, 0.0, 2.0, 0.0, 1.2, 1000.0, 0)
