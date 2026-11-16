"""Wind shear and site-climate presets (opt-in; legacy presets must be unchanged)."""
import pytest

from saarthi.simcore.environment import Environment, EnvironmentConfig, WindConfig, isa
from saarthi.simcore.scenario import PRESETS, SITE_PRESETS, environment_config


def test_legacy_presets_ignore_height():
    env = Environment(environment_config("gusty"), seed=3)
    env.step(0.01)
    assert env.wind_ned(height_m=0.5) == env.wind_ned(height_m=50.0) == env.wind_ned()
    for name in ("calm", "gusty", "indoor", "low_light", "fog", "disturbed_sensors"):
        assert environment_config(name).temp_offset_c == 0.0
        assert PRESETS[name]["wind"].reference_height_m is None


def test_power_law_shear():
    w = WindConfig(mean_ned_mps=(4.0, 0.0, 0.0), reference_height_m=10.0, shear_exponent=0.22)
    env = Environment(EnvironmentConfig(wind=w), seed=1)
    assert env.wind_ned(height_m=10.0)[0] == pytest.approx(4.0)
    assert env.wind_ned(height_m=2.0)[0] == pytest.approx(4.0 * 0.2 ** 0.22)
    assert env.wind_ned(height_m=40.0)[0] == pytest.approx(4.0 * 4 ** 0.22)
    assert env.wind_ned(height_m=0.0)[0] == env.wind_ned(height_m=0.5)[0]       # floored, never zero/negative


def test_site_presets_set_air_density_from_temperature():
    hot = environment_config("noida_summer_afternoon")
    cold = environment_config("noida_winter_morning")
    _, t_hot, rho_hot = isa(200.0, hot.temp_offset_c)
    _, t_cold, rho_cold = isa(200.0, cold.temp_offset_c)
    assert t_hot - 273.15 == pytest.approx(41.0, abs=0.01)
    assert t_cold - 273.15 == pytest.approx(10.0, abs=0.01)
    assert 0.08 < 1 - rho_hot / isa(200.0)[2] < 0.10            # ~9 % thinner air in the heat
    assert rho_cold > rho_hot


def test_site_wind_directions_are_meteorological():
    w = SITE_PRESETS["noida_summer_afternoon"]["wind"].mean_ned_mps   # westerly: air moves east
    assert w[1] == pytest.approx(4.0) and abs(w[0]) < 1e-9
    w = SITE_PRESETS["noida_monsoon_evening"]["wind"].mean_ned_mps    # easterly: air moves west
    assert w[1] == pytest.approx(-3.5)
