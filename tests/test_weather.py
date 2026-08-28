from saarthi.weather import DeterministicWeather
def test_weather_is_deterministic_and_physical():
    weather = DeterministicWeather(29); assert weather.sample(1.0) == weather.sample(1.0); assert weather.sample(1.0).visibility_m > 0
