# Phase 15 deterministic and optional live weather

PRAHARI exposes one `WeatherProvider` contract with configured, replay, and
optional live implementations. Configured weather supplies seeded deterministic
research turbulence. Replay weather is immutable and marks samples stale after
the trace ends. Live weather uses Open-Meteo current conditions for the demo and
automatically falls back to configured weather after network/schema failure.

Every state includes temperature, pressure, wind speed/from-direction, gust,
precipitation, cloud cover, visibility, WMO code, source, and stale status.
Meteorological wind direction is converted correctly to ENU. Research runs do
not require internet.

Physical wind uses relative airspeed and the explicit approximation
`F_drag = -0.5 rho C_d A |v_drone - v_wind| (v_drone - v_wind)`. Default
reference values (`rho=1.225 kg/m³`, `C_d=1`, `A=0.08 m²`) are configurable
small-quadrotor assumptions, not a validated F450 aerodynamic model. Visual
rain/fog parameters are not treated as rotor aerodynamics.

```powershell
.\scripts\check_weather.bat --source configured --time-s 4
.\scripts\check_weather.bat --source replay --time-s 12
.\scripts\check_weather.bat --source live
```

The verified live check at the Bennett origin returned Open-Meteo data without
credentials: 28.0 °C, 97760 Pa, 2.65 m/s wind from 259°, 4.5 m/s gust, 91%
cloud, 10120 m visibility, WMO code 3. It is model-derived current weather, not
exact campus microclimate truth.

Official API reference: https://open-meteo.com/en/docs
