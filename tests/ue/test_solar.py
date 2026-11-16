from datetime import datetime, timedelta

import pytest

from saarthi.ue.solar import BENNETT_LAT_DEG, IST, sun_direction_ue, sun_position


def noon_peak(day):
    best = (-90.0, 0.0, None)
    t = datetime(day.year, day.month, day.day, 10, 0, tzinfo=IST)
    while t.hour < 15:
        az, el = sun_position(t)
        if el > best[0]:
            best = (el, az, t)
        t += timedelta(minutes=1)
    return best


def test_summer_solstice_noon_elevation_matches_geometry():
    el, az, t = noon_peak(datetime(2026, 6, 21))
    assert el == pytest.approx(90 - BENNETT_LAT_DEG + 23.44, abs=0.3)
    # Greater Noida is west of the IST meridian (82.5 E): solar noon falls ~12:15-12:25 IST.
    assert 12 * 60 + 10 <= t.hour * 60 + t.minute <= 12 * 60 + 30


def test_winter_solstice_noon_is_due_south():
    el, az, _ = noon_peak(datetime(2026, 12, 21))
    assert el == pytest.approx(90 - BENNETT_LAT_DEG - 23.44, abs=0.3)
    assert az == pytest.approx(180.0, abs=1.0)


def test_morning_sun_is_in_the_east_and_night_is_below_horizon():
    az, el = sun_position(datetime(2026, 3, 20, 8, 0, tzinfo=IST))
    assert 60 < az < 130 and 5 < el < 35
    assert sun_position(datetime(2026, 3, 20, 23, 0, tzinfo=IST))[1] < -10


def test_direction_vector():
    x, y, z = sun_direction_ue(90.0, 0.0)          # due east on the horizon
    assert abs(x) < 1e-12 and y == pytest.approx(1.0) and abs(z) < 1e-12


def test_naive_datetime_rejected():
    with pytest.raises(ValueError):
        sun_position(datetime(2026, 1, 1, 12))
