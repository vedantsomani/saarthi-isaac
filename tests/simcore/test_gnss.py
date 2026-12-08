import math
from pathlib import Path

import pytest

from saarthi.geospatial.bennett import GeoPoint
from saarthi.geospatial.earth import EarthFrame, geodetic_to_ecef, ecef_to_geodetic
from saarthi.simcore.gnss import DeniedSphere, GnssConfig, GnssReceiver


@pytest.mark.parametrize("point", [GeoPoint(0, 0), GeoPoint(90, 0, 100), GeoPoint(-90, 0, 100),
                                  GeoPoint(28.45, 77.58, 200), GeoPoint(31, 74, 12000), GeoPoint(0, 180)])
def test_global_roundtrip(point):
    converted = ecef_to_geodetic(*geodetic_to_ecef(point))
    assert converted.latitude_deg == pytest.approx(point.latitude_deg, abs=1e-9)
    assert converted.altitude_m == pytest.approx(point.altitude_m, abs=1e-5)
    assert converted.longitude_deg == pytest.approx(point.longitude_deg, abs=1e-9)


def test_earth_reference_axes_and_antimeridian_region():
    assert geodetic_to_ecef(GeoPoint(0, 0)) == pytest.approx((6378137., 0, 0))
    assert geodetic_to_ecef(GeoPoint(90, 0))[2] == pytest.approx(6356752.314245, abs=1e-5)
    sphere = DeniedSphere("wrap", GeoPoint(0, 179.9999), 30)
    assert sphere.contains(GeoPoint(0, -179.9999))
    assert not sphere.contains(GeoPoint(0, -179.999))


def setup_receiver(**kw):
    frame = EarthFrame(GeoPoint(28.45, 77.58, 200))
    zone = DeniedSphere("zone", frame.ned_to_geo(100, 0, -10), 25)
    cfg = GnssConfig(frame.origin, (zone,), acquisition_s=0, recovery_s=.2, **kw)
    return GnssReceiver(cfg, 7)


def test_enter_exit_and_reenter_flushes_latency_and_reacquires():
    r = setup_receiver(latency_s=.08, position_sigma_m=0, velocity_sigma_mps=0)
    assert r.update(1000, (0, 0, -10), (0, 0, 0)) is None
    assert len(r.queue) == 1
    assert r.update(50000, (100, 0, -10), (0, 0, 0)) is None
    assert not r.queue and r.state == "DENIED"
    assert r.update(100000, (0, 0, -10), (0, 0, 0)) is None
    assert r.state == "RECOVERING"
    assert r.update(200000, (100, 0, -10), (0, 0, 0)) is None
    r.update(210000, (0, 0, -10), (0, 0, 0))
    assert r.update(400000, (0, 0, -10), (0, 0, 0)) is None
    r.update(410000, (0, 0, -10), (0, 0, 0))
    r.update(500000, (0, 0, -10), (0, 0, 0))
    fix = r.update(580000, (0, 0, -10), (0, 0, 0))
    assert fix is not None and fix.time_us == 500000
    assert r.state == "AVAILABLE"


def test_noise_is_seeded_and_receiver_samples_are_not_truth():
    a, b = setup_receiver(latency_s=0), setup_receiver(latency_s=0)
    trace_a = [a.update(t, (0, 0, -10), (0, 0, 0)) for t in range(1000, 1000000, 1000)]
    trace_b = [b.update(t, (0, 0, -10), (0, 0, 0)) for t in range(1000, 1000000, 1000)]
    assert trace_a == trace_b
    fixes = [x for x in trace_a if x]
    assert len(fixes) == 10
    assert any(x.vel_ned != (0, 0, 0) for x in fixes)


def test_config_validation_and_default_launch_outside_denial():
    root = Path(__file__).resolve().parents[2]
    cfg = GnssConfig.load(root / "configs/sim/gnss/bennett_denial.yaml")
    assert GnssConfig.from_dict(cfg.to_dict()) == cfg
    frame = EarthFrame(cfg.origin)
    assert not any(z.contains(frame.ned_to_geo(0, 0, 0)) for z in cfg.denied)
    for kw in ({"latency_s": 1.}, {"rate_hz": 0}, {"position_sigma_m": math.nan}):
        with pytest.raises(ValueError):
            GnssConfig(cfg.origin, **kw)


def test_selected_origin_is_launch_point_even_with_offset_test_scene():
    cfg = GnssConfig(GeoPoint(30, 75, 250), acquisition_s=0, latency_s=0,
                     position_sigma_m=0, velocity_sigma_mps=0)
    receiver = GnssReceiver(cfg, origin_ned=(-40, -20, 0))
    fix = receiver.update(1000, (-40, -20, 0), (0, 0, 0))
    assert fix.lat_deg == pytest.approx(30, abs=1e-9)
    assert fix.lon_deg == pytest.approx(75, abs=1e-9)
    assert fix.alt_m == pytest.approx(250, abs=1e-5)


@pytest.mark.parametrize("value", [[], None, {"schema": "wrong"},
    {"schema": "saarthi.gnss.v1", "origin": [], "denied": []},
    {"schema": "saarthi.gnss.v1", "origin": {}, "denied": [2]}])
def test_malformed_scenario_is_rejected(value):
    with pytest.raises((ValueError, KeyError)):
        GnssConfig.from_dict(value)


def test_simulation_delivers_receiver_packets_without_truth_shortcut():
    from types import SimpleNamespace
    from unittest.mock import Mock
    from saarthi.simcore.sim import SimConfig, Simulation
    from saarthi.fcsim.wire import ActuatorFrame

    firmware = Mock()
    firmware.tick.return_value = (ActuatorFrame(0, (0.,)*4, False, 0, 0, (1., 0., 0., 0.),
                                               (0.,)*3, (0.,)*3), SimpleNamespace(events=0))
    cfg = SimConfig(gnss=GnssConfig(GeoPoint(30, 75), acquisition_s=0, latency_s=0))
    sim = Simulation(cfg, firmware=firmware)
    try:
        sim.step()
        sample = firmware.tick.call_args.kwargs['gnss']
        assert sample is sim.last_gnss and sample.trusted
        assert not hasattr(sample, 'pos_ned')  # FCW receiver fix, never the truth object.
        assert sample.time_us == sim.time_us
    finally:
        sim.close()
