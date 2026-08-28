from pathlib import Path

from saarthi.geospatial import BennettEnvironment, GeoPoint, detect_geospatial_capability, haversine_m


def test_bennett_origin_is_greater_noida_not_historical_wrong_location():
    origin = BennettEnvironment.origin
    assert 28.44 < origin.latitude_deg < 28.46
    assert 77.57 < origin.longitude_deg < 77.60


def test_wgs84_enu_round_trip_including_altitude():
    env = BennettEnvironment()
    point = env.local_to_geo(125.0, -73.0, 18.0)
    east, north, up = env.geo_to_local(point)
    assert abs(east - 125.0) < 1e-5
    assert abs(north + 73.0) < 1e-5
    assert abs(up - 18.0) < 1e-5


def test_osm_boundary_and_dual_layer_features_are_bounded():
    env = BennettEnvironment()
    boundary = env.campus_boundary_enu()
    assert len(boundary) == 10
    assert max(abs(value) for point in boundary for value in point[:2]) < 600.0
    features = env.features()
    assert any(feature.kind == "launch_zone" for feature in features)
    assert any(feature.kind == "building" and feature.collision for feature in features)
    assert all(feature.provenance == "LOCAL_APPROXIMATION_NOT_SURVEYED" for feature in features)


def test_haversine_reference_distance():
    assert 99 < haversine_m(GeoPoint(0, 0), GeoPoint(0, .0009)) < 102


def test_capability_detection_requires_extension_and_token(tmp_path: Path):
    (tmp_path / "omni.usd.schema.geospatial-0.0.1").mkdir()
    capability = detect_geospatial_capability((tmp_path,), token=None)
    assert capability.geospatial_schema_installed
    assert not capability.cesium_extension_installed
    assert not capability.live_streaming_available
    (tmp_path / "cesium.omniverse-0.29.0").mkdir()
    enabled = detect_geospatial_capability((tmp_path,), token="local-secret")
    assert enabled.cesium_extension_installed and enabled.live_streaming_available
