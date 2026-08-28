from saarthi.geospatial import BennettEnvironment, GeoPoint, haversine_m
def test_bennett_round_trip_and_distance():
    env = BennettEnvironment(); point = env.local_to_geo(12.0, -7.0); east, north = env.geo_to_local(point)
    assert abs(east-12) < .01 and abs(north+7) < .01
    assert 99 < haversine_m(GeoPoint(0,0), GeoPoint(0, .0009)) < 102
