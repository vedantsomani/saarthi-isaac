from saarthi.embedded import monitor_flight_envelope
def test_embedded_monitor_matches_envelope():
    assert monitor_flight_envelope(altitude_m=2, speed_mps=1); assert not monitor_flight_envelope(altitude_m=0, speed_mps=1); assert not monitor_flight_envelope(altitude_m=2, speed_mps=6)
