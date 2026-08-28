from saarthi.hil import Frame, decode_frame, encode_frame
def test_hil_round_trip_and_crc():
    frame = Frame(2, 100, b"state"); assert decode_frame(encode_frame(frame)) == frame
