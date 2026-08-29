from collections import deque

import pytest

from saarthi.hil import (
    FlightControllerCommand,
    Frame,
    FrameStreamDecoder,
    HILBridge,
    MessageType,
    MockFlightController,
    ProtocolError,
    ReceiveStatus,
    SerialTransport,
    SimSensorState,
    UdpTransport,
    decode_fc_command,
    decode_frame,
    decode_sim_sensor_state,
    encode_frame,
    memory_transport_pair,
)
from saarthi.sensors import GnssState
from saarthi.shield import FlightMode, NavigationIntent, ShieldDecision


def state(*, fault_flags=0):
    return SimSensorState(
        (0.0, 0.0, 9.81), (0.0, 0.0, 0.1), (0.2, -0.1), 0.8, 1.4,
        GnssState.AVAILABLE if not fault_flags else GnssState.DENIED,
        (1.0, 2.0, 1.4) if not fault_flags else None,
        FlightMode.AUTO, fault_flags, (2.0, 0.0, 0.0),
    )


def command():
    return FlightControllerCommand(
        FlightMode.AUTO, "NOMINAL",
        NavigationIntent(0.4, 0.0, 0.0, 0.0, FlightMode.AUTO),
        "GOOD", ShieldDecision.PASS,
    )


def test_versioned_frame_round_trip_and_crc_rejection():
    frame = Frame(2, 100, b"state", MessageType.HEARTBEAT, flags=3)
    assert decode_frame(encode_frame(frame)) == frame
    corrupt = bytearray(encode_frame(frame)); corrupt[-1] ^= 1
    with pytest.raises(ProtocolError, match="CRC"):
        decode_frame(bytes(corrupt))
    with pytest.raises(ProtocolError, match="version"):
        decode_frame(encode_frame(Frame(2, 100, b"state", version=2)))


def test_typed_sim_and_fc_payloads_round_trip():
    sensor = state()
    assert decode_sim_sensor_state(sensor.to_payload()) == sensor
    fc = command()
    assert decode_fc_command(fc.to_payload()) == fc
    with pytest.raises(ValueError, match="unavailable GNSS"):
        SimSensorState(
            (0, 0, 9.81), (0, 0, 0), (0, 0), 1.0, 1.0,
            GnssState.DENIED, (0, 0, 1), FlightMode.AUTO, 1, (0, 0, 0),
        )


def test_stream_decoder_recovers_chunked_frames_and_leading_noise():
    first = encode_frame(Frame(1, 10, b"a"))
    second = encode_frame(Frame(2, 20, b"bc"))
    decoder = FrameStreamDecoder()
    assert decoder.feed(b"noise" + first[:7]) == ()
    assert decoder.feed(first[7:] + second) == (first, second)
    assert decoder.discarded_bytes == 5


def test_mock_fc_nominal_and_fault_hold_through_host_bridge():
    host, fc_side = memory_transport_pair()
    now = [1_000_000]
    bridge = HILBridge(host, clock_us=lambda: now[0])
    mock = MockFlightController(fc_side)
    sent = bridge.send_sim_state(state())
    nominal = mock.step(); now[0] = sent.timestamp_us + 1_500
    result = bridge.receive_fc_command()
    assert result.status is ReceiveStatus.ACCEPTED
    assert nominal is not None and result.command == nominal
    assert result.safe_intent.vx_mps == 0.4

    now[0] += 10_000
    sent = bridge.send_sim_state(state(fault_flags=1))
    fault = mock.step(); now[0] = sent.timestamp_us + 1_500
    result = bridge.receive_fc_command()
    assert result.status is ReceiveStatus.ACCEPTED
    assert fault is not None and fault.mode is FlightMode.HOLD
    assert result.safe_intent.mode_intent is FlightMode.HOLD


def test_timeout_invalid_and_wrong_type_fall_back_to_hold():
    host, fc_side = memory_transport_pair()
    now = [1_000_000]
    bridge = HILBridge(host, timeout_s=0.0, clock_us=lambda: now[0])
    timeout = bridge.receive_fc_command()
    assert timeout.status is ReceiveStatus.TIMEOUT
    assert timeout.safe_intent.mode_intent is FlightMode.HOLD

    raw = bytearray(encode_frame(Frame(0, now[0], command().to_payload(), MessageType.FC_COMMAND_STATE)))
    raw[-1] ^= 1; fc_side.send(bytes(raw))
    assert bridge.receive_fc_command().status is ReceiveStatus.INVALID
    fc_side.send(encode_frame(Frame(0, now[0], state().to_payload(), MessageType.SIM_SENSOR_STATE)))
    assert bridge.receive_fc_command().status is ReceiveStatus.WRONG_TYPE
    assert bridge.metrics.timeout_events == bridge.metrics.invalid_frames == bridge.metrics.wrong_type_frames == 1


def test_sequence_gaps_replays_and_timestamp_age_are_measured():
    host, fc_side = memory_transport_pair()
    now = [1_000_000]
    bridge = HILBridge(host, timeout_s=0.0, max_packet_age_us=10_000, clock_us=lambda: now[0])
    payload = command().to_payload()
    fc_side.send(encode_frame(Frame(0, 999_000, payload, MessageType.FC_COMMAND_STATE)))
    assert bridge.receive_fc_command().status is ReceiveStatus.ACCEPTED
    fc_side.send(encode_frame(Frame(3, 999_500, payload, MessageType.FC_COMMAND_STATE)))
    gap = bridge.receive_fc_command()
    assert gap.status is ReceiveStatus.ACCEPTED and gap.dropped_before == 2
    assert bridge.metrics.dropped_sequence_count == 2
    fc_side.send(encode_frame(Frame(3, 999_600, payload, MessageType.FC_COMMAND_STATE)))
    assert bridge.receive_fc_command().status is ReceiveStatus.STALE
    fc_side.send(encode_frame(Frame(4, 900_000, payload, MessageType.FC_COMMAND_STATE)))
    assert bridge.receive_fc_command().status is ReceiveStatus.STALE
    fc_side.send(encode_frame(Frame(4, 1_100_000, payload, MessageType.FC_COMMAND_STATE)))
    assert bridge.receive_fc_command().status is ReceiveStatus.STALE


def test_sequence_wraparound_is_forward_progress_with_drop_accounting():
    host, fc_side = memory_transport_pair()
    now = [1_000_000]
    bridge = HILBridge(host, timeout_s=0.0, clock_us=lambda: now[0])
    payload = command().to_payload()
    fc_side.send(encode_frame(Frame(0xFFFFFFFE, 999_000, payload, MessageType.FC_COMMAND_STATE)))
    assert bridge.receive_fc_command().status is ReceiveStatus.ACCEPTED
    fc_side.send(encode_frame(Frame(0, 999_500, payload, MessageType.FC_COMMAND_STATE)))
    wrapped = bridge.receive_fc_command()
    assert wrapped.status is ReceiveStatus.ACCEPTED
    assert wrapped.dropped_before == 1


def test_udp_transport_loopback_datagram():
    first = UdpTransport(("127.0.0.1", 0))
    second = UdpTransport(("127.0.0.1", 0), first.local_address)
    first.set_peer(second.local_address)
    try:
        raw = encode_frame(Frame(1, 2, b"udp"))
        first.send(raw)
        assert second.receive(0.2) == raw
    finally:
        first.close(); second.close()


class FakeSerialPort:
    def __init__(self, incoming=b"", *, short_write=False):
        self.incoming = bytearray(incoming)
        self.writes = deque()
        self.short_write = short_write
        self.closed = False

    @property
    def in_waiting(self):
        return len(self.incoming)

    def read(self, size=1):
        size = min(size, len(self.incoming))
        value = bytes(self.incoming[:size]); del self.incoming[:size]
        return value

    def write(self, data):
        self.writes.append(data)
        return len(data) - 1 if self.short_write else len(data)

    def close(self):
        self.closed = True


def test_serial_transport_frames_bytes_and_detects_short_write():
    raw = encode_frame(Frame(1, 2, b"serial"))
    port = FakeSerialPort(b"garbage" + raw)
    transport = SerialTransport(port)
    assert transport.receive(0.01) == raw
    transport.send(raw)
    assert port.writes.pop() == raw
    transport.close(); assert port.closed
    with pytest.raises(IOError, match="short"):
        SerialTransport(FakeSerialPort(short_write=True)).send(raw)


@pytest.mark.parametrize("field,value", [("sequence", -1), ("timestamp_us", -1)])
def test_frame_rejects_negative_header_values(field, value):
    values = {"sequence": 0, "timestamp_us": 0, "payload": b""}
    values[field] = value
    with pytest.raises(ValueError):
        Frame(**values)
