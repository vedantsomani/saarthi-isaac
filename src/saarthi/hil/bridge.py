"""Host-side HIL bridge with explicit stale/drop/timeout handling."""

from __future__ import annotations

from dataclasses import dataclass
from enum import Enum
import time
from typing import Callable

from saarthi.shield import FlightMode, NavigationIntent

from .messages import FlightControllerCommand, SimSensorState, decode_fc_command
from .protocol import Frame, MessageType, ProtocolError, decode_frame, encode_frame
from .transport import Transport


class ReceiveStatus(str, Enum):
    ACCEPTED = "ACCEPTED"
    TIMEOUT = "TIMEOUT"
    INVALID = "INVALID"
    STALE = "STALE"
    WRONG_TYPE = "WRONG_TYPE"


@dataclass(frozen=True, slots=True)
class BridgeResult:
    status: ReceiveStatus
    command: FlightControllerCommand | None
    reason: str
    dropped_before: int = 0

    @property
    def safe_intent(self) -> NavigationIntent:
        if self.command is not None:
            return self.command.navigation_intent
        return NavigationIntent(0.0, 0.0, 0.0, 0.0, FlightMode.HOLD)


@dataclass(slots=True)
class BridgeMetrics:
    sent_frames: int = 0
    accepted_frames: int = 0
    timeout_events: int = 0
    invalid_frames: int = 0
    stale_frames: int = 0
    wrong_type_frames: int = 0
    dropped_sequence_count: int = 0


class HILBridge:
    def __init__(
        self,
        transport: Transport,
        *,
        timeout_s: float = 0.05,
        max_packet_age_us: int = 200_000,
        clock_us: Callable[[], int] | None = None,
    ) -> None:
        if not all(callable(getattr(transport, method, None)) for method in ("send", "receive", "close")):
            raise ValueError("transport does not implement the HIL contract")
        if type(timeout_s) not in (int, float) or type(timeout_s) is bool or timeout_s < 0.0:
            raise ValueError("timeout_s must be non-negative numeric")
        if type(max_packet_age_us) is not int or max_packet_age_us < 0:
            raise ValueError("max_packet_age_us must be non-negative integer")
        self.transport = transport
        self.timeout_s, self.max_packet_age_us = float(timeout_s), max_packet_age_us
        self.clock_us = clock_us or (lambda: time.monotonic_ns() // 1000)
        self.tx_sequence = 0
        self.last_rx_sequence: int | None = None
        self.last_rx_timestamp_us: int | None = None
        self.metrics = BridgeMetrics()

    def send_sim_state(self, state: SimSensorState) -> Frame:
        if type(state) is not SimSensorState:
            raise ValueError("state must be SimSensorState")
        frame = Frame(
            self.tx_sequence,
            self.clock_us(),
            state.to_payload(),
            MessageType.SIM_SENSOR_STATE,
        )
        self.transport.send(encode_frame(frame))
        self.metrics.sent_frames += 1
        self.tx_sequence = (self.tx_sequence + 1) & 0xFFFFFFFF
        return frame

    def receive_fc_command(self) -> BridgeResult:
        raw = self.transport.receive(self.timeout_s)
        if raw is None:
            self.metrics.timeout_events += 1
            return BridgeResult(ReceiveStatus.TIMEOUT, None, "FC response timeout")
        try:
            frame = decode_frame(raw)
        except (ProtocolError, ValueError) as exc:
            self.metrics.invalid_frames += 1
            return BridgeResult(ReceiveStatus.INVALID, None, str(exc))
        if frame.message_type is not MessageType.FC_COMMAND_STATE:
            self.metrics.wrong_type_frames += 1
            return BridgeResult(ReceiveStatus.WRONG_TYPE, None, "expected FC_COMMAND_STATE")
        try:
            command = decode_fc_command(frame.payload)
        except ValueError as exc:
            self.metrics.invalid_frames += 1
            return BridgeResult(ReceiveStatus.INVALID, None, str(exc))
        now_us = self.clock_us()
        if frame.timestamp_us > now_us or now_us - frame.timestamp_us > self.max_packet_age_us:
            self.metrics.stale_frames += 1
            return BridgeResult(ReceiveStatus.STALE, None, "packet timestamp is stale or future")
        sequence_delta: int | None = None
        if self.last_rx_sequence is not None:
            sequence_delta = (frame.sequence - self.last_rx_sequence) & 0xFFFFFFFF
            if sequence_delta == 0 or sequence_delta >= 0x80000000:
                self.metrics.stale_frames += 1
                return BridgeResult(ReceiveStatus.STALE, None, "packet sequence is replayed or reordered")
        if self.last_rx_timestamp_us is not None and frame.timestamp_us < self.last_rx_timestamp_us:
            self.metrics.stale_frames += 1
            return BridgeResult(ReceiveStatus.STALE, None, "packet timestamp regressed")
        dropped = 0 if sequence_delta is None else sequence_delta - 1
        self.metrics.dropped_sequence_count += dropped
        self.last_rx_sequence, self.last_rx_timestamp_us = frame.sequence, frame.timestamp_us
        self.metrics.accepted_frames += 1
        return BridgeResult(ReceiveStatus.ACCEPTED, command, "accepted", dropped)

    def close(self) -> None:
        self.transport.close()
