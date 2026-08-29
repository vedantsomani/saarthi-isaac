"""Deterministic mock flight controller for host bridge acceptance tests."""

from __future__ import annotations

from saarthi.shield import FlightMode, NavigationIntent, ShieldDecision

from .messages import FlightControllerCommand, decode_sim_sensor_state
from .protocol import Frame, MessageType, decode_frame, encode_frame
from .transport import Transport


class MockFlightController:
    def __init__(self, transport: Transport, *, processing_delay_us: int = 1_000) -> None:
        if type(processing_delay_us) is not int or processing_delay_us < 0:
            raise ValueError("processing_delay_us must be non-negative")
        self.transport, self.processing_delay_us = transport, processing_delay_us
        self.tx_sequence = 0
        self.received_frames = 0

    def step(self, *, timeout_s: float = 0.05) -> FlightControllerCommand | None:
        raw = self.transport.receive(timeout_s)
        if raw is None:
            return None
        frame = decode_frame(raw)
        if frame.message_type is not MessageType.SIM_SENSOR_STATE:
            raise ValueError("mock FC expected SIM_SENSOR_STATE")
        state = decode_sim_sensor_state(frame.payload)
        self.received_frames += 1
        if state.fault_flags:
            command = FlightControllerCommand(
                FlightMode.HOLD,
                "FAULT_HOLD",
                NavigationIntent(0.0, 0.0, 0.0, 0.0, FlightMode.HOLD),
                "DEGRADED",
                ShieldDecision.OVERRIDE,
            )
        elif state.mode in {FlightMode.MANUAL, FlightMode.AUTO}:
            command = FlightControllerCommand(
                state.mode,
                "NOMINAL",
                NavigationIntent(0.4, 0.0, 0.0, 0.0, state.mode),
                "GOOD",
                ShieldDecision.PASS,
            )
        else:
            command = FlightControllerCommand(
                FlightMode.HOLD,
                "NON_FLIGHT_HOLD",
                NavigationIntent(0.0, 0.0, 0.0, 0.0, FlightMode.HOLD),
                "GOOD",
                ShieldDecision.PASS,
            )
        response = Frame(
            self.tx_sequence,
            frame.timestamp_us + self.processing_delay_us,
            command.to_payload(),
            MessageType.FC_COMMAND_STATE,
        )
        self.transport.send(encode_frame(response))
        self.tx_sequence = (self.tx_sequence + 1) & 0xFFFFFFFF
        return command
