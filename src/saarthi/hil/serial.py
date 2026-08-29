"""Optional pyserial-backed framed byte-stream transport."""

from __future__ import annotations

import time
from typing import Protocol

from .protocol import FrameStreamDecoder


class SerialPort(Protocol):
    @property
    def in_waiting(self) -> int: ...
    def read(self, size: int = 1) -> bytes: ...
    def write(self, data: bytes) -> int: ...
    def close(self) -> None: ...


class SerialTransport:
    def __init__(self, port: SerialPort) -> None:
        if not all(callable(getattr(port, method, None)) for method in ("read", "write", "close")):
            raise ValueError("port does not implement the serial byte-stream contract")
        self.port, self.decoder, self.pending = port, FrameStreamDecoder(), []
        self.closed = False

    def send(self, data: bytes) -> None:
        if self.closed or type(data) is not bytes:
            raise RuntimeError("serial transport is closed or data is invalid")
        written = self.port.write(data)
        if written != len(data):
            raise IOError(f"short serial write: {written}/{len(data)}")

    def receive(self, timeout_s: float) -> bytes | None:
        if self.closed:
            raise RuntimeError("serial transport is closed")
        if type(timeout_s) not in (int, float) or type(timeout_s) is bool or timeout_s < 0.0:
            raise ValueError("timeout_s must be non-negative numeric")
        deadline = time.monotonic() + float(timeout_s)
        while True:
            if self.pending:
                return self.pending.pop(0)
            waiting = max(1, int(getattr(self.port, "in_waiting", 0)))
            chunk = self.port.read(waiting)
            if chunk:
                self.pending.extend(self.decoder.feed(chunk))
                continue
            if time.monotonic() >= deadline:
                return None

    def close(self) -> None:
        if not self.closed:
            self.port.close()
            self.closed = True


def open_serial_transport(port_name: str, *, baudrate: int = 921600) -> SerialTransport:
    if type(port_name) is not str or not port_name.strip() or type(baudrate) is not int or baudrate <= 0:
        raise ValueError("serial port name/baudrate is invalid")
    try:
        import serial  # type: ignore[import-not-found]
    except ImportError as exc:
        raise RuntimeError("pyserial is required only for real serial HIL") from exc
    return SerialTransport(serial.Serial(port_name, baudrate=baudrate, timeout=0.01))
