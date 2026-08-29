"""UDP datagram transport for localhost or isolated HIL networks."""

from __future__ import annotations

import socket

from .protocol import MAX_PAYLOAD_BYTES, MIN_FRAME_BYTES


Address = tuple[str, int]


class UdpTransport:
    def __init__(self, local_address: Address, peer_address: Address | None = None) -> None:
        self._validate_address(local_address, allow_zero_port=True)
        if peer_address is not None:
            self._validate_address(peer_address, allow_zero_port=False)
        self.socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.socket.bind(local_address)
        self.peer_address = peer_address
        self.closed = False

    @staticmethod
    def _validate_address(address: Address, *, allow_zero_port: bool) -> None:
        if type(address) is not tuple or len(address) != 2 or type(address[0]) is not str:
            raise ValueError("UDP address must be (host, port)")
        port = address[1]
        minimum = 0 if allow_zero_port else 1
        if type(port) is not int or not minimum <= port <= 65535:
            raise ValueError("UDP port is out of range")

    @property
    def local_address(self) -> Address:
        host, port = self.socket.getsockname()
        return str(host), int(port)

    def set_peer(self, peer_address: Address) -> None:
        self._validate_address(peer_address, allow_zero_port=False)
        self.peer_address = peer_address

    def send(self, data: bytes) -> None:
        if self.closed or self.peer_address is None or type(data) is not bytes:
            raise RuntimeError("UDP transport is closed, unpaired, or data is invalid")
        self.socket.sendto(data, self.peer_address)

    def receive(self, timeout_s: float) -> bytes | None:
        if self.closed:
            raise RuntimeError("UDP transport is closed")
        if type(timeout_s) not in (int, float) or type(timeout_s) is bool or timeout_s < 0.0:
            raise ValueError("timeout_s must be non-negative numeric")
        self.socket.settimeout(float(timeout_s))
        try:
            data, sender = self.socket.recvfrom(MIN_FRAME_BYTES + MAX_PAYLOAD_BYTES)
        except socket.timeout:
            return None
        if self.peer_address is not None and sender != self.peer_address:
            return None
        return data

    def close(self) -> None:
        if not self.closed:
            self.socket.close()
            self.closed = True

    def __enter__(self) -> "UdpTransport":
        return self

    def __exit__(self, *_: object) -> None:
        self.close()
