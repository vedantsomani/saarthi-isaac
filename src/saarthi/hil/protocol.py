"""Versioned, checksummed PRAHARI HIL wire framing."""

from __future__ import annotations

import binascii
from dataclasses import dataclass
from enum import IntEnum
import struct


MAGIC = b"PH"
PROTOCOL_VERSION = 1
MAX_PAYLOAD_BYTES = 4096
HEADER = struct.Struct("!2sBBHIQH")
CRC = struct.Struct("!I")
MIN_FRAME_BYTES = HEADER.size + CRC.size


class ProtocolError(ValueError):
    pass


class MessageType(IntEnum):
    SIM_SENSOR_STATE = 1
    FC_COMMAND_STATE = 2
    HEARTBEAT = 3
    ERROR = 4


@dataclass(frozen=True, slots=True)
class Frame:
    sequence: int
    timestamp_us: int
    payload: bytes
    message_type: MessageType = MessageType.SIM_SENSOR_STATE
    version: int = PROTOCOL_VERSION
    flags: int = 0

    def __post_init__(self) -> None:
        if type(self.sequence) is not int or not 0 <= self.sequence <= 0xFFFFFFFF:
            raise ValueError("sequence must be an unsigned 32-bit integer")
        if type(self.timestamp_us) is not int or not 0 <= self.timestamp_us <= 0xFFFFFFFFFFFFFFFF:
            raise ValueError("timestamp_us must be an unsigned 64-bit integer")
        if type(self.payload) is not bytes or len(self.payload) > MAX_PAYLOAD_BYTES:
            raise ValueError("payload must be bounded bytes")
        if type(self.message_type) is not MessageType:
            raise ValueError("message_type must be MessageType")
        if type(self.version) is not int or not 0 <= self.version <= 255:
            raise ValueError("version must be an unsigned byte")
        if type(self.flags) is not int or not 0 <= self.flags <= 0xFFFF:
            raise ValueError("flags must be an unsigned 16-bit integer")


def encode_frame(frame: Frame) -> bytes:
    if type(frame) is not Frame:
        raise ValueError("frame must be Frame")
    header = HEADER.pack(
        MAGIC,
        frame.version,
        int(frame.message_type),
        frame.flags,
        frame.sequence,
        frame.timestamp_us,
        len(frame.payload),
    )
    body = header + frame.payload
    return body + CRC.pack(binascii.crc32(body) & 0xFFFFFFFF)


def decode_frame(raw: bytes, *, required_version: int = PROTOCOL_VERSION) -> Frame:
    if type(raw) is not bytes or len(raw) < MIN_FRAME_BYTES:
        raise ProtocolError("frame too short")
    if type(required_version) is not int or not 0 <= required_version <= 255:
        raise ValueError("required_version must be an unsigned byte")
    magic, version, message_value, flags, sequence, timestamp, length = HEADER.unpack(
        raw[:HEADER.size]
    )
    if magic != MAGIC:
        raise ProtocolError("frame magic mismatch")
    if version != required_version:
        raise ProtocolError(f"protocol version mismatch: {version} != {required_version}")
    if length > MAX_PAYLOAD_BYTES or len(raw) != HEADER.size + length + CRC.size:
        raise ProtocolError("frame length mismatch")
    body, checksum_bytes = raw[:-CRC.size], raw[-CRC.size:]
    expected = CRC.unpack(checksum_bytes)[0]
    if binascii.crc32(body) & 0xFFFFFFFF != expected:
        raise ProtocolError("CRC mismatch")
    try:
        message_type = MessageType(message_value)
    except ValueError as exc:
        raise ProtocolError(f"unknown message type: {message_value}") from exc
    return Frame(sequence, timestamp, body[HEADER.size:], message_type, version, flags)


def encoded_frame_size_from_header(header: bytes) -> int:
    if type(header) is not bytes or len(header) != HEADER.size:
        raise ProtocolError("complete frame header required")
    magic, _, _, _, _, _, length = HEADER.unpack(header)
    if magic != MAGIC or length > MAX_PAYLOAD_BYTES:
        raise ProtocolError("invalid frame header")
    return HEADER.size + length + CRC.size


class FrameStreamDecoder:
    """Recover complete frames from arbitrary serial byte chunks."""

    def __init__(self) -> None:
        self.buffer = bytearray()
        self.discarded_bytes = 0

    def feed(self, data: bytes) -> tuple[bytes, ...]:
        if type(data) is not bytes:
            raise ValueError("stream data must be bytes")
        self.buffer.extend(data)
        frames: list[bytes] = []
        while True:
            magic_index = self.buffer.find(MAGIC)
            if magic_index < 0:
                keep = 1 if self.buffer.endswith(MAGIC[:1]) else 0
                self.discarded_bytes += len(self.buffer) - keep
                del self.buffer[:len(self.buffer) - keep]
                break
            if magic_index:
                self.discarded_bytes += magic_index
                del self.buffer[:magic_index]
            if len(self.buffer) < HEADER.size:
                break
            try:
                size = encoded_frame_size_from_header(bytes(self.buffer[:HEADER.size]))
            except ProtocolError:
                del self.buffer[0]
                self.discarded_bytes += 1
                continue
            if len(self.buffer) < size:
                break
            frames.append(bytes(self.buffer[:size]))
            del self.buffer[:size]
        return tuple(frames)
