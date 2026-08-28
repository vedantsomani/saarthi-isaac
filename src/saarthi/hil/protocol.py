from __future__ import annotations
from dataclasses import dataclass
import binascii, struct
@dataclass(frozen=True, slots=True)
class Frame:
    sequence: int
    timestamp_us: int
    payload: bytes
def encode_frame(frame: Frame) -> bytes:
    if frame.sequence < 0 or frame.timestamp_us < 0: raise ValueError("header values must be non-negative")
    body = struct.pack("!IQ", frame.sequence, frame.timestamp_us) + frame.payload
    return struct.pack("!H", len(body)) + body + struct.pack("!I", binascii.crc32(body) & 0xffffffff)
def decode_frame(raw: bytes) -> Frame:
    if len(raw) < 18: raise ValueError("frame too short")
    length = struct.unpack("!H", raw[:2])[0]
    if length + 6 != len(raw): raise ValueError("frame length mismatch")
    body = raw[2:2+length]; expected = struct.unpack("!I", raw[-4:])[0]
    if binascii.crc32(body) & 0xffffffff != expected: raise ValueError("CRC mismatch")
    sequence, timestamp = struct.unpack("!IQ", body[:12]); return Frame(sequence, timestamp, body[12:])
