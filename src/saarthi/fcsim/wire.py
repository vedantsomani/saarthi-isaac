"""Python mirror of firmware/include/fcw.h (the FCW flight-controller wire protocol)."""

from __future__ import annotations

from dataclasses import dataclass, field
import binascii
import struct

SYNC = b"\xA5\x5A"
VERSION = 1
HEADER = struct.Struct("<2sBBHI")
CRC = struct.Struct("<H")
MAX_PAYLOAD = 128
SENSOR, COMMAND, ACTUATOR = 0x01, 0x02, 0x10

SENSOR_FORMAT = struct.Struct("<Q3f3f3fffiif3fffBBHI")
COMMAND_FORMAT = struct.Struct("<QBBH4f3ff3f")
ACTUATOR_FORMAT = struct.Struct("<Q4fBBH4f3f3f")
assert (SENSOR_FORMAT.size, COMMAND_FORMAT.size, ACTUATOR_FORMAT.size) == (92, 56, 68)

IMU_VALID, MAG_NEW, BARO_NEW, GPS_NEW = 0x1, 0x2, 0x4, 0x8
ARM_KEEP, ARM, DISARM, KILL = 0, 1, 2, 3
MODE_STABILIZE, MODE_ALT_HOLD, MODE_POS_HOLD, MODE_OFFBOARD, MODE_LAND = range(5)
MODE_NAMES = ("STABILIZE", "ALT_HOLD", "POS_HOLD", "OFFBOARD", "LAND")
STATUS_BITS = {
    "EST_OK": 0x1, "GPS_OK": 0x2, "LINK_OK": 0x4, "FAILSAFE": 0x8, "LANDED": 0x10,
    "CRASH": 0x20, "ARM_DENIED": 0x40, "MODE_FALLBACK": 0x80, "ODOM_OK": 0x100,
}


def crc16(data: bytes) -> int:
    """CRC-16/CCITT-FALSE (binascii.crc_hqx: poly 0x1021, given init, no reflection)."""
    return binascii.crc_hqx(data, 0xFFFF)


def crc16_reference(data: bytes) -> int:
    """Bitwise reference implementation, kept for tests."""
    crc = 0xFFFF
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


def encode(kind: int, seq: int, payload: bytes) -> bytes:
    if len(payload) > MAX_PAYLOAD:
        raise ValueError("payload too large")
    head = HEADER.pack(SYNC, VERSION, kind, len(payload), seq & 0xFFFFFFFF)
    return head + payload + CRC.pack(crc16(head[2:] + payload))


@dataclass(slots=True)
class SensorFrame:
    time_us: int
    gyro: tuple[float, float, float] = (0.0, 0.0, 0.0)
    accel: tuple[float, float, float] = (0.0, 0.0, -9.80665)
    mag: tuple[float, float, float] = (0.0, 0.0, 0.0)
    baro_pa: float = 101325.0
    baro_temp_c: float = 15.0
    lat_e7: int = 0
    lon_e7: int = 0
    alt_m: float = 0.0
    vel_ned: tuple[float, float, float] = (0.0, 0.0, 0.0)
    eph_m: float = 1.0
    epv_m: float = 1.0
    fix: int = 0
    sats: int = 0
    flags: int = IMU_VALID

    def pack(self) -> bytes:
        return SENSOR_FORMAT.pack(self.time_us, *self.gyro, *self.accel, *self.mag, self.baro_pa, self.baro_temp_c,
                                  self.lat_e7, self.lon_e7, self.alt_m, *self.vel_ned, self.eph_m, self.epv_m,
                                  self.fix, self.sats, self.flags, 0)

    @classmethod
    def unpack(cls, payload: bytes) -> "SensorFrame":
        v = SENSOR_FORMAT.unpack(payload)
        return cls(v[0], v[1:4], v[4:7], v[7:10], v[10], v[11], v[12], v[13], v[14], v[15:18], v[18], v[19], v[20], v[21], v[22])


@dataclass(slots=True)
class CommandFrame:
    time_us: int
    arm: int = ARM_KEEP
    mode: int = MODE_STABILIZE
    sticks: tuple[float, float, float, float] = (0.0, 0.0, 0.0, 0.0)
    sp_pos_ned: tuple[float, float, float] = (0.0, 0.0, 0.0)
    sp_yaw: float = 0.0
    sp_vel_ned: tuple[float, float, float] = (0.0, 0.0, 0.0)

    def pack(self) -> bytes:
        return COMMAND_FORMAT.pack(self.time_us, self.arm, self.mode, 0, *self.sticks, *self.sp_pos_ned, self.sp_yaw,
                                   *self.sp_vel_ned)

    @classmethod
    def unpack(cls, payload: bytes) -> "CommandFrame":
        v = COMMAND_FORMAT.unpack(payload)
        return cls(v[0], v[1], v[2], v[4:8], v[8:11], v[11], v[12:15])


@dataclass(slots=True)
class ActuatorFrame:
    time_us: int
    motor: tuple[float, float, float, float]
    armed: bool
    mode: int
    status: int
    q: tuple[float, float, float, float]
    pos_ned: tuple[float, float, float]
    vel_ned: tuple[float, float, float]

    def pack(self) -> bytes:
        return ACTUATOR_FORMAT.pack(self.time_us, *self.motor, int(self.armed), self.mode, self.status,
                                    *self.q, *self.pos_ned, *self.vel_ned)

    @classmethod
    def unpack(cls, payload: bytes) -> "ActuatorFrame":
        v = ACTUATOR_FORMAT.unpack(payload)
        return cls(v[0], v[1:5], bool(v[5]), v[6], v[7], v[8:12], v[12:15], v[15:18])

    def has(self, name: str) -> bool:
        return bool(self.status & STATUS_BITS[name])

    @property
    def mode_name(self) -> str:
        return MODE_NAMES[self.mode] if self.mode < len(MODE_NAMES) else f"MODE_{self.mode}"

    def status_names(self) -> list[str]:
        return [name for name, bit in STATUS_BITS.items() if self.status & bit]


@dataclass
class StreamDecoder:
    """Resynchronising byte-stream decoder (mirror of fcw_parser_push)."""

    buffer: bytearray = field(default_factory=bytearray)
    crc_errors: int = 0

    def feed(self, data: bytes) -> list[tuple[int, int, bytes]]:
        self.buffer += data
        frames: list[tuple[int, int, bytes]] = []
        while True:
            start = self.buffer.find(SYNC)
            if start < 0:
                del self.buffer[:-1]
                return frames
            del self.buffer[:start]
            if len(self.buffer) < HEADER.size:
                return frames
            _, version, kind, length, seq = HEADER.unpack_from(self.buffer)
            if version != VERSION or length > MAX_PAYLOAD:
                del self.buffer[:1]
                continue
            total = HEADER.size + length + CRC.size
            if len(self.buffer) < total:
                return frames
            body = bytes(self.buffer[2:HEADER.size + length])
            (crc,) = CRC.unpack_from(self.buffer, HEADER.size + length)
            if crc != crc16(body):
                self.crc_errors += 1
                del self.buffer[:1]
                continue
            frames.append((kind, seq, bytes(self.buffer[HEADER.size:HEADER.size + length])))
            del self.buffer[:total]
