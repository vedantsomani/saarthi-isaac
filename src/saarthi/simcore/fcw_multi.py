"""Host side of the FCW multi-sensor extension (firmware/include/fcm.h).

Per plant tick the host sends every sensor sample that became available (each with its
sensor id and FC-clock timestamp), optional ODOMETRY and COMMAND frames, then one TICK.
The firmware fuses, runs one control step and answers ACTUATOR + HEALTH. Exercised with the in-process
ctypes link only. The UDP SITL process and serial HIL links carry the same byte stream, but multi-sensor
frames over them (one ~300-500 B datagram per tick) have NOT been tested.
"""
from __future__ import annotations

from dataclasses import dataclass
import struct

from saarthi.fcsim.firmware import InProcessFirmware, LinkError
from saarthi.fcsim.wire import ACTUATOR, COMMAND, ActuatorFrame, CommandFrame, StreamDecoder, encode

IMU_SAMPLE, BARO_SAMPLE, MAG_SAMPLE, ODOMETRY, TICK, GNSS_FIX, HEALTH = 0x03, 0x04, 0x05, 0x06, 0x07, 0x08, 0x11
_GNSS = struct.Struct("<Qiif3fBBxx")
assert _GNSS.size == 36
_IMU = struct.Struct("<QBBxx3f3ff")
_BARO = struct.Struct("<QBBxxff")
_MAG = struct.Struct("<QBBxx3f")
_ODOM = struct.Struct("<QBBH3f3fff")
_TICK = struct.Struct("<Q")
_HEALTH = struct.Struct("<Q4B3BBBBBxI")
assert (_IMU.size, _BARO.size, _MAG.size, _ODOM.size, _HEALTH.size) == (40, 20, 24, 44, 24)

HEALTH_NAMES = {0: "OK", 1: "NOT_PRESENT", 2: "STALE", 3: "RANGE", 4: "INCONSISTENT", 5: "FROZEN"}
EVENT_BITS = {0x0001: "IMU_REJECTED", 0x0002: "IMU_NONE", 0x0004: "IMU_NO_MAJORITY", 0x0010: "BARO_REJECTED",
              0x0020: "BARO_NONE", 0x0100: "MAG_REJECTED", 0x1000: "ODOM_RESET", 0x2000: "ODOM_REJECTED",
              0x4000: "GNSS_UNTRUSTED"}
NAV_SOURCES = {0: "NONE", 1: "GPS", 2: "ODOMETRY"}


@dataclass
class Odometry:
    time_us: int
    pos_ned: tuple
    vel_ned: tuple
    pos_sigma_m: float
    vel_sigma_mps: float
    quality: int = 100
    reset_counter: int = 0
    pos_valid: bool = True
    vel_valid: bool = True

    def pack(self) -> bytes:
        flags = (1 if self.pos_valid else 0) | (2 if self.vel_valid else 0)
        return _ODOM.pack(self.time_us, flags, max(0, min(100, int(self.quality))), self.reset_counter & 0xFFFF,
                          *self.pos_ned, *self.vel_ned, self.pos_sigma_m, self.vel_sigma_mps)


@dataclass
class GnssFix:
    """Position/velocity fix handed to the firmware, with the integrity monitor's verdict."""
    time_us: int
    lat_deg: float
    lon_deg: float
    alt_m: float
    vel_ned: tuple
    fix: int = 3
    trusted: bool = True

    def pack(self) -> bytes:
        return _GNSS.pack(self.time_us, round(self.lat_deg * 1e7), round(self.lon_deg * 1e7), self.alt_m,
                          *self.vel_ned, self.fix, 1 if self.trusted else 0)


@dataclass
class Health:
    time_us: int
    imu: tuple
    baro: tuple
    mag: int
    imu_used_mask: int
    baro_used_mask: int
    nav_source: int
    events: int

    @classmethod
    def unpack(cls, payload: bytes) -> "Health":
        v = _HEALTH.unpack(payload)
        return cls(v[0], v[1:5], v[5:8], v[8], v[9], v[10], v[11], v[12])

    def event_names(self) -> list[str]:
        return [name for bit, name in EVENT_BITS.items() if self.events & bit]


def pack_imu(s) -> bytes:
    return _IMU.pack(s.time_us, s.id, 1 if s.valid else 0, *s.gyro, *s.accel, s.temp_c)


def pack_baro(s) -> bytes:
    return _BARO.pack(s.time_us, s.id, 1 if s.valid else 0, s.pressure_pa, s.temp_c)


def pack_mag(s) -> bytes:
    return _MAG.pack(s.time_us, s.id, 1 if s.valid else 0, *s.field)


class MultiSensorFirmware:
    """Lockstep multi-sensor exchange over an FCW link (default: in-process fc.dll)."""

    def __init__(self, link=None, params: dict[str, float] | None = None) -> None:
        self.link = link or InProcessFirmware(params=params)
        if link is not None and params:
            for k, v in params.items():
                self.link.set_param(k, v)
        self.seq = 0
        self.decoder = StreamDecoder()
        self.bytes_sent = 0

    def _frame(self, kind: int, payload: bytes) -> bytes:
        out = encode(kind, self.seq, payload)
        self.seq += 1
        return out

    def tick(self, now_us: int, imu=(), baro=(), mag=(), odometry: Odometry | None = None,
             command: CommandFrame | None = None, gnss: GnssFix | None = None) -> tuple[ActuatorFrame, Health]:
        parts = [self._frame(IMU_SAMPLE, pack_imu(s)) for s in imu]
        parts += [self._frame(BARO_SAMPLE, pack_baro(s)) for s in baro]
        parts += [self._frame(MAG_SAMPLE, pack_mag(s)) for s in mag]
        if odometry is not None:
            parts.append(self._frame(ODOMETRY, odometry.pack()))
        if gnss is not None:
            parts.append(self._frame(GNSS_FIX, gnss.pack()))
        if command is not None:
            parts.append(self._frame(COMMAND, command.pack()))
        parts.append(self._frame(TICK, _TICK.pack(now_us)))
        data = b"".join(parts)
        self.bytes_sent += len(data)
        actuator = health = None
        for kind, _, payload in self.decoder.feed(self.link._exchange(data)):
            if kind == ACTUATOR:
                actuator = ActuatorFrame.unpack(payload)
            elif kind == HEALTH:
                health = Health.unpack(payload)
        if actuator is None or health is None:
            raise LinkError("flight controller did not answer TICK with ACTUATOR + HEALTH")
        return actuator, health

    def set_param(self, name: str, value: float) -> None:
        self.link.set_param(name, value)

    def close(self) -> None:
        self.link.close()
