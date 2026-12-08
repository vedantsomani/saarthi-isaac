"""Seeded receiver with spatial denial, acquisition delay and transport latency.

Only this sensor consumes plant truth. The FC receives quantised, noisy fixes.
Denied regions use ECEF distance so they work across longitude wrap and poles.
No RF propagation, satellite geometry, multipath or spoofing model is implied.
"""
from collections import deque
from dataclasses import asdict, dataclass
import math
from pathlib import Path
import random

import yaml

from saarthi.geospatial.bennett import GeoPoint
from saarthi.geospatial.earth import EarthFrame, geodetic_to_ecef
from .fcw_multi import GnssFix
from .sensors import stable_seed


@dataclass(frozen=True)
class DeniedSphere:
    name: str
    center: GeoPoint
    radius_m: float

    def __post_init__(self):
        if (not isinstance(self.name, str) or not self.name.strip() or len(self.name) > 100
                or not isinstance(self.center, GeoPoint) or type(self.radius_m) not in (int, float)
                or not math.isfinite(self.radius_m) or self.radius_m <= 0):
            raise ValueError("denial sphere needs a name and positive finite radius_m")

    def contains(self, point):
        return math.dist(geodetic_to_ecef(self.center), geodetic_to_ecef(point)) <= self.radius_m


@dataclass(frozen=True)
class GnssConfig:
    origin: GeoPoint
    denied: tuple[DeniedSphere, ...] = ()
    rate_hz: float = 10.
    latency_s: float = .08
    acquisition_s: float = 1.
    recovery_s: float = 2.
    position_sigma_m: float = .6
    velocity_sigma_mps: float = .08

    def __post_init__(self):
        if not isinstance(self.origin, GeoPoint) or not all(isinstance(z, DeniedSphere) for z in self.denied):
            raise ValueError("GNSS requires a geographic origin and denial spheres")
        for key in ("rate_hz", "latency_s", "acquisition_s", "recovery_s", "position_sigma_m", "velocity_sigma_mps"):
            value = getattr(self, key)
            if type(value) not in (float, int) or not math.isfinite(value) or value < 0:
                raise ValueError(f"invalid GNSS {key}")
        if not 1 <= self.rate_hz <= 100 or self.latency_s > .4:
            raise ValueError("GNSS rate must be 1..100 Hz and latency <= 0.4 s")
        if len(self.denied) > 64 or len({z.name for z in self.denied}) != len(self.denied):
            raise ValueError("use at most 64 uniquely named denial spheres")

    @classmethod
    def from_dict(cls, value):
        if not isinstance(value, dict):
            raise ValueError("GNSS scenario must be an object")
        if value.get("schema") != "saarthi.gnss.v1":
            raise ValueError("expected schema saarthi.gnss.v1")
        def point(d):
            if not isinstance(d, dict):
                raise ValueError("geographic point must be an object")
            return GeoPoint(d["latitude_deg"], d["longitude_deg"], d.get("altitude_m", 0.))
        if not isinstance(value.get("receiver", {}), dict) or not isinstance(value.get("denied", []), list):
            raise ValueError("receiver must be an object and denied must be a list")
        if not all(isinstance(z, dict) for z in value.get("denied", [])):
            raise ValueError("each denied region must be an object")
        zones = tuple(DeniedSphere(z["name"], point(z["center"]), z["radius_m"])
                      for z in value.get("denied", []))
        return cls(origin=point(value["origin"]), denied=zones, **value.get("receiver", {}))

    @classmethod
    def load(cls, path):
        return cls.from_dict(yaml.safe_load(Path(path).read_text(encoding="utf-8")))

    def to_dict(self):
        return {"schema": "saarthi.gnss.v1", "origin": asdict(self.origin),
                "denied": [asdict(z) for z in self.denied],
                "receiver": {k: getattr(self, k) for k in (
                    "rate_hz", "latency_s", "acquisition_s", "recovery_s", "position_sigma_m", "velocity_sigma_mps")}}


class GnssReceiver:
    def __init__(self, config: GnssConfig, seed=1, origin_ned=(0., 0., 0.)):
        self.config = config
        self.frame = EarthFrame(config.origin)
        self.origin_ned = tuple(origin_ned)
        self.rng = random.Random(stable_seed(seed, "gnss"))
        self.queue = deque()
        self.next_us = 0
        self.period_us = round(1e6 / config.rate_hz)
        self.ready_us = round(config.acquisition_s * 1e6)
        self.last_us = -1
        self.state = "ACQUIRING"
        self.active_regions = ()
        self.events = []
        self.samples = 0

    def update(self, time_us, pos_ned, vel_ned):
        if time_us <= self.last_us:
            raise ValueError("GNSS clock must increase; reset the receiver between episodes")
        self.last_us = time_us
        relative = tuple(p - o for p, o in zip(pos_ned, self.origin_ned))
        point = self.frame.ned_to_geo(*relative)
        zones = tuple(z.name for z in self.config.denied if z.contains(point))
        previous = self.state
        if zones:
            self.state = "DENIED"
            self.queue.clear()  # Never deliver a buffered pre-entry fix inside a denied region.
            self.ready_us = time_us + round(self.config.recovery_s * 1e6)
        elif previous == "DENIED":
            self.ready_us = time_us + round(self.config.recovery_s * 1e6)
            self.state = "RECOVERING"
        elif time_us >= self.ready_us:
            self.state = "AVAILABLE"
        self.active_regions = zones
        if self.state != previous:
            self.events.append({"t": time_us * 1e-6, "event": "gnss_state", "state": self.state,
                                "regions": list(zones)})
        if time_us >= self.next_us:
            self.next_us = (time_us // self.period_us + 1) * self.period_us
            if self.state == "AVAILABLE":
                noisy = [p + self.rng.gauss(0, self.config.position_sigma_m) for p in relative]
                geo = self.frame.ned_to_geo(*noisy)
                velocity = tuple(v + self.rng.gauss(0, self.config.velocity_sigma_mps) for v in vel_ned)
                fix = GnssFix(time_us, geo.latitude_deg, geo.longitude_deg, geo.altitude_m, velocity)
                self.queue.append((time_us + round(self.config.latency_s * 1e6), fix))
                self.samples += 1
        latest = None
        while self.queue and self.queue[0][0] <= time_us:
            latest = self.queue.popleft()[1]
        return latest

    def status(self):
        return {"state": self.state, "regions": list(self.active_regions), "samples": self.samples}
