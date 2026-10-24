"""Airframe description shared by the plant, firmware parameters and Pegasus backend."""

from __future__ import annotations

from dataclasses import dataclass
import math
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parents[3]
DEFAULT_AIRFRAME = ROOT / "configs" / "airframe" / "iris.yaml"


@dataclass(frozen=True, slots=True)
class Rotor:
    x: float
    y: float
    direction: int  # +1 counter-clockwise seen from above


@dataclass(frozen=True, slots=True)
class Airframe:
    name: str
    mass: float
    inertia: tuple[float, float, float]
    kt: float
    kq: float
    omega_idle: float
    omega_max: float
    tau_up: float
    tau_down: float
    drag: tuple[float, float, float]
    rotors: tuple[Rotor, Rotor, Rotor, Rotor]
    sensors: dict

    @classmethod
    def load(cls, path: str | Path = DEFAULT_AIRFRAME) -> "Airframe":
        data = yaml.safe_load(Path(path).read_text(encoding="utf-8"))
        rotors = tuple(Rotor(float(r["x"]), float(r["y"]), int(r["direction"])) for r in data["rotors"])
        if len(rotors) != 4 or any(r.direction not in (-1, 1) for r in rotors):
            raise ValueError("airframe needs exactly four rotors with direction +1 or -1")
        frame = cls(
            name=str(data["name"]), mass=float(data["mass_kg"]),
            inertia=tuple(float(v) for v in data["inertia_kg_m2"]),
            kt=float(data["thrust_coefficient"]), kq=float(data["yaw_moment_coefficient"]),
            omega_idle=float(data["omega_idle_radps"]), omega_max=float(data["omega_max_radps"]),
            tau_up=float(data["motor_time_constant_up_s"]), tau_down=float(data["motor_time_constant_down_s"]),
            drag=tuple(float(v) for v in data["linear_drag_body"]), rotors=rotors, sensors=dict(data["sensors"]),
        )
        if frame.mass <= 0 or min(frame.inertia) <= 0 or frame.kt <= 0 or not 0 <= frame.omega_idle < frame.omega_max:
            raise ValueError("airframe mass, inertia, thrust coefficient and rotor speeds must be physical")
        return frame

    @property
    def max_thrust_n(self) -> float:
        return 4.0 * self.kt * self.omega_max ** 2

    @property
    def thrust_to_weight(self) -> float:
        return self.max_thrust_n / (self.mass * 9.80665)

    @property
    def hover_output(self) -> float:
        """Normalized motor output that hovers the vehicle (equal rotor shares)."""
        omega = math.sqrt(self.mass * 9.80665 / (4.0 * self.kt))
        return (omega - self.omega_idle) / (self.omega_max - self.omega_idle)

    def omega_from_output(self, output: float, armed: bool) -> float:
        if not armed:
            return 0.0
        return self.omega_idle + min(max(output, 0.0), 1.0) * (self.omega_max - self.omega_idle)

    def firmware_parameters(self) -> dict[str, float]:
        """FC parameter names (firmware/include/fc.h) for this airframe."""
        params = {
            "MASS": self.mass, "IXX": self.inertia[0], "IYY": self.inertia[1], "IZZ": self.inertia[2],
            "KT": self.kt, "KQ": self.kq, "W_IDLE": self.omega_idle, "W_MAX": self.omega_max,
        }
        for index, rotor in enumerate(self.rotors):
            params[f"ROT{index}_X"] = rotor.x
            params[f"ROT{index}_Y"] = rotor.y
            params[f"ROT{index}_DIR"] = float(rotor.direction)
        return params
