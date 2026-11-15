"""Battery: first-order Thevenin equivalent circuit (OCV(SOC) + R0 + R1||C1).

Valid for moderate C-rates at room temperature with a known OCV curve; it does not model
temperature dependence, ageing, cell imbalance or recovery hysteresis. The RC branch is
advanced with its exact discrete solution for a current held constant over the step.
"""
from __future__ import annotations

from dataclasses import dataclass
import math


@dataclass
class BatteryParams:
    cells: int
    capacity_ah: float
    r0: float
    r1: float
    c1: float
    ocv_curve: list  # [[soc, cell_volts], ...] ascending soc
    cutoff_cell_v: float
    avionics_current_a: float


class Battery:
    def __init__(self, p: BatteryParams, soc: float = 1.0) -> None:
        self.p = p
        self.soc = soc
        self.v_rc = 0.0
        self.current = 0.0
        self.voltage = self.ocv()
        self.consumed_ah = 0.0

    def ocv(self) -> float:
        curve = self.p.ocv_curve
        s = min(max(self.soc, 0.0), 1.0)
        for (s0, v0), (s1, v1) in zip(curve, curve[1:]):
            if s <= s1:
                return self.p.cells * (v0 + (v1 - v0) * (s - s0) / (s1 - s0))
        return self.p.cells * curve[-1][1]

    def terminal_voltage(self, current: float) -> float:
        return max(0.0, self.ocv() - self.v_rc - current * self.p.r0)

    def step(self, current: float, dt: float) -> None:
        """Advance with load current (A, discharge positive)."""
        p = self.p
        self.current = current
        tau = p.r1 * p.c1
        a = math.exp(-dt / tau) if tau > 0 else 0.0
        self.v_rc = a * self.v_rc + (1 - a) * p.r1 * current
        self.consumed_ah += current * dt / 3600.0
        self.soc = max(0.0, self.soc - current * dt / (3600.0 * p.capacity_ah))
        self.voltage = self.terminal_voltage(current)

    @property
    def cell_voltage(self) -> float:
        return self.voltage / self.p.cells

    @property
    def below_cutoff(self) -> bool:
        return self.cell_voltage < self.p.cutoff_cell_v
