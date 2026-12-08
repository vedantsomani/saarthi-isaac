"""Battery: first-order Thevenin equivalent circuit (OCV(SOC) + R0 + R1||C1).

Valid for moderate C-rates with a known OCV curve; it does not model ageing, cell imbalance or
recovery hysteresis. The RC branch is advanced with its exact discrete solution for a current
held constant over the step.

Optional lumped thermal model (`battery_thermal` fidelity model, `thermal=True`): one pack
temperature T with
    m c dT/dt = I^2 R0(T) + v_rc^2 / R1(T) - hA (T - T_ambient)
and Arrhenius-style resistance R(T) = R_ref exp(k (T_ref - T)), so a cold pack sags more (and
reaches the cutoff voltage earlier: the cold-capacity loss emerges from the resistance, it is not
added separately) and a warm pack sags less. Crossing `warn_c` / `max_c` is reported as an event.
Not modelled: entropic heat, temperature gradients inside the pack, cooling that varies with
airflow, and temperature dependence of the OCV curve. Without `thermal` the model is unchanged.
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
    thermal: dict | None = None   # see THERMAL_DEFAULTS; PROVISIONAL values in the aircraft YAML


THERMAL_DEFAULTS = {
    "mass_kg": 1.35,                       # pack mass
    "specific_heat_j_per_kg_k": 1000.0,    # LiPo pouch cells, typical 900-1100
    "cooling_w_per_k": 1.6,                # h*A in propwash (~20 W/m^2K over ~0.08 m^2)
    "resistance_ref_c": 25.0,
    "resistance_temp_coeff_per_c": 0.022,  # R doubles ~31 C below the reference
    "warn_c": 60.0,
    "max_c": 70.0,
}


class Battery:
    def __init__(self, p: BatteryParams, soc: float = 1.0, *, thermal: bool = False, temperature_c: float = 25.0,
                 ambient_c: float = 25.0) -> None:
        self.p = p
        self.soc = soc
        self.v_rc = 0.0
        self.current = 0.0
        self.consumed_ah = 0.0
        self.thermal = thermal
        self.temperature_c = temperature_c
        self.ambient_c = ambient_c
        self.heat_w = 0.0
        self.events: list[dict] = []
        self._warned = self._over = False
        t = dict(THERMAL_DEFAULTS)
        t.update({k: (v["value"] if isinstance(v, dict) else v) for k, v in (p.thermal or {}).items()})
        self.thermal_params = t
        self.voltage = self.ocv()

    def ocv(self) -> float:
        curve = self.p.ocv_curve
        s = min(max(self.soc, 0.0), 1.0)
        for (s0, v0), (s1, v1) in zip(curve, curve[1:]):
            if s <= s1:
                return self.p.cells * (v0 + (v1 - v0) * (s - s0) / (s1 - s0))
        return self.p.cells * curve[-1][1]

    def resistance_scale(self) -> float:
        """Multiplier on R0 and R1 at the present pack temperature (1 without the thermal model)."""
        if not self.thermal:
            return 1.0
        t = self.thermal_params
        return math.exp(t["resistance_temp_coeff_per_c"] * (t["resistance_ref_c"] - self.temperature_c))

    def terminal_voltage(self, current: float) -> float:
        if not self.thermal:
            return max(0.0, self.ocv() - self.v_rc - current * self.p.r0)
        return max(0.0, self.ocv() - self.v_rc - current * self.p.r0 * self.resistance_scale())

    def step(self, current: float, dt: float) -> None:
        """Advance with load current (A, discharge positive)."""
        p = self.p
        self.current = current
        if self.thermal:
            self._step_thermal(current, dt)
            return
        tau = p.r1 * p.c1
        a = math.exp(-dt / tau) if tau > 0 else 0.0
        self.v_rc = a * self.v_rc + (1 - a) * p.r1 * current
        self.consumed_ah += current * dt / 3600.0
        self.soc = max(0.0, self.soc - current * dt / (3600.0 * p.capacity_ah))
        self.voltage = self.terminal_voltage(current)

    def _step_thermal(self, current: float, dt: float) -> None:
        p, t = self.p, self.thermal_params
        k = self.resistance_scale()
        r0, r1 = p.r0 * k, p.r1 * k
        tau = r1 * p.c1
        a = math.exp(-dt / tau) if tau > 0 else 0.0
        self.v_rc = a * self.v_rc + (1 - a) * r1 * current
        self.consumed_ah += current * dt / 3600.0
        self.soc = max(0.0, self.soc - current * dt / (3600.0 * p.capacity_ah))
        self.heat_w = current * current * r0 + (self.v_rc * self.v_rc / r1 if r1 > 0 else 0.0)
        cap = t["mass_kg"] * t["specific_heat_j_per_kg_k"]
        hA = t["cooling_w_per_k"]
        # Exact update of the linear cooling ODE for heat held over the step.
        t_inf = self.ambient_c + self.heat_w / hA
        self.temperature_c = t_inf + (self.temperature_c - t_inf) * math.exp(-dt * hA / cap)
        self.voltage = max(0.0, self.ocv() - self.v_rc - current * r0)
        if not self._warned and self.temperature_c >= t["warn_c"]:
            self._warned = True
            self.events.append({"event": "battery_hot", "temp_c": round(self.temperature_c, 2)})
        if not self._over and self.temperature_c >= t["max_c"]:
            self._over = True
            self.events.append({"event": "battery_overtemperature", "temp_c": round(self.temperature_c, 2)})

    @property
    def cell_voltage(self) -> float:
        return self.voltage / self.p.cells

    @property
    def below_cutoff(self) -> bool:
        return self.cell_voltage < self.p.cutoff_cell_v
