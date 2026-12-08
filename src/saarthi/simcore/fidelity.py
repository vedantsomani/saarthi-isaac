"""Physics-fidelity profile: which optional higher-fidelity models the plant runs.

`baseline` is the validated plant that every retained result in docs/sim/VALIDATION.md was
produced with. With it, every optional model below is switched off and the simulation is
bit-identical to the pre-profile code (checked against recorded trace fingerprints).

`realistic` switches on every model in this module's list. Each one is an engineering
model with PROVISIONAL coefficients (documented in docs/sim/FIDELITY.md); none is fitted
to measurements of the owner's aircraft, because no thrust-stand, wind-tunnel or flight data
exists for it yet.

Models:
  rotor_inflow      momentum + blade-element rotor thrust: less thrust when climbing, more in
                    forward flight (translational lift); replaces the fixed vertical body drag
  rotor_drag        rotor H-force / blade-flapping drag proportional to rotor speed x in-plane
                    airspeed, applied at each hub (gives the nose-up flapping moment); replaces
                    the fixed horizontal body drag that stood in for it
  vortex_ring       mean thrust loss and low-frequency thrust fluctuation when descending into
                    the rotor's own wake (empirical, needs rotor_inflow)
  dryden_turbulence MIL-HDBK-1797 low-altitude Dryden spectra with altitude-dependent scale
                    lengths, in place of the first-order Gauss-Markov gust
  battery_thermal   lumped pack temperature (Joule heating vs convective cooling), Arrhenius-
                    style internal resistance, cold capacity derating, over-temperature events
  sensor_warmup     IMU/barometer die temperature starts at ambient and settles towards its
                    operating offset, so temperature-coefficient drift appears after power-on
"""
from __future__ import annotations

from dataclasses import asdict, dataclass, fields


@dataclass(frozen=True)
class Fidelity:
    rotor_inflow: bool = False
    rotor_drag: bool = False
    vortex_ring: bool = False
    dryden_turbulence: bool = False
    battery_thermal: bool = False
    sensor_warmup: bool = False

    def __post_init__(self) -> None:
        for f in fields(self):
            if type(getattr(self, f.name)) is not bool:
                raise ValueError(f"fidelity flag {f.name} must be true or false")
        if self.vortex_ring and not self.rotor_inflow:
            raise ValueError("vortex_ring needs rotor_inflow (it is defined on the inflow ratio)")

    @property
    def name(self) -> str:
        for key, profile in PROFILES.items():
            if profile == self:
                return key
        return "custom(" + ",".join(k for k, v in asdict(self).items() if v) + ")"

    @property
    def any(self) -> bool:
        return any(asdict(self).values())

    def to_dict(self) -> dict:
        return {"profile": self.name, **asdict(self)}

    @classmethod
    def parse(cls, value) -> "Fidelity":
        """Accept a profile name, a {flag: bool} mapping (optionally with `profile` as the base), or a Fidelity."""
        if isinstance(value, Fidelity):
            return value
        if value is None:
            return PROFILES["baseline"]
        if isinstance(value, str):
            if value not in PROFILES:
                raise ValueError(f"unknown fidelity profile {value!r}; choose one of {sorted(PROFILES)}")
            return PROFILES[value]
        if isinstance(value, dict):
            base = asdict(cls.parse(value.get("profile", "baseline")))
            unknown = set(value) - set(base) - {"profile"}
            if unknown:
                raise ValueError(f"unknown fidelity flags {sorted(unknown)}")
            base.update({k: v for k, v in value.items() if k != "profile"})
            return cls(**base)
        raise ValueError("fidelity must be a profile name or a mapping of flags")


PROFILES = {
    "baseline": Fidelity(),
    "realistic": Fidelity(rotor_inflow=True, rotor_drag=True, vortex_ring=True, dryden_turbulence=True,
                          battery_thermal=True, sensor_warmup=True),
}
