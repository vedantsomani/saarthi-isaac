"""Parachute servo-latch system, modelled as an external-load provider.

Integration level: functional model, not cycle-accurate; not HIL. Canopy, timing and envelope
values come from configs/sim/parachute_provisional.yaml and are PROVISIONAL.

Documented behaviour used (P2_parachute.md, decisions D197 as superseded by D200, D481):
  * Arming is joint: both H7 and G474 must request it together. A single MCU cannot arm.
  * Once ARMED, the latch is retained. Only a G474 disarm or a power cycle clears it.
    H7 and G474 resets do not clear it.
  * G474 may deploy alone once armed. H7 may deploy only after the G474 failure has been
    qualified for 50 ms (H7_FAILOVER_QUALIFY_S, documented).
  * Motor ARM is dropped before the FIRE permission is asserted (see G474OutputStage.deploy_disarm).
  * Total power loss cannot deploy. Nothing fires while the system is UNAVAILABLE.
  * The latch is spring-held and needs no pulses to hold. There is no pyro, no firing
    reservoir and no continuity circuit.

Outcome classes (evaluated at pack release, or earlier at ground contact):
  IN_ENVELOPE         released inside the PROVISIONAL envelope and inflated fully
  OUTSIDE_ENVELOPE    released outside the envelope (height, air speed or descent rate); ground not reached
  TOO_LOW             ground reached before full inflation
  FAILED              injected failure: no release, fouled canopy, or PWM open circuit
"""
from __future__ import annotations

from dataclasses import dataclass
import math
from pathlib import Path

import yaml

from .vehicle import ExternalLoad

ROOT = Path(__file__).resolve().parents[3]
DEFAULT_CONFIG = ROOT / "configs" / "sim" / "parachute_provisional.yaml"

# Documented: P2_parachute.md ("H7 may deploy after 50 ms stable qualified fault/select").
H7_FAILOVER_QUALIFY_S = 0.05

UNAVAILABLE = "UNAVAILABLE"
SAFE = "SAFE"
ARMED = "ARMED"
DEPLOY_REQUESTED = "DEPLOY_REQUESTED"
DEPLOYING = "DEPLOYING"
DEPLOYED = "DEPLOYED"
FAILED = "FAILED"
STATES = (UNAVAILABLE, SAFE, ARMED, DEPLOY_REQUESTED, DEPLOYING, DEPLOYED, FAILED)

IN_ENVELOPE = "IN_ENVELOPE"
OUTSIDE_ENVELOPE = "OUTSIDE_ENVELOPE"
TOO_LOW = "TOO_LOW"
OUTCOME_FAILED = "FAILED"

FAILURE_KINDS = ("SERVO_NO_RELEASE", "CANOPY_FOULED", "PWM_OPEN_CIRCUIT")
FOULED_CANOPY_FRACTION = 0.1  # PROVISIONAL: fraction of Cd*A that a fouled canopy still presents


@dataclass(frozen=True)
class ParachuteParams:
    canopy_diameter_m: float
    cd: float
    canopy_added_mass_kg: float
    trigger_latency_s: float
    opening_time_s: float
    min_height_agl_m: float
    max_airspeed_mps: float
    max_descent_rate_mps: float

    @property
    def area_m2(self) -> float:
        return math.pi * (self.canopy_diameter_m / 2.0) ** 2

    @property
    def cda_m2(self) -> float:
        return self.cd * self.area_m2

    @classmethod
    def load(cls, path: str | Path = DEFAULT_CONFIG) -> "ParachuteParams":
        d = yaml.safe_load(Path(path).read_text(encoding="utf-8"))
        if d.get("schema") != "saarthi.sim.parachute/1":
            raise ValueError(f"{path}: unsupported parachute schema {d.get('schema')!r}")
        c, t, e = d["canopy"], d["timing"], d["envelope"]
        p = cls(
            canopy_diameter_m=float(c["diameter_m"]), cd=float(c["cd"]),
            canopy_added_mass_kg=float(c["added_mass_kg"]),
            trigger_latency_s=float(t["trigger_latency_s"]), opening_time_s=float(t["opening_time_s"]),
            min_height_agl_m=float(e["min_height_agl_m"]), max_airspeed_mps=float(e["max_airspeed_mps"]),
            max_descent_rate_mps=float(e["max_descent_rate_mps"]),
        )
        if p.canopy_diameter_m <= 0 or p.cd <= 0 or p.opening_time_s <= 0 or p.trigger_latency_s < 0:
            raise ValueError("canopy diameter, Cd and opening time must be positive; latency non-negative")
        return p


class Parachute:
    """Load provider (`update(sim, dt) -> ExternalLoad | None`) plus the arm/request interface.

    `sim` needs: `t`, `vehicle.s.pos/vel`, `vehicle.ground_down(n, e, d)`, `env.air(down)`, `env.wind_ned()`.
    """

    name = "PARACHUTE_SERVO_LATCH (PROVISIONAL canopy, timing and envelope)"

    def __init__(self, params: ParachuteParams | None = None, *, powered: bool = True,
                 output_stage=None) -> None:
        self.p = params if params is not None else ParachuteParams.load()
        self.output_stage = output_stage
        self.state = SAFE if powered else UNAVAILABLE
        self.outcome: str | None = None
        self.failure: str | None = None
        self.events: list[dict] = []
        self._g474_fault_since: float | None = None
        self._t_request: float | None = None
        self._request_source: str | None = None
        self._t_release: float | None = None
        self._released = False
        self._canopy_fraction = 1.0
        self._waiting_motors = False
        self._last_agl: float | None = None
        self._last_airspeed: float | None = None
        self._last_descent: float | None = None

    # ------------------------------------------------------------ power and arm
    def power_loss(self, t: float) -> None:
        """Total loss of power. Retained ARMED is cleared (power cycle). A pending request is
        cancelled. A canopy already released continues to inflate mechanically."""
        if self.state in (SAFE, ARMED):
            self.state = UNAVAILABLE
            self._event(t, "POWER_LOSS_DISARMED")
        elif self.state == DEPLOY_REQUESTED:
            self.state = UNAVAILABLE
            self._t_request = None
            self._waiting_motors = False
            self._event(t, "DEPLOY_CANCELLED_POWER_LOSS")
        else:
            self._event(t, "POWER_LOSS_IGNORED_STATE", state=self.state)

    def power_restore(self, t: float) -> None:
        """Power returns. Latch is SAFE and disarmed. Arming must be requested again."""
        if self.state == UNAVAILABLE:
            self.state = SAFE
            self._event(t, "POWER_RESTORED_SAFE")

    def arm(self, t: float, by_h7: bool, by_g474: bool) -> bool:
        """Joint arm. Only a request from both MCUs at once arms the latch."""
        if self.state == UNAVAILABLE:
            self._event(t, "ARM_REJECTED", reason="UNPOWERED")
            return False
        if self.state == ARMED:
            return True
        if not (by_h7 and by_g474):
            self._event(t, "ARM_REJECTED", reason="SINGLE_MCU", by_h7=bool(by_h7), by_g474=bool(by_g474))
            return False
        if self.state != SAFE:
            self._event(t, "ARM_REJECTED", reason=f"STATE_{self.state}")
            return False
        self.state = ARMED
        self._event(t, "ARMED_JOINT")
        return True

    def disarm(self, t: float, by_g474: bool = True) -> bool:
        """Only G474 can clear the retained ARMED latch. A disarm during DEPLOY_REQUESTED cancels it."""
        if not by_g474:
            self._event(t, "DISARM_REJECTED", reason="H7_CANNOT_DISARM")
            return False
        if self.state == ARMED:
            self.state = SAFE
            self._event(t, "DISARMED_BY_G474")
            return True
        if self.state == DEPLOY_REQUESTED:
            self.state = SAFE
            self._t_request = None
            self._waiting_motors = False
            self._event(t, "DEPLOY_CANCELLED_DISARM")
            return True
        return False

    def notify_g474_fault(self, t: float, failed: bool) -> None:
        """Mirror of the G474 FAILED latch (U102/U103). Starts the 50 ms H7 qualification."""
        if failed and self._g474_fault_since is None:
            self._g474_fault_since = t
            self._event(t, "G474_FAILED_LATCH_SET")
        elif not failed and self._g474_fault_since is not None:
            self._g474_fault_since = None
            self._event(t, "G474_FAILED_LATCH_CLEAR")

    # ------------------------------------------------------------ deployment
    def request_deploy(self, t: float, source: str) -> bool:
        if source not in ("G474", "H7"):
            raise ValueError("source must be 'G474' or 'H7'")
        if self.state != ARMED:
            self._event(t, "DEPLOY_REJECTED", source=source, reason=f"STATE_{self.state}")
            return False
        if source == "G474" and self._g474_fault_since is not None:
            # P2_parachute.md: the G474 branch requires FAILED_A_N (healthy) and a valid POR.
            self._event(t, "DEPLOY_REJECTED", source=source, reason="G474_FAILED_LATCH_SET")
            return False
        if source == "H7":
            since = self._g474_fault_since
            if since is None or t - since < H7_FAILOVER_QUALIFY_S - 1e-12:
                self._event(t, "DEPLOY_REJECTED", source=source, reason="H7_NOT_QUALIFIED")
                return False
        if self.failure == "PWM_OPEN_CIRCUIT":
            self.state = FAILED
            self.outcome = OUTCOME_FAILED
            self._event(t, "DEPLOY_FAILED", source=source, reason="PWM_OPEN_CIRCUIT")
            return False
        self._t_request = t
        self._request_source = source
        self.state = DEPLOY_REQUESTED
        if self.output_stage is not None:
            self.output_stage.deploy_disarm(t)
        self._event(t, "DEPLOY_REQUESTED", source=source)
        return True

    def inject_failure(self, kind: str) -> None:
        if kind not in FAILURE_KINDS:
            raise ValueError(f"unknown failure kind {kind!r}; expected one of {FAILURE_KINDS}")
        self.failure = kind  # applies to the next request/release; the time of injection is not logged

    # ------------------------------------------------------------ load provider
    def update(self, sim, dt: float):
        t = float(sim.t)
        self._progress(sim, t)
        if not self._released:
            return None
        return self._load(sim, t)

    def _progress(self, sim, t: float) -> None:
        if self.state == DEPLOY_REQUESTED:
            if t < self._t_request + self.p.trigger_latency_s:
                return
            if self.output_stage is not None and not self.output_stage.motors_disabled:
                if not self._waiting_motors:
                    self._waiting_motors = True
                    self._event(t, "DEPLOY_WAIT_MOTOR_DISARM")
                return
            self._release(sim, t)
        if not self._released:
            return
        agl = self._agl(sim)
        t_full = self._t_release + self.p.opening_time_s
        if self.state == DEPLOYING and t < t_full and self._on_ground(sim) and self.outcome != TOO_LOW:
            self.outcome = TOO_LOW
            self._event(t, "GROUND_BEFORE_FULL_INFLATION", agl_m=agl)
        if self.state == DEPLOYING and t >= t_full:
            if self._canopy_fraction < 1.0:
                self.state = FAILED
                if self.outcome != TOO_LOW:
                    self.outcome = OUTCOME_FAILED
                self._event(t, "CANOPY_NOT_INFLATED")
            else:
                self.state = DEPLOYED
                self._event(t, "FULLY_INFLATED")

    def _release(self, sim, t: float) -> None:
        self._waiting_motors = False
        if self.failure == "SERVO_NO_RELEASE":
            self.state = FAILED
            self.outcome = OUTCOME_FAILED
            self._event(t, "RELEASE_FAILED", reason="SERVO_NO_RELEASE")
            return
        if self.failure == "CANOPY_FOULED":
            self._canopy_fraction = FOULED_CANOPY_FRACTION
        self._t_release = t
        self._released = True
        agl = self._agl(sim)
        air = self._airspeed(sim)
        descent = float(sim.vehicle.s.vel[2])
        self._last_agl, self._last_airspeed, self._last_descent = agl, air, descent
        violations = []
        if agl < self.p.min_height_agl_m:
            violations.append("MIN_HEIGHT")
        if air > self.p.max_airspeed_mps:
            violations.append("MAX_AIRSPEED")
        if descent > self.p.max_descent_rate_mps:
            violations.append("MAX_DESCENT_RATE")
        self.outcome = OUTSIDE_ENVELOPE if violations else IN_ENVELOPE
        self.state = DEPLOYING
        self._event(t, "PACK_RELEASED", agl_m=agl, airspeed_mps=air, descent_mps=descent,
                    violations=violations)

    def _on_ground(self, sim) -> bool:
        """Ground contact. The vehicle origin rests a gear height above the surface in the real sim,
        so the contact flag is authoritative; AGL <= 0 is the fallback for minimal fakes."""
        return bool(getattr(sim.vehicle, "on_ground", False)) or self._agl(sim) <= 0.0

    def _load(self, sim, t: float):
        if self._on_ground(sim):
            return None  # canopy on the ground: no further aerodynamic force
        ramp = min(1.0, max(0.0, (t - self._t_release) / self.p.opening_time_s))
        wind = sim.env.wind_ned()
        vel = sim.vehicle.s.vel
        v_rel = tuple(vel[i] - wind[i] for i in range(3))
        speed = math.sqrt(sum(c * c for c in v_rel))
        rho = sim.env.air(sim.vehicle.s.pos[2])[2]
        k = -0.5 * rho * speed * self.p.cda_m2 * self._canopy_fraction * ramp
        return ExternalLoad(force_ned=(k * v_rel[0], k * v_rel[1], k * v_rel[2]),
                            torque_body=(0.0, 0.0, 0.0), added_mass=self.p.canopy_added_mass_kg)

    def _agl(self, sim) -> float:
        pos = sim.vehicle.s.pos
        return float(sim.vehicle.ground_down(pos[0], pos[1], pos[2]) - pos[2])

    def _airspeed(self, sim) -> float:
        wind = sim.env.wind_ned()
        vel = sim.vehicle.s.vel
        return math.sqrt(sum((vel[i] - wind[i]) ** 2 for i in range(3)))

    # ------------------------------------------------------------ status
    def status(self) -> dict:
        return {
            "model": self.name,
            "state": self.state,
            "outcome": self.outcome,
            "failure": self.failure,
            "request_source": self._request_source,
            "released": self._released,
            "canopy_fraction": self._canopy_fraction,
            "release": {"agl_m": self._last_agl, "airspeed_mps": self._last_airspeed,
                        "descent_mps": self._last_descent},
            "events": list(self.events),
        }

    def _event(self, t: float, name: str, **info) -> None:
        self.events.append({"t": round(t, 9), "event": name, **info})
