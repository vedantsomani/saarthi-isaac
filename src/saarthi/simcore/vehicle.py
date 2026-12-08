"""Six-degree-of-freedom quadrotor plant. Sole owner of the true aircraft state.

Integrator: classical RK4 on (position NED, velocity NED, attitude quaternion, body rate)
with the quaternion renormalised after every step. Rotor speeds use the exact solution of
the first-order motor lag for a command held over the step (zero-order hold); thrust
inside one step uses the rotor speeds at the end of the motor update. Contact and
collision penalty forces are evaluated inside every RK4 stage.

Modelled: four individual rotors (position, spin direction, thrust, reaction torque,
spin-up reaction, gyroscopic precession), ESC throttle quantisation and saturation,
battery-voltage-limited top speed, motor current draw, air density, linear (rotor/induced)
and quadratic (parasite) body drag on air-relative velocity, rotational damping,
Cheeseman-Bennett ground effect, four landing-gear contact points and four prop-tip points
with penalty normal force and regularised Coulomb friction, sphere-vs-prism building
collisions, per-rotor failures, prop strikes.

Optional higher-fidelity models (off in the validated `baseline` fidelity profile, on in
`realistic`; see fidelity.py and docs/sim/FIDELITY.md): momentum/blade-element rotor inflow
(thrust and torque vary with climb and edgewise airspeed; replaces the fixed vertical body
drag), rotor H-force / blade-flapping drag at each hub (replaces the fixed horizontal body
drag, and its hub height gives the nose-up flapping moment), empirical vortex ring state, and
a lumped battery thermal model.

Not modelled (stated limits): non-uniform and dynamic inflow, rotor-rotor interaction,
blade-flapping hub-stiffness moment, structural flexibility, detailed propwash on the
airframe. The ground effect model is applied only for h/R >= 0.5 and capped at `max_gain`.
"""
from __future__ import annotations

from dataclasses import dataclass, field
import math
from pathlib import Path

import yaml

from .battery import Battery, BatteryParams
from .environment import RHO0, Environment
from .fidelity import Fidelity
from .frames import Quat, Vec, q_derivative, q_from_euler, q_normalize, q_rotate, q_rotate_inv, v_cross

G = 9.80665
ROOT = Path(__file__).resolve().parents[3]
DEFAULT_AIRCRAFT = ROOT / "configs" / "sim" / "aircraft" / "tarot_ironman650_provisional.yaml"


def _v(item):
    return item["value"] if isinstance(item, dict) and "value" in item else item


@dataclass(frozen=True)
class RotorSpec:
    x: float
    y: float
    z: float
    direction: int


@dataclass(frozen=True)
class AircraftParams:
    name: str
    status: str
    mass: float
    inertia: Vec
    rotors: tuple[RotorSpec, ...]
    prop_radius: float
    kt: float
    kq: float
    rotor_inertia: float
    omega_idle: float
    omega_max_nominal: float
    voltage_nominal: float
    tau_up: float
    tau_down: float
    command_steps: int
    efficiency: float
    battery: BatteryParams
    drag_lin: Vec
    drag_quad: Vec
    drag_rot: Vec
    ground_effect_max: float
    ground_effect_min_hr: float
    contact_points: tuple[Vec, ...]
    contact_k: float
    contact_c: float
    friction: float
    hard_landing_speed: float
    body_radius: float
    prop_strike_speed: float
    raw: dict = field(repr=False, compare=False, default_factory=dict)

    @classmethod
    def load(cls, path: str | Path = DEFAULT_AIRCRAFT) -> "AircraftParams":
        d = yaml.safe_load(Path(path).read_text(encoding="utf-8"))
        if d.get("schema") != "saarthi.sim.aircraft/1":
            raise ValueError(f"{path}: unsupported aircraft schema {d.get('schema')!r}")
        r, m, b, a, c = d["rotors"], d["motor_esc"], d["battery"], d["aero"], d["contact"]
        rotors = tuple(RotorSpec(float(x["x"]), float(x["y"]), float(r["hub_height_m"]), int(x["direction"]))
                       for x in r["layout"])
        p = cls(
            name=d["name"], status=d.get("status", "UNKNOWN"),
            mass=float(_v(d["mass"]["total_kg"])), inertia=tuple(float(v) for v in _v(d["mass"]["inertia_kg_m2"])),
            rotors=rotors, prop_radius=float(_v(r["prop_diameter_m"])) / 2,
            kt=float(_v(r["thrust_coefficient"])), kq=float(_v(r["torque_coefficient"])),
            rotor_inertia=float(_v(r["rotor_inertia_kg_m2"])),
            omega_idle=float(m["omega_idle_radps"]), omega_max_nominal=float(m["omega_max_nominal_radps"]),
            voltage_nominal=float(m["voltage_nominal_v"]), tau_up=float(_v(m["time_constant_up_s"])),
            tau_down=float(_v(m["time_constant_down_s"])), command_steps=int(m["command_resolution"]),
            efficiency=float(_v(m["efficiency"])),
            battery=BatteryParams(int(b["cells_series"]), float(_v(b["capacity_ah"])), float(_v(b["r0_ohm"])),
                                  float(_v(b["r1_ohm"])), float(_v(b["c1_farad"])), b["ocv_curve"],
                                  float(b["cutoff_cell_v"]), float(b["avionics_current_a"]), b.get("thermal")),
            drag_lin=tuple(_v(a["linear_drag_body"])), drag_quad=tuple(_v(a["quadratic_drag_body"])),
            drag_rot=tuple(_v(a["rotational_drag"])), ground_effect_max=float(a["ground_effect"]["max_gain"]),
            ground_effect_min_hr=float(a["ground_effect"]["valid_min_height_over_radius"]),
            contact_points=tuple(tuple(float(v) for v in pt) for pt in c["points"]),
            contact_k=float(c["stiffness_n_per_m"]), contact_c=float(c["damping_n_s_per_m"]),
            friction=float(c["friction_coefficient"]), hard_landing_speed=float(c["hard_landing_speed_mps"]),
            body_radius=float(c["body_collision_radius_m"]), prop_strike_speed=float(c["prop_strike_speed_mps"]),
            raw=d,
        )
        if p.mass <= 0 or min(p.inertia) <= 0 or p.kt <= 0 or len(p.rotors) != 4:
            raise ValueError("aircraft mass, inertia, kT and four rotors must be physical")
        if any(x.direction not in (-1, 1) for x in p.rotors):
            raise ValueError("rotor direction must be +1 or -1")
        return p

    def firmware_parameters(self) -> dict[str, float]:
        """fc.h parameter names. KT/KQ at sea-level density; W_MAX at nominal voltage."""
        out = {"MASS": self.mass, "IXX": self.inertia[0], "IYY": self.inertia[1], "IZZ": self.inertia[2],
               "KT": self.kt, "KQ": self.kq, "W_IDLE": self.omega_idle, "W_MAX": self.omega_max_nominal}
        for i, r in enumerate(self.rotors):
            out[f"ROT{i}_X"], out[f"ROT{i}_Y"], out[f"ROT{i}_DIR"] = r.x, r.y, float(r.direction)
        return out

    @property
    def hover_omega(self) -> float:
        return math.sqrt(self.mass * G / (4 * self.kt))


@dataclass
class VehicleState:
    pos: Vec = (0.0, 0.0, 0.0)
    vel: Vec = (0.0, 0.0, 0.0)
    q: Quat = (1.0, 0.0, 0.0, 0.0)
    omega: Vec = (0.0, 0.0, 0.0)


@dataclass
class ExternalLoad:
    """Forces/torques owned by other subsystems (e.g. parachute), applied for one step."""
    force_ned: Vec = (0.0, 0.0, 0.0)
    torque_body: Vec = (0.0, 0.0, 0.0)
    added_mass: float = 0.0


class Vehicle:
    def __init__(self, params: AircraftParams, env: Environment, *, world=None, yaw: float = 0.0,
                 position_ned: Vec = (0.0, 0.0, 0.0), soc: float = 1.0, fidelity: Fidelity | None = None,
                 seed: int = 0, ambient_c: float = 25.0) -> None:
        self.p = params
        self.env = env
        self.world = world
        self.fidelity = fidelity = fidelity or Fidelity()
        gear = max(pt[2] for pt in params.contact_points)
        ground = self.ground_down(position_ned[0], position_ned[1], position_ned[2])
        # Start parked at static gear compression (no settling transient at power-up).
        static_depth = params.mass * G / (len(params.contact_points) * params.contact_k)
        start = (position_ned[0], position_ned[1], min(position_ned[2], ground - gear + static_depth))
        self.s = VehicleState(pos=start, q=q_from_euler(0.0, 0.0, yaw))
        self.rotor_omega = [0.0, 0.0, 0.0, 0.0]
        self.rotor_domega = [0.0, 0.0, 0.0, 0.0]
        self._rotor_start = [0.0] * 4
        self._rotor_target = [0.0] * 4
        self._rotor_tau = [1.0] * 4
        self.rotor_health = [1.0, 1.0, 1.0, 1.0]   # thrust multiplier; 0 = failed
        self.rotor_stuck: list[float | None] = [None, None, None, None]
        self.battery = Battery(params.battery, soc, thermal=fidelity.battery_thermal,
                               temperature_c=ambient_c, ambient_c=ambient_c)
        # Optional rotor aerodynamics. Thrust/torque ratios stay exactly 1.0 without them, so the
        # baseline arithmetic is unchanged (x * 1.0 == x in IEEE 754).
        self.thrust_ratio = [1.0, 1.0, 1.0, 1.0]
        self.torque_ratio = [1.0, 1.0, 1.0, 1.0]
        self.aero = None
        self._rotor_drag_k = 0.0
        dl = list(params.drag_lin)
        if fidelity.rotor_inflow or fidelity.rotor_drag:
            from .rotor_aero import RotorAero, RotorAeroParams
            aero_params = RotorAeroParams.from_aircraft(
                params.raw.get("rotor_aero", {}), kt=params.kt, kq=params.kq, radius=params.prop_radius,
                hover_omega=params.hover_omega, drag_lin_xy=0.5 * (params.drag_lin[0] + params.drag_lin[1]))
            self.aero_params = aero_params
            if fidelity.rotor_inflow:
                self.aero = RotorAero(aero_params, inflow=True, vortex_ring=fidelity.vortex_ring, seed=seed)
                dl[2] = 0.0          # axial rotor damping now comes from the inflow model
            if fidelity.rotor_drag:
                self._rotor_drag_k = aero_params.drag_coefficient
                dl[0] = dl[1] = 0.0  # the fixed horizontal "rotor drag" stand-in is replaced
        self._drag_lin = tuple(dl)
        self.rotor_drag_force: Vec = (0.0, 0.0, 0.0)
        self.time = 0.0
        self.specific_force_body: Vec = q_rotate_inv(self.s.q, (0.0, 0.0, -G))
        self.alpha_body: Vec = (0.0, 0.0, 0.0)
        self.accel_ned: Vec = (0.0, 0.0, 0.0)
        self.thrust: list[float] = [0.0] * 4
        self.on_ground = True
        self.contact_force = 0.0
        self.events: list[dict] = []
        self._in_contact_prev = True
        self._wall_contact_prev = False
        self.load = ExternalLoad()
        self._tips = tuple(self.rotor_tip_points())
        self._clear = False
        self._clear_walls = False
        self._in_vrs = False

    # ------------------------------------------------------------ geometry
    def ground_down(self, north: float, east: float, down: float | None = None) -> float:
        """NED down coordinate of the walkable surface under a point (ground 0, roofs negative)."""
        return self.world.ground_down(north, east, down) if self.world is not None else 0.0

    def rotor_tip_points(self):
        r = self.p.prop_radius
        return [(rot.x + r * math.copysign(0.7071, rot.x), rot.y + r * math.copysign(0.7071, rot.y), rot.z)
                for rot in self.p.rotors]

    # ------------------------------------------------------------ motors
    def _update_motors(self, commands, armed: bool, dt: float) -> None:
        p = self.p
        v_ratio = max(0.0, self.battery.voltage / p.voltage_nominal)
        omega_max = p.omega_max_nominal * min(v_ratio, 1.15)
        for i in range(4):
            if not armed:
                target = 0.0
            else:
                u = min(max(float(commands[i]), 0.0), 1.0)
                u = round(u * p.command_steps) / p.command_steps
                target = p.omega_idle + u * max(0.0, omega_max - p.omega_idle)
            if self.rotor_stuck[i] is not None:
                target = self.rotor_stuck[i]
            if self.rotor_health[i] <= 0.0:
                target = 0.0
            current = self.rotor_omega[i]
            tau = p.tau_up if target > current else p.tau_down
            self._rotor_start[i], self._rotor_target[i], self._rotor_tau[i] = current, target, tau

    def _rotor_at(self, i: int, h: float) -> tuple[float, float]:
        """Exact first-order rotor speed and its derivative at time h into the current step."""
        w0, wt, tau = self._rotor_start[i], self._rotor_target[i], self._rotor_tau[i]
        e = math.exp(-h / tau)
        return wt + (w0 - wt) * e, -(w0 - wt) * e / tau

    # ------------------------------------------------------------ dynamics
    def _derivative(self, pos: Vec, vel: Vec, q: Quat, omega: Vec, record: bool = False, h: float | None = None):
        p = self.p
        if h is not None:
            for i in range(4):
                self.rotor_omega[i], self.rotor_domega[i] = self._rotor_at(i, h)
        _, _, rho = self.env.air(pos[2])
        rho_ratio = rho / RHO0
        # Ground effect on the rotor plane (flat local surface under the vehicle).
        h = self.ground_down(pos[0], pos[1], pos[2]) - (pos[2] + p.rotors[0].z)
        hr = max(h, 1e-3) / p.prop_radius
        ge = 1.0
        if hr >= p.ground_effect_min_hr:
            ge = min(p.ground_effect_max, 1.0 / max(1e-6, 1.0 - (1.0 / (4.0 * hr)) ** 2))
        else:
            ge = p.ground_effect_max
        fx = fy = 0.0
        fz = 0.0
        tx = ty = tz = 0.0
        hz = 0.0  # rotor angular momentum about body z
        thrust = self.thrust
        tr, qr = self.thrust_ratio, self.torque_ratio
        for i, rot in enumerate(p.rotors):
            w = self.rotor_omega[i]
            t = p.kt * rho_ratio * w * w * ge * self.rotor_health[i] * tr[i]
            thrust[i] = t
            fz -= t
            tx += -rot.y * t       # r x (0,0,-T) with hub z offset contributing no roll/pitch torque
            ty += rot.x * t
            tz += rot.direction * (p.kq * rho_ratio * w * w * self.rotor_health[i] * qr[i] + p.rotor_inertia * self.rotor_domega[i])
            hz += -rot.direction * p.rotor_inertia * w
        # Gyroscopic precession of the rotor angular momentum: -omega x h
        tx += -(omega[1] * hz)
        ty += omega[0] * hz
        # Aerodynamic drag on air-relative velocity (body axes).
        wind = self.env.wind_ned(height_m=h)   # h = rotor-plane height above the local surface (shear, if configured)
        air_body = q_rotate_inv(q, (vel[0] - wind[0], vel[1] - wind[1], vel[2] - wind[2]))
        dl, dq = self._drag_lin, p.drag_quad
        if self._rotor_drag_k:
            # Rotor H-force (blade flapping / induced drag): -k rho/rho0 Omega u_inplane at each hub. Applied at the
            # hub, so a hub above the COM turns forward-flight drag into the nose-up flapping moment.
            k = self._rotor_drag_k * rho_ratio
            hx_sum = hy_sum = 0.0
            for i, rot in enumerate(p.rotors):
                ux = air_body[0] + omega[1] * rot.z - omega[2] * rot.y
                uy = air_body[1] + omega[2] * rot.x - omega[0] * rot.z
                c = -k * self.rotor_omega[i] * self.rotor_health[i]
                hx, hy = c * ux, c * uy
                hx_sum += hx
                hy_sum += hy
                tx += -rot.z * hy
                ty += rot.z * hx
                tz += rot.x * hy - rot.y * hx
            fx += hx_sum
            fy += hy_sum
            if record:
                self.rotor_drag_force = (hx_sum, hy_sum, 0.0)
        fx += -(dl[0] + dq[0] * rho_ratio * abs(air_body[0])) * air_body[0]
        fy += -(dl[1] + dq[1] * rho_ratio * abs(air_body[1])) * air_body[1]
        fz += -(dl[2] + dq[2] * rho_ratio * abs(air_body[2])) * air_body[2]
        tx += -p.drag_rot[0] * omega[0]
        ty += -p.drag_rot[1] * omega[1]
        tz += -p.drag_rot[2] * omega[2]
        force_world = q_rotate(q, (fx, fy, fz))
        fwx, fwy, fwz = force_world
        # Contacts: landing gear and prop tips against the walkable surface.
        contact_total = 0.0
        prop_hits = []
        points = p.contact_points
        tips = self._tips
        # Early out: no point of the airframe can touch a surface this step.
        candidates = () if self._clear else points + tips
        for k, pb in enumerate(candidates):
            pw = q_rotate(q, pb)
            px, py, pz = pos[0] + pw[0], pos[1] + pw[1], pos[2] + pw[2]
            depth = pz - self.ground_down(px, py, pz)
            if depth <= 0.0:
                continue
            wr = q_rotate(q, v_cross(omega, pb))
            vx, vy, vz = vel[0] + wr[0], vel[1] + wr[1], vel[2] + wr[2]
            normal = max(0.0, p.contact_k * depth + p.contact_c * vz)
            vt = math.sqrt(vx * vx + vy * vy)
            scale = p.friction * normal / math.sqrt(vt * vt + 0.02 * 0.02)
            f = (-scale * vx, -scale * vy, -normal)
            fwx += f[0]; fwy += f[1]; fwz += f[2]
            fb = q_rotate_inv(q, f)
            tb = v_cross(pb, fb)
            tx += tb[0]; ty += tb[1]; tz += tb[2]
            contact_total += normal
            if k >= len(points):
                prop_hits.append((k - len(points), math.sqrt(vx * vx + vy * vy + vz * vz)))
        # Building walls: sphere-vs-prism penalty contact.
        wall = None
        if self.world is not None and not self._clear_walls:
            wall = self.world.sphere_contact(pos, p.body_radius)
            if wall is not None:
                depth, nrm = wall
                vn = vel[0] * nrm[0] + vel[1] * nrm[1] + vel[2] * nrm[2]
                mag = max(0.0, 8000.0 * depth - 300.0 * vn)
                fwx += mag * nrm[0]; fwy += mag * nrm[1]; fwz += mag * nrm[2]
        ext = self.load
        fwx += ext.force_ned[0]; fwy += ext.force_ned[1]; fwz += ext.force_ned[2]
        tx += ext.torque_body[0]; ty += ext.torque_body[1]; tz += ext.torque_body[2]
        mass = p.mass + ext.added_mass
        acc = (fwx / mass, fwy / mass, fwz / mass + G)
        ix, iy, iz = p.inertia
        alpha = ((tx - (omega[1] * omega[2] * (iz - iy))) / ix,
                 (ty - (omega[2] * omega[0] * (ix - iz))) / iy,
                 (tz - (omega[0] * omega[1] * (iy - ix))) / iz)
        if record:
            self.contact_force = contact_total
            self._prop_hits = prop_hits
            self._wall = wall
        return vel, acc, q_derivative(q, omega), alpha

    def _update_clearance(self, dt: float) -> None:
        """Decide once per step whether contact/collision geometry can matter.

        Conservative: the airframe's reach (gear, prop tips, collision sphere) plus the
        distance it can travel this step (|v| dt + margin) must stay clear of the surface under
        the vehicle and of every obstacle in its grid cell neighbourhood."""
        s = self.s
        reach = max(self.p.body_radius, max(math.sqrt(sum(c * c for c in pt)) for pt in self.p.contact_points + self._tips))
        travel = math.sqrt(sum(v * v for v in s.vel)) * dt + 0.05
        n, e, d = s.pos
        surface = self.ground_down(n, e, d)
        self._clear = (surface - d) > reach + travel
        if self.world is None:
            self._clear_walls = True
        else:
            near = self.world.sphere_contact(s.pos, reach + travel + 0.5)
            self._clear_walls = near is None
            if near is not None:
                self._clear = False

    def _update_rotor_aero(self, dt: float) -> None:
        """Quasi-steady inflow (and VRS) per rotor from the state at the start of the step, held over the step."""
        s, p = self.s, self.p
        n, e, d = s.pos
        h = self.ground_down(n, e, d) - (d + p.rotors[0].z)
        wind = self.env.wind_ned(height_m=h)
        air = q_rotate_inv(s.q, (s.vel[0] - wind[0], s.vel[1] - wind[1], s.vel[2] - wind[2]))
        om = s.omega
        hubs = [(air[0] + om[1] * r.z - om[2] * r.y, air[1] + om[2] * r.x - om[0] * r.z,
                 air[2] + om[0] * r.y - om[1] * r.x) for r in p.rotors]
        aero = self.aero
        aero.update(hubs, self.rotor_omega, dt)
        self.thrust_ratio[:] = aero.thrust_ratio
        self.torque_ratio[:] = aero.torque_ratio
        if aero.vortex_ring:
            sev = aero.vrs_max
            if sev >= 0.5 and not self._in_vrs:
                self._in_vrs = True
                self.events.append({"t": round(self.time, 6), "event": "vortex_ring_state", "severity": round(sev, 3),
                                    "descent_over_vh": round(-min(aero.x), 3)})
            elif sev < 0.2 and self._in_vrs:
                self._in_vrs = False
                self.events.append({"t": round(self.time, 6), "event": "vortex_ring_exit"})

    def step(self, commands, armed: bool, dt: float) -> None:
        self._update_motors(commands, armed, dt)
        self._update_clearance(dt)
        if self.aero is not None:
            self._update_rotor_aero(dt)
        s = self.s

        def add(a, b, h):
            return tuple(x + h * y for x, y in zip(a, b))

        k1 = self._derivative(s.pos, s.vel, s.q, s.omega, h=0.0)
        k2 = self._derivative(add(s.pos, k1[0], dt / 2), add(s.vel, k1[1], dt / 2), add(s.q, k1[2], dt / 2), add(s.omega, k1[3], dt / 2), h=dt / 2)
        k3 = self._derivative(add(s.pos, k2[0], dt / 2), add(s.vel, k2[1], dt / 2), add(s.q, k2[2], dt / 2), add(s.omega, k2[3], dt / 2), h=dt / 2)
        k4 = self._derivative(add(s.pos, k3[0], dt), add(s.vel, k3[1], dt), add(s.q, k3[2], dt), add(s.omega, k3[3], dt), h=dt)

        def comb(x, i):
            return tuple(x0 + dt / 6 * (a + 2 * b + 2 * c + d)
                         for x0, a, b, c, d in zip(x, k1[i], k2[i], k3[i], k4[i]))

        s.pos, s.vel, s.omega = comb(s.pos, 0), comb(s.vel, 1), comb(s.omega, 3)
        s.q = q_normalize(comb(s.q, 2))
        # Post-step evaluation: specific force and angular acceleration for the IMUs.
        _, acc, _, alpha = self._derivative(s.pos, s.vel, s.q, s.omega, record=True, h=dt)
        self.accel_ned = acc
        self.alpha_body = alpha
        self.specific_force_body = q_rotate_inv(s.q, (acc[0], acc[1], acc[2] - G))
        # Electrical load: shaft power / efficiency at the present terminal voltage.
        _, _, rho = self.env.air(s.pos[2])
        if self.aero is None:
            shaft = sum(self.p.kq * rho / RHO0 * w ** 3 * h for w, h in zip(self.rotor_omega, self.rotor_health))
        else:
            shaft = sum(self.p.kq * rho / RHO0 * w ** 3 * h * r
                        for w, h, r in zip(self.rotor_omega, self.rotor_health, self.torque_ratio))
        current = shaft / (self.p.efficiency * max(self.battery.voltage, 1.0)) + self.p.battery.avionics_current_a
        self.battery.step(current, dt)
        if self.battery.events:
            self.events.extend({"t": round(self.time + dt, 6), **e} for e in self.battery.events)
            self.battery.events.clear()
        if self.env.dryden is not None:
            self.env.step(dt, height_m=self.ground_down(s.pos[0], s.pos[1], s.pos[2]) - s.pos[2], vel_ned=s.vel)
        else:
            self.env.step(dt)
        self.time += dt
        self._contact_events()

    def _contact_events(self) -> None:
        touching = self.contact_force > 0.5
        if touching and not self._in_contact_prev:
            speed = self.s.vel[2]
            kind = "hard_landing" if speed > self.p.hard_landing_speed else "touchdown"
            self.events.append({"t": self.time, "event": kind, "vertical_speed_mps": round(speed, 3)})
        self._in_contact_prev = touching
        self.on_ground = touching
        for index, speed in getattr(self, "_prop_hits", []):
            if self.rotor_health[index] > 0 and speed > self.p.prop_strike_speed and self.rotor_omega[index] > 50:
                self.rotor_health[index] = 0.0
                self.events.append({"t": self.time, "event": "prop_strike", "rotor": index, "speed_mps": round(speed, 3)})
        wall = getattr(self, "_wall", None)
        if wall is not None and not self._wall_contact_prev:
            speed = math.sqrt(sum(v * v for v in self.s.vel))
            self.events.append({"t": self.time, "event": "collision", "speed_mps": round(speed, 3)})
            if speed > 2.0:
                worst = max(range(4), key=lambda i: self.rotor_omega[i])
                self.rotor_health[worst] = 0.0
                self.events.append({"t": self.time, "event": "prop_strike", "rotor": worst, "speed_mps": round(speed, 3)})
        self._wall_contact_prev = wall is not None
