"""Physics, frames, sensors, timing and isolation checks for the simulator core (no Kit, no GPU)."""
from __future__ import annotations

import math
import statistics

import pytest

from saarthi.fcsim.wire import ARM, ARM_KEEP, MODE_ALT_HOLD, CommandFrame
from saarthi.simcore import frames as fr
from saarthi.simcore.battery import Battery
from saarthi.simcore.environment import RHO0, Environment, EnvironmentConfig
from saarthi.simcore.fcw_multi import MultiSensorFirmware, Odometry
from saarthi.simcore.sensors import BaroOut, Fault, ImuOut, MagOut
from saarthi.simcore.sim import SimConfig, Simulation
from saarthi.simcore.vehicle import AircraftParams, Vehicle

G = 9.80665


# ------------------------------------------------------------------ frames
def test_quaternion_rotation_matches_matrix_and_euler_roundtrip():
    q = fr.q_from_euler(0.3, -0.2, 1.1)
    v = (1.0, -2.0, 0.5)
    assert fr.q_rotate(q, v) == pytest.approx(fr.mat_vec(fr.rot_matrix(q), v), abs=1e-12)
    assert fr.q_rotate_inv(q, fr.q_rotate(q, v)) == pytest.approx(v, abs=1e-12)
    assert fr.q_to_euler(q) == pytest.approx((0.3, -0.2, 1.1), abs=1e-12)


def test_frame_conversions():
    assert fr.ned_to_enu((1, 2, 3)) == (2, 1, -3)
    assert fr.enu_to_ned(fr.ned_to_enu((1, 2, 3))) == (1, 2, 3)
    assert fr.frd_to_flu((1, 2, 3)) == (1, -2, -3)
    # Yaw 90 deg (nose east) in NED/FRD: body forward is ENU +x, body left is ENU +y (north).
    q = fr.q_frd_ned_to_flu_enu(fr.q_from_euler(0, 0, math.pi / 2))
    assert fr.q_rotate(q, (1, 0, 0)) == pytest.approx((1, 0, 0), abs=1e-12)
    assert fr.q_rotate(q, (0, 1, 0)) == pytest.approx((0, 1, 0), abs=1e-12)
    # Roll right-wing-down 30 deg: FRD right axis points down in NED.
    q = fr.q_from_euler(math.radians(30), 0, 0)
    assert fr.q_rotate(q, (0, 1, 0))[2] > 0


def test_panda_hpr_matches_ned_attitude():
    core = pytest.importorskip("panda3d.core")
    q = fr.q_from_euler(0.25, -0.4, 0.9)
    h, p, r = fr.frd_ned_to_panda_hpr(q)
    m = core.Mat3()
    core.compose_matrix(m, core.LVecBase3f(1, 1, 1), core.LVecBase3f(0, 0, 0), core.LVecBase3f(h, p, r))
    for body_frd in ((1, 0, 0), (0, 1, 0), (0, 0, 1)):
        expected_enu = fr.ned_to_enu(fr.q_rotate(q, body_frd))
        # Panda model axes: +Y forward, +X right, +Z up  (FRD -> (y=f, x=r, z=-d))
        model = core.LVecBase3f(body_frd[1], body_frd[0], -body_frd[2])
        got = m.xform(model)
        assert (got[0], got[1], got[2]) == pytest.approx(expected_enu, abs=1e-5)


# ------------------------------------------------------------------ plant
def _airborne(altitude=20.0):
    p = AircraftParams.load()
    env = Environment(EnvironmentConfig(), seed=1)
    v = Vehicle(p, env, position_ned=(0.0, 0.0, -altitude))
    return p, env, v


def test_hover_thrust_balance():
    p, env, v = _airborne()
    rho = env.air(v.s.pos[2])[2]
    v.rotor_omega = [p.hover_omega * math.sqrt(RHO0 / rho)] * 4
    v.rotor_domega = [0.0] * 4
    _, acc, _, alpha = v._derivative(v.s.pos, v.s.vel, v.s.q, v.s.omega)
    assert abs(acc[2]) < 1e-3 and max(map(abs, alpha)) < 1e-9
    # Hover needs a plausible share of the motor range on the provisional airframe.
    assert 0.3 < (p.hover_omega - p.omega_idle) / (p.omega_max_nominal - p.omega_idle) < 0.7


@pytest.mark.parametrize("rotor,expect", [(0, (-1, 1, 1)), (1, (1, -1, 1)), (2, (1, 1, -1)), (3, (-1, -1, -1))])
def test_motor_torque_signs_match_firmware_mixer(rotor, expect):
    """Speeding up one rotor: roll/pitch from its FRD position, yaw from its spin direction."""
    p, env, v = _airborne()
    base = p.hover_omega
    v.rotor_omega = [base] * 4
    v.rotor_omega[rotor] = base * 1.1
    v.rotor_domega = [0.0] * 4
    _, _, _, alpha = v._derivative(v.s.pos, v.s.vel, v.s.q, v.s.omega)
    assert tuple(math.copysign(1, a) for a in alpha) == expect
    r = p.rotors[rotor]
    assert math.copysign(1, alpha[0]) == -math.copysign(1, r.y)
    assert math.copysign(1, alpha[1]) == math.copysign(1, r.x)
    assert math.copysign(1, alpha[2]) == r.direction


def _tumble(dt, duration=1.0):
    p, env, v = _airborne(50)
    commands = (0.62, 0.48, 0.55, 0.51)
    v.rotor_omega = [p.omega_idle + u * (p.omega_max_nominal * v.battery.voltage / p.voltage_nominal - p.omega_idle) for u in commands]
    for _ in range(round(duration / dt)):
        v.step(commands, True, dt)
    return v.s


def _errors(ref_dt=0.0000625):
    ref = _tumble(ref_dt)
    out = []
    for dt in (0.004, 0.002, 0.001):
        s = _tumble(dt)
        out.append(math.dist(s.pos, ref.pos) + math.dist(s.q, ref.q))
    return out


def test_rigid_body_and_rotor_lag_converge_at_high_order(monkeypatch):
    """RK4 rigid body with the exact rotor-lag solution inside the stages (battery frozen)."""
    from saarthi.simcore import battery
    monkeypatch.setattr(battery.Battery, "step", lambda self, current, dt: None)
    e = _errors()
    assert e[0] / e[1] > 8 and e[1] / e[2] > 8
    assert e[2] < 1e-8


def test_full_plant_convergence_is_first_order_from_battery_coupling():
    """Documented limitation: explicit battery-voltage feedback makes the full plant first order.
    At the selected 1 kHz the error after 1 s of aggressive tumbling must stay sub-millimetre."""
    e = _errors()
    assert 1.6 < e[0] / e[1] < 2.6 and 1.6 < e[1] / e[2] < 2.6
    assert e[2] < 1e-3


def test_battery_sag_and_discharge():
    p = AircraftParams.load()
    b = Battery(p.battery, soc=1.0)
    v0 = b.voltage
    b.step(20.0, 0.001)
    assert v0 - b.voltage == pytest.approx(20.0 * p.battery.r0, rel=0.05)
    for _ in range(60000):
        b.step(20.0, 0.001)
    assert b.consumed_ah == pytest.approx(20.0 * 60.001 / 3600, rel=1e-3)
    assert b.v_rc == pytest.approx(20.0 * p.battery.r1 * (1 - math.exp(-60 / (p.battery.r1 * p.battery.c1))), rel=0.02)


def test_drop_landing_contact_and_rest():
    p, env, v = _airborne(1.24)
    for _ in range(3000):
        v.step((0, 0, 0, 0), False, 0.001)
    kinds = [e["event"] for e in v.events]
    assert "touchdown" in kinds or "hard_landing" in kinds
    impact = next(e for e in v.events if e["event"] in ("touchdown", "hard_landing"))
    assert impact["vertical_speed_mps"] == pytest.approx(math.sqrt(2 * G * 1.0), rel=0.1)
    gear = max(pt[2] for pt in p.contact_points)
    assert v.s.pos[2] == pytest.approx(-gear, abs=0.01)   # resting on the gear, not tunnelled
    assert max(abs(x) for x in v.s.vel) < 0.01


# ------------------------------------------------------------------ full loop
def _hover_controller(sim):
    if sim.step_index % 20 == 0:
        t = sim.t
        sim.set_command(CommandFrame(time_us=sim.time_us, arm=ARM if t > 0.5 else ARM_KEEP, mode=MODE_ALT_HOLD,
                                     sticks=(0, 0, 0, 0.0 if t < 1.0 else (0.8 if t < 3.0 else 0.5))))


def test_firmware_flies_alt_hold_with_all_sensors():
    sim = Simulation(SimConfig(seed=3))
    sim.run(6.0, _hover_controller)
    assert sim.actuator.armed and sim.actuator.mode_name == "ALT_HOLD"
    assert -4.5 < sim.vehicle.s.pos[2] < -1.5
    assert abs(sim.actuator.pos_ned[2] - sim.vehicle.s.pos[2]) < 0.6   # baro-fused altitude tracks truth
    assert sim.health.imu == (0, 0, 0, 0) and sim.health.baro == (0, 0, 0) and sim.health.mag == 0
    assert sim.health.imu_used_mask == 0xF and sim.health.baro_used_mask == 0x7
    sim.close()


def test_stationary_sensor_statistics_and_independence():
    sim = Simulation(SimConfig(seed=5))
    gyro = {i: [] for i in range(4)}
    for _ in range(1500):
        sim.step()
        for m in sim.sensors.imus:
            if m.last is not None:
                gyro[m.id].append(m.last.gyro[0])
    for m in sim.sensors.imus:
        series = gyro[m.id][200:]
        expected = m.g_sigma * math.sqrt(m.alpha / (2 - m.alpha))   # first-order low-pass variance
        assert statistics.pstdev(series) == pytest.approx(expected, rel=0.3)
    # Independent noise: instance-to-instance correlation near zero.
    a, b = gyro[0][200:], gyro[3][200:]
    ma, mb = statistics.fmean(a), statistics.fmean(b)
    corr = sum((x - ma) * (y - mb) for x, y in zip(a, b)) / math.sqrt(sum((x - ma) ** 2 for x in a) * sum((y - mb) ** 2 for y in b))
    assert abs(corr) < 0.15
    biases = {round(statistics.fmean(gyro[i][200:]), 5) for i in range(4)}
    assert len(biases) == 4   # not clones
    sim.close()


def test_injected_imu_bias_detected_by_firmware_and_logged():
    fault = Fault("imu2", "bias_jump", start_s=1.0, params={"gyro_radps": (0.8, 0.0, 0.0)})
    sim = Simulation(SimConfig(seed=7, faults=[fault]))
    detected = None
    while sim.t < 1.5:
        sim.step()
        if detected is None and sim.t >= 1.0 and sim.health.imu[2] == 4:
            detected = sim.t
    assert sim.faults.log and sim.faults.log[0]["target"] == "imu2"
    assert detected is not None and detected - 1.0 < 0.1
    assert sim.health.imu_used_mask == 0b1011
    assert any("IMU_REJECTED" in e["events"] for e in sim.firmware_events)
    sim.close()


def test_shared_pressure_disturbance_is_common_mode_not_rejected():
    """A common-mode disturbance shifts all baros together: voting cannot and must not reject it."""
    fault = Fault("shared:pressure", "add", start_s=1.0, end_s=2.0, params={"pa": -60.0})
    sim = Simulation(SimConfig(seed=9, faults=[fault]))
    sim.run(0.9)
    alt_before = sim.actuator.pos_ned[2]
    sim.run(0.8)
    assert sim.health.baro == (0, 0, 0)
    assert alt_before - sim.actuator.pos_ned[2] > 2.0     # estimate climbs ~5 m although the aircraft is parked
    sim.close()


def test_deterministic_replay_bit_identical():
    def trace(seed):
        sim = Simulation(SimConfig(seed=seed))
        out = []
        for _ in range(3):
            sim.run(1.0, _hover_controller)
            out.append((sim.vehicle.s.pos, sim.vehicle.s.q, sim.actuator.pos_ned, sim.actuator.motor))
        sim.close()
        return out
    assert trace(11) == trace(11)
    assert trace(11) != trace(12)


def test_ground_truth_cannot_enter_firmware_path(monkeypatch):
    """Audit: everything sent to the firmware is a sensor sample, odometry or a command."""
    allowed = (ImuOut, BaroOut, MagOut)
    seen = []
    original = MultiSensorFirmware.tick

    def audited(self, now_us, imu=(), baro=(), mag=(), odometry=None, command=None):
        for group in (imu, baro, mag):
            assert all(isinstance(s, allowed) for s in group)
        assert odometry is None or isinstance(odometry, Odometry)
        assert command is None or isinstance(command, CommandFrame)
        seen.append(len(imu))
        return original(self, now_us, imu, baro, mag, odometry=odometry, command=command)

    monkeypatch.setattr(MultiSensorFirmware, "tick", audited)
    sim = Simulation(SimConfig(seed=2))
    sim.run(1.0, _hover_controller)
    assert sum(seen) > 3500
    # The sensor configuration refuses to instantiate GPS.
    import yaml
    cfg = yaml.safe_load(sim.config.sensors.read_text())
    assert cfg["gps"]["enabled"] is False
    sim.close()
    import inspect
    from saarthi.simcore import fcw_multi
    assert "Truth" not in inspect.getsource(fcw_multi)
