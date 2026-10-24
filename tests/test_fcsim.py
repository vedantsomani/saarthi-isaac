import math

import pytest

from saarthi.fcsim.airframe import Airframe
from saarthi.fcsim.plant import G, QuadPlant, q_rotate, q_to_euler
from saarthi.fcsim.wire import (
    ACTUATOR, COMMAND, SENSOR, ActuatorFrame, CommandFrame, SensorFrame, StreamDecoder, crc16, encode,
)


@pytest.fixture(scope="module")
def firmware_library():
    from saarthi.fcsim.firmware import LIBRARY

    try:
        import sys
        sys.path.insert(0, str(LIBRARY.parents[2] / "scripts"))
        from build_firmware import build
        build()
    except (RuntimeError, OSError) as error:  # no C compiler on this host
        if not LIBRARY.is_file():
            pytest.skip(f"firmware cannot be built here: {error}")
    return LIBRARY


# ---------------------------------------------------------------- wire

def test_crc_matches_ccitt_false_check_value():
    assert crc16(b"123456789") == 0x29B1


def test_frames_round_trip_and_resynchronise_after_garbage_and_corruption():
    sensor = SensorFrame(123456789, gyro=(0.1, -0.2, 0.3), lat_e7=-284500000, fix=3, flags=0xF)
    command = CommandFrame(5, arm=1, mode=3, sticks=(0.1, 0.2, 0.3, 0.4), sp_pos_ned=(1, 2, -3), sp_yaw=0.5, sp_vel_ned=(1, 0, 0))
    good = encode(SENSOR, 1, sensor.pack())
    corrupt = bytearray(encode(COMMAND, 2, command.pack())); corrupt[15] ^= 0xFF
    decoder = StreamDecoder()
    frames = decoder.feed(b"\x00\xA5\x13" + good[:7]) + decoder.feed(good[7:] + bytes(corrupt) + encode(COMMAND, 3, command.pack()))
    assert [(kind, seq) for kind, seq, _ in frames] == [(SENSOR, 1), (COMMAND, 3)]
    assert decoder.crc_errors == 1
    decoded = SensorFrame.unpack(frames[0][2])
    assert decoded.lat_e7 == sensor.lat_e7 and decoded.gyro == pytest.approx(sensor.gyro)
    assert CommandFrame.unpack(frames[1][2]).sp_vel_ned == pytest.approx((1, 0, 0))


# ------------------------------------------------------------- airframe

def test_reference_airframe_is_physical():
    frame = Airframe.load()
    assert frame.thrust_to_weight == pytest.approx(2.81, abs=0.01)
    assert 0.5 < frame.hover_output < 0.6
    assert frame.omega_from_output(0.0, armed=False) == 0.0
    assert frame.omega_from_output(1.0, armed=True) == frame.omega_max


# ---------------------------------------------------------------- plant

def _hover_outputs(frame):
    return [frame.hover_output] * 4


def test_plant_rests_on_ground_and_sensors_read_gravity_baro_and_gps():
    plant = QuadPlant(Airframe.load(), seed=1)
    for _ in range(100):  # step 100: barometer, magnetometer (every 20) and GPS (every 100) all sample
        plant.step([0, 0, 0, 0], armed=False)
    frame = plant.sensor_frame()
    assert plant.state.pos == (0.0, 0.0, 0.0)
    assert frame.accel[2] == pytest.approx(-G, abs=0.4)
    assert 98000 < frame.baro_pa < 99500  # ~200 m above sea level
    assert frame.lat_e7 == pytest.approx(284500000, abs=100) and frame.fix == 3  # 1e-7 deg ~ 1.1 cm


def test_plant_free_fall_and_hover_thrust_balance():
    frame = Airframe.load()
    plant = QuadPlant(frame, seed=0)
    plant.state.pos, plant.state.on_ground = (0.0, 0.0, -50.0), False
    for _ in range(1000):
        plant.step([0, 0, 0, 0], armed=False)
    assert plant.state.vel[2] == pytest.approx(G, rel=0.01)
    hovering = QuadPlant(frame, seed=0)
    hovering.state.pos, hovering.state.on_ground = (0.0, 0.0, -10.0), False
    hovering.state.rotor_speed = tuple(frame.omega_from_output(frame.hover_output, True) for _ in range(4))
    for _ in range(500):
        hovering.step(_hover_outputs(frame), armed=True)
    assert abs(hovering.state.vel[2]) < 0.05
    assert max(abs(a) for a in q_to_euler(hovering.state.q)[:2]) < 1e-3  # equal thrusts: Iris arm moments cancel


def test_counter_clockwise_rotors_yaw_the_body_clockwise_frd_positive():
    frame = Airframe.load()
    plant = QuadPlant(frame, seed=0)
    plant.state.pos, plant.state.on_ground = (0.0, 0.0, -10.0), False
    out = [frame.hover_output + 0.05, frame.hover_output + 0.05, frame.hover_output - 0.05, frame.hover_output - 0.05]
    plant.state.rotor_speed = tuple(frame.omega_from_output(u, True) for u in out)
    for _ in range(100):
        plant.step(out, armed=True)
    assert plant.state.omega[2] > 0.0  # rotors 0,1 are CCW (direction +1)


# ------------------------------------------------------------- firmware

def test_c_firmware_speaks_the_python_protocol(firmware_library):
    from saarthi.fcsim.firmware import InProcessFirmware

    fw = InProcessFirmware(firmware_library, params=Airframe.load().firmware_parameters())
    assert fw.get_param("MASS") == pytest.approx(1.5)
    assert "EST_GPS_P" in fw.parameter_names()
    with pytest.raises(KeyError):
        fw.set_param("NOPE", 1.0)
    actuator = fw.step(SensorFrame(1000, flags=0x7, mag=(0.33, 0, 0.32)), CommandFrame(1000, arm=1, mode=0))
    assert isinstance(actuator, ActuatorFrame) and actuator.time_us == 1000
    assert not actuator.armed and actuator.has("ARM_DENIED")  # estimator not settled yet
    assert actuator.q[0] == pytest.approx(1.0, abs=1e-3)


@pytest.mark.parametrize("name", ["hover", "step", "wind", "link_loss", "gps_loss", "stabilize", "kill", "mission"])
def test_sitl_acceptance_scenarios(firmware_library, name):
    from saarthi.fcsim.scenarios import SCENARIOS

    result = SCENARIOS[name](seed=2)
    result.sim.close()
    assert result.passed, (result.checks, result.metrics)


def test_mission_at_pegasus_default_250hz(firmware_library):
    from saarthi.fcsim.scenarios import mission

    result = mission(seed=3, dt=0.004)
    assert result.passed, (result.checks, result.metrics)
    assert result.metrics["word"] == [
        "start", "system_ready", "target_altitude_reached", "stable", "obstacle_detected",
        "path_clear", "mission_complete", "home_reached", "ground_contact",
    ]


def test_udp_sitl_process_flies_identically_to_in_process(firmware_library):
    from saarthi.fcsim.firmware import SITL_EXE, UdpFirmware
    from saarthi.fcsim.scenarios import step_response
    from saarthi.fcsim.sitl import Sitl

    if not SITL_EXE.is_file():
        pytest.skip("fc_sitl not built")
    original = Sitl.create
    frame = Airframe.load()
    reference = step_response(seed=4)
    try:
        Sitl.create = lambda airframe=None, *, seed=0, dt=0.001, firmware=None, params=None: original(
            frame, seed=seed, dt=dt, firmware=UdpFirmware(14671, params=frame.firmware_parameters()))
        via_udp = step_response(seed=4)
    finally:
        Sitl.create = original
        reference.sim.close()
    via_udp.sim.close()
    assert via_udp.passed
    assert via_udp.sim.plant.state.pos == pytest.approx(reference.sim.plant.state.pos, abs=1e-9)


# --------------------------------------------------------------- pegasus

class _PegasusState:
    def __init__(self, position_enu, velocity_enu):
        self.position, self.linear_velocity = position_enu, velocity_enu


def test_pegasus_backend_flies_the_mission_through_pegasus_shaped_callbacks(firmware_library):
    """Emulate Pegasus: ENU state, FRD sensor dicts, GPS degrees, baro hPa, one-step actuator delay."""
    from saarthi.fcsim.companion import CompanionMission
    from saarthi.fcsim.pegasus_backend import SaarthiFirmwareBackend, SaarthiFirmwareBackendConfig

    frame = Airframe.load()
    plant = QuadPlant(frame, seed=5, dt=0.004)
    companion = CompanionMission()
    backend = SaarthiFirmwareBackend(SaarthiFirmwareBackendConfig({"companion": companion}))
    span = frame.omega_max - frame.omega_idle
    for _ in range(int(80.0 / plant.dt)):
        s = plant.state
        backend.update_state(_PegasusState((s.pos[1], s.pos[0], -s.pos[2]), (s.vel[1], s.vel[0], -s.vel[2])))
        f = plant.sensor_frame()
        backend.update_sensor("IMU", {"angular_velocity": list(f.gyro), "linear_acceleration": list(f.accel),
                                      "orientation": [1, 0, 0, 0]})
        if f.flags & 0x2:
            backend.update_sensor("Magnetometer", {"magnetic_field": list(f.mag)})
        if f.flags & 0x4:
            backend.update_sensor("Barometer", {"absolute_pressure": f.baro_pa / 100.0, "temperature": f.baro_temp_c,
                                                "pressure_altitude": 0.0})
        if f.flags & 0x8:
            backend.update_sensor("GPS", {"latitude": f.lat_e7 * 1e-7, "longitude": f.lon_e7 * 1e-7, "altitude": f.alt_m,
                                          "velocity_north": f.vel_ned[0], "velocity_east": f.vel_ned[1],
                                          "velocity_down": f.vel_ned[2], "eph": 1.0, "epv": 1.0, "fix_type": 3,
                                          "sattelites_visible": 10})
        omegas = backend.input_reference()
        armed = any(w > 0 for w in omegas)
        plant.step([(w - frame.omega_idle) / span if armed else 0.0 for w in omegas], armed)
        backend.update(plant.dt)
        if companion.fsm.terminal and backend.time - companion.entered > 1.0:
            break
    backend.stop()
    summary = companion.summary(backend.view)
    assert summary["accepted"], summary
    assert summary["collisions"] == 0 and summary["waypoints_reached"] == ["WP2", "WP3", "WP4"]
    assert backend.exchanges > 1000
