"""Pure C/Python acceptance; deliberately never imports or starts Kit."""
import ctypes
from pathlib import Path
import struct
import pytest
from saarthi.blackbox import Recorder,Sample,Trigger,Config
from saarthi.blackbox.decoder import decode,crc16,export_csv,HEADER
from saarthi.blackbox.scenarios import run_scenario,SCENARIOS,EXPECTED
from saarthi.blackbox.telemetry_adapter import TelemetryAdapter
from saarthi.blackbox.fault_injection import FaultInjector,FAULTS
from saarthi.blackbox.scenarios import SoftwareState
from saarthi.control.controller import ControlCommand

def sample(t):
    s=Sample();s.timestamp_ms=t;s.position[2]=s.altitude=2;s.flags=1|4
    return s
def test_bridge_abi_and_instances(tmp_path):
    a=Recorder();b=Recorder();assert a.ram_bytes==323692
    for i in range(9000): assert a.push(sample(i*10))
    assert a.count==3000 and b.count==0
    a.trigger();assert a.reason==Trigger.MANUAL
    a.trigger(Trigger.SIM_CRASH);assert a.reason==Trigger.MANUAL
    for i in range(9000,9500): a.push(sample(i*10))
    assert a.frozen and a.count==3500
    path=a.save(tmp_path/"flight.bin");recording=decode(path)
    assert recording.samples[0]["timestamp_ms"]==60000
    assert recording.samples[-1]["timestamp_ms"]==94990
    assert recording.header["trigger_index"]==2999
    assert recording.header["trigger_time_s"]==29.99
    assert not recording.corrupt_samples
    a.reset();assert a.count==0 and a.reason==Trigger.NONE and not a.frozen

@pytest.mark.parametrize("scenario",SCENARIOS)
def test_scenario_files(scenario,tmp_path):
    path=run_scenario(scenario,output=tmp_path)
    recording=decode(path);stats=recording.statistics()
    assert stats["trigger"]==EXPECTED[scenario].name
    assert stats["crc_errors"]==0
    assert all(row["flags"]&32 for row in recording.samples)
    if scenario=="hard_impact": assert any(event["event"]=="COLLISION" for event in recording.events)
    if scenario=="normal": assert any(event["event"]=="DISARM" for event in recording.events)
    if scenario!="normal":
        assert recording.header["state_flags"]==1
        assert recording.samples[-1]["time_s"]-stats["trigger_time_s"]==pytest.approx(5)
        assert stats["trigger_time_s"]>=29.99
        assert recording.header["sample_count"] in (3500,3501)
    csv=export_csv(recording,path.with_suffix(".csv"))
    assert csv.exists() and csv.with_name(csv.stem+"_events.csv").exists()

def test_integrity_and_truncation(tmp_path):
    r=Recorder();r.push(sample(0));r.event(0,1);path=r.save(tmp_path/"good.bin");raw=bytearray(path.read_bytes())
    raw[60]^=1;corrupt=tmp_path/"corrupt.bin";corrupt.write_bytes(raw)
    assert decode(corrupt).corrupt_samples==[0]
    raw=bytearray(path.read_bytes());raw[-3]^=1;corrupt.write_bytes(raw)
    assert decode(corrupt).corrupt_events==[0]
    raw=bytearray(path.read_bytes());raw[8]^=1;corrupt.write_bytes(raw)
    with pytest.raises(ValueError,match="Header CRC"):decode(corrupt)
    corrupt.write_bytes(path.read_bytes()[:-1])
    with pytest.raises(ValueError,match="Truncated"):decode(corrupt)
    corrupt.write_bytes(path.read_bytes()+b"unexpected")
    with pytest.raises(ValueError):decode(corrupt)
    assert crc16(b"123456789")==0x29b1
    r.reset();empty=r.save(tmp_path/"empty.bin");assert decode(empty).statistics()["samples"]==0

def test_decoder_rejects_invalid_header_bounds(tmp_path):
    r=Recorder();path=r.save(tmp_path/"flight.bin");raw=bytearray(path.read_bytes())
    struct.pack_into("<I",raw,8,0xffffffff);struct.pack_into("<H",raw,46,crc16(raw[:46]));path.write_bytes(raw)
    with pytest.raises(ValueError,match="bounds"):decode(path)

def test_rollover(tmp_path):
    r=Recorder();base=0xffffffff-30009
    for i in range(3100):r.push(sample((base+i*10)&0xffffffff))
    r.trigger()
    for i in range(3100,3600):r.push(sample((base+i*10)&0xffffffff))
    recording=decode(r.save(tmp_path/"roll.bin"));assert r.frozen
    assert recording.statistics()["duration_s"]==pytest.approx(34.99)
    assert recording.header["trigger_time_s"]==pytest.approx(29.99)

def test_adapter_provenance():
    adapter=TelemetryAdapter();state=SoftwareState();command=ControlCommand(.27,(0.,)*3,(.0675,)*4,0.)
    s=adapter.collect(0,state,command);assert not s.flags&1 and not s.flags&2
    state.velocity=(0.,0.,1.)
    s=adapter.collect(.01,state,command);assert s.accel[2]==100 and s.flags&16
    assert s.gyro[0]==0 and s.motor[0]==pytest.approx(.0675)
    with pytest.raises(ValueError):adapter.collect(.01,state,command)

@pytest.mark.parametrize("name",FAULTS)
def test_fault_injection(name):
    fault=FaultInjector(name,start_s=1);command=ControlCommand(.3,(0.,)*3,(.075,)*4,0.)
    assert fault.command(0,command,.027)==(command,(0.,)*3)
    result,force=fault.command(1,command,.027)
    s=sample(1000);out=fault.measurement(1,s)
    if name=="telemetry_dropout":assert out is None
    elif name=="imu_spike":assert out.accel[2]==200
    elif name=="battery_voltage_drop":assert out.battery_voltage==2.5 and out.flags&2
    elif name=="sudden_force":assert force[2]<0
    elif name in ("collision","free_fall"):assert result.thrust==0
    elif name=="motor_failure":assert result.motors[0]==0
    elif name=="control_loss":assert result.moment[0]!=0
    elif name=="sensor_noise":assert out.accel[0]!=0

def test_dropout_watchdog(tmp_path):
    recording=decode(run_scenario("normal","telemetry_dropout",tmp_path))
    assert recording.header["trigger_reason"]==Trigger.WATCHDOG
    assert recording.statistics()["crc_errors"]==0

def test_plots(tmp_path):
    from saarthi.blackbox.analysis import analyze
    path=run_scenario("manual",output=tmp_path)
    paths=analyze(path);assert len(paths)==8
    assert all(p.stat().st_size>1000 for p in paths)

def test_configuration_validation():
    config=Config.load();config.post_ms=5001
    with pytest.raises(ValueError):Recorder(config=config)

def test_native_isaac_acceleration_mapping():
    from types import SimpleNamespace
    from saarthi.blackbox.telemetry_adapter import isaac_acceleration
    class Tensor:
        def __getitem__(self,key):
            assert key==(0,3)
            return self
        def detach(self):return self
        def cpu(self):return self
        def tolist(self):return [1.,2.,3.]
    tensor=Tensor()
    for native in (tensor,SimpleNamespace(torch=tensor)):
        vehicle=SimpleNamespace(robot=SimpleNamespace(data=SimpleNamespace(body_com_lin_acc_w=native)),body_ids=[3])
        acceleration=isaac_acceleration(vehicle);assert acceleration==(1.,2.,3.)
        adapter=TelemetryAdapter();command=ControlCommand(.27,(0.,)*3,(.0675,)*4,0.)
        s=adapter.collect(0,SoftwareState(),command,acceleration_enu=acceleration)
        assert tuple(s.accel)==acceleration and s.flags&1 and not s.flags&16
    vehicle.robot.data=SimpleNamespace()
    assert isaac_acceleration(vehicle) is None

@pytest.mark.parametrize("name",FAULTS)
def test_fault_capture_files(name,tmp_path):
    recording=decode(run_scenario("normal",name,tmp_path))
    assert not recording.corrupt_samples and not recording.corrupt_events
    assert recording.header["sample_count"]>0
    expected={"motor_failure":Trigger.ATTITUDE_LIMIT,"imu_spike":Trigger.HIGH_ACCEL,
        "telemetry_dropout":Trigger.WATCHDOG,"control_loss":Trigger.ATTITUDE_LIMIT,
        "sudden_force":Trigger.HIGH_ACCEL,"collision":Trigger.ALTITUDE_DROP,"free_fall":Trigger.ALTITUDE_DROP}
    assert recording.header["trigger_reason"]==expected.get(name,Trigger.NONE)
    if name=="battery_voltage_drop":assert any(row["battery_voltage"]==2.5 for row in recording.samples)

def test_c_crc_agrees():
    r=Recorder();data=(ctypes.c_uint8*9)(*b"123456789")
    assert r.lib.bb_crc(data,9)==crc16(bytes(data))


def test_optional_unavailable_nan_roundtrip(tmp_path):
    r = Recorder()
    s = sample(0)
    s.flags = 0
    for i in range(3):
        s.accel[i] = float("nan")
    for i in range(4):
        s.motor[i] = float("nan")
    s.battery_voltage = float("nan")
    assert r.push(s) and r.reason == Trigger.NONE
    recording = decode(r.save(tmp_path / "unavailable.bin"))
    assert len(recording.samples) == 1
    assert recording.statistics()["peak_acceleration_g"] == 0


@pytest.mark.parametrize("field,bit", [("accel", 1), ("motor", 4), ("battery_voltage", 2)])
def test_decoder_rejects_crc_valid_nonfinite_optional_measurements(field, bit, tmp_path):
    r = Recorder()
    s = sample(0)
    s.flags = bit
    assert r.push(s)
    path = r.save(tmp_path / "malformed.bin")
    raw = bytearray(path.read_bytes())
    offset = {"accel": 52, "motor": 68, "battery_voltage": 84}[field]
    struct.pack_into("<f", raw, 48 + offset, float("nan"))
    struct.pack_into("<H", raw, 48 + 90, crc16(raw[48:48 + 90]))
    path.write_bytes(raw)
    with pytest.raises(ValueError, match="Invalid numeric telemetry"):
        decode(path)


@pytest.mark.parametrize("field,bit", [("accel", 1), ("motor", 4), ("battery_voltage", 2)])
def test_internal_error_preserves_invalid_measurements(field, bit, tmp_path):
    r = Recorder()
    s = sample(0)
    s.flags = bit
    if field == "battery_voltage":
        s.battery_voltage = float("nan")
    else:
        getattr(s, field)[0] = float("nan")
    assert r.push(s) and r.reason == Trigger.INTERNAL_ERROR
    recording = decode(r.save(tmp_path / "diagnostic.bin"))
    assert len(recording.samples) == 1
    assert recording.header["trigger_reason"] == Trigger.INTERNAL_ERROR


@pytest.mark.parametrize("field,reason", [("accel", Trigger.HIGH_ACCEL), ("gyro", Trigger.HIGH_ANGULAR_RATE)])
def test_extreme_finite_threshold_crossing(field, reason):
    config = Config.load()
    config.acceleration_limit = config.angular_rate_limit = 1e20
    r = Recorder(config=config)
    s = sample(0)
    getattr(s, field)[0] = 2e20
    assert r.push(s)
    assert r.reason == reason
