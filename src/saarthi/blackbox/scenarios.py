"""Deterministic lightweight software drone for recorder acceptance, NOT Isaac.

Point-mass ENU dynamics with bounded position control and ground response. This
fixture intentionally has no claim to rotor/contact fidelity. Kit has its own runner.
"""
from dataclasses import dataclass
from pathlib import Path
import math
from saarthi.control.controller import ControlCommand
from .bridge import Recorder,Trigger,Config
from .fault_injection import FaultInjector,FAULTS
from .telemetry_adapter import TelemetryAdapter
from .monitor import display

SCENARIOS=("normal","hard_impact","loss_of_control","rapid_altitude_loss","manual")
EXPECTED={"normal":Trigger.NONE,"hard_impact":Trigger.HIGH_ACCEL,"loss_of_control":Trigger.ATTITUDE_LIMIT,
    "rapid_altitude_loss":Trigger.ALTITUDE_DROP,"manual":Trigger.MANUAL}
SCENARIO_FAULT={"normal":"none","hard_impact":"collision","loss_of_control":"control_loss",
    "rapid_altitude_loss":"free_fall","manual":"none"}
def configuration(scenario):
    config=Config.load()
    if scenario=="hard_impact": config.descent_limit=1000000
    if scenario=="loss_of_control": config.angular_rate_limit=1000000
    return config
@dataclass
class SoftwareState:
    position: tuple=(0.,0.,0.08)
    velocity: tuple=(0.,0.,0.)
    quaternion: tuple=(1.,0.,0.,0.)
    angular_velocity_body: tuple=(0.,0.,0.)
    attitude: tuple=(0.,0.,0.)

class SoftwareDrone:
    mass=0.027
    def __init__(self): self.state=SoftwareState()
    def step(self,t,dt,fault,scenario):
        state=self.state;active=fault.active(t)
        target=(1. if 10<=t<28 else 0.,0.,2. if .5<=t<38 else .08)
        acceleration=[max(-3.,min(3.,3*(target[i]-state.position[i])-2.8*state.velocity[i])) for i in range(3)]
        nominal=ControlCommand(self.mass*(9.80665+acceleration[2]),(0.,0.,0.),
            (self.mass*(9.80665+acceleration[2])/4,)*4,math.dist(target,state.position))
        command,force=fault.command(t,nominal,self.mass)
        acceleration[2]=command.thrust/self.mass-9.80665+force[2]/self.mass
        acceleration[0]+=force[0]/self.mass;acceleration[1]+=force[1]/self.mass
        gyro=(2.,0.,0.) if active and fault.name in ("control_loss","motor_failure") else (0.,0.,0.)
        attitude=(state.attitude[0]+gyro[0]*dt,0.,0.)
        if active and fault.name in ("control_loss","motor_failure"):
            acceleration[2]=command.thrust*math.cos(attitude[0])/self.mass-9.80665
        velocity=tuple(state.velocity[i]+acceleration[i]*dt for i in range(3))
        position=tuple(state.position[i]+velocity[i]*dt for i in range(3))
        collided=position[2]<.08 and velocity[2]<-1.
        if position[2]<.08:
            position=position[:2]+(.08,);velocity=velocity[:2]+(0.,)
        self.state=SoftwareState(position,velocity,(math.cos(attitude[0]/2),math.sin(attitude[0]/2),0.,0.),gyro,attitude)
        return command,collided

def run_scenario(scenario="hard_impact",fault_name=None,output="logs/blackbox",monitor=False,library=None):
    if scenario not in SCENARIOS: raise ValueError("Unknown scenario")
    recorder=Recorder(library,configuration(scenario));adapter=TelemetryAdapter();drone=SoftwareDrone()
    fault=FaultInjector(fault_name or SCENARIO_FAULT[scenario]);last=None
    recorder.event(0,9);recorder.event(500,1);recorder.event(800,3)
    for i in range(4501):
        t=i*.01
        if i==3200:
            recorder.event(i*10,10,FAULTS.index(fault.name))
        if i==3800: recorder.event(i*10,4)
        command,collision=drone.step(t,.01,fault,scenario)
        if collision and fault.active(t): recorder.event(i*10,7)
        s=adapter.collect(t,drone.state,command,collision=collision and fault.active(t),synthetic=True)
        measurement=fault.measurement(t,s)
        if measurement is not None:
            recorder.push(measurement);last=measurement
        if i==3200 and scenario=="manual": recorder.trigger()
        if i==4500 and scenario=="normal": recorder.event(i*10,2)
        # Tick after push allows endpoint sample to be included at exactly +5 s.
        recorder.tick(i*10)
        if monitor and i%100==0: display(recorder,s)
        if recorder.frozen: break
    output=Path(output);path=recorder.save(output/f"blackbox_{scenario}_{last.timestamp_ms if last else 0:010d}.bin")
    if fault_name is None and recorder.reason!=EXPECTED[scenario]:
        raise AssertionError(f"{scenario}: expected {EXPECTED[scenario].name}, got {recorder.reason.name}")
    if recorder.reason and not recorder.frozen: raise AssertionError("Post-trigger recording did not freeze")
    print(f"SOURCE: synthetic software dynamics (not Isaac) | {scenario} | {recorder.reason.name}\n"
        f"Blackbox RAM usage: {recorder.ram_bytes/1024:.3f} KiB ({recorder.ram_bytes} bytes)\nSaved {path}")
    return path
