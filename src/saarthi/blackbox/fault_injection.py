"""Blackbox-specific faults; existing GNSS injector retains its own contract.

Physical command faults run before physics; sensor faults change only the recorder
measurement. Battery faults are explicitly modeled voltages, never Isaac truth.
"""
from dataclasses import replace
import random
from saarthi.control.controller import ControlCommand

FAULTS=("none","motor_failure","imu_spike","sensor_noise","telemetry_dropout",
        "control_loss","sudden_force","collision","battery_voltage_drop","free_fall")
class FaultInjector:
    def __init__(self,name="none",start_s=32.0,seed=7):
        if name not in FAULTS: raise ValueError(f"Unknown fault {name}")
        self.name=name;self.start_s=start_s;self.rng=random.Random(seed)
    def active(self,t): return t>=self.start_s
    def command(self,t,command,mass):
        if not self.active(t): return command,(0.,0.,0.)
        name=self.name
        if name=="motor_failure":
            motors=list(command.motors);motors[0]=0
            # Aggregate-wrench approximation, no rotor dynamics in baseline.
            return replace(command,thrust=command.thrust*0.75,moment=(0.004,0.,0.),motors=tuple(motors)),(0.,0.,0.)
        if name in ("free_fall","collision"):
            return ControlCommand(0.,(0.,0.,0.),(0.,)*4,command.position_error),(0.,0.,0.)
        if name=="control_loss":
            return replace(command,moment=(0.004,0.,0.)),(0.,0.,0.)
        if name=="sudden_force" and t<self.start_s+0.05:
            return command,(0.,0.,-mass*150.)
        return command,(0.,0.,0.)
    def measurement(self,t,sample):
        if not self.active(t): return sample
        if self.name=="telemetry_dropout" and t<self.start_s+1.:
            return None
        if self.name=="imu_spike" and t<self.start_s+0.02:
            sample.accel[2]=200.;sample.flags|=1;sample.flags &= ~16
        if self.name=="sensor_noise":
            for i in range(3): sample.accel[i]+=self.rng.gauss(0,0.5)
        if self.name=="battery_voltage_drop":
            sample.battery_voltage=2.5;sample.flags|=2|32
        return sample
