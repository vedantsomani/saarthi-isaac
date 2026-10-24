"""Map existing VehicleState/ControlCommand without importing Isaac or torch."""
import math
from .bridge import Sample

def isaac_acceleration(vehicle):
    """Public Lab world-frame body COM acceleration, ProxyArray or tensor.

    Only an absent/unimplemented property permits the labeled derivative fallback.
    """
    try:
        value=vehicle.robot.data.body_com_lin_acc_w
    except (AttributeError,NotImplementedError):
        return None
    tensor=getattr(value,"torch",value)
    return tuple(float(v) for v in tensor[0,vehicle.body_ids[0]].detach().cpu().tolist())

class TelemetryAdapter:
    def __init__(self): self.previous=None
    def collect(self,timestamp_s,state,command,*,collision=False,battery_voltage=None,synthetic=False,acceleration_enu=None):
        s=Sample();s.timestamp_ms=round(timestamp_s*1000)&0xffffffff
        s.position[:]=state.position;s.velocity[:]=state.velocity
        s.attitude[:]=state.attitude;s.gyro[:]=state.angular_velocity_body
        s.altitude=state.position[2];s.motor[:]=command.motors
        s.battery_voltage=math.nan if battery_voltage is None else battery_voltage
        s.flags=4 | (8 if collision else 0) | (2 if battery_voltage is not None else 0) | (32 if synthetic else 0)
        if acceleration_enu is not None:
            if len(acceleration_enu)!=3: raise ValueError("Acceleration must have three ENU components")
            s.accel[:]=acceleration_enu;s.flags|=1
        if self.previous is not None:
            t,velocity=self.previous;dt=timestamp_s-t
            if dt<=0: raise ValueError("Telemetry time must advance")
            if acceleration_enu is None:
                s.accel[:]=[(new-old)/dt for new,old in zip(state.velocity,velocity)]
                s.flags|=1|16
        self.previous=(timestamp_s,tuple(state.velocity))
        return s
