"""Versioned little endian BBX1 decoder, independent of ctypes or Isaac."""
from __future__ import annotations
import csv
from dataclasses import dataclass
import math
from pathlib import Path
import struct
from .bridge import Trigger

HEADER=struct.Struct("<4sHH9IHH")
SAMPLE=struct.Struct("<I21fHH")
EVENT=struct.Struct("<IHiH")
FLOAT_FIELDS=[f"{group}_{axis}" for group in ("pos","vel","attitude","gyro","accel") for axis in "xyz"]+[
    "altitude", "motor_1", "motor_2", "motor_3", "motor_4", "battery_voltage"]
EVENT_NAMES={1:"ARM",2:"DISARM",3:"TAKEOFF",4:"LAND",5:"CONTROL_MODE_CHANGE",
    6:"GPS_LOSS",7:"COLLISION",8:"CRASH_TRIGGER",9:"RESET",10:"FAULT"}
def crc16(data):
    crc=0xffff
    for value in data:
        crc^=value<<8
        for _ in range(8): crc=((crc<<1)^0x1021 if crc&0x8000 else crc<<1)&0xffff
    return crc

@dataclass
class Recording:
    header: dict
    samples: list[dict]
    events: list[dict]
    corrupt_samples: list[int]
    corrupt_events: list[int]
    def statistics(self):
        samples=self.samples
        def peak(group,valid_bit=None):
            return max((math.hypot(*(row[f"{group}_{a}"] for a in "xyz")) for row in samples
                if valid_bit is None or row["flags"]&valid_bit),default=0.)
        return {"duration_s": samples[-1]["time_s"] if samples else 0.,"samples":self.header["sample_count"],
            "valid_samples":len(samples),"sample_rate_hz":self.header["sample_rate_hz"],
            "trigger":Trigger(self.header["trigger_reason"]).name,"trigger_time_s":self.header["trigger_time_s"],
            "peak_acceleration_g":peak("accel",1)/9.80665,"peak_angular_rate_deg_s":math.degrees(peak("gyro")),
            "minimum_altitude_m":min((row["altitude"] for row in samples),default=math.nan),
            "crc_errors":len(self.corrupt_samples)+len(self.corrupt_events),
            "event_dropped":self.header["event_dropped"],"frozen":bool(self.header["state_flags"]&1)}

def decode(path):
    data=Path(path).read_bytes()
    if len(data)<HEADER.size: raise ValueError("Truncated blackbox header")
    values=HEADER.unpack_from(data)
    magic,version,size,count,rate,index,reason,timestamp,event_count,post_ms,dropped,state,header_size,crc=values
    if magic!=b"BBX1" or version!=1 or size!=92 or header_size!=48:
        raise ValueError("Unsupported blackbox header/format")
    if crc16(data[:46])!=crc: raise ValueError("Header CRC mismatch")
    if count>3501 or event_count>128 or rate!=100 or post_ms>5000 or reason>8 or state>1:
        raise ValueError("Invalid blackbox header bounds")
    if index!=0xffffffff and (index>=count or not reason): raise ValueError("Invalid trigger index")
    if len(data)!=48+count*92+event_count*12: raise ValueError("Truncated file or unexpected trailing bytes")
    header=dict(zip(("sample_count","sample_rate_hz","trigger_index","trigger_reason","trigger_ms",
        "event_count","post_ms","event_dropped","state_flags"),values[3:12]))
    samples=[];corrupt=[];events=[];bad_events=[];origin=None;last=None;elapsed=0
    for i in range(count):
        raw=data[48+i*92:48+(i+1)*92]
        row_values=SAMPLE.unpack(raw)
        if crc16(raw[:90])!=row_values[-1]: corrupt.append(i);continue
        t=row_values[0]
        if origin is None: origin=t
        if last is not None:
            delta=(t-last)&0xffffffff
            if delta==0 or delta>=0x80000000: raise ValueError("Non-monotonic sample timestamps")
            elapsed+=delta
        last=t
        row={"record_index":i,"timestamp_ms":t,"time_s":elapsed/1000,**dict(zip(FLOAT_FIELDS,row_values[1:22])),
            "flags":row_values[-2],"crc":row_values[-1]}
        # Match the C detector: optional fields are measurements only when their
        # validity bit is set. An INTERNAL_ERROR recording preserves bad values
        # for diagnosis instead of discarding the very fault that triggered it.
        required = FLOAT_FIELDS[:12] + ["altitude"]
        for bit, fields in ((1, FLOAT_FIELDS[12:15]), (2, ["battery_voltage"]),
                            (4, FLOAT_FIELDS[16:20])):
            if row["flags"] & bit:
                required += fields
        if not all(math.isfinite(row[field]) for field in required):
            if reason!=Trigger.INTERNAL_ERROR: raise ValueError(f"Invalid numeric telemetry at record {i}")
        samples.append(row)
    if reason and index!=0xffffffff and index not in corrupt:
        trigger_sample=next(row for row in samples if row["record_index"]==index)
        if trigger_sample["timestamp_ms"]!=timestamp: raise ValueError("Trigger timestamp/index mismatch")
    header["trigger_time_s"]=None if not reason or origin is None else ((timestamp-origin)&0xffffffff)/1000
    for i in range(event_count):
        offset=48+count*92+i*12;raw=data[offset:offset+12]
        t,event_id,value,crc=EVENT.unpack(raw)
        if crc16(raw[:10])!=crc: bad_events.append(i);continue
        delta=0 if origin is None else (t-origin)&0xffffffff
        signed=delta if delta<0x80000000 else delta-0x100000000
        events.append({"timestamp_ms":t,"time_s":signed/1000,"event_id":event_id,
            "event":EVENT_NAMES.get(event_id,f"EVENT_{event_id}"),"value":value})
    return Recording(header,samples,events,corrupt,bad_events)

def export_csv(recording,path):
    path=Path(path);path.parent.mkdir(parents=True,exist_ok=True)
    fields=["record_index","timestamp_ms","time_s",*FLOAT_FIELDS,"flags","crc"]
    with path.open("w",newline="",encoding="utf-8") as stream:
        writer=csv.DictWriter(stream,fieldnames=fields);writer.writeheader();writer.writerows(recording.samples)
    events_path=path.with_name(path.stem+"_events.csv")
    with events_path.open("w",newline="",encoding="utf-8") as stream:
        writer=csv.DictWriter(stream,fieldnames=["timestamp_ms","time_s","event_id","event","value"])
        writer.writeheader();writer.writerows(recording.events)
    return path

def report(recording):
    stats=recording.statistics()
    lines=["BLACKBOX REPORT"]+[f"{key:28}: {value:.6g}" if isinstance(value,float) else f"{key:28}: {value}" for key,value in stats.items()]
    if recording.corrupt_samples: lines.append(f"Corrupted sample indices: {recording.corrupt_samples}")
    if recording.corrupt_events: lines.append(f"Corrupted event indices: {recording.corrupt_events}")
    return "\n".join(lines)
