"""ctypes ABI: Python owns aligned memory; C owns all recorder behavior."""
from __future__ import annotations
import ctypes as C
from enum import IntEnum
import json
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[3]
class Trigger(IntEnum):
    NONE=0; MANUAL=1; HIGH_ACCEL=2; HIGH_ANGULAR_RATE=3; ATTITUDE_LIMIT=4
    ALTITUDE_DROP=5; SIM_CRASH=6; WATCHDOG=7; INTERNAL_ERROR=8

class Sample(C.Structure):
    _fields_ = [("timestamp_ms", C.c_uint32)] + [(name, C.c_float*3) for name in
        ("position", "velocity", "attitude", "gyro", "accel")] + [
        ("altitude", C.c_float), ("motor", C.c_float*4),
        ("battery_voltage", C.c_float), ("flags", C.c_uint16), ("crc", C.c_uint16)]

class Config(C.Structure):
    _fields_ = [("post_ms", C.c_uint32), ("watchdog_ms", C.c_uint32)] + [
        (name,C.c_float) for name in ("acceleration_limit", "angular_rate_limit", "attitude_limit", "descent_limit")]
    @classmethod
    def load(cls, path=None):
        data=json.loads(Path(path or ROOT/"configs/blackbox.json").read_text())
        return cls(**data)

SINK = C.CFUNCTYPE(C.c_int, C.c_void_p, C.POINTER(C.c_uint8), C.c_size_t)
class Recorder:
    def __init__(self, library=None, config=None):
        name="blackbox.dll" if sys.platform=="win32" else "libblackbox.dylib" if sys.platform=="darwin" else "libblackbox.so"
        self.library_path=Path(library or ROOT/"blackbox/build"/name)
        self.lib=C.CDLL(str(self.library_path))
        signatures={"bb_size":([],C.c_size_t),"bb_sample_size":([],C.c_size_t),"bb_event_size":([],C.c_size_t),
            "bb_init":([C.c_void_p,C.POINTER(Config)],C.c_int),"bb_push":([C.c_void_p,C.POINTER(Sample)],C.c_int),
            "bb_trigger":([C.c_void_p,C.c_int],None),"bb_tick":([C.c_void_p,C.c_uint32],None),
            "bb_reset":([C.c_void_p],None),"bb_count":([C.c_void_p],C.c_uint32),
            "bb_reason":([C.c_void_p],C.c_int),"bb_frozen":([C.c_void_p],C.c_int),
            "bb_trigger_ms":([C.c_void_p],C.c_uint32),
            "bb_event":([C.c_void_p,C.c_uint32,C.c_uint16,C.c_int32],C.c_int),
            "bb_export":([C.c_void_p,SINK,C.c_void_p],C.c_int),
            "bb_crc":([C.POINTER(C.c_uint8),C.c_size_t],C.c_uint16)}
        for name,(arguments,result) in signatures.items():
            fn=getattr(self.lib,name);fn.argtypes=arguments;fn.restype=result
        if self.lib.bb_sample_size()!=C.sizeof(Sample):
            raise RuntimeError("C/Python sample ABI mismatch")
        self.ram_bytes=self.lib.bb_size()
        # uint64_t array supplies alignment >= C Blackbox alignment.
        self.storage=(C.c_uint64*((self.ram_bytes+7)//8))()
        self.config=config or Config.load()
        if not self.lib.bb_init(self.storage,C.byref(self.config)):
            raise ValueError("Invalid blackbox configuration")
    @property
    def count(self): return self.lib.bb_count(self.storage)
    @property
    def reason(self): return Trigger(self.lib.bb_reason(self.storage))
    @property
    def frozen(self): return bool(self.lib.bb_frozen(self.storage))
    @property
    def trigger_ms(self): return self.lib.bb_trigger_ms(self.storage)
    def push(self,sample): return bool(self.lib.bb_push(self.storage,C.byref(sample)))
    def trigger(self,reason=Trigger.MANUAL): self.lib.bb_trigger(self.storage,int(reason))
    def tick(self,timestamp_ms): self.lib.bb_tick(self.storage,timestamp_ms & 0xffffffff)
    def event(self,timestamp_ms,event_id,value=0):
        return bool(self.lib.bb_event(self.storage,timestamp_ms & 0xffffffff,event_id,value))
    def reset(self): self.lib.bb_reset(self.storage)
    def save(self,path):
        path=Path(path);path.parent.mkdir(parents=True,exist_ok=True)
        temporary=path.with_suffix(path.suffix+".tmp")
        errors=[]
        try:
            with temporary.open("wb") as stream:
                @SINK
                def write(_context,data,size):
                    try:
                        stream.write(C.string_at(data,size));return 0
                    except Exception as exc:
                        errors.append(exc);return -1
                result=self.lib.bb_export(self.storage,write,None)
            if result or errors:
                raise OSError(f"C blackbox export failed: {errors or result}")
            temporary.replace(path)
        finally:
            temporary.unlink(missing_ok=True)
        return path
