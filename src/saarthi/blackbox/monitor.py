"""Optional terminal presentation; never runs inside the C core."""
import math
def display(recorder,sample):
    state="FROZEN" if recorder.frozen else "POST_TRIGGER" if recorder.reason else "RECORDING"
    print(f"BLACKBOX FLIGHT RECORDER | {state} | Buffer {recorder.count} / {3501 if recorder.reason else 3000} | "
          f"RAM {recorder.ram_bytes/1024:.2f} KiB\n"
          f"Stored intervals (nominal 100 Hz): {max(0,recorder.count-1)/100:.2f} s\n"
          f"Altitude {sample.altitude:.2f} m | Speed {math.hypot(*sample.velocity):.2f} m/s | "
          f"RPY {', '.join(f'{math.degrees(x):.1f}' for x in sample.attitude)} deg\n"
          f"Acceleration {math.hypot(*sample.accel)/9.80665:.2f} g | Trigger {recorder.reason.name}",flush=True)
    if recorder.reason:
        elapsed=((sample.timestamp_ms-recorder.trigger_ms)&0xffffffff)/1000
        print(f"!!! BLACKBOX TRIGGERED !!! post-trigger {elapsed:.2f} / {recorder.config.post_ms/1000:.2f} s",flush=True)
