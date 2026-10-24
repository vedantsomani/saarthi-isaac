# Blackbox implementation and validation, 2026-10-06

## Evidence boundary

The portable C recorder and synthetic simulator workflow are built and exercised.
The definition of done requiring **real Isaac telemetry** is still outstanding:
neither the historical C:/isaacsim installation nor external IsaacLab is present
on this machine. The following separately requested integration commands both
exit 1 at the launcher's explicit missing-runtime check:

```powershell
scripts\run_blackbox_isaac.bat --smoke-seconds 2 --viz none
scripts\run_blackbox_isaac.bat --scenario hard_impact --viz none
```

The native COM acceleration property is checked against official Lab API source
and mock-tested for tensor/ProxyArray representation. Live physics, installed API
compatibility, collision thresholds and full Isaac scenario acceptance remain
unverified. No assets or simulator replacement were downloaded to imply acceptance.
The software fixture is explicitly labeled SYNTHETIC in console and every sample.

## Executed checks

| Check | Result |
|---|---|
| GCC C11 optimized shared library, `-Wall -Wextra -Wpedantic -Werror` | Passed |
| Standalone C assertions | Passed |
| CMake Ninja Debug build and CTest | 1/1 passed |
| Blackbox Python tests, including collision/disarm markers | 35 passed in 7.80 s |
| Entire pure project suite | 445 passed, 1 Isaac test deselected in 32.30 s |
| Python compileall on new modules and scripts | Passed |
| git diff --check | Passed; Git reports ordinary Windows newline conversion notices |
| Default impact demo, terminal monitor, decode, CSV, plots | Passed |
| Manual demo through the batch launcher | Passed |
| Decoder and analyzer standalone CLIs | Passed |
| Visual inspection of impact acceleration plot | Trigger line at 30 s and impact peak visible |
| Live Isaac smoke and impact scenario | Blocked by absent runtime |

The existing pure tests cover preserved FSM/automata, autonomy, mission, controller,
detector, sensors, estimation, navigation, metrics, shield, embedded C monitor,
experiments, HIL, weather and RL. No existing source or tests were removed/rewritten.
This is regression evidence for pure code, not a newly accepted physical Automata
mission. Integration tests are intentionally separate from this result.

C assertions cover empty/full rings, more than two wraps, logical ordering,
automatic/manual/zero-post triggers, repeated trigger preservation, post deadline,
sink error, CRC known vector, wire roundtrip, file decoding, stored-RAM corruption,
reset, event overflow, watchdog, rejected timestamps, rate guard, short-gap expiry,
uint32 rollover, angular/attitude/descent/collision thresholds and invalid config.
Python tests cover independent C instances, ABI, all scenario captures, all fault
command/measurement paths and generated files, decoder bounds/CRC/truncation,
CSV, rollover, provenance, native acceleration mapping and all eight plots.

## Software scenarios

| Scenario | Expected/observed trigger | Post interval | Integrity |
|---|---|---|---|
| Normal: takeoff, hover, move, land | NONE | Active final 3000-record snapshot | 0 CRC errors |
| Hard ground impact after thrust loss | HIGH_ACCEL | Exactly 5 s | 0 CRC errors |
| Loss of control through rolling motion | ATTITUDE_LIMIT | Exactly 5 s | 0 CRC errors |
| Free fall / rapid altitude loss | ALTITUDE_DROP | Exactly 5 s | 0 CRC errors |
| Scripted manual trigger at 32 s | MANUAL | Exactly 5 s | 0 CRC errors |

All eight requested fault types have command/measurement and full file-capture
tests. Noise and modeled battery drop deliberately do not invent a new trigger;
there is no low-voltage trigger in the requested enum. Dropout triggers WATCHDOG.
Motor failure/control loss trigger attitude; IMU spike/sudden force trigger high
acceleration. Collision/free fall can trigger descent first with default thresholds;
the dedicated hard-impact scenario raises the descent limit to isolate impact.

The reproducible default demo generated:

```text
logs/blackbox_demo/blackbox_hard_impact_0000037620.bin
logs/blackbox_demo/blackbox_hard_impact_0000037620.csv
logs/blackbox_demo/blackbox_hard_impact_0000037620_events.csv
logs/blackbox_demo/blackbox_hard_impact_0000037620/*.png
```

It contains 3501 records, 35.00 s, HIGH_ACCEL at absolute simulation time 32.62 s
and window-relative time 30.00 s, with 5 s post capture. Peak acceleration is
62 g from the synthetic instantaneous ground response, minimum altitude 0.08 m.
Those are fixture outputs, not hardware/PhysX measurements. The manual batch demo
contains 3500 records, 34.99 s and MANUAL at relative time 29.99 s.

## Measured RAM and desktop benchmark

Compiler: MSYS2 GCC 16.1.0, `-std=c11 -O2`; Windows x64, Intel Core Ultra 7 356H.
The isolated host Python is 3.12.10 with CPU torch; it is never used to launch Kit.
Each benchmark measures 10000 calls using QueryPerformanceCounter and sorts
individual durations for p95/max. Push includes encoding/CRC and event detection.
The benchmark uses volatile guards for standalone CRC and detector results.
Timer overhead, quantization and OS scheduling are included; no MCU claim is made.

| Operation | Average µs | p95 µs | Maximum µs |
|---|---:|---:|---:|
| Push with CRC and trigger detection | 0.241 | 0.300 | 5.100 |
| CRC over 90 payload bytes | 0.210 | 0.200 | 74.700 |
| Event marker insertion | 0.020 | 0.100 | 0.100 |
| Trigger detection alone | 0.022 | 0.100 | 0.100 |

The logging period is 10000 µs. Average insertion uses about 0.00241% of that
period. A rare preemption explains why the CRC maximum exceeds the separately
measured push maximum. These observations are not worst-case execution bounds.
Local raw benchmark output is in ignored
`blackbox/build/benchmark_blackbox_results.txt`. Re-running produces different
desktop timing values; RAM size stays deterministic for the same ABI.

Measured `sizeof(FlightSample)=92`, history `92*3000=276000` bytes, and full
`sizeof(Blackbox)=323692` bytes = 316.10546875 KiB. See
[EMBEDDED_PORT.md](EMBEDDED_PORT.md) for all allocations, ST memory references,
and exact firmware integration steps.

## Source inventory

Created files:

```text
blackbox/CMakeLists.txt
blackbox/include/blackbox.h
blackbox/include/blackbox_types.h
blackbox/include/blackbox_config.h
blackbox/include/blackbox_crc.h
blackbox/src/blackbox.c
blackbox/src/blackbox_trigger.c
blackbox/src/blackbox_crc.c
blackbox/src/blackbox_serialization.c
blackbox/bridge/blackbox_bridge.c
blackbox/tests/test_blackbox.c
blackbox/tests/benchmark_blackbox.c
src/saarthi/blackbox/__init__.py
src/saarthi/blackbox/bridge.py
src/saarthi/blackbox/telemetry_adapter.py
src/saarthi/blackbox/fault_injection.py
src/saarthi/blackbox/scenarios.py
src/saarthi/blackbox/monitor.py
src/saarthi/blackbox/decoder.py
src/saarthi/blackbox/analysis.py
configs/blackbox.json
scripts/build_blackbox.py
scripts/verify_blackbox.py
scripts/blackbox.bat
scripts/run_blackbox_isaac.bat
scripts/run_blackbox_isaac.py
demo.py
tests/test_blackbox.py
tools/decode_blackbox.py
tools/export_csv.py
tools/analyze_blackbox.py
docs/BLACKBOX_INSPECTION.md
docs/BLACKBOX_ARCHITECTURE.md
docs/BLACKBOX_VALIDATION.md
docs/FILE_FORMAT.md
docs/EMBEDDED_PORT.md
```

Modified files: `.gitignore` (ignore local environment/C artifacts),
`pyproject.toml` (optional blackbox dependencies), `README.md` (commands/design/results),
and `docs/ARCHITECTURE.md` (recorder architecture link). The local venv, compiled
libraries, executables, Kit data and demo artifacts are excluded from Git.

## Remaining limits and acceptance work

Install the project's documented pinned Isaac Sim/Lab stack, run the two-second
smoke separately, then run each of the five complete real scenarios. Inspect
real acceleration/contact traces and tune limits before accepting those results.
The current runner uses geometric ground collision detection rather than contact
sensors and an aggregate-wrench motor failure approximation. Manual triggering is
scripted, not bound to a keyboard. No MCU, target linker layout, power-loss storage,
rotor sensor or real battery model has been validated. Frozen captures must be
saved/reset before recording another flight; the first trigger owns each capture.
