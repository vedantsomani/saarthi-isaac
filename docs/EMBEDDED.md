# Phase 19 embedded monitor

Phase 19 exports the PRAHARI safety monitor and bounded shield as a fixed-size C11
core in `src/saarthi/embedded/prahari_monitor.{h,c}`. It is independent of Python,
Isaac Sim, dynamic allocation, operating-system APIs, and transport code.

## Representation

The header defines fixed numeric enums for all preserved flight modes, all four
shield decisions, and a P1–P8 property bit mask. Fixed-size structures carry the
complete numeric configuration and transition masks, navigation intent, temporal
monitor memory, context with at most eight spherical obstacles, and shield result.

The C monitor implements authorized landing, covariance-speed limits, sustained
bad-flow descent, critical-estimator response, the predictive flight envelope,
swept segment/sphere collision, mode validity, and failsafe reachability. The C
shield uses the same hard-failsafe, numeric projection, HOLD override, and residual
evaluation order as `RuntimeShield`.

Both Python and C project speed one part per trillion inside active norm limits. This
is materially below controller precision but prevents different `hypot` libraries
from rounding a just-projected vector back outside the same threshold.

## Compile and equivalence gate

Run with Isaac Sim's bundled Python:

```bat
scripts\verify_embedded_monitor.bat --seeds 29 30 31 32 --steps-per-seed 2500 --output-dir logs\embedded\phase19
```

The launcher builds a host DLL with optimization and warnings-as-errors, verifies
C/ctypes ABI sizes, then executes matched stateful traces through Python and compiled
C. It compares P1–P8 masks, decision, all action components/mode, residual masks, and
temporal memory.

The verified 10,000-step run had zero mismatches and maximum action delta
`8.881784197001252e-16`. It exercised PASS 112, MODIFY 3,116, OVERRIDE 2,920, and
FAILSAFE 3,852 times. The host MSVC DLL was 110,592 bytes. Host ABI sizes were
168-byte config, 336-byte context, 16-byte monitor memory, and 56-byte result;
config plus persistent memory is 184 bytes. These are not an STM32 memory map.

The report records a 10,000-call host ctypes-wrapper benchmark separately from the
full equivalence-harness time: median 5.1 µs, mean 5.200 µs, p95 5.4 µs, and maximum
84.1 µs on this host. Neither is MCU or real-time latency.

## Toolchain history and claim boundary

The detected MSYS2 GCC could launch, but Windows Application Control blocked its
assembler. The verified build used Microsoft C/C++ compiler 19.51 with
`/std:c11 /O2 /W4 /WX /LD`.

No STM32H753 firmware was flashed and no board executed this code. PRAHARI therefore
does not claim MCU flash/RAM, MCU latency/WCET, interrupt safety, MISRA compliance,
or real-H7 behavior. Those require a target linker map, board bytes, cycle/timing
capture, and hardware tests.
