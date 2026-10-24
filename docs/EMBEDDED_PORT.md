# STM32 port boundary and RAM budget

The C runtime already contains all recorder state and algorithms. Only
`blackbox/bridge` and Python tooling are desktop code. Build `blackbox/src/*.c`
with `blackbox/include` in the flight-controller firmware; exclude the ctypes
bridge, tests and desktop benchmark.

## Measured memory on this host

| Allocation | Bytes | KiB |
|---|---:|---:|
| One FlightSample | 92 | 0.08984375 |
| 3000 history samples | 276000 | 269.53125 |
| 3501 total sample slots | 322092 | 314.54296875 |
| 128 native events at 12 bytes | 1536 | 1.5 |
| Configuration, counters, enum, flags and alignment | 64 | 0.0625 |
| Entire Blackbox | **323692** | **316.10546875** |

Measured using `sizeof`, not estimated field sums. The additional 501 slots
preserve automatic trigger and 500 post-trigger samples. Stack scratch includes
the 92-byte encoder buffer and the serializer's header/sample buffers; the call
stack, runtime, Python and output files are excluded. The ctypes owner rounds
allocation up to 323696 bytes for alignment. Target ABI must remeasure `sizeof`.

This footprint depends on the exact MCU, not only the family name:

| Example MCU | Published RAM | Assessment for this recorder |
|---|---|---|
| STM32F407/F417 | 192 KiB SRAM | Does not fit even the 3000-record history |
| STM32F767 | 512 KiB SRAM with multiple banks | May fit; reserve a sufficiently large contiguous bank and budget the flight stack |
| STM32H743 | About 1 MiB across RAM banks, including 512 KiB AXI SRAM | A 512 KiB bank can hold this recorder; verify other users and DMA/cache access |

These are capacity comparisons, not hardware validation. ST's specifications are
[F407/F417](https://www.st.com/en/microcontrollers-microprocessors/stm32f407-417.html),
[F767](https://www.st.com/en/microcontrollers-microprocessors/stm32f767bg.html), and
[H743 RAM architecture](https://www.st.com/en/microcontrollers-microprocessors/stm32h743-753.html).
Other F4/F7/H7 variants differ. Multiple banks do not automatically form one
contiguous C object. No redesign for a particular part has been performed.

## Exact firmware work required

1. Compile the unchanged C core as C11 with IEEE binary32 floats; retain static
   layout assertions and enable the target FPU ABI consistently.
2. Place one statically allocated Blackbox in a suitable RAM section using the
   linker script; reserve at least its measured target size plus stack headroom.
3. At 100 Hz, map FC position/velocity estimates, attitude, body gyro, ENU
   acceleration, actual motor commands and ADC battery volts into FlightSample.
   Convert units/frames and document whether acceleration includes gravity.
   The existing v1 wire motor fields mean estimated thrust N; a PWM-based port
   needs conversion or a versioned format change, not silent reuse of those units.
4. Pass a monotonic uint32 millisecond timer to samples and call blackbox_tick
   during missing telemetry. Sample time/tick difference must be less than 2^31 ms.
5. Forward real arm/disarm, mode, failsafe, GPS loss and crash events. Call manual
   trigger from a command queue in the recorder's execution context.
6. Supply BlackboxWrite/context backed by SD, flash, USB or UART. Serialize a
   frozen capture outside the flight-control critical section; handle sink failure
   and retain the capture for retry. No storage or HAL API belongs in the C core.
7. Serialize access in one task or use short platform critical sections. The core
   has no locks and is not safe for concurrent writers/exporters. If DMA accesses
   RAM on M7, implement the bank/cache/alignment rules outside the logger.
8. Tune thresholds with the actual sensor source; finite-difference ENU impact
   thresholds from simulation are not calibrated body-IMU crash thresholds.
9. Measure target execution/stack/flash using the compiler map and DWT cycle
   counter. Test brownout, reset, sensor faults and wraparound on the board.

Minimal firmware ownership example:

```c
static Blackbox recorder; /* firmware BSS, never the task stack */
BlackboxConfig config = blackbox_default_config();
blackbox_init(&recorder, &config);
/* Each 10 ms: build sample from FC sources, then */
blackbox_push(&recorder, &sample);
blackbox_tick(&recorder, flight_time_ms);
/* Later, after freeze, in the output task: */
blackbox_serialize(&recorder, storage_write, storage_context);
```

RAM-only data disappears on total power loss. A capacitor/backup power and
persistent output strategy is future hardware work; this prototype preserves
history while the controller remains powered, and does not promise crash power-loss
retention. Desktop latency is not an STM32 timing or schedulability result.
