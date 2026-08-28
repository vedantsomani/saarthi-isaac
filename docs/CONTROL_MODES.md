# Phase 16 flight control modes

PRAHARI uses one `FlightCommandAPI` for keyboard callbacks and UI buttons. The
preserved modes are `DISARMED`, `MANUAL`, `HOLD`, `AUTO`, `RTL`, `LAND`, and
`FAILSAFE`. Every mode change is checked against an explicit transition table.

## Physical command path

The operator path is:

`keyboard/button -> FlightCommandAPI -> NavigationIntent -> RuntimeShield -> PhysicalControlSetpoint -> GeometricPositionController -> body wrench`

No command object contains a vehicle pose, and the adapter only computes a local
ENU target from the measured position. The geometric controller produces thrust
in newtons and moments in newton-metres. Only the simulator dynamics integration
may change vehicle state.

MANUAL and AUTO velocity/yaw-rate intents are integrated over a bounded lookahead.
HOLD freezes the measured position and heading. RTL, LAND, FAILSAFE, and DISARMED
are rejected by this generic adapter because each needs its own mission/lifecycle
executor; they are not silently treated as velocity flight.

## Inputs

Keyboard mappings are `1/2/3` for MANUAL/HOLD/AUTO, `T` takeoff, `H` hold, `R`
RTL, `L` land, `W/S/A/D` planar motion, `Q/E` yaw, `Z/X` descent/climb, and Space
for emergency HOLD.

The shared button registry contains ARM, TAKEOFF, MANUAL, HOLD, AUTO, TRIGGER GNSS
DENIAL, RESTORE GNSS, INJECT GUST, RETURN HOME, LAND, and RESET. Phase 20 binds
these button objects to the visible Isaac panel; it must not add another command
implementation.

## Verification

Run the pure contract trace with Isaac Sim's bundled Python:

```bat
scripts\run_control_contract.bat
```

The ignored JSON trace records accepted commands, modes, shield decisions,
physical targets, and controller wrenches. Focused unit coverage is:

```bat
C:\isaacsim\kit\python\python.exe -m pytest -q -p no:cacheprovider --basetemp=logs\pytest_phase16 tests\test_control_modes.py tests\test_controller.py tests\navigation
```

This pure gate proves command semantics, transition checks, bounded setpoint
generation, shield composition, and absence of teleportation. Visible keyboard/UI
interaction and physical Isaac motion are separate Phase 20 integration evidence.
