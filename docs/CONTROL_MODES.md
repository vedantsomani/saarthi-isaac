# Phase 16 flight control modes

The mode contract preserves DISARMED, MANUAL, HOLD, AUTO, RTL, and LAND names.
Transitions are validated before setpoint generation; the geometric controller
remains the common inner controller.
