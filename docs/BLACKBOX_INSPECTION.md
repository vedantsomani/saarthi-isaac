# Repository inspection before implementation

The repository contains the preserved Saarthi FSM/controller/mission simulator,
PRAHARI sensors, GNSS faults, estimator, shield, navigation, RL experiments,
inspection, HIL and embedded shield modules. Existing tests cover these pure
interfaces; Kit integration is explicitly marked separately. No ROS 2 interface
is used. Dependencies are PyYAML plus separately installed Isaac Sim/Lab, torch,
pytest and plotting tools. Existing batch launchers select bundled Isaac Python.

`sim/vehicle.py:CrazyflieVehicle.read_state` supplies world ENU position and
velocity, WXYZ quaternion (converted from Lab XYZW), Euler radians and body
angular velocity in rad/s. Simulation loops own seconds elapsed and physics dt.
`ControlCommand` supplies aggregate thrust N, moment Nm and four estimated motor
thrusts N; these are controller estimates, not rotor feedback. The baseline CSV
logger contains pose, velocity, target and motor commands but no angular rates.
The professor demo builds SensorTruth and uses the seeded SensorSuite IMU model.
Existing fault injection is specifically GNSS measurement faults and must remain
unchanged. Weather already supplies physical external ENU forces. Collision
reports use obstacle/world geometric penetration, not PhysX contact sensors.
Battery SOC is a demo scenario input; no voltage model exists.

Follow-up API inspection found the public Lab property `body_com_lin_acc_w`
([official source](https://isaac-sim.github.io/IsaacLab/develop/_modules/isaaclab_physx/assets/articulation/articulation_data.html)).
The new runner reads the selected main body's world COM acceleration through it.
The API mapping is mock-tested; availability on this project's pinned build still
requires a live Kit run. This avoids inventing an acceleration sensor when Isaac
provides physics acceleration directly.

Integration reuses vehicle state, controller and SaarthiWorld. Acceleration is
read from the public body_com_lin_acc_w property when implemented; a missing
backend property falls back to an explicitly flagged world velocity derivative.
No artificial battery
or rotor measurement is claimed. Missing voltage is NaN with a validity bit clear.
A separate runner keeps the protected mission and FSM untouched. It selects
0.01 s physics dt for genuine 100 Hz sampling. ctypes calls a C shared library;
all recording, trigger detection, CRC and serialization live in C.

Host inspection on 2026-10-06 found GCC at C:/msys64/ucrt64/bin/gcc.exe and CMake,
but C:/isaacsim and the external IsaacLab checkout are absent. Historical README
acceptance results are not evidence of current blackbox integration. The pure
scenario runner is labeled synthetic and does not substitute for Kit acceptance.
