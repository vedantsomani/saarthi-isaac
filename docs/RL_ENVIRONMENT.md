# Phase 8 lightweight RL environment

This is a separate, laptop-light Isaac Lab training world. It does not modify
the Bennett professor scene, mission configuration, safety FSM, or validated
low-level controller. The physical adapter creates a procedural 30 g rigid
training body in vectorized `DirectRLEnv` worlds (default 64, 5 m spacing), a
static collision obstacle, a procedural floor, and no cameras, debug
visualizers, Nucleus dependencies, or external USD assets. The official
Crazyflie plant remains unchanged in the professor/evaluation path.

The policy action is three bounded ENU local velocity components in `[-1,1]`.
They are scaled by `max_action_speed_mps`, converted to a local target, then
passed through a Torch port of the validated geometric position controller.
The adapter applies only its aggregate body thrust/moment plus wind force via
the permanent wrench composer. It never learns motors/attitude and never moves
the root pose except during reset. The Torch port has scalar parity tests.

`VectorizedNavigationCore` is a pure Torch *point-mass force surrogate*. It is
not physical Isaac evidence; it exists for deterministic fast tests of the
same action, fault, sensor-product, reward, done, reset, curriculum, and
observation contracts. Wind is integrated as force. The actual rigid body and
contacts are exclusively exercised by the opt-in Kit benchmark child.

Point policy observations contain estimated environment-local ENU position/velocity,
goal-relative vector, 2-D flow, range, GNSS availability, gyro, gravity,
noisy obstacle-relative/clearance sensing products, recent action, texture
dependent flow quality, and episode fraction. They contain no truth, covariance
or fault schedule. The later `belief` layout appends exactly four documented
belief/covariance summary values after the unchanged point prefix.

Starts/goals, GNSS-denial intervals, flow dropout/degradation, texture regions,
noise, and wind/gust vary deterministically by a stateless
`(seed, environment, episode, step, field)` key. Textured/observable regions
support flow; untextured regions do not. The reward logs independent progress,
goal, collision, boundary, safety, control, time, and uncertainty terms.
Progress/goal reward and per-decision time/boundary penalties keep refusal or
arena escape from being a reward optimum. Configuration validation requires a
full timeout's cumulative time penalty to be worse than collision.
The safety term is a continuous surface-clearance penalty inside the configured
0.70 m envelope, substantially outside the 0.05 m collision margin, so lateral
or vertical detours receive learning signal before contact.

The three-level curriculum has an exact difficulty scale of 0, 0.5, and 1.
Level 0 has no injected wind, flow dropout/degradation, or GNSS denial and uses
a roughly 60-degree start/goal chord so PPO first learns physical goal
interception. Level 1 uses a roughly 120-degree chord and half-strength faults;
level 2 restores the original roughly 180-degree, opposite-side obstacle
crossing task and the full configured fault/wind distributions. Evaluation is
always performed after a reset at level 2.

Run pure checks without Kit:

```powershell
$env:PYTHONPATH='C:\Users\vedan\Projects\saarthi-isaac\src'
& 'C:\isaacsim\kit\python\python.exe' -m pytest tests/rl -q
```

The opt-in capacity supervisor starts one fresh headless Kit process per
candidate, reports vector steps/s and conservative whole-GPU `nvidia-smi` VRAM, stores
ignored JSON evidence in `logs/rl_env_benchmark/`, retains the last count below
the configured 7168 MiB 8-GB-safe cap, stops at OOM/cap, and fails on every
other child failure. It is not PPO training or the later full evaluation.

```powershell
.\scripts\run_rl_env_benchmark.bat --smoke --steps 120
```

The final Phase 8 sweep used 60 measured steps after 8 warm-up steps in each
fresh process. All configured candidates (8, 16, 32, 64, 128, 256) passed on
the validated RTX 5070 Laptop GPU. Whole-GPU polling reported 2,264 MiB at each
count, while effective throughput scaled from 177.50 to 5,648.17 environment-
steps/s. Every candidate reported finite state/observations/rewards/wrenches,
approximately 0.2944 N mean final thrust, and nonzero physical motion. Therefore
256 is the measured 8-GB-safe configured ceiling; counts above 256 were not
tested and are not implied safe.
