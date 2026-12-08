<div align="center">

# PRAHARI · Saarthi

### Shielded belief-space navigation for GPS-denied autonomous flight

A deterministic drone-autonomy research platform: a classical flight stack, an explicit estimator belief,
a finite-state runtime safety shield, a bounded-RAM C flight blackbox, and a desktop simulator with an Unreal Engine view.

![Python](https://img.shields.io/badge/Python-3.12-3776AB?logo=python&logoColor=white)
![C11](https://img.shields.io/badge/C-C11-A8B9CC?logo=c&logoColor=black)
![Isaac Sim](https://img.shields.io/badge/NVIDIA-Isaac%20Sim%206.0-76B900?logo=nvidia&logoColor=white)
![Unreal](https://img.shields.io/badge/Unreal-Engine%205-313131?logo=unrealengine&logoColor=white)
![License](https://img.shields.io/badge/License-Apache--2.0-blue)

![Bennett University campus rebuilt in 3D](docs/images/bennett_campus.jpg)

</div>

---

## What is this?

Most drones depend on GNSS. When GNSS is jammed, spoofed or blocked, a point-estimate navigator
can fly confidently into trouble. PRAHARI asks a sharper question:

> Does carrying the estimator's **belief** (position plus uncertainty) improve navigation under GNSS denial,
> and does a **finite-state runtime shield** reduce safety violations at an acceptable efficiency cost?

This repository holds the whole answer: simulator, controllers, estimator, shield, learned and classical
planners, 1,680 matched experiments, and the evidence behind every claim, including the negative results.

## Highlights

| | |
|---|---|
| **Deterministic flight** | Classical geometric control plus a real finite-state machine: take off, hold, navigate three waypoints, detect and avoid an obstacle, return home, land. Bit-reproducible from a seed. |
| **Belief-aware navigation** | Translational belief with covariance, GNSS-denial models, fault injection, and a strong uncertainty-aware classical baseline. |
| **Runtime shield** | Finite-state shield over safety properties P1–P8, with an automata audit of all 110 state/event pairs and shortest-path witnesses. |
| **Bounded-RAM blackbox** | A C11 recorder keeps the last 30 s at 100 Hz, freezes on a trigger, and exports a CRC-protected binary. 316 KiB RAM, sub-microsecond push. |
| **Realistic physics** | Rotor inflow, translational lift, blade flapping, vortex-ring state, Dryden turbulence, battery heating. Checked against real flight data (NeuroBEM). |
| **Real places** | Rebuilt Bennett University campus, foothill town, and an optional streamed globe with GPS-denial regions. |
| **Honest evidence** | Hash-bound run artifacts, fail-closed protocols, and documented limits. No superiority claim is made where the data does not support one. |

## Gallery

<table>
<tr>
<td width="50%"><img src="docs/images/bennett_architecture.jpg" alt="Academic blocks"><br><sub><b>Academic blocks</b> — modelled from public campus plans</sub></td>
<td width="50%"><img src="docs/images/bennett_hostels.jpg" alt="Hostel blocks"><br><sub><b>Hostel blocks</b> — dense low-rise blocks</sub></td>
</tr>
<tr>
<td width="50%"><img src="docs/images/bennett_sports.jpg" alt="Sports area"><br><sub><b>Sports area</b> — open ground</sub></td>
<td width="50%"><img src="docs/images/bennett_launch.jpg" alt="Launch pad view"><br><sub><b>Launch view</b> — mission start point</sub></td>
</tr>
</table>

## Architecture

```mermaid
flowchart LR
    S[Sensors: IMU, baro, GNSS, camera] --> E[Estimator: belief + covariance]
    G[GNSS denial and fault injection] --> S
    E --> P[Planner: classical or learned policy]
    P --> SH{Runtime shield P1-P8}
    SH -->|safe action| C[Geometric controller]
    SH -->|violation| F[Failsafe]
    C --> V[Vehicle and physics]
    V --> S
    V --> B[C blackbox recorder]
    B --> X[BBX1 export, CSV, plots]
```

Everything on the left of the shield can be a learned policy. Nothing past the shield trusts it.

## Flight blackbox

The blackbox keeps the latest 3,000 records in RAM. On a crash, excessive motion, watchdog or manual
trigger it saves the history, records 5 more seconds, freezes, and writes a CRC-protected file. The data
below is from a software hard-impact scenario.

<table>
<tr>
<td width="50%"><img src="docs/images/blackbox_altitude.png" alt="Altitude trace"></td>
<td width="50%"><img src="docs/images/blackbox_event_timeline.png" alt="Event timeline"></td>
</tr>
</table>

Details: [blackbox architecture](docs/BLACKBOX_ARCHITECTURE.md) · [file format](docs/FILE_FORMAT.md) · [validation](docs/BLACKBOX_VALIDATION.md).
Real Isaac telemetry capture is implemented but not yet verified on hardware, and the docs say so.

## Results

| Result | Value |
|---|---|
| Matched trials (S0–S13) | 1,680, with 8,402 hash-bound artifacts |
| Baseline mission (Isaac) | 3/3 waypoints, one obstacle detour, 0 collisions, 26.2 s |
| Learned policy (mission success) | C = 0.812, P = 0.002, B = 0.000, BS = 0.000 — **negative result** |
| Residual P1–P8 violations | B = 0.686 → BS = 0.076 with the shield |
| Clean windowed S16 mission | Complete at 161 s, 5/5 route points, 0 collisions |

PRAHARI v1.0 is verified within its documented simulation and hardware boundaries. See
[limitations](docs/LIMITATIONS.md) and [final evaluation](docs/FINAL_EVALUATION.md).

## Quick start

No GPU or NVIDIA software is needed to verify the autonomy, shield, estimator, planner, C recorder and tests.

```powershell
git clone https://github.com/vedantsomani/saarthi-isaac.git
cd saarthi-isaac
python -m pip install -e ".[blackbox,visuals]"
scripts\verify_projects.bat
```

That audits the automata, builds and tests the C recorder, benchmarks it, and runs every pure Python test.

| I want to… | Run |
|---|---|
| Open the Unreal desktop simulator | `scripts\saarthi_unreal.bat` |
| Compare baseline and realistic physics | `scripts\fidelity_compare.bat` |
| Walk the Bennett campus in 3D | `scripts\view_bennett.bat` |
| Open the original offline Unreal world | `scripts\unreal_world.bat` |
| Run the Isaac professor demo | `scripts\run_demo.bat` |
| Reproduce the shield counterexample | `scripts\run_counterexample_demo.bat` |

## Repository map

```
src/saarthi/     simulator core, estimator, shield, planners, Unreal bridge, research tools
firmware/        C flight controller and embedded shield monitor, with C tests
blackbox/        bounded-RAM C flight recorder
configs/         aircraft, sensors, GNSS and scenario YAML
scripts/         one-click launchers (.bat) and study scripts
tests/           pure-Python test suite (no GPU needed)
unreal/          Unreal Engine 5 project and editor scripts
docs/            specs, evidence, validation and the full technical README
report/          course project reports and presentation
```

## Documentation

| Topic | Read |
|---|---|
| Full technical README | [docs/README_DETAILED.md](docs/README_DETAILED.md) |
| Two course projects (Automata and C) | [docs/PROJECTS.md](docs/PROJECTS.md) |
| Project status by phase | [docs/PRAHARI_STATUS.md](docs/PRAHARI_STATUS.md) |
| Safety properties and shield | [docs/SAFETY_PROPERTIES.md](docs/SAFETY_PROPERTIES.md) · [docs/SHIELD.md](docs/SHIELD.md) |
| Estimation and belief | [docs/ESTIMATION.md](docs/ESTIMATION.md) |
| Physics fidelity and research write-up | [docs/sim/FIDELITY.md](docs/sim/FIDELITY.md) · [docs/sim/RESEARCH.md](docs/sim/RESEARCH.md) |
| Unreal setup and Chaos physics | [docs/sim/UNREAL_CHAOS.md](docs/sim/UNREAL_CHAOS.md) |
| Earth streaming and GPS denial | [docs/sim/EARTH_GNSS.md](docs/sim/EARTH_GNSS.md) |
| Reproducibility contract | [docs/REPRODUCIBILITY.md](docs/REPRODUCIBILITY.md) |
| Limitations | [docs/LIMITATIONS.md](docs/LIMITATIONS.md) |

## Scope and safety

This is a navigation, estimation and safety research platform. It contains no payload, targeting or weapon
functions. Hardware-in-the-loop evidence is mock-HIL with no MCU, and the campus masses are approximate, not
surveyed. Both limits are stated in the docs.

## Contributing and license

Contributions are welcome; see [CONTRIBUTING.md](CONTRIBUTING.md) and [what is open](docs/OPEN_SOURCE.md).
Licensed under [Apache-2.0](LICENSE).

<div align="center"><sub>Maintained by <a href="https://github.com/vedantsomani">@vedantsomani</a></sub></div>
