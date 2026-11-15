# Drone Simulator Foundation Comparison (H1-R1)

Research snapshot. All URLs were accessed 2026-11-16. "unknown" means the value was not found in a page fetched or searched in this session. Nothing here was measured on hardware; laptop performance scores are estimates pending coordinator measurements. Research overran the nominal ~25-call budget (about 40 calls) because the first pass left the leading candidates unsupported.

## 1. Target constraints

- Windows 11 laptop: RTX 5070 Laptop GPU, 8 GB VRAM, 32 GB RAM.
- Custom portable C11 flight controller (not PX4/ArduPilot), binary wire protocol.
- GPS-denied navigation with 4 IMUs, 3 barometers, magnetometer, onboard camera.
- Deterministic, headless, lockstep-capable tests.
- Single drone, light enough for the 8 GB GPU (per `AGENTS.md`).

Local project context (verified in repo docs):
- `docs/FIRMWARE_SITL.md`: the C11 firmware runs in lockstep SITL today. The Pegasus/Isaac backend is marked "**Next**"; the custom board is "Last". The SENSOR frame already carries gyro, accel, mag, baro, GPS.
- `docs/SENSORS.md`: sensor models are project-side and deterministic; "They do not yet raycast the Isaac world."
- The user states Isaac Sim 6.0.1-rc.7 is installed at `C:\isaacsim` and has run this project's missions. The repo docs describe the firmware-in-Isaac loop as not yet built, so the "missions" claim should be read as scene or plant runs, not firmware-in-loop. Coordinator to confirm.

## 2. Mandated checks

### 2.0 Samsung Galaxy Book6 Ultra GPU options

- Samsung's spec page (`samsung.com/us/computing/galaxy-book/galaxy-book6-ultra/`) returned HTTP 404 on fetch, so vendor confirmation is missing.
- Third-party reviews report the RTX 5070 Laptop with 8 GB GDDR7 and a 90 W TDP including 10 W Dynamic Boost (Notebookcheck). MySmartPrice lists the same 8 GB VRAM.
- The base configuration offers an RTX 5060 with 8 GB (Ubergizmo).
- One review (Expert Reviews) cites an "RTX 5070Ti ... 12GB". This is unresolved and not used; it may describe another laptop or be an error.
- Conclusion: 8 GB is the reliable VRAM figure for the RTX 5070 option. Confirm the exact SKU on Samsung's spec sheet before purchase.

### 2.1 Isaac Sim official requirements

- The requirements page does not name a version. It mentions "Isaac Sim 6.0" in a DGX Spark note, so it appears to cover 6.0.
- Official x86_64 GPU minimum: "GeForce RTX 4080". Recommended: "GeForce RTX 5080". Ideal: "RTX PRO 6000 Blackwell".
- Official VRAM: minimum "16GB", good "16GB", ideal "48GB". The page adds that "GPUs with less than 16GB VRAM may be insufficient to run a complex scene rendering more than 16MP per frame."
- The **8 GB RTX 5070 Laptop is below the official 16 GB minimum**. This conflicts with the `AGENTS.md` 8 GB goal. The user reports the project's missions run locally, which is evidence for a light scene, not a supported configuration. Not measured here.
- OS: Windows 11 supported; "Windows 10 is not supported." Ubuntu 22.04 is deprecated.
- Storage: minimum "50GB SSD", good "500GB SSD", ideal "1TB NVMe SSD".

Source: https://docs.isaacsim.omniverse.nvidia.com/latest/installation/requirements.html

### 2.2 Pegasus Simulator and Isaac Sim version support

- The README's latest update says: "Pegasus Simulator v5.1.0 is released for Isaac 5.1.0," and that this version "is **NOT** compatible with older versions of Isaac Sim."
- Latest release: v5.1.0, dated 2025-10-26. Earlier releases target Isaac 4.5.0, 4.2.0, and 4.1.0.
- **Pegasus does not state support for Isaac Sim 6.x.** Compatibility with the local 6.0.1-rc.7 is **unverified by documentation**.
- Not archived. The README says maintenance is expected "at least until 2027."
- Integration: "a simulation interface for PX4 and ArduPilot integration, as well as a custom python control interface." The README lists no IMU, barometer, magnetometer, or camera models.

Source: https://github.com/PegasusSimulator/PegasusSimulator

## 3. Candidate comparison (part A: project and platform)

Columns: Isaac Sim + Pegasus | Gazebo Harmonic/Jetty | Webots | MATLAB/Simulink UAV Toolbox | Panda3D (custom) | Unreal Engine 5 (custom) | Project AirSim (IAMAI)

| Attribute | Isaac Sim + Pegasus | Gazebo | Webots | MATLAB UAV Toolbox | Panda3D | UE5 custom | Project AirSim |
|---|---|---|---|---|---|---|---|
| Engine license | unknown (NVIDIA terms not read) | unknown (not on fetched page) | unknown (license text not fetched) | commercial MathWorks license; terms not stated on fetched page | BSD ("permissive BSD license") | Epic EULA; royalty terms not verified | MIT ("publicly under the MIT License") |
| Asset license | unknown | unknown | unknown | n/a | n/a | Marketplace assets vary (unknown) | unknown |
| Latest release seen | Isaac 6.0.1-rc.7 (local); Pegasus v5.1.0, 2025-10-26 | Jetty listed as latest stable (no date); Harmonic LTS supported Sep 2023 to May 2029 | unknown | unknown | SDK 1.10.16, 2025-12-25 | unknown | "main" contains changes for 1.0.0; no release date on page |
| Maintenance | Pegasus active but pinned to Isaac 5.1; not archived | Active; Harmonic LTS to 2029 | CI badge present; date unknown | Vendor-maintained; date unknown | Active | Active (Epic) | Active repo; no date seen |
| Windows native | Yes, Windows 11 officially listed | "Current Windows support is experimental" (Gazebo) | unknown (Windows build badge only) | unknown (not on fetched page) | Not named on fetched page | Yes; Windows 10 22H2 minimum listed | Windows 11 with VS 2022 build tools |
| Install size | Storage min 50 GB SSD (official) | unknown | unknown | unknown | unknown | unknown; not installed | unknown; needs Unreal Engine |
| GPU / VRAM | Official min RTX 4080, 16 GB VRAM | unknown | unknown | unknown | unknown (none stated) | Recommended 8 GB+ graphics RAM (Epic) | "primarily determined by Unreal Engine and the rendering workload"; no numbers |
| CPU / RAM | unknown | unknown | unknown | unknown | unknown | Recommended 32 GB RAM (Epic) | unknown |

Sources for Part A:
- Isaac requirements: https://docs.isaacsim.omniverse.nvidia.com/latest/installation/requirements.html
- Pegasus: https://github.com/PegasusSimulator/PegasusSimulator
- Gazebo Windows install: https://gazebosim.org/docs/harmonic/install_windows/
- Gazebo docs index (returned empty on fetch): https://gazebosim.org/docs
- Webots: https://github.com/cyberbotics/webots
- MATLAB UAV Toolbox: https://www.mathworks.com/products/uav.html
- Panda3D: https://www.panda3d.org/
- Unreal Engine hardware: https://dev.epicgames.com/documentation/en-us/unreal-engine/hardware-and-software-specifications-for-unreal-engine
- Project AirSim: https://github.com/iamaisim/ProjectAirSim

## 4. Candidate comparison (part B: simulation capability)

| Attribute | Isaac Sim + Pegasus | Gazebo | Webots | MATLAB UAV Toolbox | Panda3D | UE5 custom | Project AirSim |
|---|---|---|---|---|---|---|---|
| Physics engine | unknown (not fetched) | unknown (not fetched) | unknown | unknown | none built in | none built in | unknown (Unreal-based) |
| IMU model | unknown for Pegasus; Isaac IMU page 404 | unknown (sensor page 404) | unknown (sensor page had no device list) | Yes ("simulate camera, lidar, IMU, and GPS sensor outputs") | build yourself | build yourself | Yes ("IMU") |
| Barometer | unknown | unknown | unknown | not stated | build yourself | build yourself | Yes ("barometer") |
| Magnetometer | unknown | unknown | unknown | not stated | build yourself | build yourself | Yes ("magnetometer") |
| Camera | unknown for Pegasus | unknown | unknown | Yes | build yourself | build yourself | Yes ("cameras"), but see limitation note |
| Multiple IMU/baro instances | unknown | unknown | unknown | unknown | build yourself | build yourself | unknown |
| GPS-denied support | Not stated | Not stated | Not stated | Not stated | n/a | n/a | Not stated; GPS is listed as a sensor |
| Camera API | unknown | unknown | unknown | unknown | build yourself | build yourself | unknown |
| Custom firmware path | Pegasus: PX4/ArduPilot plus Python control; custom bridge is project work (local backend "Next") | unknown | unknown | C/C++ code generation for HIL and Pixhawk (Embedded Coder needed) | socket/bridge, build yourself | socket/bridge, build yourself | "Python and C++ client libraries or the ROS 2 C++ bridge"; a C client needs a wrapper |
| HIL support | unknown | unknown | unknown | Yes ("hardware-in-the-loop simulations") | none | none | "PX4 ... hardware-in-the-loop (HITL)" for PX4 only |
| Deterministic / lockstep | unknown | unknown | unknown | unknown | build yourself | build yourself | Python `step()` API exists; determinism not stated |
| Extensibility | Python scripting, Omniverse USD | unknown (plugin docs not fetched) | unknown | MATLAB/Simulink code | full Python engine | C++ and Blueprints | Python/C++ clients |
| Rough effort to first flight | Medium on paper; VRAM risk | Medium; Windows experimental | unknown | Low for model, high for custom C FC integration | High (everything custom) | Very high | High (Unreal Engine install and build) |

Sources for Part B:
- Isaac requirements and Pegasus README (see Section 2).
- MATLAB UAV Toolbox: https://www.mathworks.com/products/uav.html (quoted: "simulate camera, lidar, IMU, and GPS sensor outputs"; "C/C++ code generation ... HIL testing").
- Project AirSim: https://github.com/iamaisim/ProjectAirSim (quoted: "Work with cameras, LiDAR, radar, IMU, GPS, barometer, magnetometer, airspeed, and other configurable sensors"; "Python client `step()` API"; "PX4 in software-in-the-loop (SITL) or hardware-in-the-loop (HITL), ArduPilot SITL"). The same page also says "It does not provide cameras, LiDAR, radar, Unreal world meshes..." as a runtime limitation. This sentence conflicts with the sensor list and is unresolved.
- Gazebo sensor docs (`gazebosim.org/api/sim/8/sensors.html`) returned HTTP 404. Gazebo sensor coverage is unverified.
- Webots sensor reference (`cyberbotics.com/doc/reference/sensors`) lists no device types on fetch. Webots sensor coverage is unverified.
- Isaac IMU docs (`docs.isaacsim.omniverse.nvidia.com/latest/sensors/isaacsim_sensors_imu.html`) returned HTTP 404. Isaac sensor coverage is unverified.
- Panda3D: https://www.panda3d.org/

## 5. Other candidates investigated

| Candidate | Result | Source |
|---|---|---|
| Microsoft AirSim (original) | Latest release v1.8.1 (Windows build; asset timestamp 2022-07-18). No archive banner. Release notes point to Project AirSim as "the evolution of AirSim." MIT. Needs Unreal Engine. | https://github.com/Microsoft/AirSim/releases ; https://github.com/microsoft/AirSim |
| Project AirSim (IAMAI) | Located at `github.com/iamaisim/ProjectAirSim`. MIT. Primary platform Ubuntu 22.04; Windows 11 with VS 2022 build tools also listed. Requires Unreal Engine. Scored in Section 7. | https://github.com/iamaisim/ProjectAirSim |
| Colosseum | Repo not located: `microsoft/Colosseum` returned 404 and no search hit gave a current repo. Status unknown; not scored. | https://github.com/microsoft/Colosseum (404) |
| Flightmare | MIT. Last release entry "04.09.2020 Release Flightmare". Windows not stated. Physics engine not named. | https://github.com/uzh-rpg/flightmare |
| Parrot Sphinx | Official system requirements: Linux 64-bit only (Ubuntu 20.04, Debian 11, Ubuntu 22.04; kernel 5.8 or later). No Windows support found. | https://developer.parrot.com/docs/sphinx/system_requirements.html |
| Zephyr (commercial drone training sim) | Windows 11 is the stated OS on the vendor wiki. Vendor numbers not seen; a reseller brochure lists i7 3.6 GHz, 24 GB RAM, 25 GB disk (secondhand). No published custom-controller API found. | https://wiki.zephyr-sim.com/system-requirements ; https://uavcoach.com/wp-content/uploads/2026/03/Zephyr-PDF.pdf |
| Liftoff (FPV game) | Steam listing: min dedicated NVIDIA/AMD GPU with 4 GB VRAM, 8 GB RAM, 25 GB storage. Consumer game; no published firmware or lockstep API found. | https://store.steampowered.com/app/410340/Liftoff |

## 6. Rejection section

Constraints used: (a) Windows 11 native; (b) supports a custom external flight controller without PX4/ArduPilot; (c) runs within the 8 GB VRAM budget; (d) deterministic headless lockstep is possible; (e) maintained.

1. **Parrot Sphinx**: Linux-only (fails a). Also ArduPilot/PX4-oriented via Olympe; not verified for custom firmware.
2. **Zephyr (training sim)**: Training product. No published custom-controller API or lockstep stepping found (fails b, d). Windows 11 is stated (passes a). Rejected pending evidence of an external API; reversible if the vendor documents one.
3. **Liftoff**: Consumer FPV game. No published controller API, determinism, or sensor-model guarantees found (fails b, d).
4. **Flightmare**: Last release entry is 2020; Windows not stated (fails a, e).
5. **Microsoft AirSim (original)**: Last release 2022 and superseded by Project AirSim per its own release notes (fails e). Windows builds exist, so (a) is not the reason. Depends on Unreal Engine, which is not installed.
6. **Colosseum**: Repo not located in this session. Not scored; not rejected on merit.
7. **Isaac Sim + Pegasus (retained with caveat, not rejected)**: Official 16 GB VRAM minimum is above 8 GB (fails c on paper). The user reports runs on this machine, which is not measured here. Pegasus documents only Isaac 5.1.0, so 6.x compatibility is unverified by documentation. The firmware-in-Isaac backend is still "Next" in `docs/FIRMWARE_SITL.md`. Kept in the scored table; the laptop score reflects support risk, not observed behaviour.

## 7. Weighted score table (non-rejected candidates)

Weights: custom-controller/GPS-denied integration 25%; physics and sensor fidelity 25%; laptop performance 25% (**unmeasured, estimated**); graphics 10%; maintainability 10%; usability 5%. Scores 1 to 5. Totals are the weighted sum.

| Candidate | Integration (25%) | Fidelity (25%) | Laptop perf, estimated (25%) | Graphics (10%) | Maintain (10%) | Usability (5%) | Weighted total |
|---|---|---|---|---|---|---|---|
| Gazebo Harmonic/Jetty | 3: plugin path plausible; C FC lockstep unverified | 3: mature framework, but sensor docs 404 so sensor coverage is unverified | 3: unmeasured, estimated; Windows experimental | 3: standard rendering, not verified | 5: Harmonic LTS to 2029 | 3: Windows install experimental | **3.20** |
| Isaac Sim + Pegasus (retained with caveat) | 3: Pegasus is PX4/ArduPilot-first; custom bridge is project work | 4: strong physics/rendering; Pegasus sensor list empty; Isaac sensor docs 404 | 2: official 16 GB min vs 8 GB; project reports local runs; support risk, unmeasured | 5: RTX photorealism | 3: Pegasus pinned to Isaac 5.1 | 3: heavy install, 50 GB min | **3.20** |
| MATLAB/Simulink UAV Toolbox | 2: C code generation exists but ties to MATLAB and Embedded Coder for hardware | 3: IMU, camera, GPS stated; baro and mag not stated | 4: unmeasured, estimated | 3: standard | 4: vendor-maintained; date unknown | 4: strong tooling, paid license | **3.15** |
| Project AirSim (IAMAI) | 3: Python/C++ clients and PX4 SITL/HITL; C needs wrapper | 4: IMU, baro, mag, GPS, camera listed; limitation sentence conflicts | 2: Unreal Engine based; hardware requirements not given | 4: Unreal rendering | 3: MIT; no release date | 3: Ubuntu primary, Unreal install | **3.10** |
| Webots | 2: controller API unverified | 2: sensor reference lists no device types on fetch | 4: unmeasured, estimated | 3: standard | 3: CI badge, date unknown | 4: GUI and examples | **2.80** |
| Panda3D (custom) | 2: custom bridge; no sensor models | 1: no physics or sensors built in | 5: unmeasured, estimated; lightweight | 2: basic rendering | 4: SDK 1.10.16, 2025-12 | 2: engine code required | **2.70** |
| UE5 (custom) | 3: socket bridge; must build everything | 2: build your own physics/sensors | 2: unmeasured, estimated; 8 GB+ and 32 GB RAM recommended | 5: best graphics | 3: active engine, large custom build | 1: very high effort | **2.60** |

Recomputation check (0.25, 0.25, 0.25, 0.10, 0.10, 0.05):
- Gazebo: 0.75 + 0.75 + 0.75 + 0.30 + 0.50 + 0.15 = 3.20.
- Isaac + Pegasus: 0.75 + 1.00 + 0.50 + 0.50 + 0.30 + 0.15 = 3.20.
- MATLAB: 0.50 + 0.75 + 1.00 + 0.30 + 0.40 + 0.20 = 3.15.
- Project AirSim: 0.75 + 1.00 + 0.50 + 0.40 + 0.30 + 0.15 = 3.10.
- Webots: 0.50 + 0.50 + 1.00 + 0.30 + 0.30 + 0.20 = 2.80.
- Panda3D: 0.50 + 0.25 + 1.25 + 0.20 + 0.40 + 0.10 = 2.70.
- UE5: 0.75 + 0.50 + 0.50 + 0.50 + 0.30 + 0.05 = 2.60.

Ranking: Gazebo and Isaac tie at 3.20; this tie is within the uncertainty of unverified scores. The laptop-performance column is the main swing factor and must be replaced by measurements.

Scores for integration, fidelity, graphics, and usability are judgments from limited evidence. Documented facts are limited to the sources cited.

## 8. Key findings

1. Isaac Sim's official minimum VRAM is 16 GB, and the 8 GB RTX 5070 Laptop is below it. Pegasus documents only Isaac 5.1.0, so 6.x compatibility is unverified by documentation.
2. Gazebo Harmonic LTS is supported until May 2029, but its Windows support is labelled experimental. Gazebo sensor docs were not reachable.
3. Project AirSim (IAMAI, MIT) now lists the sensor set this project needs (IMU, barometer, magnetometer, GPS, camera) and PX4 HITL, but it requires Unreal Engine (not installed) and gives no GPU numbers.

## 9. Unknowns

- Install sizes for Gazebo, Webots, MATLAB, Panda3D, UE5, and Project AirSim.
- Sensor references for Gazebo, Webots, and Isaac: all three pages returned 404 or no device list.
- Deterministic lockstep support for all candidates. Project AirSim's `step()` API exists, but determinism is not stated.
- Colosseum repo location and status.
- Samsung official GPU spec page (404).
- Webots and MATLAB release dates; MATLAB Windows statement and licensing cost.
- Asset licenses for all candidates.
- HIL details in the local `docs/HIL.md` were not read in this pass.
- Real laptop performance (coordinator to measure).

## 10. Sources (all accessed 2026-11-16)

- Isaac Sim requirements: https://docs.isaacsim.omniverse.nvidia.com/latest/installation/requirements.html
- Pegasus Simulator: https://github.com/PegasusSimulator/PegasusSimulator
- Samsung Galaxy Book6 Ultra (reviews): https://www.notebookcheck.net/Samsung-Galaxy-Book6-Ultra-Review-Impressive-multimedia-laptop-with-gorgeous-OLED-RTX-5070.1242686.0.html ; https://www.ubergizmo.com/2026/05/galaxy-book6-ultra/ ; https://www.mysmartprice.com/computer/samsung-galaxy-book6-ultra-np960ujh-xg3-laptop-msf1008006
- Samsung official page (404): https://www.samsung.com/us/computing/galaxy-book/galaxy-book6-ultra/
- Gazebo Harmonic Windows install: https://gazebosim.org/docs/harmonic/install_windows/
- Gazebo docs (empty): https://gazebosim.org/docs
- Gazebo sensors (404): https://gazebosim.org/api/sim/8/sensors.html
- Microsoft AirSim: https://github.com/microsoft/AirSim ; https://github.com/Microsoft/AirSim/releases
- Project AirSim (IAMAI): https://github.com/iamaisim/ProjectAirSim
- Colosseum (404): https://github.com/microsoft/Colosseum
- Flightmare: https://github.com/uzh-rpg/flightmare
- Webots: https://github.com/cyberbotics/webots ; sensor reference: https://cyberbotics.com/doc/reference/sensors
- Isaac IMU docs (404): https://docs.isaacsim.omniverse.nvidia.com/latest/sensors/isaacsim_sensors_imu.html
- MATLAB UAV Toolbox: https://www.mathworks.com/products/uav.html
- Parrot Sphinx system requirements: https://developer.parrot.com/docs/sphinx/system_requirements.html
- Zephyr vendor wiki: https://wiki.zephyr-sim.com/system-requirements ; reseller brochure: https://uavcoach.com/wp-content/uploads/2026/03/Zephyr-PDF.pdf
- Panda3D: https://www.panda3d.org/
- Unreal Engine hardware specs: https://dev.epicgames.com/documentation/en-us/unreal-engine/hardware-and-software-specifications-for-unreal-engine
- Liftoff (Steam): https://store.steampowered.com/app/410340/Liftoff
- Local project docs: `docs/FIRMWARE_SITL.md`, `docs/SENSORS.md` (repo paths, not URLs)
