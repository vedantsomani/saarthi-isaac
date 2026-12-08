# Physics fidelity profiles

Audience: engineers extending the simulator, and reviewers who need to know which physics a result used.

The desktop simulator has two physics-fidelity profiles:

| Profile | What it is | Use it for |
|---|---|---|
| `baseline` (default) | The validated plant. Every retained result in [VALIDATION.md](VALIDATION.md) used it. | Acceptance runs, regression evidence, the professor demo |
| `realistic` | `baseline` plus six higher-fidelity models (below), all with **PROVISIONAL** coefficients | Studying how the firmware copes with less idealised physics; training and demonstration |

`baseline` is bit-identical to the plant before profiles existed. Closed-loop trace fingerprints
(calm, gusty and `noida_summer_afternoon`, seed 3, 6 s) were recorded before the change and match
after it. Every profile is seeded and deterministic: same seed, configuration and command sequence
give identical traces (`test_firmware_flies_alt_hold_in_realistic_gusty_air_deterministically`).

## Selecting a profile

| Where | How |
|---|---|
| Scenario YAML | `fidelity: realistic`, or a flag mapping such as `fidelity: {profile: realistic, dryden_turbulence: false}` |
| Headless runner | `scripts\sim_run.py <scenario.yaml> --fidelity realistic` |
| Desktop GUI | Quick Start → **Physics fidelity**, or `scripts\saarthi_sim.bat --autostart --fidelity realistic` |
| Unreal view | `scripts\saarthi_unreal.bat --fidelity realistic` (also applies with `--physics chaos`) |
| Python | `SimConfig(fidelity="realistic")` |
| Side-by-side comparison | `scripts\fidelity_compare.bat [scenario.yaml]` (default `realistic_route.yaml`) |

Individual flags: `rotor_inflow`, `rotor_drag`, `vortex_ring` (requires `rotor_inflow`),
`dryden_turbulence`, `battery_thermal`, `sensor_warmup`. Unknown flags or profile names are rejected.

New trace columns (present in every profile): `batt_temp_c` (NaN when the thermal model is off),
`thrust_ratio_mean` (1.0 without inflow) and `vrs_severity` (0.0 without VRS). New events:
`vortex_ring_state`, `vortex_ring_exit`, `battery_hot` (60 °C), `battery_overtemperature` (70 °C).

## The models

### 1. Rotor inflow: momentum + blade-element thrust (`rotor_inflow`)

Code: `src/saarthi/simcore/rotor_aero.py`. Baseline thrust is `k_T (rho/rho0) Omega^2`, whatever the
airflow through the rotor. Real rotors make less thrust when air comes through them faster (climb,
or a forward-tilted disc in cruise) and more in edgewise flight (translational lift). Per rotor,
with everything normalised by the static induced velocity `v_h = Omega R lambda0`:

* blade element (uniform inflow): `tau = (theta3 (1 + 1.5 lambda0^2 y^2) - lambda0 (x + w)/2) / (theta3 - lambda0/2)`
* Glauert momentum: `w sqrt(y^2 + (x + w)^2) = tau`

Here `x` is the axial air speed (climb positive), `y` the in-plane speed, `w` the induced velocity
and `tau` the thrust ratio. Blade pitch `theta` is derived so that static hover reproduces `k_T` exactly.
The pair is solved per rotor per step by Newton's method from the previous solution (about 3 µs per solve).
A bracketed fallback covers the non-monotone descent branch. Torque uses the matching
induced + climb + profile power split, so shaft power and battery current follow.

On the provisional 15-inch rotor (`v_h` = 5.4 m/s at hover):

| Condition at hover rotor speed | Thrust ratio | Torque ratio |
|---|---|---|
| Static hover | 1.000 | 1.000 |
| 2.7 m/s climb | 0.826 | 0.952 |
| 1.2 m/s descent (firmware limit) | 1.066 | 1.013 |
| 5.4 m/s edgewise | 1.141 | 0.998 |
| 10 m/s edgewise | 1.348 | 0.973 |

The climb slope (−0.31 per `v_h` at hover, about 1.9 N/(m/s) for the aircraft) matches the closed form
`-c2/(2 + c2)` (tested) and is in line with propeller `C_T(J)` slopes for this pitch/diameter class.
The derived figure of merit is 0.61. When this model is on, the fixed vertical "rotor drag" of
0.60 N/(m/s) is removed because the inflow model now produces the axial damping, about three times larger.

### 2. Rotor H-force and blade flapping (`rotor_drag`)

The baseline's horizontal `linear_drag_body` (0.35 N/(m/s), labelled "rotor (induced) drag")
is a constant, so it acts even with the rotors stopped. The model replaces it with the rotor-drag form
`F = -k (rho/rho0) Omega u_inplane` at each hub (Martin & Salaün 2010; Faessler et al. 2018).
`k` defaults to `0.35 / (4 Omega_hover)`, so at hover rotor speed and sea-level density the force
equals the old constant (tested). Because the force acts at the hub, 6 cm above the centre of mass,
forward flight produces the nose-up flapping moment that the firmware's attitude loop has to reject (tested).

### 3. Vortex ring state (`vortex_ring`)

Momentum theory is invalid in the descent band where the rotor sinks into its own wake. The model
is empirical. Severity is a smooth bump between descent rates of 0.25 and 1.8 `v_h` (peak 1.0 near
1 `v_h`), decaying with edgewise speed (1/e at 0.7 `v_h`). Thrust loses `0.25 × severity` of
its momentum-theory value and gains an independent low-frequency fluctuation per rotor
(σ = `0.12 × severity`, τ = 0.2 s). Independent fluctuation produces the uncommanded roll/pitch
wobble pilots report in VRS.

The firmware's managed descent limit (`VZ_DN_MAX` 1.2 m/s, about 0.22 `v_h`) keeps ALT_HOLD, POS_HOLD,
OFFBOARD and LAND below the onset of 1.35 m/s. Only a manual STABILIZE throttle chop reaches VRS; see
`configs/sim/scenarios/vrs_throttle_chop.yaml`. All band edges and magnitudes are PROVISIONAL
engineering values (`rotor_aero.vortex_ring` in the aircraft YAML), not measurements.

### 4. Dryden turbulence (`dryden_turbulence`)

Code: `src/saarthi/simcore/turbulence.py`. This replaces the per-axis first-order Gauss-Markov gust
with the MIL-F-8785C low-altitude Dryden model (equivalently MIL-HDBK-1797 with its halved
lateral/vertical scale convention):

* longitudinal first-order spectrum; lateral and vertical second-order `(1 + sqrt3 L s/V)/(1 + L s/V)^2`
* scale lengths `L_w = h` and `L_u = L_v = h/(0.177 + 0.000823 h)^1.2` (h in ft), so turbulence near the
  ground is faster and smaller-scale
* horizontal intensity `sigma_u = sigma_w / (0.177 + 0.000823 h)^0.4`, relative to the 20 ft reference
* frozen turbulence advected at the aircraft's air-relative speed

Each preset's authored gust sigmas are treated as the intensities at 20 ft. A preset with mean wind but
no authored sigma gets the MIL default `sigma_w = 0.1 W20`. Shear then scales only the mean wind,
because the intensity is already height-dependent. Height is floored at 1 m and speed at 1 m/s.

The realisation is exact for the first-order part, and the variance normalisation is analytic
(see the module docstring). Measured over six seeds: standard deviation within 2.5 % of target;
correlation at one time constant 0.35–0.38 (longitudinal, theory 0.368) and 0.16–0.20 (lateral,
theory 0.184).

### 5. Battery thermal (`battery_thermal`)

Code: `src/saarthi/simcore/battery.py`. One lumped pack temperature,
`m c dT/dt = I^2 R0 + v_rc^2/R1 - hA (T - T_amb)`, starting at the preset's ambient temperature.
Resistance follows `R(T) = R_ref exp(0.022 (25 - T))`. A pack at 0 °C therefore sags 1.73× as much
as one at 25 °C (tested), and reaches the cutoff voltage earlier. The cold-capacity loss emerges
from the resistance; it is not added separately. Parameters (1.35 kg, 1000 J/(kg K), hA = 1.6 W/K,
time constant about 14 min) are PROVISIONAL and live in `battery.thermal` of the aircraft YAML.

### 6. Sensor warm-up (`sensor_warmup`)

In the baseline each IMU and barometer die sits at its operating temperature from t = 0. With
warm-up, the die starts at ambient and settles with τ = 120 s (`board_thermal.warmup_tau_s`).
The BMI088 heater runs 4× faster. The existing temperature coefficients then produce the
post-power-on gyro/accelerometer bias drift and slow barometric altitude drift that real boards show.

## Measured effect on whole missions

Matched 20-seed study (`scripts\fidelity_study.py --seeds 20`): every seed is flown under both profiles
with the same mission, firmware and sensors. Cells give the mean paired difference (realistic − baseline)
with its 95 % bootstrap CI. `*` marks Holm-adjusted p < 0.05 (exact sign-flip test) with a CI that
excludes zero. Full method, every metric and provenance: [RESEARCH.md](RESEARCH.md).

**`realistic_route`**: GNSS-aided 260 m OFFBOARD circuit at 15 m in the 41 °C, 4 m/s Noida summer preset.

| Metric | baseline mean | realistic − baseline [95 % CI] |
|---|---|---|
| Energy used | 0.644 Ah | **−0.055 Ah [−0.059, −0.051], −8.5 %** * |
| Path deviation from the commanded legs (RMS) | 1.22 m | +0.05 m [−0.05, +0.14], n.s. |
| Final distance from home | 0.82 m | +0.03 m [−0.06, +0.12], n.s. |
| Peak descent rate (managed descent) | 1.43 m/s | +0.08 m/s [+0.04, +0.11] * |
| Landed and disarmed / damage events | 20/20, 0 | 20/20, 0 |

Cruise is cheaper because translational lift lets the rotors turn slower. Averaged over a cruise leg the
thrust ratio is close to 1, because the forward-tilted disc's axial inflow almost cancels the edgewise
gain; the saving comes from the lower rotor speed and torque. Tracking and landing accuracy do not
change measurably. The slightly faster managed descent is the loss of the fixed vertical drag that the
baseline added.

**`vrs_throttle_chop`**: GNSS-aided POS_HOLD at 40 m, manual throttle chop for 2.5 s, recovery, managed
descent, landing.

| Metric | baseline mean | realistic − baseline [95 % CI] |
|---|---|---|
| Peak sink rate | 4.79 m/s | **+0.73 m/s [+0.66, +0.79], +15 %** * |
| Body-rate RMS in the manual segment | 0.068 rad/s | **+0.083 rad/s [+0.074, +0.092], +122 %** * |
| Vortex ring entries | 0 | +1 in every seed (the chop only; the managed descent stays out) * |
| Energy used | 0.281 Ah | +0.005 Ah [+0.005, +0.006], +1.8 % * |
| Landed and disarmed / damage events | 20/20, 0 | 20/20, 0 |

Inside the ring, the independent per-rotor thrust fluctuation more than doubles the body-rate roughness.
The firmware still arrests the sink in about 0.5 s, because the provisional airframe has a
thrust-to-weight ratio of about 2.6. The sensitivity study shows that peak sink depends most on that
margin (mass, thrust coefficient). The firmware's own descent limits keep managed flight out of VRS.
Rotors below 60 rad/s (half the armed idle, about 0.2 N of thrust) use the static law, because inflow
ratios normalised by their tiny induced velocity are meaningless.

## Cost

With every model enabled, the closed-loop real-time factor is 8–17 % lower than baseline on this
laptop (paired runs: 0.92× on `realistic_route`, 0.85× on `vrs_throttle_chop`, about 0.83× on a 6 s
ALT_HOLD hover). Absolute real-time factors varied between sessions (1.8× to 5.7× for the same
scenario) with machine load and power state. Rotor inflow and rotor drag account for most of the
extra cost; sensors remain the largest single cost in the step.

## Still not modelled

Non-uniform and dynamic inflow (time constant about 10 ms here), rotor-rotor and rotor-frame wake
interaction, blade stall and compressibility, the flapping hub-stiffness moment, motor/ESC heating,
battery temperature gradients and airflow-dependent cooling, OCV temperature dependence, and building
wakes. Every coefficient above is a provisional estimate. Thrust-stand data (`C_T`, `C_Q` versus
advance ratio), a descent-rate sweep and pack temperature logs would replace them; see the missing
inputs in [PROJECT_STATE.md](PROJECT_STATE.md).

## Verification

`tests/simcore/test_fidelity.py` (70 tests, about 13 s, no GPU):

* profile parsing; baseline leaves every model off; realistic wires every model without mutating shared presets
* hover exactness and the closed-form climb slope
* translational-lift power saving
* solver robustness over the envelope from −4 to 8 `v_h` axial and 0 to 4 `v_h` edgewise
* VRS band; rotor-drag equivalence and rotor-speed scaling; flapping moment sign
* Dryden scale formulas, variance and spectral shape; shear acts on the mean only
* battery steady state against the analytic value; cold sag ratio; over-temperature events
* sensor warm-up curves
* deterministic closed-loop ALT_HOLD in gusty air with the real firmware
* shipped scenarios load; the Chaos backend runs the same rotor model
