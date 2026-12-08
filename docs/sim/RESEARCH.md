# Higher-fidelity multirotor physics for the Saarthi simulator: validation on real flight data, matched closed-loop evaluation and parameter sensitivity

Audience: reviewers of the simulator's physics claims, and engineers who will calibrate it against the real aircraft.

## Abstract

The Saarthi desktop simulator flies the real C flight firmware (software-in-the-loop) against a
1 kHz six-degree-of-freedom plant. We added an opt-in `realistic` physics profile:

* momentum/blade-element rotor inflow;
* rotor H-force (drag) with flapping moment;
* empirical vortex ring state (VRS);
* Dryden turbulence;
* battery and sensor thermal models.

We ask three questions.

**RQ1: Does the new force-model structure describe real quadrotor flight better?** On the public
NeuroBEM dataset (Bauersfeld et al., RSS 2021), on the authors' held-out flights, it reduces total
force RMSE from 1.257 N to 1.021 N. The paired difference is −0.236 N [95 % CI −0.457, −0.077], better
on 11 of 13 test segments. Above 10 m/s the reduction is 28 %. It does this with a physically
estimated blade loading, not a fitted one. A learned hybrid model (the authors' BEM+NN) remains
2.2× better, which bounds what first-principles terms alone achieve.

**RQ2: How much do the models change closed-loop missions?** In a matched 20-seed study, a 260 m
GNSS-aided circuit uses 8.5 % less energy [7.9, 9.1] % (Holm-adjusted p = 1.3·10⁻⁵), with no
measurable change in path tracking or landing accuracy. A manual throttle chop sinks 15 % faster and
has 2.2× rougher body rates inside the vortex ring. All 80 runs landed without damage.

**RQ3: Which unmeasured parameters matter?** A Morris screening (240 runs) ranks the following:

* energy use: mass, rotor figure of merit and motor efficiency;
* path tracking: parasite drag;
* peak tilt: inertia and motor time constant;
* VRS sink rate: thrust-to-weight margin.

This ranking gives a measurement order for the provisional airframe values.

## 1 System under study

| Part | Implementation |
|---|---|
| Plant | `simcore.vehicle`: RK4 6-DOF at 1 kHz, exact first-order rotor lag, ISA air, ground effect, contact, Thevenin battery |
| Flight software | the project's C firmware (`fc.c` + `fcm.c`) in-process via ctypes, fed only by modelled sensors |
| Sensors | 4 IMUs, 3 barometers, magnetometer, each with its own errors; GNSS receiver (10 Hz, 0.6 m σ, 80 ms latency) for the GNSS-aided scenarios |
| Fidelity profiles | `baseline` = validated plant (bit-identical to before this work); `realistic` = six added models ([FIDELITY.md](FIDELITY.md)) |

Aircraft parameters are PROVISIONAL estimates for a 3.3 kg Tarot 650-class quadrotor with 15-inch
props. No CAD, thrust-stand or flight-log data exists for it yet, which is why RQ1 validates model
*structure* on another vehicle and RQ3 quantifies what the unknown coefficients cost.

## 2 RQ1: validation of the force-model structure on real flights

### Data

NeuroBEM processed dataset: 247 flight segments of a 5-inch, three-blade racing quadrotor, recorded
with Vicon at 400 Hz with per-motor speeds, at up to 18 m/s. We use the authors' split
(`testset.txt`): 234 training and 13 test segments, decimated to 50 Hz. That gives 197,932 training
and 26,984 test samples.

The non-gravitational body force is f = m·a. The dataset's acceleration column is a specific force:
its median z-value is +g in hover, which is checked automatically. The authors' released
predictions satisfy `residual = 0.752 kg · a − prediction` exactly, on all axes. We therefore use
m = 0.752 kg so that every model, including theirs, is scored against the same target. The Readme's
corrected 0.772 kg rescales all forces by +2.7 %, and fitted coefficients absorb the scale.
Air density is taken as 1.17 kg/m³ (Zurich, ISA) and the propeller radius as 0.0635 m.

### Models

Each model is fitted by linear least squares on the training segments only.

| | Structure | Corresponds to |
|---|---|---|
| M0 | thrust c_T Σω², no drag | the classic simulator thrust law |
| M1 | M0 + constant linear and quadratic body drag | the `baseline` plant |
| M2 | rotor H-force −k_d(Σω)v_xy, axial damping −k_z(Σω)v_z, quadratic drag | the `rotor_drag` model |
| M3 | M2's horizontal terms; thrust c_T Σω_i²·τ(x_i, y_i) from momentum/blade-element inflow | the `realistic` plant structure |
| M3p | M3 with blade loading fixed at a physical estimate, σa/2 = 0.35 (3 blades × ~12 mm chord, low-Reynolds-number lift slope ≈ 4) | no inflow-shape fitting |
| NB | the authors' BEM + neural network predictions, as released | reference: a learned hybrid |

### Results (held-out test segments)

| Model | RMSE xy [N] | RMSE z [N] | RMSE total [N] [95 % CI] |
|---|---|---|---|
| M0 static thrust | 1.869 | 1.600 | 2.460 [1.744, 3.189] |
| M1 baseline structure | 0.654 | 1.074 | 1.257 [0.940, 1.593] |
| M2 rotor drag | 0.540 | 1.097 | 1.223 [0.917, 1.549] |
| M3 inflow, fitted | 0.540 | 0.895 | 1.045 [0.826, 1.258] |
| **M3p inflow, physical blade loading** | 0.540 | **0.867** | **1.021 [0.813, 1.217]** |
| NB (BEM + NN) | 0.253 | 0.383 | 0.459 [0.370, 0.549] |

The per-model confidence intervals are wide and overlap because test segments differ a lot in
difficulty. The relevant comparison is the **paired** difference on identical samples, with whole
segments resampled jointly:

| Comparison | Δ total RMSE [N] [95 % CI] | Segments where the first is better |
|---|---|---|
| M2 − M1 | −0.034 [−0.047, −0.021] | 12/13 |
| M3 − M1 | −0.212 [−0.374, −0.091] | 13/13 |
| **M3p − M1** | **−0.236 [−0.457, −0.077]** | 11/13 |
| M3p − M2 | −0.201 [−0.414, −0.053] | 10/13 |
| M3p − M3 | −0.024 [−0.084, +0.017] | 7/13 (no difference) |
| NB − M3p | −0.563 [−0.681, −0.424] | 13/13 |

Total-force RMSE by airspeed (N):

| | 0–5 m/s | 5–10 m/s | > 10 m/s |
|---|---|---|---|
| M1 baseline | 0.521 | 1.331 | 2.461 |
| M3p realistic | 0.519 | 1.210 | **1.760 (−28 %)** |
| NB | 0.277 | 0.553 | 0.723 |

**Identifiability.** The training error against blade loading has an interior minimum at
σa/2 = 0.169 (effective pitch 35° at 0.75R). It stays below M2's error (about 0.86 N in z) for
every σa/2 below about 0.45, which covers the physical estimate at 0.35 (pitch about 21°).
The fitted and physical variants do not differ on test data (p = 0.20). The improvement therefore
comes from the model structure, not from tuning one parameter.

**Interpretation.** Rotor drag that scales with rotor speed beats a constant body drag consistently
but by little. Momentum/blade-element inflow accounts for most of the gain, in the vertical force and
at high speed, where translational lift and the axial inflow of a tilted disc matter. About 0.56 N
of error remains that a learned residual captures and first-principles terms here do not:
rotor–rotor and rotor–body interaction, unsteady inflow, and blade flapping dynamics. The realistic
profile is therefore a better plant, not a complete one.

## 3 RQ2: matched closed-loop study

**Design.** Two scenarios are each flown with seeds 1–20 under both profiles (80 runs). The seed is
the paired unit. Per metric we report:

* the mean paired difference with a 95 % percentile-bootstrap CI (10,000 resamples);
* an exact two-sided sign-flip permutation test (all 2²⁰ sign patterns);
* the paired effect size d_z;
* a Holm–Bonferroni correction within each scenario's metric family.

We call an effect significant only when both the Holm-adjusted p < 0.05 and the CI excludes zero.

`realistic_route`: GNSS-aided OFFBOARD circuit at 15 m, 41 °C, 4 m/s westerly with shear.

| Metric | Baseline mean | Realistic − baseline [95 % CI] | d_z | p (Holm) |
|---|---|---|---|---|
| Energy used | 0.644 Ah | **−0.055 [−0.059, −0.051] Ah (−8.5 %)** | −5.8 | 1.3·10⁻⁵ |
| Path deviation RMS | 1.22 m | +0.05 [−0.05, +0.14] m | +0.2 | 0.79 |
| Final distance from home | 0.82 m | +0.03 [−0.06, +0.12] m | +0.1 | 0.79 |
| Peak tilt | 33.6° | −0.8 [−1.2, −0.3]° | −0.8 | 0.012 |
| Peak descent rate | 1.43 m/s | +0.08 [+0.04, +0.11] m/s | +0.9 | 0.002 |
| Landed and disarmed / damage events | 20/20, 0 | 20/20, 0 | | |

`vrs_throttle_chop`: GNSS-aided POS_HOLD at 40 m, a manual 2.5 s throttle chop, recovery, managed
descent, landing.

| Metric | Baseline mean | Realistic − baseline [95 % CI] | d_z | p (Holm) |
|---|---|---|---|---|
| Peak sink rate | 4.79 m/s | **+0.73 [+0.66, +0.79] m/s (+15 %)** | +4.8 | 1.7·10⁻⁵ |
| Body-rate RMS in the manual segment | 0.068 rad/s | **+0.083 [+0.074, +0.092] rad/s (+122 %)** | +4.0 | 1.7·10⁻⁵ |
| Vortex ring entries | 0 | +1 in every seed (the chop only) | | 1.7·10⁻⁵ |
| Energy used | 0.281 Ah | +0.005 [+0.005, +0.006] Ah (+1.8 %) | +4.0 | 1.7·10⁻⁵ |
| Landed and disarmed / damage events | 20/20, 0 | 20/20, 0 | | |

**Interpretation.** Translational lift makes cruise about 8.5 % cheaper, so endurance estimates from
the baseline plant are conservative by that margin on this route. The firmware's tracking, estimation
and landing are robust to the added physics. Its managed descent limit (1.2 m/s, 0.22 v_h) keeps
normal flight out of VRS, while a manual chop enters it in every seed. Those runs sink faster and
oscillate more, but recovery succeeds because the provisional airframe has a thrust-to-weight ratio
of about 2.6.

## 4 RQ3: global sensitivity to the provisional parameters

**Design.** This is a Morris elementary-effects screening (Morris 1991; μ* of Campolongo et al. 2007)
of 11 plant parameters over their stated uncertainty, with 10 trajectories (120 runs) per scenario.
The *true* plant is perturbed while the firmware keeps the nominal parameters, as a real controller
tuned on an imperfect model would. Every run shares one seed (common random numbers), so differences
come from the parameters alone.

The torque coefficient is parameterised through the rotor **figure of merit**, FM = C_T^1.5/(√2 C_Q),
range 0.50–0.72. The plant's own physics check rejected a first design that varied k_T and k_Q
independently: one sampled combination implied FM = 0.94, above the ideal 1/κ = 0.87.

Ranges:

| Factor | Range | Factor | Range |
|---|---|---|---|
| mass | 2.9–3.7 kg | parasite drag | ×0.5–1.5 |
| inertia | ×0.7–1.3 | rotor-drag coefficient | 1.2–3.7·10⁻⁴ |
| thrust coefficient | ×0.85–1.15 | blade solidity | 0.07–0.13 |
| figure of merit | 0.50–0.72 | battery R0 | ×0.6–1.6 |
| motor time constant | ×0.6–1.6 | VRS mean loss | 0.10–0.40 |
| motor efficiency | 0.70–0.85 | | |

Top factors by full-range effect, μ*·(high − low), with the direction of the effect:

| Output (observed range over all runs) | 1st | 2nd | 3rd |
|---|---|---|---|
| Route energy (0.45–0.95 Ah) | mass +0.23 Ah | figure of merit −0.22 Ah | motor efficiency −0.12 Ah |
| Path deviation (1.1–2.9 m) | parasite drag +0.81 m | thrust coeff. −0.26 m | rotor-drag coeff. +0.24 m |
| Peak tilt (24.7–40.6°) | inertia +3.9° | motor time constant +3.1° | thrust coeff. +2.3° |
| Minimum battery voltage | mass −0.26 V | figure of merit +0.25 V | battery R0 −0.24 V |
| VRS peak sink (1.6–7.7 m/s) | mass +2.8 m/s | thrust coeff. −1.9 m/s | VRS loss +1.2 m/s |
| VRS body-rate RMS | mass +0.12 | thrust coeff. −0.11 | VRS loss +0.08 rad/s |

All 240 runs ended without damage events. One VRS run, at the lightest and most over-powered corner
of the space (2.9 kg, k_T ×1.15), was still in a normal LAND descent 0.2 m from home when the fixed
75 s window ended. That is a mission-timing artifact, not a failure.

The signs are physical. A larger true thrust coefficient increases peak tilt because the firmware's
mixer assumes the nominal value, which raises the effective loop gain.

**Measurement plan implied.** In order of what they explain:

1. Weigh the aircraft (mass).
2. Run a thrust-stand test recording thrust, torque and electrical power (k_T, figure of merit, motor efficiency).
3. Run a bifilar-pendulum inertia test and motor step-response test (inertia, time constant).
4. Do a coast-down or tow drag test (parasite and rotor drag).
5. Pulse-test the battery (R0).

VRS coefficients matter only for manual descents.

## 5 Verification

* `baseline` is bit-identical to the pre-change plant. Closed-loop trace fingerprints match in calm,
  gusty and hot conditions.
* `tests/simcore/test_fidelity.py` has 70 tests covering the physics models:
  * the closed-form climb slope;
  * Dryden variance and spectral shape;
  * battery steady state;
  * VRS band;
  * deterministic closed-loop flight.
* `tests/research/test_research.py` has 14 tests:
  * exact permutation p-values and Holm against hand calculations;
  * Morris recovering known effects of an analytic function;
  * the vectorised inflow solver matching the scalar one;
  * coefficient recovery from synthetic flights;
  * the paired segment bootstrap;
  * the physical-validity guarantee of the figure-of-merit parameterisation;
  * campaign determinism.
* The whole pure test suite passes: 885 passed, 11 skipped (the same 11 that skipped before this work),
  0 failed, in 167 s,
  with Isaac's bundled torch on `PYTHONPATH`.

## 6 Threats to validity and limitations

* **Different vehicle in RQ1.** NeuroBEM is a 0.75 kg, 5-inch racing quadrotor; Saarthi is a 3.3 kg,
  15-inch 650-class aircraft. The validation supports the nondimensional model structure. It does
  not support Saarthi's coefficients, which stay PROVISIONAL until measured.
* **Force-only validation.** Torques were not validated. Hub velocities in the identification use the
  centre-of-mass velocity, because NeuroBEM's arm geometry is not given in the text we could read;
  the simulator itself includes ω × r.
* **Uniform-inflow blade-element theory** with an empirical VRS layer. Non-uniform and dynamic inflow
  and rotor–rotor interaction are absent, and the learned-hybrid gap (0.56 N) measures what that omits.
* **RQ2 and RQ3 are simulator-internal.** They show what the added physics changes, not that the real
  aircraft behaves this way. External validity needs flight logs of the actual aircraft.
* **Scope of the closed-loop study.** Two scenarios and one airframe. The effects are large relative to
  their CIs, but generalising to other missions needs more scenarios.
* **Morris is a screening method.** It ranks factors and flags interaction (σ), but does not
  apportion variance. A Sobol analysis would, at roughly 10× the runs.
* **Provenance.** Results were produced on an uncommitted working tree on top of `2bd14e3`
  (recorded as `dirty: true` in each study's `results.json`). Commit before re-running to bind
  results to code.

## 7 Reproducing

Software used: Python 3.12.13 and NumPy 2.2.6 (`.venv-sim`), on Windows 11 with a 16-core laptop CPU.
Each study writes `results.json`, `results.md` and its figures under the ignored `logs/research/`.

| Step | Command | Time |
|---|---|---|
| Download data (not redistributed) | from https://rpg.ifi.uzh.ch/NeuroBEM.html into `external/datasets/neurobem/`: `processed_data.zip` (SHA-256 `a3e2e83d…2b36a8`), `testset.txt`, optionally `predictions.tar.xz` (`83101701…a093`), with its 13 test files extracted to `predictions/bem+nn/` | |
| RQ1 | `.venv-sim\Scripts\python.exe scripts\validate_neurobem.py` | ~1–6 min |
| RQ2 | `.venv-sim\Scripts\python.exe scripts\fidelity_study.py --seeds 20` | ~3 min, 14 workers |
| RQ3 | `.venv-sim\Scripts\python.exe scripts\sensitivity_study.py --scenario realistic_route` and `--scenario vrs_throttle_chop` | several minutes each, 14 workers |
| Tests | `.venv-sim\Scripts\python.exe -m pytest -q tests\simcore tests\research` | ~2 min |

Seeds:

* study seeds 1–20;
* Morris design seed 11, simulation seed 1;
* bootstrap seeds fixed in code.

Identical inputs give identical results on the same machine and Python build.

## References

* L. Bauersfeld, E. Kaufmann, A. Loquercio, D. Scaramuzza. NeuroBEM: Hybrid Aerodynamic Quadrotor Modeling. RSS 2021. Dataset: https://rpg.ifi.uzh.ch/NeuroBEM.html
* J. G. Leishman. *Principles of Helicopter Aerodynamics*, 2nd ed. Cambridge University Press, 2006.
* P. Martin, E. Salaün. The true role of accelerometer feedback in quadrotor control. ICRA 2010.
* M. Faessler, A. Franchi, D. Scaramuzza. Differential flatness of quadrotor dynamics subject to rotor drag. IEEE RA-L, 2018.
* MIL-F-8785C, Flying Qualities of Piloted Airplanes, 1980; MIL-HDBK-1797, 1997.
* M. D. Morris. Factorial sampling plans for preliminary computational experiments. *Technometrics* 33(2), 1991.
* F. Campolongo, J. Cariboni, A. Saltelli. An effective screening design for sensitivity analysis of large models. *Environmental Modelling & Software* 22, 2007.
* S. Holm. A simple sequentially rejective multiple test procedure. *Scandinavian Journal of Statistics* 6, 1979.
* B. Phipson, G. K. Smyth. Permutation p-values should never be zero. *Statistical Applications in Genetics and Molecular Biology* 9, 2010.
