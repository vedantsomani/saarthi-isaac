# PRAHARI implementation status

This is the authoritative phase gate for PRAHARI v1.0. A phase is `VERIFIED` only
when its required code executes and the recorded evidence covers the phase's full
acceptance scope. Generated logs remain ignored by Git unless explicitly curated.

## Phase 0 — v0.1 regression

- **STATUS:** VERIFIED
- **FILES:** Existing v0.1 source, tests, launchers, and ignored run artifacts under `logs/`.
- **COMMANDS:** `scripts\check_environment.bat`; bundled-Python pure pytest command; standalone `scripts\smoke_test.py --viz none`; standalone `scripts\run_demo.py --viz none --run-id prahari_v01_regression`.
- **TESTS:** 16 pure tests passed, 1 Isaac-marked test deselected; smoke returned `SMOKE_PASS`; full mission returned exit code 0.
- **MEASUREMENTS:** Isaac Sim `6.0.1-rc.7`; Isaac Lab packages detected; Python 3.12.13; Torch 2.10.0+cu128; RTX 5070 Laptop GPU; mission `COMPLETE` in 26.2 simulated seconds and 1,310 steps; 206.12 steps/s; 4.12× real time; 2,224 MiB GPU memory at summary capture.
- **FAILURES:** The first sandboxed full-mission attempt could not write Kit user configuration/log locations and produced no mission artifacts despite the shell returning zero.
- **FIXES:** Re-ran the identical mission outside the workspace sandbox so Kit could use its required per-user paths; required summary and transitions were then produced and inspected.
- **COMMIT:** Verified commit `92a4d919bda127016ee680d81cea4366b0024755`; annotated tag `saarthi-v0.1-verified`; development branch `prahari-v1`.
- **REMAINING:** None for the v0.1 gate. Historical ignored logs are supporting local evidence, not versioned research results.

## Phase 1 — project architecture and reproducibility foundation

- **STATUS:** VERIFIED
- **FILES:** `docs/PRAHARI_STATUS.md`; `docs/REPRODUCIBILITY.md`; updated `README.md`, `docs/ARCHITECTURE.md`, and `docs/ENVIRONMENT.md`; `.codex/config.toml`; `.codex/agents/*.toml`; `src/saarthi/reproducibility/`; `tests/test_reproducibility.py`; `scripts/run_v01_regression.bat`; manifest integration in `scripts/run_demo.py`.
- **COMMANDS:** `scripts\run_v01_regression.bat pure`; `scripts\run_v01_regression.bat mission --run-id prahari_phase1_manifest`; bundled-Python `py_compile`; bundled-Python `tomllib` parse; strict `load_manifest` readback.
- **TESTS:** 53 pure tests passed with 1 Isaac-marked test deselected; 37 focused reproducibility tests cover canonical hashing, strict immutable schema validation, denial schedules, safe run IDs, atomic writes, strict loading, and file/checkpoint hashing; all four project-local TOML files parsed; updated mission integration returned exit code 0.
- **MEASUREMENTS:** Integration reached `COMPLETE` in 26.2 simulated seconds and 1,310 steps with three waypoints, one avoidance cycle, zero collisions, 95.78 steps/s, 1.92× real time, and 2,224 MiB GPU memory at summary capture. Strict readback confirmed the real commit, dirty flag, runtime versions, seed, algorithm/scenario/world, outcome, and sensor/weather/shield hashes.
- **FAILURES:** The first new launcher invocation forwarded the stage token `mission` to `run_demo.py` because Windows batch `%*` retains original arguments after `shift`; argparse rejected it before Kit launch.
- **FIXES:** The launcher now forwards only arguments 2–9 to smoke/mission stages. The identical mission then completed and produced a valid atomic manifest. The older environment document's repository state and NumPy/psutil versions were also corrected.
- **COMMIT:** Milestone subject `prahari: add reproducibility framework` (this phase record is part of that commit; use `git log` for its non-self-referential hash).
- **REMAINING:** None for the Phase 1 gate. Full experiment-directory orchestration and aggregation remain Phase 12 work.

## Phase 2 — generic automata engine

- **STATUS:** VERIFIED
- **FILES:** `src/saarthi/automata/{machine,dfa,nfa,mealy,constructions,minimization,product,equivalence,counterexample,monitor,safety_game}.py`; public package exports; `tests/automata/`; updated `docs/AUTOMATA.md`.
- **COMMANDS:** Bundled-Python `pytest -q tests\automata`; full `scripts\run_v01_regression.bat pure`; bundled-Python `compileall`.
- **TESTS:** 56 focused automata tests passed. Coverage includes DFA/NFA, epsilon cycles and final-symbol closure, subset construction, reachability/unreachability/dead states, totalization, complement/union/intersection/product, minimization, equivalence, shortest counterexamples, Mealy outputs, serialization/custom codecs, monitor behavior, safety-game fixed points/cascades, deterministic seeded property matrices, and cross-process hash-seed ordering.
- **MEASUREMENTS:** Focused suite completed in 0.36 s. Seeded checks covered 40 paired random DFAs and 50 random epsilon-NFAs over every word through length four; an independent read-only review additionally exhaustively checked all 324 two-state/two-symbol partial DFAs through length four.
- **FAILURES:** Independent review found no core language/fixed-point error but found codec collisions, epsilon-null ambiguity, lack of default JSON closure for tuple/frozenset constructed states, hash-seed-sensitive fallback ordering, and constructor/deserializer disagreement for non-boolean `require_total`.
- **FIXES:** Serialization now rejects non-injective codecs and epsilon collisions; the default tagged codec round-trips product/subset/minimized/dead states; structural ordering covers tuple/frozenset/bytes/enums/dataclasses; safety policies use the same stable key; DFA/Mealy require exact booleans. Reviewer-requested regression tests were added.
- **COMMIT:** Milestone subject `prahari: add generic automata engine` (use `git log` for the commit hash).
- **REMAINING:** None for the generic Phase 2 gate. PRAHARI property-specific monitors and bounded navigation-intent shielding remain Phase 3.

## Phase 3 — safety monitors and runtime shield

- **STATUS:** VERIFIED
- **FILES:** `configs/shield/default.yaml`; `src/saarthi/shield/`; `tests/shield/`; `scripts/run_counterexample_demo.py`; bundled-Python launcher `scripts/run_counterexample_demo.bat`; `docs/SAFETY_PROPERTIES.md`; `docs/SHIELD.md`; updated README.
- **COMMANDS:** Bundled-Python `pytest -q tests\shield`; `scripts\run_v01_regression.bat pure`; `scripts\run_counterexample_demo.bat --output-dir logs\phase3_counterexample`; bundled-Python `compileall`; `git diff --check`; independent read-only semantic review and targeted probes.
- **TESTS:** 46 focused tests passed and the complete pure gate passed 155 tests with 1 Isaac-marked test deselected. Coverage includes every P1–P8 trigger/boundary, temporal memory, swept collision segments, ground LAND/DISARMED lifecycle, invalid/satisfiable mode tables, PASS/MODIFY/OVERRIDE/FAILSAFE, residual violations, audit-complete replay, metrics/CSV schemas, artifact naming, causal timestamps, matched hashes/traces, and repeatability.
- **MEASUREMENTS:** The final paired trace used seed `20260820`, 20 actions at 0.1 s, and matching scenario/exogenous/policy/config hashes. Unshielded execution produced 13 P6-violating action steps and 4 collision samples; shielded execution produced 0 residual violation steps, 0 collision samples, and 20 deterministic HOLD overrides. The final observed shield latency was 52.19 µs mean and 162.9 µs maximum on this host; timing is measured, not deterministic.
- **FAILURES:** Initial review found that point-only P6 sampling could tunnel through a sphere, the altitude/mode relation had no safe ground-terminal DISARMED state, telemetry rows were shifted by one interval, custom mode tables could make P7/P8 mutually unsatisfiable, intervention rows omitted replay-critical context, declared hashes could drift from executed traces, and whitespace landing states were accepted.
- **FIXES:** P6 now uses analytic swept segment–sphere intersection; ground lifecycle and DISARMED/P4/mode semantics are explicit; every mode must permit FAILSAFE; action rows use their pre-action context plus a terminal sample; records include complete P1–P8 context, temporal memory, interval, and configuration; execution is scenario-derived with realized trace hashes; state names are stripped for validation. Independent re-review reproduced each fix and found no remaining correctness defect in scope.
- **COMMIT:** Milestone subject `prahari: implement runtime safety shield` (use `git log` for the commit hash).
- **REMAINING:** None for the documented Phase 3 finite abstraction. Sensor-derived obstacle/context inputs and physical closed-loop shield evaluation remain later phases; this gate makes no PhysX or unknown-obstacle guarantee.

## Phase 4 — sensor simulation

- **STATUS:** VERIFIED
- **FILES:** `src/saarthi/sensors/{models,bus,config}.py`; package exports while preserving `obstacle_detector.py`; `configs/sensors/default.yaml`; `tests/sensors/`; existing obstacle-detector compatibility test; `docs/SENSORS.md`; updated README.
- **COMMANDS:** Bundled-Python `pytest -q tests\sensors tests\test_obstacle_detector.py`; `scripts\run_v01_regression.bat pure`; bundled-Python `compileall`; deterministic 10 s/200 Hz producer benchmark; `git diff --check`; independent read-only semantic review plus two targeted re-reviews.
- **TESTS:** The original gate passed 45 focused sensor/compatibility tests and 198 complete pure tests with 1 Isaac-marked test deselected. A Phase 5 trust-boundary regression increased focused sensor/compatibility coverage to 46 tests. Phase 6 extended the shared GNSS contract with payload-free `RECOVERING`. Coverage includes finite immutable messages, ENU/body rotation, stationary/free-fall IMU sign, scale-safe non-unit quaternions, seeded noise and bias walks, reset/reseed, stream independence, common-random-number dropout recovery, flow altitude/texture/motion quality, range clipping/invalidity, GNSS AVAILABLE/DEGRADED/DENIED/RECOVERING with no unavailable payload, half-open/overlapping schedules, O(1) rate gating through extreme gaps/rates, stable exact-causal latency delivery, strict nested/duplicate-YAML validation, and preserved v0.1 detector behavior.
- **MEASUREMENTS:** A 10 s synthetic trace at 200 truth updates/s produced the expected 1,001 IMU, 1,001 flow, 501 range, and 101 GNSS messages, drained with zero pending samples. The pure run processed 2,001 truth updates in 0.04535 s (about 44,124 updates/s on this host). This is software throughput, not sensor hardware timing.
- **FAILURES:** Initial audit found sub-period timestamp regressions were not rejected, range noise could escape reportable bounds, late bus publication could violate causality, and suite reseed reset semantics were inconsistent. Independent review then found dropout shifted post-fault random streams, skipped-rate advancement was linear and could stall at floating-point extremes, public delivered samples allowed antedating, nested config errors were uneven, duplicate YAML keys passed silently, and source wording combined independent ToF maxima. A final Phase 4 probe found absolute tolerance could duplicate unchanged timestamps at extreme configured rates. Phase 5 integration review additionally found that invalid IMU/GNSS constructors permitted one partial numeric payload and that quaternion normalization could overflow for large finite scales.
- **FIXES:** All sensor paths now validate monotonic truth, advance deadlines arithmetically with ULP-scaled comparisons, consume hidden draws during invalid/dropout acquisitions, preserve independent seeded streams, bound range output, enforce exact acquisition/delivery causality, retain explicit reseeds, and reject malformed/duplicate config and every partial invalid payload. Quaternion validation/normalization uses `math.hypot`. Provenance separates hardware identity/guidance from research choices and explicitly labels the 4 m/50 Hz ToF combination and flow validity interval as abstractions. Final independent review found every reported defect resolved.
- **COMMIT:** Milestone subject `prahari: add deterministic sensor simulation` (use `git log` for the commit hash).
- **REMAINING:** None for the Phase 4 pure measurement boundary. Isaac truth adapters, physical scene queries, rendered/raw optical flow, GNSS RF/multipath, and hardware calibration are explicitly outside this gate; the preserved v0.1 geometric detector remains baseline-only.

## Phase 5 — belief estimator

- **STATUS:** VERIFIED
- **FILES:** `configs/estimator/default.yaml`; `src/saarthi/estimation/{models,config,estimator,metrics}.py`; package exports; `tests/estimation/test_belief_estimator.py`; `docs/ESTIMATION.md`; updated architecture, README, Phase 4 boundary validation, and status evidence.
- **COMMANDS:** Bundled-Python `pytest -q tests\estimation`; bundled-Python `pytest -q tests\sensors tests\estimation tests\test_obstacle_detector.py`; bundled-Python `pytest -q tests -m 'not isaacsim'`; bundled-Python `compileall`; deterministic 60 s/100 Hz Phase 4-to-5 stream benchmark; `git diff --check`; independent read-only semantic review and adversarial probes.
- **TESTS:** 35 focused estimator tests passed; 81 combined sensor/estimator/obstacle-compatibility tests passed; the complete pure gate passed 234 tests with 1 Isaac-marked test deselected. Coverage includes analytic kinematics/Q growth, Joseph updates and PSD covariance stress, causal IMU holds, GNSS denial/restoration/degradation, tilted body-plane flow observations, flat-ground range, quality weighting, innovation gates, exact fixed-lag/tie ordering, over-lag discard, replay/reset, shield health, strict YAML/config/message validation, atomic extreme-input failures, scale-safe quaternions/RMSE, deterministic SVG data, and a real Phase 4 message-stream replay.
- **MEASUREMENTS:** A deterministic stationary 60 s trace at 100 truth updates/s processed 6,001 truth updates and 15,600 delayed deliveries in 2.157371 s (about 2,781.6 truth updates/s on this host). It executed 5,999 prediction intervals, 18,000 accepted scalar updates, 100 GNSS-denial dropouts, zero rejected/out-of-sequence messages, and retained 24,000 trace points; final altitude was 2.000978 m, position-covariance trace was 0.008030 m², and every covariance value remained finite and symmetric. Independent randomized 2,000-step mixed-update stress retained PSD with minimum eigenvalue about `1.839e-4`. These are pure-software measurements, not physical navigation accuracy.
- **FAILURES:** Initial implementation applied a newly acquired IMU sample backward over its preceding interval, transformed flow by inventing a zero body-up component, copied immutable metric tuples on every step, ambiguously divided vector RMSE by component count, and trusted external sequence uniqueness. Independent review found partial invalid sensor payload side channels, missing-attitude mutation before failure, equal-watermark messages bypassing sensor priority, acceptance beyond the declared reorder lag, overflow-prone quaternion/RMSE/config math, and extreme finite inputs that could raise after partial filter mutation.
- **FIXES:** IMU values are causal zero-order holds; flow uses the correct attitude-dependent linear body-plane observation; internal histories append in linear time and publish immutable snapshots; RMSE is one-pass scaled Euclidean vector RMSE; heap ties include local ingest order. The queue holds boundary-equal acquisitions until peers arrive and rejects latency beyond the contract. Prediction and updates stage/validate finite state and PSD covariance before commit; configuration rejects unrepresentable derived variances/traces; diagnostic NIS saturates safely; all required-attitude and sensor-message checks occur before mutation. Independent re-review reproduced the original failures, passed the corrected probes, and found no remaining semantic defect.
- **COMMIT:** Milestone subject `prahari: add deterministic belief estimator` (use `git log` for the commit hash).
- **REMAINING:** None for the Phase 5 pure translational-belief gate. Attitude/bias estimation, terrain-aware range geometry, retrospective smoothing, simulator adapters, and empirical navigation accuracy remain explicitly later integration/research work.

## Phase 6 — GNSS denial and fault injection

- **STATUS:** VERIFIED
- **FILES:** `configs/faults/default.yaml`; `src/saarthi/faults/{config,plan,injector}.py`; package exports; shared `GnssState.RECOVERING` and estimator compatibility; `tests/faults/test_gnss_faults.py`; focused sensor/estimator regressions; `docs/FAULT_INJECTION.md`; updated architecture, sensors, estimation, experiments, reproducibility, README, and status evidence.
- **COMMANDS:** Bundled-Python `pytest -q tests\faults`; bundled-Python `pytest -q tests\faults tests\sensors tests\estimation tests\test_obstacle_detector.py`; bundled-Python `pytest -q tests -m 'not isaacsim'`; bundled-Python `compileall`; deterministic 90 s/10 Hz source-to-injector-to-estimator replay benchmark; bounded 10,000-original/20,000-compiled interval benchmark; `git diff --check`; independent read-only semantic review and randomized overlap oracles.
- **TESTS:** 41 focused fault tests passed; 123 combined fault/sensor/estimator/obstacle-compatibility tests passed; the complete pure gate passed 276 tests with 1 Isaac-marked test deselected. Coverage includes AVAILABLE/DEGRADED/DENIED/RECOVERING source-by-plan precedence, payload stripping, scheduled/random/intermittent placement, half-open recovery delay, overlap priority/severity/order, exact replay/config/plan hashes, seed reset/reseed, separate aligned RNG streams, finite saturation, atomic rejection, strict YAML/JSON and public constructors, declaration/realization/compiled bounds, source+injected manifest union, and estimator denial growth/restoration.
- **MEASUREMENTS:** The default 90 s trace processed 901 GNSS acquisitions twice with exact canonical trace hash `84427d920924902f588026b94b4f2cc770318395d22ae3df67800a45997f0cdf`. Config hash was `3162472f9504b99c90ea61b8b8954994f5242653cd74fd2367afec5dd0cc7e8e`; plan hash was `bab2198609b1c2c1f5e48a06c8be7fb3db849085e9b29f2e089cd8351c7cbbc1`. Outputs were 522 AVAILABLE, 134 DEGRADED, 205 DENIED, and 40 RECOVERING with 4 effective recoveries. The estimator executed 900 predictions, 3,936 accepted scalar updates, 245 dropouts, and zero rejected/out-of-sequence inputs; final position-covariance trace was 0.027539 m^2. First-run throughput was about 1,568 acquisitions/s. Effective manifest denial was `[12,18)`, `[45,56.5)`, `[59,60.5)`, and `[63,64.5)`. A worst-case 10,000-original/20,000-compiled recovery plan compiled in 0.0830 s and extracted 10,000 denial spans in 0.0340 s on this host.
- **FAILURES:** Initial work lacked `RECOVERING`/recovery delay, accepted duration values too small to advance at their timestamp scale, leaked overflow exceptions for huge integers, left priority/declaration/replay contents insufficiently bounded or authenticated, omitted upstream sensor denial from the manifest bridge, and extracted maximum denial schedules quadratically (18.73 s). Independent review then found low-priority recovery could be suppressed by unrelated degradation and a temporary split-bound regression allowed more than 10,000 original realizations.
- **FIXES:** Recovery is now a replayed invalid payload-free interval inheriting the ending effective denial priority; only a strictly higher-priority explicit interval can bypass it. Configuration, replay, audit, source labels, canonical integers, and original/derived counts are strictly bounded; explicit replay must exactly recompile from its config and seed. An O(n log n) event sweep replaces quadratic extraction, and `manifest_denial_schedule` unions plan denial with Phase 4 state/dropout denial. The injector consumes only typed GNSS measurements, uses independent plan/noise streams with six draws per accepted acquisition, preserves source unavailability, and records immutable atomic decisions. Independent 1,000-plan overlap and 4-by-4 precedence probes found no remaining semantic defect.
- **COMMIT:** Milestone subject `prahari: add deterministic GNSS fault injection` (use `git log` for the commit hash).
- **REMAINING:** None for the Phase 6 pure fault/replay/trust-boundary gate. Closed-loop Isaac GNSS-denial mission evidence and cross-algorithm recovery-time statistics remain later integration and experiment phases.

## Phase 7 — strong classical baseline

- **STATUS:** VERIFIED
- **FILES:** `configs/navigation/classical.yaml`; `src/saarthi/navigation/{adapter,config,metrics,models,planner}.py`; package exports; `tests/navigation/`; `docs/CLASSICAL_BASELINE.md`; updated architecture, experiment vocabulary, README, and status evidence.
- **COMMANDS:** Bundled-Python `pytest -q tests\navigation`; bundled-Python cross-interface pytest over navigation/faults/sensors/estimation/shield/obstacle compatibility; bundled-Python `pytest -q tests -m 'not isaacsim'`; bundled-Python `compileall`; deterministic 10,000-decision obstacle/observability benchmark; deterministic denied-GNSS kinematic rollout; `git diff --check`; independent read-only adversarial review.
- **TESTS:** 30 focused navigation tests passed; 195 navigation/fault/sensor/estimator/shield/obstacle compatibility tests passed; the complete pure gate passed 306 tests with 1 Isaac-marked test deselected. Coverage includes exact four-term cost arithmetic, nominal progress, continuous uncertainty/all-axis scaling, real motion floor, HOLD/FAILSAFE/staleness/timestamp boundaries, DENIED/RECOVERING support gates, usable range, active-localization route choice, swept collision/tangency, stable ties, bounded environments, strict YAML/config/geometry, immutable audit invariants, numeric overflow atomicity, deterministic denied rollout, truth-dependency scan, and composition with the unchanged geometric controller.
- **MEASUREMENTS:** The evaluator-only denied-GNSS rollout reached a 4 m target in 83 decisions / 8.2 simulated seconds with 0.1121 m terminal error: 82 AUTO, 1 terminal HOLD, and 0 FAILSAFE decisions. A 10,000-decision benchmark with 14 candidates, one detected obstacle, and one observability region completed in 2.666634 s (about 3,750 decisions/s) with exact-equal output on every replay. These are pure high-level software measurements, not estimator, perception, or PhysX accuracy evidence.
- **FAILURES:** The v0.1 controller/FSM was only flight plumbing, not the required comparator. Independent review then found ambiguous forged audits, unbounded environment work, incomplete representability checks, vertical speed bypassing uncertainty/denial scaling, one-ULP future observations, a mislabeled avoidance metric, a cost structure that favored slow candidates, overflow that could clamp to false minimum uncertainty, an implicit obstacle frame, a missing controller bridge, and an unsafe adapter that collapsed FAILSAFE into HOLD.
- **FIXES:** C now uses a bounded measurement-only candidate planner with an actual auditable four-term objective, remaining-route progress cost, uncertainty-dependent all-axis speed, conservative support gates, swept obstacle risk, and route-changing observability priors. Public inputs/audits and every derived numeric path are strictly staged and checked. Obstacle products are explicitly estimator-derived ENU inputs shared across policies. The common adapter composes AUTO and zero HOLD with the unchanged controller while preserving FAILSAFE and all other FSM modes for dedicated executors. Independent final re-review found no remaining Phase 7 semantic defect.
- **COMMIT:** Verified commit `66294cc` (`prahari: add strong classical navigation baseline`).
- **REMAINING:** None for the Phase 7 pure high-level comparator gate. Closed-loop estimator/shield/controller/PhysX mission evidence remains explicitly in later integration and experiment phases.

## Phase 8 — lightweight RL environment

- **STATUS:** VERIFIED
- **FILES:** `configs/rl/lightweight_env.yaml`; `src/saarthi/rl/{config,frames,torch_controller,vector_env,isaac_env}.py`; package exports; `tests/rl/`; `scripts/run_rl_env_benchmark.{py,bat}`; `docs/RL_ENVIRONMENT.md`; updated architecture, experiment boundary, README, and status evidence.
- **COMMANDS:** Bundled-Python `pytest -q tests\rl`; bundled-Python `pytest -q tests -m 'not isaacsim'`; bundled-Python `compileall`; `scripts\run_rl_env_benchmark.bat --smoke --steps 8 --warmup-steps 2 --timeout-s 600`; full isolated `scripts\run_rl_env_benchmark.bat --steps 60 --warmup-steps 8 --timeout-s 600`; `git diff --check`; semantic trust-boundary and resource audit.
- **TESTS:** 10 focused RL tests passed and the complete pure gate passed 316 tests with 1 Isaac-marked test deselected. Coverage includes strict/duplicate-free configuration, geometry/resource bounds, scalar-controller parity and invalid numerics, XYZW/WXYZ frame conversion, point/belief observation schemas, covariance non-leakage, cached observations, reset-order/environment-count/global-RNG independence, stateless sample bounds, randomized collision-safe starts/goals, denial scheduling, curriculum bounds, degraded/absent flow, sensor-derived obstacle products, high-level physical response, independent reward terms, evaluator labeling, and Kit-free imports. The CUDA smoke additionally required finite physical state, observation, reward, and wrench plus nonzero response to a bounded local-goal action.
- **MEASUREMENTS:** The final fresh-process CUDA sweep passed 8, 16, 32, 64, 128, and 256 environments under the 7,168 MiB safety cap. Whole-GPU `nvidia-smi` polling reported 2,264 MiB for every candidate on the otherwise idle 8,151 MiB RTX 5070 Laptop GPU. Effective throughput rose from 177.50 environment-steps/s at 8 environments to 5,648.17 environment-steps/s at 256. Every 60-step candidate stayed finite, used the 0.030 kg physical body, produced about 0.2944 N mean final controller thrust, and produced 0.255–0.363 m mean physical displacement. The selected measured ceiling is 256 environments; no claim is made above that configured ceiling.
- **FAILURES:** The first physical adapter depended on the official Crazyflie USD and the second used a convenience ground-plane spawner; both attempted external asset resolution before the benchmark could step in the restricted environment. An earlier output-pipe supervisor could also wait behind verbose Kit output.
- **FIXES:** Phase 8 now uses an asset-free procedural, mass-matched rigid training body, floor, and collider, while the official Crazyflie remains unchanged in the professor/evaluation path. Every capacity candidate runs in a fresh child with file-backed logs, parent-side timeout and VRAM polling, explicit OOM classification, non-OOM hard failure, configuration hashing, and finite/motion evidence. Policies emit only bounded local velocity/local-goal intent; the deterministic controller owns body wrench.
- **COMMIT:** Verified commit `b4a9c20` (`prahari: add lightweight vector RL environment`).
- **REMAINING:** None for the Phase 8 lightweight environment/resource gate. PPO implementation, training budgets, checkpoint selection, and matched research evaluation begin in Phases 9–12; the procedural world is training infrastructure, not professor-plant performance evidence.

## Phase 9 — point-estimate RL

- **STATUS:** VERIFIED (limited negative baseline)
- **FILES:** `configs/rl/point_ppo.yaml`; pure PPO implementation/tests; physical training/evaluation launcher; strict checkpoint/provenance contract; reference evaluator; `docs/POINT_POLICY.md`; and updated RL environment/curriculum artifacts.
- **COMMANDS:** Bundled-Python `pytest -q tests\rl`; complete pure gate `pytest -q tests -m 'not isaacsim'`; compile checks and `git diff --check`; physical smoke; clean tracked-budget run `scripts\train_point_policy.bat --run-id point_seed29_215e7af` from commit `215e7afd2400c61882a8abd7ad6299911c859052`.
- **TESTS:** 18 focused RL tests and the complete pure gate (324 passed, 1 Isaac-marked test deselected) pass. The clean physical run completed 120 PPO updates, 983,040 environment steps, deterministic 128-episode evaluation, atomic JSONL/checkpoint generation, SHA-256 hashing, and exact weights-only checkpoint readback.
- **MEASUREMENTS:** Seed 29, 256 environments, 32-step rollouts, 120 updates; 360.73 s training. Checkpoint `checkpoints/rl/point_seed29_215e7af/policy.pt`, SHA-256 `6f3f5ac4cffa29d9083356bcabf1a0e34960f6b0a70d9adedee5657271660f90`; environment hash `dcb9ab9dd6fdf6c8233ec27ea13e042ff330938937d5dad402119b7bc5350a15`; training hash `00258f92e4076116e0dbb27ba4a1d9e6aaffa6b266c5974893c8fca15aeb0462`. Evaluation: 4/128 successes (3.125%), 3 collisions (2.344%), 104 boundaries (91 horizontal, 13 low-altitude), 17 timeouts, mean terminal distance 2.0634 m, mean return −22.7046.
- **FAILURES:** The first three smoke attempts stopped before environment creation because the canonical config hasher correctly rejected tuples from `dataclasses.asdict`; Kit shutdown masked that pre-environment exception with exit code 0. The initial 163,840-step clean run had 0/128 successes because per-decision time was incorrectly multiplied by `dt`, making refusal cheaper than collision. A 983,040-step probe then showed 0/128 successes and horizontal-boundary refusal/escape. A curriculum-only probe reached 3/128; a doubled safety penalty regressed to 0/128 and excessive boundaries.
- **FIXES:** Training configuration is normalized through finite JSON lists before canonical hashing, and the supervisor classifies child failures from file-backed artifacts. Time is now a per-navigation-decision penalty with an invariant that full timeout refusal is worse than collision. Curriculum difficulty is exact 0/0.5/1 with 60°/120°/180° start-goal separation, and a 0.70 m explicit anticipatory safety envelope provides pre-contact shaping while retaining the original −0.25 coefficient. Evaluator records boundary causes; all probes remain ignored and are not used for checkpoint selection.
- **COMMIT:** Verified implementation/evidence commit `215e7af` (`prahari: fix RL curriculum and avoidance shaping`); final clean run provenance is that commit.
- **REMAINING:** The point policy is a limited baseline, not a success claim. Phase 10 must train policy B with identical 32-input/64x64 capacity and 983,040-step budget, then Phases 11–13 perform shield and matched research experiments.

## Phase 10 — belief-conditioned RL

- **STATUS:** VERIFIED (limited negative ablation)
- **FILES:** `configs/rl/belief_ppo.yaml`; shared P/B PPO launcher; `scripts/train_belief_policy.bat`; matched-observation regression tests; `docs/BELIEF_POLICY.md`.
- **COMMANDS:** Bundled-Python focused and complete pure gates; belief Kit smoke `scripts\train_belief_policy.bat --smoke --allow-dirty --run-id belief_smoke_20260829`; clean matched run `scripts\train_belief_policy.bat --run-id belief_seed29_19aae7d` from commit `19aae7d28ae7a61e44789da5c54151d840552046`.
- **TESTS:** 19 focused RL tests and the complete pure gate (325 passed, 1 Isaac-marked test deselected) pass. Smoke and full runs completed finite 32-field physical observations, 32-input actor/critic updates, atomic artifacts, strict B checkpoint readback, and deterministic evaluation.
- **MEASUREMENTS:** Seed 29, 256 environments, 32-step rollouts, 120 updates, 983,040 environment steps, 301.24 s training. Checkpoint SHA-256 `c2e7ab724cc5bb9402b6b70a4a41b141e868e53e783953e8e1bb735d456701c4`; environment hash `dcb9ab9dd6fdf6c8233ec27ea13e042ff330938937d5dad402119b7bc5350a15`; training hash `9d191823efe79ca0581df5eaf82f8bf514941ec77c95c9eaf99bf46c975f42a6`. Evaluation: 1/128 successes (0.781%), 11 collisions, 92 horizontal boundaries, 0 altitude boundaries, 24 timeouts, mean terminal distance 2.2543 m, mean return −21.9103.
- **FAILURES:** B smoke initially had no adapter-specific failure after the shared launcher was generalized. The matched run is a negative research result: B underperformed P's 4/128 success rate despite identical seed, network, curriculum, and step budget. This does not establish a general covariance disadvantage.
- **FIXES:** The launcher now selects P/B from an explicit algorithm flag, enforces the expected observation mode, configures the physical adapter's observation space accordingly, labels checkpoints and snapshots, and verifies belief metadata without constant-zero padding.
- **COMMIT:** Verified implementation commit `19aae7d` (`prahari: add matched belief PPO training`); run provenance is that commit.
- **REMAINING:** Phase 11 must pass the identical B checkpoint through the PRAHARI shield and measure interventions, safety, and efficiency cost without retraining B.

## Phase 11 — shielded RL

- **STATUS:** VERIFIED (limited negative ablation)
- **FILES:** `scripts/evaluate_shielded_policy.py/.bat`; `docs/SHIELDED_POLICY.md`; ignored paired summary and intervention CSV.
- **COMMANDS:** Bundled-Python shield smoke and full matched run via `scripts\\evaluate_shielded_policy.bat`.
- **TESTS:** Smoke and full deterministic paired evaluations passed using the strict B checkpoint readback; no retraining or checkpoint mutation occurred.
- **MEASUREMENTS:** Full 128 episodes, 32 environments, seed 29. Direct B: 0 successes, 7 collisions, 121 horizontal boundaries. Shielded B: 0 successes, 6 collisions, 122 horizontal boundaries. 12,704 shield evaluations, 746 interventions (5.872%), 57.92 us mean and 985.3 us maximum decision latency; 331 modifications, 282 overrides, 133 failsafes, 133 residual violations.
- **FAILURES:** The shielded run remains a negative mission-success result (0/128); residual monitor violations and boundary outcomes show the shield does not make this learned policy safe by itself.
- **FIXES:** Added deterministic B/BS paired evaluation, SI navigation-intent conversion, bounded P1-P8 runtime checks, and non-PASS intervention telemetry with checkpoint hash pairing.
- **COMMIT:** Pending.
- **REMAINING:** Phase 12 must generalize matched manifests and scenario aggregation.

## Phase 12 — experiment framework

- **STATUS:** VERIFIED (development framework; final matrix remains Phase 21)
- **FILES:** Exact S0–S16 registry and schema, paired C/P/B/BS runner, mandatory per-run artifact writer, batch manifest, aggregation, launchers, focused tests, and `docs/EXPERIMENTS.md`.
- **COMMANDS:** Clean smoke `scripts\\run_experiments.bat --scenarios S0 --seeds 29 --output logs\\experiments\\smoke_0b6e3f6`; 200-run development batch over S0/S1/S4/S7/S12 and seeds 29–38; real-CSV SVG generation.
- **TESTS:** 11 experiment tests pass, covering exact scenario semantics, deterministic manifest hashing, descriptive statistics/CI, non-finite refusal, scenario realization, specialized-world refusal, point-prefix isolation, all five mandatory artifacts, and source-derived SVGs.
- **MEASUREMENTS:** 200 trials, 200 complete manifests, 20 aggregate groups, 7 valid SVG figures. All C/P/B/BS conditions had 0 successes. Across 50 trials each: C had 1 collision/50 violations; P 0 collisions/37 violations; B 0/50; BS 0/50 and 1.3692% mean intervention rate.
- **FAILURES:** The first clean smoke exposed P receiving the 32-field belief tensor; fixed to the exact 28-field prefix plus four constant zeros. The default Windows pytest temp root is ACL-denied; ignored repository-local temp works. All 200 mission outcomes were negative.
- **FIXES:** Replaced the factorial placeholder registry, added exact conditions/complete statistics/mandatory artifacts, corrected P observation isolation, and generated real-data figures.
- **COMMIT:** Runner `3340410`, point projection fix `0b6e3f6`; plotting/evidence documentation pending.
- **REMAINING:** Specialized S14–S16 integration and the final ≥30-seed matrix belong to Phases 14, 17, 20, and 21.

## Phase 13 — information-gathering experiment

- **STATUS:** VERIFIED (negative controlled result)
- **FILES:** `src/saarthi/experiments/information.py`; `scripts/run_information_experiment.py`; `tests/experiments/test_information.py`; `docs/INFORMATION_GATHERING.md`.
- **COMMANDS:** Focused tests, one-seed smoke, then clean paired seeds 29–38 via bundled Python `scripts\\run_information_experiment.py` to `logs\\experiments\\information_matrix_9bb610c.json`.
- **TESTS:** 3 focused tests cover measured detour information benefit, seed reproducibility, and repeatable classical algorithm rollout.
- **MEASUREMENTS:** Ten-seed controls both succeeded 10/10: direct mean path 2.94 m and zero covariance reduction; detour 3.36 m and 0.092435 m² reduction. C/P/B/BS each succeeded 0/10. P/B/BS crossed the detour threshold 10/10; C 0/10. Mean terminal error: C 2.543657 m, P 1.078679 m, B/BS 0.657234 m. BS interventions: 0.
- **FAILURES:** The previous Phase 13 file returned hard-coded results and did not compare algorithms; it has been replaced. Current smoke remains a controlled-world result, not physical-Isaac evidence.
- **FIXES:** Added stepwise dynamics, quality-dependent covariance, estimator drift, exact checkpoint observations, classical planner integration, BS shield path, and complete route metrics.
- **COMMIT:** Implementation `9bb610c`; clean run provenance is that commit.
- **REMAINING:** None for the controlled Phase 13 gate. The negative result must be carried into Phase 21 without an active-localization claim.

## Phase 14 — Bennett geospatial environment

- **STATUS:** VERIFIED (technically documented local fallback)
- **FILES:** WGS84/ECEF/ENU provider, OSM boundary, capability detector, dual-layer approximate campus features, strict config, USD builder/launcher, 5 tests, and `docs/BENNETT.md`.
- **COMMANDS:** Local capability inspection; official NVIDIA/Cesium documentation lookup; OSM way 547845046 API verification; bundled-Python tests; `scripts\\build_bennett_world.bat`; USD reopen/prim/API validation.
- **TESTS:** 5 geospatial tests pass: correct Greater Noida origin, 3D ENU round trip, bounded OSM outline/dual layer, haversine reference, and Cesium capability/token logic.
- **MEASUREMENTS:** Generated USDA has 16 traversable prims, 5 collision prims, `metersPerUnit=1`, and Z-up. Boundary bounds: 28.4476976–28.4535884 N, 77.5794402–77.5881565 E.
- **FAILURES:** The prior origin (`37.3352,-79.5186`) was in Virginia and was replaced. NVIDIA geospatial schema 0.0.1 is installed; Cesium for Omniverse and a Cesium ion token are not present.
- **FIXES:** Implemented exact local tangent conversion and a credential-free, source-attributed OSM boundary with clearly non-surveyed presentation masses and reliable collision proxies.
- **COMMIT:** Pending.
- **REMAINING:** Live streamed photorealistic tiles remain an optional credential/extension-dependent enhancement. Phase 20 visibly loaded the verified OSM-boundary/approximate-mass fallback and labels it accordingly.

## Phase 15 — live and replayable weather

- **STATUS:** VERIFIED (provider/physics gate; visual integration remains Phase 20)
- **FILES:** Strict weather providers/state, configured YAML, replay JSON, Open-Meteo adapter, fallback, drag model, check launcher, 6 tests, and `docs/WEATHER.md`.
- **COMMANDS:** Official Open-Meteo schema lookup; bundled-Python tests; configured/replay/live checks at the Bennett origin.
- **TESTS:** 6 tests pass: seeded time reproducibility, direction-to-ENU conversion, replay/stale state, live schema/fallback, drag direction/magnitude, and range validation.
- **MEASUREMENTS:** Configured t=4 s wind 3.713 m/s with 0.6755 N hover-relative reference drag; replay t=12 s wind 5.0 m/s, gust 8.0 m/s. Live: 28.0 °C, 97760 Pa, 2.65 m/s from 259°, gust 4.5 m/s, cloud 0.91, visibility 10120 m, code 3.
- **FAILURES:** The former class emitted only a synthetic force/visibility triple and lacked provider, replay, live fallback, meteorological direction, or relative-air drag. Live model data is not campus microclimate truth.
- **FIXES:** Implemented deterministic providers and explicit physical translation while keeping optional network failure nonfatal and credential-free.
- **COMMIT:** `8e2ee38` (`prahari: add deterministic and live weather providers`).
- **REMAINING:** Phase 20 displays source/wind/gust and applies measured aerodynamic force through PhysX. Volumetric fog/rain remains a best-effort aesthetic extension and is not required for deterministic evidence.

## Phase 16 — manual, HOLD, and AUTO flight control

- **STATUS:** VERIFIED (pure command/controller gate; visible Isaac UI remains Phase 20)
- **FILES:** Shared `FlightCommandAPI`; preserved seven-mode transition table; keyboard/button registries; shield-approved physical setpoint adapter; yaw-capable geometric controller; deterministic contract launcher; 11 focused control tests; `docs/CONTROL_MODES.md`.
- **COMMANDS:** `scripts\run_control_contract.bat`; bundled-Python focused pytest with a repository-local `--basetemp` and disabled cache provider.
- **TESTS:** 43 control/controller/navigation tests pass; the complete pure suite passes 363 tests with one Isaac-marked test deselected. Coverage includes all preserved names, allowed/rejected transitions, exact key/button surfaces, common UI/keyboard authority, arm/manual/HOLD/AUTO/RTL/LAND flows, inconsistent takeoff/HOLD rejection, shield composition, position/yaw setpoints, finite wrench generation, and no position mutation.
- **MEASUREMENTS:** The deterministic nine-command trace ends DISARMED/unarmed, records finite thrust/moment outputs for executable manual/HOLD intents, and reports `position_was_not_mutated=true`.
- **FAILURES:** The first combined test invocation reported 38 passes plus a pytest setup error because the user temp/cache paths denied access. The original placeholder stopped at a velocity intent and did not demonstrate a controller target.
- **FIXES:** Reran with an ignored repository-local base temp and no cache provider; added an SI-unit physical target adapter and optional yaw target to the existing wrench controller.
- **COMMIT:** Milestone subject `prahari: add manual flight control contract` (use `git log` for the hash).
- **REMAINING:** Phase 20 binds the button/key registries to a visible Kit panel and routes both through `FlightCommandAPI`; deterministic acceptance exercises the same command API with controls locked, while `--operator` enables real keyboard/buttons. Desktop-level interaction capture was unavailable on this host. RTL/LAND execution remains mission-owned.

## Phase 17 — infrastructure assessment mission

- **STATUS:** VERIFIED (pure application/report gate; physical route remains Phase 20)
- **FILES:** Strict selected-area/plan/evidence/finding models; replaceable threshold detector; readiness gate; existing `MissionManager` route progression; evaluator-only truth matcher; Bennett WGS84 geotags; atomic JSON/CSV reports; strict duplicate-key YAML; configured Bennett scenario; launcher; 12 tests; `docs/INSPECTION.md`.
- **COMMANDS:** Bundled-Python inspection/geospatial/weather/mission tests; `scripts\run_inspection_trial.bat --output-dir logs\inspection\phase17_20260829_v2`; strict generated JSON/CSV readback.
- **TESTS:** 26 inspection, mission, geospatial, and weather tests pass; the complete pure suite passes 374 tests with one Isaac-marked test deselected. Coverage includes area/route validation, multi-factor readiness, detector trust boundary/threshold/state gating, causal evidence, duplicate IDs, required route completion, one-to-one matching, false positives, WGS84 output, report schema, non-finite rejection, and strict YAML duplicates/unknown keys.
- **MEASUREMENTS:** Five logical route points reached; five evidence events yielded four detections. Three known anomalies matched, one deliberate false positive remained, no known target was missed, evaluator precision was 0.75, recall 1.0, and mean matched geotag error 0.240370 m.
- **FAILURES:** The former placeholder only checked whether target names occurred in a tuple; it had no readiness, route, evidence, detector, FSM-state, confidence, geotag, truth boundary, or report artifact. The first new design could finalize without route progression.
- **FIXES:** Replaced the stub with the modular typed workflow, confined truth to post-detection evaluation, and made complete existing-mission waypoint progression a report precondition.
- **COMMIT:** Milestone subject `prahari: add infrastructure assessment mission` (use `git log` for the hash).
- **REMAINING:** Phase 20 physically flew all five route points, bound measurement-driven estimator/planner/weather/shield callbacks, generated reports, returned, and landed. The v1 detector remains explicitly synthetic/known-anomaly logic, not open-world vision.

## Phase 18 — HIL transport

- **STATUS:** VERIFIED (host/mock gate); BLOCKED_EXTERNAL (real Saarthi H7 byte exchange only)
- **FILES:** Versioned bounded frame protocol and stream decoder; typed bidirectional sensor/command payloads; transport protocol; paired memory, UDP, and optional serial transports; host bridge/metrics; mock FC; launcher; 11 tests; `docs/HIL.md`.
- **COMMANDS:** Bundled-Python HIL tests and compile check; `scripts\run_hil.bat --mock --output logs\hil\phase18_mock_20260829.json`; strict generated JSON readback.
- **TESTS:** 11 HIL tests pass; the complete pure suite passes 384 tests with one Isaac-marked test deselected. Coverage includes version/type/flags, payload bounds, CRC rejection, typed payload round trips, unavailable-GNSS privacy, partial/noisy serial framing, nominal/fault mock exchange, safe timeout/invalid/wrong-type fallback, gap/replay/old/future detection, 32-bit sequence wrap, UDP loopback, serial short writes, and header range validation.
- **MEASUREMENTS:** Three SIM↔mock-FC exchanges were accepted; fault flags produced `FAULT_HOLD`/HOLD/OVERRIDE; accepted=3, sent=3, and drops/invalid/stale/timeouts/wrong-type=0.
- **FAILURES:** The former stub was only an unversioned sequence/timestamp/payload CRC wrapper. No real Saarthi H7 is connected, so real HIL is not claimed.
- **FIXES:** Added the complete host protocol/transport/bridge/mock stack, explicit safe fallback, deterministic metrics, and launcher refusal unless `--mock` is supplied.
- **COMMIT:** Milestone subject `prahari: add transport-independent HIL bridge` (use `git log` for the hash).
- **REMAINING:** Real HIL specifically requires connected H7 hardware, matching firmware, synchronized clocks, safe link configuration, and captured bidirectional bytes. This external item does not block Phase 19–22 software work.

## Phase 19 — embedded monitor export

- **STATUS:** VERIFIED (host-compiled representation/equivalence); BLOCKED_EXTERNAL (STM32 execution only)
- **FILES:** Fixed-size C11 P1–P8 monitor/shield header/source; complete fixed structures/enums/tables; ctypes ABI bridge; compiler discovery/build; deterministic randomized equivalence and host benchmark; launcher; 9 embedded tests; `docs/EMBEDDED.md`.
- **COMMANDS:** MSVC warnings-as-errors C11 shared build; bundled-Python embedded+shield tests; `scripts\verify_embedded_monitor.bat --seeds 29 30 31 32 --steps-per-seed 2500 --output-dir logs\embedded\phase19_20260829`; strict report readback.
- **TESTS:** 55 embedded/shield tests pass; the complete pure suite passes 392 tests with one Isaac-marked test deselected. Boundary cases cover PASS/MODIFY/FAILSAFE and exact property masks; 2,000 randomized stateful steps run in the unit gate; fixed obstacle capacity and absence of dynamic allocation are checked. The evidence launcher ran 10,000 matched steps with zero mismatches across property masks, decision, action/mode, residuals, and temporal memory.
- **MEASUREMENTS:** 10,000-step distribution: PASS 112, MODIFY 3,116, OVERRIDE 2,920, FAILSAFE 3,852; maximum C/Python action delta `8.881784197001252e-16`. Host DLL 110,592 bytes; fixed host ABI config/context/memory/result 168/336/16/56 bytes; persistent config+memory 184 bytes. The 10,000-call host ctypes wrapper measured median 5.1 µs, mean 5.200 µs, p95 5.4 µs, max 84.1 µs; this is not MCU latency.
- **FAILURES:** The former artifact was only a hard-coded envelope predicate. First cross-language runs exposed libm rounding at projected 0.5 and 3.0 m/s norms; MSYS2 GCC's assembler was blocked by Windows Application Control. No connected STM32H753 exists.
- **FIXES:** Implemented the complete fixed C shield, made norm projection deterministically interior in Python and C, and used the installed allowed MSVC 19.51 C11 toolchain with ABI verification.
- **COMMIT:** Milestone subject `prahari: add compiled embedded shield equivalence` (use `git log` for the hash).
- **REMAINING:** Target-compiler linker map, real flash/RAM, on-MCU timing/WCET, firmware integration, and hardware bytes require a connected STM32H753/H7 setup. No such target claims are made.

## Phase 20 — final visual professor demo

- **STATUS:** VERIFIED
- **FILES:** `scripts/run_prahari_demo.bat`; physical `scripts/run_professor_demo.py`; `src/saarthi/demo/`; `src/saarthi/sim/prahari_{world,dashboard}.py`; world-force integration in `src/saarthi/sim/vehicle.py`; explicit inspection presentation tolerance; demo/model/vehicle/inspection tests; `docs/PROFESSOR_DEMO.md`; updated architecture/README/status docs.
- **COMMANDS:** Separate `--viz none --smoke-seconds 2` simulator smoke; clean headless `--viz none --run-id phase22_clean_headless` full mission; clean windowed `--run-id phase22_clean_acceptance --screenshot`; bundled-Python full pure pytest; strict summary/manifest readback and renderer-image inspection.
- **TESTS:** The complete pure suite passes 410 tests with one Isaac-marked test deselected. The clean headless full mission passed all 12 acceptance predicates; the clean windowed rerun crashed in the host CUDA/PhysX shim before receipt, so it is not counted as a passing visual run.
- **MEASUREMENTS:** Historical windowed run reached `COMPLETE` at 151.28 s; a new clean headless run reached `COMPLETE` at 157.22 s with 5/5 route points, four findings, zero collisions/safety violations, 0.608894 m² covariance growth, 0.217487 m estimator RMSE, 0.374231 m final error, 0.044256 N maximum weather force, flow-quality range 0.000–0.714863, and one shield intervention. The clean windowed retry crashed in the host PhysX CUDA shim.
- **FAILURES:** The old runner was a text-only manifest stub. The first windowed attempt was invalidated when an external keyboard event injected LAND during the deterministic story, correctly causing repeated P7 rejection of AUTO. Initial renderer review also found an empty-field composition and an oversized route beacon. Desktop UI capture failed because the in-app native control pipe was unavailable twice. A later managed-sandbox probe showed Kit can terminate before world creation while its Python process reports zero and leaves an empty run directory.
- **FIXES:** Replaced the stub with official AppLauncher/SimulationContext/Crazyflie execution, real sensors/belief/planner/shield/controller/PhysX/weather/inspection integration, measured acceptance, atomic artifacts, and a visible Kit dashboard. Deterministic mode now locks external controls while `--operator` enables the same API; HOLD pauses NAVIGATE, RTL enters the preserved return transition, and LAND is supervisor-gated to the safe descent sequence. The camera follows at close physical scale; lightweight inspection paths/pavilion/solar/mast props and subtle beacons provide campus-assessment context. Added separate denial/shield/inspection/COMPLETE viewport captures, a per-invocation launcher receipt that makes premature Kit shutdown nonzero, and the honest dashboard-capture limitation.
- **COMMIT:** Milestone subject `prahari: add physical Bennett professor demo` (use `git log` for the hash after commit).
- **REMAINING:** Windowed visual/UI acceptance remains blocked by the host CUDA/PhysX shim; surveyed/photogrammetric Bennett assets, open-world perception, real attitude estimation, and automated desktop capture remain outside the verified claim.

## Phase 21 — complete research evaluation

- **STATUS:** VERIFIED (repaired final matrix/publication gate; learned-policy result is negative)
- **FILES:** Exact scenario denial compiler and recovery/censor metrics; final/development evidence-tier gates; hashed batch and information manifests; strict `src/saarthi/evaluation/` evidence loader; real-data 16-figure/7-table generator; rewritten `scripts/final_evaluation.py`; evaluator tests; `docs/FINAL_EVALUATION.md`; updated methodology/status docs.
- **COMMANDS:** Bundled-Python focused evaluation/runner/vector tests; complete Kit-free pytest gate; `git diff --check`; the frozen 30-seed commands are in `docs/FINAL_EVALUATION.md` and intentionally require a clean worktree.
- **TESTS:** 21 focused evidence/experiment/vector/plot tests pass. The repaired final matrix contains all 1,680 canonical trials; strict loading, 8,402 input hashes, 56 publication output hashes, and Figure 7 scenario ordering all validate. The complete pure gate passes 410 tests with one Isaac-marked test deselected.
- **MEASUREMENTS:** Generated mission-success rates are C=0.812, P=0.002, B=0.000, BS=0.000; residual P1-P8 violation rates are C=0.712, P=0.931, B=0.686, BS=0.076. Paired B-minus-P terminal error is +0.282 m; paired BS-minus-B residual safety delta is -0.610. These are negative learned-policy results, not superiority claims.
- **FAILURES:** The former evaluator/matrix had surrogate covariance, terminal-only safety, incomplete artifact binding, and incomplete statistics; those hard findings were repaired and rerun. The remaining release failure is learned-policy mission performance and the separate windowed visual gate.
- **FIXES:** Removed hard-coded result rows; added exact half-open scheduled/intermittent/recovery intervals at both execution and manifest boundaries; measured and censored recovery/completion metrics; enforced final 30-seed canonical selection; authenticated commit/source hashes; rejected incomplete/dirty/mismatched evidence; generated every figure from a retained source CSV; carried S14-S16 claim boundaries into report limitations.
- **COMMIT:** Main repair/audit commits through `2cb1d84`; the final matrix is anchored to clean commit `2b56bff`.
- **REMAINING:** No matrix regeneration remains. Preserve the negative learned-policy conclusion and address the host CUDA/PhysX visualizer blocker before claiming full v1.0 release.

## Phase 22 — final documentation and reproducibility audit

- **STATUS:** FAILED RELEASE GATE (independent review plus repair follow-up complete)
- **FILES:** `README.md`, `docs/PAPER_OUTLINE.md`, `docs/PHASE22_AUDIT.md`, `docs/REPRODUCIBILITY_AUDIT.md`, and updated final-evaluation/status records.
- **COMMANDS:** Bundled-Python full pure gate and `scripts\run_v01_regression.bat pure` pass 410 tests with one Isaac-marked test deselected. Repaired final matrix, exact information rerun, final publication, clean headless Bennett run, and failed windowed rerun are recorded in `docs/FINAL_EVALUATION.md` and `docs/PHASE22_AUDIT.md`.
- **TESTS:** Full pure suite: 410 passed, 1 deselected. Isaac smoke: `SMOKE_PASS`. Repaired matrix: 1,680 trials and 8,402/8,402 input hashes valid. Publication: 56/56 output hashes valid.
- **MEASUREMENTS:** Clean headless S16 run has all 12 acceptance booleans true, five route points, four findings, zero collisions, covariance growth 0.608894 m², estimator RMSE 0.217487 m, weather force 0.044256 N, one shield intervention, and final FSM state `COMPLETE`.
- **FAILURES:** The clean windowed visual rerun crashed in the Isaac PhysX CUDA shim before writing a receipt; the professional visual/UI gate remains unproven. RL P/B/BS mission success remains negative.
- **FIXES:** Added paper-ready outline, criterion-by-criterion evidence ledger, explicit claim audit, final-result README wording, and reproducibility blocker record.
- **COMMIT:** Main checkout is clean at `2a8deaa`; final documentation/hash traversal and byte-identical publication follow-up are committed.
- **REMAINING:** Keep PRAHARI v1.0 release status failed until the visualizer/CUDA blocker is resolved or explicitly accepted; do not overstate learned-policy autonomy.
