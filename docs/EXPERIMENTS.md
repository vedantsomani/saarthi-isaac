# Experiment Methodology

## Objective

Compare three controller architectures under identical missions and perturbations:

- **A:** classical geometric controller + deterministic FSM (v0.1 baseline);
- **B:** reinforcement-learning controller;
- **C:** hybrid FSM + learned local policy.

The arena, vehicle asset, physics timestep, waypoint definitions, safety envelope, logger, and success criteria must remain fixed across variants unless the experiment explicitly studies one of them.

## Baseline protocol

1. Run the stock simulator smoke test after environment changes.
2. Run unit tests before every experiment batch.
3. Record the Git commit, Isaac Sim build, Isaac Lab revision, driver, GPU, YAML configs, controller/policy identifier, and random seed.
   GNSS-fault runs also retain canonical realized-plan JSON, its plan/config hashes,
   and the merged effective denial schedule.
4. Execute at least 30 missions per condition for statistical comparison; use paired seeds across A/B/C.
5. Retain failed and `FAILSAFE` runs.
6. Report mean, standard deviation, median, 95% confidence interval, and per-seed outcomes.

## Outcomes

Primary:

- mission success rate;
- collision rate;
- waypoint success rate;
- `FAILSAFE` rate.

Secondary:

- trajectory RMSE, mean error, and maximum error;
- mission completion time;
- maximum speed/tilt and control saturation;
- obstacle clearance and avoidance time;
- FSM transition count and unexpected transition frequency;
- simulation FPS, real-time factor, GPU memory, and CPU/process memory.

## Planned perturbation matrix

Add one perturbation family at a time before factorial combinations:

| Family | Example levels |
|---|---|
| Sensor noise | 0, low, medium, high Gaussian position/range noise |
| Wind | steady vectors and bounded gust profiles |
| Sensor dropout | short bursts and sustained loss |
| Measurement delay | 0–300 ms fixed and jittered latency |
| GPS denial | selected mission segments with local sensing only |
| Motor degradation | 5–30% thrust loss on one motor |
| Obstacle randomization | bounded positions, sizes, and counts |
| Domain randomization | mass, inertia, friction, lighting, and sensor parameters |

## Fairness controls

- Do not let a learned variant bypass the same thrust/moment limits.
- Keep safety/FSM authority identical when comparing A and C.
- Separate policy inference time from simulator time.
- Avoid selecting only successful checkpoints or runs.
- Freeze final evaluation seeds before comparing variants.

## v0.1 reference

Final acceptance runs 3–5 were deterministic and identical in path/error statistics: success 100%, collisions 0, waypoint rate 100%, mission time 26.2 s, nine transitions, and trajectory RMSE 1.4154 m. These runs validate system plumbing, not statistical robustness; perturbations and randomized trials are future work.
