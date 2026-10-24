# Open source: what it is, what it uses, what it does not include

Saarthi / PRAHARI is released under the [Apache License 2.0](../LICENSE). Anyone may
use, modify and redistribute it, including commercially, under the licence terms.

## What is open and runs without any NVIDIA software

| Part | What it covers | How to run it |
|---|---|---|
| Autonomy | Table-driven FSM, DFA/NFA engine, 110-pair dispatch audit, shortest witnesses, minimized DFA | `scripts\verify_projects.bat` |
| Safety shield | Properties P1-P8, paired shielded/unshielded counterexample | same |
| Sensing, estimation, planning | Sensor suite, belief estimator, fault injection, classical planner | pytest |
| Inspection | Readiness gate, detector, evaluator, reports | pytest |
| C flight blackbox | Bounded-RAM recorder, CRC-16, BBX1 format, benchmark | `scripts\blackbox.bat` |
| Embedded shield, flight-controller SITL | Host-compiled C and its equivalence tests | pytest, `scripts\run_sitl.bat` |
| CI | Same verification on every push and pull request (Ubuntu, CPU only) | GitHub Actions |

This is the part a reviewer can reproduce on any laptop, with no GPU and no licence
click-through.

## What is used for the 3D simulation, and under what terms

| Component | Role | Licence (verify at the source before quoting) |
|---|---|---|
| NVIDIA Isaac Lab 3.0 | Robot learning framework, Crazyflie articulation | BSD-3-Clause |
| NVIDIA PhysX 5 | Rigid-body and articulation physics | BSD-3-Clause |
| OpenUSD (`pxr`) | Scene description for world, materials, overlays | open source (Apache-style) |
| NVIDIA Isaac Sim 6.x | Renderer and Kit runtime | Source is published on GitHub under Apache-2.0, but the prebuilt binary used here bundles NVIDIA Omniverse Kit and other NVIDIA software under NVIDIA's own terms. The launcher accepts that EULA. |
| Crazyflie USD asset | Vehicle model, fetched from NVIDIA's asset server and cached | NVIDIA terms. **Not stored in this repository.** |
| PyTorch | Tensor maths, PPO training | BSD-style |
| PyYAML, pytest | Configuration, tests | MIT |
| matplotlib, Pillow, usd-core | Plots, images, offline USD tests | matplotlib licence, HPND, Apache-style |
| OpenStreetMap | Campus boundary | ODbL; attribution required |

So the **simulation visuals depend on NVIDIA's runtime**; the research, safety logic,
recorder and tests do not. We say this plainly rather than calling the whole stack
"open source".

## What this repository deliberately excludes

Isaac assets, shader and texture caches, trained models, generated logs and build
output (see `.gitignore` and `AGENTS.md`). Procedural textures are generated locally by
our code, not shipped.

## Attribution and reuse

- Copyright and licence terms: `LICENSE`, `NOTICE`.
- If you build on this, keep the `NOTICE` file and state your changes (Apache-2.0 section 4).
- OpenStreetMap data used for the campus boundary: (c) OpenStreetMap contributors, ODbL.
- To cite the project, use the repository URL and the commit hash from the run manifest
  (`manifest.json` records `git_commit`, `git_dirty` and file hashes).

## Contributing

See [CONTRIBUTING.md](../CONTRIBUTING.md).
