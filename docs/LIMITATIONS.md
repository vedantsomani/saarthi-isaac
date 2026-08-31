# PRAHARI limitations and claim boundaries

This document is the single index for limitations cited across the evaluation.

- The S0-S13 matrix is a lightweight Kit-free point-mass core; it is not PhysX or
  the Bennett world.
- The repaired matrix integrates the bounded diagonal EKF covariance path, but the
  lightweight core is still not PhysX or the Bennett world.
- `safety_violation` in the repaired matrix is symmetric P1-P8 executed/residual
  property coverage; terminal collision-or-boundary is reported separately.
- P/B/BS training uses one checkpoint/training seed; training uncertainty is not
  estimated.
- The repaired 30-seed matrix records C=0.812 mission success, but this remains a
  lightweight-core comparator result and does not establish physical-flight
  generalization.
- S12 combines featureless texture, denial, degraded flow, and gust, so its
  texture effect is confounded.
- S14 is a finite constant-velocity abstraction, not a continuous-dynamics or
  perception soundness proof.
- HIL and embedded evidence are host/mock and host-equivalence results; no real
  Saarthi H7 bytes or MCU WCET claim is made.
- The Bennett scene uses approximate OSM boundaries and local masses; the clean
  screenshots demonstrate the rendered fallback and UI, not surveyed or
  photogrammetric campus fidelity.
- The clean headless and windowed S16 manifests have `git_dirty=false` and pass
  all twelve mission predicates. Windowed evidence uses an off-screen Win32
  `PrintWindow` capture with DPI-padding trim; this demonstrates Kit rendering on
  the host, not a physical-display or native operator-control guarantee.
- The repaired publication bundle is byte- and digest-validated (56/56 outputs;
  8,402/8,402 matrix inputs), subject to the lightweight-core boundary above.
