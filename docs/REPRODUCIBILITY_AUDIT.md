# Phase 22 reproducibility audit

The independent criterion-by-criterion record is
[`PHASE22_AUDIT.md`](PHASE22_AUDIT.md). It audits source, tests, logs, metrics,
plots, commits, and documentation. The repaired source is committed cleanly at
`2cb1d84`; the final matrix/publication and clean headless S16 artifacts are
loader-accepted. The remaining external blocker is the host CUDA/PhysX shim,
which crashes the windowed visual rerun before its completion receipt.

The final research evidence is loader-accepted from matrix commit `2b56bff`,
with claim-clean publication bundle `logs/final_evaluation/final_repaired_claimclean_postaudit`. The
complete pure gate was 410 passed and one Isaac-marked test deselected; the
matrix manifest independently verified 8,402/8,402 input hashes and the
publication manifest verified 56/56 output hashes. Generated logs and
checkpoints remain ignored.

The exact frozen commands are in [`FINAL_EVALUATION.md`](FINAL_EVALUATION.md).
`scripts/reproducibility_audit.py` remains a read-only worktree-status helper;
the main checkout is clean at `2cb1d84`.
