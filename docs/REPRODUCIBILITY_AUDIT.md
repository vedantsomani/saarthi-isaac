# Phase 22 reproducibility audit

The independent criterion-by-criterion record is
[`PHASE22_AUDIT.md`](PHASE22_AUDIT.md). It audits source, tests, logs, metrics,
plots, commits, and documentation and records the remaining external blocker:
the earlier managed main checkout could not create `.git/index.lock`; the repaired
source is now committed cleanly at `6b2b1f7`. Kit user-directory
permissions prevent a post-commit S16 rerun.

The final research evidence is nevertheless loader-accepted from the clean local
snapshot at `466f5ab`, with evidence batch `b923046` and publication bundle
`logs/final_evaluation/final_466f5ab`. The complete pure gate was 410 passed and
one Isaac-marked test deselected; the publication manifest independently verified
56/56 output hashes. Generated logs and checkpoints remain ignored.

The exact frozen commands are in [`FINAL_EVALUATION.md`](FINAL_EVALUATION.md).
`scripts/reproducibility_audit.py` remains a read-only worktree-status helper;
its `DIRTY_WORKTREE` result on the main checkout is expected and documented, not
silently treated as a clean-commit claim.
