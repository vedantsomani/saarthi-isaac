# Phase 22 reproducibility audit

The independent criterion-by-criterion record is
[`PHASE22_AUDIT.md`](PHASE22_AUDIT.md). It audits source, tests, logs, metrics,
plots, commits, and documentation. The repaired research source and final Kit
evidence capture are committed cleanly at `9b375cf`; the final matrix/publication
and clean headless S16 artifacts remain loader-accepted.

The final research evidence is loader-accepted from matrix commit `2b56bff`, with
claim-clean publication bundle
`logs/final_evaluation/final_repaired_claimclean_postaudit`. The complete pure gate
was 410 passed and one Isaac-marked test deselected; the matrix manifest
independently verified 8,402/8,402 input hashes and the publication manifest
verified 56/56 output hashes. Generated logs and checkpoints remain ignored.

The clean windowed S16 companion
`logs/professor_demo/phase22_clean_windowed_printwindow_final4` has
`git_dirty=false`, all twelve acceptance booleans true, four findings, zero
collisions/safety violations, four native Kit-window captures, and four labeled
renderer panels. Its four PNGs were directly inspected for dashboard, Kit UI, and
renderer content. The clean CUDA headless companion
`phase22_clean_headless_postcommit_cuda_retry` provides unattended reproduction
without desktop capture.

The exact frozen commands are in [`FINAL_EVALUATION.md`](FINAL_EVALUATION.md) and
the professor command/evidence details are in [`PROFESSOR_DEMO.md`](PROFESSOR_DEMO.md).
`scripts/reproducibility_audit.py` remains a read-only worktree-status helper;
the final source checkout is clean at the documentation commit descended from
`9b375cf` (the visual-evidence source commit). The schema-2 manifest inventories
12 artifacts; receipt `_launcher_receipt_1905513403142374726.json` matches its
manifest and summary hashes and carries all eight PNG hashes.
