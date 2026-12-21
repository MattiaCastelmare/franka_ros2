# Cleanup execution log (resumable)

Authorised by the user on 2026-12-20 ("TPPC — Autonomous Overnight Cleanup"). Plan: `../TPPC_CLEANUP_PLAN.md`.

**Where things are:**
- working area: `~/franka_baseline_evidence/cleanup_20261219/` (backup, residuals, manifests, logs);
- manifest: `…/cleanup_20261219/TPPC_CLEANUP_MANIFEST.tsv`, one row per file operation.

**Resume rule:** a step marked DONE is not repeated. A step IN PROGRESS is re-run from its manifest, which is
idempotent: it skips paths already recorded as verified.

| step | status | time | notes |
|---|---|---|---|
| S0 initial state (df, git status v2, stash, worktrees, branches) | DONE | 01:58 | `initial_state/`; free 103.42 GB |
| T0 framework backup | DONE, VERIFIED | 02:05 | `worktree_snapshot/`, 192 MB; 2 201/2 201 files SHA-identical after restore from bundle + patch + tar in a scratch clone; git status identical |
| S1 fresh hashes (container delete set 62 048 files, host evidence 104 969 files) | DONE | 02:00 | `logs/S1_*.sha` |
| D4a container-only residual copy | DONE, VERIFIED | 02:03 | 1 502 files, 1.675 GB → `container_residual/<campaign>/…`, SHA-256 1 502/1 502 |
| D4b container directory deletion | DONE | 02:09 | 56 dirs + 24 loose files, 62 048 files, 79.89 GB, all re-hashed and coverage re-verified just before; 0 skipped |
| D1 snapshot deletion | DONE | 02:08 | 27 626 files, 35.75 GB, each re-hashed with its preserve twin; copy_log kept in `manifests/` |
| D2/D3 Stage-5 early copies | DONE | 02:07 | 1 622 + 1 968 files, 2.76 GB; STUB.md + CLEANUP_MAP_D*.tsv; 4 unique files kept |
| V video and intermediate-material cleanup | DONE | 02:10 | 819 files, 2.60 GB (P1 raw renders 707, P2 camera exports 24, P3 singles 51, P4 failed 3, P5 R10 cuts 34) |
| T2 lossless compression (T2a cbf_reactivity, T2b preserve, T2d residual, T2c sim_runs) | DONE | 02:10–04:55 | 8 258 files, 121.6 → 28.9 GB, 0 failed |
| R review items | R2 DONE (02:11: .ros/log archived 108 MB, 23 722 files restore-verified, deleted); R1 via V; R3–R7 kept | | |
| D5 preserve-internal duplicates of cited campaign dirs | DONE | 04:45 | 5 961 files, 2.81 GB; `CLEANUP_MAP_D5.tsv` |
| Organisation (READMEs, per-dir notes, index) | DONE | 05:00 | see report §7 |
| Verification (repo, build, tests, evidence, refs) | DONE | 05:30 | see report §8 |
| Deliverables + C-129 | DONE | 05:50 | `TPPC_CLEANUP_REPORT.md`, `TPPC_CLEANUP_EXECUTIVE_SUMMARY.md`; **cleanup complete, nothing to resume** |
| Second selective pass (C-130): videos 129 → 37, obsolete plots and temporary files | DONE, VERIFIED | 2026-12-20 evening | 7 725 files, 1.10 GB; `../TPPC_CLEANUP_SECOND_PASS.md`; nothing to resume |
