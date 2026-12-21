# Cleanup: executive summary (2026-12-20, C-129)

> First pass (C-129) only. The second pass (C-130) is in [`TPPC_CLEANUP_SECOND_PASS.md`](TPPC_CLEANUP_SECOND_PASS.md).

**Done. 215.9 GB recovered: free space went from 103.4 GB to 319.4 GB** (plan target ≈ 182 GB). The research
material in scope shrank from ≈ 298 GB to ≈ 81 GB. Nothing was moved, the framework is unchanged, and the backup is
verified. Details: `TPPC_CLEANUP_REPORT.md`.

## What was done

| | GB recovered | how |
|---|---|---|
| Duplicates | 119.5 | container copies of every campaign (79.9), the 26 Nov snapshot (35.7), the Stage-5 early copies (2.8), copies inside `container_preserve` of cited campaign files (2.8). All SHA-256 verified immediately before deletion |
| Lossless compression | 92.8 | 8 258 historical recordings → `*.zst` (121.6 → 28.9 GB). Every file was decompressed and checked against its SHA-256 before the original was removed |
| Historical videos | 2.6 | 355 redundant videos (per-cell raw renders, single arms already in a side-by-side, superseded camera views, failed exports) and 464 render sidecars |
| Other | 1.1 | container ROS logs archived into one verified `.tar.zst` |

Every operation is recorded, 109 805 in total, all verified, with 0 failures. The record is
`~/franka_baseline_evidence/cleanup_20261219/TPPC_CLEANUP_MANIFEST.tsv`. Each touched evidence folder also has a
`CLEANUP_20261220.md` with restore commands.

## What remains (all accessible)

- **Final campaign** `tppc_final_20261219`: complete, uncompressed and byte-identical (1 237 files). That covers the
  12 cells, 8 reruns, the videos, plots, reports, protocol, paper outline and literature review. The four reused
  unified cells are byte-identical too.
- **TPPC v0–v5 history:** reports, metrics, configurations, recordings (`.zst`), and all overview and pairwise
  videos.
- **Older campaigns:** reports, tables, configurations, recordings (`.zst`), and at least one comparison video per
  scenario. 129 historical videos are kept.
- **New entry points:**
  - `TPPC_RESEARCH_INDEX.md` (updated);
  - `~/franka_baseline_evidence/README.md`;
  - `campaigns/README.md`;
  - `paper/README.md`;
  - `real_robot/README.md`, and the empty `~/franka_baseline_evidence/real_robot/`, ready for hardware data.
- **Restore any compressed file** with `zstd -d --keep <file>.zst`.

## Framework checks

- **Backup** of the uncommitted framework: verified by rebuilding it in a scratch clone. All 2 201 files are
  identical and `git status` is identical. The original working tree was never touched.
- **Repository:** no source, config, launch or test file changed. No commit, branch change, reset or stash change.
- **`colcon build`:** 6/6 packages built. The installed code is byte-identical to before the cleanup.
- **Tests:**
  - TPPC and HOCBF tests pass, including predictive/reactive activation and HOCBF-only.
  - `franka_simulation_experiments`: 219/219.
  - `franka_experiments`: 2467 passed, 35 failed. The 35 are exactly the known pre-existing failures (F-8-2, same
    IDs as on 1 Dec); none is new.
- **Evidence:** all 7 860 archives pass `zstd -t`; a 40-file random restore matches byte for byte; 141 videos are
  readable; the documentation's evidence paths all resolve.

## Skipped (on purpose)

- **The sealed baseline and refactor evidence** (`baseline_f708991`, `refactor_*`) was not compressed, because their
  cited checksum manifests would break.
- **`franka_experiments/.../nodes/experiment_logs/`** (43 MB) was left alone: it may be real-robot data.
- **The `.git` temporary packs** (≈ 1 GB, from an interrupted fetch) were left alone: that is a git maintenance
  decision.
- **The stash patches** were saved but not test-applied, because the safety classifier blocked the scratch checkout.
  The stashes themselves are intact.

## Needs your attention

1. **The final method (TPPC v3 + switch, six campaign folders) is still uncommitted.** It is backed up and verified,
   but a commit is the durable fix. Say if you want one.
2. **Two execution incidents, both corrected (F-8-249):**
   - a manifest-writing race: 1 345 rows were rebuilt from the per-root lists;
   - an empty-directory sweep briefly removed 19 *empty* directories in the final and unified recording trees. They
     were restored from the container copy, and no file was affected.
3. **Old campaign scripts read container paths.** Those container copies are gone; `docker cp` the host copy back
   before re-running one.
