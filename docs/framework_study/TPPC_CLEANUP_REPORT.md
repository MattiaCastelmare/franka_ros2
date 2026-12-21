# TPPC cleanup report (executed 2026-12-20, checkpoint C-129)

> **Later the same day** a second, selective pass reduced the historical videos from 129 to 37 (C-130):
> [`TPPC_CLEANUP_SECOND_PASS.md`](TPPC_CLEANUP_SECOND_PASS.md). The video counts in §5 and §8 describe the first pass only.

The cleanup was approved by the user on 2026-12-19 ("Autonomous Overnight Cleanup and Final Research
Consolidation"). It starts from `TPPC_CLEANUP_PLAN.md` (C-128). Every number below was measured (V) unless
labelled otherwise.

- **Machine-readable record:** `~/franka_baseline_evidence/cleanup_20261219/TPPC_CLEANUP_MANIFEST.tsv`. It has
  109 805 operations, all verified. A gzip copy is in `cleanup/TPPC_CLEANUP_MANIFEST.tsv.gz`; the format is in
  `cleanup/TPPC_CLEANUP_MANIFEST.md`.
- **Step log:** `cleanup/CLEANUP_PROGRESS.md`.
- **Scripts:** `cleanup/scripts/`.

---

## 1. Disk usage

| quantity | before (2026-12-20 01:58) | after (≈ 05:40) |
|---|---|---|
| Free space on `/` (720.3 GB partition) | **103.42 GB** | **319.35 GB** |
| Research material in scope (repo without `franka_rl`, `datasets`, `fr3_student_sim`; `~/franka_baseline_evidence`; container `/home/user`) | ≈ 298 GB (plan §1) | **≈ 81.1 GB** (repo 32.8 incl. `sim_runs` 30.1; evidence 38.4; container 9.9) |
| Container `/home/user` | ≈ 91 GB | 9.9 GB: `tppc_final` 2.2, `tppc_unified` 1.7, `.local` 5.9 (pip packages, out of scope) |

**Actual filesystem space recovered: 215.9 GB**, measured as the change in free space reported by `df`.

The logical sizes add up to the same figure: 216.0 GB (D), to within 0.1 GB. The difference is block rounding and
the logs and notes the cleanup wrote.

| category | logical GB removed (net) | operations |
|---|---|---|
| Byte-identical duplicates | **119.5** | D4 container copies 79.9 (minus 1.7 container-only files first copied to the host); D1 26 Nov snapshot 35.7; D2/D3 Stage-5 early copies 2.8; D5 `container_preserve` copies of cited campaign files 2.8 |
| Lossless compression (zstd -10) | **92.8** | 8 258 files, 121.6 → 28.9 GB (4.2×) |
| Historical video cleanup | **2.6** | 819 files: 355 videos and 464 render sidecars (215 `.clock`, 118 sync `.json`, 68 strip `.txt`, 56 `.png`, 7 `.npy`) |
| Other | **1.1** | container `~/.ros/log`, 23 722 files (1.18 GB), packed into one verified `.tar.zst` of 0.11 GB |
| **total** | **216.0** | |

This beats the plan's target of ≈ 182 GB. Compression did better than estimated: 4.2×, against 3.3–5.1× sampled,
and it covered `.csv`, `.log` and `.tlog` as well as `.db3`.

**File counts:**
- 100 044 files deleted: 62 048 in the container, 37 996 on the host.
- 8 258 compressed.
- 1 502 copied (container-only files saved to the host before deletion).
- 23 722 archived.
- 0 skipped, 0 failed.

---

## 2. T0: backup of the current framework (VERIFIED)

The backup is in `~/franka_baseline_evidence/cleanup_20261219/worktree_snapshot/` (192 MB). It was taken before any
destructive step; the restore procedure is in `RESTORE.md` there.

| item | content |
|---|---|
| `git_all_refs.bundle` | every branch and tag; HEAD `6f0b2b4`, branch `experiment/obstacle-aware-reference` |
| `worktree_vs_HEAD.binary.patch`, `unstaged.binary.patch`, `staged.binary.patch` (empty) | binary-safe patches of the 20 modified tracked files |
| `modified_tracked_files.tar`, `untracked_files.tar` | the 20 modified and 901 untracked files. These include TPPC v3, the predictive/reactive switch, `tppc_qp.py`, `hocbf_terms.py`, all six campaign folders, `refactoring/` and the R7–R10 nodes |
| `worktree_sha256.txt` | SHA-256 of all 2 201 working-tree files (tracked plus untracked, not ignored) |
| `stash_{0,1,2}.patch`, `stash_bases.txt` | the three stashes as patches |
| `container_pip_freeze.txt`, `container_install_sha256.txt`, `container_image.txt` | environment: qpsolvers 4.3.3, osqp 0.6.7.post3, numpy 1.26.4, scipy 1.15.3 |
| `SHA256SUMS` | checksums of the backup itself |

**How it was verified (V):**
1. In a scratch directory outside the repository: clone from the bundle, check out `6f0b2b4`, apply the binary
   patch, untar the untracked files.
2. **2 201 / 2 201 files are SHA-identical** to the working tree, and `git status` is identical.
3. The original working tree was never checked out, reset or modified.
4. `SHA256SUMS` was re-checked after the cleanup: OK.

**Limitation:** the three stash patches were saved but not test-applied. That test would have needed a forced
checkout in the scratch clone, which the session's safety classifier refused. The stashes themselves are untouched
in the repository (`git stash list` is identical before and after).

---

## 3. Duplicate removal (D1–D5)

**Rule for every deletion (V):**
1. A file is removed only if byte-identical content (SHA-256) survives at a path that is kept.
2. Both hashes are recomputed immediately before removal: the file's own, and the kept copy's (or its decompressed
   stream, if the kept copy is `.zst`).
3. Paths are explicit; no wildcard deletion was used.

| step | what | files | GB | result |
|---|---|---|---|---|
| D4a | 1 502 container-only files (1.675 GB) copied to `cleanup_20261219/container_residual/<campaign>/…`, keeping the campaign path | 1 502 | 1.68 | 1502/1502 SHA-verified |
| D4b | container `/home/user/<campaign>`: 56 directories + 24 loose files | 62 048 | 79.89 | all deleted and verified. Excluded by rule: `tppc_final_20261219`, `tppc_unified_20261218`, `.local`, `.ros`, `.ignition`, `.cache` |
| D1 | `EV/container_home_user_snapshot_20261126/`: a subset of `container_preserve_20261201`, at the same paths, cited nowhere | 27 626 | 35.75 | directory removed |
| D2 | `EV/cbf_reactivity/sg_stage5_20261125/container_raw/`: copies of `container_raw_20261126/` | 1 622 | 2.18 | `STUB.md` + `CLEANUP_MAP_D2.tsv` left in place |
| D3 | `EV/cbf_reactivity/sg_stage5x_20261126/container_copy/`: copies of the campaign's own files | 1 968 | 0.58 | `STUB.md` + `CLEANUP_MAP_D3.tsv`; 2 unique files kept |
| D5 | `EV/container_preserve_20261201/home_user/{s5,e3,r2gz,cmd3,head_check_abc,s6a,s6b,s6b1,qpperf,r1,r2,m1,m3,m3b}_*`: copies of the campaign directories the documentation cites | 5 961 | 2.81 | `CLEANUP_MAP_D5.tsv` + a README note; check was content-based (`.zst`-aware) |
| R2 | container `~/.ros/log` → `cleanup_20261219/archives/container_home_user_ros_log_20261220.tar.zst` | 23 722 | 1.18 → 0.11 | every file compared after a restore |

The final campaign and the four reused unified cells (B01, B02, V301, V302r1, cells and `rec/`) were excluded from
every step, on the host and in the container (§8).

---

## 4. Lossless compression (T2)

- **Selection:** files ≥ 1 MB with extension `.db3 .tlog .csv .log .pkl .txt .tar .json`.
- **Excluded:** the final campaign, the four reused cells and their recordings, all real-robot data, the backup and
  logs of this cleanup, `SHA256SUMS*`, and the sealed baseline and refactor directories (§9).
- **Method:** one `.zst` per file (`zstd -10 --check`), so no monolithic archive.
  1. Test it with `zstd -t`.
  2. Check that the SHA-256 of the decompressed stream equals the original's.
  3. Copy the original modification time.
  4. Only then remove the original.

| root | files | before → after (GB) |
|---|---|---|
| `EV/cbf_reactivity/` (historical campaigns) | 2 524 | 36.56 → 8.23 |
| `EV/container_preserve_20261201/` | 1 988 | 27.13 → 6.77 |
| `EV/cleanup_20261219/container_residual/` | 147 | 1.48 → 0.33 |
| `franka_simulation_experiments/sim_runs/` | 3 599 | 56.45 → 13.53 |
| **total** | **8 258** | **121.62 → 28.86** |

**Restore:**
- one file: `zstd -d --keep <file>.zst`;
- a directory: `find <dir> -name '*.zst' -exec zstd -d --keep -q {} \;`.

**Lists:** each root has `COMPRESSED_FILES_<step>.tsv` (original path, `.zst` path, original SHA-256, sizes). Each
evidence directory also has `CLEANUP_20261220.md` and `CLEANUP_20261220_files.tsv`.

Later D5 removed 399 of these `.zst` files as duplicates of content kept elsewhere. All 399 are accounted for in the
manifest.

---

## 5. Historical video and render cleanup (V)

**Rules** (`cleanup/scripts/video_policy.py`). The final campaign and all real-robot material are excluded.

| rule | removed | why it is safe |
|---|---|---|
| P1 | everything under historical `videos/**/raw/` and `strips/`: per-cell intermediate renders (`.mkv`) and their sidecars (`.clock`, sync `.json`, strip `.txt`/`.png`/`.npy`) | inputs of the kept comparison videos; regenerable from the kept Gazebo state logs and `render_set.sh` |
| P2 | governor A/B/C `v1_farcam`, `v2_midcam`, `v3_unequal_windows` | superseded camera and framing experiments; the final framing is kept |
| P3 | single-arm mp4s whose content is a panel of a kept side-by-side (governor_abc, zone_fade_ab, state_governor_shp2, state_governor_onoff_viz, viz_p24piece, cmd3 on/off) | the side-by-side shows the same frames |
| P4 | cmd3 `attempt1–3` | failed exports |
| P5 | R10 unannotated `*_seed0` / `*_moving_s0`, `*_slowmo_*`, per-cell singles | annotated comparison versions are kept |
| P6 | byte-identical duplicates | a copy remains |

**Result:**
- 355 video files removed (215 `.mkv`, 112 `.mp4`, 28 `.mov`) and 464 render sidecar files, 2.60 GB in total.
- **Kept:** 129 historical videos in the evidence tree, at least one comparison per scenario in every campaign; all
  28 final-campaign videos; all 124 small pre-study videos in `sim_runs/` (0.2 GB, no duplicates, cited by root
  reports).
- 141 kept videos were opened with `ffprobe`: all readable.

---

## 6. Per-directory summary

Sizes are after the cleanup. "Videos deleted" counts `.mp4`, `.mkv` and `.gif`; the 28 `.mov` files of
governor_abc are counted in its "files deleted".

| directory | files deleted | GB deleted | videos deleted | files compressed | GB before → after | size now (GB) |
|---|---|---|---|---|---|---|
| `sim_runs (repo)` | 0 | 0.00 | 0 | 3599 | 56.45 → 13.53 | 30.12 |
| `container_home_user_snapshot_20261126` | 27626 | 35.75 | 0 | 0 | – | removed |
| `container_preserve_20261201` | 5961 | 2.81 | 0 | 1988 | 27.13 → 6.77 | 12.62 |
| `cbf_reactivity/hard_ablation_20261216` | 54 | 0.07 | 14 | 831 | 11.30 → 2.60 | 5.28 |
| `cbf_reactivity/wei_circulation_20261201` | 65 | 0.10 | 20 | 315 | 5.71 → 1.30 | 2.86 |
| `cbf_reactivity/sg_stage5_20261125` | 1622 | 2.18 | 0 | 269 | 2.44 → 0.53 | 1.24 |
| `cbf_reactivity/r9_deformed_path_20261214` | 54 | 0.08 | 18 | 265 | 4.51 → 0.98 | 2.09 |
| `cbf_reactivity/o1_executor_20261201` | 0 | 0.00 | 0 | 151 | 2.73 → 0.60 | 1.31 |
| `cbf_reactivity/sg_stage5x_20261126` | 1968 | 0.58 | 0 | 188 | 1.46 → 0.33 | 1.01 |
| `cbf_reactivity/r5_e123_20261202` | 18 | 0.03 | 6 | 73 | 1.45 → 0.32 | 0.61 |
| `cleanup_20261219` (container residual) | 0 | 0.00 | 0 | 147 | 1.48 → 0.33 | 0.95 |
| `cbf_reactivity/opt_diag_20261201` | 0 | 0.00 | 0 | 68 | 1.31 → 0.27 | 0.61 |
| `cbf_reactivity/governor_abc_20261123` | 145 | 0.83 | 75 | 0 | – | 0.03 |
| `cbf_reactivity/tppc_unified_20261218` (4 reused cells excluded) | 86 | 0.12 | 14 | 63 | 0.89 → 0.20 | 0.86 |
| `cbf_reactivity/r10_hocbf_terms_20261215` | 82 | 0.09 | 50 | 52 | 0.87 → 0.20 | 0.46 |
| `cbf_reactivity/minimal_arch_20261218` | 48 | 0.06 | 12 | 65 | 0.87 → 0.20 | 0.43 |
| `cbf_reactivity/tppc_on_off_20261218` | 24 | 0.04 | 4 | 48 | 0.71 → 0.16 | 0.30 |
| `cbf_reactivity/viz_p24piece_20261201` | 28 | 0.12 | 14 | 29 | 0.56 → 0.13 | 0.30 |
| `cbf_reactivity/zone_fade_ab_20261124` | 50 | 0.42 | 25 | 0 | – | 0.01 |
| `cbf_reactivity/cmd3_governor_20261123` | 5 | 0.04 | 5 | 30 | 0.52 → 0.15 | 0.29 |
| `cbf_reactivity/state_governor_shp2_20261124` | 80 | 0.35 | 40 | 0 | – | 0.01 |
| `cbf_reactivity/r7_reference_20261214` | 12 | 0.02 | 4 | 24 | 0.41 → 0.09 | 0.19 |
| `cbf_reactivity/viz_opt_ab_20261201` | 6 | 0.01 | 2 | 14 | 0.23 → 0.05 | 0.11 |
| `cbf_reactivity/state_governor_onoff_viz_20261125` | 28 | 0.18 | 14 | 0 | – | 0.01 |
| `cbf_reactivity/r8_memory_20261214` | 9 | 0.01 | 3 | 12 | 0.21 → 0.04 | 0.10 |
| `cbf_reactivity/tppc_v0_3scen_20261214` | 9 | 0.01 | 3 | 12 | 0.21 → 0.05 | 0.10 |
| `cbf_reactivity/link_speed_20261218` | 16 | 0.02 | 4 | 12 | 0.18 → 0.04 | 0.09 |
| `cbf_reactivity/tppc_final_20261219` | **0** | 0 | 0 | **0** | – | 1.87 (untouched) |
| `baseline_f708991`, `refactor_*`, `integration_*`, `cbf_monoliths_prep_*` | 0 | 0 | 0 | 0 | – | 3.4 (unchanged) |

---

## 7. Organisation (nothing moved)

No directory was relocated, because about 450 documentation references point to the existing paths. Instead:

| new file | role |
|---|---|
| `~/franka_baseline_evidence/README.md` | map of every evidence directory: ACTIVE, real robot, cleanup record or HISTORICAL; compressed-file restore; container note |
| `~/franka_baseline_evidence/real_robot/{raw,videos,metrics,reports}/` + `README.md` | empty location for the hardware phase |
| `docs/framework_study/real_robot/README.md` | hardware records: protocol pointer, shipped hardware configuration, the known `publish_task_preview` gap, planned session files |
| `docs/framework_study/paper/README.md` | paper material index: outline, literature, derivations (final report ch. 5–7), figures, tables, videos (no copies) |
| `docs/framework_study/campaigns/README.md` | ACTIVE vs historical status of the six campaigns, and the container-path note |
| `CLEANUP_20261220.md` + `CLEANUP_20261220_files.tsv` in 27 evidence directories | what changed there, with restore commands |
| `EV/container_preserve_20261201/README.md` (appended) | compression and D5 note |
| `TPPC_RESEARCH_INDEX.md` (updated) | status labels, compressed-path rule, video-cleanup note, new locations, change log |

---

## 8. Verification

### 8.1 Repository integrity (V)

- HEAD `6f0b2b4`, branch `experiment/obstacle-aware-reference`; branches, worktrees and the three stashes are all
  **identical** to `initial_state/`.
- **`git status`:** the only differences from the initial 921 lines are 11 new untracked documentation files under
  `docs/framework_study/`. These are the READMEs, the cleanup scripts and this cleanup's own documents.
- **Working-tree files:** of the 2 201 files hashed in T0, **2 200 are byte-identical**. The one changed file is
  `TPPC_RESEARCH_INDEX.md`, updated on purpose. **No source, launch, config or test file changed.**
- **No commit, push, merge, checkout, reset or branch change.** Nothing ran `git clean` or pruned Docker.

### 8.2 Framework functionality (V)

| check | result |
|---|---|
| `colcon build --base-paths src --packages-select franka_msgs franka_ign_ros2_control franka_rt_controllers franka_simulation franka_experiments franka_simulation_experiments --cmake-args -DCMAKE_BUILD_TYPE=Release` (container) | **6/6 packages finished**, 7.0 s |
| Installed `.py` and `.yaml` of `franka_experiments` and `franka_simulation_experiments`, compared with the pre-cleanup install hash list | **identical** |
| TPPC and HOCBF tests: `test_tppc_qp.py` (predictive/reactive activation, v3 row, zero-weight, off ⇒ HOCBF-only), `test_tppc_study.py`, `test_tppc.py` (v0–v2), `test_hocbf_terms.py`, `test_hard_campaign_box.py`, `test_minimal_campaign_box.py` | all pass (78 passed in the batch; the 8 failures in that batch are the known launch-golden set below) |
| `franka_simulation_experiments` full suite | **219 passed, 0 failed** (22 deselected as before) |
| `franka_experiments` full suite | **2467 passed, 35 failed, 9 skipped**. The 35 failing IDs are **exactly** the known pre-existing set (F-8-2): identical, test by test, to the list recorded on 2026-12-01 (`wei_circulation_20261201/logs/fe_failed_r4.txt`). The causes are a stale launch golden (F-8-1) and modules not wired into any node; **none is new** |
| Imports (`tppc_qp`, `tppc`, `hocbf_terms`, `cbf_state_rows`, `cbf_hard_limits`, `config`, `cbf_safety_filter`, `pentagon_qddot_commander`, `real_time_distance`) | OK |
| `ros2 launch … --show-args` for `gz_cbf_stack.launch.py` and `torque_control_stack.launch.py` | both resolve (60 and 166 arguments) |
| Installed `fr3_control.yaml` | shipped defaults unchanged: `tppc_enabled: false`, `tppc_formulation: 'bias'`, `tppc_activation: 'predictive'`, `link_speed_rows_enabled: true`. The switch accepts `bias \| row \| objective \| row_task` and `predictive \| reactive`, so all earlier TPPC versions remain selectable |

No simulation or hardware run was launched.

### 8.3 Experimental evidence (V)

| check | result |
|---|---|
| Final campaign + the four reused cells on the host: 1 562 files against the pre-cleanup SHA-256 list | **1 562 / 1 562 identical**; no file or directory newer than the cleanup start (see §10 for one corrected incident) |
| Container `/home/user/tppc_final_20261219`, `tppc_unified_20261218` | no file changed since the cleanup start; the 2 242 files that also exist on the host are byte-identical |
| Main videos (`final3_*`, the unified overview and pairwise videos, all historical videos kept) | 141 / 141 readable by `ffprobe` |
| `zstd -t` on every `.zst` | **7 860 / 7 860 OK**. 8 258 compressed minus 399 removed by D5 (each accounted for), plus the ros-log archive |
| End-to-end restore of 40 random `.zst` (seed 20261220, all four roots) | 40 / 40 decompressed streams equal the original SHA-256 and size |
| Documentation references to evidence paths: 160 `~/franka_baseline_evidence/…`, 71 relative evidence paths and 41 container paths, all checked by `cleanup/scripts/check_refs.py` | every concrete path exists, exists as `.zst`, or is a deleted container copy (by design). The 2 unresolved strings predate the cleanup: a range `01…03`, and a shortened file name (`ADDENDUM_01.md` for `ADDENDUM_01_analysis_json_fix.md`) |
| Backup `SHA256SUMS` re-check | OK |

---

## 9. Skipped or left untouched, and why

| item | decision | reason |
|---|---|---|
| `EV/baseline_f708991/`, `EV/refactor_*`, `EV/integration_*` (≈ 0.76 GB of `.db3`) | not compressed | sealed evidence of the framework study; their `SHA256SUMS`/`SEALED_AT` manifests are cited verbatim. Saving at most ≈ 0.6 GB did not justify invalidating them |
| R5 `franka_experiments/franka_experiments/nodes/experiment_logs/` (43 MB, 28 Apr logger runs, possibly hardware) | untouched | possibly real-robot data, and inside the source tree; ambiguous |
| R4 Wei Docker image, R6 worktree, R7 nodes | kept | plan recommendation: in use, or part of the code |
| `sim_runs/` videos (124, 0.2 GB) | kept | no duplicates; cited by the root reports; negligible size |
| Small duplicate reports (`REPORT_R5_E0.md` = `refactoring/R5_E0_DECOMPOSITION.md`; PREREGISTRATION copies; `head_check` source snapshot) | kept | kilobytes; removing them would break citations; §7 of the spec puts completeness first |
| Container `/home/user/.local` (5.9 GB pip packages) | kept | the runtime environment, not research data |
| `.git` `tmp_pack_*` (≈ 1 GB, from an interrupted fetch) | **not touched; reported** | git internals: removing them is a git maintenance decision for the user (`git gc` / `git prune`) |
| Stash patch apply-test | not done | the safety classifier refused the forced checkout in the scratch clone; the stashes are intact |

---

## 10. Incidents during execution (both corrected; recorded as F-8-249)

1. **A manifest race.**
   - **What happened:** during T2a, a second writer appended to the manifest while it was being rewritten, and
     1 345 compression rows were lost from it.
   - **What was lost:** only those rows. Each `.zst` is present, and the per-root `COMPRESSED_FILES_T2a.tsv` was
     complete.
   - **Fix:** the rows were rebuilt from that list (marked `reconstructed`). After the fix the manifest count equals
     the compression logs for all four roots.
2. **Empty directories inside the protected trees.**
   - **What happened:** an empty-directory sweep over `EV/cbf_reactivity` (meant for the emptied `videos/raw/`
     folders) also removed 19 **empty** directories inside the final and unified `rec/` trees. They were the empty
     `logger/…_bag_02_dynamic_test` folders the recording wrapper leaves. No file was affected.
   - **Fix:** all 19 were recreated, with their parents' modification times, from the container's intact copy
     (`logs/VER_restored_dirs.txt`).
   - **Check:** afterwards nothing in the final campaign or the four reused cells is newer than the cleanup start.
   - **Not restored:** 7 empty directories elsewhere in historical campaigns; there was no reference to restore them
     from, and they held no data.

---

## 11. Remaining issues for the user

1. **The final method is still uncommitted (F-8-247).** The verified backup reduces the risk, but a commit remains
   the durable fix. It needs your explicit go-ahead.
2. **35 known test failures (F-8-1, F-8-2):** unchanged and pre-existing; they are not cleanup-related.
3. **The `.git` `tmp_pack` garbage (≈ 1 GB):** your call.
4. **R5 `experiment_logs/` (43 MB):** decide whether it is hardware data. If so, move it to `EV/real_robot/` by hand.
5. **Old campaign scripts read container paths.** Their `/home/user/<campaign>` copies were deleted. To re-run one,
   `docker cp` the host evidence back first, or change its path; restore `*.zst` first.
