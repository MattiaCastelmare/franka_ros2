# TPPC: cleanup and consolidation plan (2026-12-19)

**Status:** PLAN ONLY. Nothing has been deleted, moved or compressed. Every operation below waits for the user's
explicit approval (§10), tier by tier.

Evidence labels as in `00_INDEX.md` §2:
- **V** verified (measured on disk today);
- **D** derived (computed from V figures);
- **I** inferred;
- **U** unverified.

Sizes are decimal GB (10⁹ bytes); `du -h` shows GiB, about 7 % smaller.

Companion files (written now, non-destructive):
- `TPPC_RESEARCH_INDEX.md`: the central entry point.
- `cleanup/inventory/`:
  - `evidence_dirs.md`: one row per evidence directory;
  - `container_home_user.md`: one row per container directory;
  - `container_dup.tsv`;
  - `container_unique_files.txt`: the 1 916 container files with no host copy.

---

## 1. Summary

| | GB | label |
|---|---|---|
| Research material in scope today (repo without RL/datasets, host evidence, container `/home/user`) | **≈ 298** | V |
| … of which the **active** framework and final evidence (§4) | ≈ 17 | D |
| Tier 1: delete **byte-identical duplicates** (SHA-256 verified), no information lost | **≈ 117 net** | V/D |
| Tier 2: **lossless zstd compression** of historical rosbags (≈ 89 GB of `.db3`) | **≈ 62–71** | D (sampled ratio 3.3–5.1×) |
| Archive after Tiers 1+2 (historical, kept in place) | ≈ 96 | D |
| Free disk now / after Tiers 1+2 | 103 / ≈ 285 of 720 | V / D |

**What drives the waste (V):**
1. **The container's `/home/user`: 91 GB.** 78.2 GB of it is byte-identical to host copies, because every campaign
   was `docker cp`-ed to `~/franka_baseline_evidence` and the container copy was never removed.
2. **`container_home_user_snapshot_20261126/`: 35.75 GB.** All 27 626 of its files are byte-identical, at the same
   relative paths, in the later `container_preserve_20261201/`. No document cites the snapshot.
3. **Uncompressed rosbags: 71.7 GB in the evidence tree and 40.0 GB in `sim_runs/`.** SQLite rosbags compress
   3.3–5.1× with zstd (8 sampled bags).

**No unique raw data is proposed for deletion.**
- Every DELETE in Tier 1 removes a copy whose SHA-256 exists elsewhere on the host.
- The 1.67 GB that exists only in the container is **copied to the host first**.

**The largest risk found is not disk usage (F-8-247).** The final method exists only as **uncommitted**
working-tree changes on `experiment/obstacle-aware-reference`: 20 modified and 24 untracked files, including
`tppc_qp.py`, `hocbf_terms.py`, their tests and every campaign directory.
- A single accidental `git checkout` or `git stash` would lose TPPC v3.
- Step T0 (§8) takes a verified snapshot.
- A commit is recommended, but it needs your separate authorization.

---

## 2. Scope and method

**Inspected:**
- `~/Git/franka_ros2`: all of it by size; contents for the research parts.
- `~/franka_baseline_evidence/`: everything.
- The `franka_ros2` container: `/home/user`, `/ros2_ws/{build,install,log}`.
- Docker images and build cache, by size only.
- Git branches, worktrees and stashes, read-only listing.

**Deliberately not inspected beyond their size, and untouched by this plan** (other research lines or other
people's work):

| path | GB | why out of scope |
|---|---|---|
| `franka_rl/` (models 20, runs 5.5) | 26.8 | Safe-RL research line (SAC policies), gitignored |
| `datasets/` (irim2, bags 01/02, hand tracker) | 28.3 | perception datasets of the IRIM/DepthCBF line, gitignored |
| `fr3_student_sim/` | 0.49 | student package (branch `fr3-student-sim`) |
| `franka_experiments/docs/paper_draft/` | 0.19 | the DepthCBF paper draft (gitignored); paper material, kept |
| Docker image `kuka-thales:humble` | 7.3 | unrelated project |

**Duplicate detection:**
- SHA-256 of every file in the container's `/home/user` (65 377 files), in `~/franka_baseline_evidence` (49 686
  files plus the two container snapshots, 55 282) and in `sim_runs/` (66 260 files).
- A file counts as "covered" only if a byte-identical file (same SHA-256) exists at a path that this plan keeps.
- The hash lists were computed today. Execution re-hashes before every deletion (§8).

---

## 3. Inventory

### 3.1 Repository `~/Git/franka_ros2` (123 GiB)

| path | GB | tracked? | content | class |
|---|---|---|---|---|
| `franka_experiments/`, `franka_simulation_experiments/` (without `sim_runs`), `franka_simulation/`, `franka_msgs/`, `franka_rt_controllers/`, … | ≈ 1.2 | yes | **the active framework** (code, launch, config, tests) | KEEP |
| `docs/framework_study/` | 0.034 | partly (campaigns untracked) | framework study, refactoring records, 6 campaign directories | KEEP (§7 organisation) |
| `.git/` | 1.2 | – | history, 3 stashes, 2 worktrees | KEEP (never touched) |
| `franka_simulation_experiments/sim_runs/` | **73.0** | no (gitignored) | Gazebo runs of 24 Oct–16 Nov 2026 (233 entries, 136 loose scripts and logs). Types: `.db3` 40.0, `.csv` 15.3, `.npz` 12.5, `.log` 2.95, `.png` 1.7 | ARCHIVE in place, bags compressed (T2-c) |
| `franka_experiments/franka_logs/` | 0.67 | 1 file | **real-robot** logs, Sep–Nov 2026; unique | KEEP |
| `franka_experiments/franka_experiments/nodes/experiment_logs/` | 0.042 | no | 9 logger directories of 28 Apr 2026, written inside the package | REVIEW (R5) |
| `franka_experiments/Videos/` (0.059), `Papers/` (0.021) | 0.08 | no | demo video, literature PDFs | KEEP |
| `franka_description/` (0.25), `libfranka/` (0.035), `log/` | 0.29 | no | upstream checkouts and colcon logs | KEEP (not research material) |
| root `*.md` (ARCHITECTURE, OPEN_ISSUES, SSB_*, FLACCO_…, OSCBF_…, CBF_QP_…) | < 0.001 | yes | pre-study documents, tracked | KEEP (CLAUDE.md: existing docs read-only); indexed as historical |

**`sim_runs/`: the 15 subdirectories that documents cite** (they keep their paths; their bags are compressed,
not removed): `batches` (13 GiB), `20261106`, `jac_audit_claude`, `exp_minimal_vs_full_20261102`,
`ball_position_sweep_20261104`, `ra3`, `flacco_depth_space_20261104`, `phase1_static_baseline_20261102`,
`minimal_l1_slack_20261104`, `task1_safe_fallback_20261104`, `ra2`, `rb3`, `leakfix_20261106`, `20261024`.

The cited files are in the framework-study chapters, `00_INDEX.md`, `SIMULATION_VALIDATION_PROTOCOL.md`,
`validation/00_baseline/*`, the tools READMEs, root `OPEN_ISSUES.md`, `FLACCO_DEPTH_SPACE_REPORT.md`,
`SSB_VALIDATION_REPORT.md` and `FRAMEWORK_COMPLETE_TECHNICAL_GUIDE.md`.

### 3.2 Host evidence `~/franka_baseline_evidence/` (130.0 GB, 104 969 files)

The full table is `cleanup/inventory/evidence_dirs.md`, with GB, files, `.db3` GB, raw-video GB, the number of
document references and the class per directory. In short:

| group | GB | class |
|---|---|---|
| `cbf_reactivity/tppc_final_20261219` | 1.87 | **KEEP**: final campaign (cells, `rec/`, videos, raw and unpatched renders) |
| `cbf_reactivity/tppc_unified_20261218` | 1.67 | **KEEP** uncompressed: the final campaign *reuses* B01, B02, V301 and V302r1 from it |
| TPPC line, historical: `hard_ablation_20261216` (14.05), `wei_circulation_20261201` (7.36), `r9_deformed_path` (5.71), `r5_e123` (1.77), `r10_hocbf_terms` (1.22), `minimal_arch` (1.15), `tppc_on_off` (0.89), `r5_e0_decomposition` (0.83), `r7_reference` (0.53), `r8_memory` (0.28), `tppc_v0_3scen` (0.27), `link_speed` (0.26) | 34.3 | ARCHIVE in place (bags compressed) |
| pre-TPPC CBF reactivity: `sg_stage5`, `o1_executor`, `sg_stage5x`, `opt_diag`, `governor_abc`, `viz_p24piece`, `cmd3_governor`, `zone_fade_ab`, `compute_opts`, `state_governor_*`, `viz_opt_ab`, `profiling_p24piece`, `sg_rootcause`, `governor_default_off`, `zone_fade_default_off`, `tangential_audit` | 16.7 | ARCHIVE in place (bags compressed); two internal duplicates DELETE (§5) |
| framework-study baseline and refactors: `baseline_f708991`, `refactor_r1_*`, `refactor_r2`, `integration_humble_mattia_20261120`, `cbf_monoliths_prep_20261120` | 3.4 | ARCHIVE in place, as is (cited 70× by the study, small) |
| `container_preserve_20261201/` | 35.79 | ARCHIVE: the **canonical host copy** of all container data up to 1 Dec, with a SHA-256 manifest verified against the container; bags compressed |
| `container_home_user_snapshot_20261126/` | 35.75 | **DELETE**: a byte-identical subset of the above (§5, D1) |

### 3.3 Container `franka_ros2` (writable layer 88 GB)

- `/home/user`: 91.1 GB, made of:
  - 59 campaign directories, 83.8 GB, 65 377 files;
  - `.local`: 6.1 GB of pip packages, **needed at runtime**;
  - `.ros/log`: 1.3 GB, 23 722 ROS log directories since 23 Oct.
- `/ros2_ws`: `build` 1.1 GB, `install` 0.03 GB, `log` 0.14 GB. These are needed to run, so they are KEEP.
- The repository is bind-mounted at `/ros2_ws/src`, so it is not a copy.

Per container directory (`cleanup/inventory/container_home_user.md`):
- **56 of 59 directories** are covered on the host. Covered means 78.24 of their 79.91 GB is byte-identical to host
  files that this plan keeps.
- The other **1.67 GB (1 916 files)** exist only in the container. They are listed in
  `container_unique_files.txt`.
- **Those 1.67 GB are mostly raw data of failed or retried cells**, kept because a failed experiment is not unneeded
  data (spec §5):
  - `hard_ablation` bags, logger and truth of 5 cells, 1.0 GB, e.g. the `E003_M2_s0_A0` attempt before its retry;
  - `r9_deformed_20261214/rec`, 0.24 GB;
  - `o1_20261201/smoke`, 0.12 GB;
  - `r10_hocbf` cell R01, 0.08 GB;
  - the analysis `series/` and `analysis/` products of the last five campaigns, about 0.05 GB.
- **KEEP in the container:**
  - `tppc_final_20261219` (2.19 GB);
  - `tppc_unified_20261218` (1.75 GB). Its scripts read `/home/user/tppc_unified_20261218` (`OLD_CR`).
  - `.local`;
  - `/ros2_ws` build products.

### 3.4 Docker

| item | GB | class |
|---|---|---|
| image `franka_ros2-franka_ros2:latest` + the running container | 10.2 + layer | KEEP |
| image `wei-diffopt-hocbf:b0f0a11` (Wei et al. reference implementation, R4 study) | 3.4 | REVIEW (R4) |
| image `kuka-thales:humble` | 7.3 | out of scope, untouched |
| build cache (40.7 GB, only 0.03 reclaimable: shared with the images) | – | untouched |

### 3.5 Git (read-only)

**Branches:**
- `experiment/cbf-reactivity` and `experiment/obstacle-aware-reference` (current) point to the **same commit**
  `6f0b2b4`;
- `humble-mattia` `34d8daa`;
- remote branches of other people (`dani-thesis`, `tesi_federico_urbini`, `thesis_TAS`, `fr3-student-sim`).

**Worktree:** `~/Git/franka_ros2_previous`, detached at `72d2753` "New calibration" (2026-09-01), 4.2 MB, clean.

**Stashes:**
1. `stash@{0}` OPEN_ISSUES.md of 7 Nov;
2. `stash@{1}` P1–P4 gates of 29–30 Oct;
3. `stash@{2}` WIP.

**Working tree:** 20 modified and 24 untracked paths. These hold the whole TPPC line, R4–R10 and the six campaigns
(F-8-247).

**Nothing in Git is deleted, rewritten, switched or committed by this plan.**

---

## 4. KEEP: active framework and final evidence (≈ 17 GB, untouched)

| what | where | GB |
|---|---|---|
| **Final method code:** TPPC v3 `row` formulation (`utils/tppc_qp.py`); predictive and reactive activation (`tppc_activation`, `utils/tppc.py`, `nodes/cbf_safety_filter.py`); the HOCBF rows (`cbf_state_rows.py`, `cbf_hard_limits.py`, `hocbf_terms.py`); perception (`real_time_distance` + modules); nominal controller (`pentagon_qddot_commander`); config `fr3_control.yaml`; launches `torque_control_stack`, `gz_cbf_stack`; scenarios `scenarios.yaml` (`pentagon_on_path`, `pentagon_lateral_osc`, the M2 speed variant, X1 box); tests | repo (working tree, partly uncommitted) | ≈ 1.2 |
| Comparators in the same code: HOCBF-only (`tppc_enabled=false`), v0/v1/v2/v4/v5 (`tppc_formulation`, `tppc_qp_row`, `tppc_policy`) | same files, opt-in flags | – |
| Final documents: `TPPC_FINAL_RESEARCH_REPORT.md`, `TPPC_FINAL_EXECUTIVE_SUMMARY.md`, `TPPC_REAL_ROBOT_EXPERIMENTAL_PROTOCOL.md`, `TPPC_PAPER_OUTLINE.md`, `LITERATURE_REVIEW.md`, `CAMPAIGN_PLAN.md`, `CAMPAIGN_PROGRESS.md`, `EXPERIMENT_MATRIX.csv`, `RESULTS.csv`, `CHECKPOINT.json`, `analysis/`, `metrics/`, `manifests/`, `plots/`, `scripts/`, `code_changes.patch` | `docs/framework_study/campaigns/tppc_final_20261219/` | 0.008 |
| Mathematical and configuration documentation: `TPPC_COMPLETE_MATHEMATICAL_AND_EXPERIMENTAL_REPORT.md`, `TPPC_EXECUTIVE_SUMMARY.md` (v0–v5 history); `refactoring/TPPC_REFERENCE_CONFIG.md`, `TPPC_CURRENT_STATUS_AND_FORMULATION.md`, `TPPC_REF_ARCHITECTURE_AUDIT.md`, `R4`–`R10` records | `campaigns/tppc_unified_20261218/`, `refactoring/` | 0.02 |
| Framework architecture: chapters `01`–`16`, `00_INDEX.md`, `PROGRESS.md`, `CHECKPOINTS.md`, ledger | `docs/framework_study/` | 0.01 |
| **Final simulation evidence:** all 12 cells of record and the 8 phase-V reruns (including those that did not reproduce), state logs, parameter dumps, manifests, `videos/final3_*`, `videos/raw/` and `raw/unpatched/` (the tooltip-patch originals) | `~/franka_baseline_evidence/cbf_reactivity/tppc_final_20261219/` | 1.87 |
| Reused cells of record B01, B02, V301, V302r1 (and the rest of the unified campaign, which the comprehensive report cites) | `~/franka_baseline_evidence/cbf_reactivity/tppc_unified_20261218/` | 1.67 |
| Container working copies of the two campaigns (runner, renders and `metrics --all` read them) | container `/home/user/tppc_{final_20261219,unified_20261218}` | 3.94 |
| Runtime: container `.local` (pip, qpsolvers/osqp lock) and `/ros2_ws/{build,install}` | container | 7.3 |
| Real-robot logs | `franka_experiments/franka_logs/` | 0.67 |

---

## 5. DELETE (Tier 1): verified duplicates, about 117 GB net

Every row is a copy, not the last copy. At execution each file is re-hashed and deleted **only if** its SHA-256 is
found at a surviving path, which is recorded in the deletion manifest. A non-matching file aborts that row.

| id | exact path | description | GB | reproducible? | equivalent copy (verified today) | consequence of removal |
|---|---|---|---|---|---|---|
| **D1** | `~/franka_baseline_evidence/container_home_user_snapshot_20261126/` | container `/home/user` snapshot of 26 Nov (36 dirs, 27 627 files) | 35.75 | n/a (copy) | `container_preserve_20261201/home_user/<same relative path>`: **27 626/27 626 identical** (the 27 627th is the snapshot's own `copy_log.txt`, kept in the manifest) | none. Not cited by any document or script (grep, V) |
| **D2** | `~/franka_baseline_evidence/cbf_reactivity/sg_stage5_20261125/container_raw/` | first container copy of Stage 5 (25 Nov) | 2.18 | n/a (copy) | `container_raw_20261126/`, `container_preserve_20261201/`, `sg_rootcause_20261125/`: all files except its `SHA256SUMS.txt` | PROGRESS.md and CHECKPOINTS.md name the directory once each. **A `STUB.md` stays at the path** with the old `SHA256SUMS.txt` and the manifest (path → hash → surviving copy) |
| **D3** | `~/franka_baseline_evidence/cbf_reactivity/sg_stage5x_20261126/container_copy/` | first container copy of Stage 5x (26 Nov) | 0.58 | n/a (copy) | `container_raw_20261201/`, `governor_abc_20261123/head_check/`: all but 3 small files | Its README and CHECKPOINTS.md cite it. STUB.md plus the **3 unique files kept** (`tmp_20261126/jump.py`, a 0.14 MB npz, `SHA256SUMS.txt`) |
| **D4** | container `/home/user/<56 directories>`, listed one per row in `cleanup/inventory/container_home_user.md` (rows marked DELETE) | container working copies of the campaigns of 12 Nov–18 Dec | 79.91 (frees 78.24 net) | n/a (copy) | host evidence, per row (e.g. `hard_ablation_20261216` → `cbf_reactivity/hard_ablation_20261216`; `sg_20261124` → `container_preserve_20261201`) | **First** the 1.67 GB without a host copy is copied to `~/franka_baseline_evidence/cleanup_20261219/container_residual/<dir>/…` (same relative paths) and verified. Consequence: the historical campaigns' scripts that read `/home/user/<campaign>` (e.g. `hard_constraint_ablation_20261216/scripts`) must be pointed at the host copy, or the directory `docker cp`-ed back, to re-run their analyses. Their documents remain valid: they cite host paths for evidence |

**Totals:** host 38.5 GB plus container 79.9 GB, minus the 1.67 GB residual copy, comes to **116.8 GB net** (D).

---

## 6. ARCHIVE (Tier 2): historical material, kept in place, rosbags compressed

**Principle:** archive by **status, not by moving**.
- Historical campaign directories stay where they are.
- About 450 document and script references cite their paths (`grep`, V). Moving them into an `archive/` folder
  would break those references, or need symlinks; spec §8 asks to avoid both.
- Instead:
  - the research index (§7) and a new `~/franka_baseline_evidence/README.md` mark each directory ACTIVE or ARCHIVE;
  - the bulky raw bags of ARCHIVE directories are compressed losslessly.

| id | scope | `.db3` GB now | est. after | saving |
|---|---|---|---|---|
| **T2-a** | `~/franka_baseline_evidence/cbf_reactivity/*` except `tppc_final_20261219` and `tppc_unified_20261218` | 28.84 | 6–9 | 20–23 |
| **T2-b** | `~/franka_baseline_evidence/container_preserve_20261201/` | 20.61 | 4–6 | 15–17 |
| **T2-c** | `~/Git/franka_ros2/franka_simulation_experiments/sim_runs/` | 39.99 | 8–12 | 28–32 |
| | **total** | **89.4** | **18–27** | **62–71** |

**Method:**
- `zstd -10` for each file: `bag_0.db3` becomes `bag_0.db3.zst`. `metadata.yaml` and everything else stay as they
  are.
- Measured ratios on 8 bags from 5 campaigns: 3.29–5.06×. At 52 MB per 0.43 s, all 89 GB take about 15 min, plus as
  long again for verification.
- **Verification:** decompress to a pipe, compute SHA-256 and compare with the original's. Only then delete the
  original.
- Each root gets `BAGS_COMPRESSED.md` (method, restore command, manifest of original SHA-256 → `.zst`). For
  `container_preserve_20261201`, its existing `SHA256SUMS.txt` stays valid **after decompression**, and the note
  says so.

**Consequence:**
- To replay or re-analyse a historical bag, first run `zstd -d --keep <bag>.db3.zst`. rosbag2 cannot read `.zst`
  directly.
- CSV, npz, logs and videos are **not** compressed. They are smaller in total, and npz barely compresses (1.01×, V).
- **Not compressed:** the final campaign and the unified campaign (KEEP), `baseline_f708991` and `refactor_*` (small,
  frequently cited).

---

## 7. REVIEW: your decision needed (not part of Tiers 1–2)

| id | path | GB | what it is | my recommendation |
|---|---|---|---|---|
| R1 | raw renders `*.mkv` / `*.mov` in historical `cbf_reactivity/*` (largest: `governor_abc` 0.81, `zone_fade_ab` 0.41, `state_governor_*` 0.51) | 2.5 | screen-recorded Gazebo playbacks before composition; the composed mp4 exist and the state logs (`.tlog`) are kept | **keep** (small; some may be the only render of a cell; regenerating costs about 5 min a cell) |
| R2 | container `/home/user/.ros/log/` (23 722 dirs since 23 Oct) | 1.3 | ROS console logs of every node run; campaigns copy their cells' `ros_log/` | delete after a coverage check (U whether every campaign copied its logs) |
| R3 | `sim_runs/cmp_current_crashed_partial/`, `compare_pipeline_crashed_partial.out` | 0.89 | partial output of a crashed comparison (Nov) | keep (a failed experiment is evidence; cheap once compressed) |
| R4 | Docker image `wei-diffopt-hocbf:b0f0a11` | 3.4 | Wei et al. DiffOpt HOCBF reference build (R4 circulation study, report ch. 4) | keep while the paper's related-work comparison may need it |
| R5 | `franka_experiments/franka_experiments/nodes/experiment_logs/` | 0.04 | logger output written into the package source tree on 28 Apr | move to `franka_logs/` (gitignored either way) |
| R6 | worktree `~/Git/franka_ros2_previous` (detached `72d2753`) | 0.004 | old calibration checkout | keep (spec: worktrees untouched); just indexed |
| R7 | 6 console-script nodes not started by any launch file: `capsule_overlay_node`, `cbf_oscbf_filter`, `ee_circle_velocity_commander`, `ee_random_waypoints_velocity_commander`, `frame_grabber`, `pentagon_torque_commander` | – | all documented (12–24 doc files each); `pentagon_torque_commander` has unit tests; `cbf_oscbf_filter` (module `cbf_OSCBF_filter`) appears only in test configs and scripts | **keep** (code is read-only under CLAUDE.md, and they are used by hand via `ros2 run`); marked "not in the final pipeline" in the index |

### 7.1 Repository cleanup (spec §6): findings, no deletions proposed

**Historical experimental code on this branch:**
- `nodes/obstacle_aware_commander.py` (R7), `nodes/path_deform_commander.py` with `utils/path_deform.py` (R9,
  rejected by video), and `utils/reference_phase.py` (used by both).
- All are opt-in, default off, wired into `gz_cbf_stack` and `torque_control_stack` and covered by tests.
- Removing them changes launch files and tests, which is a refactor. **Recommendation:** keep, and label them in the
  index as historical comparators. The spec asks to keep old TPPC-related implementations available.

**TPPC v0/v1/v2/v4/v5** live in the same modules as v3 (`tppc.py`, `tppc_qp.py`), behind `tppc_formulation`,
`tppc_qp_row` and `tppc_policy`. Splitting them into separate files would be architectural refactoring. Instead, the
index gives a **component status table** (active / comparator / historical / not in final pipeline).

**Legacy mechanisms** (State Governor, retreat cap, PIECE, zone fade, go-around, lateral evasion, outrun, livelock,
Wei circulation R4) are default off in `cbf_safety_filter.py`. They stay as they are: removing them is a
production-code change, which needs a separately approved R-step.

**Generated files** in source directories: `__pycache__` (15 MB, regenerated on import). Not worth touching.

---

## 8. Execution procedure (only after approval)

| step | action | verification |
|---|---|---|
| **T0** | **Snapshot the uncommitted final framework** to `~/franka_baseline_evidence/cleanup_20261219/worktree_snapshot/`: `git diff HEAD --binary` (tracked changes) plus a tar of the 24 untracked paths (code, tests, `docs/framework_study/campaigns`, `refactoring/*.md`) plus `HEAD.txt` and SHA-256 | apply the patch to a scratch `git worktree add --detach` of `6f0b2b4` and run `git diff` against the working tree (empty). **The worktree is created in the scratchpad and removed afterwards** (it is my own temporary worktree, not one of yours) |
| T1-a | copy the 1 916 container-only files (1.67 GB) to `cleanup_20261219/container_residual/` | SHA-256 host = container for each file |
| T1-b | D4: for each of the 56 container directories, re-hash, confirm 100 % coverage (host evidence + residual), write `manifests/D4_<dir>.tsv`, then `rm -r` that **one explicit path** | the manifest has every file; post-check `du` |
| T1-c | D1: re-hash `container_preserve_20261201/home_user` (34 GB) **and** the snapshot, confirm 27 626/27 626, write the manifest, delete the snapshot | as above |
| T1-d | D2, D3: same procedure; write `STUB.md`; keep the unique files | as above |
| T2 | compress per §6 (a, b, c in that order), each bag verified before its original is removed; `BAGS_COMPRESSED.md` per root | per-file SHA-256 of the decompressed stream = original |
| V1 | **build:** `colcon build --packages-select franka_experiments franka_simulation_experiments franka_simulation franka_msgs` in the container | exit 0; the installed `tppc_qp.py`, `cbf_safety_filter.py`, `fr3_control.yaml` and `scenarios.yaml` hash-identical to the campaign fingerprint (`FINGERPRINT_FILES`) |
| V2 | **lightweight tests:** `test_tppc_qp.py`, `test_tppc_study.py`, `test_hocbf_terms.py`, `test_box_obstacle.py`, `test_stage5_launch_args.py`, `test_torque_stack_external_plant_off_identical.py`, `test_hard_campaign_box.py`, `test_minimal_campaign_box.py` | same pass count as before the cleanup (recorded first) |
| V3 | imports and launch: `python3 -c "import franka_experiments.utils.tppc_qp, …"`; `ros2 launch … --show-args` for `gz_cbf_stack` and `torque_control_stack` | exit 0 |
| V4 | evidence: open the 4 `final3_*_full.mp4` (ffprobe), load every `analysis/*.npz`, `tppc_final` runner `status` | no error |
| V5 | doc references: script that extracts every `franka_baseline_evidence/…`, `sim_runs/…` and `/home/user/…` path from the docs and checks it exists, exists as `.zst`, or is covered by a STUB/manifest | the list of broken references, ideally 0, is reported |
| W | write `TPPC_CLEANUP_REPORT.md`, `~/franka_baseline_evidence/README.md`, `docs/framework_study/real_robot/README.md`; update `PROGRESS.md` and `CHECKPOINTS.md` (C-129) | – |

**Safety rules for execution:**
- **No `git clean`, `git reset`, branch, stash or worktree operation** (except my own temporary scratch worktree in
  T0).
- **No glob deletions:** every `rm -r` is one explicit path from the approved tables, after its manifest is complete.
- **Out-of-scope directories are never touched.**
- **No new simulation:** V1–V5 need no simulation; one is run only if a verification step fails and the failure can
  only be checked that way.
- **No real robot.**

---

## 9. Proposed final organisation (§8 of the spec)

Minimal changes: two new READMEs, two new empty folders, one index; **no moves**.

```
~/Git/franka_ros2/                                   ACTIVE FRAMEWORK (code; launch; config; tests)
├── franka_experiments/ … franka_simulation_experiments/ …
│   └── sim_runs/                                    ARCHIVE (Oct–Nov raw runs, bags .zst)
└── docs/framework_study/
    ├── TPPC_RESEARCH_INDEX.md                       ← NEW central entry point
    ├── TPPC_CLEANUP_PLAN.md / TPPC_CLEANUP_REPORT.md
    ├── PROGRESS.md, CHECKPOINTS.md, 00_INDEX.md, 01…16 chapters   framework architecture
    ├── refactoring/                                 formulation and configuration records (TPPC_REFERENCE_CONFIG …)
    ├── campaigns/
    │   ├── tppc_final_20261219/                     FINAL: report, summary, protocol, paper outline, literature, scripts
    │   ├── tppc_unified_20261218/                   v0–v5 mathematical history (cited by the final report)
    │   └── hard_constraint_…, minimal_…, tppc_on_off_…, link_speed_…   HISTORICAL
    ├── real_robot/                                  ← NEW (README only): future hardware campaign docs
    └── cleanup/inventory/                           this plan's inventories
~/franka_baseline_evidence/
├── README.md                                        ← NEW: ACTIVE / ARCHIVE map of every directory
├── cbf_reactivity/tppc_final_20261219/              FINAL simulation evidence
├── cbf_reactivity/tppc_unified_20261218/            FINAL (reused cells)
├── real_robot/                                      ← NEW (empty): future hardware evidence
├── cleanup_20261219/                                ← NEW: worktree snapshot, container residual, deletion manifests
└── everything else                                  ARCHIVE in place (bags .zst)
```

The paper material stays where it is: the outline and literature in the final campaign, the DepthCBF draft in
`franka_experiments/docs/paper_draft`. The index points to it; copying it would duplicate it.

---

## 10. Approval checklist

Please approve or reject each item separately:

1. **T0**: snapshot of the uncommitted framework (non-destructive, writes about 30 MB).
2. **Tier 1, D1–D4**: delete the verified duplicates (about 117 GB). This includes copying the 1.67 GB container-only
   residual to the host first.
3. **Tier 2, T2-a/b/c**: compress the historical rosbags (about 62–71 GB). Each sub-item can be approved separately.
4. **REVIEW R1–R7**: each as recommended, or as you decide.
5. **Organisation**: the new READMEs, the two empty `real_robot/` folders and `cleanup_20261219/`.
6. **Verification V1–V2**: they need a `colcon build` and `pytest` in the container. CLAUDE.md asks me to request
   this explicitly.

**Separate, outside this plan:** a commit of the final framework on `experiment/obstacle-aware-reference`, under
your name only. Recommended because of F-8-247, but it needs your explicit request.
