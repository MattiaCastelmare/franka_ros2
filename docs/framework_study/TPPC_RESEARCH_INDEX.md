# TPPC research index (central entry point)

**Created:** 2026-12-19. **Updated:** after every cleanup or hardware step (see the change log, last section).

This page says where everything is. It contains no new results. The cleanup of 2026-12-20 (C-129,
`TPPC_CLEANUP_REPORT.md`) moved nothing. It deleted verified duplicates and redundant historical videos, and
compressed historical recordings losslessly. So a cited path either still exists, or exists as `<path>.zst` (restore
with `zstd -d --keep <path>.zst`), or is listed with its kept copy in the directory's `CLEANUP_20261220_files.tsv`.

**Status of the material:**
- **ACTIVE:** §1–§8. The final campaign is untouched and uncompressed.
- **REAL ROBOT:** §7; no hardware data yet.
- **PAPER:** §8, and `paper/README.md`.
- **HISTORICAL:** §9. Not developed further, compressed. `EV/README.md` maps every evidence directory.

Paths:
- relative paths are under `~/Git/franka_ros2/docs/framework_study/`;
- `EV/` = `~/franka_baseline_evidence/`;
- `CT:` = inside the `franka_ros2` Docker container.

---

## 1. The final research method

**TPPC v3 with predictive activation.** Perception-driven predictive circulation as one soft row inside the
acceleration-level HOCBF QP.
- Decision: D-8-7, checkpoint C-127.
- Status: simulation only; **not ready for hardware**, blockers B1–B6.

    min ½‖q̈ − q̈_nom‖² + ½ Σ_g ρ_g s_g² + ½ ρ_c s_c²
    s.t. REF_TPPC_NO_LINK_SPEED rows,   √w (cᵀq̈ − r) + s_c ≥ 0,   s_c ≥ 0
    c = J_pᵀ t̂,  r = clip(k_c (v_c − v_t), ±a_max) − t̂ᵀ J̇_p q̇,  v_t = t̂ᵀ (J_p q̇ − v̂_o)
    w = smoothstep((h_e − ĥ)/h_e),  ĥ = min predicted gap over the 1.5 s task preview (predictive)
                                     ĥ = d̂ − d_safe                                 (reactive comparator)

Parameters: k_c = 3 /s, v_c = 0.25 m/s, a_max = 2.5 m/s², ρ_c = 100, h_e = 0.10 m, w rate 4 /s, d_safe = 0.10 m,
QP 100 Hz.

| read this | for |
|---|---|
| `campaigns/tppc_final_20261219/TPPC_FINAL_EXECUTIVE_SUMMARY.md` | the state of the research in 3 pages |
| `campaigns/tppc_final_20261219/TPPC_FINAL_RESEARCH_REPORT.md` | the full argument: problem, HOCBF formulation, TPPC derivation, reactive vs predictive, literature, method, results, limitations (ch. 1–14) |
| `campaigns/tppc_unified_20261218/TPPC_COMPLETE_MATHEMATICAL_AND_EXPERIMENTAL_REPORT.md` | **every TPPC version v0–v5**: genealogy, equations, pseudocode, comparison |
| `campaigns/tppc_unified_20261218/TPPC_EXECUTIVE_SUMMARY.md` | the v0–v5 comparison in short |
| `refactoring/TPPC_REFERENCE_CONFIG.md` (§000, §00, §0) | the exact configurations: final method, `REF_TPPC_NO_LINK_SPEED`, frozen REF (E0) |
| `refactoring/TPPC_CURRENT_STATUS_AND_FORMULATION.md`, `refactoring/TPPC_REF_ARCHITECTURE_AUDIT.md` | formulation status and the runtime audit of the REF architecture |
| `campaigns/tppc_final_20261219/LITERATURE_REVIEW.md` | related work (Gonçalves et al. circulation CBFs, Wei et al. DiffOpt HOCBF, Flacco et al. depth space, …) and what may be original |
| `campaigns/tppc_final_20261219/TPPC_PAPER_OUTLINE.md` | the paper structure |
| `campaigns/tppc_final_20261219/TPPC_REAL_ROBOT_EXPERIMENTAL_PROTOCOL.md` | hardware readiness, staged protocol, acceptance and abort criteria, **blockers** |

---

## 2. Active controller configurations

The architecture `REF_TPPC_NO_LINK_SPEED`:
- obstacle, self-collision, joint-limit and singularity HOCBFs, all soft;
- acceleration, velocity-envelope, position-braking, slew and slack bounds, all hard;
- **Link Speed Cap off** (a research decision, D-8-6; not a safety claim);
- measured geometric second-order term;
- obstacle-acceleration term off;
- State Governor, retreat cap, PIECE, zone fade, go-around, lateral evasion, outrun and livelock off.

| configuration | role | filter parameters (on top of the architecture) |
|---|---|---|
| **P**: v3 predictive | **final method** | `tppc_enabled=true; tppc_formulation=row` (`tppc_activation=predictive` is the default) |
| **R**: v3 reactive | scientific comparator (activation from the current gap only) | `tppc_enabled=true; tppc_formulation=row; tppc_activation=reactive` |
| **A**: HOCBF-only | baseline | `tppc_enabled=false` (`tppc_study_shadow=true` logs v0 without applying it) |
| v0 / v1 / v2 / v4 / v5 | historical comparators (not developed further) | `tppc_formulation=bias` / `tppc_qp_row` / `tppc_policy` / `objective` / `row_task` |

**Architecture parameters:**
- `hocbf_geometric_term=measured; retreat_cap_enabled=false; link_speed_rows_enabled=false`;
- `stage5_set`: `cbf_tangential_gain=0.0; publish_task_preview=true; compute_opts=all`;
- `state_governor:=false`.

The exact per-cell recipe is `campaigns/tppc_final_20261219/scripts/hc_cell.py::config_params`.

**Shipped and hardware defaults are unchanged and differ from the research configuration** (`fr3_control.yaml`):
- `tppc_formulation: 'bias'`;
- `link_speed_rows_enabled: true`;
- `tppc_activation: 'predictive'`.

The Link Speed Cap must stay **on** for hardware until v3 has been simulated with it (protocol, blocker list).

---

## 3. Code map (component status)

Package `franka_experiments` (`franka_experiments/franka_experiments/…`):

| component | file | status |
|---|---|---|
| Safety-filter node (QP assembly, solve, fallback) | `nodes/cbf_safety_filter.py` | **active** |
| TPPC prediction, engagement, tangent, v0 bias, `tppc_activation` | `utils/tppc.py` | **active** (v0 parts: comparator) |
| In-QP circulation rows and objective (v1, v3 `row`, v4 `objective`, v5 `row_task`) | `utils/tppc_qp.py` | **active** (v3); others comparators |
| HOCBF state rows (obstacle, self-collision, joint-limit, singularity, link-speed) | `utils/cbf_state_rows.py` | **active** (link-speed rows: present, off in the research config) |
| Hard boxes (acceleration, velocity envelope, position braking, slew) | `utils/cbf_hard_limits.py` | **active** |
| HOCBF second-order terms (`measured`) | `utils/hocbf_terms.py` | **active** |
| Parameters and defaults | `utils/config.py`, `config/fr3_control.yaml` | **active** |
| Perception: depth to distance, per-control-point closest points | `nodes/real_time_distance.py` (+ `distance_engine`, `tf_manager`, `mask_builder`, `visualization`) | **active, frozen** (known blockers F-8-238, F-8-240) |
| Nominal controller and task preview | `nodes/pentagon_qddot_commander.py` | **active** |
| Torque execution | `nodes/qddot_to_torque.py` | **active** |
| Logger | `nodes/experiment_logger.py`, `utils/logging_utils.py` | **active** |
| Launches | `launch/torque_control_stack.launch.py` (hardware), `franka_simulation_experiments/launch/gz_cbf_stack.launch.py` (Gazebo) | **active** |
| R7 obstacle-aware reference, R9 deformed path | `nodes/obstacle_aware_commander.py`, `nodes/path_deform_commander.py`, `utils/path_deform.py`, `utils/reference_phase.py` | historical, opt-in, default off |
| Legacy mechanisms (State Governor, retreat cap, PIECE, zone fade, go-around, lateral evasion, outrun, livelock, Wei circulation R4) | inside `cbf_safety_filter.py` and utils | historical, default off |
| Velocity-level stack, OSCBF, RL commander, ISO monitor, calibration nodes | `cbf_velocity_filter`, `cbf_OSCBF_filter`, `rl_policy_commander`, `iso_*`, `handeye_*` | other lines, not in the final pipeline |
| Not started by any launch file (used by hand) | `capsule_overlay_node`, `cbf_oscbf_filter`, `ee_circle_velocity_commander`, `ee_random_waypoints_velocity_commander`, `frame_grabber`, `pentagon_torque_commander` | not in the final pipeline |

Package `franka_simulation_experiments`:
- scenarios: `config/scenarios.yaml`, with `pentagon_on_path`, `pentagon_lateral_osc`, `pentagon_lateral_osc_fast`
  and `pentagon_on_path_box`;
- ground truth (evaluation only): `scripts/ground_truth_node.py`, `simexp/truth_geometry.py`;
- harness: `simexp/`.

**Tests for the final method:**
- `franka_experiments/test/`: `test_tppc_qp.py`, `test_tppc_study.py`, `test_hocbf_terms.py`;
- `franka_simulation_experiments/test/`: `test_box_obstacle.py`, `test_stage5_launch_args.py`.

> **Warning (F-8-247):** most of the above is **uncommitted** on `experiment/obstacle-aware-reference` (HEAD
> `6f0b2b4`). Until it is committed, the cleanup's T0 snapshot (`EV/cleanup_20261219/worktree_snapshot/`) is the
> backup.

---

## 4. Final experimental results

**Campaign `tppc_final_20261219`** (Gazebo FR3, seed 0, 30 s):
- configurations A / R / P;
- scenarios:
  - S1: static ball on the path;
  - M1: ball crossing at 0.38 m/s;
  - M2: ball at 0.75 m/s;
  - X1: static box on the path.

| where | what |
|---|---|
| `campaigns/tppc_final_20261219/analysis/final_tables.md`, `final_summary.csv`, `RESULTS.csv` | all metrics (safety, passage, tracking, activation, QP) |
| `campaigns/tppc_final_20261219/plots/` | `timeseries_{S1,M1,M2,X1}` and `computation` (PNG + PDF) |
| `campaigns/tppc_final_20261219/EXPERIMENT_MATRIX.csv`, `manifests/`, `metrics/` | per-cell configuration, parameter dumps, status |
| `EV/cbf_reactivity/tppc_final_20261219/cells/` | raw data: rosbag, logger CSV, truth, QP diagnostics, `tppc_study.pkl`, `ros2 param dump`. 8 new cells of record (`RS1, RM1, AM2, RM2, PM2, AX1, RX1, PX1`) and 8 phase-V reruns (`*v`, display only, including those that did not reproduce) |
| `EV/cbf_reactivity/tppc_unified_20261218/cells/` | the 4 reused cells of record: B01 (= A-S1), B02 (= A-M1), V301 (= P-S1), V302r1 (= P-M1) |
| `EV/cbf_reactivity/tppc_final_20261219/rec/` | Gazebo state logs of the V reruns (for the videos) |

**Headline** (report ch. 10, 14; labels there):
- HOCBF-only kept d_safe in all four scenarios.
- v3 violated d_safe in 2 of 4 scenarios with each activation: RM1 contact, PM1 22.9 mm, RX1 4.6 mm, PX1 41.9 mm.
  Three of the four are perception failures (F-8-240, F-8-241).
- Predictive passed the static ball 5/5, against 1/4 for reactive and 0/5 for HOCBF-only, always with a large
  deviation.
- **Pre-registered rules:** "v3 better than HOCBF-only" is not supported; "predictive better than reactive" is not
  shown.

---

## 5. Videos

Folder: `EV/cbf_reactivity/tppc_final_20261219/videos/`.

| file | content |
|---|---|
| `final3_S1_full.mp4`, `final3_S1_clip.mp4` | static ball. Panels: HOCBF-only, Reactive, Predictive. Full 30 s, and a half-speed clip around the main encounter |
| `final3_M1_full.mp4`, `final3_M1_clip.mp4` | ball 0.38 m/s |
| `final3_M2_full.mp4`, `final3_M2_clip.mp4` | ball 0.75 m/s |
| `final3_X1_full.mp4`, `final3_X1_clip.mp4` | static box |
| `raw/`, `raw/unpatched/` | per-cell renders, and the originals before the hover-tooltip patch (report §10.7). Kept: the final campaign is excluded from the video cleanup |

**What to look at:** the report's video index, §10.7. Earlier versions are compared in
`EV/cbf_reactivity/tppc_unified_20261218/videos/`:
- `overview_{S1,M1}` (7 panels, v0–v5 and the baseline);
- pairwise videos: baseline vs v0 (S1), v0 vs v3 (S1 and M1).

**Historical campaigns (after the two cleanups of 2026-12-20):**
- **37 curated videos remain.** The list, with the reason for each, is in `TPPC_CLEANUP_SECOND_PASS.md` §3.
- First pass (C-129): 355 intermediate renders, single-arm exports and duplicates removed (rules P1–P6,
  `TPPC_CLEANUP_REPORT.md` §5). Second pass (C-130): 92 obsolete comparison videos removed.
- Most can be rendered again from the kept Gazebo state logs. 19 of the second pass cannot: they were live screen
  captures of November, and only their rosbags remain (§4 there).
- Per-cell logger plots of historical cells were also removed. `cleanup/scripts/replot_experiment_log.py` redraws them
  from the cell CSV.

---

## 6. Reproducing the final experiments

**Requirements:**
- the `franka_ros2` container running, with the repository bind-mounted at `/ros2_ws/src`;
- the host on **AC power**: on battery the QP falls below the 97 Hz validity gate;
- no other Gazebo stack running (see memory note "orphan ROS nodes").

**Steps:**
1. **Build** (container):
   `cd /ros2_ws && colcon build --packages-select franka_msgs franka_simulation franka_experiments franka_simulation_experiments`.
   `config/` is copied, not symlinked, so rebuild after any yaml change.
2. **Fingerprint:** the runner hashes the installed `cbf_safety_filter.py`, `cbf_hard_limits.py`,
   `cbf_state_rows.py`, `tppc.py`, `tppc_qp.py`, `fr3_control.yaml` and `scenarios.yaml`, and records them per cell.
   Compare them with `campaigns/tppc_final_20261219/manifests/`.
3. **One cell by hand** (container):
   `source /ros2_ws/install/setup.bash && python3 -B <scripts>/hc_cell.py <cells_root> <ID> <S1|M1|M2|X1> 0 <A|R|P>`.
   `<scripts>` is the campaign's `scripts/` folder copied into the container. Set `VIZ_REC_DIR=<dir>` and put
   `scripts/bin` first on `PATH` to record a Gazebo state log (F-8-245).
4. **The whole campaign** (host):
   `cd docs/framework_study/campaigns/tppc_final_20261219/scripts && python3 -I campaign_runner.py status | run | metrics --all`.
   - It is resumable: a cell marked `done` is never re-run.
   - To stop after the current cell, create the file `STOP` in the campaign directory.
   - Container root: `/home/user/tppc_final_20261219`. The reused cells are read from
     `/home/user/tppc_unified_20261218`.
5. **Tables, plots, videos:** `scripts/final_tables.py`, `final_plots.py`, `render_set.sh` then `make_videos.py`.
   Rendering plays the Gazebo GUI log on screen: do not use the mouse over the Gazebo window.

Single-seed caveat: the spread yardstick from REF repeats is ±1.5 cm contour RMS in S1 and ±2.8 cm in M1 (report
§9, not a confidence interval). Differences inside it are not results.

---

## 7. Real-robot experiments

- **Protocol:** `campaigns/tppc_final_20261219/TPPC_REAL_ROBOT_EXPERIMENTAL_PROTOCOL.md`:
  - checklist;
  - stages: static obstacle first, then dynamic;
  - metrics and data;
  - acceptance and abort criteria;
  - blockers B1–B6. These include the perception blockers and the hardware launch's missing `publish_task_preview`
    switch, so TPPC would never engage on hardware.
- **Future evidence:** `EV/real_robot/{raw,videos,metrics,reports}/` (data) and `real_robot/README.md` (records,
  hardware configuration as shipped, planned session files). Both were created on 2026-12-20 and are empty.
- **Earlier hardware logs** (Sep–Nov 2026, pre-TPPC): `franka_experiments/franka_logs/`.
- **Hardware rule:** do not take the Link Speed Cap removal, or any simulation default, as authorization for the
  hardware.

---

## 8. Scientific paper material

- `campaigns/tppc_final_20261219/TPPC_PAPER_OUTLINE.md`: working title "Perception-Driven Predictive Circulation for
  HOCBF-Based Obstacle Avoidance in Robotic Manipulators". It covers contributions, related work, method, experiments
  and limitations.
- `campaigns/tppc_final_20261219/LITERATURE_REVIEW.md`: verified references and the novelty assessment, which still
  needs a systematic search.
- Figures: `campaigns/tppc_final_20261219/plots/*.pdf`. Tables: `analysis/final_tables.md`.
- Equations: report ch. 5–7 and the unified report ch. 3–5.
- Related, separate paper (DepthCBF perception line): `franka_experiments/docs/paper_draft/` (gitignored).
- Literature PDFs: `franka_experiments/Papers/`.
- One-page index of all of the above: `paper/README.md`.

---

## 9. Historical archive (kept; not developed further)

Each campaign has a plan, progress, report and results in `campaigns/<name>/` (status table:
`campaigns/README.md`), and raw evidence in `EV/cbf_reactivity/<name>/`.

Since 2026-12-20, its recordings ≥ 1 MB (`.db3 .csv .log .tlog .pkl .txt .tar .json`) are stored as `*.zst`. Restore
one file with `zstd -d --keep <file>.zst`, or a campaign with `find <dir> -name '*.zst' -exec zstd -d --keep -q {} \;`.
Each evidence directory has a `CLEANUP_20261220.md` (what changed) and `CLEANUP_20261220_files.tsv` (every file).

**Not compressed:** `EV/baseline_f708991/`, `EV/refactor_*`, `EV/integration_*`. Their sealed checksum manifests are
cited by the framework study.

| campaign / record | question | outcome | docs | evidence |
|---|---|---|---|---|
| TPPC unified (18 Dec) | v0–v5 compared in one architecture | v3 best compromise; none beats HOCBF-only | `campaigns/tppc_unified_20261218/` | `EV/cbf_reactivity/tppc_unified_20261218/` |
| Link Speed Cap ablation (18 Dec) | is the cap needed? | 2.9 mm violation without it; removed for research (D-8-6) | `campaigns/link_speed_ablation_20261218/` | `EV/cbf_reactivity/link_speed_20261218/` |
| TPPC ON vs OFF (18 Dec) | what v0 contributes | small incremental effect; fights the nominal | `campaigns/tppc_on_off_20261218/` | `EV/cbf_reactivity/tppc_on_off_20261218/` |
| Minimal architecture (18 Dec) | progressive constraint removal | REF (E0) frozen (D-8-5) | `campaigns/minimal_architecture_20261218/` | `EV/cbf_reactivity/minimal_arch_20261218/` |
| Hard-constraint ablation (16 Dec) | all-hard, 2⁵ factorial | no configuration safe everywhere | `campaigns/hard_constraint_ablation_20261216/` | `EV/cbf_reactivity/hard_ablation_20261216/` |
| R10 HOCBF second-order terms, R9 deformed path, R8 memory, R7 obstacle-aware reference, TPPC v0 3-scenario (14–15 Dec) | reference shaping and HOCBF terms | `measured` term adopted; R7 not validated (F-8-169), R9 rejected by video | `refactoring/R7…R10_*.md` | `EV/cbf_reactivity/r{7,8,9,10}_*`, `tppc_v0_3scen_20261214` |
| R4 Wei circulation, R5 E0/E1–3, O1 executor, opt_diag, compute_opts, profiling, tangential audit (1–2 Dec) | circulation baseline, QP timing | see `PROGRESS.md` F-8-148…F-8-166 | `refactoring/R4*`, `R5*` | `EV/cbf_reactivity/{wei_circulation,r5_*,o1_executor,opt_diag,compute_opts,profiling_p24piece,tangential_audit}_*` |
| State Governor, zone fade, governor A/B/C, Stage 5/5x (23–26 Nov) | over-reactivity mechanisms | default off | `PROGRESS.md` §4, CHECKPOINTS C-083…C-094 | `EV/cbf_reactivity/{sg_*,state_governor_*,zone_fade_*,governor_*,cmd3_governor}_*` |
| Framework study baseline S1–S6B, R1/R2 executor refactors, integration (12–20 Nov) | code-derived documentation, executor | R1 merged; R2 not | chapters `01`–`16`, `refactoring/R1*`, `R2*`, `validation/` | `EV/baseline_f708991/`, `EV/refactor_*`, `EV/integration_humble_mattia_20261120/` |
| Container data up to 1 Dec | canonical copy of container-only runs | SHA-verified; copies duplicated in the cited campaign dirs removed (`CLEANUP_MAP_D5.tsv`); the 26 Nov snapshot of it deleted | `EV/container_preserve_20261201/README.md` | same |
| Cleanup of 2026-12-20 | backup of the uncommitted framework, container-only files, manifest | backup verified by reconstruction | `TPPC_CLEANUP_REPORT.md`, `cleanup/` | `EV/cleanup_20261219/` |
| Pre-study Gazebo runs (24 Oct–16 Nov) | CBF over-reactivity, κ sweeps, Flacco depth space, task-1 fallback, … | see the root reports and chapter 12 | root `*.md`, `docs/framework_study/12_simulation.md` | `franka_simulation_experiments/sim_runs/` (recordings `.zst` since 2026-12-20; videos kept) |

Findings: `PROGRESS.md` §4 (F-<stage>-<n>, never deleted). Session log: `CHECKPOINTS.md`.

---

## Change log

- 2026-12-19: created with the cleanup plan (C-128). The paths describe the state before the cleanup; the cleanup
  adds `EV/real_robot/`, `EV/cleanup_20261219/` and `docs/framework_study/real_robot/` and moves nothing.
- 2026-12-20: cleanup executed (C-129, `TPPC_CLEANUP_REPORT.md`).
  - Header and §5 updated for the deleted, compressed and removed material.
  - §7–§9 point to the new `real_robot/`, `paper/README.md`, `campaigns/README.md` and `EV/README.md`.
  - No path moved.
- 2026-12-20: second, selective cleanup of `EV/` (C-130, `TPPC_CLEANUP_SECOND_PASS.md`). Historical videos 129 → 37;
  obsolete plots, screenshots and temporary files removed. §5 updated. No path moved.
