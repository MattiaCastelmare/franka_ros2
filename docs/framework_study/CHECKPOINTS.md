# Checkpoint log (append-only)

This is the session history of the documentation project. Rules:
- Append a new entry at the **bottom**, and never edit or delete old entries. If an old entry was
  wrong, the new entry says so.
- After appending, overwrite the resume card in [PROGRESS.md](PROGRESS.md) §0 so that it agrees with
  the newest entry.
- See PROGRESS.md §6 for when to checkpoint.

Template:

```
## C-NNN — YYYY-MM-DD HH:MM — Stage N — <short title>
- Baseline / HEAD / check: <baseline sha12> / <HEAD sha12> / check_state exit <0|1|2> (<REVIEW paths, if any>)
1. Analysed: <subsystems, sections written>
2. Remaining in this stage: <list>
3. Files read (ledger status set): <path → status, …>, or "none"
4. Documentation files updated: <list>
5. Findings / uncertainties: <F-… IDs added; Q-… IDs added or closed; doubts not yet logged>
6. Exact next action: <file + section to write, first source file/function to read>
```

---

## C-001 — 2026-11-11 — Stage 1 — Architecture, ROS graph and configuration done

This entry was reconstructed afterwards, at C-002, from PROGRESS.md and the chapter files.

- HEAD / tree: `ba68077052e8`; the tree is clean except for the untracked `docs/framework_study/`.
1. **Analysed:**
   - the four pipelines (A: accel HOCBF → torque; B: velocity; C: OSCBF; D: no filter);
   - the Gazebo harness reusing `torque_control_stack.launch.py` with `external_plant:=true`;
   - the node interfaces, topics, QoS, TF tree and rates (configured, and recorded where available);
   - the configuration precedence model and the `CBF_PARAM_SPEC` validation.
2. **Remaining in this stage:** none.
3. **Files read:** the ledger records them (5 `read`, 47 `partial`, 4 `documented`). The main ones:
   - the launch files;
   - `utils/launch_support.py`, `utils/config.py`, `utils/params.py`;
   - the node constructors;
   - the C++ controller interfaces;
   - `gz_cbf_stack.launch.py`, `gz_fr3_plant.launch.py`, `conditions.py`, `sim_config.py`.
4. **Documentation files updated:**
   - `01_architecture.md`, `02_ros_graph_and_dataflow.md`, `03_configuration.md`;
   - `PROGRESS.md`, `00_INDEX.md`, `ledger/*`;
   - the new `tools/ledger_status.py`;
   - the extractor grouping fix in `tools/stage0_extract.py`.
5. **Findings and uncertainties:** F-1-1 … F-1-18 were added, as were Q-1-1 … Q-1-5. Q-1-4 and Q-1-5
   need the user.
6. **Exact next action:** stop for the user's review of Stage 1.

## C-002 — 2026-11-11 — between Stage 1 and Stage 2 — Persistent-memory system

- HEAD / tree: `ba68077052e8`. The only untracked entries are `docs/framework_study/` and the new
  root `CLAUDE.md`. No tracked file was modified.
1. **Analysed:** no framework code. The user asked for session continuity across sessions and
   accounts.
2. **Remaining:** Stages 2–7. Stage 2 is not approved yet.
3. **Files read:** none of the framework. The ledger is unchanged (pending 290, partial 47, read 5,
   documented 4).
4. **Documentation files updated:**
   - created `/CLAUDE.md`, `CHECKPOINTS.md`, `RESUME_PROMPT.md` and `tools/check_state.py`;
   - `PROGRESS.md`: added §0 (resume card), §6 (checkpoint protocol) and §7 (leads carried over from
     account memory), plus the post-Stage-1 decisions in §5; the Stage 1 row is marked as
     acknowledged;
   - `00_INDEX.md`: status line and artefact table.
5. **Findings and uncertainties:** no new F-IDs. Q-1-4 and Q-1-5 are still open for the user.
6. **Exact next action:** wait for the user's approval of Stage 2. Then:
   1. run `python3 -I docs/framework_study/tools/check_state.py`;
   2. append C-003 "Stage 2 started";
   3. read `franka_experiments/franka_experiments/utils/kinematics.py` for `04_math_foundations.md`
      §Mathematical foundations (frames, FK, control-point Jacobians J and J̇).

## C-003 — 2026-11-11 — between Stage 1 and Stage 2 — Baseline-aware consistency check

- Baseline / HEAD / check: `ba68077052e8` / `ba68077052e8` / check_state exit 0
1. **Analysed:** no framework code. The user asked for the memory system to survive commits that
   touch only the documentation, and to detect real source changes.
2. **Remaining:** Stages 2–7. Stage 2 is not approved yet.
3. **Files read:** none of the framework. The ledger is unchanged.
4. **Documentation files updated:**
   - `tools/check_state.py` now compares the working tree with the *documented source baseline*
     instead of HEAD. It classifies changes as doc, source, interface or other, and has exit codes
     0, 1 and 2;
   - `PROGRESS.md`: §0 "Documented source baseline" replaces "Pinned HEAD"; §3 step 1; the §1
     column renamed; new §8 (the source baseline, its re-check procedure, and the history row B-1);
   - `CLAUDE.md`, `00_INDEX.md` §1, `RESUME_PROMPT.md` step 4, and the template in this file.
5. **Findings and uncertainties:** no new F-IDs. Ten scenarios were tested in a throwaway clone in the
   scratchpad, since deleted:
   - commits that touch only the documentation pass (exit 0);
   - an uncommitted, committed or untracked source change gives REVIEW (exit 2) with its chapters;
   - interface and other paths give a NOTE;
   - a baseline that is not an ancestor of HEAD, and §0 disagreeing with §8, give a PROBLEM (exit 1);
   - re-baselining after review returns exit 0.
6. **Exact next action:** unchanged from C-002. Wait for the user's approval of Stage 2.

## C-004 — 2026-11-11 — Stage 2 — Stage 2 started

- Baseline / HEAD / check: `ba68077052e8` / `bd8a4e238141` (docs commit of Stages 0–1) / check_state exit 0
1. **Analysed:** nothing yet in this stage. The user explicitly approved Stage 2 (ONLY) on 2026-11-11.
2. **Remaining in this stage:**
   - ch. 04 (kinematics, frames, Jacobians, J̇, dynamics, Pinocchio);
   - ch. 05 (camera, depth, calibration, masking, distance engine, `MultiLinkDistance`, tracking,
     prediction);
   - Q-1-2 and Q-1-3.
3. **Files read:** none yet.
4. **Documentation files updated:** this entry and the PROGRESS.md resume card.
5. **Findings and uncertainties:** none yet.
6. **Exact next action:** read `franka_experiments/franka_experiments/utils/kinematics.py` in full.

## C-005 — 2026-11-11 — Stage 2 — Chapter 04 complete

- Baseline / HEAD / check: `ba68077052e8` / `bd8a4e238141` / check_state run after this entry
1. **Analysed:**
   - frames, joint ordering and the three Pinocchio models;
   - FK; LWA Jacobians; the rigid-point J and J̇; the interpolated control points; the classical
     acceleration;
   - dynamics (`nle − g`, M fill), `so3_log`, DLS, `JointStateManager`.

   Numerical checks were run in the `franka_ros2` container against the **source** (via
   `PYTHONPATH`), using the scratchpad scripts `stage2/check_kin.py`, `home.py` and `check2.py`.
   - All Jacobians and J̇ match finite differences (≤ 2.3e-10).
   - Kinematics and perception control-point positions are identical.
   - Pinocchio 4.0.0 fills the full M; `data.C` is zero; `nle − g` equals C q̇.
2. **Remaining in this stage:** all of ch. 05 (perception, distance, `MultiLinkDistance`, tracking,
   prediction, calibration, Q-1-2, Q-1-3, F-2-4); then the final verification and report.
3. **Files read (ledger set):**
   - documented: `utils/kinematics.py`, `constants.py`, `math_utils.py`, `cbf_kinematics.py`,
     `scripts/check_control_derivatives.py`;
   - read: `utils/distance_utils.py`.

   Also consulted: the `cbf_safety_filter` joint-state callback, `qddot_to_torque` (`_js_cb`,
   `_compute_tau`), the commander's `_js_cb` and `_compute_tau_des`, and the test names in
   `test_control_point_derivatives.py` and `test_kinematics_fix_regression.py`.
4. **Documentation files updated:** `04_math_foundations.md` (new); `PROGRESS.md` (§0, §2, Stage 2
   findings); the ledger.
5. **Findings and uncertainties:** F-2-1, F-2-2, F-2-3, F-2-5 and F-2-6 added. F-2-4 (hand lateral
   extent vs the 0.05 m capsule) is reserved and still to be confirmed in ch. 05.
6. **Exact next action:** read `franka_experiments/franka_experiments/nodes/real_time_distance.py`
   (the frame-processing path) and `utils/distance_engine.py` for ch. 05 §Implementation.

## C-006 — 2026-11-11 — Stage 2 — Chapter 05, perception core written

- Baseline / HEAD / check: `ba68077052e8` / `bd8a4e238141` / check_state run after this entry
1. **Analysed:**
   - the `real_time_distance` frame path (de-duplication, queue, compute thread, publish gates);
   - `DistanceEngine.compute`: back-projection, depth gate, margin, per-control-point spheres,
     multi-obstacle extras, LPF and hold;
   - `MaskBuilder` (silhouette, z-buffer, margins); `TFManager`;
   - `perception_msgs` (`build_cp_messages`, `labelled_links`, `annotate_track_fields`, confidence,
     zones); the `MultiLinkDistance` / `LinkDistance` fields;
   - the calibration files, with Q-1-2 and Q-1-3 resolved.

   Numerical work (scratchpad `stage2/labels.py` and inline scripts):
   - the extrinsic recomposition against the git history of `camera_extrinsics.yaml`;
   - the hand-mesh 45° displacement;
   - the label reproduction with duplicate control points;
   - the worked pixel example.
2. **Remaining in this stage:** ch. 05 §7 (tracking and prediction), §8 (self-detection and SSB),
   §9 (calibration nodes), §10 (integration), §12 (consequences); the final verification and
   report.
3. **Files read (ledger set):**
   - read: `utils/distance_engine.py`, `mask_builder.py`, `tf_manager.py`, `perception_msgs.py`,
     `camera_extrinsics.yaml`, `camera_link_extrinsics.yaml`, `depth_intrinsics.yaml`,
     `franka_msgs` `MultiLinkDistance` and `LinkDistance` (moved to ch. 05);
   - documented: `utils/camera_yaml.py`.

   Also read: `real_time_distance.py` L1–1060 (remaining partial: `visualize`, `_log_ssb`,
   `_check_calibration`, `_self_detected`); the `cbf_safety_filter._on_distances` head.
4. **Documentation files updated:** `05_perception_and_distance.md` (new, partial), `PROGRESS.md`
   (§0, §2, F-2-4 and F-2-7…F-2-10, Q-1-2 and Q-1-3 annotated), the ledger.
5. **Findings and uncertainties:**
   - F-2-4 and F-2-7…F-2-10 added;
   - Q-1-2 answered (a deliberate choice; root cause open; runtime test proposed);
   - Q-1-3 answered (inconsistent; F-2-7);
   - the exact form of `ema_alpha_for` is to be confirmed (`rate_scaling.py`, ch. 08).
6. **Exact next action:** read `franka_experiments/franka_experiments/utils/obstacle_track_pipeline.py`,
   then `obstacle_clusters.py` and `obstacle_tracker.py`, for ch. 05 §7.

## C-007 — 2026-11-11 — Stage 2 — Stage 2 complete

- Baseline / HEAD / check: `ba68077052e8` / `bd8a4e238141` / check_state run after this entry
1. **Analysed:**
   - tracking: `obstacle_clusters` (depth-aware connected components, scene guard),
     `obstacle_track_pipeline` (base-frame tracking; point → cluster → track lookup),
     `obstacle_tracker` (constant-acceleration KF with white-noise jerk, IMM, greedy gated
     association, M-of-N lifecycle, coast);
   - the effective configuration: tracking and IMM ON in Pipeline A via the launch override,
     prediction OFF, SSB OFF; `static_scene` / `surface_velocity` unused;
   - `self_detection` (the rigid-offset test); `self_shadow` (ray classes, interface level);
     `ballistic_prediction` (interface level);
   - `calibration_check`; the hand-eye node's residual and solver; `handeye_solver` (docstring);
     `image_rectifier_node` and `frame_grabber` (interface level); `rate_scaling.frames_for` and
     `ema_alpha_for`.

   Numerical work (scratchpad `stage2/kf.py`, `stage2/hold.py`):
   - Q(Δt) verified to equal the exact integral;
   - KF/IMM static noise floor, response to a new track, throw mode probability;
   - lifecycle counts at 90 / 30 Hz; coast–gate growth;
   - the held-entry message.
2. **Remaining in this stage:** none. `05_perception_and_distance.md` §7–§10, §10A, §12 and §13 were
   written. The final verification (links, ledger, check_state, git) follows this entry.
3. **Files read (ledger set):**
   - documented: `distance_engine`, `mask_builder`, `tf_manager`, `perception_msgs`, `distance_utils`,
     `obstacle_clusters`, `obstacle_track_pipeline`, `obstacle_tracker`, `self_detection`,
     `calibration_check`, `real_time_distance` (the visualisation and debug-image methods are left to
     ch. 13), the three camera config files, and the two `franka_msgs` messages;
   - partial: `ballistic_prediction`, `self_shadow`, `handeye_solver`, `static_scene`,
     `surface_velocity`, `obstacle_sim`, `handeye_calibration_node`, `image_rectifier_node`,
     `frame_grabber`, `test_cp_label_agreement`, `test_multi_obstacle_rows`.
4. **Documentation files updated:** `05_perception_and_distance.md` (complete); `PROGRESS.md` (§0,
   §1 Stage 2 done, §2, F-2-10 extended, F-2-11 and F-2-12 added, Q-2-1…Q-2-4); `00_INDEX.md`
   (status, chapter table); the ledger.
5. **Findings and uncertainties:**
   - F-2-11 (a held entry with ph = 0; the filter effect still to be confirmed) and F-2-12 (hand-eye
     solver documentation) added;
   - F-2-10 extended with the self-detection key mismatch;
   - Q-2-1 (Stage 3), Q-2-2 (user), Q-2-3 and Q-2-4 (runtime tests) opened.
6. **Exact next action:** STOP and report Stage 2. Wait for the user's review and explicit approval
   before starting Stage 3.

## C-008 — 2026-11-11 — after Stage 2 — Verification scripts preserved and rerun

- Baseline / HEAD / check: `ba68077052e8` / `bd8a4e238141` / check_state run after this entry
1. **Analysed:** no new framework code. At the user's request, the Stage 2 numerical evidence was
   moved from the session scratchpad into the repository and rerun.
   - Scratchpad sources: `check_kin.py`, `check2.py`, `home.py`, `labels.py`, `hold.py`, `kf.py`,
     plus three inline checks recovered from the session transcript: the camera recomposition, the
     hand-mesh bounding box and the hand rotation.
   - They are preserved as 9 scripts in `tools/stage2_verification/`, with paths derived from the
     script location, a source-import guard (F-2-2), no trimesh, bytecode caching off, and the same
     seeds and draw order.
2. **Rerun result:** 126 of 126 checks passed (`results/observed_2026-11-11.txt`).
   - Chapter 04 values reproduced to the printed digits.
   - Chapter 05 values reproduced. The only statistical exception is the hand surface samples:
     seeded numpy instead of unseeded trimesh, agreeing within 0.4 mm.
3. **Correction found by the rerun:** the full git-history scan in `check_camera_extrinsics.py`
   showed that `camera_link_extrinsics.yaml` matches calibration `e5fcdb2` (2026-05-21), the content
   at `d4e4028`, and that there were five later calibrations, not three.
   - 05 §5.2 is corrected, with the superseded wording kept.
   - F-2-7 is amended. Its conclusion (0.276 m, 5.14°) is unchanged.
4. **New numerical results** (marked NEW in the scripts):
   - F-2-4: at q_home, 94 % of the hand's vertices lie outside the sphere model, with a maximum
     excess of 6.84 cm;
   - a 1 mm control run for F-2-10;
   - the coast time at which the 4σ gate exceeds `gate_max_m`: 0.52 s.

   F-2-2 was re-checked by hand: the installed copy is still stale.
5. **Side effects:** the original Stage 2 container run had refreshed five git-ignored
   `__pycache__/*.cpython-310.pyc` files under `franka_experiments/franka_experiments/utils/`
   (12:28). They were left in place. The rerun wrote no file outside `docs/framework_study/`.
6. **Documentation files updated:**
   - new: `tools/stage2_verification/` (README, `_common.py`, 9 scripts, `run_all.sh`,
     `results/observed_2026-11-11.txt`);
   - `04_math_foundations.md` (header, §3.1, §4.3, §4.5, §6, §7 rewritten);
   - `05_perception_and_distance.md` (header, §3.2, §3.4, §3.5, §4.2, §5.2, §6.2, §7.2–7.4, §11, §13);
   - `PROGRESS.md` (§0, F-2-4, F-2-7, §5 decisions); `00_INDEX.md` (artefact table).
7. **Exact next action:** STOP. Wait for the user's review and explicit approval of Stage 3.

## C-009 — 2026-11-11 — Stage 3 — Stage 3 started

- Baseline / HEAD / check: `ba68077052e8` / `a688768f8a80` (docs commit of Stage 2) / check_state exit 0
1. **Analysed:** nothing yet in this stage. The user explicitly approved Stage 3 (ONLY) on 2026-11-11.
2. **Remaining in this stage:**
   - ch. 06 (commanders, trajectories, timing law, PD and feedforward, IK and null space, governor,
     avoidance-first, evasion, go-around, livelock, RL commander);
   - ch. 07 (HOCBF derivation, obstacle rows in `cbf_state_rows`, `cbf_constraints`, `cbf_zones`,
     `cbf_evasion`, the filter's obstacle path);
   - F-2-11 downstream (Q-2-1) and F-2-10 downstream;
   - `tools/stage3_verification/`.
3. **Files read:** none yet.
4. **Documentation files updated:** this entry, the PROGRESS.md resume card and the §1 row.
5. **Findings and uncertainties:** none yet.
6. **Exact next action:** read `franka_experiments/franka_experiments/utils/cbf_state_rows.py`
   L2400–2700.

## C-010 — 2026-11-11 — Stage 3 — obstacle-row builder read

- Baseline / HEAD / check: `ba68077052e8` / `a688768f8a80` / check_state exit 0 (at C-009)
1. **Analysed:**
   - `utils/cbf_state_rows.py`:
     - `ConstraintBuilder.build` L2335–3816, the whole obstacle loop, memory rows and snapshot
       assembly;
     - the helpers L152–946 and L1496–1765;
     - `__init__` L2120–2333 and the private methods L3963–4354.
   - `utils/cbf_qp_assembly.py::build_row_rhs` (the HOCBF RHS);
   - `utils/cbf_zones.py` (all);
   - `utils/cbf_constraints.py` (all; imported by nothing);
   - `cbf_safety_filter._on_distances`, `_latency_fields`, `_range_field`;
   - the hold branch of `distance_engine._lpf_pass`, `perception_msgs.annotate_track_fields` and
     `find_pt_confidence`, `obstacle_track_pipeline.track_for_point`;
   - `torque_control_stack.launch.py::_cbf_parameters` and its helpers, `simexp/conditions.py::resolve`,
     and the conditions `minimal` and `minimal_l1`.
2. **Still to read for ch. 07:**
   - `_escape_row`, `_livelock_direction`, `_outrun_bias` (L3818–3962);
   - `cbf_evasion.py`;
   - `cbf_qp_assembly.tangential_bias`;
   - the parts of `cbf_safety_filter._qp_tick` that use the snapshot (`qdot_cbf`, the biases,
     go-around, livelock, zone task weight).

   Then ch. 06 (commanders) in full.
3. **Provisional findings (to log in PROGRESS §4 at the next checkpoint):**
   - F-2-11 downstream: held entry → `Obstacle.ph = 0`, track fields zero, confidence ≥ 0.2, so it
     passes the `min_confidence` 0.2 gate; n̂ = pr/‖pr‖; the identity guard sees a jump (resets the
     velocity state); in residual mode the speed is computed with the wrong normal. Numerical
     reproduction pending.
   - `cbf_constraints.py` is unused.
   - `ZoneLadder` ignores `d_notice` in the weights.
   - The margin gates count `obstacle_velocity_min_frames` = 8 frames (89 ms at 90 Hz), while the
     `v_obs` gate uses the span (24 frames).
4. **Documentation files updated:** this entry only.
5. **Exact next action:** read `cbf_state_rows.py` L3818–3962, then `cbf_evasion.py`, then grep
   `cbf_safety_filter._qp_tick` for the snapshot consumers.

## C-011 — 2026-11-11 — Stage 3 — resumed after an interrupted session

- Baseline / HEAD / check: `ba68077052e8` / `a688768f8a80` / check_state exit 0
- The user re-approved **Stage 3 only** in this new session (the previous one ran out of usage).
1. **Recovered state:**
   - After C-010 the previous session wrote F-3-1 … F-3-12 into PROGRESS §4 and closed Q-2-1 there,
     but wrote no checkpoint for them. Their chapter sections (06, 07) do not exist yet.
   - Three scripts that the findings cite were **never written**: `check_held_row.py` (F-3-2),
     `check_hocbf_gains.py` (F-3-5), `check_cp_label_rows.py` (F-3-12). Until they exist and pass,
     the "numerically reproduced / evaluated" part of those labels is unsupported.
   - Present in `tools/stage3_verification/`: `_common3.py`, `effective_params.py` (9/9 PASS),
     `check_timing_governor.py` (16/16 PASS). Rerun at C-011.
   - The C-010 reading list still stands. The commander-side findings (F-3-3, F-3-7, F-3-8, F-3-9,
     F-3-10, F-3-11) show that `pentagon_qddot_commander`, `timing_law`, `trajectory`,
     `rl_policy_commander` and `test_phase_governor` were read too, but no checkpoint records it.
2. **Policy for this session:** every F-3-* finding is re-checked against the source before a
   chapter states it; a finding that does not survive is marked superseded, never deleted.
3. **Files read:** none new yet. Ledger statuses not yet updated for Stage 3.
4. **Documentation files updated:** this entry and the PROGRESS resume card.
5. **Exact next action:** re-read `cbf_state_rows.ConstraintBuilder.build` (obstacle loop) and
   `cbf_qp_assembly.build_row_rhs`; then write `check_held_row.py`, `check_hocbf_gains.py`,
   `check_cp_label_rows.py`; then write `07_cbf_obstacle_barrier.md`.

## C-012 — 2026-11-11 — Stage 3 — obstacle barrier re-read and findings re-checked

- Baseline / HEAD / check: `ba68077052e8` / `a688768f8a80` / check_state exit 0
1. **Analysed (re-read this session, line numbers at the baseline):**
   - `cbf_state_rows.py`: `Obstacle`/`ObstacleSnap`/`ConstraintSnap` L1768–1991; `__init__`,
     `_apply_input_rate` L2120–2333; `build` obstacle loop L2489–3158, memory rows L3160–3302,
     assembly L3556–3816 (zone ladder, depth push floor, slack multipliers, b_ff, κ scatter,
     evasion/outrun/livelock); `_escape_row`, `_livelock_direction`, `_outrun_bias`,
     `_retreat_cap`, `_fast_track`, `_obstacle_speed_tracked`, `_obstacle_identity_changed`,
     `_obstacle_speed`; helpers L152–946, L1496–1765.
   - `cbf_qp_assembly.build_row_rhs`, `tangential_bias`; `cbf_zones.py` (all);
     `cbf_safety_filter._on_distances`, `_latency_fields`, `_range_field`, `_track_input_rate`,
     `_update_constraints`, `_qp_tick` (nominal shaping order); `kinematics.control_point_jacobian`
     (label → `partition('.')[0]`); `config.load_cbf_config` (P = the YAML `params` block).
2. **Re-check of the provisional findings:**
   - F-3-1, F-3-6: code facts confirmed.
   - F-3-2: code path confirmed. Extra fact: `_on_distances` always builds `v_vec` as an array,
     so every `v_vec is not None` gate passes; the held entry is stopped only by `frames_seen` = 0.
   - F-3-4: **needs rewording**. The YAML comment on `zone_r_active` ("Outside it the notice gains")
     agrees with the code; only the module table and the class docstring imply that the notice
     rung starts at d_notice. `zone_r_notice` is still inert for the gains.
   - F-3-5: k1² − 4k0 = −4 confirmed; crossing weight 0.5044 confirmed by hand.
   - F-3-12: label resolution confirmed (`#0.2` → Jacobian of `#0` = `#1`). New consequence to
     verify: on a label flip `_h_smooth` has no entry, so the recovery EMA is skipped and a
     larger h is accepted at once (a one-frame loosening).
3. **Files read:** see 1. Ledger statuses not yet updated.
4. **Documentation files updated:** this entry and the resume card.
5. **Exact next action:** write `tools/stage3_verification/check_hocbf_gains.py` (host),
   `check_held_row.py` and `check_cp_label_rows.py` (container: real `ConstraintBuilder` +
   `CBFKinematics`), run them, then write `07_cbf_obstacle_barrier.md`.

## C-013 — 2026-11-11 — Stage 3 — ch. 07 verification scripts written and passing

- Baseline / HEAD / check: `ba68077052e8` / `a688768f8a80` / check_state exit 0
1. **Done:** `tools/stage3_verification/`:
   - `check_hocbf_gains.py` (host, 23/23);
   - `_builder3.py` (container helper: real `ConstraintBuilder` + `CBFKinematics`, the
     `_on_distances` mapping transcribed and `ast`-checked);
   - `check_held_row.py` (container, 21/21);
   - `check_cp_label_rows.py` (container, 8/8).
2. **Results to carry into ch. 07:**
   - F-3-2 (held row), scenario A: the row normal is base-radial, 122° from the true normal. The
     true approach (−0.10 m/s) reads +0.053 m/s along it. The k1 term's ḣ goes from −0.100 to
     +0.034…+0.053. The residual floor manufactures v_obs ≈ 0.019 from the wrong a.
   - F-3-2, scenario B (tracked obstacle closing at 0.5 m/s): v_obs drops 0.5 → 0 for the whole
     hold. The latency margin vanishes at once (n_seen gate) and the standoff decays by its EMA,
     so the row's h goes −0.116 → +0.039 m while the true gap shrinks 4.4 cm. **Safety-relevant.**
   - F-3-12 corrected: a flip to a NEW key (#1 → #0.2) accepts h_raw at once (11.9 mm loosening
     in the test); the flip BACK resumes the STALE #1 state (direction scene-dependent). Rows are
     duplicates to 5.6e-17.
   - F-3-5: complex roots only for gaps < 0.0499 m (> 5 cm inside d_safe = 0.10). Negative
     impulse lobe 2.8e-10 of the peak.
3. **Subagent leads for ch. 06 (UNVERIFIED until checked; do not cite as fact):**
   - The state governor `velocity_margin` takes the upper envelope at q̇ = 0 exactly. A parked
     joint 4 above q_ref,up gives w = 0 (task suspended).
   - The lateral-evasion and outrun EMA biases are added only while the snapshot field is not
     None, so on disengagement they drop in one tick. I read `_qp_tick` L1366–1386 myself:
     the code does this (Verified).
   - The go-around inward cut is not jerk-limited.
   - Lateral evasion maps with J_pᵀ, while outrun and go-around use DLS.
   - `utils/avoidance.py` is test-only. The three ee_* velocity commanders have no avoidance and
     no null space; position-only DLS with a max-type singularity boost.
   - RL commander: q̈_nom = clip(a)·decel_limit·scale. For F-2-11: centre −r·n̂ at the base, and a
     finite-difference v_obs spike of ≈ 60 m/s (unclipped). The cp names are off by one link
     (fr3_link3 never filled).
4. **Exact next action:** verify the governor latch with a host script (`check_nominal_shaping.py`);
   read `nodes/pentagon_qddot_commander.py` (`_tick`, `_step_nominal`, timing and IK),
   `utils/timing_law.py`, `utils/trajectory.py` (Circular/Linear/Composite); then write ch. 07,
   then ch. 06.

## C-014 — 2026-11-11 — Stage 3 — findings consolidated; chapters next

- Baseline / HEAD / check: `ba68077052e8` / `a688768f8a80` / check_state exit 0
1. **Done:**
   - Read `pentagon_qddot_commander` (`_tick`, `_governor_sigma`, `_step_nominal`,
     `_build_timing_law`, `_start_trajectory`, the parameter declarations, the CSV header),
     `timing_law.LinearTimingLaw`, `state_governor` (margin/weight/params), and the `go_around`
     tail.
   - Confirmed: F-3-3, F-3-8, F-3-11; `avoidance.py` is test-only; the RL held-entry centre is −r·n̂.
   - New script `check_nominal_shaping.py` (host, 8/8).
   - PROGRESS §4: F-3-2, F-3-4, F-3-5, F-3-7 and F-3-12 amended (old wording kept); new
     F-3-13 … F-3-19.
2. **Remaining:** write `07_cbf_obstacle_barrier.md`, then `06_nominal_motion.md`; README +
   `run_all.sh` + recorded results for `stage3_verification/`; ledger statuses; 00_INDEX; final
   checks.
3. **Exact next action:** write `docs/framework_study/07_cbf_obstacle_barrier.md`. The equation
   numbers are fixed by the scripts: (7.6) factorisation, (7.8) impulse response, (7.9) engagement,
   (7.10) `build_row_rhs`, (7.11) bounded push; and (6.1)–(6.3), (6.8), (6.10) for ch. 06.

## C-015 — 2026-11-11 — Stage 3 — chapter 07 written

- Baseline / HEAD / check: `ba68077052e8` / `a688768f8a80` / check_state exit 0
1. **Done:** `07_cbf_obstacle_barrier.md`, all sections 1–13. Equations (7.1)–(7.15).
2. **Remaining:** `06_nominal_motion.md`; the `stage3_verification/` README, `run_all.sh` and
   recorded results; ledger statuses; 00_INDEX; final checks.
3. **Exact next action:** read `utils/trajectory.py` (CircularPath, LinearSegmentPath,
   CompositePath) and `pentagon_qddot_commander._tick_recovery`; then write `06_nominal_motion.md`
   from the C-013/C-014 notes and the subagent leads (all re-checked or labelled).

## C-016 — 2026-11-11 — Stage 3 — complete; stopped for review

- Baseline / HEAD / check: `ba68077052e8` / `a688768f8a80` / check_state exit 0 (81 links consistent)
1. **Analysed and written:**
   - `06_nominal_motion.md` (§1–12);
   - `07_cbf_obstacle_barrier.md` (§1–13);
   - `tools/stage3_verification/`: `run_all.sh`, README, `results/observed_2026-11-11.txt`.
     85/85 checks: host 9 + 16 + 23 + 8, container 21 + 8.
2. **Remaining in this stage:** none.
3. **Ledger:** documented +2 (`cbf_zones`, `cbf_constraints`); partial +16 (see PROGRESS §2).
   Totals: pending 244, partial 70, read 4, documented 28.
4. **Documentation files updated:** 06, 07, PROGRESS (§0, §1, §2, §4 F-3-1…F-3-19, §5 Q-3-1,
   Q-3-2, Q-2-1 answered), 00_INDEX (status, chapter rows, artefacts), `ledger/*`, this log.
5. **Verification:**
   - No file outside `docs/framework_study/` differs from the baseline (`git diff ba68077`, the
     working tree and untracked files); 3 stashes untouched.
   - Every equation number a script cites exists in a chapter.
6. **Exact next action:** STOP. Wait for the user's review of Stage 3 and an explicit approval of
   Stage 4.

## C-017 — 2026-11-11 — Stage 3 audit — started

- Baseline / HEAD / check: `ba68077052e8` / `61260f64b0e2` (Stage 3 committed and pushed by the
  user) / check_state exit 0
- The user asked for a targeted audit of Stage 3. This is NOT a new stage: no Stage 4 work.
  - Ch. 06 §6.4–§6.7, §7, §8: every claim is re-read in the source by this session; no subagent
    reading counts as verification.
  - Ch. 07: a consistency review of the core equations and of F-3-2, F-3-3, F-3-12, F-3-13.
- **Exact next action:** read `utils/cbf_evasion.py` in full, then `go_around.py`,
  `evasion_direction.py`, `livelock.py`, the `_qp_tick` bias block and `__init__` (EMA factors).

## C-018 — 2026-11-11 — Stage 3 audit — source re-read complete; corrections pending

- Baseline / HEAD / check: `ba68077052e8` / `61260f64b0e2` / check_state exit 0
1. **Re-read by this session** (no subagent output used):
   - `cbf_evasion.py` (all); `go_around.py` (all); `evasion_direction.py` (all);
     `livelock.py` (all);
   - `cbf_state_rows.retreat_speed_available`, `_escape_row`, `_livelock_direction`,
     `_outrun_bias`;
   - `cbf_safety_filter` `__init__` L325–336 (EMA factors), `_smooth_qdot`, `_qp_tick` L1326–1433;
   - `state_governor.directional_fade`; `cbf_qp_assembly.build_osqp_bounds` and
     `build_qp_objective`;
   - `rl_policy.py` (ObsSpec, obs_spec_from_config, build_observation, control_point_geometry,
     obstacle_velocity, action_to_qddot, qddot_max_from_limits, find_sim_root,
     find_latest_model, resolve_model_path); `rl_policy_commander` (`__init__` parameters and
     model resolution, `_obs_cb`, `_target_cb`, `_tick`);
   - `ee_pentagon_velocity_commander._timer_cb` and its parameters; `kinematics.dls_solve`;
     `math_utils.lpf`; `PentagonTrajectory.evaluate`; `avoidance.tangential_redirect`;
   - `perception_msgs.build_cp_messages` L196–232 (wire link names); `franka_rl/config.yaml` (obs,
     control_points); launch Node blocks of both commanders.
2. **Errors found:**
   - ch. 06 §6: the composition order is wrong (the zone fade comes BEFORE the governor); the EMA
     line refs should be L332–336, not L339–341.
   - ch. 06 §7 / F-3-10: the finite difference uses the 100 Hz policy tick, not the 90 Hz message
     rate. The spike is 71 m/s (not 64) for ‖p_h‖ = 0.71 m, and the observation is a sawtooth even
     without the defect.
   - ch. 07 §2.3: an unsupported sign claim about m(o).
   - ch. 07 §8.1 / F-3-13: the 15.5 cm relaxation is paired with 4.4 cm of gap from a different
     interval; over the same frames the gap shrinks 5.0 cm.
3. **Reruns:** `check_timing_governor` 16/16, `check_held_row` 21/21, `check_cp_label_rows` 8/8.
4. **Exact next action:** apply the corrections to 06, 07 and PROGRESS (keeping the old wording in
   an audit record), then the final report.

## C-019 — 2026-11-11 — Stage 3 audit — complete; stopped for review

- Baseline / HEAD / check: `ba68077052e8` / `61260f64b0e2` / check_state exit 0
1. **Corrections applied** (old wording kept in place or in the audit tables):
   - ch. 06: composition order and EMA refs (§6); §6.4–§6.7 rewritten from the source; §7 (F-3-10
     at 100 Hz, 71 m/s; sawtooth; gates; model resolution; F-3-19 verified end to end); §8
     (verified; two un-launched commanders explicitly marked as not re-read); new §13 audit record.
   - ch. 07: §2.3 m(o) sign claim withdrawn; §2.5 QP direction and objective now cite their
     source; §8.1 / F-3-13 intervals (5.0 cm); new §14 audit record with a reproducible vs
     closed-loop table.
2. **PROGRESS §4:**
   - amended F-3-2 (go-around reach), F-3-10, F-3-13, F-3-19 (label → Verified);
   - new F-3-20.
   - No other evidence label was changed.
3. **Ledger:** `cbf_evasion`, `go_around`, `evasion_direction`, `livelock` → documented. Totals:
   pending 244, partial 66, read 4, documented 32.
4. **Exact next action:** STOP. Wait for the user's review and an explicit approval of Stage 4.

## C-020 — 2026-11-11 — Stage 4 — started

- Baseline / HEAD / check: `ba68077052e8` / `fd1b95735a87` (Stage 3 audit committed by the user) /
  check_state exit 0
- The user explicitly approved **Stage 4 ONLY** (Constraints, QP and torque realization):
  `08_constraints_and_qp.md`, `09_torque_realization.md`, `tools/stage4_verification/`.
1. **Plan:**
   1. QP formulation: `cbf_safety_filter` `__init__` (QP set-up), `_solve`, `_warmup`;
      `cbf_qp_assembly` (`build_osqp_A`, `build_qp_objective`, `pad_rows_to_block`, `accept_iterate`,
      `box_only_solve`, `braking_command`).
   2. Constraint families: `cbf_state_rows` (`joint_limit_rows`, rate caps, link speed,
      `SelfCollisionRowBuilder`, `ShadowRowBuilder`); `cbf_singularity`; `self_collision`;
      `cbf_hard_limits` (the box, slew).
   3. Fallbacks: `_qp_tick` and `_solve`, `_brake_authority_fault`, `_empty_frame_fault`, ISO stop.
   4. Torque: `qddot_to_torque.py`, `franka_rt_controllers` (`rt_torque_controller.cpp`,
      `cbf_torque_controller.cpp`, the YAML and XML), Gazebo plant (Q-1-1).
2. **Exact next action:** read `cbf_safety_filter.__init__` from L241 (QP set-up) and `_solve`.

## C-021 — 2026-11-11 — Stage 4 — sources read (QP, constraints, fallback, torque)

- Baseline / HEAD / check: `ba68077052e8` / `fd1b95735a87` / check_state exit 0
1. **Read:**
   - `cbf_safety_filter` `__init__` L241–540 (objective, slack boxes, timers), `_warmup`, `_solve`,
     `_brake_box`, `_slew_delta`, `_joint_state_frozen`, `_brake_authority_fault`,
     `_empty_frame_fault`, `_iso_stop_active`, `_publish`, `_on_joint_state`, `_on_qddot_nom`,
     `_qp_tick` (whole, in Stage 3 and again here);
   - `cbf_qp_assembly`: `build_osqp_A`, `build_qp_objective`, `build_osqp_bounds`,
     `pad_rows_to_block`, `accept_iterate`, `box_only_solve`, `braking_command`;
   - `cbf_state_rows`: `joint_limit_rows`, the link-speed functions, the retreat functions,
     `SelfCollisionRowBuilder`, `build_self_collision_builder`, `build_optional_row_builders`, the
     rate-cap and speed-row block L3414–3556;
   - `cbf_singularity.SingularityRowBuilder`; `cbf_hard_limits` (`hard_accel_box`,
     `position_velocity_accel_box`, `apply_slew_limit`, `fr3_velocity_envelope`, constants);
   - `qddot_to_torque.py` (all); `rt_torque_controller.cpp` and `cbf_torque_controller.cpp` (all);
     CMakeLists and the two plugin XMLs;
   - `launch_support._generate_torque_yaml` / `_generate_cbf_base_yaml`; `minimal.launch.py`
     controller selection; `torque_control_stack` controller YAML;
   - `gz_fr3_plant.launch.py`; `gz_robot_description` docstring and ARMATURE;
     `sim_config.rt_controllers_yaml`; `franka_ign_ros2_control/src/ign_system.cpp::write`.
2. **Key facts (Verified) for ch. 08/09 (not yet written):**
   - Objective P = I on q̈ (no weighting), ½ρ_g s_g² per family (7 families); row_l1 adds
     ε s² + ρ_l1 s per slot. Slack box [0, 1e6]. Rows padded to blocks of 16; OSQP rebuilt
     only when the padded row count changes.
   - No torque rows and no workspace rows in the QP (`workspace_face_rows` is unused). The box
     (position, velocity, acceleration, slew) is HARD; every CBF row is soft.
   - Post-QP: only `accept_iterate`'s clip to the box.
   - `qddot_to_torque`: τ = M q̈ + (nle − g); clip and rate limit only if `iso_enabled`; no
     staleness check on the joint state.
   - `RtTorqueController`: τ = ffScale·τ_ff + K_p p + K_d e, with q̇_des/q_des integrated from
     `/qddot_safe` at 1 kHz; **no torque clip and no LPF**, although the XML description says so
     (new finding); hold on a stale τ (> 0.1 s).
   - Gazebo: **Q-1-1 answered**: `IgnitionSystem::write` adds the KDL g(q) to every effort command;
     the controller YAML uses `is_real=True` (same gains, 1 kHz); ARMATURE is added to the links.
   - `CBFTorqueController`: when `q_des_state` is fresh it computes τ from the COMMANDER's
     nominal q̈ (`effort` field), bypassing `/qddot_safe` (new finding; minimal launch with
     `use_torque_controller:=cbf` only).
3. **Exact next action:** write `tools/stage4_verification/` (QP assembly and solve against an
   independent solver; slack and slew priority; box and braking; inverse dynamics; realized vs
   commanded acceleration; effort margins), then ch. 08, then ch. 09.

## C-022 — 2026-11-11 — Stage 4 — verification scripts done; findings logged

- Baseline / HEAD / check: `ba68077052e8` / `fd1b95735a87` / check_state exit 0
1. **Done:** `tools/stage4_verification/`:
   - `_common4.py` (`QPHarness` from the production QP builders; `static_limits`; an
     independent SLSQP solve);
   - `check_qp_assembly.py` 14/14, `check_slack_and_priority.py` 15/15, `check_box_and_brake.py`
     14/14, `check_torque_realization.py` 7/7 (all container, osqp 0.6.7, Pinocchio 4.0.0);
   - `check_controller_sources.py` 11/11 (host);
   - `run_all.sh`; `results/observed_2026-11-11.txt` (61/61).
2. **Tests that failed first and why (test errors, all fixed; the implementation was not
   changed):**
   - default-tolerance comparisons were rewritten as tight-tolerance identities plus reported
     spreads;
   - a double `max_iter` in the harness;
   - the harness lacked `_solve`'s try/except; it revealed F-4-4;
   - wrong v0 and threshold in my brake derivation (now h < a/(2k²), with the envelope binding
     first on joint 4);
   - two regex/whitespace matches.
3. **PROGRESS §4:** F-4-1 … F-4-11 logged. Q-1-1 answered. New Q-4-1 … Q-4-3.
4. **Exact next action:** write `08_constraints_and_qp.md` (QP formulation, families,
   slack, OSQP, fallback, the command-shaping order), then `09_torque_realization.md`, then the
   README, ledger, 00_INDEX and final checks.

## C-023 — 2026-11-11 — Stage 4 — chapter 08 written

- Baseline / HEAD / check: `ba68077052e8` / `fd1b95735a87` / check_state exit 0
1. **Done:** `08_constraints_and_qp.md`, §1–9 (equations 8.1–8.16, Mermaid flow). New F-4-12 (no
   rows and no fault before the first distance message). OSQP 0.6 settings verified from the
   solver banner (eps 1e-3, polish off, time_limit off).
2. **Remaining:** `09_torque_realization.md`; the stage4 README; ledger; 00_INDEX; PROGRESS §0/§1/§2;
   final checks.
3. **Exact next action:** write `09_torque_realization.md` from C-021 and the
   `check_torque_realization` / `check_controller_sources` results.

## C-024 — 2026-11-11 — Stage 4 — chapter 09 written

- Baseline / HEAD / check: `ba68077052e8` / `fd1b95735a87` / check_state (to run at C-025)
1. **Done:**
   - `09_torque_realization.md` §1–9 (equations 9.1–9.6, two Mermaid diagrams), with Q-1-1
     answered;
   - `tools/stage4_verification/README.md`;
   - new F-4-13 (the `qddot_to_torque` docstring's false gravity claim).
2. **Remaining:** ledger statuses, 00_INDEX, PROGRESS §0/§1/§2, rerun `run_all.sh`, link check,
   source-unchanged check.
3. **Exact next action:** update the ledger with `tools/ledger_status.py` for the Stage 4 files.

## C-025 — 2026-11-11 — Stage 4 — complete; stopped for review

- Baseline / HEAD / check: `ba68077052e8` / `fd1b95735a87` / check_state exit 0 (92 links consistent)
1. **Delivered:**
   - `08_constraints_and_qp.md` §1–9 (8.1–8.16);
   - `09_torque_realization.md` §1–9 (9.1–9.6);
   - `tools/stage4_verification/` (5 scripts + `_common4.py`, `run_all.sh`, README,
     `results/observed_2026-11-11.txt`): **61/61** on the final rerun.
2. **Findings:** F-4-1 … F-4-13 in PROGRESS §4. Q-1-1 answered (Gazebo plugin adds the KDL g(q)).
   New Q-4-1 … Q-4-3.
3. **Ledger:** documented 42, partial 61, read 4, pending 239.
   - Not read: `self_collision.py`, `singularity_recovery.py`, `pin_rt_thread.sh`, the ch. 08 tests
     (names only).
4. **Verification:**
   - no file outside `docs/framework_study/` differs from `ba68077` (working tree and untracked
     files included); 3 stashes untouched; nothing committed;
   - every equation number cited by a script exists in 08/09;
   - every F-4 ID cited in a chapter exists in PROGRESS §4.
5. **Exact next action:** STOP. Wait for the user's review of Stage 4 and an explicit approval of
   Stage 5 (`10_alternative_controllers.md`, `11_iso_safety_layer.md`, `13_observability_and_tools.md`).

## C-026 — 2026-11-11 — Stage 5 — started

- Baseline / HEAD / check: `ba68077052e8` / `a66a134` (Stage 4 committed by the user) / check_state exit 0
- The user explicitly approved **Stage 5 ONLY**: `10_alternative_controllers.md`,
  `11_iso_safety_layer.md`, `13_observability_and_tools.md`, `tools/stage5_verification/`.
1. **Plan:**
   - read myself:
     - ch. 10: `cbf_velocity_filter.py`, `ros_setup.py`, `rt_velocity_blender_controller.cpp`
       + YAML/XML, `ee_pentagon_velocity_commander` (already in 06 §8), `cbf_OSCBF_filter.py`,
       `pentagon_torque_commander.py`;
     - ch. 11: `iso_ssm.py`, `iso_safety_monitor.py` and the ISO hooks in `cbf_safety_filter`
       (`_iso_configure`, the ISO rows);
   - subagents (read-only; their output is labelled and spot-checked): the ch. 13 inventory, and
     the ISO evidence logger / preflight / scripts / tests.
   - RL: 06 §7 (audited) is reused; only the training-vs-deployment specifics are added.
2. **Exact next action:** read `nodes/cbf_velocity_filter.py`.

## C-027 — 2026-11-11 — Stage 5 — velocity pipeline (Pipeline B) read

- Baseline / HEAD / check: `ba68077052e8` / `a66a134` / check_state exit 0
1. **Read (all Verified):** `cbf_velocity_filter.py` (all), `cbf_utils.select_gamma`,
   `ros_setup.init_pinocchio_only` / `make_joint_state_callback`,
   `rt_velocity_blender_controller.cpp` (all) + its header field comments,
   `velocity_cbf_control_stack.launch.py` (filter node and `bypass_cbf` argument).
2. **Facts:**
   - ZCBF of relative degree 1, aᵀq̇ + s ≥ −γh, with a = n̂ᵀJ_p, n̂ = the PERCEPTION
     direction (not pr−ph), h = d − d_safe, γ = select_gamma (2…12 · conf) and no v_obs. One
     slack, ρ = rho_slack. Box: |q̇| ≤ q̇_max from the joint_limits table (no position limits).
     qpsolvers `solve_qp` with `qp_solver` (osqp).
   - Activation hysteresis by `robot_link_name` (d < d_safe + 0.10 on, d > d_safe + 0.15 off), shared
     across a link's control points (order-dependent).
   - Fallbacks: distances stale or never received → clip(q̇_nom) PASS-THROUGH; QP failure →
     0.5·clip(q̇_nom).
   - Post-QP: a per-joint rate clamp min(decel_col3, jerk·1 ms·0.8/2), which can undo the CBF row.
     100 Hz timer; joint state from the 30 Hz `/NS_1/joint_states`, with no staleness check.
   - Executor: linear interpolation between samples, rate limit `max_accel` (1.5), clamp
     `qdot_max` (1.5). **`timeout_threshold_s` / `timeout_ramp_s` are unused**: a stale command
     is held forever (header: "reserved – not used in RT path").
   - **ch. 01 error:** `bypass_cbf` defaults to **false** (`DeclareLaunchArgument`, L434–436), so
     the QP is active by default. The launch docstring and ch. 01 §4.2 (L226–227) said the opposite.
3. **Exact next action:** read `nodes/cbf_OSCBF_filter.py`, then `nodes/pentagon_torque_commander.py`.

## C-028 — 2026-11-11 — Stage 5 — OSCBF, torque commander, ISO core read

- Baseline / HEAD / check: `ba68077052e8` / `a66a134` / check_state exit 0
1. **Read (Verified):** `cbf_OSCBF_filter.py` (all functions), `pentagon_torque_commander.py` (law,
   L385–470), `iso_ssm.py` (all), `iso_safety_monitor.py` (`_tick`, `_evaluate`, `_on_reset`,
   `__init__`), `cbf_safety_filter._iso_configure`, `torque_control_stack._speed_ceiling_overrides`,
   the ISO block of `launch_defaults.yaml`.
2. **Facts and suspected bugs (to verify numerically):**
   - OSCBF: decision τ (7) + 1 slack; cost ½‖w_j M⁻¹Nᵀ(τ−τ_n)‖² + ½‖w_o J M⁻¹(τ−τ_n)‖²;
     q̈ = M⁻¹(τ − Cq̇) (gravity assumed added downstream).
   - **The OSCBF obstacle row omits α₁ḣ:** it enforces ḧ ≥ −α₂(ḣ + α₁h), where the HOCBF chain
     needs ḧ ≥ −(α₁+α₂)ḣ − α₁α₂h. The joint-position and workspace rows are correct. α = 10, 10.
   - The OSCBF obstacle h = ‖p_r − p_h‖ − 0.15 (centre distance, d_safe hard-coded);
     `enable_obstacle_cbf` defaults to false; RELIABLE subscription vs BEST_EFFORT publisher (F-1-6);
     joint state from the 30 Hz topic; stale distances → rows silently skipped; infeasible → τ_nom
     passed; stale nominal → τ = 0; `/NS_1/torque_safe` has no consumer.
   - **pentagon_torque_commander orientation sign:** e_rot = vee((R_dᵀR − RᵀR_d)/2) ≈ +θ (current
     − desired), fed with +K_p ⇒ θ̈ = +K_p θ − K_d θ̇ (unstable). No a_d feedforward. Test-only
     node.
   - ISO: S_p, speed cap and v_PFL closed forms match the standard formulas.
     - The monitor and the QP SSM rows use the MEASURED track approach speed v_app (0 when
       untracked; ungated by frames_seen) for S_h, not `iso_v_human` (2.0).
     - `iso_v_human` is used only for the standoff (t = T_r + v_h/a_s).
     - `iso_enabled` fails closed unless `link_speed_max` ≤ v_PFL and the cap < link max.
3. **Exact next action:** write `tools/stage5_verification/` (velocity CBF, OSCBF, torque
   commander, ISO); then await the subagent reports (ch. 13 inventory; ISO evidence/preflight).

## C-029 — 2026-11-11 — Stage 5 — ch. 10/11 scripts written; findings logged

- Baseline / HEAD / check: `ba68077052e8` / `a66a134` / check_state exit 0
1. **Done:** `tools/stage5_verification/`:
   - `_common5.py`;
   - `check_velocity_cbf.py` 16/16, `check_oscbf.py` 16/16, `check_iso.py` 14/14 (container);
   - `check_torque_commander.py` 5/5 (host).
2. **Test errors fixed (production untouched):** a tolerance mismatch with qpsolvers' ~1e-3
   default; a wrong rate-clamp scenario (q̇_prev = 0 helps; the realistic one is q̇_prev = q̇_n); a
   missing `P.config_path` in the stub.
3. **Findings:** F-5-1 … F-5-15 in PROGRESS §4. The ISO subagent's F1/F2/F3/F7 were spot-checked and
   are now F-5-10/F-5-13/F-5-12.
4. **Pending:** the ch. 13 subagent report; ch. 01 §4.2 correction (F-5-1); write 10, 11, 13;
   README/run_all; ledger; 00_INDEX.
5. **Exact next action:** apply the ch. 01 correction, then write `10_alternative_controllers.md`.

## C-030 — 2026-11-11 — Stage 5 — resumed in a new session (another account)

- Baseline / HEAD / check: `ba68077052e8` / `a66a134` / check_state exit 1 (only problem: the
  ch. 10 link to the not-yet-written `tools/stage5_verification/README.md`)
- The user re-authorised **Stage 5 ONLY** in this session (resume and complete; STOP before Stage 6).
1. **Recovered from the repository (nothing else was available):**
   - C-026 … C-029; F-5-1 … F-5-15 in PROGRESS §4;
   - the ch. 01 §4.2 correction (F-5-1), applied after C-029, with the old wording struck through;
   - `10_alternative_controllers.md` drafted (§1–§7, 308 lines);
   - `tools/stage5_verification/`: 4 scripts + `_common5.py`. Re-run now: velocity 16/16,
     OSCBF 16/16, ISO 14/14 (container), torque commander 5/5 (host).
2. **Lost:** the ch. 13 inventory subagent report was never persisted. Of the ISO
   evidence/preflight subagent, only the spot-checked items F-5-10/12/13 survive. Both are redone by
   reading the source in this session; no unpersisted claim is reused.
3. **Exact next action:** spot-check and finish ch. 10 (equation numbering, practical example,
   status classes, remaining ch. 10 files), then read the ISO files for ch. 11.

## C-031 — 2026-11-11 — Stage 5 — chapter 10 complete

- Baseline / HEAD / check: `ba68077052e8` / `a66a134` / (link to README still pending)
1. **Done:**
   - ch. 10 spot-checked against the source (velocity filter hysteresis/QoS/limits, OSCBF row
     constants L338 vs L526, RL model discovery incl. the container layout, executor YAML).
   - Equations renumbered (10.1)–(10.12); (10.1) unifies the three relative degrees.
   - Added §5.1 (status classes), §6 (worked example, numbers from the scripts) and
     §7 (test coverage).
   - `check_velocity_cbf.py` now 19/19 (new check 6 = F-5-16).
2. **Ledger:** documented: `cbf_velocity_filter.py`, `cbf_OSCBF_filter.py`,
   `rt_velocity_blender_controller.cpp`, `rt_velocity_blender.yaml`,
   `rt_velocity_blender_controller.xml`, `test_cbf_velocity_filter.py`,
   `test_torque_stack_external_plant_off_identical.py`. Partial: `ros_setup.py`
   (`init_pinocchio_and_capsules` and `make_planning_scene_callback` are not read; they are
   re-exported by `simulation_imports.py`), `pentagon_torque_commander.py` (only the law).
3. **New finding:** F-5-16 (stale executor YAML, dormant `[ACTIVE]` log, commander docstring).
4. **Exact next action:** ch. 11. Read `utils/iso_ssm.py` in full, then `iso_safety_monitor.py`,
   `iso_evidence_logger.py`, `scripts/iso_preflight_check.py`, `iso_evidence_report.py`,
   `iso_pfl_speed.py`, `iso_constants_measure.py`, the ISO rows of `cbf_safety_filter` and the ISO
   tests (names and asserted constants).

## C-032 — 2026-11-11 — Stage 5 — ISO sources read; ch. 11 scripts extended

- Baseline / HEAD / check: `ba68077052e8` / `a66a134` / (README link still pending)
1. **Read in this session (Verified):**
   - `iso_ssm.py` (all); `iso_safety_monitor.py` (all);
   - `iso_evidence_logger.py` (constructor, `_tick`, `_evaluate`, columns, events);
   - `iso_preflight_check.py` (all); `iso_evidence_report.py` (D1, separation, cross-check, the
     check list); `iso_pfl_speed.py` (docstring); `iso_constants_measure.py` (`cmd_stop`,
     `c_from_detection_capability`, sub-commands);
   - filter ISO hooks: `_iso_configure`, the ISO-stop branch of `_qp_tick`, `_iso_stop_active`,
     `_brake_authority_fault`, `_empty_frame_fault`, the `/cbf_status` ISO tail;
   - `cbf_state_rows` SSM speed rows (L3478–3570) and `link_speed_row`;
   - the torque-stack ISO wiring (monitor delay 3 s, preflight, evidence logger);
   - the commander's `_iso_safety_cb`;
   - ISO test names; `watchman_profile.md` and `SAFETY.md` headings (leads only).
2. **`check_iso.py` now 22/22:**
   - 8: stop-latch deadlock, reproduced with the production monitor methods;
   - 9: the builder's S_p diagnostic equals the gap;
   - 10: STALE latch at start, and no age on the cbf_status flag.
3. **Findings:** F-5-17 (deadlock), F-5-18 (two S_p meanings), F-5-19 (liveness, boot race
   Inferred), F-5-20 (placeholder gate preflight-only); F-5-13 extended.
4. **Exact next action:** write `11_iso_safety_layer.md` (this checkpoint's facts plus F-5-8 …
   F-5-14 and F-5-17 … F-5-20), then update the ledger for the ch. 11 files.

## C-033 — 2026-11-11 — Stage 5 — chapter 11 written

- Baseline / HEAD / check: `ba68077052e8` / `a66a134` / (README link still pending)
1. **Done:**
   - `11_iso_safety_layer.md` §1–§10, equations (11.1)–(11.9), with a worked example pinned by
     `check_iso.py` 11 (now 28/28) and an explicit non-claim of conformity;
   - the remaining parts of `iso_evidence_logger` read (`_write_manifest`, input callbacks).
2. **Ledger:**
   - documented: `iso_ssm.py`, `iso_safety_monitor.py`, `iso_evidence_logger.py`,
     `iso_preflight_check.py`;
   - partial: `iso_evidence_report.py`, `iso_constants_measure.py`, `iso_pfl_speed.py`,
     `watchman_profile.md`, the 10 ISO tests (names only).
3. **Noted for ch. 13:** the evidence logger's `tau_max_abs` comes from `/NS_1/torque_cmd`, which
   excludes gravity (09), so it is not the joint torque.
4. **Exact next action:** ch. 13 inventory. Read `experiment_logger.py`, then `logging_utils.py`
   and `cbf_diagnostics.py`, then the overlay and visualisation nodes, then the scripts (docstrings,
   inputs, outputs).

## C-034 — 2026-11-11 — Stage 5 — ch. 13 sources inventoried; observability checks written

- Baseline / HEAD / check: `ba68077052e8` / `a66a134` / (README link still pending)
1. **Read (Verified):**
   - `experiment_logger.py`: constructor, header, every callback, the start of `sample`,
     `_write_manifest`, `_build_kinematics`, the plot list;
   - `cbf_diagnostics.py`;
   - `logging_utils.py`: structure, `format_cbf_diag` docstring and call site;
   - `run_metadata.py`, `simulation_imports.py`;
   - the headers and interfaces of `trajectory_overlay.py`, `trajectory_trace.py`,
     `visualization.py`, `capsule_overlay_node`, `distance_visualization_node`, `tag_overlay_node`,
     `trajectory_overlay_node`, `trajectory_visualization_node`;
   - every ch. 13 script: summary, inputs (live/bag/CSV), outputs;
   - `ball_throw_eval.read_bag`, `latency_budget` (header, publishers `/lb/*`), `bag_replay.launch.py`
     (header), the torque-stack rosbag block;
   - the names of the ch. 13 tests; `make_ros_node_graph.py` and `trajectory_rviz.rviz` (interface).
2. **`check_observability.py` 11/11:**
   - F-5-21 reproduced on `ExperimentLogger.joint_state_cb`; Runtime (recorded) pattern in 26 % of
     the rows of four sim runs;
   - no age check; legacy h; the bag topic list; zstd vs `.db3`; `tau_max_abs`; `run_metadata`.
3. **Findings:** F-5-21 (finger rows corrupt the logger), F-5-22 (bag gaps), F-5-23 (misleading
   logger diagnostics).
4. **Exact next action:** write `13_observability_and_tools.md`; then README/`run_all.sh`/results
   for `tools/stage5_verification/`, the ledger, 00_INDEX, and the final checks.

## C-030 — 2026-11-11 — Stage 5 — chapter 10 written; ch. 13 inventory received

- Baseline / HEAD / check: `ba68077052e8` / `a66a134` / check_state (to run)
1. **Done:**
   - `10_alternative_controllers.md` (§1–7, equations 10.2–10.12);
   - ch. 01 §4.2 corrected (F-5-1, old wording kept).
2. **Ch. 13 subagent report received (UNVERIFIED until spot-checked).** Leads:
   - the logger reads only `/cbf_status` data[0..10] of 41;
   - the `cbf*`/`min_h` columns come from the legacy MultiDistance with the logger's own d_safe;
   - `write_runtime_metadata` has no production caller;
   - the TCS bag omits `/NS_1/iso_safety`, `/NS_1/torque_saturation` and `/rosout`;
   - the logger's `experiment_name` default is `"bag_02_dynamic_test"`;
   - `watch_obstacle_tracks` defaults to an unpublished topic;
   - `throw_clearance` hard-codes a nonexistent `rosbag/` dir;
   - `pipeline_rate_monitor` has stale nominal rates;
   - the `iso_constants_measure uncertainty` topic default is `/cams/d455/...`;
   - `distance_visualization_node` duplicates `real_time_distance`'s overlay.
3. **Exact next action:** spot-check those leads in a host script
   `tools/stage5_verification/check_observability.py`; then write `11_iso_safety_layer.md` and
   `13_observability_and_tools.md`.

## C-031 — 2026-11-11 — Stage 5 — observability facts verified

- Baseline / HEAD / check: `ba68077052e8` / `a66a134` / check_state (to run)
1. **Done:** `check_observability.py` (host) 13/13. It turned the subagent's main leads into Verified
   facts (two of my own slicing errors fixed; the `sim_runs` data directory is excluded from the
   caller scan).
2. **Findings:** F-5-16 … F-5-19 added to PROGRESS §4.
3. **Exact next action:** write `11_iso_safety_layer.md`, then `13_observability_and_tools.md`,
   then the stage5 README/run_all, ledger, 00_INDEX, final checks.

## C-035 — 2026-11-11 — Stage 5 — complete; parallel-session reconciliation; stopped for review

- Baseline / HEAD / check: `ba68077052e8` / `a66a134` / `check_state.py` consistent (exit 0)
1. **Parallel session (record).** A second Claude session (another terminal) worked on Stage 5 at
   the same time as this one. Its entries are the second C-030 and C-031 above, appended after
   C-034. They are left as written (append-only log): their numbers duplicate this session's
   C-030/C-031, and they are the parallel session's account, not a continuation of C-034.
   At 16:23–16:25 the parallel session:
   - replaced `tools/stage5_verification/check_observability.py` with its own seven host checks;
   - added four rows numbered F-5-16…F-5-19 to PROGRESS §4 (IDs already in use, with other
     meanings);
   - set the §0 "Last updated" to its C-031;
   - saved its own version of `11_iso_safety_layer.md` over this session's chapter.
2. **Reconciliation (approved by the user in this session; the other session was stopped first).**
   Nothing was deleted:
   - `11_iso_safety_layer.md`: this session's chapter was restored from the session record, because
     it is the version that F-5-17…F-5-20, `check_iso.py` 8–11, ch. 13 and the README cite. One
     verified row was added from the parallel draft (the test gaps). The parallel draft is kept
     verbatim in `drafts/11_iso_safety_layer.parallel_session.md`; only its relative links were
     changed, plus a header note.
   - `check_observability.py`: the two versions were merged. This session's checks are 1–4 and the
     parallel session's are 5–11, renumbered only; 24/24 pass.
   - PROGRESS §4: the four duplicate rows were renumbered **F-5-24…F-5-27**. Each row keeps its text
     and a note of its original ID; the check numbers now follow the merged script, and the section
     numbers follow the written ch. 13. The F-5-16…F-5-19 cited in the parallel C-031 and in the
     preserved draft mean F-5-24…F-5-27.
   - Ch. 13 integrates F-5-24…F-5-27: §2.1 (`run_metadata`), §2.4 (three columns), §4 (ages not
     in the CSV), §7 (stale tool defaults), §9 rows 14–16, §12.
3. **Stage 5 deliverables:**
   - `10_alternative_controllers.md`, `11_iso_safety_layer.md`, `13_observability_and_tools.md`;
   - `tools/stage5_verification/`: README, `run_all.sh`, `results/observed_2026-11-11.txt`;
     **92/92 pass** (host 5; container 19 + 16 + 28 + 24);
   - ledger: pending 178, partial 107, read 4, documented 57; 00_INDEX rows 10/11/13 written and a
     stage5 artefact row; PROGRESS §0/§1/§2/§5 (Q-5-1…Q-5-4).
4. **Final checks:**
   - every script was re-run after the last edit;
   - the equation references of the scripts and the README were checked against chapters 10/11/13
     (the old numbering in `check_oscbf.py` and `check_iso.py` was corrected);
   - cross-chapter `NN §x.y` references were checked against the headings;
   - `check_state.py` reports the relative links consistent;
   - `git diff --stat ba68077` on the five ROS packages is empty, and `git status` shows changes only
     under `docs/framework_study/`.
5. **Findings Stage 5:** F-5-1…F-5-27 (F-5-24…27 renumbered as above).
6. **Exact next action:** wait for the user's review of Stage 5. Stage 6 (`12_simulation.md`) is
   identified, **not started and not approved**.

## C-036 — 2026-11-11 — Stage 6 — started

- Baseline / HEAD / check: `ba68077052e8` / `bb71534` (Stage 5 committed and pushed by the user) /
  `check_state.py` consistent (exit 0)
1. **Approval:** the user approved ONLY Stage 6. Deliverables:
   - `12_simulation.md` and `SIMULATION_VALIDATION_PROTOCOL.md`;
   - `tools/stage6_verification/` (README, run instructions, expected and observed results,
     limitations).
   No Gazebo, no ROS launch, no source or configuration change, no commit. The protocol is
   documented, not executed.
2. **Single writer:** `ps` shows one Claude session (this one). The parallel session of C-035 is no
   longer running.
3. **Exact next action:** read the ch. 12 sources: launch files and plant, `sim_config`,
   `conditions`, `scenarios`, the sim nodes, then `simexp`, the batch path and the tests.

## C-037 — 2026-11-11 — Stage 6 — plant, world, obstacles and conditions read

- Baseline / HEAD / check: `ba68077052e8` / `bb71534` / consistent
1. **Read (Verified):**
   - the whole of `gz_cbf_stack.launch.py` and `franka_simulation/launch/gz_fr3_plant.launch.py`;
   - in `franka_simulation`: `utils/gz_robot_description.py` (all), `utils/gz_world.py` (all), and
     `src/scenario_obstacles_system.cpp` (laws, PreUpdate/PostUpdate, start, target);
   - in `simexp`: `obstacle_laws.py`, `scenario_laws.py`, `truth_geometry.py`, `sim_config.py`,
     `conditions.py` (all);
   - `conditions.yaml`: the `cbf:` block and the `full`/`minimal` blocks; every condition resolved
     with the production `resolve` and with `C3.effective_params('sim:<c>')`.
2. **Facts to carry:**
   - truth clearance is between the control-point spheres and the obstacle spheres;
   - the obstacles have no collision element;
   - `full` = `hw_default` minus go-around, at 100 Hz instead of 300 Hz;
   - `minimal` changes 19 effective parameters; its "no braking margin" and "no range uncertainty"
     flags are no-ops (`full` already has them off);
   - sim manifests carry a git SHA, unlike the logger manifests.
3. **Findings:** F-6-1 (no recorded run at the baseline), F-6-2 (`'1e-05'` string chain).
4. **Exact next action:** read `scenarios.yaml` + `scenario_catalog`, the sim nodes (supervisor,
   ground truth, reflex, scenario commander, emulated perception, markers), `depth_sim_adapter`
   and `config/sim/*`.

## C-038 — 2026-11-11 — Stage 6 — nodes, batch, scoring read; checks written

- Baseline / HEAD / check: `ba68077052e8` / `bb71534` / consistent
1. **Read (Verified):**
   - `scenario_catalog.py`, `scenarios.yaml` (all 100 names resolved);
   - the nodes `episode_supervisor`, `reflex_monitor` + `reflex_checks`, `ground_truth_node`,
     `scenario_commander`, `emulated_perception` + `emulation`;
   - batch and scoring: `run_gz_scenarios`, `runner`, `procs`, `batch`, `closed_loop`, `analysis`;
   - `estimator_metrics` (structure and `score_run`), the docstrings and function lists of
     `attribution`, `offline`, `provenance`, `graph_contract`, `control_regression` and `report`;
   - in `franka_simulation`: `depth_sim_adapter` + `utils/depth_conversion`, and
     `config/sim/{perception_sim,depth_adapter}.yaml`.
2. **Checks written:** `tools/stage6_verification/`:
   - `check_conditions.py` 11/11 (host);
   - `check_obstacle_laws.py` 17/17 (host);
   - `check_sim_runs.py` 2/2 (host);
   - `check_scoring.py` 23/23 (container);
   - `check_sim_geometry.py` 15/15 (container);
   - `check_installed.py` 1/1 (container).

   Test errors fixed: an over-broad text pattern, an invented armature bound (replaced by the exact
   disk bounds), and an over-strong "every run" claim.
3. **Findings:** F-6-3 … F-6-14 logged in PROGRESS §4.
4. **Exact next action:** write `run_all.sh`, the README and the observed results; then
   `12_simulation.md` and `SIMULATION_VALIDATION_PROTOCOL.md`; then ledger, index and progress
   updates.

## C-039 — 2026-11-11 — Stage 6 — complete; stopped for review

- Baseline / HEAD / check: `ba68077052e8` / `bb71534` (Stage 6 not committed) / consistent
1. **Deliverables:**
   - `12_simulation.md`: §1–§14, equations (12.1)–(12.22), all displayed; part A §2–§3, B §10,
     C §4, D §5–§7, E §8–§9; consequences §13; findings §14;
   - `SIMULATION_VALIDATION_PROTOCOL.md`: the ten-step rule; Phases 1–6; acceptance criteria with
     their sources, every other threshold marked REQUIRES USER APPROVAL; evidence preservation;
     revert. Documented, not executed;
   - `tools/stage6_verification/`: 6 scripts + `_common6.py`, `run_all.sh`, README,
     `results/observed_2026-11-11.txt`, **69/69 PASS** (rerun after the final edits).
2. **Updated:** PROGRESS §0, §1, §2, §4 (F-6-1…F-6-14), §5 (Q-6-1…Q-6-5), §7 (leads checked);
   00_INDEX (banner, ch. 12, protocol, stage 6 tools); ledger (ch. 12: 23 documented, 39 partial,
   1 pending; totals pending 130 · partial 134 · read 2 · documented 80).
3. **Verification:**
   - `check_state.py`: consistent (121 relative links in 32 files);
   - `git diff ba68077 -- franka_experiments franka_simulation_experiments franka_rt_controllers
     franka_msgs franka_simulation` is empty;
   - nothing launched: no Gazebo, no ROS graph, no pytest, no colcon.
4. **State warning:** the container's installed workspace ≠ the baseline source (F-6-3).
5. **Exact next action:** wait for the user's review. Stage 7 needs a separate, explicit approval.

## C-040 — 2026-11-11 — Stage 7 — started

- Baseline / HEAD / check: `ba68077052e8` / `476109b` (Stages 0–6 committed and pushed) / consistent
- Approval: the user's pasted prompt "execute ONLY Stage 7 — Final Synthesis, Code Classification,
  Coverage Audit and Documentation Consolidation". No refactoring, no Gazebo, no commits.
- Single writer: no other session is known to be writing to `docs/framework_study/`; tree clean at start.
- Done so far: `tools/stage7_verification/inventory.py` (static evidence per ledger file: definitions,
  static and string imports, entry points, launch references, test importers, chapter citations) →
  `results/inventory.{json,md}`.
- Exact next action: targeted reading of the unread safety-critical parts (`self_collision.py`,
  the uncited builders of `cbf_state_rows.py`, the uncited methods of `cbf_safety_filter.py`,
  `singularity_recovery.py`, the small pending utils), then the test traceability.

## C-041 — 2026-11-11 — Stage 7 — safety-critical reading pass 1; install provenance

- Baseline / HEAD / check: `ba68077052e8` / `476109b` / consistent (Stage 7 edits uncommitted)
1. **Read (in full):**
   - `utils/self_collision.py`;
   - `utils/singularity_recovery.py`;
   - `utils/cbf_utils.py`, `utils/node_utils.py`;
   - `scripts/pin_rt_thread.sh`;
   - both `package.xml`, `setup.py`, `setup.cfg`, `MANIFEST.in`, `CMakeLists.txt`, `pytest.ini`,
     the `.gitignore` files.
2. **Read (the functions no chapter cited):**
   - `cbf_state_rows.py`: retreat_*, joint_limit_risk_margin, risk_slack_weight, evidence_margin,
     fitted_rate, measured_curvature_radius, in_self_mask, in_self_shadow, memory_surface_gap,
     set_input_rate;
   - `cbf_safety_filter.py`: `_joint_state_frozen`, `_on_iso_safety`, `_iso_stop_active`;
   - `ros_setup`/`avoidance_math`: the velocity-stack model and joint ordering.
3. **Findings:**
   - F-7-1: the singularity recovery quintic ends at q̇ = v₀, and with \|v₀\| > 0.5 rad/s the plan
     diverges (457 s, tens of rad);
   - F-7-2: stale `TODO[LEGACY]` markers;
   - F-7-3: the `select_gamma` docstring;
   - F-7-4: the install is a mixed `fr3-student-sim` build (the cause of F-6-3; Q-6-1 answered).
   - Chapter 06 got a Stage 7 correction note (6.R1).
4. **Ledger:** documented `self_collision` (ch 08), `singularity_recovery` (ch 06), `cbf_state_rows`,
   `cbf_safety_filter`.
5. **Scripts:** `stage7_verification/inventory.py` and `check_install_provenance.py` (3/3 PASS).
6. **Exact next action:** write `check_unread_functions.py` (F-7-1, F-7-3, risk weight) and
   `check_legacy_markers.py`. Then the remaining pending non-test files (`rtd_debug`, hand-eye,
   calibration configs, `control_regression_scenarios.yaml`), then test traceability.

## C-042 — 2026-11-11 — Stage 7 — test traceability and build facts gathered

- Baseline / HEAD / check: `ba68077052e8` / `476109b` / consistent (Stage 7 edits uncommitted)
1. **Scripts:**
   - `check_unread_functions.py`: 9/9 PASS (F-7-1 reproduced 4 ways; F-7-3; the slack weight; the
     joint-limit risk margin; segment/segment vs brute force; retreat displacement = ∫ speed);
   - `test_traceability.py`: 128 test files, 1487 test functions, 0 stale imports. Infrastructure
     per file: pure 74, ros 22, config 25, textual 20, gazebo 5, data 3, pinocchio 2, ml 1.
     Replicas confirmed by hand: `test_phase_governor.py` (whole file mirrors the node),
     `test_cbf_velocity_filter.py::test_gamma_continuous` (inlines `select_gamma`), and one helper
     in `test_cbf_state_rows.py` (L732, mirrors `_obstacle_speed`). `test_cbf_multi_cp_qp` was a
     false positive of the regex.
2. **Facts for ch. 14:**
   - the Dockerfile (ros:humble-ros-base; robotpkg Pinocchio; pip pins numpy 1.26.4, qpsolvers
     4.3.3, osqp < 1.0, torch/mujoco/sb3/onnxruntime);
   - docker-compose (repo bind-mounted at `/ros2_ws/src`; `build`, `install` and `log` live in the
     container layer);
   - the entrypoint; the container versions (pytest 6.2.5, Pinocchio 4.0.0, scipy 1.15.3, osqp
     0.6.7.post3);
   - the colcon build history (mixed symlink and copy builds);
   - `franka_simulation` install facts added to F-7-4.
3. **Exact next action:** write `14_build_launch_test.md`. Then 15, 16 (consolidating F-0-1 …
   F-7-4), the guide comparison, A/B/C, `REFACTORING_READINESS.md`, `check_docs.py`.

## C-043 — 2026-11-11 — Stage 7 — chapter 14 written

- Baseline / HEAD / check: `ba68077052e8` / `476109b` / consistent (Stage 7 edits uncommitted)
1. **`14_build_launch_test.md`:**
   - workspace and packages; declared and undeclared dependencies; Docker;
   - per-package install mechanics; copy vs symlink;
   - where configuration is read from; the F-6-3/F-7-4 timeline and the detection commands;
   - a proposed revision-tied clean build (NOT EXECUTED); the config freshness loop; environment
     reproduction;
   - the launch-file table; test suites and how to run them; the F-7-5 cwd rule; replica and
     textual tests;
   - runtime diagnostics; the `d_safe` example; consequences of modification.
2. **F-7-5 logged:** the test cwd decides source vs install.
3. **Ledger:**
   - documented, ch 14: the 11 build-metadata files and `pin_rt_thread.sh`;
   - documented: `cbf_utils`, `node_utils`;
   - read: `control_regression_scenarios.yaml`;
   - partial (interface level): `rtd_debug`, `handeye_eye_in_hand_node`, the 2 hand-eye launches,
     `camera_EE_extrinsic.yaml`;
   - **every remaining `pending` test → `partial`**, meaning static traceability only (imports,
     infrastructure, test counts, docstrings, machine-extracted by `test_traceability.py`);
     assertions not read except those named in ch 14 §7.4.
4. **Exact next action:** `15_code_status.md` (classification), then 16, the guide comparison,
   A/B/C, REFACTORING_READINESS, `check_docs.py`.

## C-044 — 2026-11-11 — Stage 7 — chapter 15 written

- Baseline / HEAD / check: `ba68077052e8` / `476109b` / consistent (Stage 7 edits uncommitted)
1. **`15_code_status.md`:**
   - the classes and evidence routes;
   - classification tables for every production file of both packages: nodes, the Pipeline A core,
     perception, alternatives, no-consumer files, configuration, scripts, simulation;
   - the `TODO[LEGACY]` marker reconciliation (4 of 22 false or misleading);
   - the flag layer; the summary; removal rules.
2. **Corrections made while writing:**
   - the ISO nodes are not started by default (launch_defaults L292/L301);
   - `obstacle_sim`'s gate is `sim_obstacle.enabled`.
3. **Exact next action:** `16_issues_and_discrepancies.md`. Read all of PROGRESS §4 (F-0-1 …
   F-7-5); categorize, prioritize, cross-link; then the guide comparison.

## C-045 — 2026-11-11 — Stage 7 — chapter 16 Parts A–D written

- Baseline / HEAD / check: `ba68077052e8` / `476109b` / consistent (Stage 7 edits uncommitted)
1. **`16_issues_and_discrepancies.md`:** all 120 findings (F-0-1 … F-7-6) categorized into 11
   tables, with severity, priority, confidence, Num, CL, direction and links.
   - Part C: 12 root-cause groups, 10 corrections and 4 contradictions discussed.
   - Part D: the P0–P3 lists.
2. **Re-verified at the baseline** (independent of earlier stages):
   - F-4-1 (`obstacle_slack_mode: family`);
   - F-4-12 (`_update_constraints` needs both `_js` and `_obs`);
   - F-4-6 (the effort clip is under `iso_enabled`);
   - F-4-7 (`rt_torque_controller.cpp` L121: "nessuna saturazione SW").
3. **New: F-7-6** (a false comment about clipping).
4. **Script attributions in the Num column** were checked against the PROGRESS evidence and the
   stage READMEs; 7 corrected.
5. **Exact next action:** the guide comparison (Part E of ch. 16). Then A/B/C, REFACTORING_READINESS,
   `check_docs.py`, and the 00_INDEX rewrite.

## C-046 — 2026-11-11 — Stage 7 — chapter 16 Part E (guide vs code) written; resumed in a new account

- Baseline / HEAD / check: `ba68077052e8` / `476109b` / check_state exit 1 before this entry (expected
  mid-stage: PROGRESS §2 counts not refreshed since Stage 6; link to the not-yet-written
  `REFACTORING_READINESS.md` from ch. 14). Stage 7 edits uncommitted.
- **Resumption:** the previous account stopped after C-045 (usage limit). This session re-read
  CLAUDE.md, PROGRESS §0/§4, C-040…C-045, ch. 16, and the untracked Stage 7 files. Nothing had been
  saved after C-045: Part E was a 3-line stub; B, C, `REFACTORING_READINESS.md`, `check_docs.py`,
  and the Stage 7 README/run_all/results did not exist. The PROGRESS §0 resume card was still at C-040
  (the previous session did not overwrite it at C-041…C-045); corrected now.
1. **Analysed:** the old guide against the baseline, mechanically (`check_guide_vs_code.py`: §15.2,
   §15.3, §15.6/§15.11.5 digests, links, §15.1/§15.4 identifiers, `d_safe`, E1–E11) and by reading
   (§1.1, §6.7, §7.3–7.4, §8.7, §9.1–9.4, §10.2–10.4, §12.7, §13.1).
   - Key fact: the guide hashed **dirty trees**; identity is taken from its digests, not `ce80f36`.
2. **Remaining in this stage:** appendices A (regenerate), B (equation index), C (glossary);
   `REFACTORING_READINESS.md`; the coverage audit; the cross-chapter consistency pass;
   `check_docs.py` (ch. 16 already promises it), the Stage 7 README, `run_all.sh`, recorded results;
   00_INDEX final; final verification.
3. **Files read:** the guide (sections above); at the baseline: `cbf_safety_filter._solve`,
   `cbf_qp_assembly.build_row_rhs` (docstring), `test_rate_scaling.py` L240–360, `fr3_control.yaml`
   (the post-guide keys, `joint_limits`), `fr3_complete.yaml` (`tracking`), `experiment_logger`
   L150–160, `handeye_eye_in_hand_node` L200, `torque_control_stack` diff `ce80f36..ba68077`.
   No ledger status changed (all already `documented`/`partial` with their chapters).
4. **Documentation updated:** ch. 16 Part E (E.1–E.9), header (123 findings, "Part E"), B.8/B.9/B.11
   rows, D.3/D.4; PROGRESS §4 (F-7-7…F-7-9), §5 (Q-7-1…Q-7-4, which ch. 15/16 already cited but
   were never defined); new script `tools/stage7_verification/check_guide_vs_code.py` (21/21 PASS).
5. **Findings:** F-7-7 (shipped-config test contradicts the YAML; static), F-7-8 (the guide is stale;
   summary), F-7-9 (private rclpy attribute). F-0-9's "19 commits" is 20 by `git rev-list` (noted in
   E.1, F-0-9 not edited). Q-7-1…Q-7-4 added.
6. **Exact next action:** regenerate `A_file_index.md` from `ledger/ledger.json` (chapter, status,
   class from ch. 15); then write `B_equation_index.md` by collecting the numbered equations of
   chapters 04–13 with their `file::function` references.

## C-047 — 2026-11-11 — Stage 7 — appendices A, B, C written

- Baseline / HEAD / check: `ba68077052e8` / `476109b` / check_state exit 1 (only the missing
  `REFACTORING_READINESS.md` link remains; §2 counts refreshed below)
1. **Analysed / written:**
   - `A_file_index.md` regenerated by the new `tools/stage7_verification/gen_file_index.py` (stdout →
     file) from `ledger.json`, `inventory.json` and ch. 15: 346 files by primary chapter, with status,
     ch. 15 class, production importers, launch references, tests, citing chapters.
   - `B_equation_index.md` generated by the new `gen_equation_index.py`: 122 numbered equations of
     ch. 04–13; 106 with a code pointer (chapter tokens plus a `MANUAL` table whose every symbol was
     checked with `git grep` at the baseline); 16 without, listed (derivation steps and theory, e.g.
     (4.9)/(9.1) dynamics, (7.6)/(7.8) HOCBF theory).
   - `C_glossary.md` (hand-written): symbols, terms, and the cross-chapter symbol collisions
     (σ, s, α, λ, γ, C).
2. **Remaining:** `REFACTORING_READINESS.md`; coverage audit; consistency pass; `check_docs.py`; Stage 7
   README, `run_all.sh`, results; final `00_INDEX.md`; final verification.
3. **Ledger:** the old guide → `partial` (ch. 16, stage 7: the sections listed in 16 E.1). Counts now
   pending 18, partial 228, read 3, documented 97.
4. **Documentation updated:** A, B, C; PROGRESS §2.
5. **Findings / uncertainties:** none new. The ch. 15 class column in A is parsed from ch. 15 tables;
   grouped rows (e.g. `depth_intrinsics`/`rgb_intrinsics`) carry the group's combined class.
6. **Exact next action:** write `REFACTORING_READINESS.md` (10 sections of the stage prompt), using
   ch. 14 §5–§7 (build/tests), ch. 15 §8–§9 (classes, removal rules), ch. 16 Part D (priorities) and
   `SIMULATION_VALIDATION_PROTOCOL.md` (baseline runs).

## C-048 — 2026-11-11 — Stage 7 — REFACTORING_READINESS.md written

- Baseline / HEAD / check: `ba68077052e8` / `476109b` / (run after this entry)
1. **Written:** `REFACTORING_READINESS.md`, the 10 sections of the stage prompt: readiness verdict
   (plan yes, execute no); investigations I-1…I-6; removable candidates; do-not-remove list;
   regression tests by component (from `inventory.json`); missing tests (11 gaps); baseline
   simulations; user decisions; workstreams W0–W10; the safest sequence and the per-change gate.
   ch. 14 §7.4 link corrected to §6 (the gaps section).
2. **Remaining:** coverage audit (pending/partial production files), consistency pass, `check_docs.py`,
   Stage 7 README / `run_all.sh` / recorded results, final `00_INDEX.md`, final verification.
3. **Files read:** `inventory.json` (test importers of 32 safety-critical files), ch. 14 §7,
   ch. 15 §8–§9, protocol §0 and §10. No ledger change.
4. **Documentation updated:** `REFACTORING_READINESS.md` (new), ch. 14 L407.
5. **Findings:** none new. Test-importer counts are static (`inventory.py`), not executed coverage.
6. **Exact next action:** coverage audit: list `pending`/`partial` non-test production files from
   `ledger.json`; read the small safety-relevant ones not yet read; record the remaining gaps in
   PROGRESS §2 (Stage 7 block) and in 00_INDEX.

## C-049 — 2026-11-11 — Stage 7 — coverage audit

- Baseline / HEAD / check: `ba68077052e8` / `476109b` / consistent at C-048
1. **Analysed:** the `pending`/`partial` non-test files of the ledger, prioritising the shipped path.
   Read in full at the baseline: `utils/rate_scaling.py` (`FrameRateEstimator`, `tau_for_alpha`),
   `utils/timing_law.py` (`ExponentialTimingLaw`, `TrapezoidalTimingLaw`), `utils/params.py`.
   Added coverage addenda: ch. 03 §9, ch. 06 §14, ch. 08 §10.
2. **Remaining:** consistency pass; `check_docs.py`; Stage 7 README / `run_all.sh` / results; final
   `00_INDEX.md`; final verification.
3. **Ledger:** `params.py` → documented (ch 03), `timing_law.py` → documented (ch 06),
   `rate_scaling.py` → documented (ch 08). Totals: documented 100, read 3, partial 225, pending 18.
   PROGRESS §2 has the Stage 7 block with the full gap list (inventoried-only vs partially reviewed).
4. **Documentation updated:** ch. 03, 06, 08 addenda; PROGRESS §2, §4; ch. 16 (F-7-10 row, 124
   findings); REFACTORING_READINESS (count).
5. **Findings:** F-7-10 (`params.py` drops `description`; no descriptor; validation at declaration
   only). Runtime `ros2 param set` validation: Unverified.
6. **Exact next action:** write `tools/stage7_verification/check_docs.py` (findings ↔ ch. 16 rows,
   Q-IDs defined, ch. 15 names every non-test production file, equation references resolve, links,
   chapter template sections); run it; fix what it finds.

## C-050 — 2026-11-11 — Stage 7 — check_docs.py and the consistency pass

- Baseline / HEAD / check: `ba68077052e8` / `476109b` / consistent at C-049
1. **Written:** `tools/stage7_verification/check_docs.py` (11 documentation checks: findings ↔ ch. 16
   rows and total, cited F/Q IDs defined, ch. 15 names every non-test production file, equation
   references resolve, "Consequences" sections, links, generated appendices current, verification
   directories complete, resume card, no superseded QP-size statements). 13/14 PASS; the remaining
   FAIL is the missing Stage 7 README/run_all/results (next action).
2. **Consistency pass** (grep across all chapters): no chapter claims six slack families or ℝ¹³;
   every `d_safe` 0.15 mention is qualified (install, comment, docstring, or 1.5·d_safe); rates
   agree (perception 90 Hz, rebuild 50 Hz, QP 300 Hz, commander 100 Hz, joint states and RT 1 kHz);
   topic names agree, with the short forms noted as shorthand in C §1.
3. **Fixes made because of the checks:** ch. 15 §6.1 now names the two hand-eye launch files; ch. 15
   §6.3 gets a row for `franka_logs/plot_franka_log.py`; A regenerated.
4. **Findings:** F-7-11 (Stage 0's `franka_logs/` exclusion hides one tracked tool from the ledger;
   recorded, ledger not extended). 125 findings in total.
5. **Exact next action:** write `tools/stage7_verification/README.md` and `run_all.sh`; run all Stage 7
   host scripts; save `results/observed_2026-11-11.txt`; then the final `00_INDEX.md`.

## C-051 — 2026-11-11 — Stage 7 — complete; stopped for review

- Baseline / HEAD / check: `ba68077052e8` / `476109b` / check_state consistent (run after this entry)
1. **Done in this step:** `tools/stage7_verification/README.md` (the three kinds of check:
   defect reproduction, correct behaviour, static/documentation), `run_all.sh`,
   `results/observed_2026-11-11.txt` (47/47, exit 0; `inventory.py` and `test_traceability.py`
   refreshed their results first, then A was regenerated); final `00_INDEX.md` (status, chapter
   table with 14/15/16/R/A/B/C, reading paths, the Stage 7 tools row, the `franka_logs` exception).
2. **Final verification:**
   - Stages 2–6 `run_all.sh` re-run: 126 + 85 + 61 + 92 + 69 = 433/433 PASS (outputs not re-recorded;
     the stage `results/observed_2026-11-11.txt` files are unchanged);
   - Stage 7: 9 + 21 + 14 + 3 = 47/47 PASS (plus the two refresh scripts);
   - `check_docs.py`: findings ↔ ch. 16 (125), IDs, ch. 15 coverage, equation references, links,
     appendices current, resume card — 14/14;
   - `git diff --name-only ba68077 -- . ':!docs/framework_study' ':!CLAUDE.md'`: empty; no untracked
     file outside `docs/framework_study/`; 3 stashes untouched; branch `humble-mattia`.
3. **Remaining uncertainties:** every closed-loop consequence of the P0 findings (no baseline run
   exists, F-6-1, F-7-4); test outcomes at the baseline (not run, Q-7-3); the 11 "not re-checked"
   rows of 16 E.6; the coverage gaps of PROGRESS §2 (Stage 7 block).
4. **Exact next action:** wait for the user's review of Stage 7 and a decision on committing it. The
   refactor needs separate, per-change approval (REFACTORING_READINESS §10).

## C-052 — 2026-11-12 — Baseline preparation (no stage started) — workspace investigation and plan

- Baseline / HEAD / check: `ba68077052e8` / `f7089911decf` / check_state exit 0 (8 documentation-only
  commits; 3 stashes untouched; tree clean before this entry)
1. **Analysed (read-only, at the user's request; no stage, build, test or launch was run):** context
   recovery (CLAUDE.md, PROGRESS, CHECKPOINTS, 00_INDEX, REFACTORING_READINESS, the protocol, ch. 12,
   14, 15, 16); the container workspace. New tool `tools/baseline_prep/probe_workspace_state.py`
   (read-only; `docker cp … -` works on a stopped container), output in
   `tools/baseline_prep/results/observed_2026-11-12.txt`. Observations (to be logged as findings
   refining F-7-4 when the user approves the baseline-preparation phase and its ID prefix; not added
   to §4 now because `check_docs.py` pairs every finding with ch. 16):
   - O-1 the container `franka_ros2` is **stopped** (exit 137, finished 2026-11-11 17:14 UTC); image
     `3ab2ed057f0e` (2026-10-23). The only Dockerfile change since is comments/print text (`1139cdd`).
     No build since `build_2026-11-10_14-42-01`.
   - O-2 `franka_simulation_experiments` is itself mixed: `simexp/*.py` and the launch files are
     symlinks into the source (2026-10-29 symlink build), the 10 programs and 4 config YAMLs are
     copies. The 2026-11-10 copy build left the symlinks in place. Refines ch. 14 §4.3 ("the two
     target packages are copies"). Programs and `simexp` equal the baseline; `conditions.yaml`,
     `scenarios.yaml` equal `42df80e`; `run_control_regression` has no source in either revision.
   - O-3 `franka_experiments` (copy mode): 24 copied files equal `42df80e` and differ from the
     baseline (incl. `cbf_safety_filter`, `cbf_state_rows`, `real_time_distance`, `fr3_control.yaml`,
     `torque_control_stack.launch.py`), 1 differs from both (`self_shadow.py`), 6 leftovers equal
     the baseline, 2 stale `.orig`/`.bak_baseline`: F-7-4 unchanged.
   - O-4 `franka_msgs` (symlink build 2026-11-10 11:26 UTC, before `ba68077` added the six `shadow_*`
     fields): the generated IDL of all 10 messages equals the baseline `.msg` field names and order
     (built from the then-uncommitted tree). Types not compared.
   - O-5 `franka_simulation`: the 34 mapped copied files equal the baseline (incl.
     `config/sim/perception_sim.yaml`, copied 2026-11-06 09:37 UTC before its commit `4db4af2`);
     launch files and `scripts/utils` are symlinks into the source. `libfranka_scenario_obstacles.so`
     (2026-11-05 15:20 UTC, HEAD `03ef58c`, whose `.cpp` lacks the wander law the binary contains):
     equivalence with the baseline `.cpp` Unverified (F-7-4).
   - O-6 `libfranka_rt_controllers.so`, `libcbf_torque_controller.so`,
     `libfranka_ign_ros2_control-system.so`: built 2026-10-29 13:50 UTC with HEAD `976b997`, whose
     package sources equal the baseline (Derived; an uncommitted tree cannot be excluded).
   - O-7 the host power profile is `performance` (intel_pstate EPP `performance`); no `isolcpus`; no
     orphan Gazebo/ROS processes.
   - O-8 PROGRESS §0 still said Stage 7 was uncommitted at `476109b`; it is committed (`f708991`).
     Corrected in §0 by this checkpoint.
2. **Remaining:** everything in the baseline plan (reported to the user, awaiting approval): start
   the container, preserve the pre-rebuild state, clean rebuild, provenance check, tests, baseline
   Gazebo runs; the user decisions Q-6-3, Q-6-4, Q-7-3 and the evidence location (protocol §10).
3. **Files read (ledger status set):** none changed.
4. **Documentation files updated:** this entry; PROGRESS §0; new `tools/baseline_prep/`.
5. **Findings / uncertainties:** O-1…O-8 above (pending IDs). No F- or Q- ID added or closed.
6. **Exact next action:** wait for the user's decision on the baseline plan (step 1: `docker start
   franka_ros2` and the pre-rebuild preservation). Run nothing before that approval.

## C-053 — 2026-11-12 — Baseline preparation, step S1 (preservation) — done; stopped

- Baseline / HEAD / check: `ba68077052e8` / `f7089911decf` / check_state exit 0
1. **Done (S1 only, approved by the user on 2026-11-12):** the pre-rebuild state was preserved,
   read-only, from the **stopped** container (`docker cp … -`), into
   `~/franka_baseline_evidence/baseline_f708991/00_pre_rebuild/` (1.2 GB, 22 files, `SHA256SUMS`
   verified, write-protected): `/ros2_ws/install`, all of `/ros2_ws/build`, `/ros2_ws/log`; container
   and image inspection; apt and pip versions; the probe re-run (unchanged since C-052); Git, stash,
   reflog and host/CPU provenance; the documentation patch and copies of the untracked files.
   Lightweight manifest: `validation/00_baseline/PRESERVATION_MANIFEST.md`.
   User decisions recorded there: evidence outside Git under `~/franka_baseline_evidence/baseline_f708991/`;
   summaries under `docs/framework_study/validation/00_baseline/`; O-1…O-8 stay observations; F-6-5
   and F-6-11 are not fixed in the harness for now; six-package rebuild tentatively preferred, to be
   verified before S3.
2. **Remaining:** S2 (`docker start` + read-only dependency checks), S3, S4, S5, runs; `--filter-cpu`;
   Q-6-3, Q-6-4.
3. **Files read (ledger status set):** none changed.
4. **Documentation files updated:** this entry; PROGRESS §0; new `validation/00_baseline/`.
5. **Findings / uncertainties:** none added. Nothing was deleted, moved or overwritten (the one file
   removed was a wrong, seconds-old output of this step, rewritten correctly before checksumming).
6. **Exact next action:** wait for the user's approval of S2. Run nothing before it.

## C-054 — 2026-11-12 — Baseline preparation, step S2 (container start + dependency verification) — done; stopped

- Baseline / HEAD / check: `ba68077052e8` / `f7089911decf` / check_state exit 0
1. **Done (S2 only, approved by the user on 2026-11-12):** S1 evidence re-verified (22/22, read-only);
   `docker start franka_ros2` → running (entrypoint `vcs import --skip-existing` skipped both
   checkouts, wrote nothing); read-only dependency, workspace, plugin and import checks; the existing
   F-7-4 checks re-run (unchanged: `INSTALLED != SOURCE`); colcon dependency graph. Results:
   `validation/00_baseline/S2_DEPENDENCY_CHECK.md`. S3 proposal: `validation/00_baseline/S3_BUILD_PLAN.md`
   (six packages, copy mode, Release, per-package clean, underlay-only environment; S4 checks; risks).
   Its preconditions and the `console_cohesion` handler were checked; the build itself is untested.
2. **Remaining:** S3 (approval), S4, S5, runs; `--filter-cpu`; Q-6-3, Q-6-4.
3. **Files read (ledger status set):** none changed.
4. **Documentation files updated:** this entry; PROGRESS §0; `validation/00_baseline/S2_DEPENDENCY_CHECK.md`,
   `S3_BUILD_PLAN.md`.
5. **Findings / uncertainties:** observations O-9…O-13 (observations, not findings): PYTHONPATH trailing
   `:`; two Pinocchio installs (4.0.0 used, 4.1.0 unused); four non-rebuilt packages link `franka_msgs`
   (not loaded in sim); untracked files in the `franka_description` checkout; `tf_transformations`
   absent and unused. No missing dependency or version conflict for the in-scope code. A start-up
   "new untracked files" alarm was a misread of the `franka_description` checkout's status.
   The container is left **running** (idle `/bin/bash`).
6. **Exact next action:** wait for the user's approval of S3 (`S3_BUILD_PLAN.md` §3). Run nothing
   before it.

## C-055 — 2026-11-12 — Baseline preparation, step S3 (clean six-package build) — done; stopped

- Baseline / HEAD / check: `ba68077052e8` / `f7089911decf` / check_state exit 0
1. **Done (S3 only, approved by the user on 2026-11-12):** preconditions passed; S1 re-verified;
   the 12 package directories (`build/` + `install/` of `franka_msgs`, `franka_ign_ros2_control`,
   `franka_rt_controllers`, `franka_simulation`, `franka_experiments`, `franka_simulation_experiments`)
   were **moved** into `/ros2_ws/quarantine_s3_20261112/` (with `COLCON_IGNORE`; nothing deleted);
   `colcon build --base-paths src --packages-select <six> --cmake-args -DCMAKE_BUILD_TYPE=Release`
   from the ROS underlay only (contamination guard passed) → **6/6 finished, 34.9 s, exit 0**; no
   compiler/linker warning (only byte-compile-disabled notices and the eigenpy FindBoost message).
   Sanity: copies only (0 symlinks), plugins and executables present, leftovers gone, installed
   `d_safe` 0.10; Git status, stashes and the source tree unchanged; container changed only under
   build/install/log/quarantine. Record: `validation/00_baseline/S3_BUILD_RESULT.md`; evidence
   `~/franka_baseline_evidence/baseline_f708991/01_build/` (write-protected, `SHA256SUMS`).
   Deviations from `S3_BUILD_PLAN.md`: quarantine instead of `rm -rf` (user preference) and
   `--base-paths src` (discovery safety).
2. **Remaining:** S4 (approval): source/install equivalence, message ABI vs the S1 archive, plugin
   `ldd`/CMake cache/symbols, import guard; then F-6-3/F-7-4 re-assessment (documentation). Then S5,
   runs; `--filter-cpu`; Q-6-3, Q-6-4; the fate of the quarantine.
3. **Files read (ledger status set):** none changed.
4. **Documentation files updated:** this entry; PROGRESS §0; `validation/00_baseline/S3_BUILD_RESULT.md`.
5. **Findings / uncertainties:** none added. The install is **not yet validated** (S4). F-6-3/F-7-4 are
   not marked superseded until S4 confirms `INSTALLED == SOURCE`.
6. **Exact next action:** wait for the user's approval of S4 (`S3_BUILD_PLAN.md` §4). Run nothing before it.

## C-056 — 2026-11-12 — Baseline preparation, step S4 (installation and source consistency) — done; stopped

- Baseline / HEAD / check: `ba68077052e8` / `f7089911decf` / check_state exit 0
1. **Done (S4 only, approved by the user on 2026-11-12; quarantine kept by the user's decision):**
   read-only verification of the S3 install. `check_installed.py` → `INSTALLED == SOURCE`;
   `check_install_provenance.py` → 178/178 = `ba68077`, checks 2–3 fail **by design** (obsolete
   historical assertions, script unchanged); probe → copies only, all `=base`, plugins built by S3.
   New read-only `tools/baseline_prep/check_s4_install.py`: 24 PASS, 0 FAIL — all 1158 installed files
   classified by content (303 tracked-equal, 797 S3-generated, 32 ament templates, 26 copied caches);
   `d_safe` 0.10; `franka_msgs` generated sources (495) and library symbols identical to S1, the four
   non-rebuilt linkers resolve; plugins link correctly (Pinocchio 4.0.0, `franka_msgs` from the new
   install), registered in pluginlib, one Gazebo search-path match each; imports from ten contexts load
   only baseline files. Install unchanged since S3; quarantine identical to S3; no repository or
   container change. Record: `validation/00_baseline/S4_INSTALL_VERIFICATION.md`; evidence
   `~/franka_baseline_evidence/baseline_f708991/02_install_verification/` (write-protected).
2. **Remaining:** S5 (tests, approval), runs; `--filter-cpu`; Q-6-3, Q-6-4; the user's decision on
   O-14 (finding ID or not); the fate of the quarantine.
3. **Files read (ledger status set):** none changed.
4. **Documentation files updated:** this entry; PROGRESS §0; PROGRESS §4 F-6-3, F-7-4, F-7-5 and §5
   Q-7-3 (dated re-assessments appended, original text kept); `validation/00_baseline/S4_INSTALL_VERIFICATION.md`;
   `tools/baseline_prep/check_s4_install.py`.
5. **Findings / uncertainties:** observations, not findings: **O-14** `franka_simulation/CMakeLists.txt`
   L144 copies the gitignored `scripts/utils/__pycache__` into the install (26 files; 3 cpython-310
   caches would be loaded but equal a fresh compile, so no stale bytecode runs today; the install is
   not a pure function of the commit). **O-15** `fr3_student_sim`'s symlink install puts
   `/ros2_ws/build/fr3_student_sim` early on `sys.path` (namespace names `config`, `launch`, …);
   no in-scope import is shadowed. **O-9 refined** (the empty entry sits after the install entries,
   before the standard library). Unverified until a runtime step: pluginlib/Gazebo loading and DDS
   message compatibility.
6. **Exact next action:** wait for the user's approval of S5 (tests). Run nothing before it.

## C-057 — 2026-11-12 — Baseline, step S5 (automated test execution) — done; stopped

- Baseline / HEAD / check: `ba68077052e8` / `f7089911decf` / check_state exit 0
1. **Done (S5 only, approved by the user on 2026-11-12):** every test needing neither Gazebo nor
   hardware, run in `franka_ros2` against the S3/S4 install (`source install/setup.bash`,
   `PYTHONDONTWRITEBYTECODE=1 ROS_DOMAIN_ID=77 ROS_LOCALHOST_ONLY=1`, import guard per run).
   - Suite 1, `franka_experiments` pytest from the package directory: 1427 collected, 1383 passed,
     **35 failed**, 9 skipped (26.7 s).
   - Suite 2, `franka_simulation_experiments` (not slow): 121 passed, 22 deselected (Gazebo).
   - Suite 3, `franka_simulation/test/sim`: 39 passed.
   - Smoke scripts:
     - `smoke_cbf_safety_filter` PASSED (one process, 300 Hz, the row binds, both braking fallbacks);
     - `smoke_cbf_construct` FAILED, while exiting 0 (stale stub);
     - `smoke_rl_policy_commander` NOT RUN (no ONNX model).
   - `colcon test` of the six packages:
     - lint passes in `franka_msgs` and `franka_ign_ros2_control`;
     - `franka_simulation` fails 1155 style checks;
     - `franka_rt_controllers` and `franka_simulation_experiments` have no registered tests;
     - the `franka_experiments` re-run gives the identical set of 35 failures.

   The 35 failures fall into four causes, all pre-existing:
   - A: 25 tests written ahead of the unwired features, as announced in `2402e58`;
   - B: 1 (F-7-9, the private rclpy API);
   - C: 1 (F-7-7, `max_coast_s` 0.8 against 0.167);
   - D: 8 (stale launch golden, F-8-1).

   The 9 skips are all NOT RUN, the RL parity tests (F-0-10).

   No Gazebo, launch or ros2_control process was started. Git status and stashes are unchanged;
   install and quarantine are unchanged. Record: `validation/00_baseline/S5_TEST_RESULTS.md`;
   evidence `~/franka_baseline_evidence/baseline_f708991/03_tests/` (31 files, write-protected).
2. **Remaining:** the Gazebo smoke test (S6, needs approval).
   - The 22 slow Gazebo tests and the launch graph contract are unexecuted.
   - User decisions: F-8-1 (regenerate the golden), test fixes, an RL model for the smoke test,
     `--filter-cpu`, Q-6-3, Q-6-4, O-14, the quarantine.
3. **Files read (ledger status set):** none changed (test files and the stub were read for the
   diagnosis only).
4. **Documentation files updated:**
   - this entry;
   - `validation/00_baseline/S5_TEST_RESULTS.md` (new);
   - PROGRESS §0;
   - PROGRESS §4: new subsection with F-8-1…F-8-4; dated outcomes appended to F-0-3, F-0-10, F-7-7
     and F-7-9 (original text kept);
   - PROGRESS §5 Q-7-3 (status appended);
   - ch. 16 B.10: rows F-8-1…F-8-4, total 125 → 129.
5. **Findings / uncertainties:**
   - **F-8-1** stale launch golden;
   - **F-8-2** no green automated gate (pytest red by construction; `colcon test` exits 0 and skips
     the simexp suite);
   - **F-8-3** `smoke_cbf_construct.py` is stale and cannot fail;
   - **F-8-4** `franka_simulation` lint.

   Observations, not findings:
   - **O-16**: `resolve_log_dir`'s write probe touches the gitignored `franka_experiments/franka_logs/`
     (the directory mtime only; the earlier file count was not recorded);
   - **O-17**: production code leaves temporary URDF and YAML files in the container's `/tmp`;
   - **O-18**: pytest's basetemp rotation removed three pre-S5 `/tmp/pytest-of-user` directories.

   Procedural note: `smoke_cbf_construct` was first run from the package directory. The stubs assume
   the repository root, so it was then run from there. Both logs are kept; both fail.
6. **Exact next action:** wait for the user's approval of S6 (the Gazebo smoke test). Run nothing
   before it.

## C-058 — 2026-11-12 — Baseline, step S6A (one Gazebo smoke test) — done; stopped

- Baseline / HEAD / check: `ba68077052e8` / `f7089911decf` / check_state exit 0
1. **Done (S6A only, approved by the user on 2026-11-12):**
   - **Preflight passed:**
     - install == S3 checksums; `check_installed.py` `INSTALLED == SOURCE`; packages resolve to
       `/ros2_ws/install`;
     - no ROS or Gazebo process; resources free;
     - simulation only (`external_plant:=true` skips the franka bringup; the hardware is
       `franka_ign_ros2_control/IgnitionSystem`; `eno1` down; DDS domain 77);
     - `--filter-cpu` not used: no supported choice (no isolated core; the only recorded pinned run
       of this cell timed out). Reported before launching.
   - **One cell, once:** `run_gz_scenarios --scenarios static --conditions full --seeds 0
     --perception true --batch-dir /home/user/s6a_20261112/batch`. 24 s wall; RTF 0.69; episode
     7.170 → 11.180 s sim.
   - **Pipeline verified end to end:**
     - the controllers were active;
     - nominal 300 Hz, rows 30.7 Hz, QP / safe / torque 73.6 Hz;
     - joint 1 moved 0 → 0.7993 rad (goal 0.8; `task_done`, error 9.1e-4 rad);
     - effort = g(q) + `torque_cmd` (Q-1-1 confirmed at runtime).
   - **Safety:**
     - `min_h` +0.068 m, no contact; the truth grid is valid near the minimum (hole ≤ 3 ms;
       38 ms max in the episode);
     - reflex PASS; 0 faults and 0 fallbacks; slack ≤ 3.5e-4.
   - **Limits of what it shows:**
     - no obstacle row ever bound (`n_act = 0`); the only intervention was the 6 rad/s² acceleration
       box;
     - the pentagon commander was not exercised.
   - **Harness verdict:** `ok = False` because of the QP-rate miss (F-8-5).
   - **Cleanup:** only the processes of this run, plus the probe's `ros2` daemon, which I stopped.
   - Git, stashes, install, quarantine and earlier evidence are unchanged; no repository file was
     written.
   - Record: `validation/00_baseline/S6A_GAZEBO_SMOKE.md`; evidence
     `~/franka_baseline_evidence/baseline_f708991/04_gazebo_smoke/` (90 files, write-protected).
2. **Remaining (each needs approval):**
   - F-8-5 handling (rate, build cost, pinning, governor);
   - a static cell where the barrier binds;
   - thresholds (Q-6-3) and seeds;
   - Tier 1 / Tier 2;
   - F-8-1, F-8-6, F-8-7;
   - O-14 and the quarantine.
3. **Files read (ledger status set):** none changed.
4. **Documentation files updated:**
   - this entry;
   - `validation/00_baseline/S6A_GAZEBO_SMOKE.md` (new);
   - PROGRESS §0;
   - PROGRESS §4: F-8-5…F-8-7 added; dated notes on F-6-5 and F-6-11;
   - PROGRESS §5 Q-1-1 (runtime confirmation);
   - ch. 16 B.10: rows F-8-5…F-8-7, total 129 → 132.
5. **Findings / uncertainties:**
   - **F-8-5** the QP rate is missed in `full` (73.6 vs 100 Hz; compute-bound, Derived; pinning
     effect untested);
   - **F-8-6** unclean teardown (`gz_server` SIGABRT; Python SIGINT errors);
   - **F-8-7** perception runs at 30.7 of 90 Hz, distances 112 ms old.

   Inferred:
   - `ROS_LOCALHOST_ONLY` may be ineffective with the container's FastDDS XML profile; isolation rests
     on domain 77.
   - The −13.5 mm perception offset mixes geometric models.
6. **Exact next action:** wait for the user's decision. Run no further simulation, Tier 1, Tier 2 or
   refactor without explicit approval.

## C-059 — 2026-11-12 — Baseline, step S6A.1 (offline performance and timing analysis) — done; stopped

- Baseline / HEAD / check: `ba68077052e8` / `f7089911decf` / check_state run at the end of this step
1. **Done (S6A.1 only, approved by the user on 2026-11-12; no simulation, launch or build):**
   - Inputs: the S6A recording (`04_gazebo_smoke/`, hash-verified; the container copy hash-checked
     equal for the five main files), the code, chapters 07/08/09/12/13, the protocol.
   - **QP rate.**
     - The CBF timer (rclpy `create_timer` with `use_sim_time`), the bag (`--use-sim-time`), the
       episode window and the 100 Hz nominal are all sim time: 73.6 is per sim s, ≈ 46 per wall s.
       The user's 106.7 reading is refuted.
     - 106 of 401 periods missed; worst gap 91 ms (`accel_timeout` 100 ms).
     - Before START the same timer held 99.6 per sim s. In the episode, late ticks follow a fresh
       rebuild 51 % of the time against 2 % otherwise; rebuilds achieved 36.2 of 50 per sim s.
     - Gazebo slowdown is excluded as a direct cause. In-process contention (GIL / executor) is
       the leading hypothesis (Inferred); compute versus OS contention is Unverified.
   - **Perception.**
     - Captures lie on the 90 Hz sim grid; 123 of about 361 frames were processed, the rest
       dropped by design (`Queue(1)`).
     - The node is compute-saturated (57–65 ms wall, `wait` 0) and wall-bound (≈ 19 per wall s
       both before START and in the episode).
     - The capture age (p50 112 / p95 154 ms) exceeds `latency_t_blind` 85 ms; h̄ uses
       capture-time `pr`.
   - **RTF.** Whole run 0.69 (startup included); before START ≈ 0.82; episode 0.62–0.64. The
     contributors were not measured (Inferred list).
   - **S6A correction.** "No obstacle row bound / only the box" is withdrawn:
     - `n_act` = count(h̄ < 0);
     - the slew bound also acted;
     - the gap-dependent link-speed cap was emitted in 7.43–7.70 s;
     - a box + slew residual up to 1.17 rad/s² remains.

     C-058 item 1 "Limits" is superseded on this point (this entry; C-058 itself is unchanged).
   - **Next experiment proposed (not run):** `pentagon_static_baseline_bare / full / s0 /
     perception true`, resolved offline. The nominal gap is 5.0 cm against `d_safe` 10 cm (Derived;
     the lead from `2d87ab6` / `minimal` measured 5.00 cm). The acceptance criteria V/B/C/S need
     user approval.
   - Evidence `~/franka_baseline_evidence/baseline_f708991/05_offline_timing/` (12 files, SHA256SUMS
     hash `39821592…0127`, write-protected). Container leftovers kept:
     `/home/user/s6a1_20261112_analysis/`, `/home/user/s6a1_*.py`.
2. **Remaining (each needs approval):**
   - the proposed cell and its criteria;
   - the F-8-5 policy;
   - the S6A1 §1.7 measurements;
   - thresholds (Q-6-3) and seeds;
   - Tier 1 / Tier 2;
   - F-8-1, F-8-6, F-8-7;
   - O-14 and the quarantine.
3. **Files read (ledger status set):** none changed (all files consulted are already `documented`).
4. **Documentation files updated:**
   - this entry;
   - `validation/00_baseline/S6A1_PERFORMANCE_ANALYSIS.md` (new);
   - `validation/00_baseline/S6A_GAZEBO_SMOKE.md` (four dated correction notes, original text kept);
   - PROGRESS §0;
   - PROGRESS §4: F-8-8…F-8-11 added; dated notes on F-8-5, F-8-7 and F-1-16; the IDs note;
   - ch. 16: F-8-9 (B.5), F-8-8 and F-8-10 (B.7), F-8-11 (B.11); the F-8-5 and F-8-7 rows refined;
     total 132 → 136.
5. **Findings / uncertainties:**
   - **F-8-8** tick-gap warning mixes clocks;
   - **F-8-9** capture age > `latency_t_blind`, and capture-time robot geometry in h̄;
   - **F-8-10** timing metrics depend on RTF and host;
   - **F-8-11** S6A documentation error.

   Unverified:
   - the camera publication rate;
   - whether rendering stalls physics;
   - the compute versus contention split;
   - which constraint shaped the command after 7.70 s.

   Observation: the per-node `ros_log` file of `real_time_distance` lost 2 lines at teardown;
   `launch.log` is complete.
6. **Exact next action:** wait for the user's decision. Run no simulation, Tier 1, Tier 2 or
   refactoring, and in particular not the proposed cell, without explicit approval.

## C-060 — 2026-11-12 — Baseline, step S6B (one static-obstacle experiment) — done; stopped

- Baseline / HEAD / check: `ba68077052e8` / `f7089911decf` / check_state and check_docs run at the end of this step
1. **Done (S6B only, approved by the user on 2026-11-12; ONE run):**
   - Cell: `pentagon_static_baseline_bare / full / seed 0 / perception true`, unpinned, run exactly once.
     Runner: `ok=False min_h=+0.023 rtf=0.65 qp=88Hz!=100 RATE_FAIL wall=74s`, exit 0. `ok=False`
     comes only from the QP-rate gate.
   - Preflight: install == source (1158 files); working-tree patch saved; git status, stash and HEAD
     identical after; 0 repository files newer than the launch marker; docker-diff delta 97 entries,
     all run scratch, launch temp files and logs; no processes left.
   - Side monitors (no production change): a host `/proc` sampler (4 Hz, ≈ 6 % of one core) and a
     second, wall-clock bag of `/NS_1/cbf_status` and `/cbf/per_link_distances`. The sampler missed
     the wall recorder's own pid (README).
   - **Results:**
     - pentagon 4.00 laps, final error 3.8 mm;
     - true min gap **12.27 cm** (`fr3_link8#2`); 0 s below d_safe on the samples;
     - pass 3 minimum inside a 395 ms truth hole (Unverified);
     - obstacle slack on 1214 / 2654 ticks; obstacle rows with h_qp < 0 on 41 CBFDIAG lines, each
       with `cart_rad` > 0;
     - `dnorm` p50 3.95 near vs p95 0 far; EE −x deviation median 5.2 cm near vs +0.2 cm far;
     - link-speed cap emitted but not at its bound; qlim, sc and sing not binding;
     - pre-QP shaping (tangential bias, zone / state fade) and the commander governor (σ p50 0.71
       near) also acted.
   - **Performance:**
     - QP 88.4 per sim s, 54.7 per wall s, RTF 0.618; max sim gap 64 ms;
     - late ticks after a rebuild 33.4 % vs 0.68 %;
     - filter process 106 % of one core over 4 threads (GIL Inferred);
     - perception 36.5 per sim s, capture age at the filter p50 108 / p95 132 ms;
     - perceived − true gap median −2.26 cm, max +0.78 cm.
   - Fallbacks, faults, trips: none; 82 torque-rate clips.
   - Evidence `~/franka_baseline_evidence/baseline_f708991/06_static_obstacle/` (120 files, 95 MB,
     SHA256SUMS hash `28bbc883…c053`, write-protected). `04_gazebo_smoke` and `05_offline_timing`
     re-verified OK. Container scratch kept: `/home/user/s6b_20261112/`,
     `/home/user/s6b_20261112_analysis/`, `/home/user/s6b_analyze.py`, `/tmp/s6b_marker`,
     `/tmp/launch_params_*`.
2. **Remaining (each needs approval):**
   - accept or reject S6B;
   - the S6A1 §6.4 thresholds (Q-6-3);
   - the `pentagon_clear` reference and more seeds;
   - the S6B §10 items;
   - the F-8-5 policy;
   - Tier 1 / Tier 2;
   - F-8-1, F-8-6, F-8-7;
   - O-14 and the quarantine.
3. **Files read (ledger status set):** none changed (all files consulted are already `documented`).
4. **Documentation files updated:**
   - this entry;
   - `validation/00_baseline/S6B_STATIC_OBSTACLE.md` (new);
   - PROGRESS §0;
   - PROGRESS §4: F-8-12 added; dated notes on F-4-1, F-6-5, F-8-5, F-8-9 and F-8-11; the IDs note;
   - ch. 16: the F-8-12 row (B.7); the F-4-1, F-6-5 and F-8-5 rows refined; total 136 → 137.
5. **Findings / uncertainties:**
   - **F-8-12**: the bag's q̈_safe − q̈_nom is not evidence of QP intervention (the shaped nominal is
     unpublished, there is no per-tick active set).

   Unverified:
   - the pass-3 hole window;
   - mesh-level contact;
   - the per-centimetre split between the barrier, the shaping and the governor;
   - whether the box or slew bound the QP solution per tick;
   - the GIL mechanism;
   - the effect of perception latency on the path.
6. **Exact next action:** wait for the user's decision. No second seed, no reference run, no other
   scenario, no Tier 1 / Tier 2 or refactoring without explicit approval.

## C-061 — 2026-11-12 — Baseline, step S6B.1 (offline clearance reconstruction) — done; stopped

- Baseline / HEAD / check: `ba68077052e8` / `f7089911decf` / check_state and check_docs run at the end of this step
1. **Done (S6B.1 only, approved by the user on 2026-11-12; no simulation, launch or build):**
   - Inputs: the S6B cell (`06_static_obstacle/`, SHA256SUMS OK before and after; the container
     copy checked against the same hashes). The installed geometry code and configuration
     (`truth_geometry.py`, `distance_utils.py`, `fr3_complete.yaml`) have sha256 equal to the source.
   - **Gaps:** 7 truth holes > 2 ms in the episode (91, 174, 336, **395**, 484, 3 and 562 ms, at 15,
     20, 25, **30**, 35 and 40 s), plus isolated single-sample drops after them. 2047 samples are
     missing from the truth. Before the episode: a 172 ms hole, an 18 ms hole and 3 ms holes, with
     the obstacle parked.
   - **Measured joints:** `/NS_1/franka/joint_states` (the plant's `joint_state_broadcaster`, the
     truth node's own input). 29 996 samples in the episode, max spacing 2 ms (15 intervals), 1 ms
     inside every hole. Name order `j1, j3, j2, j4…j7`, mapped by name.
   - **Obstacle:** `/sim/truth/obstacle_poses` at 1 kHz, constant p0 (0.55, −0.25, 0.449),
     r 0.05 m.
   - **Reconstruction** (FK + `define_control_points` + `surface_gaps`, the truth node's own code):
     - 27 949 / 27 949 truth samples matched by stamp; Δq = 0 and Δgap = 0;
     - one exception at t = 10.550 (the truth used the parked pose);
     - method check (FK of the truth's own q): error 0.
   - **Result** (sphere model):
     - episode minimum 0.12272 m at 36.927 s (`fr3_link8#2`); continuous-time bound ≥ 0.12236 m;
     - per pass 0.12281 / 0.12284 / **0.12313 (pass 3, inside the hole at 30.041 s)** / 0.12272;
     - 0 samples below 0.10 m and below 0; no unverified interval.
   - Not claimed: mesh-level contact (links 1–3 have no CP; the hand extends beyond its spheres;
     the Gazebo obstacle has no collision element), other seeds, moving obstacles.
   - Scripts: `tools/baseline_validation/` (`s6b1_reconstruct_clearance.py`, `s6b1_supplementary.py`,
     README).
   - Evidence: `~/franka_baseline_evidence/baseline_f708991/07_clearance_audit/` (11 files, 11 MB,
     SHA256SUMS hash `102256fc…7b27`, write-protected). `04`, `05` and `06` re-verified OK.
   - Container scratch kept: `/home/user/s6b1_20261112/`, `/home/user/s6b1_reconstruct_clearance.py`,
     `/home/user/s6b1_container_sums.txt`.
2. **Remaining (each needs approval):**
   - accept the S6B clearance result;
   - adopt the bag reconstruction as a clearance check, or fix the truth logger (F-6-5, F-8-13);
   - the `pentagon_clear` reference and more seeds;
   - the S6B §10 items;
   - the F-8-5 policy;
   - Tier 1 / Tier 2;
   - F-8-1, F-8-6, F-8-7;
   - O-14 and the quarantine.
3. **Files read (ledger status set):** none changed. `ground_truth_node.py` and `truth_geometry.py`
   were consulted; both are already covered by chapter 12.
4. **Documentation files updated:**
   - this entry;
   - `validation/00_baseline/S6B1_CLEARANCE_AUDIT.md` (new);
   - `tools/baseline_validation/` (new: two scripts and a README);
   - `S6B_STATIC_OBSTACLE.md` (two dated notes, original text kept);
   - PROGRESS §0;
   - PROGRESS §4: F-8-13 added; a dated note on F-6-5; the IDs note;
   - ch. 16: the F-8-13 row (B.7); the F-6-5 row refined; total 137 → 138.
5. **Findings / uncertainties:**
   - **F-8-13**: the truth pairs joint samples with the last received pose; 49–50 ms ahead after each
     hole; it matters only for moving obstacles.

   Unverified:
   - mesh-level clearance;
   - the frame offset beyond the perception cross-check;
   - inter-sample speed above the finite-difference maximum.
6. **Exact next action:** wait for the user's decision. No simulation, second seed, reference run,
   Tier 1 / Tier 2 or refactoring without explicit approval.

## C-062 — 2026-11-12 — Baseline, QP-performance root-cause analysis (analysis only) — done; stopped

- Baseline / HEAD / check: `ba68077052e8` / `2636e31` / check_state and check_docs run at the end of this step
1. **Done (analysis only, requested by the user on 2026-11-12; no production change, no Gazebo, no launch file, no build):**
   - Isolated benchmarks in the `franka_ros2` container, DDS domain 231, `ROS_LOCALHOST_ONLY=1`, against
     the installed `franka_experiments` (sha256 equal to the source). The input was the S6B cell copy
     (bag and manifest hashes equal to `06_static_obstacle/SHA256SUMS`; launch param files identical).
   - **Phase 1** (sequential replay, no executor): rebuild CPU p50 2.03 ms, tick 0.72 ms, `_solve`
     0.28 ms, total 0.20 CPU-s per sim s. cProfile: OSQP's solve is about 3.5 % of a tick;
     `build_osqp_A` about 27 %; `tangential_bias` about 21 %; diagnostics about 19 %. The rebuild's
     cost is spread over small NumPy calls.
   - **Phase 2** (real node in `MultiThreadedExecutor(3)`, fed by `ros2 bag play`; 12 runs):
     - late ticks only when a rebuild overlaps (P 7–27 % vs ≤ 0.5 %); with the rebuild compute removed,
       263 → 18;
     - `SingleThreadedExecutor` (harness-only change): 0 / 1 late ticks, process CPU −27–37 %;
     - E-core pinning: 2.2–4.8× the late ticks;
     - switch interval 0.5 ms: inconsistent;
     - the `jslow` variant is invalid (the filter never built or solved);
     - magnitude vs S6B not reproduced (S6B's per-call costs are 1.3–2.9× the replay's).
   - **Phase 3** (GIL probe): OSQP `solve()` releases the GIL; Pinocchio and small NumPy hold it.
   - Report: `validation/00_baseline/QP_PERFORMANCE_ROOT_CAUSE.md`.
   - Evidence: `~/franka_baseline_evidence/baseline_f708991/08_qp_performance/` (49 files, 7.4 MB,
     `SHA256SUMS` hash `cf0738b2…25b2`, write-protected). `06` and `07` re-verified OK.
   - Container scratch kept: `/home/user/qpperf_20261112/` and `/home/user/qpperf_*.py`.
2. **Remaining (each needs approval):**
   - the proposed first modification: an opt-in `executor_mode` in `cbf_safety_filter.main()`
     (report §7), not implemented;
   - E1 (GIL attribution; installing `py-spy` is a container change) and E2 (frequency) offline;
     E3, a Gazebo A/B, after the modification;
   - everything still open from C-061.
3. **Files read (ledger status set):** none changed. `cbf_safety_filter.py` (wiring, `main`,
   `_solve`), `cbf_qp_assembly.py` (`build_osqp_A`) and the rclpy Humble executors and TimeSource
   were consulted; all are already covered (ch. 08, 13).
4. **Documentation files updated:**
   - this entry;
   - `validation/00_baseline/QP_PERFORMANCE_ROOT_CAUSE.md` (new);
   - `tools/baseline_validation/`: four `qpperf_*` scripts and the README;
   - PROGRESS §0; PROGRESS §4: F-8-14…F-8-16, a note on F-8-5, the IDs note;
   - ch. 16: F-8-14 and F-8-15 (B.8), F-8-16 (B.3), the F-8-5 row refined; total 138 → 141.
5. **Findings / uncertainties:**
   - F-8-14: the executor premise does not hold (GIL serialisation; GIL by elimination);
   - F-8-15: executor overhead exceeds the callback bodies;
   - F-8-16: per-tick sparse rebuild.

   Unverified:
   - GIL wait itself (not instrumented);
   - why S6B is 1.3–2.9× costlier (clocks, E-cores, co-location);
   - whether the 1 kHz joint-state stream is a large share of the load;
   - the 67.8 ms one-off solve.
6. **Exact next action:** wait for the user's decision on the proposed first modification (report
   §7) and on E1–E3. No code change, rebuild, test run, Gazebo run or refactoring without explicit
   approval.

## C-063 — 2026-11-12 — Refactoring step R1 (configurable CBF executor) — implemented and tested; stopped

- Baseline / HEAD / branch: `ba68077052e8` (unchanged) / `625c179` / `refactor/cbf-executor-scheduling`
  (created at `humble-mattia` = `origin/humble-mattia`; `humble-mattia` not touched). R1 is uncommitted.
1. **Done (approved by the user on 2026-11-12, R1 only):**
   - Preconditions all OK: branch = `humble-mattia` = origin; clean tree; source unchanged since
     `ba68077`; 3 stashes untouched (before = after); evidence 00–08 SHA OK; `check_state` consistent.
   - **Production change** (3 files, +73 / −4):
     - `cbf_safety_filter.py`: `make_executor`, `EXECUTOR_MODES`, `MULTI_EXECUTOR_THREADS`; `main()`
       uses them;
     - `config.py`: `CBF_PARAM_SPEC['executor_mode']`, choices `multi`/`single`;
     - `fr3_control.yaml`: `executor_mode: multi`.
     - The default is unchanged. `single` + `qp_thread_fifo_prio > 0` is refused.
   - **New test:** `test/test_cbf_executor_mode.py`, 22/22 passed.
   - **Build:** clean-workspace procedure (quarantine `/ros2_ws/quarantine_r1_20261112/`), rc 0;
     install == source for 101/102 files (`watchman_profile.md` never installed, as at baseline).
   - **Suites against S5:**
     - suite 1: 35 failed / 9 skipped / 1405 passed; the same failed and skipped sets, all 65 `E `
       lines byte-identical, the 22 new passes all R1;
     - suite 2: 121/121; suite 3: 39/39;
     - smoke construct fails as in S5 (F-8-3); smoke safety filter 5/5.
   - **Real entry point:** default and `multi` → MT3; `single` → `SingleThreadedExecutor`; `fast` and
     `single` + FIFO → refused, exit 1.
   - **Equation identity:** the deterministic replay through the baseline install (twice) and the R1
     install (multi, single) is bit-identical: 4068 pub, solve and tick rows. The parameter
     namespace has 264 → 265 keys, 0 changed.
   - **Replay A/B:** S6B bag, 5 runs per mode × 2 conditions (`s6b` RTF 0.62 unpinned; `ecore` RTF 1.0
     on E-cores), alternating order.
     - `single`: 0 / 4 late ticks vs 140 / 635; 0 / 0.6 missed slots vs 19 / 558; max gap 13 / 17 ms
       vs 23 / 64 ms; CPU 44 / 87 % vs 67 / 104 %.
     - Joint state used 0.6–2.0 ms older at p50 (timers before subscriptions in rclpy); constraint
       snapshot p50 0.17 vs 8.7 ms; command latency p95 lower.
     - Output vs the schedule-ideal reference p95 0.055 vs 0.414 rad/s²; cross-mode 0.42 against
       noise floors of 0.005–0.014. Attributed to snapshot ordering (F-8-17).
   - **Record:** `refactoring/R1_EXECUTOR_CONFIGURATION.md`.
   - **Evidence:** `~/franka_baseline_evidence/refactor_r1_executor/` (01_build, 02_tests, 03_replay,
     04_scripts; `SHA256SUMS`, write-protected).
   - **Container scratch kept:** `/home/user/r1_20261112/`, `/home/user/r1_*.py`.
2. **Remaining (each needs approval):**
   - committing R1;
   - the Gazebo A/B E3 (it needs a `conditions.yaml` entry or a manual override);
   - E1, E2;
   - R2 and later steps;
   - F-8-17 and F-8-18;
   - everything still open from C-062.
3. **Files read (ledger status set):** none changed. The changed source files remain `partial` or
   `documented` as before; the baseline was not moved (R1 uncommitted, §8 step 4 deferred to the
   merge).
4. **Documentation files updated:**
   - this entry;
   - `refactoring/R1_EXECUTOR_CONFIGURATION.md` (new);
   - PROGRESS §0 and §4 (F-8-17, F-8-18, a note on F-8-14, the IDs note);
   - ch. 02 (§2 note, §9 bullet), ch. 03 (§3.3 note, §5.2), ch. 16 (F-8-14 direction, F-8-17,
     F-8-18; total 141 → 143);
   - `tools/baseline_validation/` (`r1_*.py` and the README);
   - `CLAUDE.md` (the refactoring-step exception).
5. **Findings / uncertainties:**
   - F-8-17: under MT3, about 50 % of ticks use the previous constraint snapshot;
   - F-8-18: temporary URDFs are never deleted.

   Unverified:
   - closed-loop and hardware effect;
   - whether 1–2 ms of joint-state age matters for the margins;
   - behaviour under S6B's co-located load.

   No end-to-end improvement is claimed.
6. **Exact next action:** wait for the user's decision on R1 (review or commit) and on E3. No Gazebo,
   no R2, no commit without explicit approval.

## C-064 — 2026-11-12 — Shutdown after R1 (commit and push requested by the user) — stopped

- Branch: `refactor/cbf-executor-scheduling`, parent `625c179`. `humble-mattia` = `origin/humble-mattia`
  = `625c179`, untouched. Stashes: 3, untouched. The baseline is still `ba68077` (R1 not merged).
1. **Done:**
   - Running jobs checked on the host and in the container: no Gazebo, ros2, replay, colcon or
     pytest process. The R1 batch had finished (C-063). Nothing was stopped, because nothing was
     running.
   - The R1 implementation, its test, its documentation and the `r1_*` tools were committed, in one
     commit on `refactor/cbf-executor-scheduling` with the user's authorship only, and pushed to
     `origin` at the user's request.
   - `RESUME_PROMPT.md` gained a "Refactoring phase" prompt; PROGRESS §0 gives the resume point.
2. **Preserved outside Git:**
   - R1 evidence: `~/franka_baseline_evidence/refactor_r1_executor/` (119 files, 50 MB;
     `SHA256SUMS` hash `4fc85164…aec9`; write-protected). It includes the run and batch shell
     scripts, which lived in the session scratchpad that the shutdown erases.
   - Container: the R1 scratch `/home/user/r1_20261112/`, `/home/user/r1_*.py`, and the quarantine
     `/ros2_ws/quarantine_r1_20261112/`. All of it lives in the container's writable layer: it
     survives a stop or reboot, not a `docker rm`.
3. **Unfinished tasks (none in progress), each needing approval:** E3 (the Gazebo A/B of R1), E1,
   E2, F-8-17, F-8-18, R2, merging R1.
4. **Exact next action:** start a new session at the repository root and paste the "Refactoring
   phase" prompt of `RESUME_PROMPT.md`; then wait for the user's decision.

## C-065 — 2026-11-18 — Recovery after a host restart; E3 pilot and H2 recorded (documentation only) — stopped for review

- Baseline / HEAD / branch: `ba68077052e8` (unchanged) / `73ed807` / `refactor/cbf-executor-scheduling`
  (1 commit ahead of `origin`). `humble-mattia` = `origin/humble-mattia` = `625c179`, untouched.
  Stashes: 3, untouched. **Gap closed by this entry:** the work of 2026-11-16 (the E3 pilot and H2)
  was never checkpointed in the repository; it existed only in the evidence folder and in
  account memory. Every claim below was re-checked against the evidence on 2026-11-18.
1. **Recovery (approved by the user on 2026-11-18, read-only):**
   - The host shut down at 2026-11-17 18:42 (`last -x`); the container `franka_ros2` exited with
     137 at the same instant (`docker inspect` `FinishedAt` 17:42:46Z), restart policy `no`. No run,
     build or test was in progress: the last write in `refactor_r1_e3/` and in the H2 files is
     2026-11-16 13:02. Nothing was interrupted (Derived).
   - Container stopped, not removed: its writable layer (install, quarantines, `/home/user/` scratch)
     is preserved. `docker diff` shows no `phase_start` under `/ros2_ws/install`: H2 is **not built**.
   - The previous session's scratchpad (E3-04 diagnosis scripts) was erased by the restart.
2. **R1 commit history (Verified, `git log`):**
   - `9bb2531` feat(cbf): configurable CBF filter executor (R1), default unchanged (C-063, C-064;
     pushed).
   - `73ed807` test: enable executor selection in Gazebo experiment harness (2026-11-16 10:39;
     `conditions.yaml` +1 line; **not pushed**).
   - H1 build (2026-11-16 10:28, evidence `refactor_r1_e3/00_h1_build/`): built from `9bb2531` plus
     the `conditions.yaml` change that became `73ed807`; installed == source (39 compared,
     0 differing); suite 2 121/121 with the same IDs as S5 and R1.
   - `git diff 9bb2531 -- franka_experiments franka_rt_controllers franka_simulation franka_msgs`
     is empty: the production code is exactly R1.
3. **E3 pilot, seed 0, cell `pentagon_static_baseline_bare / full / gz / s0`** (evidence
   `~/franka_baseline_evidence/refactor_r1_e3/runs/`, write-protected; harness `scripts/`):

   | Run | Arm | Outcome (Runtime, recorded: `RUN_STATUS`, `analysis/gate.txt`) |
   |---|---|---|
   | E3-01 `01_s0_multi` | multi | **ABORTED** at postflight. A false copy mismatch: two listings sorted under different locales (F-8-19). Content 56/56 SHA-identical. Not part of the pilot. |
   | E3-02 | — | No run directory exists. |
   | E3-03 `03_s0_multi` | multi | GATE CONTINUE. QP 86.90 ticks/sim s (`RATE_FAIL`, recorded), 393 missed 10 ms slots, tick gap p95 29 / max 64 ms, 12 gaps ≥ 50 ms. Rebuild wall p50 16.9 ms, solve p50 3.04 ms, filter CPU 106.6 % of one core. RTF 0.647. Min clearance 0.1217 m (R14 pass). Birth gap 0.303 m. |
   | E3-04 `04_s0_single` | single | **GATE STOP at R14:** min clearance 0.03957 m (`fr3_link8#1`) at t = 14.72 s against d_safe 0.10 m. QP 99.93 ticks/sim s, 2 missed slots, gap p95 12 / max 19 ms, 0 gaps ≥ 50 ms. Rebuild wall p50 8.80 ms, solve p50 1.07 ms. RTF 0.661. R01–R13 and R15–R18 pass (no contact, no fault, no fallback, reflex PASS). |

   - **QP timing (Runtime, recorded; n = 1 pair):** single vs multi = 99.93 vs 86.90 ticks/sim s.
     This is consistent with F-8-14 and R1's replay A/B. It is one seed on an unpinned
     `powersave` host. A matched-window comparison (same phase window, rows and RTF) was made on
     2026-11-16; its output was not preserved: **Unverified** until it is recomputed.
   - **E3-04 clearance violation (Derived from `s6b1_reconstruction.npz`):** the ball appeared
     (t0 = 14.43 s) **0.0589 m** from the arm, already inside d_safe. The minimum 0.0396 m came
     0.29 s later. E3-03's ball appeared 0.303 m away. The violation is therefore a start-condition
     confound (F-8-20, F-8-21), not evidence about the executor. The pair is **not comparable** for
     clearance.
   - **Startup race (F-8-20), Verified from E3-04's `launch.log`:** `controller_manager` failed to
     send a `list_controllers` response (L252); `spawner_rt_torque_controller` retried after 10 s
     (L292) and activated the controller only then (L298). Meanwhile the commander, started on its
     own timer, ran its path and logged four HARD resets (EE error 0.082–0.260 m, L285–L304). The
     birth phase therefore depends on startup timing and is not seeded (Derived).
   - **Self-mask blind zone (F-8-21):** the gate `depth_gate_bias_m + depth_gate_tol_m` = 0.16 m is
     Verified (`fr3_complete.yaml` L255–L262, L430). Its effect in E3-04 (all ball pixels deleted
     from about t0 + 0.05 to t0 + 0.65 s; first visible frame t0 + 0.751 s observed, t0 + 0.70–0.75 s
     in a `MaskBuilder` replay) is Runtime, recorded in `scripts_h2/PREREGISTRATION.md` §2 (V5
     limitations). The replay itself was lost with the scratchpad, so this part is not
     reproducible from preserved evidence until it is re-run (Unverified as a reproduction).
   - The "pentagon" commander runs a **circle** (F-8-22).
4. **H2 (phase-aligned obstacle birth, harness only): implemented, NOT validated.**
   - Uncommitted. `episode_supervisor.py` (+250/−6: opt-in `start_mode:=phase`, default `legacy`);
     `gz_cbf_stack.launch.py` (+21: `episode_start`, `start_phase`, `start_timeout_s`; phase needs
     `motion:=pentagon`); `run_gz_scenarios.py` (+15); `simexp/batch.py` (+7). Untracked:
     `simexp/phase_start.py` (311 lines: `PhaseEstimator`, `StartQualifier`, `StartConfig`) and
     `test/test_phase_start.py` (37 cases).
   - Not built. No unit-test pass on record: no log, and no compiled test file. Never run in Gazebo:
     no run directory uses `episode_start`.
   - Evidence-side harness copy `refactor_r1_e3/scripts_h2/`: `e3_run.sh` (refuses to start without
     `E3_EXPECT_HEAD` = the H2 commit), `e3_analyze.sh`, `e3_h2_metrics.py` (V1–V7, R20),
     `e3_h2_bag.py`, `e3_h2_compare.py`. `scripts/` stays as the record of E3-01…04.
   - `PREREGISTRATION.md`: written 2026-11-16 13:02:05 (mtime), before any H2 run. Its constants
     match `StartConfig` and `e3_h2_metrics.PREREG` (Verified). **SHA-256 recorded now:**
     `523a00d3d32ef9640fcd2f516772b223be2b0d66db8da322d2c7457278a17290`. No earlier hash exists, so
     "unchanged since it was written" can be checked from this entry on.
5. **CPU governor (Verified, `preflight/host_resources.txt`):** E3-01, E3-03 and E3-04 all recorded
   `powersave` on 28 of 28 CPUs; their EPP was not recorded. S6B recorded `powersave` with EPP
   `performance`. The host now has `powersave` × 28 and EPP `performance`: the same state. The
   recovery report's remark that earlier runs used `performance` came from account memory about
   pre-study campaigns, not from study evidence. It is **withdrawn**.
6. **Remaining (each needs approval):** the H2 review and unit tests (approved 2026-11-18, next);
   then committing H2, the targeted rebuild, `e3_run.sh --preflight-only`, E3-05 (multi) and E3-06
   (single); re-running the matched-window and self-mask replays; F-8-20 and F-8-21 as production
   questions (R-steps); pushing `73ed807`.
7. **Files read:** the H2 files and `episode_supervisor.py` in full; `pentagon_qddot_commander.py`
   (path build, `_publish_ee_trace`, parameters); `gz_cbf_stack.launch.py`;
   `scenario_obstacles_system.cpp` (start handling). Ledger unchanged: the two new files are not in
   the ledger, and the baseline is not moved.
8. **Documentation files updated:** this entry; PROGRESS §0 and §4 (F-8-19…F-8-22, the F-8-14 note,
   the IDs note). Chapter 16 not yet updated.
9. **Exact next action:** the H2 code review and the focused unit tests in the container (approved
   2026-11-18), recorded as C-066.

## C-066 — 2026-11-18 — H2 code review and focused unit tests — done; stopped for review

- Baseline / HEAD / branch: `ba68077052e8` / `73ed807` / `refactor/cbf-executor-scheduling`. Stashes:
  3, untouched. H2 is still uncommitted; no H2 file was modified in this session.
1. **Done (approved by the user on 2026-11-18):**
   - **Review of the complete H2 diff.** The four modified files and the two new ones were read in
     full, together with the commander's path build and `_publish_ee_trace`, the `CompositePath`
     phase mapping and the obstacle plugin's start handling. Results for the nine requested points:
     1. Opt-in; legacy unchanged: **Verified**. Legacy keeps the same `_ready`/`_poll_controller`
        path and the same t_start formula, and exits with 0. The new parameters, launch arguments,
        batch extras, CLI options and manifest key appear only in phase mode. Legacy-visible
        additions: the declared parameter `start_mode` and three declared launch arguments with
        defaults.
     2. Controller active before the birth: **Verified**, with the polling caveats F-8-23 and
        F-8-25. The legacy readiness still applies, and the qualifier restarts its window on an
        inactive controller.
     3. Sim time only: **Verified**. Header stamps and the node clock; the launch sets
        `use_sim_time` globally; `phase_start.py` never reads the wall clock.
     4. Real trajectory identified: **Verified** for E3's circle. The curve is rebuilt from the live
        commander's own parameters (GetParameters), with the commander's classes and branch order.
        `CompositePath` evaluates the cycle at s − S_a. Lead-in samples are rejected by the 1 mm
        on-curve tolerance. The limitations for other curves are in F-8-27.
     5. Clean tracking for one full cycle before the announcement: **Verified** (window ≥ 1.0 cycle;
        |e| ≤ 0.02 m; gaps ≤ 0.1 s; no backward step; least-squares rate ±2 %).
     6. Spawner delays cannot shift the birth phase: **Verified** by design (geometric phase, and a
        clean cycle after activation) and by tests (delays 0–17.3 s, a controller never activated,
        a mid-window drop-out, HARD resets).
     7. Missing data, tracking failures and timeouts handled safely: **Verified**. A failed start
        sets status `start_failed`, exits with code 3 and never publishes `/sim/episode_start`, so
        the plugin keeps the ball parked; the launch shuts down on the supervisor's exit. Caveats
        F-8-23 and F-8-24. *Unverified:* whether exit code 3 reaches the batch runner through
        `ros2 launch`. The manifest status (V1) is the dependable signal.
     8. No production CBF, QP, commander or perception code modified: **Verified**
        (`git diff 9bb2531` and `git status` limited to the harness).
     9. Pre-registration: **Verified** that it was written before any H2 run (no run uses
        `episode_start`). Its constants match the code. "Unchanged" can be shown only by its mtime
        (2026-11-16 13:02:05) and, from now on, by the SHA-256 recorded in C-065.
   - Concurrency: the supervisor runs under `rclpy.spin`, a single-threaded executor, so its
     callbacks and timer are serialised and do not race (Verified). Pairing by exact stamp is sound,
     because the commander stamps both messages from one clock read (Verified).
   - **Tests** (evidence `~/franka_baseline_evidence/refactor_r1_e3/05_h2_unit_tests/`, sealed):
     - `docker start franka_ros2`; the entrypoint's `vcs import` ran (F-8-29).
     - Then, in `/ros2_ws/src/franka_simulation_experiments`, with the install sourced:
       `PYTHONDONTWRITEBYTECODE=1 python3 -m pytest -v -rfEsxX --tb=long --durations=30
       --junitxml=…`. Python 3.10.12, pytest 6.2.5.
     - **rc 0: 158 passed, 22 deselected (slow), 0 failed, 0 skipped**, 1 pre-existing warning.
     - Against H1's suite 2, the 121 common IDs are unchanged and the 37 new IDs are all in
       `test_phase_start.py`.
     - The H2 modules were imported from the source tree. `trajectory.py` and `timing_law.py` came
       from the install, SHA-identical to the source. The sources' SHA-256 are in
       `h2_sources_sha256.txt`; untracked files are not in `working_tree.patch`.
     - No file was written into the repository by the tests.
   - **Not covered by the tests:** the real ROS service round trips (stubbed), message loss, a run
     in Gazebo, and curves other than the circle.
2. **Remaining (each needs approval):**
   - decide F-8-23 (fix before the commit, or accept) and F-8-24 (code or wording; a new
     pre-registration file if the constants or the protocol change);
   - commit H2;
   - the targeted rebuild of `franka_simulation_experiments`;
   - `E3_EXPECT_HEAD=<sha> e3_run.sh --preflight-only`;
   - E3-05 and E3-06;
   - the items of C-065 §6.
3. **Files read:** see 1. Ledger unchanged (the new files are not in the ledger).
4. **Documentation files updated:** this entry; PROGRESS §0 and §4 (F-8-23…F-8-29).
5. **Findings:** F-8-23 (medium: controller polling can freeze); F-8-24, F-8-25, F-8-26, F-8-27,
   F-8-28 (low or informational); F-8-29 (environment). No failing test. No bug that would let the
   obstacle be born at an uncontrolled phase was found.
6. **Environment at the end:** container `franka_ros2` **running** (started for the tests; idle,
   only `/bin/bash`); no ROS or Gazebo process; governor not touched; container scratch
   `/home/user/h2_20261118/`.
7. **Exact next action:** the user's decision on F-8-23 and F-8-24, then (if approved) the H2
   commit.

## C-067 — 2026-11-18 — H2 corrections F-8-23 and F-8-24 — implemented and unit-tested; stopped for review

- Baseline / HEAD / branch: `ba68077052e8` / `73ed807` / `refactor/cbf-executor-scheduling`. Stashes:
  3, identical to the 2026-11-16 record (`622b60b`, `68a164b`, `d5f68c1`). H2 remains uncommitted
  and unbuilt; no Gazebo run.
1. **Done (approved by the user on 2026-11-18: F-8-23 and F-8-24 only):**
   - **Mechanism checked first in the Humble rclpy source** (container `/opt/ros/humble`):
     - `Client.call_async` registers a done-callback `remove_pending_request`, and
       `Future.cancel()` runs it synchronously when no executor is attached.
     - `Executor._execute_client` drops a response whose sequence number is no longer pending
       (`KeyError`, "The request was cancelled").
     - `Node.create_timer` accepts `clock=`, and `Timer.clock` exposes it.

     So no blocking call and no architectural change was needed.
   - **F-8-23**, in `episode_supervisor.py`, phase mode only:
     - `_init_phase_start`: new parameters `start_ctrl_poll_s` 0.2, `start_ctrl_timeout_s` 1.0,
       `start_ctrl_max_age_s` 0.5 (sim s) and `start_clock_stall_wall_s` 60 (monotonic wall s).
       Poll state, `ctrl_stats`, and a STEADY-clock timer `_clock_watchdog`. The unused
       `_ctrl_poll_t` was removed.
     - `_poll_controller_continuous` rewritten:
       - one request in flight at a time;
       - an unanswered request is cancelled after the timeout, then re-sent;
       - answers are aged from their request's **send** time;
       - `controller_active` = fresh **and** active, recomputed on every tick, and the history
         records why;
       - `controller_name` empty keeps its legacy meaning (no gating).
     - New `_clock_watchdog`: while WAITING only, if sim time has not advanced for the stall
       limit, it sets status `start_failed` ("sim clock stalled"), exits with 3 and never
       publishes `/sim/episode_start`. Wall time is used for this liveness check only.
     - `finalise` adds `first_sim_tick`, `deadline_s`, `controller_status` and
       `clock_stall_wall_s` under `episode.start`.
     - Module docstring updated.
   - **F-8-24:**
     - `_poll_commander_params` sets `qual.t_first_poll = t_first_tick`;
     - `_phase_tick` appends the deadline origin and the controller status to the failure reason;
     - `phase_start.py` changes the `StartConfig.timeout_s` comment only.

     The pre-registration's event is "the supervisor's first tick" (§1); the default stays 90 s.
     **`PREREGISTRATION.md` is unchanged** (SHA-256 `523a00d3…7290`, as recorded in C-065).
   - **Revision during the session:** the first version aged answers from their receipt. A reply
     delayed in transport could then pass as fresh while describing a state up to
     (delay + 0.5 s) old. It was changed to the send time before the final run. That
     intermediate revision's suite run (178/178) is superseded and was not kept.
   - **Tests:** 21 new in `test_phase_start.py` (57 + 1 = 58 in the module):
     - a normal answer;
     - a request never answered (cancelled and re-sent);
     - a delayed answer at 0.3 s (accepted) and at 0.8 s (answered, but stale on arrival);
     - a late answer after the timeout (ignored);
     - rclpy removing a cancelled request (real client);
     - active → inactive;
     - a stale "active";
     - 60 s of random answers with ≤ 1 request in flight;
     - the deadline from the first tick, with parameters late or never;
     - a controller activated after the deadline (fails, ball parked) and within it (starts a
       full cycle after activation, phase error < 1e-3);
     - status going stale (blocks the start);
     - tracking never established;
     - the sim clock stopped, never started, slow (RTF 0.0076, no trip), or stopped after the
       birth (watchdog inert);
     - a real `spin_once` with `use_sim_time` and no `/clock` → exit 3;
     - legacy: no watchdog, no new parameters, polling unchanged.

     Every no-birth case asserts that `/sim/episode_start` was never published. One test
     threshold of mine was wrong (the "answered > 50" sanity bound in the random-polling test,
     observed 33) and was set to > 10; the test's invariants were not changed.
   - **Suite 2** (evidence `refactor_r1_e3/06_h2_fix_unit_tests/`, sealed): same command as C-066.
     rc 0, **179 passed**, 22 deselected, 0 failed, 0 skipped, 1 pre-existing warning. Against
     C-066 (158): no ID lost, no outcome change, 21 new IDs, all in `test_phase_start.py`. All 121
     H1 IDs pass.
   - **Scope (Verified):**
     - `git diff 9bb2531` on `franka_experiments`, `franka_rt_controllers`, `franka_simulation`
       and `franka_msgs` is empty: R1, the CBF/QP equations, the commander and perception are
       unchanged.
     - The changed paths are the H2 harness files and the docs only.
     - Every `SHA256SUMS` under `~/franka_baseline_evidence/` verifies (15 folders).
     - The only other file written is the gitignored host cache
       `scripts/simexp/__pycache__/phase_start.cpython-313.pyc`, regenerated by a `py_compile`
       syntax check. The `episode_supervisor` cache it also created was deleted.
2. **Residual risks (not addressed, recorded):**
   - A controller drop during the 0.25–0.5 s announcement lead is recorded
     (`lead_violations` → V3 INVALID), not blocking: the birth time is already published.
   - Nothing gates the controller status after the birth (unchanged).
   - A single lost or slow (> 0.5 s) reply restarts the qualification window, so frequent losses
     delay the start or fail it explicitly. The loss rate in Gazebo is Unverified.
   - The 60 s wall stall limit is a judgment value: a simulator that takes longer than that to
     publish its first `/clock` after the supervisor starts gives an explicit failure. Not
     measured.
   - Whether exit code 3 propagates through `ros2 launch` remains Unverified; the manifest
     status is the signal.
   - F-8-25…F-8-28 are unchanged.
3. **Files read:** the rclpy Humble `client.py`, `executors.py`, `task.py`, `timer.py` and
   `node.py` (relevant functions). Ledger unchanged.
4. **Documentation files updated:** this entry; PROGRESS §0 and §4 (dated notes on F-8-23 and
   F-8-24).
5. **Checks:** `check_state.py` consistent, REVIEW on the R1/H2 paths (expected).
   `check_docs.py` 12/14; its two failures (FACT 1b and 1c) are the known C-066 ones: F-8-19…F-8-29
   are not yet in chapter 16 Part B.
6. **Exact next action:** the user's review of the two corrections. Then, each with its own
   approval: commit H2; targeted rebuild of `franka_simulation_experiments`;
   `E3_EXPECT_HEAD=<sha> e3_run.sh --preflight-only`; E3-05 and E3-06.

## C-068 — 2026-11-18 — H2 committed, targeted build, E3-05/E3-06 preflight — done; stopped before any Gazebo run

- Baseline / branch: `ba68077052e8` / `refactor/cbf-executor-scheduling`. Commits (local, not pushed):
  `186b823` feat(sim): H2 (6 harness/test files); `9e0235d` docs: C-065…C-067; this entry is a
  third, docs-only commit. Stashes: 3, unchanged (`622b60b`, `68a164b`, `d5f68c1`).
1. **Done (approved by the user on 2026-11-18: verification, commit, build, preflight; no Gazebo):**
   - **Final verification:**
     - `git diff --check` clean;
     - only the six H2 files and the two doc files had changed;
     - the sources were SHA-identical to the 179/179 run;
     - `git diff 9bb2531` empty on `franka_experiments`, `franka_rt_controllers`,
       `franka_simulation` and `franka_msgs`;
     - pre-registration `523a00d3…7290` unchanged;
     - 16/16 evidence `SHA256SUMS` verify.
   - **The 22 deselected slow tests** (`test/slow/test_phase1…5_*.py`, marker `slow`; IDs listed by
     `pytest -m slow --collect-only`, which runs no fixture):
     - phase1: plant and `RtTorqueController`, 4 tests;
     - phase2: closed-loop pentagon chain, 5;
     - phase3: simulated D455 through `real_time_distance`, 3;
     - phase4: `ScenarioObstacles` laws and the supervisor's start time / parked-then-born, 7;
     - phase5: one batch cell with emulated perception, 3.

     Every module starts Gazebo (a plant fixture or `runner.run_cell`), so **none was executed**,
     as the restrictions require. All of them use the legacy start. phase2, phase4 and phase5 touch
     the supervisor's birth path, `batch.py` and the runner, so they are the Gazebo-level regression
     check of "legacy unchanged". They need their own approval.
   - **Build** (evidence `refactor_r1_e3/07_h2_build/`, sealed):
     - only `franka_simulation_experiments` (all its dependencies are `exec_depend`);
     - its previous `build/` and `install/` were moved to `/ros2_ws/quarantine_h2_20261118/`
       (with `COLCON_IGNORE`);
     - environment `/opt/ros/humble` only;
     - `colcon build --base-paths src --packages-select franka_simulation_experiments --cmake-args
       -DCMAKE_BUILD_TYPE=Release --event-handlers console_cohesion+`;
     - **rc 0, 0.97 s**, no warning or error line.
   - **Installed-source verification:**
     - every installed source file of the package matches its committed blob, **40/40** (22
       generated files, as at H1);
     - `check_installed.py` INSTALLED == SOURCE (before the build: 4 H2 files differed, and
       `phase_start.py` was absent);
     - `simexp.phase_start` and `batch` import from the install, and the installed supervisor has
       `_clock_watchdog`;
     - `ListControllers`, `ControllerState`, `GetParameters`, `Log`, `MultiLinkDistance`,
       `PointStamped`, `JointState` and `ClockType.STEADY_TIME` import;
     - `run_gz_scenarios --help` lists `--episode-start`, `--start-phase` and `--start-timeout-s`;
     - no `ros2` daemon; the container layer gained only the package and its quarantine.
   - **Preflight** (`E3_EXPECT_HEAD=9e0235d… e3_run.sh --preflight-only 0 multi|single`; evidence
     `refactor_r1_e3/08_h2_preflight/`): **both OK**.
     - HEAD and branch correct, tree clean, 3 stashes, no orphan processes on the host or in the
       container;
     - 18/18 committed == installed pairs (H2 files, commander, path and timing laws, perception,
       filter, configuration); INSTALLED == SOURCE;
     - the two arms' resolved configurations differ only in `executor_mode` (and the cell name),
       out of 69 keys;
     - `scripts_sha256.txt` identical in both, `PREREGISTRATION.md` `523a00d3…`;
     - governor `powersave` × 28 recorded by the script.

     The script does not record EPP, so `host_cpu_env.txt` records it separately: EPP
     `performance` × 28, intel_pstate active, turbo on, power profile `performance`.
   - **Not covered by the preflight, checked separately:**
     - H2 is enabled by the run command (`START_ARGS` = `--episode-start phase --start-phase 0.0
       --start-timeout-s 90`, e3_run.sh L51, L252); R19 then requires `episode_start.mode == phase`
       in the run's manifest;
     - the run paths `runs/05_*`, `runs/06_*` and the container dirs `05_s0_multi`, `06_s0_single`
       are free;
     - seed 0 is already recorded in both modes (E3-01/03, E3-04), so the real runs need
       **`E3_ALLOW_REPEAT=1`**, the script's deliberate-repeat switch (the preflight does not test
       it).
   - **Compatibility:** `e3_h2_metrics.py` only passes `controller_history` through, so its
     3-tuple entries (C-067) need no analysis change.
2. **Remaining (each needs approval):** E3-05, E3-06 (and their `e3_analyze.sh`); the slow
   Gazebo tests; chapter 16 rows for F-8-19…F-8-29; pushing.
3. **Exact next action:** after this commit, repeat both preflights at the new HEAD (docs-only, so
   the source is unchanged). Then wait for the user's authorisation of E3-05 and E3-06.

## C-069 — 2026-11-18 — E3-05 (seed 0, multi, H2 phase start) run and analysed; stopped before E3-06

- Branch / HEAD: `refactor/cbf-executor-scheduling` / `83fae8d` (clean at run time; stashes 3, unchanged).
  This entry and the F-8-30…F-8-32 rows were committed docs-only, with the user's approval, before E3-06.
  The pair stays comparable: `e3_h2_compare.py` and PREREGISTRATION §5 compare configuration, not HEAD,
  and R05 checks each run against its own HEAD.
1. **Done (approved by the user on 2026-11-18: E3-05 only):**
   - Pre-run: HEAD, clean tree and INSTALLED == SOURCE were verified; the pre-registration was
     unchanged (`523a00d3…`); no ROS/Gazebo process was running; `runs/05_*` was free.
   - The CPU environment was recorded without any change in `refactor_r1_e3/host_env/05_{before,after}.txt`:
     governor powersave × 28, EPP performance × 28.
   - The H2 path was traced: `e3_run.sh` L51/L252 `START_ARGS` → `run_gz_scenarios` L94–100 →
     `batch.py` L174–176 → `gz_cbf_stack` `episode_start:=phase` → the supervisor. The manifest
     records `mode=phase`, `start_phase 0`, `deadline_s 90`.
   - Run: `E3_ALLOW_REPEAT=1 E3_EXPECT_HEAD=83fae8d… e3_run.sh 05 0 multi`, rc 0, runner wall 88 s,
     `RUN_STATUS` COMPLETE_PENDING_ANALYSIS.
   - Analysis: `e3_analyze.sh 05_s0_multi`, 9/9 steps rc 0, **GATE_CONTINUE**; 148 files sealed;
     copy 66/66 equal; no leftover processes.
2. **Results (Runtime (recorded); `runs/05_s0_multi/analysis/{gate.txt,h2_metrics.json}`):**
   - **Start:**
     - first sim tick 0.113 s;
     - controller fresh-active from 4.74 s (the qualifier first saw it at 7.55 s, F-8-30);
     - controller-status polls: 250 sent / 250 answered, 0 timeouts, 0 stale;
     - clean window from 11.72 s (1.845 cycles, max |e| 19.8 mm, F-8-31; rate ×1.0000);
     - announced at 22.800 s for t0 = 23.290 s (lead 0.490 s); 0 HARD resets;
     - phase at birth 0.99983 cyc (error −1.7e-4 cyc ≈ 1 ms); |e| at birth 3.4 mm.
   - **Validity and safety:**
     - V1–V7 all PASS; g0 = 0.4197 m against g_min 0.1875 m;
     - self-mask at birth: 621 px visible, 0 deleted, 0 hidden;
     - first frame +0.020 s (capture), first QP obstacle row +0.163 s;
     - min clearance 0.12168 m (lower bound 0.12132 m) at t = 34.58 s, fr3_link8, so R14 PASS;
     - reflex PASS, 0 trips; 0 faults; 0 fallbacks.
   - **QP:**
     - 67.11 ticks per sim s, RATE_FAIL, recorded under R15 (not a stop); 987 missed slots;
     - gaps p50/p95/p99/max 11/48/66.5/94 ms;
     - rebuilds 34.6 /s, 16.2 ms p50; solve 3.0 ms p50;
     - RTF 0.70; filter 110 % of one core.
   - **Comparison:** E3-03's QP rate was 86.9 Hz (F-8-32; historical, not controlled).
3. **Exact next action:** wait for the user's decision on E3-06 and on committing these docs.

## C-070 — 2026-11-18 — E3-06 (seed 0, single, H2) run and analysed; E3-05/06 pair compared; stopped

- Branch / HEAD: `refactor/cbf-executor-scheduling` / `e9d51c6` (the docs-only C-069 commit, approved by the
  user). The C-070 docs were committed docs-only before seed 1, with the user's approval. Stashes 3,
  unchanged.
1. **Comparability, before the run** (evidence `refactor_r1_e3/host_env/06_comparability/`):
   - E3-05 ran at `83fae8d`, E3-06 at `e9d51c6`; between them only `PROGRESS.md` and `CHECKPOINTS.md`
     changed. The tree outside `docs/framework_study/` hashes identically (`4bac173e…`).
   - The 18 installed hashes are identical to E3-05's preflight, and INSTALLED == SOURCE.
   - `scripts_h2` hashes identical; PREREGISTRATION `523a00d3…`.
   - The resolved configuration differs from E3-05 only in `executor_mode` (69 keys).
   - CPU unchanged (`host_env/06_{before,after}.txt`).
   - `e3_h2_compare.py` and PREREGISTRATION §5 compare configuration, not HEAD, and R05 checks each run
     against its own HEAD, so the docs-only commit does not affect the pair.
2. **Run and analysis:**
   - `E3_ALLOW_REPEAT=1 E3_EXPECT_HEAD=e9d51c6… e3_run.sh 06 0 single`: rc 0, runner wall 84 s.
   - `e3_analyze.sh 06_s0_single`: **GATE_CONTINUE**; 148 files sealed; copy 66/66; no leftovers.
   - Runs 01, 03, 04 and 05 are still intact.
3. **E3-06 results (Runtime (recorded)):**
   - **Start:**
     - lost `list_controllers` call → controller active only at 12.88 s;
     - 5 HARD resets (520 ticks, last at 14.08 s);
     - clean window from 14.39 s (1.343 cycles, max |e| 19.7 mm);
     - polls 247/247 answered, 0 timeouts, 0 stale;
     - announced 22.460 for t0 22.959 (lead 0.499 s);
     - birth phase 0.99967 (−3.3e-4 cyc), so V1–V7 VALID (F-8-33).
   - **Safety:** g0 0.4197 m; min clearance 0.12022 m (bound 0.11970 m) at 34.31 s, so R14 PASS;
     reflex PASS, 0 trips; 0 faults; 0 fallbacks.
   - **Perception:** self-mask 621/0/0 px; frame +0.043 s; QP row +0.142 s.
   - **QP:**
     - 99.00 ticks per sim s (R15 PASS, within ±5 %); 30 missed slots;
     - gaps 10/15/18/27 ms (p50/p95/p99/max);
     - rebuilds 50.0 /s, 9.25 ms p50; solve 1.17 ms p50;
     - filter 97 % CPU, 3 threads; RTF 0.72.
4. **Pair comparison** (`e3_h2_compare.py`, `refactor_r1_e3/compare_05_06/`, sealed): **COMPARABLE**.
   Window t ≥ t0+2 s, multi vs single:

   | Metric | multi | single |
   |---|---:|---:|
   | ticks per sim s | 66.76 | 98.96 |
   | gap p99 / max (ms) | 67 / 94 | 18 / 27 |
   | gaps ≥ 50 ms | 81 | 0 |
   | rows p50 | 25 | 26 |
   | rebuilds per s | 34.5 | 50.0 |
   | build p50 / p95 (ms) | 16.3 / 24.8 | 9.3 / 13.5 |
   | solve p50 / p95 (ms) | 3.0 / 9.3 | 1.2 / 3.2 |
   | snapshot age p50 (ms) | 21 | 0 |
   | filter CPU (% of a core) | 110 | 97 |
   | RTF | 0.697 | 0.716 |
   | min clearance (m) | 0.1217 | 0.1202 |
   | \|e\| p95 (m) | 0.148 | 0.152 |

   One pair, one seed: a description, not an estimate.
5. **E3-03 vs E3-05:** discussed in F-8-34 (supervisor +28 % of a core, RTF 0.62 → 0.70; cause Inferred).
6. **Exact next action:** wait for the user's review. Seeds 1 and 2 are not started.

## C-071 — 2026-11-18 — Seed-1 pair E3-07 (multi) / E3-08 (single), H2; compared with seed 0; stopped before seed 2

- Branch / HEAD: `refactor/cbf-executor-scheduling` / `7202a9c` (docs-only C-070 commit, approved by the user).
  These C-071 docs were committed docs-only before seed 2, with the user's approval. Stashes 3, unchanged.
1. **Protocol.**
   - PREREGISTRATION.md covers every `scripts_h2` run; it names only E3-05 (multi) and E3-06 (single)
     and fixes no order for later seeds.
   - Every recorded pair ran multi first (03→04, 05→06), so the seed-1 pair followed the same order:
     07 multi, then 08 single after the 07 gate had been reviewed.
   - Preflight for seed 1 in both modes: OK. Installed hashes and scripts are identical to E3-05. The code
     tree outside the docs is identical (`4bac173e…`).
   - The resolved configuration differs from seed 0 only in `seed` and `start_offset_s` (not applied
     under H2, so a nominal repeat: F-8-35); multi and single differ only in `executor_mode`.
   - CPU (`host_env/07_*`, `08_*`) identical to E3-05: powersave, EPP performance.
2. **Runs** (`E3_EXPECT_HEAD=7202a9c…`, no repeat flag needed): both runs rc 0 and GATE_CONTINUE; every
   stop rule PASS; V1–V7 VALID; sealed (148 files each); copy 66/66; no leftovers.

   | | E3-07 multi | E3-08 single |
   |---|---|---|
   | QP | 82.93 Hz (RATE_FAIL, recorded) | 99.83 Hz (R15 PASS) |
   | missed slots | 512 | 5 |
   | min clearance / lower bound (m) | 0.11891 / 0.11835 | 0.11945 / 0.11913 |
   | controller active | 6.12 s, 0 HARD | 12.68 s, lost call, 6 HARD resets / 548 ticks |
   | clean window | 1.842 cyc, max \|e\| 19.7 mm | 1.298 cyc, max \|e\| 19.8 mm |
   | t0 | 22.458 | 22.439 |
   | birth phase error (cyc) | −1.7e-4 | −1.4e-4 |
   | perception (frame / QP row, s) | 0.027 / 0.137 | 0.057 / 0.145 |
   | self-mask (visible/deleted/hidden px) | 621/0/0 | 621/0/0 |

3. **Pair comparison** `compare_07_08/` (sealed): **COMPARABLE**. After t0+2 s, multi vs single:

   | Metric | multi | single |
   |---|---:|---:|
   | ticks per sim s | 82.67 | 99.81 |
   | gap p99 / max (ms) | 47.6 / 72 | 15 / 20 |
   | gaps ≥ 50 ms | 20 | 0 |
   | rows p50 | 26 | 26 |
   | rebuilds per s | 41.5 | 50.0 |
   | build p50 / p95 (ms) | 16.4 / 25.2 | 8.7 / 12.2 |
   | solve p50 / p95 (ms) | 2.9 / 8.4 | 1.1 / 2.1 |
   | snapshot age p50 (ms) | 20 | 0 |
   | filter CPU (% of a core) | 107 | 91 |
   | RTF | 0.645 | 0.661 |
   | min clearance (m) | 0.1189 | 0.1195 |
   | \|e\| p95 (m) | 0.125 | 0.130 |

   Phase 4/6 (38–40 rows): multi 72.7, single 99.8.
4. **Across seeds:** F-8-36 (the startup race occurred in every single run) and F-8-37 (multi is bound by
   wall-clock throughput, about 47–54 ticks/s; single stays at its period). F-8-34's hypothesis is
   weakened.
5. **Exact next action:** wait for the user's review. Seed 2 is not started.

## C-072 — 2026-11-18 — Seed-2 pair, order reversed: E3-09 (single, first) / E3-10 (multi, second); three-pair analysis; stopped

- Branch / HEAD: `refactor/cbf-executor-scheduling` / `a7f9a48` (docs-only C-071 commit, approved by the user).
  These C-072 docs were committed docs-only with the user's approval (2026-11-18). Stashes 3, unchanged.
1. **Protocol.**
   - Prospective addendum `refactor_r1_e3/protocol/ADDENDUM_01_seed2_reversed_order.md`, written
     2026-11-18 12:12:39 UTC before either run. It is sealed: sha256 `a56aa664…4086`, read-only.
   - The addendum records: seed 2; single first; the reason (run position confounded with the executor,
     F-8-36); run IDs 09/10; everything else unchanged; a nominal repeat (F-8-35).
   - PREREGISTRATION.md is unchanged (`523a00d3…`) and fixes no order. The runner has no order
     dependency.
   - `check_state.py` exit 2 = the expected REVIEW status. The 11 source paths are exactly R1
     `9bb2531` (4), `73ed807` (1) and H2 `186b823` (6); there is no other drift since `ba68077`.
2. **Setup.**
   - Preflight seed 2 in both modes OK (multi repeated after E3-09).
   - Installed hashes and scripts are identical to E3-05…08; the code tree is identical (`4bac173e…`).
   - The resolved configuration differs from seed 1 only in `seed` and `start_offset_s`; the arms differ
     only in `executor_mode`.
   - CPU unchanged (`host_env/09_*`, `10_*`).
3. **Runs:** both runs rc 0 and GATE_CONTINUE; every stop rule PASS; V1–V7 VALID; sealed (148 files
   each); copy 66/66; no leftovers.

   | | E3-09 single | E3-10 multi |
   |---|---|---|
   | QP | 99.67 Hz (R15 PASS) | 89.37 Hz (RATE_FAIL, recorded) |
   | missed slots | 10 | 319 |
   | min clearance / lower bound (m) | 0.11882 / 0.11804 | 0.11887 / 0.11820 |
   | controller active | 6.28 s | 5.32 s |
   | lost calls / HARD resets | 0 / 0 | 0 / 0 |
   | perception (frame / QP row, s) | 0.049 / 0.137 | 0.054 / 0.157 |

4. **Pair** `compare_09_10/` (sealed): **COMPARABLE**. After t0+2 s, single vs multi:
   - 99.68 vs 89.14 ticks/s; gap p99 15 vs 36 ms; gaps ≥ 50 ms 0 vs 3;
   - build p50 8.6 vs 16.3 ms; solve p50 1.05 vs 3.0 ms; snapshot age 0 vs 20 ms;
   - CPU 91 vs 106 %; RTF 0.654 vs 0.628;
   - min clearance 0.1188 vs 0.1189 m; |e| p95 0.131 vs 0.136 m.
   - Phase 4/6: 100.4 vs 78.0 (rows 38 vs 46).
5. **Three pairs (single − multi, after t0+2 s; mean ± sd [range], n = 3, descriptive only):**
   - ticks/sim s: +20.0 ± 11.1 [10.5, 32.2]; multi 79.5 ± 11.5 [66.8, 89.1]; single 99.5 ± 0.5;
   - gap p99: −34.2 ± 14.0 ms; missed slots per episode: multi 606 ± 344, single 15 ± 13;
   - build p50: −7.4 ± 0.4 ms; solve p50: −1.89 ± 0.06 ms; snapshot age: −20.3 ± 0.6 ms;
   - filter CPU: −14.5 ± 1.3 %; RTF: +0.020 ± 0.005;
   - min clearance: −0.3 ± 1.0 mm; |e| p95: +1.2 ± 5.2 mm.

   F-8-38: race inconclusive. F-8-39: multi rose 66.8 → 82.7 → 89.1 over the session.
6. **Exact next action:** wait for the user's review. No further experiment approved.

## C-073 — 2026-11-18 — R1 mechanism analysis (existing evidence only) and validation-campaign proposal; stopped

- Branch / HEAD: `refactor/cbf-executor-scheduling` / `5ce64f2` before this entry. Commits this
  session, docs only, no trailer: `dc681a9` (C-072 docs), `5ce64f2` (chapter 16 F-8-19…F-8-39),
  plus the C-073 docs commit. Stashes 3, unchanged. No Gazebo, no run, no build, no code, R1, H2,
  harness, pre-registration, evidence or CPU change.
1. **Analysed.**
   - Per-tick series of E3-05…10 (`s6b_series.npz`, `cbf_status` fields 0/13/18/37, `wall_pairs`) and
     `s6b_host.json`, read-only; the outputs went to the scratchpad only.
   - Code: `cbf_safety_filter.py` (callback groups, timers, `_update_constraints`, `make_executor`,
     `main`).
   - Earlier analyses: `QP_PERFORMANCE_ROOT_CAUSE.md`, `R1_EXECUTOR_CONFIGURATION.md` §8/§11.
   - Installed `scenarios.yaml` (pentagon and catalog entries); `scenario_catalog.resolve` (seed jitter
     only where `jitter_m` > 0); the E3-05 cell bag topic list (complete inputs for an offline replay).
2. **Document:** `refactoring/R1_E3_MECHANISM_AND_VALIDATION_PLAN.md`:
   - §1 demonstrated / not demonstrated;
   - §2 the seven questions, labelled;
   - §3 architecture;
   - §4 mechanism experiments M1–M3;
   - §5 validation cells V1–V8 from existing pentagon scenarios;
   - §6 prioritisation;
   - §7 recommendation.
3. **Findings:** F-8-40 (per-tick structure: single is late only with a rebuild and tracks RTF;
   multi is late without a rebuild, has a wall-throughput ceiling and gets worse with rows) and
   F-8-41 (the E3/H2 gate is static-obstacle specific; the harness hard-codes scenario and phase).
   Both are also in chapter 16 (Total 166; check_docs 14/14).
4. **Most plausible mechanism (Inferred, not instrumented):** in-process serialisation of
   overlapping GIL-holding callbacks under MT3. Executor overhead (A) and host conditions (C) are
   not excluded; the workload (D) is matched by design.
5. **Exact next action:** wait for the user's approval. Recommended: M1 (offline replay, `single`
   / `MT(1)` / `MT(3)` × 3, E3-05 bag), which first needs approval for a replay-tool variant under
   `docs/framework_study/tools/`.

## C-074 — 2026-11-18 — M1 executor-thread replay (approved), validation, analysis, code-path trace, proposals and test plan; stopped

- Branch / HEAD: `refactor/cbf-executor-scheduling` / `a756c76`. **No commit** (the user's approval
  is needed). Stashes 3, unchanged. No Gazebo, no build, no pytest of the packages, no production,
  R1, H2, E3-harness, pre-registration or CPU change. Container `franka_ros2` up, idle; governor
  `powersave` × 28 (unchanged); no ROS or Gazebo process at the end.
1. **M1** (user approval, message 10): protocol `refactor_r1_m1/protocol/M1_PROTOCOL.md` sealed
   before any run.
   - Three arms (single / MT(1) via the in-process module constant / MT(3)) × 3 reps in the sealed
     Latin-square order, on E3-05's bag at rate 0.70.
   - Smoke first (not counted). Nine data runs m1_01…m1_09, all valid, no retry. Raw data sealed in
     `SHA256SUMS_raw_data` (91 files, read-only).
   - Addenda: 01 (numpy-bool JSON, before the data runs); 02 (launch mode 444 → 555, rc 126,
     before any run, logs `batch_attempt0_*` kept); 03 (D-M1-2 window-edge fix, after the runs;
     recomputation 0 differences).
2. **Validation (message 11, phase 1):** ten checks all PASS (report §1.2). Inputs, parameters
   (264 keys equal except `executor_mode`), executor class and workers, harness hashes, RTF 0.700,
   workload vs E3-05 and order are all verified.
3. **Results** (F-8-42, F-8-43): single / MT(1) / MT(3):
   - rebuild 2.57 / 4.10 / 6.80 ms;
   - solve 0.37 / 0.67 / 1.20 ms;
   - CPU 49 / 64 / 72 %;
   - snapshot age 3.5 / 3.5 / 19 ms;
   - no tick loss in any arm;
   - pre-registered reading **H-AB**.

   The GIL is not proven (Inferred). Event handling is about 60 % of CPU in every arm.
4. **Code-path trace:** F-8-44 (governor σ from mutable builder state, snapshot inconsistency under
   `multi`), F-8-45 (diagnostic shared state), F-8-46 (`set_input_rate` mid-build). F-8-47 records
   the analysis-tool defects. Chapter 16 has 172 rows; check_docs 14/14; check_state exit 2 (the
   expected R1/H2 REVIEW).
5. **Tools** (untracked, `tools/baseline_validation/`): `m1_executor_replay.py`, `m1_run.sh`,
   `m1_batch.sh`, `m1_analyze.py` (= `scripts_a03/`), `test_m1_tools.py`; README rows.
   - `python3 -I -X dev …/test_m1_tools.py`: **31/31 pass, 0 skip, 0 warnings**.
   - Mutation check: 19/31 fail on the sealed original script, 1/31 on Addendum 01's, 0 on the
     current one.
   - `analysis/` sealed in `SHA256SUMS_analysis` (9 files, read-only), with `tests/`.
6. **Report:** `refactoring/R1_M1_EXECUTOR_THREAD_REPLAY.md`:
   - results §2, mechanisms §3, path and findings §4;
   - **proposals** P1–P6 §5, none implemented: P1 `executor_mode: single` default; P2 σ in
     `ConstraintSnap`; P3 direct OSQP `Ax` fill;
   - test plan A–E §6, executed tests §7, assessment §8, blockers §9.
7. **Exact next action:** wait for the user's review. Choices:
   - (i) approve P1 as step R2 with the §6 offline tests;
   - (ii) approve M3 (headroom under load) first.

   M2 needs a py-spy install. Commit approval is pending for the C-074 docs and tools.

## C-075 — 2026-11-20 — Message-12 work: M1 committed, regression suites, M3 under host load (18/18 valid), F-8-44 tests, final report; stopped

- Branch / HEAD: `refactor/cbf-executor-scheduling` / `8e0d004`. Commits this round (approved, user
  authorship only, not pushed): `cc029db` (M1 tools), `8e0d004` (M1 docs C-074). **C-075 docs, M3
  tools and the F-8-44 test are not committed** (approval needed). Stashes 3, unchanged. No Gazebo,
  robot, build, py-spy, CPU-setting, production, R1, H2 or E3-harness change. Container `franka_ros2`
  up, idle; no load worker, ROS or Gazebo process at the end.
1. **Regression suites** (Runtime, `refactor_r1_m3/00_regression_tests/`, sealed): suite 1 35/9/1405
   with the failing set and all 65 assertion lines identical to R1 (F-8-2); suite 2 179/179; suite 3
   39/39; smoke 3/3. Priority areas 0 new failures.
2. **M3 protocol** sealed before any data run (`protocol/M3_PROTOCOL.md`); Addendum 01 (thermal
   guard = 4 consecutive samples) after attempt 0 aborted on a single-sample spike at m3_01 (user
   choice "Addendum + restart"). Attempt 0 kept in `attempt0/`, not counted.
3. **Attempt 1:** 18/18 runs OK and valid (load gates, replay gates, RTF 0.700, workload vs E3-05,
   0 stale events in window). The host suspended between m3_17 and m3_18 (2026-11-18 16:08 →
   2026-11-19 12:00 UTC, F-8-51); m3_18 kept, verdicts unchanged without it. Raw data sealed
   (`SHA256SUMS_raw_data`, 181 files), analysis sealed (`SHA256SUMS_analysis`), read-only.
4. **Results (F-8-48):** L1 ticks/sim s single / MT(1) / MT(3) 99.94 / 89.39 / 79.95 (L0 all 100);
   MT(3) reproduces E3 multi (79.5), single reproduces E3 single. H1, H3, H5 supported; H2 by mean
   only (not separated); H4 reproduced. GIL not proven.
5. **F-8-44 (F-8-49):** `tools/f844/test_f844_governor_sigma_snapshot.py`, run 2: 6 pass + T6
   expected failure, 0 skip (run 1 skipped all, pose search fixed before any result, F-8-50).
   Evidence `refactor_r1_m3/02_f844/` sealed.
6. **Tools:** `m3_load.sh`, `m3_host_sampler.py`, `m3_run.sh`, `m3_batch.sh`, `m3_analyze.py`,
   `test_m3_tools.py` (21/21, 0 warnings; mutation check: 2 guard tests fail on the original
   sampler); `test_m1_tools.py` 31/31. README rows added.
7. **Report:** `refactoring/R1_M3_HOST_LOAD_AND_F844.md` (phases 1–7, decision answers §7.3,
   proposals table). Findings F-8-48…F-8-51; chapter 16 176 rows.
8. **Exact next action:** wait for the user's review of `refactoring/R1_M3_HOST_LOAD_AND_F844.md`
   and approval to commit the C-075 docs/tools. Recommended next step (needs approval): R2 =
   `executor_mode: single` default, configuration only, own branch, offline verification per §7.3
   item 7; no merge before the F-8-41 addendum and the V2/V4 Gazebo pairs.

## C-076 — 2026-11-20 — Message-14 work: M3 committed, package-test triage, M3b (single at rate 1.0 under load), R2 plan; stopped

- Branch / HEAD: `refactor/cbf-executor-scheduling` / `c21a570`. Commits this round (approved in
  message 14, user authorship only, not pushed): `8566d28` (M3 tools, F-8-44 test), `c21a570` (M3
  docs C-075). **C-076 docs and the M3b tools are not committed.** Stashes 3, unchanged. No Gazebo,
  robot, build, production, R1, H2, executor-default or CPU-setting change. At the end: 0 load
  workers, 0 inhibitor locks, 0 container ROS processes.
1. **STEP 1:** uncommitted set reviewed (M3 tools = sealed `scripts_a01`, F-8-44 test = sealed copy);
   no production diff; every M3 seal verifies; suspend documented and sensitivity checked; two
   commits.
2. **STEP 2 (F-8-55):** the 35 failures are identical to the baseline and are all
   test-infrastructure (25 unimplemented specifications, 1 checker false positive, 1 outdated
   expectation, 8 stale golden); none blocks R2. The golden is not affected by R2's YAML edit.
3. **STEP 3:** `refactor_r1_m3b/protocol/M3B_PROTOCOL.md` sealed 2026-11-20 13:06:20 UTC (SHA-256
   `8d5206c1…`), before any run. Tools `m3b_run.sh`, `m3b_batch.sh`, `m3b_analyze.py`,
   `test_m3b_tools.py` (17/17, 0 warnings; mutation check 3/3 detected); `scripts/` sealed.
4. **STEP 4:** pre-flight sealed (repository, install == source, input hashes, CPU, processes,
   inhibitor). Smoke run valid (not counted). Batch 13:08:56–13:21:20 UTC under `systemd-inhibit`:
   6/6 OK and valid, no suspend, no retry. Raw data (67 files) and analysis sealed, read-only.
5. **STEP 5 (F-8-52):** L0 PASS (99.99 ticks/sim s, margin 1.71×); L1 FAIL (89.44 [86.36, 92.21],
   239–405 missed deadlines, Python threads 0.92–0.96 core); constraints stay fresh (p95 ≤ 16 ms).
6. **STEP 6:** R2 change set (`fr3_control.yaml` value and comment, `conditions.yaml` `full` pin —
   F-8-53), affected tests (2), new tests T-R2-1…3 (F-8-54), offline checks, Gazebo V2/V4 pairs,
   rollback; F-8-44 and the 35 failures do not block R2.
7. **Report:** `refactoring/R2_READINESS_M3B_AND_TEST_TRIAGE.md`. Chapter 16: 180 rows.
8. **Exact next action:** wait for the user's review and decision on R2, and approval to commit the
   C-076 docs and M3b tools. Nothing implemented.

## C-077 — 2026-11-20 — Message-15 work: M3b committed, R2 implemented (not committed), offline validation, sealed performance regression, Gazebo plan; stopped

- Branch / HEAD: `refactor/r2-single-executor-default` (new, from `168b163`) / `168b163`. Commits this
  round (approved in message 15, user authorship only, not pushed): `0581aa9` (M3b tools), `168b163`
  (M3b docs C-076). **R2 and the C-077 docs/tools are not committed.** Stashes 3, unchanged. No Gazebo,
  robot, CPU-setting, CBF/QP or production-code change; `humble-mattia` untouched. Rebuild of both
  packages (pre-R2 install quarantined). At the end: 0 load workers, 0 inhibitor locks, 0 container
  ROS processes.
1. **STEP 1:** M3b seals verified, tools == sealed copies, tests 17/17 and 21/21, check_docs 14/14.
2. **STEP 2–3:** R2 = `fr3_control.yaml` `executor_mode: single` (+comment) and `conditions.yaml`
   `full` pin `single` (key kept); no other file sets the key.
3. **STEP 4:** shipped-default, config-consistency, real-`main()` construction (default and explicit
   multi) tests; new shipped-executor smoke (teardown race in v1, F-8-59, fixed).
4. **STEP 5:** suite 1 1408/35/9, failing set identical to M3 (0 new); suites 2/3 181/181, 39/39;
   smokes 3/3, 10/10; executor-free outputs bit-identical in 11/12 (F-8-56); F-8-44 identical.
   Evidence `refactor_r2/01…03` sealed.
5. **STEP 6:** `04_perf/protocol/R2_PERF_PROTOCOL.md` sealed 14:40:55Z (SHA-256 `13a7a9b5…`); default
   arm strips the executor key (F-8-57); 12/12 valid, no retry; A_L0, B_L0, C_L1 REPRODUCED, A_L1
   NOT_REPRODUCED (gap p99 13 vs ≤ 12 ms in r2_04), overall NOT_REPRODUCED (F-8-60). Data and
   analysis sealed, read-only.
6. **STEP 7–8:** answers 1–9 and the Gazebo plan (static `bare` + moving `wander_close`, 2 seeds ×
   D/M, F-8-41 correction identified in 5 places, not implemented) in
   `refactoring/R2_SINGLE_EXECUTOR_DEFAULT.md`. F-8-58 (`--set` only for `full`). Chapter 16: 185 rows.
7. **Exact next action:** wait for the user's review and decisions: commit R2 and the docs/tools;
   the A_L1 excess; Gazebo (and the F-8-41 addendum). No merge, no push.

## C-078 — 2026-11-20 — Message-16 work: R2 committed, Gazebo static validation, F-8-41 harness correction; stopped

- Branch / HEAD: `refactor/r2-single-executor-default` / `6d5caca`. Commits this round (approved in
  message 16, user authorship only, not pushed, not merged): `cadaf62` (config), `359dd7c` (tests),
  `6d5caca` (C-077 docs and `r2_*` tools). **C-078 docs and tools are not committed.** Stashes 3,
  unchanged. No production, CBF, QP, perception or CPU-setting change; no moving-obstacle run; no
  robot; no retry. At the end: 0 inhibitor locks, 0 container ROS processes.
1. **STEP 1:** tree clean, installed YAML == source; three commits.
2. **STEP 2:** `05_gz_static/protocol/R2GZ_PROTOCOL.md` sealed 17:00:53Z (SHA-256 `c8122e91…`);
   pre-flight (4 arms, executor-only diff, 18/18 committed == installed, INSTALLED == SOURCE) and
   tool tests sealed.
3. **STEP 3:** batch 17:00:56–17:10:42Z under `systemd-inhibit`, D M M D: 4/4 GATE_CONTINUE and VALID,
   pairs COMPARABLE, P1–P6 PASS. Campaign sealed (`SHA256SUMS_campaign`, 31 files, `043ebfba…`).
4. **STEP 4 (F-8-61):** Q1 NO (D − M clearance −9.3 / −7.1 mm, tolerance 5 mm), Q2–Q5 YES, Q6
   DOES_NOT_SUPPORT. Post hoc (`05b_gz_static_posthoc/`): D reproduces E3 single; 10-run clearance
   spread 9.3 mm (F-8-63); `r2gz_summary` E3 references `None` (F-8-64).
5. **STEP 5 (F-8-62):** `06_f841/scripts_h3/` C1–C6 + R23; g_min 0.2991 m (not 0.2975); host tests
   17/17 (three test-code-only failed attempts kept), container 10/10; per-seed margins from the real
   jitter; `ADDENDUM_F841.md` sealed (`SHA256SUMS` 86 files, 17:20:17Z), not executed.
6. **Docs:** report `refactoring/R2_GAZEBO_STATIC_AND_F841.md`; tools copied to `tools/gz_validation/`
   and `tools/f841/` (byte-identical to sealed); C-078 note in R2 report §8.4 and on F-8-41.
   Chapter 16: 189 rows.
7. **Exact next action:** wait for the user's review and decisions (commit C-078 docs/tools; Q1
   repetition; moving phase; merge). No merge, no push.

## C-079 — 2026-11-20 — Session closed: C-078 work committed, R2 branch pushed; stopped

- Branch: `refactor/r2-single-executor-default`. Author identity checked (`git config`: Mattia
  Castelmare); no AI author or co-author trailer. Stashes 3, unchanged. No experiment, build, Gazebo
  or production change this round; sealed evidence untouched.
1. Docs record the user's decision (message 17): **R2 is not approved for merging**; status table in
   `refactoring/R2_GAZEBO_STATIC_AND_F841.md` §9a. Conclusions unchanged: offline NOT_REPRODUCED
   (F-8-60), Gazebo static Q1 failed (F-8-61), moving-obstacle validation not performed, F-8-41
   harness-only (F-8-62), F-8-44 open.
2. Commits: the C-078 tools (`tools/gz_validation/`, `tools/f841/`), then the C-078 / C-079 docs.
3. First push of the branch to `origin` (no force, no merge, no PR). It also publishes the branch's
   earlier unpushed ancestors (`73ed807`, `186b823`, docs C-065…C-076, M1 / M3 / M3b tools).
4. **Exact next action:** novelty development in the next session, after the user's approval and scope.

## C-080 — 2026-11-20 — Integration of R1 / H2 and all documentation into `humble-mattia`; R2 left isolated

- User approval: message 18, which explicitly authorised switching to `humble-mattia`, merging,
  rebuilding, testing, pushing and safe branch cleanup. Author identity from `git config` (Mattia
  Castelmare); no AI co-author. Stashes 3, unchanged (fingerprint `8e31744c…`). No production
  algorithm, CBF, QP or acceptance criterion changed; no Gazebo; no robot.
1. **Inspection:** the history is linear (`humble-mattia` `625c179` → R1 branch `168b163` → R2 branch
   `9ba26d2`); R2 contains R1 / H2. Of 22 commits, five touch code; two of them are the R2 default
   change (`cadaf62`, `359dd7c`).
2. **Integration:** fast-forward to `168b163`, then `git cherry-pick -x` of the three R2
   documentation-only commits. Outside the docs the tree equals `168b163`; the difference from R2 is
   exactly `cadaf62` + `359dd7c`; the shipped default is `multi`.
3. **Build and tests:** R2 install quarantined (`/ros2_ws/quarantine_hm_20261120/`); colcon rc 0;
   install == source. Suites 1405/35/9, 179/0/0, 39/0/0 and smoke 3/3, identical test by test to M3
   (the 35 known failures only; 0 new). check_docs 14/14; check_state REVIEW for the 11 R1 / H2 paths
   (the B-2 review is pending). Evidence `~/franka_baseline_evidence/integration_humble_mattia_20261120/`.
4. **Docs:** `refactoring/INTEGRATION_HUMBLE_MATTIA_20261120.md` (status 1–7, monolithic-node
   candidates); findings F-8-65, F-8-66; chapter 16: 191 rows; `CLAUDE.md` exception updated.
5. **Push and branch cleanup:** recorded in the final report of this session. Plan: push
   `humble-mattia` (no force); safely delete the fully merged `refactor/cbf-executor-scheduling`;
   keep `refactor/r2-single-executor-default`, which holds unmerged R2 code.
6. **Exact next action:** wait for the user. The next phase is the B-2 baseline review, then the
   incremental refactoring (record §7), each with its own approval.

## C-081 — 2026-11-24 — Phase governor A/B/C campaign recorded; governor OFF by default on `experiment/cbf-reactivity`

- User request (pasted task, 2026-11-24): make configuration C (governor off) the default, keep the
  implementation, the F-3-3 correction and A / B / C reproducible; no robot; no commit, merge or push
  without approval. Branch `experiment/cbf-reactivity` (HEAD `34d8daa`); `humble-mattia` untouched;
  stashes untouched.
1. **Recorded the campaign** (2026-11-23, 27 valid Gazebo cells): F-8-67 (results), F-8-68 (joint-6
   torque events = timing; two unfixed side findings). F-3-3 row annotated; Q-3-2 partly answered.
2. **Code (uncommitted):** `pentagon_qddot_commander.py` `governor_enabled` default `False`;
   `gz_cbf_stack.launch.py` `phase_governor` default `false`; `torque_control_stack.launch.py` new
   optional `phase_governor` / `governor_feedforward` (empty = node default); `test_governed_phase.py`
   +7 tests. Decision D-8-1, record F-8-69.
3. **Verification:** suites 1424/35/9 (same 35 IDs as a clean `git archive HEAD`, 1405/35/9), 179/0;
   hardware-launch expansion identical to HEAD with no new argument; rebuild (copy mode) and Gazebo
   smoke S1 seed 0: default / A / B 3/3 ok (F-8-69, F-8-70). Stale param capture noted (F-8-71).
   Evidence `~/franka_baseline_evidence/cbf_reactivity/governor_default_off_20261124/`.
4. **Open:** Q-8-1, more commander HARD resets with the governor OFF, to investigate later.
   Chapter 16: F-8-67, F-8-69, F-8-70 (B.1), F-8-68 (B.4), F-8-71 (B.11); 196 rows. Not done: no
   hardware validation.
5. **Committed** on `experiment/cbf-reactivity` at the user's request (2026-11-24; user authorship;
   no push, no merge).
6. **Exact next action:** wait for the user. Candidate next step: Q-8-1 (offline analysis of the
   campaign resets). No further Gazebo or hardware work without approval.

## C-082 — 2026-11-24 — SHP-1 zone-ladder nominal fade: A/B study recorded; fade OFF by default on `experiment/cbf-reactivity`

- User requests (2026-11-24): investigate SHP-1 with a reversible switch and an A/B Gazebo study
  (no robot, no default change, no commit); then, after the report, "I approve disabling the
  Zone-ladder task fade by default", with a launch argument `zone_task_fade_enabled:=true` on both
  launch files, every other mechanism unchanged, short smoke tests, documentation, and a commit on
  `experiment/cbf-reactivity` (no push, no merge, `humble-mattia` untouched). HEAD before: `d930c32`.
  Stashes untouched.
1. **Study** (evidence `~/franka_baseline_evidence/cbf_reactivity/zone_fade_ab_20261124/`, README,
   `SHP1_ANALYSIS.md`, `PROTOCOL.md` with two amendments): 44 valid cells (S1, S2, S3, S6e × 3 seeds;
   S4e × 10 seeds; 3 start-up hangs kept and rerun), GUI side-by-side videos for 5 scenarios, 66
   focused tests. Findings F-8-72 (results), F-8-73 (F-8-21 blinds the fade band with real
   perception), F-8-74 (unresolved S4e joint-position trips, both arms), F-8-75 (A/A noise floor),
   F-8-77 (side observations).
2. **Code:** `fr3_control.yaml` `zone_task_fade_enabled: false` (+ comments, also in
   `launch_defaults.yaml`); `utils/config.py` spec entry; `cbf_safety_filter.py` STEP 3a guard and
   `task_fade=` start-up log; `gz_cbf_stack.launch.py` argument `zone_task_fade_enabled` (default
   false; the study's `zone_task_fade:=` is refused); `torque_control_stack.launch.py` argument
   `zone_task_fade_enabled` (empty = YAML default, passed only when set); tests
   `test_zone_task_fade_switch.py` (16) + `_zone_fade_node_probe.py`. Decision D-8-2, record F-8-76.
3. **Verification** (evidence `zone_fade_default_off_20261124/`): rebuild; suites 1440/35/9 (same 35
   IDs as `d930c32`) and 179/0; hardware-launch default expansion identical to `d930c32`; Gazebo
   smoke S4e seed 0: default → fade off at runtime, gain schedule active; `:=true` → fade acts; old
   argument refused. Both smoke cells had joint-position trips (F-8-74).
4. **Docs:** PROGRESS §0, §4 (F-8-72…F-8-77), §5 (D-8-2, Q-8-2, note on Q-8-1); chapter 16
   (202 rows); dated notes in chapters 06 §6.1 and 07 §5.3.
5. **Committed** on `experiment/cbf-reactivity` at the user's request (user authorship; no push, no
   merge).
6. **Exact next action:** wait for the user. Candidates, each on approval: Q-8-2 (offline analysis
   of the S4e bags), Q-8-1 against the F-8-75 noise floor, hardware validation of D-8-1 / D-8-2.

## C-083 — 2026-11-25 — SHP-2 state-governor study: investigation and Gazebo ablation complete; no decision recorded

- User request (2026-11-24, pasted "SHP-2 State Governor — Investigation and experimental ablation
  study"): investigate the state governor (`utils/state_governor.py`, filter STEP 3a+) with reversible
  switches, diagnostic instrumentation, tests and a Gazebo ablation on `experiment/cbf-reactivity`
  (HEAD `f130548`); no robot, no default change, no commit, no decision record until the user
  approves. Stashes untouched; no branch switch.
- Working tree (uncommitted; every default = shipped behaviour, F-8-86): per-term switches, shadow
  governor, `/NS_1/state_governor_diag` (50 fields), arm C switches (`state_governor_mode_fix`,
  `governor_qdot_deadband`), Gazebo arguments `state_governor*`, five `shp2_t*` scenarios, tests
  `test_state_governor_shp2.py` (19) and `test_state_governor_launch_args.py` (17). Code identical to
  the patch the campaign ran with (`source/working_tree_code_final.patch`).
- Campaign: 307 launches, 270 valid cells (S1 3, S2/S3/S4e/S6e 10, T1/T3/T5 10, T2/T4e 3 per arm
  A/B/C; per-term and A/A arms 3), 37 start-up hangs kept and rerun (F-8-85). PROTOCOL written before
  the comparative cells; extension decided from the screening only (`batch_notes.md`).
- Results (Runtime): each term protects its own quantity where rows and box alone do not (σ floor
  T2/T4e, d_sc margin T3, velocity box cap T3/T5/S3/S6e); no safety endpoint improves without it;
  costs in T1 (settle +0.18 s, jerk ×2.3) and T5; S1/S2 no difference; S4e no effect beyond A/A
  (F-8-78, F-8-84). Defects D1, D2, F-3 confirmed in code, node and closed loop (F-8-79…F-8-81);
  arm C non-inferior on every endpoint, no measured safety gain (F-8-82). Q-8-2 narrowed: the S4e
  trips are not governor-driven; two classes; the plant-side cause stays Unverified (F-8-83).
- Videos: 9 side-by-side A/B (S1, S2, S3, S4e, S6e, T1, T2, T3, T5), inspected; T3 shows the
  self-collision term visibly; S4e shows extreme poses in both arms; GUI hangs rerun.
- Tests (container, source tree): `franka_experiments` 1459/35/9 (1440 + 19; the same 35 failing IDs
  as `f130548`); `franka_simulation_experiments` 196 passed (179 + 17).
- Docs: PROGRESS §0 (resume card), §4 F-8-78…F-8-86, §5 Q-8-2 note and **Q-8-3 (open, user)**;
  chapter 16 rows (211 findings); chapter 06 §6.2 dated note. `check_docs.py` 14/14.
- Evidence: `~/franka_baseline_evidence/cbf_reactivity/state_governor_shp2_20261124/` (README with the
  answers to the 12 questions, the recommendation options, limitations, `xdg-open` commands).
- Recommendation for the user's decision (not applied, not recorded as a decision): keep all three
  terms and correct D1/D2/F-3 (arm C); do not disable the governor or a single term; a directional
  velocity term is untested.
- Exact next action: wait for the user's decision on Q-8-3 and on committing the working tree. No
  Gazebo, commit, push, merge or default change without approval.

## C-084 — 2026-11-25 — Root-cause study "why does the CBF filter need the State Governor?": Stages 0–4 complete, corrections proposed, STOP

- **Request and scope.**
  - User request (2026-11-25, pasted): find why the CBF filter fails some constraints without the
    governor, and whether the governor is necessary or compensates for framework defects.
  - Approved plan: `~/.claude/plans/stateless-sniffing-riddle.md`, **Stages 0–4 only**:
    diagnosis, offline replay, proposal, then STOP.
  - Branch `experiment/cbf-reactivity`, HEAD `f130548`. The C-083 working tree is unchanged
    (patch sha256 `c69dfdc7…8d9174c4`).
  - Not done: production edits, Gazebo runs, default changes, commits, branch switches, stash
    operations, robot.
- **Method.**
  - `scripts/qp_replay.py` instantiates the real `CBFSafetyFilter` in-process with live-identical
    parameters. It replays a cell's bag open-loop and captures every QP (G, h, row family, P, q,
    box, state box, x, slack).
  - Fidelity (q̈_safe relative p50): T2 1e-13, T5 4e-4, T3 1e-2, T4e 8e-2.
  - `qp_analyze.py` checks C1–C4: re-solve, zero-slack LP per family and jointly, with and without
    slew, governor counterfactual, realised residual.
  - `nom_latency.py`: nominal age inside the filter, run on all 270 SHP-2 cells.
- **Results.**
  - F-8-87: static oscillation = late nominal (≈ 95 ms, ≈ 10 Hz refresh), 11/270 cells, every arm.
  - F-8-88: HARD resets are a consequence in Gazebo.
  - F-8-89: unstamped nominal, receipt-time gate.
  - F-8-90: quadratic slack priced by ρ‖a‖², the σ-floor root cause (F-4-1 generalised).
  - F-8-91: hard slew above soft rows (F-4-3 in closed loop); 0 of 2 041 violated row-ticks
    infeasible within the state box.
  - F-8-92: T3 realisation error.
  - F-8-93: velocity box Δt.
  - F-8-94: S4e: command away from the limit at all 778 trips.
  - F-8-95: offline corrections V0–V4.
- **Docs.**
  - PROGRESS §0 (resume card), §4 F-8-87…F-8-95, §5 Q-8-4 / Q-8-5 plus notes on Q-8-1 / Q-8-2.
  - Chapter 16: 220 findings, group R13, R4 note.
  - Dated notes in chapter 06 §6.2, 08 §3 (including the correction of §3.4's ρ ranking) and 09 §7.
- **Evidence.** `~/franka_baseline_evidence/cbf_reactivity/sg_rootcause_20261125/`: README with the
  root-cause table, proposals P1–P5, validation plan, preliminary §6 answers.
- **Exact next action.** Wait for the user's approval (Q-8-5) of Stage 5 (P1–P4 as opt-in switches,
  bit-identical defaults, tests). Stage 6 (A/B/C/D validation and C-vs-D videos) needs a separate
  approval. The governor stays ON; Q-8-3 stays open.

## C-085 — 2026-11-25 — Stage 5 (approved 2026-11-25) IN PROGRESS: derivative check done, P1 probe batch running, P1–P4 switches written (interim checkpoint)

- **Approval.** The user approved Stage 5 on 2026-11-25 with explicit requirements (P1–P5, independent
  reversible switches, shipped defaults kept, governor ON, phase governor and zone fade OFF, no
  commit / push / merge, nothing on `humble-mattia` or the robot, STOP before the A/B/C/D campaign).
  Evidence dir: `~/franka_baseline_evidence/cbf_reactivity/sg_stage5_20261125/` (start snapshot
  `source/working_tree_start.patch`, sha256 `52b5691e…`; HEAD `f130548`).
- **Done.**
  - Preliminary derivative check (`tables/derivative_check.md`):
    - obstacle and self-collision gradients exact (relative error ≤ 2e-7);
    - obstacle ċ omits κ ≥ 0, so the row is conservative;
    - self-collision ċ omits κ ≥ 0 and the closest-point sliding term ≤ 0. The coded ḧ is
      optimistic in 17/600 random states (2.8 %), by up to 0.75 m/s² (interior closest points).
  - P4 re-attribution (`tables/vel_attrib2.txt`): of 93 velocity-excess samples, 64 come from the
    q-dependent cap moving during the command interval (CAPQ), 23 HOLD, 5 BOX, 0 LAT, 1 REAL.
    Stage 4's "nominal Δt" reading is refined: `state_box_relax_s` 0.10 already protects
    below-cap holds ≤ 100 ms.
- **Code written (uncommitted; not yet built or run in Gazebo).**
  - P1 `utils/stamped_nominal.py`, commander `publish_stamped_nominal`, filter
    `nominal_source: stamped` with the publication-age gate and `/NS_1/cbf_nominal_diag`.
  - P2/P3 `utils/cbf_qp_rows.py`:
    - per-row slack;
    - normalisation with a floor;
    - `row_quadratic | row_l1 | lexicographic`, the latter in 3 stages: barrier slack, then slew,
      then tracking;
    - soft slew;
    - torque-rate rows;
    - wired as `_solve_rows`; the `family` mode plus normalisation rescales rows only.
  - P4 `hard_accel_box(cap_lookahead_s, qdot_offset)`, `velocity_box_mode: horizon`.
  - Yaml and spec keys (all defaults = shipped); `gz_cbf_stack` `stage5_set:=` (allow-listed) and 2
    bag topics.
  - Tests: `test_stage5_{stamped_nominal,row_slack_qp,velocity_horizon}.py` (43 passed against
    source) and `franka_simulation_experiments/test/test_stage5_launch_args.py`.
- **Running.** P1 probe batch: 20 S3 cells, arm A, with the `sitecustomize` probe in the filter
  process. Recorded per take: DDS `source`/`received` timestamps, executor take time, thread.
  10 done so far, 0 in late mode.
- **Exact next action.** After the batch:
  1. analyse the probe (`scripts/p1_probe_analyze.py`);
  2. `colcon build` (franka_experiments, franka_simulation_experiments);
  3. full pytest of both packages against the 35 known failures;
  4. replays (`qp_replay_s5.py` + `replay_metrics.py`) per switch and combined;
  5. `qp_formulation_compare.py`;
  6. P5 `p5_realisation.py`;
  7. minimal targeted Gazebo cells;
  8. docs (F-8-96…), final report, STOP.

## C-086 — 2026-11-26 — Stage 5 recovery after the host shutdown of 2026-11-25 18:06; resumed with approval

- **Event.** Host shut down at 18:06 on 2026-11-25 (wtmp "shutdown", not "crash"); container
  `franka_ros2` SIGKILLed at 18:06:44 (exit 137, not OOM). Read-only recovery on 2026-11-26; the
  user then approved A (preserve data, checkpoint), B (restart, pytest, default equivalence) and
  C (resume the targeted Gazebo batch), and the completion of Stage 5. STOP before Stage 6.
- **State recovered (Verified).**
  - HEAD `f130548`, branch `experiment/cbf-reactivity`, stashes untouched. Tracked working tree
    byte-identical, file by file, to `sg_stage5_20261125/source/working_tree_build2.patch`; every
    untracked file older than that snapshot (17:59:13). Installed `franka_experiments` /
    `franka_simulation_experiments` (read from the stopped container) identical to the source.
  - Every Stage 5 key defaults to the shipped behaviour; state governor ON, phase governor and zone
    fade OFF.
- **Work done after C-085 and not recorded until now** (evidence timestamps):
  - P1 probe batch complete at 17:50 (20 launched, 17 valid; P10 overlapped P5 load, P11 and P18
    start-up hangs; all kept) → F-8-102 (already in §4).
  - Build 1 (~17:52); full pytest at 17:53 on the **pre-build-2** code: `franka_experiments`
    1505 / 35 / 9, the same 35 failing IDs as SHP-2; `franka_simulation_experiments` 203 passed.
  - Replay matrix v1 (superseded), build 2 (17:59), replay matrix v2 (7 cells × 7 configurations,
    49/49), `qp_formulation_compare.py` on 7 cells (4 186 ticks).
  - Targeted Gazebo batch G00–G17 started 18:03:52. G00 (T3, arm B) hung at start-up
    (controller_manager unreachable, both spawners FATAL; class F-8-85) and was cut by the
    shutdown. G01–G17 never started. 0 valid Gazebo cells.
- **Preserved (approval A).** The container-only data (`/home/user/s5_20261125`, `s5src`,
  `sgrc_20261125`, and the 7 SHP-2 cells used as replay inputs) copied to
  `sg_stage5_20261125/container_raw/` (1 622 files, counts equal to the container's),
  `SHA256SUMS.txt` sha256 `4bd3632f…883dff`. The container was not removed or recreated.
- **Gaps found.** The 17:53 pytest predates the last edits to `cbf_qp_rows.py`,
  `cbf_safety_filter.py` and `test_stage5_row_slack_qp.py`; the two offline tools disagree on
  P2-alone residual violations (replay 9–28 ticks vs formulation comparison 375/4 182); README §5
  empty.
- **Exact next action.** Restart the existing container; verify install = source; full pytest on
  build 2; default-path equivalence; tool reconciliation; sequential QP benchmark; rerun G00 in a
  new run directory (the interrupted G00 is kept) and G01–G17; P1 closed-loop analysis; F-8-96
  impact; P3 × P5; docs; STOP.

## C-087 — 2026-11-26 — Stage 5 complete (recovery plan A–C executed); STOP before Stage 6

- **Scope.** User approval of 2026-11-26 (A, B, C and completion of Stage 5). Every production
  default unchanged; working tree = `sg_stage5_20261125/source/working_tree_build2.patch` (no source
  edit in this session); nothing committed, pushed or merged; `humble-mattia` untouched; nothing on
  the robot. Evidence: `~/franka_baseline_evidence/cbf_reactivity/sg_stage5_20261125/` (README §5
  results and comparison table, §6 Stage 6 protocol).
- **Gates.** Pytest on build 2 (1507 / 35 known / 9; 203) and default-path equivalence 7/7
  bit-identical (F-8-103); offline tools reconciled (F-8-104). **Gate failure investigated:** the
  harness arm `B_ALL` (P1 + P3 + P4) braked every tick on the T scenarios, which have no stamped
  publisher (12 cells, zero motion; F-8-109); the slots were rerun as `B_P34` (harness change only,
  `scripts/s5_cell.py`, v1 kept). Two analysis scripts were found to use hand capsules 3 cm larger
  than the live model (`t3_mechanism` v1, the three F-8-96 scripts); corrected v2, v1 kept (F-8-107 (3)).
- **Runs.** Sequential QP benchmark, 90 runs (F-8-105, F-8-106). Gazebo: G00r2, G01–G17, X01–X08,
  Y01–Y12 (+ Y03r, Y12r): 26 valid, 12 invalid by construction, 4 start-up hangs (F-8-108). The
  B_ALL seed extension X01–X08 was pre-registered in `logs/batch_notes.md` before any G-cell analysis
  and turned out invalid (F-8-109); B_P34 seeds 0–2 replaced it.
- **Results.** F-8-110 (closed-loop endpoints), F-8-111 (P3 × P5), F-8-112 (T3 mechanism), F-8-113
  (P1 detection vs elimination), F-8-107 (F-8-96 impact and proposed fix). F-8-96 carries a dated
  partial-supersession note. Chapters 08 and 09 have dated notes; chapter 16 has 238 findings;
  Q-8-6, Q-8-7 opened.
- **Preserved.** `container_raw_20261126/` (3 450 files; `SHA256SUMS.txt` sha256
  `8dc6f730…9ea30a`, identical to the container); `SHA256SUMS_analysis_20261126.txt` (57 analysis
  files). The C-086 copy `container_raw/` is unchanged.
- **Environment.** Container `franka_ros2` running, idle (no ROS/Gazebo process; watchdog stopped);
  install = build 2 = source.
- **Exact next action.** Wait for the user: approval (or not) of Stage 6 and of the F-8-96 correction
  (Q-8-7); commit of the Stage 5 work only on request.

## C-088 — 2026-11-27 — Stage 5 extension: recovery after the host shutdown of 2026-11-26 18:27; resumed with the user's instruction

- **Context.** After C-087 the user approved a **Stage 5 extension** (individual corrections CD, ARM,
  LAT, LATD20/40, PRED; P2+P4 vs P3+P4; governor ON/OFF; benchmarks; DDS; F-8-109; tests). Evidence
  `~/franka_baseline_evidence/cbf_reactivity/sg_stage5x_20261126/`. No checkpoint was written for it
  before the host shut down (wtmp "shutdown" 18:27 on 2026-11-26; container `franka_ros2` exit 137).
  On 2026-11-27 the user asked to recover, verify and complete the extension autonomously (no
  commit, no default change, no branch, nothing on `humble-mattia` or the robot, no Stage 6).
- **State recovered (Verified).**
  - HEAD `f130548`, branch `experiment/cbf-reactivity`, 3 stashes untouched. Code working tree =
    `source/working_tree_build3.patch` plus one later hunk (`gz_cbf_stack.launch.py`: `ff_armature`
    passed as a YAML-list string, the fix for smoke cell Z00) and two later test files
    (`test_stage5x_stamped_check.py`, `test_stage5x_launch_args.py`). Untracked files of build 3
    byte-identical to `untracked_build3.tgz`.
  - Container restarted (no orphan process); installed `franka_experiments` Python files and config,
    and `franka_simulation_experiments` launch/config, byte-identical to the source (launch file
    installed 16:57, i.e. build 3 + the launch fix).
  - Data: `container_copy/` (made 18:25, 1 968 files with SHA-256) holds all 38 cell directories
    (X00–X35, Z00, Z01), the default-equivalence replays and `out/cdot_validation.json`,
    `out/inertia_check.json`. The container still holds the originals.
- **Batch status (Verified from `cell_result.json` and logs, not from memory).** Batch 1 = 30 T3
  cells (seeds 0–2 × 10 arms): 24 valid at first attempt; X04, X05, X07, X09, X14, X19 start-up hangs.
  Cooled reruns X30–X34 valid; **X35 (s1 PRED) hung again although it started after the cool-down
  (pkg 52 °C)**. The `rerun_invalid_cool.sh` round 2 never started (shutdown). Missing: one slot,
  T3 s1 X_B_PRED. Z00 invalid (harness bug, launch-parameter type), Z01 valid smoke cell
  (P24+CD+ARM+PRED, seed 9). Not done: metrics (`tables/m_*` absent), comparison, kink analysis,
  benchmarks (`bench/` empty), DDS runs (`micro/` empty), pytest after the 17:03 test file, docs.
- **Correction of the 17:50 batch note (Runtime).** The "CPU MHz separates outcome" correlate is
  confounded by reverse causation: in the first 5 s sample (before any hang can show) failed cells
  read 1 528–1 806 MHz, valid ones 1 336–1 934 MHz (overlapping); afterwards the load of a hung cell
  falls to ≈ 1.2–1.4, which lowers the mean MHz. X35 hung after a full cool-down. Thermal throttling
  is therefore **not** supported as a cause; cool-down and watchdog are kept as harness measures.
- **Exact next action.** Watchdog on; rerun T3 s1 X_B_PRED (X36, cooled); metrics on every valid
  cell; closest-point switching analysis; combinations; benchmarks; DDS; F-8-109 check; pytest;
  default equivalence; docs and final report.

## C-089 — 2026-11-27 — Stage 5 extension (interim): mechanism found and tested; batch 3 running

- **Done since C-088 (Runtime unless marked).**
  - X36 (T3 s1 PRED) valid: batch 1 = 30/30 slots. Metrics, switching analysis (`switch_mech.py`) and
    exact depth attribution (`depth_decomp.py`) on every valid cell (`tables/m_*`).
  - **Mechanism (Derived + Verified + Runtime).** The capsule gap is the minimum of five C¹ pieces;
    switching between pieces near parallel axes makes ḣ jump, always downward (semiconcavity). In 27
    governor-OFF cells, 363/363 fast ḣ events are downward, all on fr3_link2/fr3_hand near parallel,
    and they cause −8.9 to −11.2 mm of the −9 to −18 mm breach (80–100 %). Not numerical (Ericson =
    brute force), not a stale snapshot. The +12 → −56 mm/s smoke event is one of them.
  - Individual corrections (batch 1): none removes the breach; P24 +1.3…+2.6 mm is the only
    consistent gain; a 40 ms state age costs ≈ 5 mm; CD, ARM, LAT, LATD20, PRED ≈ 0.
  - **New opt-in key `self_collision_pieces`** (`off` default, bit-identical; `endpoints` = HOCBF rows
    on the endpoint pieces within the horizon; same margin, gains and horizon). 7 unit tests pass.
    Build 4 (install = source), `source/working_tree_build4.patch`.
  - **Batch 2** (pre-registered, T3, 18/18 valid; X40, X51 hangs rerun as X58, X59). R1 mechanism
    **CONFIRMED** (kinks 0 vs −9.2…−10.2 mm; d_sc_min 19.5 vs 8.0–8.4 mm). R2 **margin not kept**
    without the governor (best B_P24.PIECE 19.88 mm, 0.56–1.00 s below). R3 **P3 not necessary**. R4
    **the governor's sc term alone keeps the margin** (24.3–25.6 mm; progress 0.18 vs 0.23 m).
  - `run_batch_v2.sh` bug (its validity check matched batch-1 dirs, so X40/X51 were not rerun
    automatically) fixed as v2b; the two reruns were started by hand.
  - Both batch-2 hangs were plain B_ORIG controls: the hang/arm association noted in C-088 is weakened.
- **Running.** Batch 3 (pre-registered `logs/batch3_prereg.md`): A_ORIG vs B_P24.PIECE on T1, T2, T4e,
  T5, S3, seeds 0–1 (X70–X89).
- **Exact next action.** After batch 3: score it against its rule; then, with no Gazebo running,
  benchmarks (`s5x_bench_batch_v2.sh`), DDS matrix, F-8-109 live check, full pytest on build 4,
  default equivalence build 2 vs 4 (`default_eq_v2.sh`); then docs (PROGRESS §0/§4/§5, ch. 08/09/16)
  and the final report (README §4–§7); C-090; STOP.

## C-090 — 2026-12-01 — Stage 5 extension closed: the 27 Nov chain recovered, container data preserved, DIAG visual A/B, build-4 gates complete

- **Context (Verified from logs and file times; nothing recorded between C-089 and today).** On
  2026-11-27 batch 3 finished (14:26). F-8-114…F-8-120 went into PROGRESS §4, ch. 16 and the ch. 08/09
  notes (14:28). `validation_chain.sh` then ran:
  - compute benchmark v2 (14:27–14:56, rc 0);
  - DDS micro-matrix (14:56–15:17, rc 0);
  - **then it hung in the F-8-109 live check.** `kill -INT` hit the `ros2 run` wrapper, the filter
    survived, and `wait` blocked (F-8-123).

  No C-090 was written. The host shut down cleanly on 2026-11-30 11:57; container `franka_ros2` exited
  137 and was not removed.
- **2026-12-01, at the user's request.**
  1. **Read-only audit** of the whole CBF-reactivity / state-governor campaign (plan file of this
     session; summary in the user report).
  2. **Preservation (G1).** Every non-hidden `/home/user` directory of the stopped container (61; about
     36 GB) was copied with `docker cp` to `~/franka_baseline_evidence/container_preserve_20261201/`. The
     Stage 5x raw data went to `sg_stage5x_20261126/container_raw_20261201/`. SHA-256 of all 27 650 + 5 181
     files is identical to hashes computed inside the restarted container. Manifests:
     `SHA256SUMS.txt` ca3c91f3…, 887d081a…; README in each.
  3. **Preliminary DIAG visual comparison** (not Stage 6; n = 1). A = original QP, governor ON. B = P2 +
     P4 + PIECE, governor OFF. Static, moving and static+moving scenarios; real depth, seed 0, 100 Hz,
     RTF 0.3, GUI. Evidence: `cbf_reactivity/viz_p24piece_20261201/` (README, videos, metrics, runs,
     SHA256SUMS).
     - **All three B runs are rate-invalid** (66–80 Hz); all three A runs are valid (F-8-128).
     - H2 phase start never started in this configuration, so the legacy start was used (F-8-127).
  4. **Build-4 gates** (`sg_stage5x_20261126/scripts/gates_build4_20261201.sh`; README §7):
     - default path build 4 ≡ build 2 up to OSQP non-determinism (F-8-124);
     - pytest 1524/36/9, i.e. the 35 known failures + F-8-125, a test-stub defect whose fix is proposed,
       not applied; 209/0;
     - F-8-109 default path PASS (F-8-123).
  5. **Documentation.**
     - Stage 5x README §5–§8.
     - Stage 5 README §5.3(5) and the "Governor removal" paragraph carry dated supersession notes.
     - Findings F-8-121…F-8-128 added (253 in ch. 16).
     - `B_equation_index.md` regenerated (line numbers only).
- **State.**
  - Code unchanged: working tree = build 4 (`working_tree_build4.patch`).
  - Every production default unchanged; nothing committed; `humble-mattia` untouched; nothing on the
    robot; Stage 6 not started.
  - Container `franka_ros2` running; install = build 4 = source.
- **Exact next action.** Detailed computational profiling of P2+P4+PIECE (user request, 2026-12-01),
  evidence `cbf_reactivity/profiling_p24piece_20261201/`. Then report the bottlenecks and propose
  mathematically equivalent optimisations, and STOP. No Stage 6, no new avoidance mechanism, no default
  change.

## C-091 — 2026-12-01 — Computational profiling of P2 + P4 + PIECE complete; equivalent optimisations proposed; STOP

- **Done (user request of 2026-12-01).** Four-layer profiling. Evidence:
  `~/franka_baseline_evidence/cbf_reactivity/profiling_p24piece_20261201/` (README, `tables/`, `out/`, `scripts/`,
  `logs/batch.log`, `SHA256SUMS.txt` 275 files). Container mirror: `/home/user/prof_20261201/`.
  - L1 offline intrinsic: production class, about 60 wrapped functions, OSQP C timers, cProfile. 4 cells × 9 configurations
    plus repeats.
  - L1 witness: stage-A certificate frequency.
  - L2: production node + executor + DDS bag replay, multi/single × 1.0/0.3 × 2 repeats, 32 runs.
  - L3: tick-matched in-situ exec of the six viz runs.
  - Batch strictly sequential; 92 runs, all rc 0.
- **Results (Runtime unless marked).** Findings F-8-129…F-8-135 (260 in ch. 16):
  - B's rate failure is the same ≈ 27× in-situ wall inflation as A applied to 1.4–2.0× more intrinsic work; the 33 ms budget
    saturates (F-8-129).
  - The multi-threaded executor waits 34–62 % of each tick and sometimes collapses; single: 0 % wait, 100 Hz (F-8-130).
  - P2 is the whole tick increase; P4 ≈ 0; PIECE doubles the T3 rebuild through repeated Pinocchio frame queries. The DIAG
    rebuild is per-obstacle-row Python in both arms (F-8-131).
  - The ADMM iteration tail of stage A drives B's p99 (F-8-132).
  - The P2 capacity never shrinks (DIAG R = 128) (F-8-133).
  - Stage A is certifiably zero on 33–73 % of solves; its inexactness loosened stage B on 5–96 solves per cell (F-8-134).
  - Eleven equivalent optimisations ranked (F-8-135, Inferred benefits).
- **State.**
  - Code, configuration and every default unchanged; nothing committed; `humble-mattia` untouched; nothing on the robot;
    Stage 6 not started.
  - Stage 5 README annotated (F-8-112 superseded note).
  - `check_docs.py` 14/14 PASS. `check_state.py` REVIEW (source changed since the baseline, as before).
  - Container `franka_ros2` running, idle.
- **Exact next action.** Wait for the user. Candidate steps, each needing its own approval:
  - O1 measurement (B with `executor_mode=single` in Gazebo, rate gate only);
  - low-complexity exact optimisations O7, O8, O9, O2 as a refactoring step with an offline equivalence check;
  - in-situ thread-CPU measurement (L4).

  STOP.

## C-092 — 2026-12-01 — (interim) User message of 2026-12-01 (four steps): O1 Gazebo batch running; compute_opts implemented and unit-tested

- **Request (four steps).**
  1. O1 in Gazebo, A and B.
  2. Implement and validate O2, O3, O5, O6, O7, O8 and O9 with independent regressions; formulation, constraints and
     tolerances preserved.
  3. DIAG static, moving and combined with real depth, 100 Hz validity and comparable obstacle timing and phase.
  4. Read-only audit of the tangential mechanisms in view of an adaptive circulation inequality, which is not to be
     implemented.

  No production defaults, no `humble-mattia`, no push, no Stage 6, no robot. STOP for feedback.
- **Harness fix (F-8-127 Runtime).** In the furnished scene the H2 phase qualifier (track error < 0.02 m) never passed:
  the error reaches 3–4 cm periodically. Fix: new launch argument `start_track_err_max` (default 0.02 = unchanged) in
  `gz_cbf_stack.launch.py`, forwarded only in phase mode. Test `test_phase_start_tolerance_arg.py`; 73 launch-argument
  tests pass. The O1 cells use 0.05 = the qualifier's hard-reset threshold.
- **O1 batch.** 24 cells, 3 scenarios × A/B × multi/single × seeds 0/1, headless, RTF 0.3, phase start, real depth,
  `cbf_timing_diag`. Evidence `~/franka_baseline_evidence/cbf_reactivity/o1_executor_20261201/` (container
  `/home/user/o1_20261201/`). Started 12:59, running.
- **compute_opts (opt-in, default '', uncommitted on `experiment/cbf-reactivity`).**
  - New `utils/compute_opts.py`.
  - o2/o3/o8 in `cbf_qp_rows.py`; o7 `tangential_bias_vec`; o6 frame cache in `kinematics.py`; o5 fast lateral search +
    exact median.
  - o9 publication order and log throttle in the node.
  - YAML, spec and launch allow-list.
  - Unit tests `test/test_compute_opts.py` 797 passed.
  - Record: `refactoring/R3_COMPUTE_OPTIMISATIONS.md`. Not yet rebuilt into the install: the build waits for the end of
    the batch.
- **Step-4 audit drafted.** `TANGENTIAL_MECHANISMS_AUDIT.md`. First runtime evidence: the tangential bias is active on
  91–99 % of logged ticks and capped at p95, mostly driven by the self-collision row `link5/hand`.
- **Exact next action.**
  1. When "batch done": `o1_metrics.sh` and `o1_table.py`.
  2. Rebuild.
  3. `reg_batch.sh` and `prof_cum.sh` (container, sequential).
  4. Step-3 batch with `compute_opts=all`.

## C-093 — 2026-12-01 — User message of 2026-12-01: steps 1–4 complete; STOP for feedback

- **Step 1: O1.**
  - Evidence `~/franka_baseline_evidence/cbf_reactivity/o1_executor_20261201/` (README, SHA256SUMS 1509 files,
    raw cells preserved on the host).
  - 24/24 valid at 98–100 Hz, headless; the F-8-128 rate failure was GUI load (F-8-137).
  - Single gives fresher state and fewer deadline misses.
  - Clearance single − multi: −5.9 mm mean, 9/12 pairs negative, moving B −17/−34 mm. Same direction as R2's
    F-8-61, not significant, no safety event (F-8-138).
- **Step 2: compute_opts.**
  - Record `refactoring/R3_COMPUTE_OPTIMISATIONS.md`; evidence `compute_opts_20261201/` (SHA256SUMS 440 files).
  - The first spec rejected `''` (F-8-136). Caught by the replay before any Gazebo use; fixed with a spec-path test.
  - Regression (F-8-139):
    - rows bit-identical for all;
    - o5/o6/o9 output bit-identical;
    - o2/o3/o7/o8/all within the class of a 1-ulp target perturbation; T3 differences sit at moved stage-A
      max-iteration fallbacks;
    - perturbed fallback rate OFF 1.3, o2 0.5, o3 1.0, all 0.4;
    - OSQP `update` with identical values perturbs ≈ 1e-16, so the o8 label was corrected.
  - Cost (F-8-140): B tick −32…−39 %, CPU ≈ shipped A; o6 ≈ 0.
  - pytest: `franka_experiments` 2322/36/9 (the same 36 as build 4); `franka_simulation_experiments` 211/0.
- **Step 3.**
  - Evidence `opt_diag_20261201/` (SHA256SUMS 754 files).
  - `compute_opts=all`, multi, A and B × 3 scenarios × 2 seeds: 12/12 valid, the same birth phase (s mod 1 = 0.42).
  - Against O1 multi: B deadline misses 28–112 → 1–13, exec p99 41–58 → 30–39 ms; safety and tracking unchanged
    (F-8-145).
- **Step 4.**
  - `TANGENTIAL_MECHANISMS_AUDIT.md` (read-only, nothing implemented); runtime evidence in
    `tangential_audit_20261201/`.
  - The tangential bias is SC-driven and always on (F-8-141).
  - Go-around is ON on hardware with no simulation evidence (F-8-142).
  - Combined-scenario stall with 0 livelock escapes (F-8-143).
  - No mechanism is a constraint; symmetric dead zone (F-8-144).
  - Design inputs for the circulation inequality: §9; open question Q-8-8.
- **State.**
  - Defaults unchanged (`compute_opts: ''`, `start_track_err_max` default 0.02).
  - Nothing committed or pushed; `humble-mattia` untouched; nothing on the robot; Stage 6 not started.
  - Container running and idle, no orphan processes; install = source.
  - 270 findings in ch. 16.
- **Exact next action.** Wait for the user's feedback (Q-8-8; commit decision; executor evidence). STOP.

## C-094 — 2026-12-01 — Consolidation: test fix, default-path gate, commits, push; STOP

**Request.** User message of 2026-12-01:
1. Fix F-8-125.
2. Run the default-path regression against build 4 and rerun the suites.
3. If there are no new regressions, make two commits: G1–G5 code, configuration and tests, then G6 documentation.
4. Keep every switch and default.
5. Push `experiment/cbf-reactivity` to origin.
6. Report hashes, tests and final status.

No change to `humble-mattia`; no evidence, caches or temporary files committed. "Wei" = Shiqing Wei et al. (convex
primitives, DiffOpt-based HOCBF), §VII-B circulation inequality: recorded in the audit §9 and Q-8-8. Not implemented.

**Done.**
- **F-8-125 fixed.** `test_stage5x_stamped_check.py` stand-in logger list renamed `infos`. The file is byte-identical
  to the verified copy.
- **Default-path gate (F-8-146), bit-identical to build 4.**
  - 26/28 pairs identical; the 2 exceptions are build 4's own run-to-run outlier.
  - Same-build repeats 7/7 identical.
  - Evidence: `~/franka_baseline_evidence/cbf_reactivity/compute_opts_20261201/default_eq_b4/` (README; manifest
    refreshed).
- **pytest.** `franka_experiments` 2323 passed / 35 failed / 9 skipped: the pre-existing known set, no new failure.
  `franka_simulation_experiments` 211/0.
- **Commits** (user authorship only, no co-author trailer):
  - `18a034f`: code, configuration and tests (30 files);
  - then the docs commit (this entry).
- **Push.** `experiment/cbf-reactivity` → `origin` (new remote branch).

**State.**
- Defaults unchanged.
- `humble-mattia` = `origin/humble-mattia` = `34d8daa`, untouched; stashes untouched.
- Nothing on the robot; Stage 6 and circulation not started.

**Exact next action.** Wait for the user.

## C-095 — 2026-12-01 — Visual A vs B, combined scenario, rendered after the headless runs; STOP

- **Request.** User message of 2026-12-01: a visual simulation of the static + moving obstacle scenario in DIAG with
  real depth. A = default CBF with the governor ON; B = P2 + P4 + PIECE with the governor OFF. Both with the phase
  governor and zone fade OFF, compute_opts=all, multi executor, 100 Hz, the same seed, timing and phase, ≥ 30 s,
  sequential runs. A synchronised side-by-side MP4 at 1x, rendered after the headless runs. No source, default or git
  change; no circulation; no robot.
- **Done.**
  - Two headless cells (O1/step-3 harness, unchanged) with Gazebo state recording added through a PATH wrapper
    (`ign`); both valid.
  - Rendering: log playback + GUI, a fixed camera, a 30 fps capture anchored at the moving ball's appearance (episode
    start), 900 frames per arm.
  - The static ball is drawn as a truth marker (F-8-147 note).
  - Video: `~/franka_baseline_evidence/cbf_reactivity/viz_opt_ab_20261201/videos/static_moving_A_vs_B_sync_1x.mp4`.
  - README and SHA256SUMS (184 files).
- **Findings.** F-8-147; 272 in ch. 16.
- **State.**
  - Code unchanged at `19c2e57`; these documentation edits are not committed.
  - `humble-mattia` untouched; nothing on the robot.
  - Container idle, with no Gazebo or playback processes.
- **Exact next action.** Wait for the user.

## C-096 — 2026-12-01 — R4 Wei circulation: Stages 0–4 done, Stage 5 running (mid-work checkpoint)

- **Request.** User message of 2026-12-01: implement Shiqing Wei et al.'s circulation (paper §VII-B, FR3 §VIII-A) as an
  opt-in literature baseline in the acceleration-level HOCBF, then validate it in stages 0–6, autonomously. No commit,
  push or merge; no default change; no robot; the authors' repository stays unchanged.
- **Records.**
  - Plan / math: `refactoring/R4_WEI_CIRCULATION.md`.
  - Log: `refactoring/R4_WEI_PROGRESS.md`.
  - Evidence: `~/franka_baseline_evidence/cbf_reactivity/wei_circulation_20261201/`.
- **Done.**
  - Stage 0 (analysis).
  - Stage 1: official eg1 and an independent Example 1 reproduced (F-8-148).
  - Stage 2/3: `utils/wei_circulation.py`, `_solve_wei`, 11 `wei_*` keys (default `off`), 19 tests (F-8-149).
  - Stage 4:
    - OFF path bit-identical on 42/42 replay comparisons;
    - pytest 2340/35/9 (the same 35) and 213/0;
    - offline cost: hard is infeasible on every active tick of the combined-scenario replay (F-8-150);
    - the YAML `off`→False trap (F-8-151).
- **Running.** The Stage 5 Gazebo batch, W01–W10 (Ds/Dh × 5 scenarios, seed 0, recorded).
- **State.**
  - Code: uncommitted R4 changes on top of `a8811ef`; defaults unchanged.
  - `humble-mattia` untouched; nothing on the robot.
- **Exact next action.**
  1. Score W01–W10 (`scripts/wei_metrics.sh`).
  2. Then Stage 6: arms A/B/C/Dh/Ds.

## C-097 — 2026-12-01 — R4 Wei circulation: Stages 0–6 complete; STOP

- **Request.** As C-096 (user message of 2026-12-01, autonomous through the full workflow).
- **Done since C-096.**
  - **Stage 5:** Dh/Ds × free / on-path / moving / multi / combined, seed 0. 10/10 valid at 100 Hz.
  - **Stage 6:**
    - A/B/C seed 0: 13/13 valid.
    - Paired pilot, seeds 1–2 × on-path / moving / combined × 5 arms: 30/30 valid. P04 was a start-up hang, retried
      as P04r1.
    - P09 near-miss investigated: a perception dropout; the circulation row was inert (F-8-153).
    - Ds jerk checked against the free scene: genuine, not solver noise.
    - On-path stall mechanism measured (F-8-154).
    - Multi-static spawn artefact found (F-8-152).
  - **Videos:** 4 synchronised 5-arm videos at 1x, rendered after the runs from Gazebo state logs. The anchors were
    validated against the visual ball appearance (≤ 0.7 frames).
  - **Docs:** R4 §7 (verdict, failure mechanism, limitations, commit proposal); findings F-8-148…F-8-154 in PROGRESS §4
    and ch. 16 (279 findings).
  - **Evidence:** README and SHA256SUMS (4194 files), all evidence copied from the container to the host.
- **Verdict (Runtime n = 3 + Derived).**
  - The published circulation does not remove our static on-path stall: that stall is not a boundary deadlock (φ
    median 78–96 mm, ‖q̇‖ ≈ 1 rad/s).
  - Hard mode is infeasible whenever active, so it behaves ≈ A.
  - Soft mode gives small extra progress in combined (3/3), costs a lap in moving (3/3), and roughly doubles to
    triples the jerk.
  - Go-around (C) dominates on progress.
- **State.**
  - Code: R4 changes uncommitted on `experiment/cbf-reactivity` (HEAD `a8811ef`); defaults unchanged (`wei_circulation:
    'off'`).
  - `humble-mattia` untouched; stashes untouched; nothing on the robot.
  - The authors' repository was not modified; their image was built locally and the working copy is in the evidence
    directory.
  - Container idle.
- **Exact next action.** Wait for the user: commit (proposal R4 §7.5), or further analysis.

## C-098 — 2026-12-02 — R5: E0 preserved; E1 running (mid-work checkpoint)

- **Request.** User message of 2026-12-02: preserve the E0 report, scripts and evidence; then E1, E2, E3
  sequentially with intermediate analysis; a small emulated-perception versus real-depth comparison; synchronized
  1x videos; STOP. d_safe = 0.10 m on truth, no tolerance; margin removal diagnostic and simulation-only; no source
  or default change, κ off, no E4–E7, no commit or push, no robot.
- **Done.**
  - E0 report filed as `refactoring/R5_E0_DECOMPOSITION.md`; findings F-8-155…F-8-164 in PROGRESS §4 and ch. 16
    (289 findings).
  - Evidence `~/franka_baseline_evidence/cbf_reactivity/r5_e0_decomposition_20261202/` (scripts, 290 replay files,
    results, README, SHA256SUMS). The saved scripts were re-run and reproduce the report's numbers.
  - E1–E3 harness written (`r5_e123_20261202/scripts/`); record `refactoring/R5_E123_EXPERIMENTS.md` (design).
  - E1 batch launched in Gazebo (14 cells, `REC=1`), 13:41.
- **State.** Repository: docs only (plus the pre-existing uncommitted R4 changes, untouched). No build. Container:
  E1 batch running.
- **Exact next action.** When E1 ends: metrics, replay analysis, E1 section; then E2 (gain 4.5 first).

## C-099 — 2026-12-02 — R6 TPPC v0 implemented; iteration 1 (on-path) run; STOP

- **Request.** The user stopped the R5 campaign. E1 kept L01/L02/L03/M01/M02r2: the phase governor does not fix the
  static stall. The user approved TPPC v0 and authorised source edits on `experiment/cbf-reactivity`: v0 only, one
  on-path simulation, video, STOP.
- **Done.** v0 implemented, default off, independently selectable; essential tests pass (known failure set); built;
  T01 run. Record: `refactoring/R6_TPPC_PROTOTYPE.md`.
- **Result (Runtime, n = 1).** 0 s below d_safe (min 0.129 m); 0.35 vs 0.17 laps; backward 7.4 vs 12.6 s; jerk p99
  195 vs 85; 100 Hz. No passage of the ball: the time-indexed reference runs ahead and the preview goal jumps.
- **State.** Source changes uncommitted (R4 plus R6); nothing committed or pushed; no robot; container idle.
- **Exact next action.** Wait for the user (proposed iteration 2: latch the exit goal relative to the obstacle while
  engaged, or progress-couple the reference).

## C-100 — 2026-12-02 — R6: record corrected; TPPC v0 moving-obstacle run (T02); STOP

- **Done.**
  - R6 record corrected: T01 passes behind the ball five times; the net-lap and x-retreat metrics are invalid for
    that motion.
  - T02 run with TPPC v0 unchanged on `pentagon_lateral_osc`, valid at 100 Hz, 0 s below 0.10 m (min 0.159 m vs M01
    0.140 m).
  - Fixed-camera video and truth-based behaviour analysis (`refactoring/R6_TPPC_PROTOTYPE.md`, iteration 2).
- **Result.** Both arms avoid the moving ball mainly by depth withdrawal (0.22–0.46 m). TPPC: larger clearance,
  full path coverage, one pass over the ball, unnecessary depth time 2.9 vs 3.2 s, jerk p99 148 vs 119.
- **State.** No source change since C-099; nothing committed; container idle.
- **Exact next action.** Wait for the user.

## C-101 — 2026-12-02 — R6 TPPC v1 (soft circulation row) implemented; T03 moving run; STOP

- **Done.**
  - v1 is opt-in (`tppc_qp_row: soft`, default off; v0 unchanged and independently selectable).
  - Lexicographic second QP with the R4 machinery, plus a normal guard against the joint-space coupling (κ ≠ 0).
  - Tests 11/11; known regression set; built.
  - T03 run (moving, seed 0).
  - Three-panel fixed-camera video. Record: `refactoring/R6_TPPC_PROTOTYPE.md`, iteration 3.
- **Result (n = 1).**
  - Safe: min 0.165 m, 99.9 Hz.
  - Row satisfied 71 %, relaxed 26 %, rejected 3 %.
  - The tangent mostly follows the task (cos +0.37), but before encounters it often points toward the base, and the
    row then lengthens the anticipatory pull-back.
  - One clean pass under the ball.
- **State.** Source uncommitted (R4 + R6 v0 + v1); harness arm `T1`; container idle.
- **Exact next action.** Wait for the user.

## C-102 — 2026-12-02 — R6 TPPC v2 (rollout policy selection) implemented; T04 moving run: d_safe VIOLATED; STOP

- **Done.**
  - v2 is opt-in (`tppc_policy: rollout`, needs v1); v0 and v1 are unchanged and selectable.
  - Tests 14/14; known regression set; built.
  - T04 run.
  - 2×2 fixed-camera video. Record: `refactoring/R6_TPPC_PROTOTYPE.md`, iteration 4.
- **Result.**
  - Truth min 0.064 m, 0.54 s below d_safe. Cause: a perception blind interval (no obstacle row, 6.21–6.44 s) in the
    configuration v2 chose (F-8-165).
  - Selector 25 ms mean wall clock (RTF 0.3); QP 96.7 Hz.
  - Low cost discrimination between policies. v2 not adopted.
- **State.** Source uncommitted (R4 + R6 v0/v1/v2); harness arm `T2`; T04 copied to the evidence directory; container
  idle.
- **Exact next action.** Wait for the user.

## C-103 — 2026-12-14 — TPPC v0 re-run on three scenarios; paper comparison (Liu et al., RA-L 2026); F-8-166

- **Done.** Three headless DIAG cells with TPPC v0 (arm `T`, seed 0, 30 s, real depth, go-around off), no source
  change, plus one fixed-camera video each. Evidence: `~/franka_baseline_evidence/cbf_reactivity/tppc_v0_3scen_20261214/`.
- **Result (Runtime, n = 1 each).** All valid at about 100 Hz, 0 s below d_safe, no contact.

  | Cell | Scenario | Truth min gap | Within 5 cm of the path | Jerk p99 |
  |---|---|---|---|---|
  | S01 | `pentagon_on_path` | 0.130 m | 18 % | 170 |
  | S02 | `pentagon_lateral_osc` | 0.143 m | 35 % | 137 |
  | S03 | `pentagon_multi_mixed` (first TPPC run) | 0.125 m | 27 % | 168 |

  S01 passes behind the ball 5 times, S03 3 times (plus one shortcut through the circle centre). S01 and S02 agree
  with T01 and T02. S02's live-parameter probe timed out; TPPC is confirmed active by its 590 `tppc=` log lines.
- **Finding.** F-8-166: obstacle-memory rows (off by default) omit ḣ's obstacle and erosion terms.
- **State.** R4/R5/R6 work committed on `experiment/cbf-reactivity` with this entry, not pushed.
- **Exact next action.** R7 (obstacle-aware reference), approved by the user on 2026-12-14, on its own branch
  `experiment/obstacle-aware-reference`.
