# TPPC final development and pre-experimental validation campaign: plan (fixed before results)

Request of 2026-12-19 ("TPPC — Final Development and Pre-Experimental Validation Campaign"). Simulation only.
Everything in §1–§9 was written, and the code changes of §3 and §4 were made and tested, **before any cell of this
campaign ran and before any new result was examined**. Later changes go to §11 with a date and a reason.

Labels: **V** verified (code or log read), **D** derived, **I** inferred, **U** unverified, **R** runtime (recorded).

## 1. Scope and the research reference

- **Method under study:** TPPC v3 (constraint-only circulation in the single safety QP), adopted as the final
  research reference. v0, v1, v2, v4 and v5 are preserved in code and evidence and are not developed further.
- **Architecture:** `REF_TPPC_NO_LINK_SPEED` (D-8-6, `refactoring/TPPC_REFERENCE_CONFIG.md` §00) unchanged:
  - obstacle, self-collision, joint-limit and singularity HOCBFs on, soft, prices 1000 / 20000 / 200 / 2000;
  - acceleration, velocity, firmware-envelope, position-braking and slew-rate bounds unchanged;
  - Link Speed Cap off (`link_speed_rows_enabled=false`);
  - d_safe 0.10 m; measured geometric term on; obstacle-acceleration term off;
  - state governor, retreat cap, PIECE, zone fade, go-around, lateral evasion, outrun, livelock escape, phase
    governor all off;
  - perception, nominal controller (pentagon commander), 100 Hz QP, RTF 0.3, scene diag, `episode_start legacy`.
- **Not changed:** any real-robot default, any safety gain or price, the perception pipeline, the nominal.
- **Not introduced:** MPC, a second QP, trajectory optimisation, planning, new safety constraints, new cost terms,
  a path-progress variable.

## 2. TPPC v3 as run (V: `hc_cell.py` of `tppc_unified_20261218`, V301 / V302r1 live parameter dumps)

- Filter parameters: `hocbf_geometric_term=measured;retreat_cap_enabled=false;link_speed_rows_enabled=false;`
  `tppc_formulation=row` (+ the diagnostic CSV and study-log paths).
- Stage-5 settings: `cbf_timing_diag=true;compute_opts=all;cbf_tangential_gain=0.0;tppc_enabled=true;`
  `publish_task_preview=true`.
- TPPC parameters (yaml defaults, live-verified): h_e = `tppc_engage_margin` 0.10 m, w rate 4 /s (code constant),
  r_o = `tppc_obstacle_radius` 0.05 m, k_c = `tppc_gain` 3.0 /s, v_c = `tppc_speed` 0.25 m/s, a_max =
  `tppc_max_accel` 2.5 m/s², `tppc_commit_margin` 0.05 m, `tppc_turn_tau` 0.3 s, ρ_c = `tppc_circ_rho` 100,
  preview K = 10 points over 1.5 s (commander), `tppc_preview_max_age_s` as shipped.
- Components needed to reproduce v3: `utils/tppc.py` (`predict_conflict`, `select_tangent`), `utils/tppc_qp.py`
  (`engage`, `circulation_terms`, `row_coeffs`, `augment_row`, `objective_row`), `cbf_safety_filter`
  (`_circ_init`, `_circ_step`, `_circ_qp`, `_circ_done`), `cbf_state_rows` (`tppc_geom`, `tppc_jd`), the commander's
  `publish_task_preview`, and the config keys above.

## 3. The only algorithmic addition: `tppc_activation` (opt-in, default = unchanged)

`utils/tppc_qp.engage(..., activation='predictive'|'reactive')`, key `tppc_activation` (config schema + yaml,
default `predictive`; refused with `tppc_formulation=bias`).

| | barrier fed to the smoothstep | everything else |
|---|---|---|
| **predictive** (v3 as before) | ĥ = min_k m_k − d_safe, m_k the predicted gap of the task preview carried to the CP, obstacle extrapolated at constant velocity (`predict_conflict`) | identical |
| **reactive** | h_now = d̂(t) − d_safe, d̂ = ‖p − o‖ − offset = the perceived surface gap of the TPPC control point now | identical |

w_target = smoothstep((h_e − h)/h_e), w ← clip(w + clip(w_target − w, ±4Δt), 0, 1), t̂ = 0 when w = 0. In both modes
`predict_conflict` still runs: r_goal, hence the tangent, the preview, the commit rule, the turn-rate blending, k_c,
v_c, a_max, ρ_c, the safety rows and the nominal are the same code with the same inputs. The **reactive** arm is
therefore "v3 with reactive activation", not a non-predictive circulation method (its tangent still uses the
preview).

Tests (`test/test_tppc_qp.py`, 5 new): predictive mode bit-identical to the pre-campaign call; reactive w equals the
rate-limited smoothstep of the current gap; reactive engages later on an approach; same tangent law; unknown mode
refused. Both h_pred and h_now are written to the tick diagnostics in both modes.

## 4. Configurations, scenarios and runs

**Configurations** (only TPPC differs; everything else = §1):

| id | name | TPPC keys |
|---|---|---|
| **A** | HOCBF-only | `tppc_enabled=false; tppc_study_shadow=true` (v0 computed and logged, never applied; QP target = nominal) |
| **R** | v3, reactive activation | `tppc_formulation=row; tppc_activation=reactive` |
| **P** | v3, predictive activation | `tppc_formulation=row` (= V3 of the unified campaign) |

**Scenarios** (seed 0, 30 s each; chosen before any result; none chosen because it favours TPPC):

| id | scenario | what it tests | new? |
|---|---|---|---|
| **S1** | `pentagon_on_path` | static ball (r 0.05) on the circle's −y point | existing |
| **M1** | `pentagon_lateral_osc` | ball (r 0.06) sweeping across the path, ±0.60 m, period 10 s, peak 0.377 m/s | existing |
| **M2** | `pentagon_lateral_osc_fast` | M1 with period 5 s: same line and birth, peak **0.754 m/s** (only the speed changes; 5 s and not 6 s so the swing does not lock to the 6 s task cycle) | new |
| **X1** | `pentagon_on_path_box` | static axis-aligned **box** 0.08 × 0.18 × 0.08 m (0.24 m long was tried first: it starts 8.6 mm inside d_safe at q0, so it was shortened before any run; 0.18 starts 0.115 m clear) at S1's place, lying across the path in the task plane: the in-plane ways round are blocked by its length, the two short ways round (in front of / behind the plane) are equally long; flat faces and edges | new |

The controller receives no ground truth (position, velocity, shape or trajectory) in any scenario: perception is
the real depth chain. The box needed sim-only support (`gz_world.box_model`, `truth_geometry.surface_gaps` with
half extents, `ground_truth_node` writing `obstacle_half_extents`, `scenario_catalog` carrying `shape`/`size`);
spheres are unchanged byte for byte.

**Run matrix** (12 cells, 8 new):

| | S1 | M1 | M2 | X1 |
|---|---|---|---|---|
| A | **reuse** B01 (unified) | **reuse** B02 (unified) | new | new |
| R | new | new | new | new |
| P | **reuse** V301 (unified) | **reuse** V302r1 (unified) | new | new |

Reuse is valid because (V, checked before the run and recorded in `analysis/reuse_check.json`): same filter and
stage-5 strings; the code changed since only by the opt-in `tppc_activation` (predictive path tested bit-identical)
and the sim-only box support (no effect on sphere scenes); same scenario, seed, duration, scene, RTF, perception.

**Validity** (unchanged from the earlier campaigns): QP ≥ 97 Hz over the episode, on AC power; runner `ok`; per-cell
runtime verification (live parameters incl. `tppc_activation`, no Link Speed Cap rows, QP target = nominal for A,
R, P). A technically invalid cell is rerun once; the invalid attempt is kept.

## 5. Revised evaluation criteria (side-neutral)

The earlier analyses counted a toward-base excursion > 0.15 m as "retreat" and required "toward-base excursion
≤ 5 cm" for genuine circumvention. **Both are removed.** Moving toward the base is a valid way round. The
toward-base (and away-from-base) excursion is kept as a descriptive quantity only.

**Encounter** (unchanged definition, `hc_metrics.py`): a contiguous threat window (truth gap to the arm < 0.25 m, or
the obstacle within 0.25 m of the circle and 0.40 m of the hand), ≥ 0.3 s, gaps < 1 s merged; **obstructing** if the
obstacle lies on the circle arc within ±45° of the hand's phase. For the box, "obstacle surface" distances use the
exact point-to-box distance; phases use the box centre.

Per obstructing encounter (`passage.py`, window [t0, t1 + 3 s]):

- **passed**: the hand's phase got past the obstacle's phase in the task direction and stayed past (enc_geometry's
  rule, which never looked at the side);
- **D_req** = obstacle half-thickness (r for a ball, the half side along the hand's escape is not known a priori,
  so the box's smallest half side, 0.04 m) + hand radius + d_safe: the smallest off-path distance any safe pass
  needs;
- **off_max**: the hand's largest distance from the circle in the window;
- **arc_skip**: forward arc left off-path that was not blocked by the obstacle's clearance band (enc_geometry);
- **rejoin**: time from t1 until the hand is back within 5 cm of the circle;
- **min_gap**: truth minimum gap of the whole arm in [t0, t1].

Classes (first match):

| class | condition |
|---|---|
| **unsafe** | min_gap < d_safe |
| **passage** | passed, off_max ≤ D_req + 0.10 m, arc_skip ≤ 45°, rejoined ≤ 3 s after t1 |
| **passage, large deviation** | passed, but off_max, arc_skip or rejoin exceeds the bound |
| **yield** | not passed, the obstacle left the hand's arc, off_max ≤ D_req + 0.10 m and rejoined ≤ 3 s (a moving obstacle let through: wait and resume) |
| **blocked** | not passed otherwise (stopped, turned back, or censored by the episode end) |

Successful passage = **passage**. The side (base side, far side, in plane) is recorded, never scored. The 0.10 m
deviation allowance and the 45° arc are the only new constants; they are set here, before any result, and applied
identically to every cell (old and new).

**Re-evaluation of earlier results:** the revised classes are computed from the existing logs of all 14 unified
cells (B, V0–V5 × S1, M1). No simulation is repeated for this.

## 6. Metrics (per cell; ground truth for evaluation only)

- **Safety:** min truth clearance (whole arm), time below d_safe, max and integrated violation, contacts (gap ≤ 0),
  min self-collision clearance, min σ, joint-limit margins, reflex verdict; perceived − truth clearance at the
  minimum.
- **Task:** geometric (contour) RMS and max of the hand to the circle; temporal tracking RMS (‖ee_actual −
  ee_desired‖); time within 5 cm; on-path forward progress ratio; coverage (10° sectors visited within 5 cm);
  on-path laps; rejoin time mean / max.
- **Passage:** the §5 classes and counts; side and excursions (descriptive).
- **Smoothness:** joint jerk of the command p50 / p99; requested vs executed acceleration.
- **TPPC:** engaged share (w > 0), activation duration per encounter, w; v_t vs v_c; demanded a_des vs achieved
  tangential acceleration; s_c; obstacle slack.
- **QP:** rate, solve time p50 / p99, failures, fallback ticks, rows, allocated / effective variables.

## 7. Investigations (existing evidence first, then the new cells)

1. **The M1 safety-distance violation of v3 (V302r1, 22.9 mm).** Per candidate cause, a test on the logs:
   perception error at the minimum (perceived − truth gap, per CP), occlusion (which CP and whether its perceived
   gap was missing or stale), tracked obstacle velocity vs truth, geometry update rate (perception frame age), the
   prediction (ĥ vs the later truth minimum), obstacle HOCBF slack (s_obs > 0 on the binding row), the circulation
   row's interaction (paired fixed-state solves with and without the row at the ticks before the minimum: does
   the row reduce the normal acceleration at the binding CP?), and commanded vs executed acceleration. A cause is
   "demonstrated" only when the log shows it; otherwise it is a hypothesis.
2. **Predictive activation:** per encounter, activation lead time (first w > 0 before the truth minimum), w at the
   minimum, stops, passage class, active duration after the encounter (w > 0 with no truth threat), compared P vs R.
3. **Coupling** κ = cᵀa / (‖c‖‖a‖), a = J_pᵀn̂, c = J_pᵀt̂, from the study logs of the engaged ticks: its
   distribution, and at a few representative ticks a fixed-state solve with the row on vs off reporting the change
   of the binding CP's normal acceleration aᵀΔq̈ and of the obstacle slack. No orthogonality constraint is added.

## 8. Interpretation and decision rules (before results)

- **Yardstick:** the only same-configuration repeats (REF cap on: S1 E0 vs P02; M1 E0 vs P04) differ by
  contour RMS 1.5 cm / 2.8 cm, within-5-cm 4.8 / 7.9 points, progress 0.03 / 0.10, min clearance 1.4 cm (M1). A
  difference inside it is "not distinguishable". For M2 the M1 yardstick is used, for X1 the S1 yardstick
  (assumption, no repeats exist). One seed supports no robustness claim.
- **Safety failure:** min truth clearance < 0.10 m, a contact, self-collision < 0.02 m, a joint-limit violation or a
  reflex trip; always reported with the perception error at the minimum.
- **"TPPC v3 has a measurable advantage over HOCBF-only"** only if P (or R) has more **passage** encounters than A
  in at least two scenarios, is not distinguishably worse on tracking in more than one, and has no safety failure
  that A does not also have (a violation coinciding with a demonstrated perception error is reported as such, not
  excused).
- **"Predictive activation has a measurable advantage over reactive"** only if P beats R beyond the yardstick on
  passage count or safety margin in at least two scenarios and is not worse in the others; otherwise "not shown".
- **Freeze rule:** v3 is recommended frozen unless §7 demonstrates an implementation bug, a mathematical
  inconsistency or a critical limitation. Any correction is **proposed, not implemented**, with its evidence, and
  must keep the single QP, add no heuristic, be lightweight and testable.
- **Hardware:** any unresolved safety-distance violation is listed as a deployment blocker with its conditions.

## 9. Literature review (method)

Primary sources only, checked online (publisher page, arXiv or author PDF): Gonçalves et al. (CBF with circulation
inequalities), Wei et al. (DiffOpt HOCBF for convex primitives, circulation §VII-B), Flacco et al. (depth space
collision avoidance), plus predictive / perception-based CBF and reactive manipulator avoidance works found by
targeted search. Each reference is listed with how it was verified; anything not accessible is reported as such.
No novelty is claimed beyond what the comparison supports.

## 10. Deliverables

Campaign folder `docs/framework_study/campaigns/tppc_final_20261219/`:
`TPPC_FINAL_RESEARCH_REPORT.md`, `TPPC_FINAL_EXECUTIVE_SUMMARY.md`, `TPPC_REAL_ROBOT_EXPERIMENTAL_PROTOCOL.md`,
`TPPC_PAPER_OUTLINE.md`, `analysis/` (tables, CSV, plots), `metrics/`, `manifests/`, `code_changes.patch`,
`CAMPAIGN_PROGRESS.md`, `EXPERIMENT_MATRIX.csv`, `CHECKPOINT.json`. Videos: one synchronised three-panel
(A | R | P) video per scenario, full length and a short slow clip, in
`~/franka_baseline_evidence/cbf_reactivity/tppc_final_20261219/videos/`. Progress files: PROGRESS.md (findings,
§0), CHECKPOINTS.md, `refactoring/TPPC_REFERENCE_CONFIG.md`, `refactoring/TPPC_CURRENT_STATUS_AND_FORMULATION.md`.

## 11. Changes after the start

1. **2026-12-19, before any new cell ran; found while re-scoring the 14 unified cells (§5 re-evaluation).** The
   "obstacle left" condition of the **yield** class was "at t1 the obstacle is no longer within its clearance band
   of the hand's arc ±45°". On S1 (a static ball) it fired whenever the hand had turned back, so HOCBF-only's
   turn-backs were scored as yields. A static obstacle cannot leave. New rule: the obstacle moved > 5 cm during the
   encounter **and** at t1 its surface is at least hand radius + d_safe from the whole circle. This is a correction of
   the rule's intent (a moving obstacle let through), not a new threshold; it applies to every cell.
2. **2026-12-19, before any new cell ran.** `passage.py` wrote the `censored` flag as a numpy bool, which `json`
   cannot serialise, so two cells failed to score. Fixed by casting to `bool`. Classes are unchanged (checked against
   `analysis/reeval/`).
3. **2026-12-19, before any new cell ran: analysis scripts added for plan §7.** They are diagnostics, not metrics of
   the §8 decision rules:
   - `violation_probe.py` and `occlusion_check.py` (§7.1);
   - `activation_analysis.py` (§7.2; the lead time is measured from the start of the continuous w ≥ 0.5 run that
     holds at the encounter's truth minimum);
   - `kappa_analysis.py` (§7.3);
   - `final_tables.py`, `final_plots.py` (reporting).

   The render scripts gained a box marker for X1, and `make_videos.py` was adapted to A/R/P and four scenarios. The
   panel summary uses the side-neutral classes.
4. **2026-12-19, after the 8 new cells ran; a setup error, not a result.**
   - **The error:** the campaign's container `scripts/` lacked the `bin/ign` wrapper, which adds Gazebo state
     recording (`--record-path`) to the headless server when `VIZ_REC_DIR` is set. So the 8 new cells left no
     state log to render. The wrapper changes nothing else in the simulation, so their metrics are valid.
   - **The fix:** the 8 cells are rerun once with recording, as phase **V** (ids `RS1v` … `PX1v`), with the same
     configuration, seed and gate.
   - **Rule, fixed before any rerun result is seen:**
     - the first runs remain the cells of record for every table and every answer;
     - the reruns are used only for the three-panel videos and are annotated with their own numbers;
     - the report shows each rerun's key safety and passage figures next to the record, as an unplanned second
       sample, and does not merge it into the tables.
   - **Videos:** the A/P panels of S1 and M1 use the reused cells' existing renders, which are the cells of record.
