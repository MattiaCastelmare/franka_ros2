# R6 TPPC prototype log (Task-Preserving Predictive Circulation)

Approved by the user on 2026-12-02. Source edits are on `experiment/cbf-reactivity` (uncommitted; R4 changes
preserved). Rapid prototyping: one on-path cell per iteration, then the moving cell if promising. d_safe = 0.10 m;
no row, margin or box changed. Plan: `/home/mattia/.claude/plans/...` (sections 1–3 = formulation). Evidence:
`~/franka_baseline_evidence/cbf_reactivity/r5_e123_20261202/` (cells `container/cells`, videos `videos/`).

**v0 (implemented).** A predictive geometric direction-selection method, not yet the rollout method. Files:
- `utils/tppc.py` (new);
- filter STEP 3b'' + `_on_task_preview`;
- `cbf_state_rows.py`: `tppc_geom`, a new `ConstraintSnap` field;
- commander `publish_task_preview`;
- `config.py` spec and `fr3_control.yaml` (`tppc_enabled: false`);
- `gz_cbf_stack.launch.py`: `_STAGE5_KEYS` and a preview check;
- CBFDIAG `tppc=` field, printed only when enabled;
- tests: `test/test_tppc.py` (8 tests) and `test_stage5_launch_args.py` (commander key list).

Selection: `stage5_set:=…;tppc_enabled=true;publish_task_preview=true` with go-around off (enabling both raises).

**v1 note.** t̂ ⟂ n̂ in Cartesian space does **not** make Jpᵀt̂ ⟂ Jpᵀn̂ (their product is t̂ᵀJpJpᵀn̂). A QP
circulation row is therefore coupled to the barrier row in the QP metric, and v1 must not assume decoupling.

**Checks.**
- `franka_experiments` pytest: 2342 passed + 8 new, 36 failed, 9 skipped. 35 failures are the R4 known set; the 36th
  (`test_zone_task_fade_switch`) read the stale install and passes after the build.
- `franka_simulation_experiments`: 213 passed.
- Live parameters of the default cells: TPPC absent or off (L01). T01: `tppc_enabled` True, `enable_go_around`
  False, `d_safe` 0.1.

| Iter | Cell | Truth min gap | < 0.10 m | Net laps | Backward s | Retreat episodes / max | Jerk p50 / p99 | QP Hz | Behaviour |
|---|---|---|---|---|---|---|---|---|---|
| base | L01 C (go-around) | 0.139 m | 0 s | – | – | – | 5.3 / 85 | 100 | **0 passages**: never beyond 135° on the circle, stays in front of the ball (x 0.33–0.41 m), returns with the reference every cycle |
| 1 | T01 TPPC v0 | 0.129 m | 0 s | (net laps invalid, see below) | – | (x-retreat metric invalid, see below) | 8.9 / 195 | 100 | **Goes around the ball every cycle**: 5 passages behind it on the robot side (x ≈ 0.11–0.19 m vs ball 0.40 m), truth gap 0.130–0.158 m during the passes; rejoins the path (< 5 cm) 2.5–3 s later at 30–58° for 4 of 5 (the 5th is cut by the episode end), skipping about the 215°→30° arc through the circle interior (≤ 0.30 m off-path) because the time-indexed reference is a cycle ahead; within 5 cm of the path 23 % of the time; rougher |

> **Video retention (2026-12-20, C-130).** Kept: `r6_iter4` (contains every panel of iterations 2 and 3) and `r6_iter1_onpath_geometry.png`. The other videos named here were deleted; reasons and
> regeneration: [`TPPC_CLEANUP_SECOND_PASS.md`](../TPPC_CLEANUP_SECOND_PASS.md).

Iteration 1 outputs:
- `videos/r6_iter1_onpath_C_vs_TPPCv0_sync_1x.mp4`. The playback camera drifted in this session's renders; it is a
  rendering artefact, not robot motion.
- `videos/r6_iter1_onpath_geometry.png`: truth path, clearance, progress.

**Correction (2026-12-02, C-100).** The first version of this record said that T01 "never passes the ball". That
was wrong. It rested on two invalid measures:
- a projection of the path onto the task plane, which hides the out-of-plane detour behind the ball;
- a net-lap metric that unwraps the angle around the circle centre. The shortcut back to the reference passes about
  2 cm from that centre, so the unwrap goes the wrong way; each pass-and-rejoin cycle read as "advance 0.35, then go
  back".

The x-retreat metric also counted the deliberate move behind the ball (x 0.40 → 0.11 m) as a "retreat".

Corrected metrics, from truth, using the hand control point:
- passages behind the obstacle;
- rejoin time and angle;
- skipped arc;
- time within 5 cm of the path;
- truth gap during each pass.

Initial values of the corrected row, superseded by the correction: 0.35 vs 0.17 net laps; 7.4 vs 12.6 s backward;
7 retreat episodes, max 0.278 m.

## Iteration 2: TPPC v0 unchanged, moving obstacle (`pentagon_lateral_osc`, seed 0)

T02 against the matched baseline M01 (C go-around). Metrics come from truth via `r6_behaviour.py`, with no angle
unwrap. Definitions:
- **Off-path:** the hand's 3D distance from the nominal circle.
- **Depth:** the distance toward the base.
- **Threat:** truth gap to the ball < 0.25 m, or the ball within 0.25 m of the path and within 0.40 m of the hand.
- **Rejoin:** up to 3 s after a threat.
- **Unnecessary:** any other off-path or depth time above 5 cm.

| | M01 C | T02 TPPC v0 |
|---|---|---|
| Truth min gap / below 0.10 m / contact | 0.140 m / 0 s / no | 0.159 m / 0 s / no |
| QP rate | 100 Hz | 100 Hz |
| Jerk p50 / p99 | 6.3 / 119 | 10.4 / 148 |
| On path (< 5 cm) / path coverage (10° sectors) | 35 % / 97 % | 36 % / 100 % |
| Off-path s: threat / rejoin / unnecessary | 9.3 / 4.5 / 5.6 | 10.2 / 3.8 / 5.0 |
| Depth > 5 cm s: threat / rejoin / unnecessary | 9.3 / 4.3 / 3.2 | 10.1 / 3.7 / 2.9 |
| Max unnecessary depth | 0.37 m | 0.37 m |
| Encounters (gap < 0.25 m): min gap; max depth; rejoin | 0.18 / 0.16 / 0.14 m; 0.36 / 0.46 / 0.30 m; 1.4 / 4.0 / 0.9 s | 0.21 / 0.23 / 0.16 / 0.16 m; 0.34 / 0.40 / 0.32 / 0.22 m; 2.0 / 4.2 / 1.8 / 0 s |

**Reading (Runtime, n = 1).** Both avoid the moving ball mainly by **depth**: the hand moves 0.22–0.46 m toward the
base while the ball sweeps through. Where the two pass each other, the hand is 0.27–0.39 m behind the ball on the
base side in both arms.

TPPC goes over the ball once (t ≈ 15.4 s, arm raised) instead of staying low. It keeps a larger clearance and
skips no part of the path, but it does not reduce the depth withdrawal, and it is rougher.

This is consistent with E0 (P3/P4/P8): on the moving obstacle the withdrawal is produced by the QP's barrier rows
and margins, and an objective-level bias (v0) cannot remove it. TPPC engages (w > 0.5) on 47 % of the diagnostic
lines, and its side comes from the preview goal on 63 % of them.

Outputs:
- `videos/r6_iter2_moving_C_vs_TPPCv0_sync_1x.mp4`: fixed camera, `render_r6.sh` re-asserts the pose every
  1 s; frame difference on a textured region ≤ 0.5 grey levels;
- `analysis/r6_behaviour_*.json`.

## Iteration 3: TPPC v1 = v0 (unchanged) + soft circulation row; moving obstacle (T03)

**Implementation.** Opt-in `tppc_qp_row: soft` (default `'off'` = v0 exactly; `utils/tppc.py`'s v0 part is
byte-identical). Lexicographic, using the R4 machinery (`wei.soft_objective`, `wei.priority_ok`, `_wei_osqp`,
`_wei_accept`):
1. The unchanged baseline QP solves first.
2. A second QP adds:
   - the row t̂ᵀ(Jp q̈ + J̇p q̇) + s_c ≥ a_req, with a_req = w·clip(k_c(v_c − t̂ᵀ(v − v_o)), ±a_max) and t̂, w from v0;
   - every family slack capped at the baseline's (+1e-6);
   - the **normal guard** n̂ᵀJp q̈ ≥ n̂ᵀJp q̈_base.
3. The result is accepted only if solved and the caps and the guard hold; otherwise the baseline command stands.

Why the guard: the q̈ metric is the identity, and κ = t̂ᵀJpJpᵀn̂/(‖Jpᵀt̂‖‖Jpᵀn̂‖) ≠ 0. The correction satisfying the
row therefore also moves the CP along n̂; the guard keeps that coupling from reducing the normal acceleration below
the baseline's. Necessary retreat is never reduced.

Other changes:
- new snapshot field `tppc_jd` (J̇p q̇ of the closest row);
- CBFDIAG `tppc1=status/s_c/κ/cos(t̂, reference direction)/t̂_x/d/Δa_t`;
- launch keys `tppc_qp_row`, `tppc_row_rho`, `tppc_row_slack_tol` (they need `tppc_enabled`).

Tests: `test_tppc.py` 11/11. `franka_experiments`: 35 failed (the known set), 2351 passed. Sim: 213 passed.

| | M01 C | T02 v0 | T03 v1 |
|---|---|---|---|
| Truth min gap / below 0.10 m | 0.140 / 0 s | 0.159 / 0 s | **0.165 / 0 s** |
| QP rate | 100 | 100 | 99.9 Hz |
| Jerk p50 / p99 | 6.3 / 119 | 10.4 / 148 | 11.0 / 165 |
| On path / path coverage | 35 % / 97 % | 36 % / 100 % | 29 % / 97 % |
| Off-path s: threat / rejoin / unnecessary | 9.3 / 4.5 / 5.6 | 10.2 / 3.8 / 5.0 | 7.8 / 4.4 / 8.8 |
| Depth > 5 cm s: threat / rejoin / unnecessary | 9.3 / 4.3 / 3.2 | 10.1 / 3.7 / 2.9 | 7.5 / 4.1 / 5.5 |
| Encounters: min gap | 0.18 / 0.16 / 0.14 / 0.19 | 0.21 / 0.23 / 0.16 / 0.16 | 0.21 / 0.20 / 0.25 / 0.17 |
| Encounters: hand relative to ball at crossing (x, z) | (−0.35, −0.05) | (−0.27, −0.25), (−0.30, +0.15) | (−0.29, −0.24), (−0.34, +0.06), **(−0.09, −0.33)** |

**Row behaviour (episode CBFDIAG, 509 lines).**
- Active on 374 lines: satisfied on 265 (71 %), relaxed through s_c on 99 (26 %), priority-rejected on 10 (3 %).
- s_c: p50 0.001, p95 0.13, max 1.35 m/s².
- Added tangential acceleration: p50 0.07, p95 0.55 m/s².
- |κ|: p50 0.18, p95 0.59, so the coupling is real.
- Relaxations and rejections cluster in the encounters (t ≈ 4.5–6, 18, 22–26 s), where safety rows bind.

**Tangent vs task.**
- cos(t̂, reference direction): mean +0.37, positive on 77 % of the active lines.
- t̂ points toward the base (t̂_x < −0.5) on 19 % of the lines overall. In the pre-encounter windows where the hand
  withdraws while the ball is still ≥ 0.25 m away, it is 27–68 %.
- In those windows the row **enforces** a withdrawal-directed tangent: the anticipatory pull-back lasts longer
  (2.7–5.5 s vs 2.7–4.2 s for v0), and "unnecessary" depth time rises (5.5 vs 2.9 s). By the R6 metric
  "unnecessary" means gap ≥ 0.25 m; these windows are predictive engagements.
- In the last encounter v1 passes **under** the ball (0.33 m below, only 0.09 m behind it), instead of v0's or C's
  depth withdrawal.

Outputs:
- `videos/r6_iter3_moving_C_vs_TPPCv0_vs_TPPCv1_sync_1x.mp4`, fixed camera;
- `analysis/r6_behaviour_T03_moving_s0_T1.json`.

## Iteration 4: TPPC v2, multi-policy rollout selection (T04, moving, seed 0); **d_safe violated**

**Implementation.** Opt-in `tppc_policy: rollout` (default `'geometric'` = v0/v1; it needs `tppc_qp_row: soft`).
The v0 and v1 code in `utils/tppc.py` is byte-identical.
- **Candidates:** +t1, −t1, +t2, −t2, with t1 = P_n r_goal (else P_n of the task direction) and t2 = n̂ × t1.
- **Rollout:** every 0.1 s, H = 1.0 s, 10 steps. The joint state is integrated with q̈ = J⁺a. The Jacobian is frozen;
  the acceleration, velocity and position limits come from the filter. The obstacle uses v0's sphere model with its
  tracked velocity. The Cartesian command is the task PD + v0 reshaping along the projected candidate + a HOCBF
  response (γ = 4).
- **Cost:** progress (4), deviation (2), margin below +0.05 m (200), d_safe violation (50), pull-back toward the
  base axis (4), saturation (1), limits (10), Δq̈ (0.002).
- **Hysteresis:** 0.2 cost bonus, 0.4 s dwell, overridden when the held policy is predicted unsafe.
- The chosen direction drives v0's reshaping and the unchanged v1 row and guard.
- Inputs: perception rows, joint state, Jacobian, limits, preview. No ground truth.

Tests: `test_tppc.py` 14/14. `franka_experiments`: 35 failed (the known set), 2354 passed. Sim: 213 passed.

| | M01 C | T02 v0 | T03 v1 | T04 v2 |
|---|---|---|---|---|
| Truth min gap / below 0.10 m | 0.140 / 0 s | 0.159 / 0 s | 0.165 / 0 s | **0.064 / 0.54 s** |
| QP rate | 100 | 100 | 99.9 | 96.7 Hz |
| Selector | – | – | – | 199 runs, 25 ms mean / 59 ms max (wall clock, RTF 0.3); 2.6 ms offline |
| Jerk p50 / p99 | 6.3 / 119 | 10.4 / 148 | 11.0 / 165 | 20.1 / 196 |
| On path / coverage | 35 % / 97 % | 36 % / 100 % | 29 % / 97 % | 21 % / 86 % |
| Depth > 5 cm s: threat / rejoin / unnecessary | 9.3 / 4.3 / 3.2 | 10.1 / 3.7 / 2.9 | 7.5 / 4.1 / 5.5 | 6.7 / 5.8 / 3.4 |

**Selected policies (episode, active lines).** +t1 118, −t2 98, +t2 83, −t1 66.
- 14 direction switches over the run. 19 label changes in the episode; labels can change while the direction does
  not, because t1 is re-derived each run.
- The cost spread across the four candidates was small: p10 0.03, p50 1.6. The rollouts often barely discriminate.
- cos(t̂, reference) +0.18 (71 % positive); t̂_x < −0.5 on 9 % of lines (v1: 19 %).
- Row: satisfied 150, relaxed 183, rejected 31, failed 1.

**Violation (F-8-165).** From t = 6.21 to 6.44 s perception had no obstacle row near the hand while the truth gap fell
0.111 → 0.075 m. The ball reappeared at 0.091 m, and the minimum was 0.064 m at 6.55 s. v2 had raised the hand toward
the ball's height (selections −t2 → +t1 → −t1 in 5.2–6.7 s); in that configuration perception lost the ball. The
safety rows never had the obstacle, so v1's guard and slack caps were not involved.

**Not adopted.** Before any v2 retest:
- check the perception blind interval;
- move the selector out of the QP thread, or make it cheaper (it costs ~3 % of the QP rate here).

Outputs:
- `videos/r6_iter4_moving_C_v0_v1_v2_sync_1x.mp4` (2×2, fixed camera);
- `analysis/r6_behaviour_T04_moving_s0_T2.json`.
