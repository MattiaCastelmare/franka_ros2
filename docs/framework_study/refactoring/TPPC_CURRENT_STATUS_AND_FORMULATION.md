# TPPC — Task-Preserving Predictive Circulation: current status, formulation, implementation and results

> **What this is.** A self-contained recovery report, written on 2026-12-03 by read-only inspection of:
> - the repository (`experiment/cbf-reactivity`, HEAD `a8811ef` plus the uncommitted working tree);
> - the persistent records (`docs/framework_study/PROGRESS.md`, `CHECKPOINTS.md` C-096…C-102,
>   `refactoring/R4_*`, `R5_*`, `R6_TPPC_PROTOTYPE.md`);
> - the experimental evidence under `~/franka_baseline_evidence/cbf_reactivity/`.
>
> No code, configuration or test was modified, no simulation or test was run, and nothing was committed.
>
> **Evidence labels** (project convention, `docs/framework_study/00_INDEX.md` §2):
>
> | Label | Meaning |
> |---|---|
> | **V** (Verified) | Read in the code or the data. |
> | **D** (Derived) | Follows mathematically from V. |
> | **R** (Runtime, recorded) | A number measured in a recorded run. |
> | **I** (Inferred) | Plausible, not checked. |
> | **U** (Unverified) | Not checked. |
>
> Every TPPC experiment is **n = 1** (seed 0, Gazebo, simulation only). Treat every comparison as descriptive.

> **Update 2026-12-19, later (campaign `tppc_final_20261219`, C-126 / C-127).**
> - **TPPC v3 is the final research method (D-8-7).**
> - **Read first:** `campaigns/tppc_final_20261219/TPPC_FINAL_EXECUTIVE_SUMMARY.md` and
>   `TPPC_FINAL_RESEARCH_REPORT.md`.
> - **Covered there:** reactive vs predictive activation; four scenarios, including a fast ball and a box;
>   side-neutral scoring; the perception causes of the violations; the hardware protocol.

> **Update 2026-12-19 (campaign `tppc_unified_20261218`, C-124 / C-125).** This report is superseded, as the main
> reference, by `campaigns/tppc_unified_20261218/TPPC_COMPLETE_MATHEMATICAL_AND_EXPERIMENTAL_REPORT.md`, which covers
> v0–v5. It is kept as the historical record of v0–v2. In short:
> - three new opt-in formulations exist (`tppc_formulation`):
>   - `row` = v3, constraint-only circulation in the single QP;
>   - `objective` = v4, objective-only;
>   - `row_task` = v5, v3 plus a task-aware tangent;
>   - the default `bias` = v0 is unchanged;
> - all were compared with B (HOCBF only) and with v0, v1 and v2 under `REF_TPPC_NO_LINK_SPEED` (D-8-6: the Link
>   Speed Cap off);
> - in-QP circulation keeps 74–94 % of its demand, against 22–36 % for v0's bias;
> - no version produced a task-preserving circumvention: all pass the static ball on the base side;
> - none beats B on task preservation (F-8-226…F-8-232).

---

## 1. Current status

> **Reference configuration for TPPC development (since 2026-12-16, D-8-4, C-116; supersedes D-8-3):**
> R10's REF_NO_GOV (cell G01): TPPC v0, HOCBF geometric term `measured`, no obstacle-acceleration term, no PIECE,
> **Retreat Cap off**, Link Speed Cap on, **State Governor off**.
> - TPPC is the only pre-QP nominal shaping; the QP owns safety and feasibility.
> - Specification, launch recipe (harness arm `REF`) and verification: `TPPC_REFERENCE_CONFIG.md`.
> - Full inventory of the running control problem: `TPPC_REF_ARCHITECTURE_AUDIT.md`.
> - Global and hardware defaults are unchanged.
>
> The sections below describe the state on 2026-12-03 and are kept as written.

### 1.1 Repository

| Item | Value |
|---|---|
| Repository | `franka_ros2` (ROS 2 Humble), packages `franka_experiments` and `franka_simulation_experiments` |
| Branch | `experiment/cbf-reactivity` (never merged into `humble-mattia`; R4/R6 not pushed) |
| HEAD | `a8811ef` "docs: visual A vs B in the combined scenario …" (C-095) |
| Uncommitted, modified | `config/fr3_control.yaml`, `nodes/cbf_safety_filter.py`, `nodes/pentagon_qddot_commander.py`, `utils/cbf_state_rows.py`, `utils/config.py`, `utils/logging_utils.py`, `launch/gz_cbf_stack.launch.py`, `test/test_stage5_launch_args.py`, plus docs (`PROGRESS.md`, `CHECKPOINTS.md`, ch. 16) |
| Uncommitted, new | `utils/tppc.py`, `utils/wei_circulation.py`, `test/test_tppc.py` (14 tests), `test/test_wei_circulation.py`, `franka_simulation_experiments/test/test_wei_launch_args.py`, `refactoring/R4_WEI_CIRCULATION.md`, `R4_WEI_PROGRESS.md`, `R5_E0_DECOMPOSITION.md`, `R5_E123_EXPERIMENTS.md`, `R6_TPPC_PROTOTYPE.md` |
| Defaults | Every new mechanism is **off** by default (V, `fr3_control.yaml`). The working tree contains R4 (Wei circulation) and R6 (TPPC v0/v1/v2) together. |
| Last tests recorded (C-102) | `test_tppc.py` 14/14. `franka_experiments`: 2354 passed, 35 failed. The 35 are the pre-existing known infrastructure set. `franka_simulation_experiments`: 213 passed (R, from R6). Not re-run for this report. |

### 1.2 Last completed checkpoint

**C-102 (2026-12-02):** TPPC v2 (rollout policy selection) was implemented and run once on the moving obstacle (T04).
- **d_safe was violated:** truth min gap 0.064 m, 0.54 s below 0.10 m (F-8-165).
- The cause is a perception blind interval (Inferred: self-mask or occlusion) in the raised-hand configuration that v2
  had chosen.
- v2 is **not adopted**. The recorded next action is "wait for the user".
- File modification times stop at 16:41 on 2026-12-02, so nothing changed after C-102.

### 1.3 Available algorithm versions

| Version | Switch (filter param unless noted) | Requires | Status |
|---|---|---|---|
| A: CBF only | `enable_go_around=false`, legacy mechanisms off | – | Reference arm. |
| C: go-around (shipped) | `enable_go_around: true` (yaml default) | – | Baseline. It stalls on-path and withdraws on the moving obstacle (E0). |
| Dh / Ds: Wei et al. circulation (R4) | `wei_circulation: hard` / `soft` | Family-slack formulation | Literature comparator. It does not fix our stall (§2.2). |
| **TPPC v0** | `tppc_enabled: true`, commander `publish_task_preview: true` | Go-around **off** (start-up error otherwise) | Best TPPC so far. Static: goes around the ball. Moving: safe. |
| **TPPC v1** | v0 + `tppc_qp_row: soft` | v0; Wei off | Safe on moving (largest clearance). Never run on the static case. |
| **TPPC v2** | v1 + `tppc_policy: rollout` | v1 | **Unsafe run (F-8-165); not adopted.** |

Per-run selection in Gazebo uses `stage5_set:=…;tppc_enabled=true;publish_task_preview=true[;tppc_qp_row=soft[;tppc_policy=rollout]]`
with go-around off (V, `gz_cbf_stack.launch.py::_stage5_params`).

### 1.4 Unfinished work

- **R5 E1–E3** (phase governor, go-around gain sweep, margin ablation) and the perception comparison: the record's
  sections are still "Pending" (`R5_E123_EXPERIMENTS.md`). The user stopped the campaign after E1's first cells
  (L01, L02, L03, M01, M02r2) and moved to TPPC.
- **TPPC v1 and v2 have no static on-path run.** v0 has one static run (T01) and one moving run (T02).
  *Update 2026-12-15:* v1 and v2 were run once each in the three scenarios (V01–V06, seed 0; F-8-178, F-8-179):
  v1 static 20 % on path, 0.132 m; v1 combined **0.089 m, 0.50 s below d_safe**; v2 static **0.017 m, 2.05 s below
  d_safe** (perception blind 1.2 s twice); v2 moving 11 %, combined 8 %. Videos v0 | v1 | v2:
  `~/franka_baseline_evidence/cbf_reactivity/r9_deformed_path_20261214/videos/tppc_v0_v1_v2/`.
- **No replication.** Each version has been run on seed 0 of one or two scenarios only.
- **The corrected T01 passage and rejoin metrics have no saved script.** They are recorded only in
  `R6_TPPC_PROTOTYPE.md`; the saved script `r6_behaviour.py` assumes a moving ball.
- **R4 commit proposal** (`R4_WEI_CIRCULATION.md` §7.5) and any R6 commit: not acted on; nothing is committed.

---

## 2. Algorithm evolution (chronological)

### 2.0 Background: the safety filter all versions sit in

A commander (`pentagon_qddot_commander`) tracks a time-indexed circle in the plane x = 0.40 m (centre (0.4, 0, 0.45),
r = 0.25; V, `r6_behaviour.py` header) and publishes a nominal joint acceleration q̈_nom. The filter
(`cbf_safety_filter`) then:
1. solves a QP at every tick, min ½‖q̈ − q̈_ref‖² + ½Σρ_g s_g², subject to the soft HOCBF obstacle and self-collision
   rows and hard joint and slew boxes (§3.1);
2. publishes q̈_safe to a torque controller.

The QP's minimum-norm correction acts along the barrier gradient aᵢ = n̂ᵢᵀJᵢ, i.e. **straight away** from the obstacle.
"Circulation" mechanisms try to add a sideways motion so the arm goes **around** rather than **back**.

### 2.1 Original go-around (`utils/go_around.py`, arm C)

- **Problem.** Measured in the DIAG scene, 72–98 % of the path deviation near an obstacle pointed along n̂: the arm
  backs off instead of sliding past (V, module docstring).
- **Idea.** At the closest obstacle control point (CP), add a Cartesian tangential push t̂ ⟂ n̂ to the QP **target**.
  No constraint is touched, so the push cannot loosen safety.
- **Implementation (V):**
  - Engagement w = smoothstep((h_e − h̄)/h_e) on the **current** barrier h̄, with h_e = 0.15 m.
  - Side t̂ chosen **once** at engagement from the instantaneous intent P_n(v + 0.3·J_p q̈_nom) (head-on: the
    fastest-moving tangent). It never flips: it only turns toward the intent (τ = 1 s) and is forgotten when
    h̄ > 1.5·h_e.
  - Push a_t = w·clip(3(0.25 − t̂ᵀv), ±2.5), mapped to joints by DLS, jerk-limited.
  - "Push cut": the inward task component n̂ᵀJ_p q̈_nom < 0 is removed whenever engaged.
- **What E0 found** (`R5_E0_DECOMPOSITION.md`, offline exact decomposition of 27 recorded cells, F-8-159…F-8-163):

  | Ref | Scenario | Finding | Label |
  |---|---|---|---|
  | **P1** | Static on-path | Along t̂: go-around bias +0.73, nominal −0.71, QP −0.015, net **+0.002 m/s²**. The task opposes the side on 98.5 % of engaged ticks. The stall is in the **objective**, not the barrier. | R* |
  | **P2** | Static on-path | The time-indexed reference runs ahead (lead > 1 rad on 42 % of ticks), which doubles the opposition (−1.13). | R* |
  | P4 | Static on-path | The side is always "up/outward" (5/5 engagements), while the reference later pulls around the other way. | R* |
  | **P3/P4** | Moving obstacle | The arm withdraws 0.26–0.35 m toward the base while the truth gap stays 0.22–0.28 m. The only −x source is the QP's obstacle rows, and about 60–67 % of that push is the dynamic margins (open-loop counterfactual). | R* + D |
  | **P7** | Moving obstacle | The push cut is task-blind: it cancels the pull back to the path plane. | R* |
  | **P8** | Moving obstacle | The QP cancels the go-around bias (−0.37 along t̂). | R* |

- **Worked:** some on-path progress relative to A (laps 0.158 vs 0.017, R4 Stage 6), but see the metric caveat in §5.4.
- **Did not work:** the R6 video analysis of L01 shows **0 passages**. The arm stays in front of the ball, never beyond
  135° on the circle, and returns with the reference every cycle (R, R6 iteration 1).

### 2.2 Wei et al. circulation (R4; literature comparator, not TPPC)

- **Problem.** Test whether a published circulation inequality (Shiqing Wei et al., §VII-B, DiffOpt HOCBF) removes our
  stall.
- **Implementation (V, `utils/wei_circulation.py`, `_solve_wei`):**
  - Fixed joint-pair direction c = [0, −a₃, a₂, −a₅, a₄, −a₇, a₆] on the smooth-min gradient a_φ.
  - Activation d(φ, ‖q̇‖) from the paper's exponential, after one length-scale conversion L = 0.045 m.
  - `hard` = an extra hard row; `soft` = **lexicographic two-solve**: the baseline first, then the row with its own
    slack, every family slack capped at the baseline's.
- **Result** (R, n = 3; F-8-150, F-8-154):
  - Reproduced in the authors' own setting.
  - In ours it does **not** fix the on-path stall. Wei targets a **boundary deadlock** (h ≈ 0, q̇ ≈ 0), but our stall is
    **motion without progress**: φ median 78–96 mm, ‖q̇‖ ≈ 1 rad/s. The activation φ < 0.9 mm is met on 0.2–1.6 % of
    ticks.
  - Hard mode is infeasible whenever active. Soft mode costs about a lap on moving and doubles to triples the jerk.
- **What TPPC inherited:** the soft lexicographic machinery (`wei.soft_objective`, `wei.priority_ok`, `_wei_osqp`,
  `_wei_accept`), and the lesson that the circulation **direction must be task-derived** and **engagement must be
  predictive**, not stall-triggered.

### 2.3 TPPC v0: predictive, task-consistent objective reshaping (iterations 1–2)

- **Problem addressed:** P1 (side versus task tie), P2 (late, reactive engagement) and P7 (task-blind cut).
  Approved 2026-12-02 (C-099).
- **Idea.** Use the **task's own future**. The commander publishes a preview of its reference; the filter:
  1. engages only if the **task** is predicted to come within d_safe + h_e of the obstacle within the preview horizon;
  2. picks the tangent that leads around the obstacle **toward the first clear preview point** (the exit goal);
  3. raises, never reduces, the task's own tangential push to a circulation demand relative to the obstacle;
  4. cuts the inward push only while **closing** and **near**.

  It still acts only on the QP target.
- **Changes versus go-around:**

  | Aspect | Go-around | TPPC v0 |
  |---|---|---|
  | Engagement signal | Current barrier h̄ | Predicted task clearance ĥ |
  | Side source | Instantaneous intent, fixed for the episode | Preview exit goal, re-evaluated every tick (τ = 0.3 s); frozen only below h_commit = 0.05 m |
  | Tangential term | Added on top of the task | max(task, demand): never opposes the task's own push |
  | Speed reference | Absolute speed | Speed relative to the obstacle (v − v_o) |
  | Inward cut | Whenever engaged | Only when closing and h̄ < h_cut |
  | Jerk limit | Push only | Push and cut together |

- **Results:**

  | Run | Outcome | Label |
  |---|---|---|
  | Static T01 | **Goes around the ball every cycle**: 5 passages behind it, on the robot side. Truth gap 0.130–0.158 m during the passes, min 0.129 m. Rejoins the path 2.5–3 s later. Rougher: jerk p99 195 vs 85. | R |
  | Moving T02 | Safe (0.159 m). Still withdraws by **depth**, about as much as C. One pass over the ball. Jerk p99 148 vs 119. | R |

- **Lesson (C-100 correction).** The first T01 write-up said "no passage". That was wrong because two metrics are
  invalid for a detour:
  - The projected net-lap unwrap mis-signs the shortcut back to the reference, which passes about 2 cm from the circle
    centre.
  - The x-retreat metric counts the deliberate move behind the ball as retreat.

  Both were replaced by truth-based passage, rejoin and threat metrics (§5.1).

### 2.4 TPPC v1: soft circulation row inside the QP (iteration 3)

- **Problem.** On the moving obstacle, an objective bias can be cancelled by the barrier rows (P8, E0). v0 did not reduce
  the depth withdrawal.
- **Idea.** Put circulation in the QP as a **soft row with lower priority than safety**, solved lexicographically as
  in R4. Add a **normal guard**, because t̂ ⟂ n̂ in Cartesian space does **not** make the joint rows orthogonal:
  - Their inner product is J_pᵀt̂ · J_pᵀn̂ = t̂ᵀJ_pJ_pᵀn̂ ≠ 0 (D).
  - So satisfying the row would also change the CP's normal acceleration.
  - The guard forbids that change from reducing the away-from-obstacle acceleration below the baseline's.
- **Implemented:** `circulation_row`, `soft_guarded_problem`, `_solve_tppc`, and the acceptance and statistics logic
  (§3.5). v0 code is byte-identical.
- **Result (T03, moving, R):**
  - Safe, with the largest clearance of all arms (0.165 m).
  - The row is active on 374 of 509 diagnostic lines: satisfied 71 %, relaxed 26 %, priority-rejected 3 %.
  - |κ| has p50 0.18 and p95 0.59: the coupling is real.
  - Before encounters, t̂ points **toward the base** on 27–68 % of lines, so the row **enforced** a longer anticipatory
    pull-back. "Unnecessary" depth time rose from 2.9 s to 5.5 s.
  - In the last encounter it passes cleanly **under** the ball (0.33 m below, 0.09 m behind).
  - Jerk p99 165.

### 2.5 TPPC v2: multi-policy rollout selection (iteration 4)

- **Problem.** v1's tangent (the exit goal projected on the tangent plane) is sometimes withdrawal-directed. One
  geometric candidate cannot weigh progress against clearance.
- **Idea.** Choose among four policies that span the tangent plane (±t1, ±t2) by short **numerical rollouts** of the
  arm and the obstacle. Score them with a cost on progress, deviation, margin, violation, pull-back, saturation, limits
  and smoothness. Add hysteresis, a dwell time and a safety override. The chosen direction then drives v0's reshaping
  and v1's row and guard.
- **Implemented:** `candidate_basis`, `_preview_interp`, `rollout_cost`, `select_policy`, `tppc_step_v2` (§3.6).
- **Result (T04, moving, R):**
  - **d_safe violated:** 0.064 m, 0.54 s below.
  - From 6.21 s to 6.44 s perception published **no obstacle row** near the hand while the truth gap fell from 0.111 m
    to 0.075 m. The ball reappeared at 0.091 m.
  - v2 had raised the hand toward the ball's height (policy sequence −t2 → +t1 → −t1). The safety rows never had the
    obstacle, so the v1 guard and caps were irrelevant (F-8-165).
  - Selector: 25 ms mean and 59 ms max wall clock at RTF 0.3 (2.6 ms offline). The QP rate fell to 96.7 Hz.
  - Cost spread between candidates: p10 0.03, p50 1.6. **The rollouts barely discriminate.**
  - 14 direction switches; jerk p99 196.
  - **Not adopted.**

---

## 3. Complete mathematical formulation (as implemented)

All quantities are at one QP tick, in the base frame, SI units. Code references are
`franka_experiments/franka_experiments/utils/tppc.py` unless stated otherwise.

### 3.1 Baseline safety QP (unchanged by every TPPC version)

Decision vector x = [q̈ ∈ ℝ⁷; s ∈ ℝ⁷ (family slacks: obs, sc, qlim, sing, cap, spd, ssb)]
(V, `R4_WEI_CIRCULATION.md` §2.1, from `cbf_state_rows.py` and `cbf_qp_assembly.py`).

```
min  ½‖q̈ − q̈_ref‖² + ½ Σ_g ρ_g s_g²            ρ_obs = 1000, ρ_sc = 20000
s.t. aᵢᵀ q̈ + s_g(i) ≥ −[ k1 (aᵢᵀq̇ − n̂ᵢᵀv_obs) + k0 h̄ᵢ + ċᵢ ]   (HOCBF row per control point; k0 = 25, k1 = 10.5 s⁻¹)
     q̈ ∈ [lb, ub]  (acceleration / velocity / position state box, then the slew box)   — hard
```

| Symbol | Meaning |
|---|---|
| aᵢ = n̂ᵢᵀJ_{p,i} [m/rad] | Row gradient. n̂ points from the obstacle surface point o to the CP (V, `cbf_state_rows.py` L2762: n̂ = (p_r − p_h)/‖·‖). |
| ċᵢ | Curvature / drift term (J̇q̇ part). |
| h̄ᵢ [m] | **h̄ = d − d_safe**, with a recovery smoothing (h may decrease immediately and increases with α-filtering), minus the active dynamic margins h_brake, h_unc, h_lat, h_rng, h_std, h_ev (V, L2839–3206). d is the perceived **surface** gap (capsule radius and pixel-dilation margin already removed upstream). |
| d_safe | 0.10 m (V, yaml). |
| Slacks | Safety rows are **soft** (family slack, obstacle slack effectively unbounded). The boxes are hard. Failure policy: brake. |

TPPC v0 and v2 only change q̈_ref. v1 adds a second, lexicographic solve. **No version changes a row, margin, box or
d_safe** (V).

### 3.2 Inputs

**Closest-obstacle geometry** (`ConstraintSnap.tppc_geom`, built in `ConstraintBuilder` at the snapshot rate, V):
`(h̄, J_p, n̂, label, p, o, v_o, offset)` of the obstacle row with the smallest h̄.

| Symbol | Meaning |
|---|---|
| p = `ob.pr` | The CP (on the link's segment axis). |
| o = `ob.ph` | The perceived obstacle closest point. |
| v_o = `ob.v_vec` | Tracked obstacle velocity (None → 0). |
| offset = d_ctr − d [m] | d_ctr = ‖p − o‖, so offset = capsule radius + dilation. Used so that predicted clearances are **surface gaps** comparable with d. |
| `tppc_jd` = J̇_p q̇ | Same row; used by v1. |

**Task preview** (commander, `publish_task_preview`, V), a `Float64MultiArray` on `/NS_1/task_preview`:
`[stamp, p_ee(3), K, τ_1..τ_K, P_1..P_K (3K)]`.
- P_k = p_ref(s + ṡ·τ_k), with τ_k = k·H/K, H = 1.5 s and K = 10. s and ṡ are the current path phase and phase rate.
- The preview is published every commander tick (100 Hz).
- In the filter it is treated as absent if it is older than 0.2 s (monotonic receipt time).

**Mapping the task to the CP** (rigid translation): g_k = p + (P_k − p_ee).

**Local sphere model** (direction only, never safety): centre c₀ = o − r_o n̂, r_o = 0.05 m; predicted centre
c(τ) = c₀ + v_o τ (constant velocity).

### 3.3 Predictive conflict and engagement (v0, v1, v2; `predict_conflict`)

For k = 1..K, with a₀ = p and a_k = g_k:

```
d_k   = ‖g_k − c(τ_k)‖
d_k  ← min(d_k, dist(c(τ_k), segment[a_{k-1}, g_k]))   if the closest point is interior (0 < s* < 1)
m_k   = d_k − r_o − offset                        predicted surface gap [m]
k*    = argmin_k m_k,     ĥ = m_{k*} − d_safe     predicted task clearance above d_safe [m]
k_e   = first k ≥ k* with m_k − d_safe > h_e   (else K)          exit index
r_goal = g_{k_e} − c(τ_{k_e})                     exit goal relative to the predicted obstacle centre
```

Notes:
- The segment check uses the obstacle position at τ_k only (D).
- With g = p, m equals the perceived surface gap d (D), so ĥ at τ ≈ 0 is d − d_safe. **ĥ excludes the dynamic margins
  that h̄ subtracts** (D, from §3.1).

**Engagement** (`tppc_step`), with h_e = `tppc_engage_margin` = 0.10 m:

```
w_target = smoothstep((h_e − ĥ)/h_e)        smoothstep(x) = x²(3 − 2x), x clipped to [0, 1]   (0 if no geometry or no preview)
w ← clip(w + clip(w_target − w, ±w_rate·dt), 0, 1)       w_rate = 4 s⁻¹, dt = QP period
```

So w = 1 when the task is predicted to touch d_safe, and w = 0 when its predicted clearance is ≥ h_e above d_safe.
A moving obstacle whose predicted path misses the task does not engage, even when it is close now (unit-tested).
w ≤ 0 resets the tangent.

### 3.4 Tangent selection (v0 and v1; `select_tangent`)

With P_n = I − n̂n̂ᵀ, the candidate u is the first available of:
1. **goal:** P_n r_goal / ‖·‖, if ‖P_n r_goal‖ > 0.02 ‖r_goal‖. On a sphere, the shortest path from the CP to the exit
   point lies in span{r₀, r_goal}, so this is its tangent at the CP (D).
2. **obstacle:** −P_n v_o / ‖·‖, if ‖P_n v_o‖ > 0.05 m/s (pass on the side the obstacle comes from).
3. **fast:** the first left singular vector of P_n J_p, projected and normalised, signed so that uᵀP_n v ≥ 0.

**Memory and commitment.** The held tangent t_p = P_n t_prev / ‖·‖ (re-projected as n̂ turns):
- Near contact (h̄ < h_commit = 0.05 m) with uᵀt_p ≤ 0, the held tangent is kept: **no flip near contact**.
- Otherwise t ← P_n((1 − β)t_p + βu)/‖·‖, with β = min(dt/τ_turn, 1) and τ_turn = 0.3 s.
- Derived property: since β < 0.5, an **exactly opposite** candidate never flips t; the tangent can only rotate through
  an orthogonal component. The planned "switch only if the score gain exceeds γ" rule was **not** implemented; this
  exponential blend is.

### 3.5 Nominal acceleration reshaping (v0, v1, v2)

At the CP: v = J_p q̇_cbf, a_task = J_p q̈_nom, v_rel = v − v_o.

```
v_t   = t̂ᵀ v_rel                                   tangential speed relative to the obstacle
a_t   = t̂ᵀ a_task                                  task's own tangential acceleration
a_c   = clip(k_c (v_c − v_t), −a_max, a_max)        circulation demand          k_c = 3 s⁻¹, v_c = 0.25 m/s, a_max = 2.5 m/s²
d_t   = w · (max(a_t, a_c) − a_t)                   ≥ 0: never reduces the task's own tangential push
a_n   = n̂ᵀ a_task
w_n   = w · smoothstep((h_cut − h̄)/h_cut)            h_cut = 0.10 m (uses the CURRENT h̄)
d_n   = −w_n a_n   if (a_n < 0 and n̂ᵀv_rel < 0)  else 0     inward push removed only near and while closing
raw   = J_pᵀ (J_pJ_pᵀ + λ²I)⁻¹ (d_t t̂ + d_n n̂)       DLS, λ = 0.05 m;   ‖raw‖ ≤ max_bias = 8 rad/s²
bias ← bias + clip_norm(raw − bias, max_jerk·dt)      max_jerk = 10 rad/s³
q̈_ref = q̈_nom(after governors) + bias
```

The binormal t̂ × n̂ component, the orientation and the null space are untouched.

**Heuristic, not a guarantee.** Because the bias only moves the QP target, it can never loosen a row (V, by
construction). It can only cost tracking.

### 3.6 Circulation inequality and the hierarchical QP (v1; `circulation_row`, `soft_guarded_problem`, `_solve_tppc`)

**Row.** Only when w > 0, t̂ exists and the geometry is finite:

```
a_req = w · clip(k_c (v_c − t̂ᵀ(v − v_o)), −a_max, a_max)        (obstacle acceleration taken as 0)
c     = J_pᵀ t̂ ∈ ℝ⁷,    d = a_req − t̂ᵀ(J̇_p q̇)
row:    cᵀq̈ + s_c ≥ d,  s_c ≥ 0,  price ½ρ_c s_c²,  ρ_c = 1000 (= ρ_obs)
κ     = cᵀa_n / (‖c‖‖a_n‖),  a_n = J_pᵀn̂        (joint-space coupling cosine, reported)
```

- When the CP already circulates faster than v_c, a_req < 0 and the row only limits tangential braking.
- Note that v1's a_req is the clipped demand, **not** v0's max(a_t, a_c) form. The plan's version clipped at
  [0, a_max]; the implemented one clips at [−a_max, a_max] (V).

**Lexicographic solve:**
1. Baseline: the unchanged `_solve` gives q̈_base and family slacks s*.
2. If the baseline is not FULL level, the status is `base_failed` and the baseline command stands.
3. Second QP: the same objective plus ½ρ_c s_c², over x = [q̈; s; s_c], with:
   - every baseline row and box;
   - 0 ≤ s_g ≤ s*_g + 1e-6 (**family slack caps**);
   - the circulation row;
   - the **normal guard** a_nᵀq̈ ≥ a_nᵀq̈_base (hard).
4. Accept only if the solve succeeded, `wei.priority_ok` holds (caps within the solver tolerance), and the guard holds
   within the solver tolerance. Otherwise the status is `failed` or `priority_reject` and the baseline command stands.
5. "Satisfied" means s_c ≤ max(1e-3, 0.01·max(d − cᵀq̈_base, 0)) (a quadratic penalty always leaves s_c > 0);
   otherwise "relaxed".

**What is guaranteed (D, from the construction):**
- No family slack exceeds its baseline value, so circulation cannot buy tangential motion with safety slack at the
  family level. This is **not a per-row guarantee** within a family.
- The CP's normal acceleration (closest row only) is never below the baseline's.
- With the fallback, the command is never worse than the baseline under this criterion.

**What is not guaranteed:**
- Forward invariance with respect to the **true** obstacle: everything relies on perceived rows (§3.9).
- Progress or circulation itself: the row is soft.

### 3.7 Multi-policy rollout (v2; `candidate_basis`, `rollout_cost`, `select_policy`, `tppc_step_v2`)

Engagement, reshaping and the bias limits are exactly v0's (same code path). Only t̂ is replaced.

**Candidates.**
- t1 = P_n r̂ / ‖·‖, where r̂ is the first usable of r_goal, d_task, ẑ, x̂ (usable: ‖P_n r̂‖ > 1e-3‖r̂‖).
- d_task = (G_K − G_0)/‖·‖ is the preview's net direction.
- t2 = n̂ × t1 / ‖·‖.
- Policies: {+t1, −t1, +t2, −t2}.

**Selector schedule.**
- Runs every `period` = 0.1 s while engaged (and immediately on engagement), **synchronously in the QP tick**.
- Between runs the held direction u is re-projected: t̂ = P_n u / ‖·‖.

**Reference for the rollout.**
- τ grid [0, τ_1..τ_K] and positions [g₀, g_1..g_K], with g₀ extrapolated back linearly from g_1 and g_2.
- Velocities by `np.gradient`.
- Linear interpolation in time.

**Rollout dynamics** (per candidate u; H = 1.0 s, N = 10, Δ = H/N = 0.1 s; explicit Euler). For k = 0..N−1,
t_s = kΔ:

```
p   = p₀ + J_p (q − q₀)          (Jacobian FROZEN at the current CP; first-order kinematics)
v   = J_p q̇
c   = c₀ + v_o t_s ;   r = p − c ;  n_k = r/‖r‖
h   = ‖r‖ − r_o − offset − d_safe ;   ḣ = n_kᵀ(v − v_o)
a   = K_p (g(t_s) − p) + K_d (v_g(t_s) − v)                         K_p = 25 s⁻², K_d = 10 s⁻¹ (task model)
u_k = P_{n_k} u / ‖·‖ ;  a += w (max(u_kᵀa, a_c(u_k)) − u_kᵀa) u_k     (v0 tangential rule, with the CURRENT w)
if n_kᵀa < 0 and ḣ < 0:  a −= w·smoothstep((h_cut − h)/h_cut)·(n_kᵀa) n_k       (v0 cut)
a_min = −2γḣ − γ²h, γ = 4 s⁻¹ ;  if n_kᵀa < a_min: a += (a_min − n_kᵀa) n_k     (predicted HOCBF response, double pole at −γ)
q̈   = DLS(J_p, a) ;  q̈_c = clip(q̈, lb, ub)         (static acceleration caps)
q̇  ← clip(q̇ + q̈_c Δ, ±q̇_max) ;  q ← q + q̇ Δ
h₁  = ‖p₀ + J_p(q − q₀) − c(t_s + Δ)‖ − r_o − offset − d_safe ;  h_min = min h₁
```

- The obstacle is v0's sphere with constant velocity. There is no perception model, no occlusion model, and no other
  rows (no self-collision, no other CPs).
- The HOCBF gain γ = 4 does **not** equal the filter's k0/k1 (25 / 10.5).

**Cost** (lower is better; weights `V2_W`, V):

| Term | Definition | Normalisation | Weight |
|---|---|---|---|
| progress | (p_N − p₀)ᵀ d_task [m] | – | **−4** |
| dev | mean_k ‖g(t_s) − p‖ [m] | /N | 2 |
| margin | mean_k max(0, 0.05 − h₁)² [m²] | /N | 200 |
| viol | max(0, −h_min) [m] | – | 50 |
| pull | max(0, ‖p₀,xy‖ − ‖p_N,xy‖) [m]: radial pull toward the base axis | – | 4 |
| sat | count of (q̈ clipped) + (q̇ clipped) | /(2N) | 1 |
| limit | count of steps with q outside [q_min, q_max] | /N | 10 |
| smooth | Σ ‖q̈_c,k − q̈_c,k−1‖ [rad/s²] | /N | 0.002 |

Total: J = −4·progress + 2·dev + 200·margin + 50·viol + 4·pull + 1·sat + 10·limit + 0.002·smooth.

**Selection with hysteresis** (`select_policy`; hysteresis 0.2, dwell 0.4 s):
- **First selection:** argmin J.
- **Otherwise:**
  1. The held policy k_h is the candidate most aligned with the held direction.
  2. Subtract 0.2 from J[k_h] and take k_best = argmin.
  3. If the held policy is predicted to violate (viol > 0) and some candidate does not, k_best = argmin of J over the
     non-violating candidates (**safety override**, ignores the dwell).
  4. Switch only if k_best ≠ k_h and (override, or ≥ 0.4 s since the last switch).

The chosen direction feeds v0's reshaping and v1's row (v2 requires v1).

**Status.** A heuristic predictive selector: no guarantee, and the model omits perception visibility (the cause of
F-8-165).

### 3.8 Parameters (yaml defaults, V)

| Parameter | Value | Unit | Role |
|---|---|---|---|
| `tppc_preview_max_age_s` | 0.2 | s | Preview staleness → treated as absent |
| `task_preview_horizon_s` / `_points` (commander) | 1.5 / 10 | s / – | H, K |
| `tppc_obstacle_radius` r_o | 0.05 | m | Sphere model (direction only) |
| `tppc_engage_margin` h_e | 0.10 | m | Engagement band on ĥ; exit threshold |
| `tppc_cut_margin` h_cut | 0.10 | m | Inward-cut band on h̄ |
| `tppc_commit_margin` h_commit | 0.05 | m | No-flip zone on h̄ |
| `tppc_gain` k_c | 3.0 | s⁻¹ | Tangential speed loop |
| `tppc_speed` v_c | 0.25 | m/s | Circulation speed, relative to the obstacle |
| `tppc_max_accel` a_max | 2.5 | m/s² | Demand clip |
| `tppc_max_bias` | 8.0 | rad/s² | Bias norm cap |
| `tppc_max_jerk` | 10.0 | rad/s³ | Bias rate limit |
| `tppc_damping` λ | 0.05 | m | DLS |
| `tppc_turn_tau` | 0.3 | s | Tangent blend |
| w_rate (code constant) | 4 | s⁻¹ | Engagement rate limit |
| `tppc_row_rho` ρ_c | 1000 | – | v1 row slack price |
| `tppc_row_slack_tol` | 1e-6 | – | v1 family cap tolerance |
| `tppc_v2_period_s` / `_horizon_s` / `_steps` | 0.1 / 1.0 / 10 | s / s / – | v2 selector |
| `tppc_v2_hysteresis` / `_dwell_s` | 0.2 / 0.4 | cost / s | v2 switching |
| `V2_KP`, `V2_KD`, `V2_GAMMA`, `V2_MARGIN` (code) | 25, 10, 4, 0.05 | s⁻², s⁻¹, s⁻¹, m | v2 rollout model |

None of these values was tuned: they were set once before the runs (R6 log).

### 3.9 Perception persistence, uncertainty and dropout handling

- **None is implemented in TPPC** (V).
  - The geometry is the closest **currently perceived** obstacle row of the last snapshot.
  - If no row exists, geom = None and w fades to 0.
  - The obstacle velocity is used as tracked, with no covariance.
- The baseline filter has its own uncertainty and latency margins (h_unc, h_lat, …) and an h recovery filter (§3.1).
  These are untouched, and they are **excluded** from ĥ.
- Known consequences:
  - F-8-157: perception is optimistic on the moving ball. perceived − truth < 0 on 28 % of near samples, p10 −2.7 cm,
    because the closest surface point is not visible.
  - F-8-153 (R4, Dh) and F-8-165 (v2): **dropouts** in which no obstacle row exists while the truth gap closes. During
    a dropout no TPPC version, nor the baseline QP, can act on the obstacle.
- **Not implemented:**
  - obstacle persistence or memory for TPPC;
  - visibility-aware bounds (E0 P5);
  - CPA-gated margins (P3/P4);
  - σ (manipulability) look-ahead (P9);
  - a progress-coupled reference (P2);
  - uniform commander clip scaling (P6).

### 3.10 Guarantees versus heuristics (summary)

| Claim | Status |
|---|---|
| v0/v2 cannot loosen any constraint (they move only the QP target) | **Guaranteed by construction** (V) |
| v1 never raises any family slack above the baseline's (+1e-6) and never reduces the closest CP's normal acceleration; otherwise the baseline command is used | **Guaranteed by construction, at family level and within the solver tolerance** (V, D) |
| Safety with respect to the true obstacle | **Not guaranteed**: it depends on perception rows, the soft obstacle slack and the dynamic margins. Dropouts break it (F-8-165). |
| The task-consistent side (exit-goal tangent) gives progress | Heuristic (geometric argument on a sphere; obstacle shape not modelled) |
| The predictive engagement avoids unnecessary withdrawal | Heuristic. Not shown: depth withdrawal unchanged (T02) or longer (T03). |
| The rollout picks the better policy | Heuristic. Weak discrimination observed (cost spread p50 1.6). |

---

## 4. Actual implementation (runtime pipeline)

```
Gazebo / depth camera ─► perception (DistanceEngine, real depth, DIAG scene) ─► /cbf/per_link_distances (MultiLinkDistance)
                                                                               │
commander pentagon_qddot_commander (100 Hz timer _tick)                        ▼
  p_ref(s), PD + feed-forward ─► /NS_1/qddot_nom                    cbf_safety_filter
  [opt-in] /NS_1/task_preview  ───────────────────────────────►     ├─ _update_constraints  (cbf_update_rate_hz = 50 Hz, group grp_perc)
                                                                     │     ConstraintBuilder ─► ConstraintSnap (A, h̄, …, tppc_geom, tppc_jd)
                                                                     └─ _qp_tick             (qp_rate_hz; 100 Hz in the harness, group grp_ctrl)
                                                                           STEP 2 nominal ─► STEP 3 rows/rhs ─► 3a/3a+ zone & state governor
                                                                           ─► 3b tangential bias ─► 3b' go-around  OR  3b'' TPPC (v0 / v2)
                                                                           ─► 3c–3e legacy evasions ─► STEP 4 hard box + slew
                                                                           ─► STEP 5 _solve | _solve_tppc (v1) | _solve_wei (R4)
                                                                           ─► STEP 6 /NS_1/qddot_safe ─► torque controller (Gazebo plant)
```

| Component | File / function | Role |
|---|---|---|
| Preview publisher | `nodes/pentagon_qddot_commander.py`, in `_tick` after p_d/v_d/a_d | Publishes P_k = `_path.position(s + ṡ_t τ_k)` on `/NS_1/task_preview` (depth 1). An assert checks that the cached `p_d` buffer is not corrupted. |
| Preview subscriber | `cbf_safety_filter._on_task_preview` (group `grp_io`) | `parse_preview`, then stores `(time.monotonic(), dict)` atomically |
| Geometry | `utils/cbf_state_rows.py::ConstraintBuilder` (L≈3365) | Keeps the min-h̄ obstacle row as `tppc_geom`, and J̇_p q̇ as `tppc_jd` |
| v0 / v2 bias | Filter STEP 3b'' → `tppc.tppc_step` or `tppc.tppc_step_v2` | Adds the bias to q̈_nom before STEP 3c |
| v1 row | Filter STEP 3b'' builds `circulation_row`; STEP 5 `_solve_tppc` | Second OSQP instance (`_wei_osqp`, warm-started, re-setup when the pattern changes) |
| Diagnostics | `logging_utils.format_cbf_diag` | CBFDIAG fields `tppc=w/ĥ/v_t/src`, `tppc1=status/s_c/κ/cos/t_x/d/Δa_t`, `tppc2=policy/costs`. Throttled `TPPCV1` and `TPPCV2` log lines. |
| Configuration | `utils/config.py` (`CBF_PARAM_SPEC`), `config/fr3_control.yaml` | Typed and range-checked |
| Launch | `franka_simulation_experiments/launch/gz_cbf_stack.launch.py` | `_STAGE5_KEYS` allow-list; `_stage5_params` rejects inconsistent combinations |

**Threads.**
- The filter uses three mutually exclusive callback groups: `grp_io` (subscriptions), `grp_perc` (snapshot rebuild) and
  `grp_ctrl` (QP tick), under the configurable executor (R1; default `multi`).
- TPPC v0, v1 and v2 all run **inside the QP tick**, including v2's selector (4 rollouts every 0.1 s). No separate
  thread exists (V).

**Independent selection** (V, start-up checks in the filter and the launch):

| Combination | Allowed? |
|---|---|
| go-around | Yes (shipped default) |
| v0 | Yes, with go-around off |
| v0 + v1 | Yes; Wei off |
| v0 + v1 + v2 | Yes |
| v2 without v1 | Rejected |
| v1 without v0 | Rejected |
| TPPC without the preview | Rejected by the launch |
| v1 or Wei with non-family slack or row normalisation | Rejected |
| Everything off | The default path. Not shown bit-identical for R6 by replay (I); R4's OFF path was (F-8-149). |

**Experimental harness** (outside the repository, `r5_e123_20261202/scripts/r5_cell.py`, `r5_batch.sh`):
- condition `full`, DIAG scene, real depth, QP 100 Hz, RTF 0.3, State Governor on, zone fade off, `compute_opts=all`;
- `episode_start:=phase`, 30 s episodes, legacy mechanisms off;
- arm T/T1/T2 = TPPC v0/v1/v2 with go-around off;
- live parameters read back into `cell_result.json`.

---

## 5. Experimental results

### 5.1 Metrics and their limitations

**Truth-based behaviour metrics** (`r6_behaviour.py`, moving scenario). They use the hand CP `fr3_link8#2` and the
nominal circle.

| Metric | Definition |
|---|---|
| off-path | 3D distance from the circle |
| depth | 0.40 − x (toward the base) |
| threat | truth gap < 0.25 m, or the ball within 0.25 m of the circle and within 0.40 m of the hand |
| rejoin | ≤ 3 s after a threat |
| unnecessary | any other time with off-path (or depth) > 5 cm |
| encounters | contiguous gap < 0.25 m: min gap, crossing position relative to the ball, max depth, rejoin time |
| coverage | 10° sectors visited within 5 cm |

**Limitations to keep in mind:**

| Metric | Limitation |
|---|---|
| **Net laps** (angle unwrap around the circle centre) | **Invalid for detours**: a shortcut through the circle interior mis-signs the unwrap. Do not use it to compare TPPC with C. The R4 laps for C/A/Ds are a different pipeline and are valid only for arms that stay near the circle. |
| **x-retreat** | **Invalid**: it counts the deliberate pass behind the ball as retreat. |
| **"Unnecessary"** (r6) | Counts **predictive** engagement before the threat window (gap ≥ 0.25 m) as unnecessary. For TPPC this mixes intended anticipation with real over-reaction. |
| **Jerk** | Commanded jerk p50/p99 from `cell_result.json`. |
| **Selector time** | Wall clock at RTF 0.3, so not a real-time number (offline 2.6 ms). |
| **T01 static passage metrics** | Recorded in R6 only; the computing script was not preserved. |

### 5.2 Static obstacle on the path (`pentagon_on_path`, seed 0)

| | C go-around (L01) | TPPC v0 (T01) | v1 | v2 |
|---|---|---|---|---|
| Truth min gap / time < 0.10 m | 0.139 m / 0 s | 0.129 m / 0 s (0.130–0.158 m during passes) | not run | not run |
| Passages behind the ball | **0** (never beyond 135°) | **5 of 5 cycles** (x ≈ 0.11–0.19 m vs ball 0.40) | – | – |
| Rejoin | Returns with the reference | < 5 cm from the path 2.5–3 s later at 30–58° (4 of 5; the 5th is cut by the episode end) | – | – |
| Skipped arc | – | ≈ 215° → 30° through the circle interior (≤ 0.30 m off-path) | – | – |
| Within 5 cm of the path | – | 23 % | – | – |
| Jerk p50 / p99 | 5.3 / 85 | 8.9 / 195 | – | – |
| QP rate | 100 Hz | 100 Hz | – | – |

R6 iteration 1 and its correction; R; n = 1.

**R4 comparators on the same scenario** (n = 3, Stage 6 laps pipeline):

| Arm | Laps | Min gap | Jerk p95 |
|---|---|---|---|
| A | 0.017 | 141 mm | 17.6 |
| C | 0.158 | 139 mm | 40.6 |
| Dh | 0.019 | 140 mm | 19.5 |
| Ds | 0.018 | 142 mm | 23.3 |

None of A, C, Dh or Ds passes the ball. The other on-path seeds are near-replicates (F-8-164).

**3D behaviour.**
- **C:** stays in front of the ball, slides "up/outward" a little, and is pulled back as the reference cycles on.
- **TPPC v0:** engages while still far, because the preview shows the path runs into the ball. It drops **behind** the
  ball on the robot side, passes it, and then rejoins.
- The rejoin cuts through the circle interior because the **time-indexed reference** has already moved a cycle ahead
  (P2, not addressed by TPPC). Geometric circumvention therefore succeeds, but task-timing preservation does not.

### 5.3 Moving obstacle (`pentagon_lateral_osc`, seed 0)

| | C (M01) | v0 (T02) | v1 (T03) | v2 (T04) |
|---|---|---|---|---|
| Truth min gap | 0.140 | 0.159 | **0.165** | **0.064** |
| Time < 0.10 m / contact | 0 s / no | 0 s / no | 0 s / no | **0.54 s** / no |
| QP rate | 100 | 100 | 99.9 | 96.7 Hz |
| Jerk p50 / p99 | 6.3 / 119 | 10.4 / 148 | 11.0 / 165 | 20.1 / 196 |
| On path (< 5 cm) / coverage | 35 % / 97 % | 36 % / 100 % | 29 % / 97 % | 21 % / 86 % |
| Off-path > 5 cm, s: threat / rejoin / unnecessary | 9.3 / 4.5 / 5.6 | 10.2 / 3.8 / 5.0 | 7.8 / 4.4 / 8.8 | 8.8 / 8.1 / 7.0 |
| Depth > 5 cm, s: threat / rejoin / unnecessary | 9.3 / 4.3 / 3.2 | 10.1 / 3.7 / 2.9 | 7.5 / 4.1 / 5.5 | 6.7 / 5.8 / 3.4 |
| Max unnecessary depth | 0.37 m | 0.37 m | 0.38 m | 0.37 m |
| Encounter min gaps (m) | 0.18, 0.16, 0.14, 0.25, 0.19 | 0.21, 0.23, 0.16, 0.16 | 0.21, 0.20, 0.25, 0.17 | 0.24, **0.064**, 0.17, 0.23, 0.16 |
| Encounter max depth (m) | 0.36, 0.46, 0.30, 0.11, 0.11 | 0.34, 0.40, 0.32, 0.22 | 0.31, 0.35, 0.19, 0.26 | 0.27, 0.32, 0.31, 0.00, 0.06 |
| Hand relative to the ball at crossing (x, z) | (−0.35, −0.05) | (−0.27, −0.25), (−0.30, +0.15) | (−0.29, −0.24), (−0.34, +0.06), (−0.09, −0.33) | (−0.15, −0.09) (the violating crossing) |
| Selector | – | – | – | 199 runs, 25 / 59 ms wall clock |

Source: `analysis/r6_behaviour_{M01,T02,T03,T04}*.json` and R6; R; n = 1.

**R4 comparators on moving** (n = 3, mean):

| Arm | Laps | Min gap | Jerk p95 | Note |
|---|---|---|---|---|
| A | 3.08 | 132 mm | 69 | |
| C | 3.02 | 153 mm | 78 | |
| Dh | 3.10 | 89 mm | 81 | One 0.75 mm dropout near-miss, F-8-153 |
| Ds | 2.11 | 167 mm | 119 | |

**3D behaviour.**
- Every arm avoids the moving ball mainly by **depth**: the hand moves 0.22–0.46 m toward the base while the ball
  sweeps through, and passes 0.27–0.39 m behind it.
- **v0:** keeps more clearance, covers the whole path, and goes **over** the ball once (arm raised). It does not reduce
  the withdrawal. This is consistent with E0: the barrier rows and margins drive the withdrawal, which an objective bias
  cannot remove. Engaged (w > 0.5) on 47 % of diagnostic lines; the side comes from the preview goal on 63 %.
- **v1:** the row is mostly satisfied, but t̂ points toward the base before encounters (t_x < −0.5 on 19 % overall,
  27–68 % pre-encounter). The row then lengthens the anticipatory pull-back (2.7–5.5 s vs 2.7–4.2 s for v0). Its last
  encounter is a clean pass **under** the ball.
- **v2:** switches policies often (14 direction switches), with small cost differences between them. It raised the
  hand to the ball's height, entered a configuration where perception lost the ball, and violated d_safe.

### 5.4 Smoothness and computation

- **Jerk** grows monotonically with mechanism complexity: C < v0 < v1 < v2 (p99 119 / 148 / 165 / 196 moving;
  85 / 195 static). The jerk-limited bias (10 rad/s³) bounds the bias rate, but not the QP's response to it.
- **v1 cost:** a second OSQP solve per active tick. 99.9 Hz held. The per-tick time was not separately reported for
  TPPC; for comparison, R4 soft cost 1.26 ms mean, open loop.
- **v2 cost:** 4 rollouts × 10 steps in Python every 0.1 s, inside the QP thread. 2.6 ms offline, 25 ms mean wall at
  RTF 0.3. The QP fell to 96.7 Hz (about 3 % lost ticks).

### 5.5 Videos and evidence

> **Video retention (2026-12-20, C-130).** Kept: `r6_iter4`, `r6_iter1_onpath_geometry.png`; R4 `onpath`, `combined`; R9 `tppc_v0_v1_v2/3_misto`. The other videos named here were deleted; reasons and
> regeneration: [`TPPC_CLEANUP_SECOND_PASS.md`](../TPPC_CLEANUP_SECOND_PASS.md).

The base directory is `~/franka_baseline_evidence/cbf_reactivity/r5_e123_20261202/`. All videos are synchronised, 1x
sim time, and rendered after headless runs from Gazebo state logs.

| Iteration | Video | Comparison |
|---|---|---|
| 1 | `videos/r6_iter1_onpath_C_vs_TPPCv0_sync_1x.mp4` | Static: C vs v0. The playback camera drifts: a render artefact. |
| 1 | `videos/r6_iter1_onpath_geometry.png` | Truth path, clearance, progress |
| 2 | `videos/r6_iter2_moving_C_vs_TPPCv0_sync_1x.mp4` | Moving: C vs v0, fixed camera |
| 3 | `videos/r6_iter3_moving_C_vs_TPPCv0_vs_TPPCv1_sync_1x.mp4` | Moving: C, v0, v1 |
| 4 | `videos/r6_iter4_moving_C_v0_v1_v2_sync_1x.mp4` | **Most representative overall:** 2×2, C / v0 / v1 / v2 |

Other evidence:
- Cells, with `truth.npz`, bag, `cell_result.json` and live params: `container/cells/{L01_onpath_s0_C, M01_moving_s0_C,
  T01_onpath_s0_T, T02_moving_s0_T, T03_moving_s0_T1, T04_moving_s0_T2}`.
- Analysis: `analysis/r6_behaviour_*.json`, `scripts/r6_behaviour.py`, run log `logs/r6_tppc.log`.
- Baselines and background:
  - `../wei_circulation_20261201/` (R4; `videos/{onpath,moving,multi,combined}_5arms_sync_1x.mp4`);
  - `../r5_e0_decomposition_20261202/` (E0).

---

## 6. Current assessment

**Best version: TPPC v0 (n = 1).**
- It is the only mechanism, among A, B, C, Dh, Ds, v0, v1 and v2, that **geometrically circumvents a static on-path
  obstacle**, safely (min 0.129 m): 5 of 5 passes in T01.
- On the moving obstacle it is safe and at least as good as C (clearance +19 mm, full coverage, slightly less
  unnecessary depth time), at higher jerk.
- v1 adds clearance on moving, but lengthens the pull-back and has never been tested on the static case.
- v2 is disqualified by a violation (whose root cause is perception) and by its weak cost discrimination.

**Problems actually solved (with the evidence level):**

| Problem | Status |
|---|---|
| P1, the side versus task tie on the static stall | Solved by the task-consistent exit-goal tangent plus the "never reduce the task's tangential push" rule. R, n = 1, one geometry. |
| P2, late reactive engagement | Replaced by predictive engagement on the task preview. Engagement starts while still far (R, unit tests). |
| P7, the task-blind cut | Replaced by the cut gated on closing and proximity (V). No measured benefit isolated. |

**Problems that remain:**

| Problem | Detail |
|---|---|
| Moving-obstacle withdrawal by depth (P3/P4) | Unchanged by v0. v1 can lengthen it when t̂ is withdrawal-directed. Its main driver, the dynamic margins in the barrier rows, is untouched by design. |
| Task timing | The time-indexed reference runs ahead (P2), so after a pass the arm shortcuts through the circle interior. Path coverage is complete in time, but sequence and timing are not preserved. |
| Smoothness | Jerk p99 is 1.2–2.3× C. |
| Perception | Optimism (P5) and dropouts (F-8-153, F-8-165): a framework-level safety gap that any circulation method can expose, because it steers the arm into new configurations. |
| v2 | Low discrimination between rollouts; synchronous cost in the QP thread; no perception or visibility term in the model. |
| Statistics | n = 1 everywhere. On-path seeds are near-replicates. No independent geometries yet (`pentagon_pos_p6`, `pentagon_ball_left`). |

**Potential scientific contribution (hypothesis-level):**
- A **task-preserving predictive circulation** layer for acceleration-level HOCBF filters:
  - engagement predicted from the task's own future reference;
  - the circulation side derived from the task's exit point around the obstacle (a Cartesian, task-derived direction);
  - objective reshaping that never opposes the task;
  - optionally, a lexicographic circulation row that provably cannot raise safety slack and is guarded against the
    joint-space coupling κ = t̂ᵀJ_pJ_pᵀn̂/(‖·‖‖·‖) ≠ 0.
- The contrast with Wei et al. is well documented: their stall-triggered fixed-direction circulation does not match a
  motion-without-progress failure (F-8-154).
- E0's exact decomposition is a reusable analysis method.
- A visibility-aware distance bound (P5) is a candidate second contribution.

**Supported versus hypothesis:**

| Claim | Support |
|---|---|
| The baseline go-around stalls because the task opposes the fixed side (≈ zero net tangential acceleration) | Supported (E0, R*, 27 cells) |
| Wei's circulation does not address this stall | Supported (n = 3, mechanism derived) |
| TPPC v0 circumvents a static on-path obstacle where every comparator fails, without d_safe violation | Supported at n = 1, one geometry. **Needs replication.** |
| TPPC reduces unnecessary withdrawal from moving obstacles | **Not supported** (T02 ≈ C; T03 worse) |
| v1's lexicographic row and guard never trade safety slack | Guaranteed by construction at family level; observed accept/reject statistics only |
| Rollout policy selection improves on the geometric tangent | **Not supported** (T04 unsafe, low discrimination) |
| Task preservation (timing and rejoin) | **Not shown**: the rejoin skips about 175° of arc because of the reference timing |

---

## 7. Recommended next step (proposal; not executed)

**Replicate v0 (and v1) on independent static geometries before adding any mechanism.** It is the shortest step that
can turn the only positive result into a claim.

1. Save a reproducible truth-based static-pass metric script: passages behind or around the ball, rejoin time and
   angle, skipped arc, gap during each pass, on-path fraction. This closes the T01 provenance gap. Re-score L01 and T01
   with it.
2. Run C, v0 and v1, with no code change, on `pentagon_on_path`, `pentagon_pos_p6` and `pentagon_ball_left` (DIAG,
   real depth, seed 0). That is 9 cells, about 2.5 min each, plus a single 3×3 video.
3. Accept a "v0 circumvents" claim only if it passes the ball in all 3 geometries, with zero truth samples below
   0.10 m.

**Why this before anything else.**
- Every other open problem needs separate approved work: margins (P3/P4) and perception dropouts (P5) are baseline
  changes; the reference timing (P2) is a commander change.
- None of it is worth doing if the static circumvention does not replicate.
- v2 should not be retried until the perception blind interval of F-8-165 is understood.

**If a code step is preferred instead:** a progress-coupled preview, i.e. a bounded reference lead while TPPC is
engaged. It is the smallest change that targets the observed rejoin shortcut, and it touches only the commander's
phase rate.
