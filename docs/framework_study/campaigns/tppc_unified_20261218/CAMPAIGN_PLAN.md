# TPPC unified campaign: plan (fixed before results)

Request of 2026-12-18 ("TPPC — Unified Mathematical Study, QP Integration and Comparative Experimental
Campaign"). Simulation only. Seed 0, two scenarios, one initial configuration per formulation, no sweeps, no tuning.
Everything below was written, and the code built (fingerprint in `CHECKPOINT.json`), **before any cell of this
campaign ran**. Later changes go to §10 with a date and a reason.

Labels: **V** verified (code or log read), **D** derived, **I** inferred, **U** unverified, **R** runtime (recorded).

## 1. Phase A: consolidation of the three completed campaigns (V: files listed and read)

| campaign | report | manifests | videos | status |
|---|---|---|---|---|
| `minimal_architecture_20261218` | REPORT.md complete | P03–P12 | 12 (main, e0_vs_e1, progressive; full + clip) | complete, C-121 |
| `tppc_on_off_20261218` | REPORT.md complete | P01–P04 | 4 (main S1/M1, full + clip) | complete, C-122 |
| `link_speed_ablation_20261218` | REPORT.md complete | L01, L02 | 4 (main S1/M1, full + clip; tooltip-patched, originals kept) | complete, C-123 |

Conclusions carried into this campaign (each is in the cited report; numbers R):

- **TPPC v0 vs HOCBF only (cap on).**
  - v0 worsened S1 task preservation; M1 tracking differences were inside the REF two-run spread.
  - Neither arm achieved task-preserving circumvention (S1: B stops short, retreats 15 cm and cuts the circle; T
    passes by diving 22–33 cm toward the base. M1: identical strategies).
  - The nominal opposes v0's tangent on 98 % (S1) and 76 % (M1) of valid ticks; the paired fixed-state effect of the
    bias on the QP output is a median 0.34 (S1) and 0.13 (M1) of the intended tangential change; v0 largely
    replaces a tangential correction the HOCBF QP would have produced anyway; v0 is engaged for much of the
    episode.
  - The TPPC-OFF M1 violation (0.059 m) coincided with a perception dropout and is **not** evidence that TPPC
    improves safety.
- **Link Speed Cap (TPPC v0 on).**
  - Removing it drops about 9–10 inequality rows on average (max 54 → 32).
  - No contact. S1 unchanged (0.123 m). M1: 2.9 mm below d_safe for 0.22 s (0.097 m); the cap would not have
    emitted a row at that instant; perceived clearance 2.3 cm optimistic there.
  - In the logged REF runs every active cap row took its allowance from the self-collision term, never from the
    obstacle distance.
  - No circumvention either way. The pre-set decision rule said: retain temporarily.
- **User decision (2026-12-18):** the Link Speed Cap is disabled in the new research architecture, for mathematical
  simplicity and to study TPPC without that heuristic speed restriction. **This is a research decision, not a
  safety claim.** Known limitation: on M1 seed 0 the no-cap REF went 2.9 mm below d_safe (coinciding with a
  perception error); no theoretical argument replaces the cap's speed limit.

## 2. Phase B: frozen architecture `REF_TPPC_NO_LINK_SPEED`

= E0 / D-8-5 (`TPPC_REFERENCE_CONFIG.md`) with exactly one change, `link_speed_rows_enabled=false`.

- **Filter parameters:** `hocbf_geometric_term=measured;retreat_cap_enabled=false;link_speed_rows_enabled=false`.
- **Stage 5 settings:** `cbf_timing_diag=true;compute_opts=all;cbf_tangential_gain=0.0;publish_task_preview=true`;
  `tppc_enabled` per configuration.
- **Off:** state governor, lateral evasion, livelock escape, outrun, go-around, zone fade, phase governor, PIECE,
  obstacle acceleration compensation.
- **Unchanged:** d_safe 0.10, HOCBF gains, slack prices, perception, nominal controller, 100 Hz QP,
  `episode_start legacy`, scene diag, RTF 0.3.
- **Previous REF** (cap on) stays defined and reproducible as D-8-5; nothing in the shipped yaml changes (the new
  keys default to the shipped behaviour).
- **Verified at runtime per cell** (live `ros2 param dump` + per-tick CSV + study log):
  - `link_speed_rows_enabled False`, `n_spd = 0` on every tick, no G_SPD rows, `s_spd ≡ 0`;
  - every other family enabled as in E0;
  - `slew_box_enabled True`, `slew_yields_to_state_box True`, `max_qddot_delta` unchanged;
  - legacy mechanisms off (same CHECK list as the earlier campaigns, plus the new TPPC keys).

## 3. Phase C: TPPC versions found (V: `utils/tppc.py`, filter STEP 3b'' and `_solve_tppc`, R6 doc)

Only three earlier versions exist in code: v0, v1, v2 (R6 iterations 1–4). No other TPPC variant exists. The R4 Wei
circulation (`wei_circulation`) and the go-around / lateral evasion are separate, older mechanisms; R7 / R9 are
reference-side commanders, not TPPC. The full reconstruction (15 items each) is in the main report, chapter 4.

| version | class | target | QP | direction |
|---|---|---|---|---|
| v0 | external reference modification | q̈_nom + b (floor on the tangential component, inward-push cut) | one, unchanged | goal-side tangent P_n r_goal |
| v1 | hybrid + hierarchical | v0's | second, lexicographic QP: soft row, family slacks capped at the first solve, normal guard | v0's |
| v2 | hybrid + hierarchical + predictive selection | v0's, with v2's tangent | v1's | 4 policies ±t1, ±t2 scored by 1 s kinematic rollouts, hysteresis + dwell |

## 4. Configurations and runs

| config | TPPC | Link Speed Cap | runs |
|---|---|---|---|
| B | off (shadow v0 logged, never applied) | off | B01 (S1), B02 (M1): new |
| V0 | v0 | off | V001 = L01, V002 = L02: **reused** (link_speed_ablation_20261218, identical configuration) |
| V1 | v0 bias + v1 row, historical parameters | off | V101, V102: new (flags only: `tppc_qp_row=soft`) |
| V2 | v1 + v2 rollout, historical parameters | off | V201, V202: new (`tppc_qp_row=soft;tppc_policy=rollout`) |
| V3 | v3 | off | V301, V302: new |
| V4 | v4 | off | V401, V402: new |
| V5 | v5 | off | V501, V502: new |

12 new valid cells. Order: B, V3, V4, V5, then V1, V2. S1 = `pentagon_on_path`, M1 = `pentagon_lateral_osc`, seed 0,
30 s. The QP-rate gate stays 97 Hz; the runner stops on a slow cell; AC power is required.

- **V2 and the gate:** v2's selector is the only formulation with a large per-tick cost (historical T04: QP 96.7 Hz,
  selector 25 ms mean). If a V2 cell is below 97 Hz on a healthy host (AC power, no modeset event), it is rerun once.
  If it is still below 97 Hz, it is kept and reported as "below the gate, cost inherent to the formulation", and not
  ranked against the others on safety.

## 5. Phase D: the three new formulations (implemented before any run; `utils/tppc_qp.py`)

Common notation (one control point p = the closest obstacle row's point, as v0):

- J_p, J̇_p q̇: its Jacobian and drift; n̂ the obstacle normal (pointing to the robot); v_o the tracked obstacle
  velocity; t̂ the circulation tangent; w ∈ [0, 1] the engagement weight.
- c = J_pᵀt̂ ∈ ℝ⁷; v_t = t̂ᵀ(J_p q̇ − v_o); a_des = clip(k_c(v_c − v_t), ±a_max); r = a_des − t̂ᵀJ̇_p q̇.
- Residual e(q̈) = cᵀq̈ − r = t̂ᵀ(J_p q̈ + J̇_p q̇) − a_des: Cartesian tangential acceleration minus the demand.
- **Derivation (D):** v̇_t = t̂ᵀ(J_p q̈ + J̇_p q̇ − a_o) + ṫᵀ(J_p q̇ − v_o). With frozen direction (ṫ = 0) and constant
  obstacle velocity (a_o = 0, the REF's obstacle-acceleration compensation is off), v̇_t = cᵀq̈ + t̂ᵀJ̇_p q̇. e = 0 then
  means first-order convergence of v_t to v_c at rate k_c. The neglected term ṫᵀv_rel is, for a tangent turning on a
  sphere of radius R, −(v_t/R) n̂ᵀv_rel: proportional to the closing speed, zero when circulating at constant gap.
- **Engagement and v3/v4 tangent:** v0's, same functions and parameters (`predict_conflict`, smoothstep over the
  predicted clearance with h_e = 0.10 m, rate limit 4 /s, `select_tangent` with commit 0.05 m and turn 0.3 s).
  k_c = 3 /s, v_c = 0.25 m/s, a_max = 2.5 m/s² (v0's).

**v3 (row, constraint-only).** q̈_ref = q̈_nom (no bias). One soft row in the existing single QP:

  √w (cᵀq̈ − r) + s_c ≥ 0,  s_c ≥ 0,  cost ½ρ_c s_c².

- At the optimum s_c = √w·max(0, r − cᵀq̈), so the price is ½wρ_c·max(0, −e)²: **a squared hinge, weighted by w**.
- **w = 0 is exact deactivation:** the row becomes 0·q̈ + s_c ≥ 0, met by s_c = 0 at zero cost. Scaling the
  right-hand side by w, as v1 does, would **not** deactivate (cᵀq̈ ≥ −t̂ᵀJ̇q̇ still binds).
- The row and the s_c column are always allocated (fixed pattern; inert when inactive).
- **Difference from v1:** no bias, one QP instead of two, no slack caps, no normal guard, and the engagement weight
  enters the price, not the demand.

**v4 (objective-only).** q̈_ref = q̈_nom, no extra row or variable:

  min ½‖q̈ − q̈_nom‖² + ½Σρ_g s_g² + ½λ_c w (cᵀq̈ − r)²,

so P_qq = I + λ_c w ccᵀ and q_q = −q̈_nom − λ_c w r c (OSQP ½xᵀPx + qᵀx).

- **Convexity:** convex (P ≻ 0).
- **Implementation:** the 7×7 block is stored dense upper-triangular with explicit zeros and updated through
  `update(Px=…)`, so the pattern is fixed (no re-setup); tested in the container's OSQP 0.6.7.
- **Two-sided:** v4 also pulls the tangential acceleration down when it exceeds the demand (a_des < 0 when
  v_t > v_c).
- **Comparability (D):** with λ_c = ρ_c, v3 and v4 have identical objectives wherever e ≤ 0 (v3's slack binds there
  and s_c² = w·e²). They differ only where the target is exceeded: v3 leaves the excess, v4 removes it.
- **Hence one shared key:** `tppc_circ_rho` = ρ_c = λ_c = **100 (rad/m)²**.
  - Chosen so that a free-space demand is realised to ρw‖c‖²/(1 + ρw‖c‖²) ≥ 90 % at w = 1 for ‖c‖ ≥ 0.3 m/rad, like
    v0's full-weight bias.
  - It is one order below the obstacle slack price (1000), so the circulation term yields before the obstacle rows
    under conflict. It is **not** a strict priority (finite ratio); the obstacle slack is monitored.
- **Sensitivity for the attribution:** the identity-Hessian dual identity of the earlier campaign no longer holds.
  For v4 the paired fixed-state comparison (same tick, λ = 0 vs λ) is used, plus the closed form without active rows:
  Δq̈ = −λw e₀ c/(1 + λw‖c‖²).

**v5 (row_task).** v3's row, with the tangent chosen by a task-aware predictive selector:

- **Candidates** in the tangent plane P_n = I − n̂n̂ᵀ:
  - **rejoin**: v0's P_n r_goal, toward the first clear preview point;
  - **forward**: P_n d̂, with d̂ the local direction of the reference's own motion (P₂ − P₁ of the preview);
  - **±binormal**: ±n̂ × forward.
- **Realised motion:** the QP meets a demand along u with the minimum-norm change Δq̈_u = c_u/‖c_u‖², with c_u = J_pᵀu.
  - It moves the control point by w_u = J_p Δq̈_u (tangential part 1, plus a side effect);
  - and **the end-effector** (the task point) by e_u = J_ee Δq̈_u, with J_ee taken from the filter's own hand-less
    model at the preview's p_ee.
- **Cost** (dimensionless, lower is better):
  - J(u) = −1·progress + 1·lateral + 0.25·effort + 4·clearance + 0.3·switch;
  - progress = d̂ᵀe_u;
  - lateral = ‖(I − d̂d̂ᵀ)e_u‖;
  - effort = σ̄/‖c_u‖ − 1, with σ̄ = ‖J_p‖_F/√3;
  - clearance = mean_k max(0, h_e − m_k)²/h_e², with m_k = ‖G_k + v_c τ_k w_u − (c₀ + v_o τ_k)‖ − r_o − offset −
    d_safe, evaluated along the preview carried to the CP and an obstacle at constant velocity;
  - switch = (1 − uᵀt̂_prev)/2.
- **Why the local tangent d̂:** a chord through the interior has less projection on the local path tangent than
  following the path. So progress does not reward cutting, and lateral penalises inward and outward deviation alike.
- **Consistency:** the winner is handed to v0's `select_tangent` as its target. v0's commit rule (no flip within
  0.05 m) and 0.3 s turn blending therefore apply unchanged, on top of the switch term.
- **Weights fixed now, never tuned:** progress and lateral equal (same units, equal importance); effort secondary;
  clearance dominant near conflict; switch below one candidate's typical cost difference.
- **Difference from v2:**
  - no bias, one QP instead of v2's lexicographic pair;
  - closed-form evaluation of the QP-consistent realised motion instead of numerical arm rollouts with a modelled
    HOCBF response;
  - explicit end-effector task effect;
  - about 0.1 ms per tick instead of 25 ms per selector run.
- **No scenario rules:** no base side, up/down, pentagon or ground truth.

**Tests:** `test/test_tppc_qp.py`, 17 cases.

- Row sign and hinge slack; Cartesian mapping.
- Objective gradient (numerical), Hessian symmetry, PSD and fixed pattern; OSQP `update(Px)` without re-setup.
- v3 = v4 below the target; zero weight = the family QP, with the family rows untouched.
- Feasibility against a conflicting hard box; engagement and tangent equal to v0 over a sequence; deactivation
  without preview.
- v5 candidates in the tangent plane; the score's progress and lateral order.
- Node `_solve` with an inactive formulation equals the historical `_solve`; s_c never enters the family slack layout.

Together with `test_tppc.py`, `test_tppc_study.py` and `test_safety_failure_policy.py`: 39 passed in the container
before the build.

## 6. Metrics (unchanged `hc_metrics.py`, `enc_geometry.py`, `tppc_analysis.py` + v3/v4/v5 additions)

- **Safety, task and circumvention** as in the earlier campaigns:
  - truth clearance, time below d_safe, max and integrated violation, contacts, self-collision, σ_min, joint
    limits, reflex;
  - RMS path distance and max, within 5 cm, on-path progress, coverage, on-path laps, rejoin, max inward retreat,
    unnecessary retreat;
  - encounter classes, checked on video frames, plus per-encounter geometry (passed, side, toward-base depth,
    chord, arc skipped).
- **TPPC-specific** (study log for B, V3, V4, V5; CBFDIAG / TPPCCIRC / TPPCV2 lines for V1, V2):
  - engaged share, w;
  - tangent source and switches;
  - v_t in encounters;
  - demanded vs achieved tangential acceleration (a_des vs t̂ᵀ(J_p q̈_safe + J̇_p q̇));
  - s_c (v3/v5) or the residual e (v4);
  - binding share;
  - obstacle slack;
  - a few paired fixed-state solves per formulation (same tick, formulation off vs on).
- **Computation:**
  - QP Hz, solve ms p50 and p99;
  - allocated vs effective variables, rows, solves per tick;
  - jerk; requested vs executed acceleration.

## 7. Interpretation rules (before results)

- **Yardstick, not a confidence interval.** The only same-configuration repeats are REF (cap on, v0): S1 E0 vs P02,
  M1 E0 vs P04. A difference within that spread is "not distinguishable". One seed cannot support a robustness or
  ranking claim beyond that.
- **Safety failure:** min truth clearance < 0.10 m, a contact, self-collision below 0.02 m, a joint-limit violation
  or a reflex trip. Reported in every case, with the perception error at the minimum.
- **Task:** RMS path distance, within 5 cm, on-path laps, arc skipped (from the geometry).
- **Circumvention** (genuine only when all hold):
  - passed the obstacle on the task side;
  - toward-base excursion ≤ 5 cm;
  - no large arc skipped;
  - rejoined;
  - confirmed on frames.
- **Ordering**, for the discussion only (no single weighted score, no winner declared from one seed):
  1. safety;
  2. genuine circumvention;
  3. task metrics;
  4. simplicity and cost.
- **Stop:** no new REF, no tuning, no further campaign. The user decides.

## 8. Videos

- Two 7-panel overviews (S1, M1): B, V0, V1, V2, V3, V4, V5, each labelled, with "Link Speed Cap OFF" in the title.
  - Same camera, sim-time sync, full 30 s.
  - Strip annotations: clearance + d_safe, tracking error, progress, TPPC w, v_t, QP / fallback, and s_c or
    residual where it applies.
- Pairwise side by side, both scenarios, with arrows (n̂, t̂, CP, task direction) where the calibrated projection
  applies: B vs V0, V0 vs V3, V0 vs V4, V0 vs V5.
- Clips around the main encounter. Overviews plus the most informative pairs opened in VLC at the end.
- Historical recordings (r6_iter*, cap on, older REF) are shown only as a separately labelled historical
  comparison, if at all.

## 9. Deliverables

- `TPPC_COMPLETE_MATHEMATICAL_AND_EXPERIMENTAL_REPORT.md` (chapters 1–10) and `TPPC_EXECUTIVE_SUMMARY.md`, in this
  directory.
- RESULTS.csv, manifests, metrics, plots in `analysis/`, `code_changes.patch`.
- Updates to PROGRESS.md, CHECKPOINTS.md, `TPPC_CURRENT_STATUS_AND_FORMULATION.md` and `TPPC_REFERENCE_CONFIG.md`.

## 10. Changes after the start

- **2026-12-18 23:31, pre-run check (no closed-loop result seen; no parameter changed).** The v5 selector was
  replayed open-loop on the logged ticks of L01 / L02 (v0's trajectories).
  - Cost: 0.44 ms p50 and 1.1 ms p99 per engaged tick, including the forward-kinematics pass.
  - Picks: L01 forward 981, rejoin 955, −binormal 372, +binormal 189; L02 forward 1143, rejoin 620, +binormal 115,
    −binormal 45. About 100 changes of the winning candidate per run, which the 0.3 s turn blending and the commit
    rule then smooth.
  - ‖c‖ = ‖J_pᵀt̂‖ on engaged ticks: p5 0.25–0.28, p50 0.44–0.51, p95 0.62–0.68 m/rad. So ρ_c = 100 realises 86–87 %
    of a free-space demand at p5 and about 95 % at p50, consistent with §5's rationale.
- **2026-12-18 23:41, V302 first attempt (harness, not the formulation).**
  - The episode ran to completion: truth log, bag and study log all written, no node error.
  - The simexp scorer then raised an IndexError: the truth arrays ended up one sample apart (34 337 vs 34 338),
    a race at the episode end. So `closed_loop` and the QP rate were missing, and the runner's gate set the cell back
    to pending.
  - Rerun as V302r1; the first attempt is kept, not used. No parameter changed.
- **2026-12-19 00:00, V101 first attempt (harness).** The controller-manager services never appeared and the spawners
  timed out: the known start-up race. The runner retried automatically; V101r1 is valid.
- **2026-12-19 00:08–00:12, V201 below the gate twice:**
  - V201 ran at 89.2 Hz and the rerun V201r1 at 87.3 Hz, both on AC power, governor unchanged.
  - The v2 selector logged 33 ms mean / 69 ms max per evaluation, against 25 ms historically.
  - By the rule in §4, V201r1 is **kept** and reported as below the gate, a cost inherent to v2.
  - The runner applies the same rule to V202: one rerun if slow, then keep.

