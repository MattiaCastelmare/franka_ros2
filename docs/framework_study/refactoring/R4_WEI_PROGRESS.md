# R4 — Wei circulation: progress log

Append-only. Plan, math and deviations: [`R4_WEI_CIRCULATION.md`](R4_WEI_CIRCULATION.md).
Evidence: `~/franka_baseline_evidence/cbf_reactivity/wei_circulation_20261201/`.

## Status board

| Stage | State |
|---|---|
| 0 analysis + plan | DONE (2026-12-01) |
| 1 reproduction | in progress |
| 2 components C1–C6 | pending |
| 3 QP hard/soft + safety | pending |
| 4 regression + cost | pending |
| 5 Gazebo progression | pending |
| 6 A/B/C/D comparison | pending |

## Log

### 2026-12-01 — Stage 0

**Read:**
- the paper (§VII-B and §VIII-A, PDF pp. 7–10);
- both official eg1 scripts, `test_settings_00{1,2}.json`, the Dockerfile, `osqp_utils.py`, the author bounding
  ellipsoids;
- the smooth-min helper (C++) and the smooth-min CBF row helper;
- our STEP 3–5 (`cbf_safety_filter.py`), `build_row_rhs`, `build_osqp_A/bounds`, `build_qp_objective`,
  `ConstraintSnap`, slack families, the parameter spec, the Gazebo launch and conditions, the cell harness.

**Recorded** in `stage0/`:
- `official_repo_commit.txt` (HEAD `b0f0a11`, paper SHA-256);
- `helper_repo_commits.txt`;
- `official_smoothMinimum.cpp`;
- `franka_head.txt` (`a8811ef`, clean).

**Paper-vs-code differences** (all V, plan §1.2):
- η 5 vs 4;
- d₁ 600 vs 750, d₂ 2 vs 1, d₃ 0.02 vs 0.001;
- no velocity term in the code;
- time gate `t ≥ t₂ − 2` in the code only;
- one-step TCP velocity bounds instead of HOCBF rows;
- the OSQP status is not checked;
- different task;
- the baseline script also differs by its per-pair rows.

**Decisions** (plan §3):
- A1–A7 adaptations;
- L = 0.045 m unit conversion (to be cross-checked against the authors' α* if their image runs);
- φ₀ = ln K/η;
- hard with a logged baseline fallback;
- soft as a safety-priority two-solve.

**Started:** a local build of the authors' Docker image `wei-diffopt-hocbf:b0f0a11` (log `logs/docker_build.log`).
No global change; the image is local.

### 2026-12-01 — Stage 1 (reproduction) — DONE

**1a. Official FR3 example, run in the authors' own environment.**
- Docker image `wei-diffopt-hocbf:b0f0a11` built locally from their Dockerfile. MuJoCo 3.1.6, OSQP 0.6.7.post1, and
  their C++ helpers at the commits in `stage0/`.
- Run on a working copy (`stage1/official_work/`); the official clone is unchanged.
- Analysis: `stage1/analyse_official.py` → `official_work/stage1_official_analysis.json`. Labels R (their simulator).

| Run | Final TCP error to p₂ | Time stuck after 15 s (speed < 1 mm/s, error > 5 cm) | Minimum CBF |
|---|---|---|---|
| official baseline (`polytope3_cpp_thread_osqp.py`, exp 1, 15 per-pair rows) | 0.406 m | 9.05 s | −1.7e-3 (per pair) |
| official circulation (`…smooth_min_osqp.py`, exp 2) | **0.006 m** | **0 s** | −7.7e-4 (smooth-min) |
| matched ablation: the same circulation script with only the circulation row disabled (`ablation_smooth_min_no_circulation.py`, a 1-line change in the copy) | 0.381 m | 10.07 s | −3.5e-4 |

**Result.** The circulation row alone turns a stall into task completion in the authors' setting (R).

**Cross-check of L with their barrier.** HAND/LINK7/LINK6 ellipsoids against a plane, with the gap along the normal
semi-axis. dα*/dδ at contact = 20.5 / 14.5 / 18.6 m⁻¹, i.e. L = 0.049 / 0.069 / 0.054 m. This is consistent with
2/r: the 9 semi-axes span L ∈ [0.035, 0.07] m. **The pre-declared L = 0.045 m is kept** (within the range, fixed
before any closed-loop run).

**1b. Independent Example 1 reproduction** (`stage1/example1_repro.py`, `example1_results.json`, `example1.png`).
- Setup: double integrator; exact ball–ellipse scaling factor (minimax dual, envelope gradient, Hessian from the
  analytic gradient); OSQP 0.6.7 at 1e-10.
- Assumptions (not in the paper): Kp = 1, Kd = 2, γ₁ = γ₂ = 1, α₀ = 1.0 (inferred from x_e = (0, −2.8)), dt = 0.01.
- Checks:
  - ∇α* versus finite differences: 1.8e-9 relative;
  - Hessian versus second differences: 1.4e-5 relative;
  - cᵀa = 0 exactly;
  - Φ is skew.
- Without circulation, symmetric start (0, −5): **stall at (0, −2.80000)** with h → 1.6e-11 and ‖v‖ → 1.5e-11.
  This reproduces the equilibrium of Fig. 4(a).
- With circulation: reaches the goal; min h = 0.016; residuals ≥ −2e-16; the circulation row is binding 10 % of
  the time.
- **Sign discrepancy (V/I).**
  - With the Φ = [[0, 1], [−1, 0]] printed in the paper, the robot goes around on the **−x** side; the mirrored Φ
    goes to +x.
  - The paper's Fig. 4(b) shows **+x**.
  - The FR3 direction in the paper (§VIII-A) and in the active code uses, per joint pair, the opposite convention
    c_i = −a_j, c_j = a_i, i.e. Φ_pair = [[0, −1], [1, 0]]. Applied to Example 1, that convention gives +x, which
    matches Fig. 4(b). So the matrix printed for Example 1 is the one inconsistent with both the figure and the FR3
    convention. Without the 2-D code this remains Inferred.
  - Irrelevant to the FR3 mapping, which is copied verbatim; paper and code are identical there.
- **Fixed-side behaviour (V, toy).** From (0.3, −5), without circulation the robot passes on its natural +x side.
  With circulation it is turned to the −x side, whatever the task geometry. The fixed Φ chooses the side.
- Tests:
  - static boundary state: u = 0 satisfies the CBF row (b = 2e-16) and violates circulation (d = 1); a tangent
    command passes both;
  - input box 0.5 (‖c‖₁ = 1): CBF-only solves, CBF + circulation is **primal infeasible**, box × 4 solves;
  - c = 0 gives a primal-infeasible row (0 ≥ d > 0), so the integration must detect it and never divide by it.

### 2026-12-01 — Stage 2 (components) and Stage 3 (QP layer) — DONE (unit level)

**Code** (uncommitted; defaults unchanged):

| File | Change |
|---|---|
| `franka_experiments/utils/wei_circulation.py` (new) | C1 `obstacle_rows`, C2 `wei_direction`/`PHI`, C3 `activation`, C4/C5 `aggregate`, `circulation_row`, `hard_problem`, `soft_problem`, `soft_objective`, `priority_ok`, diagnostic layout |
| `nodes/cbf_safety_filter.py` | STEP 5 calls `_solve_wei` only when `wei_circulation != off`. New `_solve_wei`, `_wei_osqp` (own OSQP instance, same settings), `_wei_accept`. Start-up refusal unless the formulation is family slack / no row normalisation / no row_l1. Topic `/NS_1/cbf_circulation_diag` |
| `utils/config.py` | 11 `wei_*` keys |
| `config/fr3_control.yaml` | `wei_circulation: 'off'`, the paper's d₁…d₅ and η verbatim, L = 0.045 m, ρ_c = 1000, tolerance 1e-6, min_norm 1e-6 |
| `gz_cbf_stack.launch.py` | `stage5_set` allow-list (+ `wei_*`, + `cbf_tangential_gain`); the diagnostic topic bagged |
| tests | `test/test_wei_circulation.py` (17), `franka_simulation_experiments/test/test_wei_launch_args.py` (2) |

**Tests** — 19/19 pass, 3 consecutive runs. Covered:
- C1: rows are exactly `con.A` = −G[:, :7], unnormalised.
- C2: mapping `[0, −3, 2, −5, 4, −7, 6]` for a = 1…7; |cᵀa| ≤ 1e-12‖a‖² over 2000 random a; Φ is skew with rank 6;
  a along joint 1 gives c = 0.
- C3: equals L·d_paper(x, v) to 1e-12; d(0, 0) = 1.059 m/s² > 0; zero at ϕ = L·d₃; strictly decreasing in ϕ and
  in ‖q̇‖; slope −d₁d₂ = −1200 s⁻² for any L; the overflow guard is finite and non-binding.
- C4: K = 1 gives ϕ = h and a_φ = a, bit-exact.
- C5:
  - bounds h_min − ln K/η′ ≤ ϕ ≤ h_min;
  - w = finite-difference ∂ϕ/∂h (1e-6);
  - equal rows give ϕ = h − ln K/η′ and uniform w;
  - a spread of 1e6 m does not overflow (one-hot w);
  - a far row entering moves ϕ by < 1e-12 (no K jump);
  - opposing gradients give `degenerate`.
- QP layer: the real `_solve` / `_solve_wei` on a node stub with real OSQP.
  - **Boundary equilibrium:** the baseline has cᵀq̈ ≈ 0. Hard yields cᵀq̈ ≥ d. Soft yields cᵀq̈ ≥ 0.98d, with s_c bounded
    by the ρ_c leakage d/(ρ_c‖c‖²).
  - **Hard infeasible** (box max cᵀq̈ = d/2): status `hard_infeasible`, and the output equals the baseline solve. Soft in
    the same state is solved with s_c > 0, and the obstacle slack is ≤ the baseline's.
  - **Hard raises safety slack** (two rows, c ⟂ a_φ but not ⟂ each row, one joint boxed): hard obstacle slack is more
    than 0.5 above the baseline; soft obstacle slack is ≤ baseline + 1e-3, with s_c > 0.1.
  - **Degenerate / inactive / far:** these equal the baseline. The comparison is within 1e-4, not bit-exact, because
    OSQP's adaptive ρ is time-based (F-8-118) and the instance is new. Far from the obstacle, d < −1e3 and the row is
    inert.
  - **Builders:** keep every baseline row and bound bit-exact; the soft caps are exactly s_base + tol.

### 2026-12-01 — Stage 4 (regression), part 1

- Container rebuild ("b6" = a8811ef + R4) on 2026-12-01.
- **OFF equivalence: bit-identical.**
  - Method: `qp_replay_s5.py` on the 7 SHP-2 cells, 2 repeats, the same procedure as F-8-124/F-8-146.
  - Result: **42/42 comparisons bit-identical** — b5↔b6, b5_r2↔b6_r2, both crosses, b6↔b6_r2 and b5↔b5_r2. Commands,
    publication times, solve fields and governor fields all have max_abs = 0.
  - Evidence: `stage4/scripts/off_eq_b6.sh`, container `/home/user/wei_20261201/eq6/off_equivalence_b5_b6.jsonl`
    (copied to `stage4/`).

### 2026-12-01 — Stage 4 (regression), part 2 — DONE

**pytest:**
- franka_experiments: **2340 passed / 35 failed / 9 skipped**, i.e. 2323 + 17 new. The 35 failures are identical, test
  by test, to the C-094 set; `test_node_self_references` fails on the pre-existing hand-eye node, not on the new
  methods.
- franka_simulation_experiments: **213 / 0** (211 + 2 new; 22 deselected as before).
- Logs: `logs/pytest_*_r4.txt`, `logs/fe_failed_r4.txt`.

**Offline cost and behaviour.**
- Setup: `stage4/scripts/wei_replay_cost.py` (the qp_replay_s5 copy, plus `_qp_tick` wall time and the diagnostic
  rows); `cost_replay.sh`, `cost_table.py` → `stage4/cost_table.json`.
- Cell: viz_opt_ab V1 (combined scenario, arm A, compute_opts=all), open loop, 2 repeats (identical statistics).

| mode | tick mean ms | p95 | p99 | max | circulation status (4805 ticks) |
|---|---|---|---|---|---|
| off | 0.85–0.86 | 1.16–1.18 | 1.38–1.41 | 2.7 | – |
| hard | 0.96 | 1.74–1.80 | 2.31–2.39 | 3.2 | solved 4559, **hard_infeasible 246** |
| soft | 1.25–1.27 | 1.68–1.73 | 2.31–2.34 | 8.5–9.9 | solved 4783, soft_priority_reject 20, soft_failed 2 |

- The row is active (d > 0) on 5.1 % of ticks, in 9 episodes.
- Hard is infeasible on **every** active tick (`stage4/hard_infeasible_diag.json`):
  - active only with h_min median −13.4 mm (rows riding inside the margin);
  - d median 12.9, p95 27.0 m/s² (saturating at L·d₁ = 27);
  - ‖c‖ ≈ 0.6, so the demand along ĉ is 24–46 rad/s² — above the slew box in 96 % and above the 10 rad/s² state box
    in 74 % of these ticks;
  - d jumps up to 11 m/s² per tick.
  - → F-8-150.
- Soft: the obstacle slack is never above the baseline + 4.8e-4 (within the solver tolerance). The command differs
  from off on 18.7 % of ticks, by up to 7.3 rad/s² (open loop, so the state diverges after the first difference).
- **Parameters are NOT changed** in response to this (no tuning). Hard is reported as it is.

Findings logged in PROGRESS §4: F-8-148 … F-8-151.

### 2026-12-01 — Stage 5 (Gazebo progression) — RUNNING

- Batch: `stage5/batch.log`, harness `scripts/wei_cell.py` + `wei_batch.sh` (from the O1 / viz_opt_ab harness, with
  only the arm table changed).
- Cells W01–W10: Ds and Dh × free / onpath / moving / multi / combined; seed 0; DIAG; real depth; 30 s; Gazebo state
  recorded for rendering.
- Host CPU governor: `powersave`, left unchanged (no global change); validity is judged by the QP rate.

### 2026-12-01 — Stage 5 (Gazebo progression, Dh/Ds, seed 0) — DONE

**Batch.** 10/10 cells valid, all at 100 Hz (`stage5/batch.log`). Gazebo state was recorded in
`/home/user/wei_20261201/rec/` (container).

**Metrics.**
- Runner: `scripts/wei_metrics.sh` (the O1 metric scripts unchanged, plus `wei_metrics.py`).
- Table: `stage5/table_stage5.md`; per-cell JSON in `stage5/metrics/`.

| cell | ok | qp Hz | laps | trk p50 | truth gap min | perc min | dsafe viol s | contact | slack obs max | fallback | d_sc min | solve p95 ms | stall s | path m | circ act | circ bind | circ status | s_c max | obs slack + | circ ms p99 |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| W01_free_s0_Ds | True | 100 | – | – | inf | – | – | False | 0.0031 | 0 | – | 5.73 | 0 | 7.77 | 0 | 0 | all solved | 2.26e-06 | 3.06e-06 | 3.35 |
| W02_free_s0_Dh | True | 100 | – | – | inf | – | – | False | 21.2 | 0 | – | 1.65 | 0 | 7.81 | 0.00833 | 0 | hi25 | – | – | 3.79 |
| W03_onpath_s0_Ds | True | 100 | 0.0193 | 0.133 | 0.141 | 0.102 | 0 | False | 0.0111 | 0 | – | 5.59 | 0 | 5.95 | 0.013 | 0.0107 | all solved | 7.14 | 1.78e-05 | 3.52 |
| W04_onpath_s0_Dh | True | 100 | 0.0172 | 0.12 | 0.141 | 0.102 | 0 | False | 3.41 | 0 | – | 1.9 | 0 | 6.13 | 0.0173 | 0.00133 | hi48 | – | – | 4.24 |
| W05_moving_s0_Ds | True | 100 | 2.05 | 0.203 | 0.167 | 0.124 | 0 | False | 0.652 | 0 | – | 6.75 | 0 | 8.1 | 0.0923 | 0.0819 | sf4,spr23 | 27.3 | 0.000906 | 5.08 |
| W06_moving_s0_Dh | True | 100 | 3.08 | 0.188 | 0.123 | 0.108 | 0 | False | 0.576 | 0 | – | 5.66 | 0 | 8.12 | 0.0986 | 0.000666 | hi294 | – | – | 7.07 |
| W07_multi_s0_Ds | True | 100 | 0.0292 | 0.201 | 0.04 | 0.0605 | 0.337 | False | 2.26 | 0 | – | 6.62 | 0 | 6.16 | 0.116 | 0.0949 | sf1,spr45 | 26.9 | 0.000907 | 4.38 |
| W08_multi_s0_Dh | True | 100 | 0.0063 | 0.16 | 0.0399 | 0.0672 | 0.307 | False | 5.33 | 0 | – | 5.04 | 0 | 6.64 | 0.11 | 0.00333 | hi319 | – | – | 5.77 |
| W09_combined_s0_Ds | True | 100 | 0.0817 | 0.204 | 0.142 | 0.0811 | 0 | False | 1.73 | 0 | – | 7.07 | 0 | 6.44 | 0.118 | 0.0947 | sf7,spr61 | 28.1 | 0.000461 | 6.27 |
| W10_combined_s0_Dh | True | 100 | 0.0158 | 0.137 | 0.142 | 0.0523 | 0 | False | 3.77 | 0 | – | 4.84 | 0 | 6.72 | 0.0936 | 0.00333 | hi271 | – | – | 6.3 |

Status abbreviations: hi = hard_infeasible, sf = soft_failed, spr = soft_priority_reject.

**Observations (Runtime, one seed each; no baseline in this table — arms A/B/C come in Stage 6).**

- **Perception and interference.** Every obstacle scenario perceives the obstacle and interferes with the path:
  - perceived minimum 5–12 cm;
  - truth gap 4–17 cm;
  - obstacle rows present on 100 % of ticks (furniture plus obstacles).
- **Hard (Dh) is almost never both feasible and active.**
  - When the row activates it is mostly `hard_infeasible`: 25 / 48 / 294 / 319 / 271 ticks. The node then falls back
    to the unchanged baseline solve.
  - Binding while solved: 0–0.33 % of ticks.
  - So in closed loop Dh is ≈ "A plus the extra solve cost".
  - The free-scene obstacle slack of 21 (W02) is NOT caused by circulation. h_min jumps from +0.37 to −0.10 m in one
    tick (a perception transient, recovered in 0.3 s). The row demands d = 26.7, is infeasible, and the fallback
    baseline solve absorbs the transient with family slack. Ds in W01 did not meet the transient (different
    trajectory).
- **Soft (Ds) is active and binding on 8–9.5 % of ticks in the moving, multi and combined scenarios** (1 % on-path).
  - s_c reaches 27–28: the row is mostly unmet in magnitude, because d saturates near L·d₁.
  - Obstacle family slack is never above the baseline + 9.1e-4 (safety priority holds).
  - Failed second solves: 4 / 1 / 7 per cell.
  - Priority rejections: 23 / 45 / 61 per cell.
  - On both, the node used the baseline command.
- **Progress.**
  - Static blocking (on-path) still stalls with both: 0.02 laps in 30 s.
  - Multi: 0.03 (Ds) / 0.006 (Dh).
  - Combined: 0.08 (Ds) / 0.016 (Dh).
  - Moving: 2.1 (Ds) / 3.1 (Dh) laps.
  - The EE keeps moving at about 0.2 m/s while the phase does not advance. "Stall" defined by EE speed is therefore 0
    everywhere: it is the wrong metric for this failure, which is motion without progress. Laps and the tracking error
    are used instead.
- **Clearance.**
  - Multi violates d_safe for 0.34 s (Ds) / 0.31 s (Dh), with truth gap 4.0 cm. Whether A does too: see Stage 6.
  - Other scenarios: no violation; no contact anywhere.
- **Cost.** Solve p95 is 4.8–7.1 ms for Ds (two solves) and 1.7–5.7 ms for Dh; circulation solve p99 is 3.4–7.1 ms.
  Every cell still holds 100 Hz.

### 2026-12-01 — Stage 6 (arms A/B/C/Dh/Ds) — DONE (runs); videos rendering

**Runs.**
- Seed 0, arms A/B/C (13 cells, `stage6/batch_s0.log`), plus Dh/Ds from Stage 5: all valid, 100 Hz, recorded.
- Paired pilot, seeds 1–2 × on-path / moving / combined × 5 arms (`stage6/batch_pilot.log`, `pilot_plan.txt`):
  30/30 valid.
  - P04 hung at start-up (the episode never started, the known ~10 % launch hang). The harness retried it automatically
    as P04r1, which is valid.
  - P04 is excluded from the paired summary and kept in the per-cell table.

**Tables.**
- `stage6/table_all.md` / `.json`: every cell plus a paired summary.
- `stage6/paired_signs.txt`: per-seed differences vs A.
- `stage6/table_s0.md`.

**Paired summary (mean [min, max] over seeds 0–2; n = 3, descriptive only):**

| scenario | seeds | metric | A | B | C | Dh | Ds |
|---|---|---|---|---|---|---|---|
| onpath | 0,1,2 | laps | 0.0174 [0.0167, 0.0178] | 0.0367 [0.0325, 0.0398] | 0.158 [0.157, 0.161] | 0.0185 [0.0172, 0.0206] | 0.0175 [0.0159, 0.0193] |
| onpath | 0,1,2 | trk_p50 | 0.12 [0.118, 0.121] | 0.141 [0.14, 0.142] | 0.267 [0.264, 0.272] | 0.12 [0.118, 0.121] | 0.132 [0.13, 0.133] |
| onpath | 0,1,2 | gap_mm | 141 [141, 142] | 138 [137, 139] | 139 [139, 139] | 140 [140, 141] | 142 [141, 142] |
| onpath | 0,1,2 | dsafe_s | 0 [0, 0] | 0 [0, 0] | 0 [0, 0] | 0 [0, 0] | 0 [0, 0] |
| onpath | 0,1,2 | slack_obs_max | 3.67 [2.99, 4.79] | 2.69 [1.9, 3.16] | 3.7 [0.00265, 7.44] | 7.9 [2.98, 17.3] | 1.1 [0.0111, 2.43] |
| onpath | 0,1,2 | jerk_p95 | 17.6 [17.2, 18] | 27.3 [27, 27.7] | 40.6 [29.2, 47.3] | 19.5 [18.2, 21.6] | 23.3 [20.1, 26.2] |
| moving | 0,1,2 | laps | 3.08 [3.05, 3.13] | 3.1 [3.09, 3.11] | 3.02 [2.02, 4.04] | 3.1 [3.08, 3.12] | 2.11 [2.05, 2.16] |
| moving | 0,1,2 | trk_p50 | 0.18 [0.17, 0.192] | 0.182 [0.179, 0.188] | 0.22 [0.21, 0.238] | 0.188 [0.181, 0.193] | 0.203 [0.169, 0.236] |
| moving | 0,1,2 | gap_mm | 132 [119, 142] | 126 [122, 132] | 153 [141, 161] | 89.3 [0.752, 144] | 167 [152, 183] |
| moving | 0,1,2 | dsafe_s | 0 [0, 0] | 0 [0, 0] | 0 [0, 0] | 0.494 [0, 1.48] | 0 [0, 0] |
| moving | 0,1,2 | slack_obs_max | 2.77 [0.532, 4.11] | 1.79 [0.39, 4.02] | 2.21 [0.311, 4.55] | 4.03 [0.576, 8.41] | 4.15 [0.34, 11.5] |
| moving | 0,1,2 | jerk_p95 | 69 [65.4, 75] | 79.2 [73.5, 84.3] | 77.8 [76.7, 79.7] | 81.2 [70.7, 101] | 119 [115, 125] |
| multi | 0 | laps | 0.0015 [0.0015, 0.0015] | 0.0166 [0.0166, 0.0166] | 0.163 [0.163, 0.163] | 0.0063 [0.0063, 0.0063] | 0.0292 [0.0292, 0.0292] |
| multi | 0 | trk_p50 | 0.146 [0.146, 0.146] | 0.152 [0.152, 0.152] | 0.262 [0.262, 0.262] | 0.16 [0.16, 0.16] | 0.201 [0.201, 0.201] |
| multi | 0 | gap_mm | 39.9 [39.9, 39.9] | 36.5 [36.5, 36.5] | 38.9 [38.9, 38.9] | 39.9 [39.9, 39.9] | 40 [40, 40] |
| multi | 0 | dsafe_s | 0.348 [0.348, 0.348] | 0.307 [0.307, 0.307] | 0.325 [0.325, 0.325] | 0.307 [0.307, 0.307] | 0.337 [0.337, 0.337] |
| multi | 0 | slack_obs_max | 9.4 [9.4, 9.4] | 7.67 [7.67, 7.67] | 4.72 [4.72, 4.72] | 5.33 [5.33, 5.33] | 2.26 [2.26, 2.26] |
| multi | 0 | jerk_p95 | 54 [54, 54] | 56.4 [56.4, 56.4] | 38 [38, 38] | 54.4 [54.4, 54.4] | 117 [117, 117] |
| combined | 0,1,2 | laps | 0.0185 [0.0162, 0.0229] | 0.0315 [0.0237, 0.0392] | 1.19 [1.18, 1.19] | 0.0142 [0.00957, 0.0171] | 0.174 [0.0478, 0.392] |
| combined | 0,1,2 | trk_p50 | 0.131 [0.121, 0.139] | 0.148 [0.146, 0.149] | 0.229 [0.192, 0.271] | 0.133 [0.13, 0.137] | 0.236 [0.204, 0.286] |
| combined | 0,1,2 | gap_mm | 140 [136, 142] | 126 [102, 139] | 140 [138, 141] | 141 [139, 142] | 136 [128, 142] |
| combined | 0,1,2 | dsafe_s | 0 [0, 0] | 0 [0, 0] | 0 [0, 0] | 0 [0, 0] | 0 [0, 0] |
| combined | 0,1,2 | slack_obs_max | 2.14 [1.4, 2.84] | 7.05 [2.67, 11.9] | 3.02 [0.499, 5.65] | 3.83 [2.84, 4.88] | 2.42 [1.45, 4.07] |
| combined | 0,1,2 | jerk_p95 | 41 [35.6, 50.7] | 53.1 [48.6, 55.7] | 48.3 [42.7, 53.1] | 46.1 [36.9, 55.7] | 118 [112, 121] |

**Investigations.**
- **P09 near-miss.** Moving, seed 1, Dh: truth gap 0.75 mm. It is a perception dropout and the circulation row was
  inert throughout → F-8-153 (`stage6/P09_divergence.json`, `stage6/scripts/divergence_*`).
- **Ds jerk is genuine, not solver noise.** Measured directly on the published q̈_safe (`stage6/scripts/cmd_jerk.py`):
  - free scene: A 7.8 vs Ds 8.5 (p95);
  - combined: A 36.9 vs Ds 119.8.
- **Why the on-path stall is untouched.** φ has a median of 78–96 mm and ‖q̇‖ ≈ 1 rad/s during the stall, so the
  activation threshold φ < 0.9 mm is met on 0.2–1.6 % of ticks → F-8-154.
- **Multi-static.** The d_safe time is a spawn artefact present in every arm → F-8-152.
