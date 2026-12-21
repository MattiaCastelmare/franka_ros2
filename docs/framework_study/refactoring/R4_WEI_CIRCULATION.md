# R4 — Wei et al. circulation inequality as a literature baseline (2026-12-01)

**Status:** IN PROGRESS. The live progress log is [`R4_WEI_PROGRESS.md`](R4_WEI_PROGRESS.md).
**Branch:** `experiment/cbf-reactivity`, HEAD `a8811ef` at start. The request named `19c2e57`; `a8811ef` is that
commit plus the F-8-147 / C-095 documentation only. Nothing will be committed.
**Evidence (host):** `~/franka_baseline_evidence/cbf_reactivity/wei_circulation_20261201/`.

**Reference.** Shiqing Wei et al. (author list in the PDF) — *Collision Avoidance for Convex
Primitives via Differentiable Optimization Based High-Order Control Barrier Functions*. The scope is §VII-B only
(circulation inequality), with the FR3 settings of §VIII-A. PDF: `~/Git/DiffOpt-HOCBF-Pub/paper/Collision_avoidance_WEI.pdf`
(untracked in the authors' clone, SHA-256 in `stage0/official_repo_commit.txt`).

**Official code** (read only, never modified):

| Repository | Commit |
|---|---|
| `~/Git/DiffOpt-HOCBF-Pub` (github.com/shiqingw/DiffOpt-HOCBF-Pub) | `b0f0a11e4d84522ff327e1d577389f7dd6484f5e` |
| Scaling-Functions-Helper (smooth-min, scratch clone) | `aeceb2ba7b557fce916672082d4ad70e5f29a8ab` |
| HOCBF-Helper (CBF rows, scratch clone) | `9e7c5a29fcbc77b593677b0261677ee2f24dc701` |

**Labels:** V Verified, D Derived, I Inferred, U Unverified, R Runtime (as in `00_INDEX.md` §2).

This is a **literature comparator**, not a contribution. The integrated controller is a *Wei-inspired reproduction of
the circulation mechanism* inside our distance-based acceleration-level HOCBF-QP. It is **not** a reproduction of the
paper's complete controller: geometry, barrier and safety rows stay ours.

---

## 1. The method as published (paper) and as coded (official repo)

### 1.1 Paper (V, PDF pp. 7–10)

- **HOCBF-QP (32).** π(x) = argmin ‖u − u_n‖² subject to a(x)ᵀu ≥ b(x), with a = (L_g L_f^{m−1} h)ᵀ.
- **Spurious equilibria (Prop. 2).** If π(x) ∉ ∂U, an equilibrium of the closed loop satisfies either
  u_n(x_e) = u_e, or h(x_e) = 0. In the second case, (36) gives π = u_n − min(0, aᵀu_n − b)/(aᵀa)·a, the projection
  onto the hyperplane aᵀu = b.
- **Assumption 1.** X_e is closed, convex and known; g(x_e) has full column rank; ζ(x_e) = −g†f.
- **CHOCBF-QP (37).** Add the constraint c(x)ᵀ[u − ζ(P_Xe(x))] ≥ d(h(x), ‖x − P_Xe(x)‖), with:
  - c ⟂ a and c continuous;
  - d continuous and d(0, 0) > 0;
  - c = Φa, Φ a nonsingular skew-symmetric matrix (possible only for even n_u; for odd n_u, add a virtual component).
- **Prop. 3.** Equilibria of (37) satisfy u_n(x_e) = u_e, or d(h(x_e), 0) = 0 with u_n(x_e) = ζ(x_e) − ρc(x_e), ρ ≥ 0.
  The boundary equilibrium of (32) is therefore removed, but other equilibria can remain.
- **Prop. 4.** If (37) is feasible, π′ ∉ ∂U, a ≠ 0 and c ≠ 0, then π′ is continuous.
- **Joint-acceleration form (39).** ũ = q̈, X_e = {[q, 0] : q_l ≤ q ≤ q_u}, ζ = 0, so ‖x − P_Xe(x)‖ = ‖q̇‖ inside the
  joint limits.
- **Smooth minimum (38).** φ(h₁…h_K) = −(1/η)·ln((1/K)·Σ e^{−ηh_i}), evaluated with the log-sum-exp shift by h_min.
  The new CBF is ϕ = φ − φ₀ (φ₀ > 0 compensates the approximation error).
- **FR3 controller (43)** (§VIII-A):
  - one smooth-min HOCBF row ψ̇_{ϕ,1} ≥ −γ₂ψ_{ϕ,1};
  - the circulation row c(x)ᵀ[ũ − ζ] ≥ d(ϕ, ‖q̇‖), with d = d₁(1 − e^{d₂(ϕ−d₃)}) + d₄(e^{−(‖q̇‖/d₅)²} − 1);
  - six TCP linear-velocity HOCBF rows.
  - Example 1 (2-D double integrator) uses d = 1 − h − ‖v‖ instead.
- **Direction (VIII-A).** c = [0, −a₃, a₂, −a₅, a₄, −a₇, a₆]ᵀ (1-indexed), so joint 1 carries no circulation
  component.
- **Parameters (VIII-A):**

  | α₀ | γ₁ = γ₂ = γ_l = γ_u | η | φ₀ | d₁ | d₂ | d₃ | d₄ | d₅ | K |
  |---|---|---|---|---|---|---|---|---|---|
  | 1.03 | 20 | 5 | 0.3 | 600 | 2 | 0.02 | 0.1 | 10 | 15 (5 obstacles × 3 bodies) |

### 1.2 Official code (V, `eg1_fr3_circulation/polytope3_cpp_thread_smooth_min_osqp.py`, `test_settings_002.json`)

| Item | Paper | Official code | Label |
|---|---|---|---|
| smooth-min | Eq. 38, with 1/K | `sfh.getSmoothMinimumAndLocalGradientAndHessian`: `z = exp(−ρ(h−min))/K`, `F = −ln Σz/ρ + min`, `F_dh = z/Σz` (with 1/K) | V, identical |
| η | 5 | `rho` = **4** | V, differs |
| φ₀ | 0.3 | `f0` = 0.3 | V |
| row filter | — | only pairs with ρ(h − h_min) < 700 enter the smooth-min (overflow guard) | V |
| HOCBF row | ψ̇_{ϕ,1} ≥ −γ₂ψ_{ϕ,1}, incl. the Hessian term | `C[0] = f_dh @ a_i`, `lb[0] = −γ₂φ₁ − γ₁ϕ̇ − ḣᵀ F_dhdh ḣ − f_dh @ (ḣ-drift)` | V, identical |
| c | [0, −a₃, a₂, −a₅, a₄, −a₇, a₆] | `[0, −C[0,2], C[0,1], −C[0,4], C[0,3], −C[0,6], C[0,5]]` (0-indexed) | V, identical |
| u_e | ζ = 0 | `ueq = zeros` | V |
| d | d₁(1 − e^{d₂(ϕ−d₃)}) + d₄(e^{−(‖q̇‖/d₅)²} − 1), d₁ = 600, d₂ = 2, d₃ = 0.02 | `scaling·(1 − exp(1·(CBF − threshold)))`, scaling = **750**, d₂ = **1**, threshold = **0.001**, **no velocity term** | V, differs |
| activation | always | **time-gated**: only for `i·dt ≥ t_2 − 2` (= 13 s of a 35 s trajectory) | V, differs; not in the paper |
| hard/soft | hard | hard, `ub = inf`; the OSQP status is **not checked** (`u = results.x`) | V |
| velocity limits | TCP-velocity HOCBF rows | one-step TCP velocity bounds `J·dt·q̈ ∈ v_lb − v − J̇q̇·dt`, ±0.1 m/s; joint-velocity limits read but unused | V, differs |
| torque limits | ũ ∈ Ũ | rows `M q̈ ∈ τ_lb − nle … τ_ub − nle` | V |
| task | pick-and-place p₀…p₄ with a ball | a line trajectory p₀ → p₁ (hold) → p₂ past a 4-walled box; `dt` = 1/240 s; 35 s | V, differs |
| no-circulation baseline | (42), per-CBF rows | `polytope3_cpp_thread_osqp.py`: 15 individual HOCBF rows, no smooth-min, no circulation | V |

The two eg1 scripts therefore differ in **more than the circulation row**: the baseline has 15 individual rows, the
circulation script has one smooth-min row and the TCP-velocity rows (V, diff of the two files).

---

## 2. Our framework: where the mechanism attaches (V unless marked)

### 2.1 The QP, as it runs by default

- Decision vector x = [q̈ (7); s_family (7)]. The families are `obs, sc, qlim, sing, cap, spd, ssb`
  (`utils/cbf_state_rows.py` L1739–1741).
- Barrier rows are stored as `G = [−A | −e_group]`, `G x ≤ h_qp`, i.e.

      aᵢᵀq̈ + s_g ≥ −h_qp,i,    h_qp = k1·(A q̇_cbf − v_obs) + k0·h̄ + ċ (+ b_ff, κ when enabled)

  (`cbf_qp_assembly.py::build_row_rhs`; k0 = 25, k1 = 10.5).
- **aᵢ = n̂ᵢᵀJᵢ** (`ConstraintSnap.A`, rows of the 50 Hz snapshot). It is the **physical, unnormalised** coefficient
  of q̈ in ḧᵢ, in m/rad (D, `cbf_state_rows.py` L2069). Normalisation happens only in the optional P2 paths
  (`_solve` `_norm_family`, `RowSlackQP`) and never in `con.A`.
- Objective ½‖q̈ − q̈_ref‖² + ½Σρ_g s_g² (`build_qp_objective`). ρ_obs = 1000, ρ_sc = 20000. The obstacle slack is
  effectively unbounded (`obstacle_slack_max` 1e6). **Safety rows are soft by default.**
- Hard: the joint acceleration / velocity / position box, then the slew box (`_box_lb/_box_ub`, STEP 4).
- `_solve` (`nodes/cbf_safety_filter.py` L2002): persistent OSQP, re-`setup` only when the padded row count changes;
  on failure it BRAKES (`qp_failure_policy: brake`).

### 2.2 The five legacy tangential mechanisms (`TANGENTIAL_MECHANISMS_AUDIT.md`)

All five act only on q̈_ref (STEP 3b–3e), never on the rows. Gazebo switches:

| Mechanism | How it is switched in a Gazebo cell |
|---|---|
| tangential bias | `cbf_tangential_gain` (0 disables) |
| lateral evasion | `set:=lateral_evasion=false` |
| go-around | `set:=enable_go_around=true/false` (condition `full` has false) |
| outrun | `set:=outrun_evasion=false` (already false) |
| livelock | `set:=livelock_escape=false` |

`cbf_tangential_gain` is a node parameter not reachable through `set:=` in condition `full` (V,
`conditions.py::resolve` accepts only keys already in the condition's blocks). It is therefore added to the
`stage5_set:=` allow-list (§4).

---

## 3. Mapping and adaptations

The table separates **W** (Wei, as published) from **A** (our integration adaptation, with its reason).

| # | Element | Wei | Ours | Kind |
|---|---|---|---|---|
| 1 | control | ũ = q̈ (39) | q̈ is already the QP variable; the torque executor is unchanged | W |
| 2 | barrier | scaling-factor HOCBF h = α* − α₀ (dimensionless) | distance barrier h̄ᵢ = dᵢ − margins [m], our rows unchanged | A1: the user's constraint |
| 3 | safety rows | ONE smooth-min row replaces the K rows | **the individual rows stay**; no aggregate safety row | A2: the user's constraint; orthogonality to a_φ ≠ orthogonality to every aᵢ |
| 4 | aggregate set | all K robot–obstacle pairs | obstacle rows only (`group == G_OBS`); sc, qlim, sing, cap, spd, ssb are excluded from the aggregate but keep their rows | A3 |
| 5 | smooth-min | φ = −(1/η)·ln((1/K)·Σe^{−ηhᵢ}), ϕ = φ − φ₀, φ₀ fixed | the same operator with **φ₀ = ln(K)/η**, i.e. ϕ = −(1/η)·ln Σe^{−ηhᵢ} ∈ [h_min − ln K/η, h_min] | A4: with individual safety rows, the equilibrium of Prop. 2 is at h_min = 0, so ϕ must vanish there. A fixed φ₀ = 0.3 was tied to the paper's K = 15 and η = 5; our K changes as rows enter range. This choice also removes the jump of φ when far rows appear |
| 6 | a_φ | ∂ϕ/∂h · ∂h/∂q (F_dh @ aᵢ) | a_φ = Σ wᵢaᵢ, w = softmax(−ηh) over the obstacle rows (same weights) | W |
| 7 | direction | c = [0, −a₃, a₂, −a₅, a₄, −a₇, a₆] (1-indexed), fixed sign, unnormalised | identical, applied to the unnormalised a_φ | W |
| 8 | equilibrium input | ζ = 0 | ζ = 0; ‖x − P_Xe‖ = ‖q̇‖ (joint limits assumed not active) | W |
| 9 | activation d | d₁(1 − e^{d₂(ϕ−d₃)}) + d₄(e^{−(‖q̇‖/d₅)²} − 1) (paper form; dimensionless ϕ) | **the same function after a unit conversion with one length scale L:** d_ours(ϕ, v) = L·d_paper(ϕ/L, v). η_ours = η/L. The paper numbers are kept verbatim in the YAML; L is the only new constant | A5 (see §3.1) |
| 10 | time gate | none (paper); `t ≥ t₂ − 2` (code) | none (paper) | W (paper) |
| 11 | hard/soft | hard | `hard`: hard row (§3.2); `soft`: safety-priority two-solve (§3.3) | W / A6 |
| 12 | moving obstacles | the paper's guarantee assumes time-invariant barriers | rows keep their v_obs terms; no claim | — |

### 3.1 The length scale L (A5, D)

In the paper, h is the scaling factor of an ellipsoid of the robot (HAND/LINK7/LINK6) against a polytope or plane. Near
contact, for a quadratic scaling function the scaled ellipsoid grows like √α·r. Touching a wall at a gap δ therefore
needs α* ≈ (1 + δ/r)², so ∂h/∂δ ≈ 2/r and **one paper h-unit ≈ L = r/2 metres**.

- Over the three ellipsoids actually selected (`selected_bbs` = HAND 0.07/0.12/0.10, LINK7 0.07/0.07/0.14,
  LINK6 0.08/0.08/0.11), the geometric-mean radii are 0.094, 0.088 and 0.089 m, so **L ≈ 0.045 m** (D).
- With that conversion:
  - d₁L = 27 m/s², d₂/L = 44.4 m⁻¹ (so **d₁d₂ = 1200 s⁻², unit-free and unchanged**);
  - d₃L = 0.9 mm, d₄L = 4.5 mm/s², d₅ = 10 rad/s;
  - η/L = 111 m⁻¹.
- **This is a unit conversion, not a fit.** It is fixed before any closed-loop run. If the authors' environment runs,
  L is cross-checked numerically against their own α* (Stage 1).
- Consequence (D): at ‖q̇‖ = 0 the row activates (d > 0) only for ϕ < 0.9 mm. That reproduces the paper's intent: the
  circulation acts at the boundary equilibrium of Prop. 2, not as a far-field steering field.

### 3.2 `hard` (W, plus a logged fallback A6a)

- One row is appended to G: `[−c | 0]`, h = −d. Same P, q, box, slew, tolerances and slack layout as the baseline.
- Infeasible → **fallback to the unchanged baseline solve** (`_solve`). This is counted and logged as
  `hard_infeasible`, never as a successful hard solve. The fallback is an adaptation: the paper uses OSQP's iterate
  regardless.
- Hard circulation **can increase safety slack.** The obstacle rows are soft, so the QP can satisfy cᵀq̈ ≥ d by
  relaxing a row whose aᵢ is not orthogonal to c. This is measured, not assumed (Stage 3).

### 3.3 `soft` (A6b: safety-priority two-solve)

1. Baseline `_solve` (unchanged): q̈⁰ and family slacks s⁰.
2. If it solved: one extra decision variable s_c ≥ 0 (½ρ_c s_c²); the row cᵀq̈ + s_c ≥ d; each family slack capped
   0 ≤ s_g ≤ s⁰_g + tol. Every other row, box, slew and tolerance is unchanged.
3. Accept only if solved and the caps hold within the solver tolerance. Otherwise return q̈⁰ and log why.

Safety priority is lexicographic at the family level: no family's slack exceeds its baseline value. A cap on a
family's slack is not a per-row guarantee within the family; this is documented, not hidden. The cost is two solves.
ρ_c defaults to ρ_obs (1000), "the same price as an obstacle row" (declared, not tuned).

### 3.4 Degenerate cases (A7)

- ‖c‖ < `wei_circ_min_norm` (1e-6 m/rad): row not added, status `degenerate`. This happens when a_φ lies along
  joint 1, or when aᵢ cancel.
- No obstacle rows: row not added, status `inactive`.
- Exponent overflow guard: the exponent d₂(ϕ − d₃)/… is clipped at 50, so d ≈ −1.4e23 m/s², which is non-binding. A
  numerical guard, not a change of d where it matters.

---

## 4. Implementation plan (minimal; defaults OFF)

| Component | File | Change |
|---|---|---|
| C1 coefficient extraction | new `utils/wei_circulation.py` | `obstacle_rows(con, n_c)` → (A_obs, h_obs) straight from `con.A`, `con.h_bar`, `con.group == G_OBS` |
| C2 direction | same | `wei_direction(a)` = Φa, fixed |
| C3 activation | same | `activation(phi, qdot_norm, L, d1…d5)` with the overflow guard |
| C4 single-obstacle / C5 smooth-min | same | `aggregate(A, h, eta_paper, L)` → (ϕ, a_φ, w); K = 1 gives ϕ = h, a_φ = a |
| QP rows | same | `circulation_problem(...)` builds (P, q, A, l, u) for `hard` / `soft` from the baseline arrays (reuses `build_osqp_A`, `build_osqp_bounds`, `pad_rows_to_block`) |
| C6 node | `nodes/cbf_safety_filter.py` | at STEP 5, `if self._wei is not None: _solve_wei(...)`, else the untouched `_solve`; diagnostic topic `/NS_1/cbf_circulation_diag` (only when on); startup refusal with P2/row_l1/normalisation |
| config | `utils/config.py`, `config/fr3_control.yaml` | `wei_circulation: 'off'` (`off`/`hard`/`soft`) + `wei_circ_*` (paper numbers, L, ρ_c, tol, min_norm) |
| launch | `gz_cbf_stack.launch.py` | `stage5_set` allow-list: the `wei_*` keys and `cbf_tangential_gain`; diagnostic topic in `BAG_TOPICS` |
| tests | `test/test_wei_circulation.py` (+ launch-args test entry) | orthogonality, mapping, signs, activation, smooth-min stability, degenerate cases, hard/soft feasibility, slack priority, OFF identity |

No new dependency, no class hierarchy, no change to any existing row, gain, box, slack, tolerance or default.

## 5. Validation plan

| Stage | Content | Pass criterion |
|---|---|---|
| 1 | Run the official eg1 with and without circulation (their Docker image, built locally, no global change). Standalone Example 1 reproduction (double integrator, exact ellipse scaling barrier, symmetric start) with and without circulation; orthogonality, sign, activation, infeasibility and degenerate tests | the stall at (0, −2.8) and its escape are reproduced, or the discrepancy is documented |
| 2 | Unit tests per component (C1–C6) | all pass; earlier tests re-run after each component |
| 3 | QP: hard/soft on feasible, infeasible and degenerate cases, conflicting limits, multiple barriers, fallback; slack comparison | safety slack never above baseline in `soft`; hard slack increase measured |
| 4 | OFF ≡ baseline (offline replay, current install vs build 4/5); pytest 2323/35/9 and 211/0; offline replay cost of `hard`/`soft` | bit-identical OFF; same failure set |
| 5 | Gazebo progression: free → static blocking → moving crossing → multiple → DIAG combined, real depth at the end; the common configuration (§6) | valid cells at 100 Hz; no new safety event |
| 6 | Arms A/B/C/D-hard/D-soft; seed 0, then a paired pilot; 1x synchronised videos rendered afterwards | descriptive; no tuning between arms |

## 6. Common Gazebo configuration (all arms)

- State Governor ON; phase governor OFF; zone task fade OFF.
- Default safety formulation (family slack; no P2/P4/PIECE).
- `compute_opts=all`; multi executor; 100 Hz; RTF 0.3.
- `episode_start:=phase`, start_phase 0, start_track_err_max 0.05; `cbf_timing_diag=true`.
- Arms:

  | Arm | Legacy mechanisms | Circulation |
  |---|---|---|
  | A | all five OFF (`cbf_tangential_gain=0`, `lateral_evasion=false`, `livelock_escape=false`, `enable_go_around=false`, `outrun_evasion=false`) | off |
  | B | condition `full` as is (tangential 0.5, lateral evasion, livelock ON; go-around, outrun OFF) | off |
  | C | A + `enable_go_around=true` | off |
  | D-hard | A | `wei_circulation=hard` |
  | D-soft | A | `wei_circulation=soft` |

## 7. Results

The chronological log, with every table, is in `R4_WEI_PROGRESS.md`. Evidence lives under
`~/franka_baseline_evidence/cbf_reactivity/wei_circulation_20261201/`; paths below are relative to it.

### 7.1 Verdict

**The method, integrated as specified, does not do what it does in the paper. Our static on-path stall is not removed.**
Labels: Runtime n = 3 paired seeds, plus Derived for the mechanism.

| Question | Answer | Label / finding |
|---|---|---|
| Reproduced in the authors' setting? | Yes. eg1: baseline stalls 0.406 m short; circulation reaches 6 mm; circulation row removed stalls 0.381 m short. Example 1 (double integrator): stall at (0, −2.8) without, escape with | Runtime, F-8-148 |
| OFF changes nothing? | Bit-identical on 42/42 replay comparisons; pytest failure set unchanged | Verified, F-8-149 |
| Does `hard` act? | Practically never. The row is infeasible on every activation offline (246/246) and on 25–421 ticks per Gazebo cell (then the baseline solve is used). Solved-and-binding on 0–1.07 % of ticks (13 cells). Closed-loop behaviour ≈ A | Runtime, F-8-150/154 |
| Does `soft` act? | Yes. It binds on 6.8–11.2 % of ticks in the moving, multi and combined scenarios (0.6–1.2 % on-path). The obstacle family slack stays ≤ baseline + 9.6e-4 (safety priority holds, at the solver tolerance). s_c reaches 23–28 m/s²: the demand is mostly unmet | Runtime |
| Static on-path stall resolved? | **No.** Laps vs A: Ds +0.0015 / −0.0002 / −0.0008, Dh −0.0006 / +0.003 / +0.001; go-around C +0.14 (3/3) | Runtime, F-8-154 |
| Combined (static + moving) | Ds more progress than A in 3/3 (+0.03…+0.38 laps), far below go-around C (+1.17, 3/3) | Runtime |
| Moving crossing | Ds −1 lap (3/3) with +25…+49 mm clearance (3/3); Dh ≈ A | Runtime |
| Smoothness | Ds command jerk p95 +40…+86 in moving / combined (3/3), +3…+9 on-path. Free scene: 8.5 vs 7.8 (not solver noise) | Runtime |
| Safety | No contact. d_safe time only in multi-static (spawn artefact, every arm, F-8-152) and in one Dh cell (perception dropout, circulation inert, F-8-153) | Runtime + Verified |
| Cost | Open-loop tick mean: off 0.85, hard 0.96, soft 1.26 ms (p99 1.4 / 2.4 / 2.3). Gazebo: every cell holds 100 Hz | Runtime |

### 7.2 Why it fails here (Derived + Runtime)

1. **Wei targets a boundary deadlock.** That is the equilibrium of Prop. 2: h = 0, q̇ = 0, nominal pushing straight into
   the barrier. With the paper's d after the unit conversion (§3.1), the row activates only for ϕ < L·d₃ = 0.9 mm.
2. **Our on-path stall is a different stall.** In every Ds and Dh on-path cell:
   - ϕ has a median of 78–96 mm and ‖q̇‖ ≈ 1 rad/s;
   - the arm keeps moving without phase progress;
   - activation occurs on 0.2–1.6 % of ticks.

   The circulation therefore never meets the situation it was designed for. This is a mismatch between mechanism and
   failure mode, not a parameter issue.
3. **When it does activate, it is too late and too strong.** Our obstacle rows are soft (family slack) and perceived
   with depth noise, so activation happens with h already below 0 (median −13 mm offline). There the exponential d
   saturates near L·d₁ = 27 m/s². Projected onto ‖c‖ ≈ 0.6, the demand along ĉ is 24–46 rad/s², above the slew box
   and often above the 10 rad/s² state box: hard is infeasible, and soft pays slack and jerk.
4. **What still helps a little:** in the combined scenario, the moving ball occasionally brings the arm to the
   boundary, where soft circulation pushes it sideways (3/3 seeds of small extra progress).

### 7.3 Videos (synchronised, 1x sim time, rendered after the headless runs)

> **Video retention (2026-12-20, C-130).** Kept: `onpath_5arms`, `combined_5arms`. The other videos named here were deleted; reasons and
> regeneration: [`TPPC_CLEANUP_SECOND_PASS.md`](../TPPC_CLEANUP_SECOND_PASS.md).

`videos/{onpath,moving,multi,combined}_5arms_sync_1x.mp4`: 3×2 grid A | B | C / Dh | Ds | legend, seed 0,
900 frames = 30.0 s from each run's episode start.
- Anchors come from the (wall, sim) clock pairs. In the combined scenario, they agree with the moving ball's visual
  appearance to within −0.4…+0.7 frames (`videos/sync_latency.txt`). Per-scenario anchors are in
  `videos/<scenario>_sync.json`.
- Static balls are drawn as markers at their ground-truth poses (as in `viz_opt_ab_20261201`).

### 7.4 Limitations

- n = 3 paired seeds (onpath, moving, combined) and n = 1 (multi, free). Sign counts are descriptive. The A/A noise
  floor (F-8-75) can separate 3-vs-3.
- Simulation only (Gazebo, DIAG, real depth). No hardware.
- **Paper parameters verbatim, not tuned.** A different L, d₃ or ρ_c might change the activation band. Tuning was
  out of scope by instruction, and would no longer be the published method.
- **Adaptations that may matter:**
  - A2: individual rows kept; the paper replaces them by one smooth-min row.
  - A1: distance barriers instead of scaling factors.
  - A4: φ₀ = ln K/η.

  A2 means c ⟂ a_φ but not ⟂ each row, so the hard row can raise obstacle slack (unit-tested; never observed in
  closed loop because hard was infeasible whenever active).
- The moving-obstacle case is outside the paper's guarantee (time-invariant barriers).
- The perception dropout of F-8-153 is a framework issue, independent of circulation.

### 7.5 Recommended commit structure (proposal only; nothing committed)

1. `experiment: opt-in Wei et al. circulation (wei_circulation off/hard/soft, default off)`. Contents:
   - `utils/wei_circulation.py`;
   - the `cbf_safety_filter.py` hunks;
   - `config.py`, `fr3_control.yaml`;
   - `gz_cbf_stack.launch.py` (allow-list + bag topic);
   - `test/test_wei_circulation.py`, `franka_simulation_experiments/test/test_wei_launch_args.py`.

   This is the one tested state.
2. `docs: R4 Wei circulation baseline (F-8-148…F-8-154, C-096/C-097)`. Contents:
   - `R4_WEI_CIRCULATION.md`, `R4_WEI_PROGRESS.md`;
   - `PROGRESS.md`, `CHECKPOINTS.md`, ch. 16.

Do not merge into `humble-mattia`. Do not commit anything from the evidence directory.
