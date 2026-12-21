# Perception-Driven Predictive Circulation for HOCBF-Based Obstacle Avoidance: final research report (TPPC v3)

Campaign `docs/framework_study/campaigns/tppc_final_20261219/`, 2026-12-19. Simulation only (Gazebo, FR3 model).

**Evidence labels:**
- **V**: verified in code or configuration;
- **D**: derived mathematically;
- **R**: recorded in a simulation run (seed 0, one run per cell unless stated);
- **I**: inferred;
- **H**: hypothesis;
- **U**: unverified.

Findings F-8-… are in `docs/framework_study/PROGRESS.md` §4; decisions D-8-… in §5.

**Contents:**
1. Research motivation
2. Problem formulation
3. Framework architecture
4. Perception assumptions
5. The HOCBF safety filter (complete formulation)
6. TPPC v3: complete derivation
7. Reactive versus predictive activation
8. Literature comparison
9. Experimental methodology
10. Results
11. Mathematical and experimental discussion
12. Limitations
13. Potential scientific contributions
14. Final algorithm recommendation and answers to the seven questions

---

## 1. Research motivation

A manipulator executes a task, here a closed path of the end-effector (EE) at constant phase rate. Unknown obstacles
appear in the workspace, static or moving. They are sensed online by one depth camera: there is no obstacle model,
no motion capture and no global planner. Two requirements conflict:
1. **Safety:** keep a clearance d_safe = 0.10 m between every robot link and every obstacle.
2. **Task preservation:** keep following the path and get back on it quickly.

A control-barrier-function (CBF) safety filter solves (1) reactively. It minimally modifies the nominal command so
that the barrier conditions hold. In front of an obstacle lying on the path, the minimal modification is to slow
down along the obstacle normal; the nominal keeps pulling forward, and the filter ends in a **stall** or a
**turn-back** (a boundary equilibrium; Gonçalves et al., Wei et al.). In this framework the HOCBF-only filter turns
back at every pass of the static ball and never gets past it (F-8-234).

**Circulation** adds a demand to move tangentially around the obstacle. TPPC makes the demand:
- **predictive:** activated when the task is predicted to come close to the tracked obstacle, not only when it is
  already close;
- **task-informed:** directed toward where the task leaves the obstacle;
- **integrated in the single safety QP** (v3), as a soft row.

**History:** seven formulations were studied (v0–v5 plus the baseline; full record in
`campaigns/tppc_unified_20261218/TPPC_COMPLETE_MATHEMATICAL_AND_EXPERIMENTAL_REPORT.md`). v3 was adopted as the
final research reference (D-8-7). This campaign:
- isolates the contribution of the **predictive activation** (reactive arm R vs predictive arm P);
- adds two scenarios, a faster obstacle and a non-spherical one;
- investigates the remaining limitations;
- reviews the literature;
- prepares hardware experiments.

## 2. Problem formulation

- **State:** joint positions q ∈ ℝ⁷ and velocities q̇. **Control:** the joint acceleration q̈. The torque is computed
  downstream by inverse dynamics.
- **Task:** a reference p_ref(s) for the EE, with s advancing at a fixed rate. The commander outputs a nominal
  acceleration q̈_nom (operational-space PD on the reference plus a null-space term) and publishes a **task preview**:
  the reference at K = 10 future instants τ_k ∈ (0, 1.5] s (V, `pentagon_qddot_commander.py`).
- **Obstacles:** unknown, observed only through depth images.
- **Objective (informal):** find q̈ at each tick (100 Hz) that:
  - keeps every perceived clearance ≥ d_safe, with the other state constraints (joint, velocity, self-collision,
    singularity);
  - stays close to q̈_nom;
  - when the task is predicted to conflict with an obstacle, moves the closest robot point around the obstacle so
    that the task can continue.
- **Constraints of the research design (user):**
  - no MPC, no second QP, no planner, no obstacle model;
  - no change to the safety gains, the perception or the nominal controller.

## 3. Framework architecture

```
 depth camera (90 Hz) ─► real_time_distance: per-control-point distances d̂ᵢ, normals n̂ᵢ, closest points,
                         obstacle tracking (velocity v̂_o)
 commander (task) ─────► q̈_nom  and the task preview {τ_k, P_k}
                                 │
 cbf_safety_filter (100 Hz) ─────┤ HOCBF rows (obstacle, self-collision, joint limit, singularity), soft
                                 │ hard boxes (acceleration, velocity envelope, position braking), slew
                                 │ + TPPC v3: engagement w (prediction), tangent t̂, ONE soft circulation row
                                 ▼
                          one OSQP solve ─► q̈_safe ─► inverse dynamics ─► torque controller
```

- **Research architecture** `REF_TPPC_NO_LINK_SPEED` (D-8-6; `refactoring/TPPC_REFERENCE_CONFIG.md` §00): the
  reference architecture of D-8-5 with the Link Speed Cap off.
- **Shipped and hardware defaults are untouched:** `tppc_formulation: 'bias'`, `link_speed_rows_enabled: true`,
  `tppc_activation: 'predictive'`.

## 4. Perception assumptions

**What the filter receives, per control point (CP) i (V, `utils/distance_engine.py`, `perception_msgs.py`):**
- the perceived gap d̂ᵢ: the Euclidean distance from the CP sphere to the nearest **visible** obstacle pixel;
- the unit normal n̂ᵢ;
- the obstacle's closest point oᵢ;
- the tracked obstacle velocity v̂_o.

**Assumptions:**

| assumption | status |
|---|---|
| A1: the obstacle surface nearest to each CP is visible to the camera | **violated** when a link approaches from the camera-hidden side. The perceived gap is then the gap to the nearest visible point, an over-estimate (F-8-235: 4.8 cm in V302r1). The engine does not implement Flacco et al.'s occluded-point rule (F-8-238). |
| A2: the self-filter removes the robot without removing nearby obstacle pixels | approximately; obstacle pixels within 0.16 m in front of the arm's modelled surface are deleted (F-8-21) |
| A3: obstacle velocity is constant over the 1.5 s preview | modelling choice of the prediction only; the barrier uses the tracked velocity |
| A4: perception latency is small against the obstacle's motion | capture age 30–80 ms at the filter (R, V302r1) |
| A5: ground truth is never a controller input | V: the truth node only writes `truth.npz` for evaluation |

## 5. The HOCBF safety filter (complete formulation)

**Decision vector (allocated):** x = [q̈ ∈ ℝ⁷; s_obs, s_sc, s_qlim, s_sing, s_cap, s_spd, s_ssb; s_c] ∈ ℝ¹⁵.
- With the Link Speed Cap off, s_cap, s_spd and s_ssb appear in no row. A decoupled column with cost ρs² and s ≥ 0
  has optimum s = 0 and does not affect q̈ (D).
- So the effective variables are q̈, the four family slacks and s_c: 12.

**Objective:**

    min_x  ½‖q̈ − q̈_nom‖² + ½(ρ_obs s_obs² + ρ_sc s_sc² + ρ_qlim s_qlim² + ρ_sing s_sing²) + ½ρ_c s_c²
           ρ_obs = 1000, ρ_sc = 20000, ρ_qlim = 200, ρ_sing = 2000, ρ_c = 100

### Soft HOCBF rows

- **Obstacle** (one row per CP and cluster, typically 20–24, at most 31):

      aᵢᵀq̈ + mᵢ s_obs ≥ −(k₁ ḣᵢ + k₀ max(h̄ᵢ, h_pen) + ċᵢ + κ_lb,i),     aᵢ = J_{p,i}ᵀ n̂ᵢ,

  - h̄ᵢ = d̂ᵢ − d_safe − (margins: perception uncertainty, latency, velocity standoff, approach gate);
  - ḣᵢ = n̂ᵢᵀ(J_{p,i} q̇ − v̂_o);
  - k₀, k₁ from a distance zone ladder;
  - ċᵢ = n̂ᵀJ̇_p q̇ (the drift);
  - κ_lb,i: the measured geometric second-order term (`hocbf_geometric_term: measured`);
  - obstacle acceleration taken as zero.
- **Self-collision:** aⱼᵀq̈ + s_sc ≥ −(10.5 ḣⱼ + 25 hⱼ + ċⱼ), with h = capsule gap − 0.02 m.
- **Singularity:** ∇σᵀq̈ + s_sing ≥ −(10.5 ḣ + 25 h + ċ_σ), with h = σ_min(J̃) − 0.05.
- **Joint limits:** ±q̈_k + s_qlim ≥ −(10.5 ḣ_k + 25 h_k).

### Hard bounds

The identity block of OSQP's A:

    lb(q, q̇) ≤ q̈ ≤ ub(q, q̇)     acceleration limits ∩ flat velocity cap (0.7 q̇_max) ∩ firmware velocity envelope
                                ∩ position braking √(2·0.6·a_b·(q_max − 0.05 − q))
    |q̈ − q̈_prev| ≤ δ_eff         slew rate; yields to the state box when the two are disjoint
    s ≥ 0

**Fallback:** if OSQP fails, q̈ = clip(−3 q̇, state box ∩ slew box). In this campaign it never fired (§10).

**Properties (D):**
- The QP is strictly convex in q̈ and in each priced slack, so the solution is unique.
- It is always feasible except when the hard boxes are empty; the slew yields to the state box, so that case is
  handled.
- **No formal forward-invariance claim:**
  - the obstacle rows are soft;
  - perception is sampled, delayed and can be optimistic (§4);
  - the barrier is evaluated on discrete ticks.

## 6. TPPC v3: complete derivation

### 6.1 Selected control point and local geometry

- At each tick TPPC uses **one** CP: the one with the smallest perceived barrier h̄ among the obstacle rows (V,
  `tppc_geom`). That gives its position p, point Jacobian J_p, normal n̂ (from the obstacle toward the robot),
  closest obstacle point o, tracked velocity v̂_o, and offset = d_centre − d̂.
- **Local sphere model, for direction only:** centre c₀ = o − r_o n̂, with r_o = 0.05 m. It is never used in a
  safety row.
- Tangent-plane projector P_n = I − n̂n̂ᵀ.

### 6.2 Relative tangential velocity and its dynamics

For a unit tangent t̂ ⟂ n̂:

    v_t = t̂ᵀ(J_p q̇ − v̂_o)

    v̇_t = t̂ᵀ(J_p q̈ + J̇_p q̇ − a_o) + ṫᵀ(J_p q̇ − v̂_o)                                        (D)

The implemented form takes two approximations:
- **(i) locally frozen tangent**, ṫ = 0;
- **(ii) zero obstacle acceleration**, a_o = 0.

Then:

    v̇_t ≈ cᵀq̈ + t̂ᵀJ̇_p q̇,          c = J_pᵀ t̂ ∈ ℝ⁷

The **mapped** acceleration J_p q̈ is the only part the QP controls; J̇_p q̇ is the drift (V, `jd` in the study log).

**Size of the neglected terms (D):**
- For a tangent turning on a sphere of radius R, ṫ ≈ −(v_t/R) n̂ + (turn of the selected direction), so
  ṫᵀv_rel ≈ −(v_t/R)·n̂ᵀv_rel. This vanishes when circulating at constant gap and grows with the closing speed.
- The tangent is additionally low-pass filtered (τ = 0.3 s), which bounds the selection part of ṫ by its rate.
- a_o is not measured; for the oscillating obstacles of M1/M2 its peak is (2π/T)²·A, about 0.24 / 0.95 m/s² (D, for
  A = 0.60 m, T = 10 / 5 s). The circulation demand ignores it; the obstacle rows also take a_o = 0.

### 6.3 Desired tangential acceleration

    a_des = clip( k_c (v_c − v_t), −a_max, a_max ),       k_c = 3 s⁻¹,  v_c = 0.25 m/s,  a_max = 2.5 m/s²

This is a first-order relative-speed loop with time constant 1/k_c ≈ 0.33 s. When v_t > v_c the demand is negative:
it only forbids the circulation from braking harder than a_des.

### 6.4 The circulation row

With r = a_des − t̂ᵀJ̇_p q̇ and the residual e(q̈) = cᵀq̈ − r:

    √w · (cᵀq̈ − r) + s_c ≥ 0,      s_c ≥ 0,      cost ½ρ_c s_c²,  ρ_c = 100 (rad/m)²

**Exact elimination of s_c (D):** at the optimum, s_c = √w·max(0, −e(q̈)), so v3 is equivalent to

    min ½‖q̈ − q̈_nom‖² + ½Σρ_g s_g² + ½ (w ρ_c) · [r − cᵀq̈]₊²       s.t. the safety rows and boxes

a **squared hinge** on the tangential shortfall, weighted by the engagement w. Consequences:
- **w = 0 deactivates the row exactly.** The row is then 0·q̈ + s_c ≥ 0, met by s_c = 0 at zero cost, and the QP
  is the HOCBF-only QP (V, unit test `test_zero_weight_row_reproduces_the_family_qp…`).
- **Fixed sparsity:** the row and the s_c column are always allocated. When TPPC is idle the row is written
  −s_c ≤ +∞ (V, `augment_row`).
- **Free-space solution:** if no other row is active and e₀ = cᵀq̈_nom − r < 0, then
  Δq̈ = −e₀·wρ_c c/(1 + wρ_c‖c‖²). It realises the fraction wρ_c‖c‖²/(1 + wρ_c‖c‖²) of the shortfall: about 95 % at
  the median ‖c‖ ≈ 0.45 m/rad with w = 1.

### 6.5 Prediction and engagement (predictive activation)

**Task preview carried to the CP:** G_k = p + (P_k − p_ee), k = 1..K. This is exact for a translation and an
approximation otherwise (D).

**Obstacle prediction:** c(τ) = c₀ + v̂_o τ (constant velocity).

**Predicted margin at each preview point:**

    m_k = min( ‖G_k − c(τ_k)‖ , dist(c(τ_k), segment G_{k−1}G_k) ) − r_o − offset

- The segment term is used only when the closest point is interior.
- The offset makes m equal the perceived gap at the CP, at τ = 0.

**Predicted barrier and engagement:**

    ĥ = min_k m_k − d_safe,
    w_target = smoothstep((h_e − ĥ)/h_e),  h_e = 0.10 m,  smoothstep(x) = 3x² − 2x³ on [0, 1]
    w ← clip( w + clip(w_target − w, ±4·Δt), 0, 1 )                    (rate limit 4 s⁻¹)

w → 1 when the task is predicted to come within d_safe; w → 0 when it is predicted to stay h_e clear.

### 6.6 Tangent selection

1. **Exit point.** Let k* = argmin m_k, and k_e = the first k ≥ k* with m_k − d_safe > h_e. Then
   r_goal = G_{k_e} − c(τ_{k_e}).
2. **Candidate direction, in order of preference:**
   - toward the exit: P_n r_goal;
   - otherwise, if the obstacle moves: −P_n v̂_o (go against the obstacle's motion);
   - otherwise the "fastest" tangent direction: the leading left singular vector of P_n J_p, oriented by the current
     motion.
3. **Smoothing.** t̂ ← normalise(P_n((1−β) t̂_prev + β t̂_cand)), β = Δt/0.3 s.
4. **Commitment.** Below h̄ < 0.05 m the side never flips (cand·t̂_prev ≤ 0 is rejected).
5. **Reset.** The tangent is cleared when w = 0.

### 6.7 Complete v3 QP

    min_{q̈, s, s_c}  ½‖q̈ − q̈_nom‖² + ½Σ_g ρ_g s_g² + ½ρ_c s_c²
    s.t.   HOCBF rows (§5), hard boxes and slew (§5),
           √w (cᵀq̈ − r) + s_c ≥ 0,   s_c ≥ 0

**Size:**
- one QP per tick;
- 15 allocated variables (12 effective);
- 1 + (≈ 24, at most 32) general rows;
- the identity block for the boxes.

**Solve time (R):** median ≈ 3 ms at 100 Hz (§10).

### 6.8 What a finite circulation price means

- The obstacle slack costs ρ_obs = 1000, the circulation slack wρ_c ≤ 100. When the two conflict, the circulation
  yields first, but **not lexicographically**.
- t̂ ⟂ n̂ in Cartesian space does not imply c ⟂ aᵢ in joint space, for the same CP or for others.
- The κ analysis (§11.3, F-8-237) shows that a step along c is strongly anti-aligned with some active obstacle row
  in 36–42 % of engaged ticks. In those ticks the obstacle slack is non-zero.
- **v3 therefore offers no strict priority of safety over circulation.** The cost is measured (§10–11), not hidden.

### 6.9 Algorithm

```
every QP tick (100 Hz):
  geom ← CP with min h̄ (p, J_p, n̂, o, v̂_o, offset);  prev ← latest task preview (≤ 0.2 s old)
  (ĥ_pred, k*, r_goal) ← predict_conflict(prev, p, o, n̂, v̂_o)
  h_drive ← ĥ_pred                 (predictive, P)   |   d̂ − d_safe   (reactive, R; §7)
  w ← rate_limit(smoothstep((h_e − h_drive)/h_e))
  if w > 0:  t̂ ← select_tangent(n̂, r_goal, v̂_o, J_p, q̇, h̄)
             c ← J_pᵀt̂;  v_t ← t̂ᵀ(J_p q̇ − v̂_o);  r ← clip(k_c(v_c − v_t), ±a_max) − t̂ᵀJ̇_p q̇
             row ← (√w c, √w r)
  else:      row ← inert
  q̈_safe ← OSQP(min ½‖q̈ − q̈_nom‖² + ½Σρ_g s_g² + ½ρ_c s_c²  s.t. HOCBF rows, boxes, slew, row)
```

**Implementation:**
- `utils/tppc.py::{predict_conflict, select_tangent}`;
- `utils/tppc_qp.py::{engage, circulation_terms, row_coeffs, augment_row, objective_row}`;
- `nodes/cbf_safety_filter.py::{_circ_init, _circ_step, _circ_qp}`;
- configuration `tppc_enabled: true`, `tppc_formulation: row`, `tppc_activation: predictive | reactive`.

**Parameters:**

| symbol | key | value | unit |
|---|---|---|---|
| h_e | `tppc_engage_margin` | 0.10 | m |
| r_o | `tppc_obstacle_radius` | 0.05 | m |
| K, horizon | `task_preview_points`, `task_preview_horizon_s` | 10, 1.5 | –, s |
| k_c | `tppc_gain` | 3.0 | s⁻¹ |
| v_c | `tppc_speed` | 0.25 | m/s |
| a_max | `tppc_max_accel` | 2.5 | m/s² |
| τ_turn | `tppc_turn_tau` | 0.3 | s |
| h_commit | `tppc_commit_margin` | 0.05 | m |
| ρ_c | `tppc_circ_rho` | 100 | (rad/m)² |
| w rate | (code) | 4 | s⁻¹ |

## 7. Reactive versus predictive activation

**The reactive arm (R)** changes one quantity: the barrier value fed to the smoothstep.

    P (predictive, v3 as run):  h_drive = ĥ_pred = min_k m_k − d_safe     (task preview × constant-velocity obstacle)
    R (reactive):               h_drive = h_now = d̂(t) − d_safe            (current perceived gap of the selected CP)

**Identical in R and P (V; `tppc_qp.engage`, unit test
`test_reactive_activation_keeps_the_tangent_law_given_the_same_state`):**
- the smoothstep, h_e and the rate limit;
- the preview read and the exit point (hence the tangent);
- the speed law, ρ_c, and all safety rows.

**R is therefore "reactive activation"**, not a non-predictive algorithm: its tangent still uses the preview.

**Relation between the two (D).** At τ = 0 the preview starts at the CP itself (G₀ = p), and m at the CP equals d̂.
So when the preview point τ₁ is close to the present, ĥ_pred ≤ h_now + O(motion over τ₁). P is therefore never
later than R for an approaching obstacle. P engages earlier by roughly the time the task takes to reach the
conflict, up to the 1.5 s horizon, and it can engage when the CP is still far away. R engages only inside
d_safe + h_e = 0.20 m of perceived gap.

**Recorded on the existing logs (R, before the new runs):**
- In the predictive cells w is engaged (> 0.05) 63–77 % of the episode.
- 16–19 % of the engaged time has a current perceived gap ≥ 2h_e = 0.20 m, i.e. engagement carried by the prediction
  only.
- ĥ_pred < h_now on 93–98 % of engaged ticks.

---

## 8. Literature comparison

Summary of `LITERATURE_REVIEW.md` (three references read in the primary text; the others at abstract level).

| | Gonçalves et al. (TCST 2024) | Wei et al. (arXiv 2410.19159) | Flacco et al. (ICRA 2012 / JIRS 2015) | **TPPC v3** |
|---|---|---|---|---|
| obstacle knowledge | analytic, known | convex primitives, known / Vicon | none (depth) | none (depth) |
| level | velocity | joint acceleration (HOCBF) | velocity | joint acceleration (HOCBF) |
| circulation direction | fixed skew-symmetric Ω (config. space) | c = Φa, fixed skew-symmetric (joint space) | — | Cartesian t̂ at the CP toward the preview exit, c = J_pᵀt̂ |
| activation | β(distance) | d(h, ‖q̇‖): near the boundary and at low speed | — | predicted task–obstacle conflict |
| hard / soft | hard | hard | — | soft |
| dynamic obstacles | no | tracked (Vicon) | yes (humans) | tracked from depth |
| guarantees | yes, under assumptions | yes, under assumptions | no | none claimed |
| hardware | no | FR3 | KUKA LWR + Kinect | not yet |

**Established:**
- circulation constraints in CBF-QPs (Gonçalves; Wei for HOCBF on the FR3);
- depth-space distances (Flacco);
- point-cloud CBFs;
- predictive CBFs on the robot's own trajectory (Breeden & Panagou).

**Combination not found in the checked sources (I, provisional):**
- activation by a **predicted task–obstacle conflict**;
- a **Cartesian, task-informed direction at the closest point**;
- **no obstacle model**, in one soft HOCBF QP.

A systematic database search is still needed before any novelty claim.

---

## 9. Experimental methodology

*(Complete version in `CAMPAIGN_PLAN.md`; summary.)*

- **Configurations** (identical except as stated; verified per cell by `scripts/verify_cells.py`):
  - **A**: HOCBF-only, TPPC off (v0 shadow computed and logged, not applied);
  - **R**: v3, reactive activation;
  - **P**: v3, predictive activation (v3 as run).
- **Scenarios** (seed 0, 30 s episodes, scene `diag`, fixed before any result; `scenarios.yaml`):

| id | scenario | obstacle | why |
|---|---|---|---|
| S1 | `pentagon_on_path` | static ball (r 0.05 m) on the path | the static case (existing) |
| M1 | `pentagon_lateral_osc` | ball (r 0.06 m) oscillating along y across the path plane, A 0.60 m, T 10 s (peak 0.38 m/s) | the dynamic case (existing) |
| M2 | `pentagon_lateral_osc_fast` | M1 at T 5 s (peak 0.75 m/s) | a different speed |
| X1 | `pentagon_on_path_box` | static box 0.08 × 0.18 × 0.08 m (long axis along y) at S1's position | a non-spherical, unknown geometry; the controller's r_o = 0.05 sphere is a direction model only |

- **The box:**
  - visual only in Gazebo (no collision geometry, like the ball);
  - the truth gap uses the exact signed point-to-box distance (`truth_geometry.surface_gaps`);
  - its length was reduced from 0.24 m to 0.18 m before any run, because the 0.24 m bar started inside d_safe at q0
    (0.086 m).
- **Reuse:** AS1, AM1, PS1, PM1 are the unified campaign's B01, B02, V301, V302r1. Verified identical: filter
  parameters, stage5 set, extra args, scenario and duration (`analysis/reuse_check.json`). They were re-scored with
  this campaign's scorer, identical field for field.
- **Validity:** QP rate ≥ 97 Hz; host on AC power (the runner waits); a completed episode; no leftover processes.
- **Metrics** (`scripts/hc_metrics.py`, `passage.py`, `activation_analysis.py`, `circ_analysis.py`):
  - **truth safety:** minimum gap, time below d_safe, maximum and integrated violation, contacts;
  - **tracking:**
    - temporal RMS, ‖x_ee − p_ref(t)‖;
    - geometric (contour) RMS and maximum: distance to the path curve;
    - % of time within 5 cm; progress ratio; coverage; laps; rejoin time;
  - **smoothness:** jerk p50 / p99; executed vs requested acceleration;
  - **circulation:** engaged fraction, v_t vs v_c, residual, s_c, w timing;
  - **QP:** rate, solve time, failures, fallbacks.
- **Side-neutral passage classes** (plan §5; base-side passes are not failures), with D_req = obstacle half-thickness
  + hand radius + d_safe:
  - `unsafe`: truth below d_safe;
  - `passage`: passed, off-path ≤ D_req + 0.10 m, ≤ 45° of free arc skipped, rejoined ≤ 3 s;
  - `passage_large_deviation`: passed, but deviation or shortcut beyond those bounds;
  - `yield`: not passed, the obstacle left, rejoined;
  - `blocked`: not passed, the obstacle still there.

  The side and the depth toward or away from the base are reported **descriptively**.
- **Spread yardstick** (REF repeats, from the earlier campaigns; not a confidence interval): S1 contour RMS ±1.5 cm;
  M1 ±2.8 cm, minimum clearance ±1.4 cm.

## 10. Results

All figures are from the twelve cells of record (seed 0, one run each). The full tables are generated by
`scripts/final_tables.py` into `analysis/final_tables.md` and `analysis/final_summary.csv`. Every cell passed the
validity gate: QP rate 99.6–100.0 Hz, 0 solver failures, 0 fallbacks, and the configuration flags verified in the
live parameter dump (`analysis/verify_cells.json`: no link-speed rows, the formulation and activation as declared).

### 10.1 Safety (R; truth only)

| | S1 static ball | M1 ball 0.38 m/s | M2 ball 0.75 m/s | X1 static box |
|---|---|---|---|---|
| **A** HOCBF-only | 0.142 m | 0.105 m | 0.255 m | 0.118 m |
| **R** reactive | 0.127 m | **−0.039 m**: contact; 1.84 s below d_safe, max 138.7 mm | 0.236 m | **0.095 m**: 0.26 s, 4.6 mm |
| **P** predictive | 0.112 m | **0.077 m**: 0.61 s, 22.9 mm | 0.250 m | **0.058 m**: 2.02 s, 41.9 mm |

- **HOCBF-only keeps d_safe in all four scenarios.** Each v3 activation violates it in two of four.
- **Other safety checks are clean** in all twelve cells: no self-collision below margin (minimum 0.027 m, PX1), no
  joint-limit violation, no reflex trip.

The causes of the four violations are §11.1.

### 10.2 Obstacle passage (R; side-neutral classes, §9)

| | S1 | M1 | M2 | X1 |
|---|---|---|---|---|
| A | 0/5 passed, 5 blocked | 3/3 passed (1 clean, 2 large dev.) | 0/1, 1 blocked | 0/5, 5 blocked |
| R | 1/4 (large dev.), 3 blocked | 1/3, 1 blocked, 1 unsafe | 1/2 (large dev.), 1 blocked | 1/2 (large dev.), 1 unsafe |
| P | **5/5** (all large dev., base side) | 1/3, 1 blocked, 1 unsafe | 1/2 (large dev.), 1 blocked | 1/3, 1 blocked, 1 unsafe |

- **No cell has a clean passage under the plan's bounds**, except one HOCBF-only pass on M1, which happens with a
  moving obstacle.
- **Every v3 passage is a large deviation.**
  - Off-path up to 0.23–0.86 m.
  - On S1 and X1 the hand skips up to 157–165° of free arc (P on S1; R on X1). This is a chord through the inside of
    the path.
- **The side is descriptive only:** v3's passes are base-side in S1, M1 and X1. In M2, R passed in the path plane
  outside the circle, P on the base side.

### 10.3 Task preservation (R)

| contour RMS / within 5 cm / on-path laps | S1 | M1 | M2 | X1 |
|---|---|---|---|---|
| A | 0.104 m / 53 % / 1.74 | 0.169 / 43 % / 2.01 | 0.485 / 16 % / 0.92 | 0.123 / 40 % / 1.38 |
| R | 0.132 / 38 % / 1.19 | 0.167 / 41 % / 1.93 | 0.491 / 15 % / 0.86 | 0.285 / 19 % / 0.72 |
| P | 0.142 / 33 % / 1.54 | 0.168 / 41 % / 1.91 | **0.364** / 11 % / 0.65 | 0.329 / 10 % / 0.30 |

- **Temporal RMS:**
  - A 0.195 / 0.232 / 0.569 / 0.215 m;
  - R 0.165 / 0.232 / 0.564 / 0.423;
  - P 0.158 / 0.231 / 0.441 / 0.421.
- **Progress ratio:**
  - A 0.37 / 0.44 / 0.20 / 0.30;
  - R 0.26 / 0.42 / 0.19 / 0.15;
  - P 0.33 / 0.41 / 0.14 / 0.06.
- **Read against the spread yardstick** (S1 ±1.5 cm contour, M1 ±2.8 cm; not a confidence interval):
  - **S1:** v3 is worse than A on contour (+2.8 / +3.8 cm) and on laps. It is better on temporal RMS (−3 to −4 cm),
    because the hand keeps going instead of waiting.
  - **M1:** all three are inside the spread.
  - **M2:** P's contour (−12 cm) and temporal (−13 cm) RMS are the only v3 gains on tracking. They did **not**
    reproduce in the display rerun (§14.3: 0.481 m), so they are not a result. But P makes fewer
    on-path laps (0.65 vs 0.92) and spends less time within 5 cm. It stays nearer the path curve while covering less
    of it.
  - **X1:** both v3 arms lose most of the task (contour ×2.3–2.7, laps 0.72 / 0.30 vs 1.38). P's maximum deviation
    is 0.86 m.

### 10.4 Activation (R; `scripts/activation_analysis.py`)

| | S1 | M1 | M2 | X1 |
|---|---|---|---|---|
| engaged fraction (w > 0.05), R / P | 0.60 / 0.77 | 0.28 / 0.63 | **0.03** / 0.52 | 0.74 / 0.89 |
| w ≥ 0.5, R / P | 0.48 / 0.73 | 0.16 / 0.52 | **0.001** / 0.34 | 0.58 / 0.78 |
| engaged with current gap ≥ 0.20 m, R / P | 0.00 / 0.19 | 0.00 / 0.17 | 0.14 / 0.52 | 0.01 / 0.04 |
| lead, start of the w ≥ 0.5 run → truth minimum, median, R / P | 2.46 / 3.16 s | 2.34 / 0.63 s | – / 0.44 s | 1.09 / 0.12 s |

- **For the fast ball, reactive activation practically never engages** (w ≥ 0.5 for 0.1 % of the episode). RM2
  behaves like A: contour 0.491 vs 0.485 m.
- **On S1, P engages about 0.7 s earlier and reaches w = 1 before every encounter.** R reaches w = 0.78–1.0 at the
  minimum.
- **The X1 and M1 lead times of P are short because w drops out and re-engages just before the minimum.** On PM1 the
  drop-out came from a phantom on the gripper (F-8-236). In PX1 encounter 1 the lead is 2.2 s; the median is set by
  two late encounters.

### 10.5 Circulation and QP (R)

| | S1 R / P | M1 R / P | M2 R / P | X1 R / P |
|---|---|---|---|---|
| row binding (engaged ticks) | 0.92 / 0.85 | 0.70 / 0.59 | 0.62 / 0.56 | 0.95 / 0.93 |
| v_t median (target 0.25 m/s) | 0.17 / 0.25 | 0.21 / 0.23 | 0.20 / 0.21 | 0.15 / 0.17 |
| s_c max | 1.13 / 2.24 | 0.94 / 1.24 | 0.63 / 1.26 | 2.28 / 3.78 |
| obstacle slack max | 2.51 / 0.82 | 7.95 / 1.05 | 4.89 / 14.76 | 5.38 / 8.17 |
| paired effect (median share of the requested tangential change the row produces at fixed state) | 0.88 / 0.94 | 0.86 / 0.74 | – / 0.82 | 0.66 / 0.81 |

- **QP cost:** solve p50 2.9 (A) to 3.1 ms (P); p99 11–18 ms; 23.4–25.7 rows on average. The circulation row adds
  ≈ 0.1–0.2 ms at the median.
- **Jerk p99:** A 84 / 130 / 233 / 101 rad/s³; R 125 / 138 / 248 / 165; P 159 / 136 / 173 / 173.

### 10.6 Plots

In `plots/` (PNG and PDF; generated by `scripts/final_plots.py`):
- `timeseries_<S1|M1|M2|X1>`: truth clearance, contour error, engagement w and v_t against time, three
  configurations each;
- `computation`: solve time and QP rate.

### 10.7 Videos

All videos are in `~/franka_baseline_evidence/cbf_reactivity/tppc_final_20261219/videos/`. Each is three
synchronised panels, **HOCBF-only | Reactive Activation | Predictive Activation**, with:
- the same camera, synchronised simulation time, and the nominal circle drawn;
- in each panel: control point (white), obstacle normal (cyan) and circulation tangent × w (magenta: applied in R/P;
  for A the v0 shadow, not applied), and the task direction (yellow);
- a strip below: truth clearance vs d_safe, path error, progress, w, v_t, circulation residual, QP and fallback.

`_full` is 30 s in real time. `_clip` is 6 s at half speed around the lowest truth clearance among the three panels.

| file | scenario | panels (cells) | what to look at |
|---|---|---|---|
| `final3_S1_full.mp4`, `_clip` | static ball | AS1 (record), RS1v (rerun), PS1 (record) | A stops in front of the ball 5×. P cuts under it on the base side 5×. R passes once |
| `final3_M1_full.mp4`, `_clip` | ball 0.38 m/s | AM1 (record), RM1v (rerun), PM1 (record) | the ≈ 25–26 s encounter: P's 22.9 mm violation (camera-hidden side); RM1v's 0.079 m |
| `final3_M2_full.mp4`, `_clip` | ball 0.75 m/s | AM2v, RM2v, PM2v (all reruns) | the fast crossings. R barely engages (w strip). All three stay safe |
| `final3_X1_full.mp4`, `_clip` | static box | AX1v, RX1v, PX1v (all reruns) | A is blocked 5×. P dives under the box and goes below d_safe (0.031 m, 4.4 s) |

**About the panels:**
- Panels labelled "recording rerun" are the display-only second sample (§14.3), annotated with their own numbers.
- In the eight rerun renders, a Gazebo hover tooltip (the mouse pointer was resting over the render window) covered
  a fixed box of the raw frame for the whole video (y ≈ 355–405 px; the left edge depended on the pointer, x ≈ 638–781).
  The box was replaced by the same region of a clean render with the same camera: x 664–964 × y 348–412, and
  x 634–964 × y 350–410 for RM2v and PM2v. That region was replaced by the same region of a clean render of the
  same camera. The region is static floor and table edge: temporal std ≤ 2 grey levels in all four clean renders,
  including the moving ball's, and in a border strip of each rerun. The unpatched raws are in `videos/raw/unpatched/`.

---

## 11. Mathematical and experimental discussion

### 11.1 The safety-distance violations (§7.1 of the plan)

Four cells violate d_safe, all of them v3 cells. For each, the controller's own view at the truth minimum is
separated from the plant's.

| cell | truth min | perceived gap at that tick (all CPs) | demonstrated cause | evidence |
|---|---|---|---|---|
| **PM1** | 0.077 m | 0.107–0.134 m | **obstacle self-occlusion**: the truth-nearest ball point faces away from the camera (158°); the nearest visible point is 4.8 cm farther (6.0 cm excluding grazing surfaces) | `analysis/probe/V302r1_*` (F-8-235) |
| **RM1** | −0.039 m (contact) | 0.16–0.30 m; w = 0 at the minimum | **self-filter blind shell**: from 25.8 s to the minimum the ball lies within 16 cm in front of link 5, so its pixels are removed as robot. Our visible-point model gives a best-case perceived gap of 0.024 m at −0.039 m truth, and the logged 0.27 m is worse still | `analysis/probe/RM1_*` (F-8-240) |
| **PX1** | 0.058 m | ≥ 0.109 m | **obstacle self-occlusion of the box**: the perceived points for link 4 lie on the camera-facing +x face, 8.4–9.4 cm farther than the true nearest point, which is on the hidden −x / bottom edge. The visible-surface gap, excluding faces seen at more than 78°, is 6.0 cm larger than truth | bag `/cbf/per_link_distances`; `analysis/probe/PX1_*` (F-8-241) |
| **RX1** | 0.095 m (4.6 mm) | 0.096 m (accurate) | **soft obstacle row gave way**: obstacle slack up to 1.37 with w ≈ 0.9 | paired solves: the circulation row's share of the obstacle slack is median 0, max 0.067 (F-8-242) |

**What is demonstrated (R / D):**
- **In three of four violations, including the contact, the perceived clearance stayed above d_safe.** The
  controller could not see the violation.
- **The geometric mechanism is the same in all three:** the side of the obstacle facing the arm is not seen by the
  single camera. Our engine has no rule that fills the occluded space behind visible obstacle points (F-8-238).
  Flacco et al. do have one.

**Why only v3 cells (I; geometric, partly D):**
- **The camera faces the robot from x ≈ 2.0 m.** A pass on the base side puts the obstacle between the camera and
  the arm. The obstacle surface facing the arm then faces away from the camera, and that is where both failure
  modes live: self-occlusion and the 16 cm blind shell in front of a link.
- **HOCBF-only stays blocked in front of the obstacle,** on the camera side, so it never enters those regions.
- **This is a property of the sensor placement, not of the side chosen.** The side-neutral evaluation is kept (plan
  §4). The violations do not show that base-side passing is wrong. They show that the current perception cannot
  support it.

**What is not demonstrated:**
- velocity-estimation or capture-age causes (ruled out as distinctive in PM1; not distinctive elsewhere);
- an executed-versus-commanded acceleration cause: executed error RMS 0.6–1.0 rad/s² in the windows, comparable to
  the windows of the safe cells.

**The circulation's own share:**
- In **PX1**, the paired solves show the circulation row raising the obstacle slack by a median 0.046 (max 0.10) in
  the last second (F-8-243). This is a real trade-off.
- But the perceived gap never dropped below 0.109 m, so even zero slack would not have kept the truth gap. The
  violation is perception-dominated.
- In **PM1** the row was slack at the minimum (F-8-236). In **RM1** w = 0 at the minimum, so circulation was off.

### 11.2 Predictive versus reactive activation (§7.2)

| question | answer (R, one seed) |
|---|---|
| starts early enough? | P engages 3.2 s before the S1 minima, R 2.5 s. For the fast ball only P engages at all |
| fewer stops? | S1: P is blocked 0×, R 3×, A 5×. X1: P 1×, R 0×. M1 and M2: equal (1 each) |
| better passage? | S1: yes (5/5 vs 1/4). M1, M2: equal. X1: no (1/3 vs 1/2) |
| stays on after the conflict? | Tail after the minimum is ≤ 0.13 s in 22 of 26 encounters. Engaged with a current gap ≥ 0.20 m: P 4–52 % of engaged time, R 0–14 % |
| measurable advantage over reactive? | **only on the static ball (S1)**. On M2 it changes the motion where R does not, with mixed task metrics. On X1 it is worse than R on safety and on every task metric |

**Long engagement is not shown to be harmful in itself.** The violations' causes are in §11.1, and the
lingering engagement does not appear among them.

### 11.3 Coupling between circulation and the obstacle rows (§7.3)

The obstacle row of the selected CP has joint-space direction a = J_pᵀn̂. The circulation row has c = J_pᵀt̂. Then
aᵀc = n̂ᵀJ_pJ_pᵀt̂, which is not zero although n̂ᵀt̂ = 0.

| | S1 R / P | M1 R / P | M2 R / P | X1 R / P |
|---|---|---|---|---|
| κ_self median (same CP) | 0.03 / −0.05 | −0.16 / −0.02 | −0.12 / 0.07 | 0.00 / −0.02 |
| κ < −0.3 against an *active* obstacle row (engaged ticks with one) | 0.51 / 0.42 | 0.63 / 0.36 | 0.37 / 0.21 | 0.56 / 0.57 |

- **(D) At the selected CP the coupling is small in median:** |κ_self| > 0.3 in 22–38 % of engaged ticks.
- **The relevant coupling is with the other control points' rows:** the circulation direction opposes an active
  obstacle row by more than 0.3 in cosine in 21–63 % of engaged ticks.
- **(R) Where it matters, it shows in the slack:**
  - PX1's paired solves: median +0.046 obstacle slack with the row on;
  - S1 / M1 (F-8-237): median +0.003 to 0.007, max about 1.
- **(D) Conditions:** interference requires a second active obstacle row whose joint direction has a negative
  component along c, and a binding circulation row. The finite price ρ_c = 100 then buys tangential acceleration
  with obstacle slack, at the ratio set by ρ_c / ρ_obs and the row geometry.
- **Not attempted (plan §7.3):** an orthogonality constraint.

---

## 12. Limitations

1. **One seed, one run per cell.** Differences inside the spread yardstick are not results. The video reruns
   (§14.3) are a second sample only for display.
2. **Perception is the binding limitation of this study:**
   - obstacle self-occlusion and the self-filter blind shell explain three of four violations;
   - with the present engine (no occluded-space rule), no conclusion about v3's safety in base-side passages can be
     separated from perception.
3. **Truth-only evaluation of visibility.** The occlusion figures come from a geometric model (sampled surface,
   camera centre, a 78° grazing cut, CP spheres for the arm). The model is not a depth-image replay.
4. **Four scenarios on one path,** with one camera pose. M2 and X1 were chosen before any result, but they are not
   a sample of environments.
5. **Simulation only, with the link speed cap off.** The hardware configuration has never been simulated with v3
   (protocol B3).
6. **No formal guarantee.**
   - All HOCBF rows are soft with finite prices, and the circulation row trades against them (§11.3).
   - The squared-hinge equivalence (§6.4) is exact, but it is not a priority.
7. **The task-preservation metrics depend on the path.** Contour error, coverage and laps are defined for a closed
   circle.

---

## 13. Potential scientific contributions (I, provisional; LITERATURE_REVIEW.md §4)

**Candidate (not found in the sources checked, search not systematic):**
- predicted-conflict activation of a circulation term from the task preview and the tracked obstacle motion;
- a Cartesian tangent at the closest control point, chosen from the preview's exit point;
- the whole method on online depth distances without an obstacle model, as one soft row in one acceleration-level
  HOCBF-QP.

**What the evidence supports today:**
- (a) the formulation is simple, convex, cheap (≈ 0.1–0.2 ms) and exactly characterised: a squared hinge on the
  tangential acceleration error;
- (b) with predictive activation it turns "blocked" into "passed" against a static obstacle on the path (S1: 5/5
  vs 0/5), at the cost of large deviations;
- (c) predictive activation engages where reactive activation does not (fast obstacle).

**What it does not support:**
- task preservation (the passes are chords);
- safety benefits;
- generalisation to other shapes (X1).

**A paper built on this evidence** would present the method and a perception-limited simulation study. A
"perception-driven" claim needs the occlusion issue resolved first.

---

## 14. Final algorithm recommendation and answers

### 14.1 Answers to the seven questions (plan §13)

The pre-registered rules of `CAMPAIGN_PLAN.md` §8 decide questions 1 and 2. The rules and their outcomes:

1. **Does TPPC v3 provide a measurable advantage over HOCBF-only?** **Not supported under the pre-registered rule.**
   - **The rule:** more passages than A in at least two scenarios, not distinguishably worse on tracking in more
     than one, and no safety failure that A lacks.
   - **More passages:** met. P has more than A in S1, M2 and X1; R in S1, M2 and X1.
   - **Tracking:** failed. P is distinguishably worse in S1 (contour +3.8 cm, within-5-cm −20 points, against a
     1.5 cm / 4.8-point yardstick) and in X1 (+20.6 cm). R is likewise.
   - **Safety:** failed. P fails in M1 and X1, R in M1 and X1, and A has no failure.
   - The violations are reported with their perception errors (§11.1), not excused.
   - **What remains as an observation (R):** the static-ball passage, S1 5/5 vs 0/5.
2. **Does predictive activation provide a measurable advantage over reactive activation?** **Not shown under the
   pre-registered rule.**
   - **The rule:** P beats R beyond the yardstick on passage count or safety margin in at least two scenarios, and
     is not worse in the others.
   - **Where P beats R:** S1 passage (5 vs 1) and the M1 margin (0.077 vs −0.039 m).
   - **Where P is worse:** X1, on margin (0.058 vs 0.095 m) and on tracking.
   - **M2:** inside the yardstick.
   - **Observations (R):** P engages earlier and fully before the static ball; R practically never engages for the
     fast ball.
3. **Does the method generalise to unknown geometries and movements?** **Not demonstrated.**
   - **The box (X1):** both v3 arms lose most of the task and violate d_safe, while HOCBF-only stays safe and blocked.
   - **The fast ball (M2):** safe for all three, with mixed task results.
   - The controller's ball direction model (r_o = 0.05) is not the failure point. The perception of the box's hidden
     faces is.
4. **Is the formulation simple, interpretable and efficient?** **Yes (V / D / R).**
   - One soft row and one slack.
   - An exact squared-hinge interpretation.
   - No extra QP; solve-time median +0.1–0.2 ms; 0 fallbacks at 100 Hz.
5. **Are further algorithmic modifications necessary?**
   - **Not to the v3 control law, on this evidence.** Three of four violations are perception-dominated, and the
     fourth (RX1, 4.6 mm) is not attributable to the circulation row.
   - The one demonstrated control-side interaction, the row raising obstacle slack through other control points'
     rows (§11.3), is an open issue to present, not a change to make now.
   - **The essential remaining work is on perception:** an occluded-space rule (Flacco), and a review of the blind
     shell. That needs your approval, because the plan freezes perception.
6. **What is the potentially original contribution?** See §13: the predicted-conflict activation and the
   preview-based tangent, on perceived distances, in one soft HOCBF-QP row. It is a combination claim, pending a
   systematic search and a theorem or stronger evidence.
7. **Is the framework ready for controlled real-robot experiments?** **No.** The blockers are in
   `TPPC_REAL_ROBOT_EXPERIMENTAL_PROTOCOL.md` §8:
   - B1 perception occlusion and blind shell: now demonstrated, including a simulated contact;
   - B2 the hardware launch cannot enable the task preview;
   - B3 v3 never simulated with the hardware's cap-on configuration;
   - B4 one seed.

   **Conditions to proceed:**
   - B1 resolved and the twelve cells re-run;
   - the cap-on hardware configuration simulated;
   - then the protocol's phase 0 and 1 (static obstacle, conservative), with the abort criteria there.

### 14.2 Recommendation

**Freeze TPPC v3 (one soft circulation row, squared-hinge price ρ_c = 100, predictive activation) as the final
research method. No v6.**

- **Grounds for freezing:**
  - the freeze rule of `CAMPAIGN_PLAN.md` §8: §11 found no implementation bug and no mathematical inconsistency.
    The critical limitation it found is in perception, not in v3;
  - the formulation is simple and fully characterised;
  - its one clear empirical effect is the static-obstacle passage;
  - the failures found are not fixed by another control variant.
- **Grounds for not yet calling it validated:**
  - the safety violations of §11.1;
  - the X1 result;
  - the lack of any task-preservation gain.
- **The next step, if you approve it,** is the perception correction of F-8-238 / F-8-240, then the same twelve
  cells again. It is not implemented.

### 14.3 Video reruns (second sample, display only)

The eight new cells were rerun once with Gazebo state recording (F-8-245; plan §11 change 4). By the rule fixed
before the reruns, **the tables of §10 stay as they are**. The reruns are an unplanned second sample, shown here and
in the videos only.

| cell | record: truth min / t < d_safe / classes / contour RMS | rerun (`…v`) |
|---|---|---|
| RS1 | 0.127 m / 0 / 1 pass, 3 blocked / 0.132 | 0.130 / 0 / 1 pass, 3 blocked / 0.123 |
| RM1 | **−0.039 (contact)** / 1.84 s / 1 pass, 1 blocked, 1 unsafe / 0.167 | **0.079** / 0.53 s / 1 pass, 1 blocked, 1 unsafe / 0.189 |
| AM2 | 0.255 / 0 / 1 blocked / 0.485 | 0.251 / 0 / no obstructing encounter / 0.495 |
| RM2 | 0.236 / 0 / 1 pass, 1 blocked / 0.491 | 0.228 / 0 / 1 blocked / 0.465 |
| PM2 | 0.250 / 0 / 1 pass, 1 blocked / **0.364** | 0.229 / 0 / 1 blocked / **0.481** |
| AX1 | 0.118 / 0 / 5 blocked / 0.123 | 0.118 / 0 / 5 blocked / 0.123 |
| RX1 | **0.095** / 0.26 s / 1 pass, 1 unsafe / 0.285 | **0.087** / 0.68 s / 2 passes, 1 unsafe / 0.320 |
| PX1 | **0.058** / 2.02 s / 1 pass, 1 blocked, 1 unsafe / 0.329 | **0.031** / 4.40 s / 3 unsafe / 0.378 |

What the second sample changes in the reading (R):
- **Reproduced:**
  - HOCBF-only is safe and blocked in M2 and X1;
  - reactive activation passes the static ball 1 time in 4;
  - v3 violates d_safe in M1 (R) and in X1 (R and P). X1 with predictive activation is worse in the rerun.
- **Not reproduced:**
  - **P's M2 contour gain** (0.364 → 0.481 m, A 0.485 / 0.495). The one v3 tracking gain of §10.3 is therefore
    not robust, and it is withdrawn as a result;
  - **the M2 passages of R and P** (1/2 → 0/1).
- **The violations' causes in the reruns** (`analysis/probe/*v_*`):
  - **RM1v:** perceived 0.103 m at 0.079 m truth.
  - **RX1v:** perceived 0.096 m at 0.087 m truth.
  - **PX1v:** perceived 0.078 m at 0.031 m truth. Perception was 4.7 cm optimistic, but the controller did see a
    violation. The soft obstacle row gave way, with slack up to 6.1, and that slack is present with the circulation
    row off at the same fixed states (paired solves: median +0.007 from the row).
  - So on the box both mechanisms are at work: perception optimism and soft-row give-way. Neither is caused by the
    circulation row.


