# Task-Preserving Predictive Circulation (TPPC): complete mathematical and experimental report

Campaign `tppc_unified_20261218` (2026-12-18). Simulation only (Gazebo, FR3, DIAG scene).

This document is the single reference for every TPPC version developed so far (v0–v5). It is written to be read from
beginning to end. The shorter `TPPC_EXECUTIVE_SUMMARY.md` gives the state of the research on two pages.

**Evidence labels** (framework study convention, `00_INDEX.md` §2):

| label | meaning |
|---|---|
| V | Verified: read in code or in a log |
| D | Derived: follows mathematically from verified facts |
| I | Inferred: plausible from evidence, not proven |
| U | Unverified |
| R | Runtime: measured in a recorded run (here: one seed per scenario, n = 1) |

Code paths are relative to `franka_experiments/franka_experiments/`.

---

## Contents

1. Research problem and motivation
2. The HOCBF framework TPPC sits in (frozen architecture)
3. Mathematical foundations and notation
4. The TPPC versions, one by one (v0 … v5)
5. Mathematical comparison
6. Experimental methodology
7. Experimental results
8. Visual and qualitative analysis, video index
9. Scientific discussion
10. Recommended research direction

---

## 1. Research problem and motivation

### 1.1 The problem

A 7-DoF manipulator tracks a periodic Cartesian task: a time-indexed circle in the plane x = 0.40 m, centre
(0.40, 0, 0.45) m, radius 0.25 m, about 4 s per lap. An obstacle (a ball seen by a depth camera) either sits on the
path or moves across it.

The robot must:
1. never come closer than d_safe = 0.10 m to the obstacle (safety);
2. keep doing the task as much as possible (task preservation);
3. when the obstacle blocks the path, **go around it and come back**, rather than stop, back away or cut the circle
   (genuine circumvention).

### 1.2 Why a safety filter alone is not enough

The framework is an acceleration-level safety filter (chapter 2): at 100 Hz it solves a quadratic programme (QP)
that returns the joint acceleration q̈ closest to the nominal controller's q̈_nom, subject to high-order control
barrier function (HOCBF) constraints and hard joint boxes.

That QP's correction is a **minimum-norm** change of q̈. When only obstacle rows are active, the change lies in the
span of the rows' gradients aᵢ = J_{p,i}ᵀn̂ᵢ (D, KKT conditions with an identity Hessian). In Cartesian terms it is
mostly **along the obstacle normal**: the filter pushes the arm *away*, never *around*. Measured in this scene before
TPPC existed, 72–98 % of the path deviation near an obstacle pointed along n̂ (R, `utils/go_around.py` docstring).

The consequences seen repeatedly in this project (R, earlier campaigns):
- **Static obstacle on the path:** the arm stops in front of the ball and slides a little. The time-indexed
  reference keeps going, so the arm is pulled back around the circle and returns to the same block on every lap:
  "motion without progress".
- **Moving obstacle:** the arm withdraws 0.2–0.45 m toward its base while the ball passes, then returns.

Both behaviours are **safe** but **not task-preserving**. Safety and circumvention are different properties: a
filter can be perfectly safe by never reaching the task.

### 1.3 Retreat, shortcut and genuine circumvention

These terms are used precisely throughout (encounter-level definitions in chapter 6):

| behaviour | what happens | why it is not success |
|---|---|---|
| stop / wait | progress along the path stalls in front of the obstacle | the task is abandoned while blocked |
| retreat | the arm moves toward its base (−x) to keep clearance | large deviation, no progress |
| passing behind | the arm goes around, but only by a deep excursion toward the base | circumvention by retreat |
| shortcut | after an avoidance the arm rejoins a *later* part of the path by cutting through the circle interior | part of the task is skipped |
| **genuine circumvention** | the arm moves tangentially around the obstacle, keeps progressing, stays within a few cm of the base-side depth, and rejoins the path where it left it | the goal |

### 1.4 Predictive circulation

"Circulation" means adding a motion **tangential** to the obstacle, so the arm goes around it. It must be:

- **predictive**: start before the arm is pinned against the barrier. The commander's future reference, the task
  preview, tells whether the task *will* run into the obstacle;
- **task-preserving**: the chosen side and the speed of circulation should serve the task (advance along it, come
  back to it) rather than any side that merely increases clearance.

### 1.5 Intended contribution (hypothesis level)

TPPC is meant to be a **task-preserving predictive circulation layer** for acceleration-level HOCBF filters. Its
parts:
- engagement predicted from the task's own future reference;
- a circulation direction derived from the task;
- a formulation that lets circulation coexist with the HOCBF safety constraints without weakening them.

Whether any version achieves this is the subject of chapters 7–9. The answer so far is mostly negative, which is
itself a result.

---

## 2. The HOCBF framework TPPC sits in (frozen architecture)

### 2.1 Previous REF and the new `REF_TPPC_NO_LINK_SPEED`

| | previous REF (E0, D-8-5) | `REF_TPPC_NO_LINK_SPEED` (this campaign) |
|---|---|---|
| Link Speed Cap | on | **off** (`link_speed_rows_enabled=false`) |
| everything else | identical | identical |

Specification: `refactoring/TPPC_REFERENCE_CONFIG.md`. The previous REF stays reproducible (harness arm `REF`, all
keys unchanged). The shipped yaml defaults (physical robot) are unchanged by either.

**Why the Link Speed Cap was removed (user decision, 2026-12-18).**

The motivation is mathematical simplicity, and studying TPPC without a heuristic speed restriction:
- The cap's allowance v_allow = min(1.3, d_obs/0.10, d_sc/0.20) is a hand-made distance rule.
- It is linearised, its rate is written per 0.10 s, and it is blind to the direction of motion. It caps tangential
  speed exactly where circulation needs it.

The evidence (link_speed_ablation_20261218, n = 1 per scenario, R) is:
- about 9–10 fewer rows per tick (max 54 → 32);
- S1 unchanged (0.123 m);
- M1: 0.097 m, 2.9 mm below d_safe for 0.22 s. At that instant the cap would not have produced a row (speed
  0.31 m/s, allowance 0.65 m/s) and perception was 2.3 cm optimistic;
- in the logged REF runs every active cap row took its allowance from the **self-collision** gap, never from the
  obstacle;
- no circumvention with or without the cap.

The pre-registered decision rule of that campaign said "retain temporarily". The user removed the cap anyway, as an
explicit research choice. **This is not a claim that removing the cap is safe.**

### 2.2 The QP (as implemented, 100 Hz)

Decision vector, allocated: x = [q̈ ∈ ℝ⁷; s_obs, s_sc, s_qlim, s_sing, s_cap, s_spd, s_ssb] ∈ ℝ¹⁴.
- With the cap off, s_cap, s_spd and s_ssb appear in no row. A decoupled column with cost ρs² and s ≥ 0 has optimum
  s* = 0 and does not affect q̈* (D).
- So 11 columns matter: q̈ plus s_obs, s_sc, s_qlim, s_sing.

Objective (HOCBF only):

    min_x  ½‖q̈ − q̈_ref‖² + ½(1000 s_obs² + 20000 s_sc² + 200 s_qlim² + 2000 s_sing²)       q̈_ref = q̈_nom

**Soft constraint families** (rows built at the constraint rate from perception and kinematics; V, R10 audit):

| family | row (one per item) | items | slack price | purpose |
|---|---|---|---|---|
| obstacle HOCBF | aᵢᵀq̈ + mᵢ s_obs ≥ −(k₁ ḣᵢ + k₀ max(h̄ᵢ, h_pen) + ċᵢ + κ_lb,i), aᵢ = J_{p,i}ᵀn̂ᵢ | ≤ 22 control points | 1000 | keep the perceived clearance d̃ above d_safe plus margins (h̄ = d̃ − d_safe − margins) |
| self-collision HOCBF | aⱼᵀq̈ + s_sc ≥ −(10.5 ḣⱼ + 25 hⱼ + ċⱼ), h = capsule gap − 0.02 | ≤ 8 pairs | 20000 | no self-contact |
| singularity HOCBF | ∇σᵀq̈ + s_sing ≥ −(10.5 ḣ + 25 h + ċ_σ), h = σ_min(J̃) − 0.05 | 1 | 2000 | stay away from singular poses |
| joint-limit HOCBF | ±q̈_k + s_qlim ≥ −(10.5 ḣ_k + 25 h_k) | ≤ 7 | 200 | joint-position limits |

The obstacle gains k₀(d̃), k₁(d̃) come from a distance zone ladder.
- The margins inside h̄: perception uncertainty, latency, a velocity-dependent standoff, the approach gate.
- ḣ uses the tracked obstacle velocity.
- κ_lb is the measured geometric second-order term (`hocbf_geometric_term: measured`, R10).
- The obstacle-acceleration term is off.

**Hard constraints** (the identity block of OSQP's A; one interval per variable):

    lb(q, q̇) ≤ q̈ ≤ ub(q, q̇),
      ub = min( q̈_max,  (0.7 q̇_max − q̇)/Δ,  (0.7 v_fw(q) − q̇)/Δ,  (√(2·0.6·a_b·(q_max − 0.05 − q)) − q̇)/Δ )
      (acceleration limits, flat velocity cap, firmware velocity envelope, position braking; lb symmetric)
    |q̈ − q̈_prev| ≤ δ_eff        slew rate, yielding to the state box when the two are disjoint
    s ≥ 0

- **Rows per tick** (R, no-cap runs): 24–25 general rows on average, at most 32.
- **Fallback:** if OSQP fails, a braking command q̈ = clip(−3q̇, state box ∩ slew box).

### 2.3 What the framework does with a circulation term

Every TPPC version keeps these families, gains and prices **unchanged**. Two consequences matter for chapter 4:
1. **The QP owns safety.** Any circulation term must enter either the target (v0–v2), an extra soft row (v1, v3,
   v5) or the objective (v4). None changes a safety row, margin or bound.
2. **Soft rows share the objective.** A circulation term with finite price competes with the obstacle slack. Only
   v1's lexicographic second solve guarantees, at family level, that safety slack is never increased. v3–v5 trade
   that guarantee for a single solve with a 10× cheaper price (chapter 4.7).

---

## 3. Mathematical foundations and notation

### 3.1 Kinematics at a control point

- q, q̇, q̈ ∈ ℝ⁷: joint position, velocity, acceleration.
- **Control point (CP)** p: a point on a link sampled for distance queries (e.g. `fr3_link7#0`, `fr3_link8#2`).
  TPPC uses **one** CP per tick: the one whose obstacle row has the smallest barrier h̄.
- **Point Jacobian** J_p(q) ∈ ℝ^{3×7}: ṗ = J_p q̇.
- **Cartesian acceleration:** p̈ = J_p q̈ + J̇_p q̇. The **mapped** acceleration J_p q̈ is only the part the QP
  controls; J̇_p q̇ is the velocity-dependent drift.
  - A statement about "the CP's tangential acceleration" must include the drift. A statement about "what the QP
    changes" uses J_p only.
- **End-effector (EE)** x_ee: the task point (`fr3_hand_tcp`), with Jacobian J_ee. The task is defined at the EE; the
  obstacle acts at the CP. The two coincide only when the closest CP is the hand tip.

### 3.2 Obstacle geometry

- Perception gives, per CP, the closest obstacle surface point o, the unit normal n̂ (from the obstacle toward the
  robot), the perceived gap d̃ and the tracked obstacle velocity v_o.
- TPPC uses a **local sphere model for direction only**: centre c = o − r_o n̂ with r_o = 0.05 m. It is never used
  for safety.
- **Relative velocity:** v_rel = J_p q̇ − v_o.
  - Normal (closing) speed: n̂ᵀv_rel, negative when approaching.
  - Tangential: P_n v_rel, with the tangent-plane projector P_n = I − n̂n̂ᵀ.

### 3.3 HOCBF (second order)

- For a barrier h(q, t) ≥ 0 of relative degree 2, the HOCBF condition is ḧ + k₁ḣ + k₀h ≥ 0.
- With h = d − d_safe and d the CP–obstacle distance: ḧ = n̂ᵀ(J_p q̈ + J̇_p q̇ − a_o) + (curvature terms). Hence a
  row linear in q̈: aᵀq̈ ≥ −k₁ḣ − k₀h − (drift + curvature), with a = J_pᵀn̂.
- Forward invariance of {h ≥ 0} holds for the continuous system with the hard condition. In this implementation the
  rows are **soft** (slack priced 1000), perception is sampled and lagged, and margins are added. **No formal safety
  guarantee is claimed.**

### 3.4 Task preview

- The commander publishes, each tick, [stamp, p_ee, K, τ₁…τ_K, P₁…P_K] (V, `pentagon_qddot_commander.py`): its own
  reference at K = 10 future times τ_k ∈ (0, 1.5] s, advanced at the current phase rate.
- **Carried to the CP:** G_k = p + (P_k − p_ee). This is the task's future displacement applied rigidly to the CP
  (D: exact for a translation, approximate otherwise).

### 3.5 Predictive conflict and engagement (`tppc.predict_conflict`, v0–v5)

- Obstacle prediction: c(τ) = c₀ + v_o τ (constant velocity).
- Predicted margin at each preview point: m_k = min(‖G_k − c(τ_k)‖, segment distance) − r_o − offset, where
  offset = d_centre − d̃ makes m equal the perceived gap at the CP.
- Predicted barrier: ĥ = min_k m_k − d_safe, attained at k*.
- **Exit point:** the first k ≥ k* with m_k − d_safe > h_e, giving r_goal = G_{k_e} − c(τ_{k_e}).
- **Engagement:** w_target = smoothstep((h_e − ĥ)/h_e), h_e = 0.10 m.
  - w → 1 when the task is predicted to touch d_safe; w → 0 when it stays h_e clear.
  - w is rate-limited at 4 /s, so ramping fully on or off takes at least 0.25 s.

### 3.6 Circulation and the tangential speed law

- Circulation tangent t̂ ⟂ n̂, unit.
- Relative tangential speed: v_t = t̂ᵀ(J_p q̇ − v_o).
- **Tangential dynamics (D):**

      v̇_t = t̂ᵀ(J_p q̈ + J̇_p q̇ − a_o) + ṫᵀ(J_p q̇ − v_o).

  - With a frozen direction (ṫ = 0) and a constant obstacle velocity (a_o = 0), v̇_t = cᵀq̈ + t̂ᵀJ̇_p q̇, where
    **c = J_pᵀt̂ ∈ ℝ⁷**.
  - **Neglected term:** for a tangent turning on a sphere of radius R, ṫ ≈ −(v_t/R)n̂ to first order, so
    ṫᵀv_rel ≈ −(v_t/R)·n̂ᵀv_rel. It is proportional to the closing speed and vanishes when circulating at constant
    gap.
- **Demand:** first-order convergence of v_t to the circulation speed v_c,

      a_des = clip(k_c (v_c − v_t), −a_max, a_max),   k_c = 3 /s,  v_c = 0.25 m/s,  a_max = 2.5 m/s².

  - When v_t > v_c, a_des < 0: the law asks to slow the circulation down.
- **Residual:**

      e(q̈) = cᵀq̈ − r,   r = a_des − t̂ᵀJ̇_p q̇,

  i.e. the achieved Cartesian tangential acceleration minus the demand.

### 3.7 The joint-space coupling κ

t̂ ⟂ n̂ in Cartesian space does **not** make c = J_pᵀt̂ orthogonal to the barrier row a = J_pᵀn̂ in the QP's metric:
cᵀa = t̂ᵀJ_pJ_pᵀn̂ ≠ 0 in general (D). Define the coupling cosine κ = cᵀa/(‖c‖‖a‖).

- A minimum-norm change along c, which is what a soft row or a quadratic term produces, also changes the CP's normal
  acceleration by κ‖a‖/‖c‖ per unit tangential demand.
- So circulation can push into the obstacle as a side effect. v1 guards against this explicitly; v3–v5 leave it to
  the obstacle rows (chapter 4.7).

### 3.8 Task progression

- d̂: the unit direction of the reference's own motion over the first preview interval, (P₂ − P₁)/‖P₂ − P₁‖, i.e. the
  local path tangent at the reference.
- **Forward progress** of an EE motion e: d̂ᵀe.
- **Lateral deviation:** ‖(I − d̂d̂ᵀ)e‖.
- The local tangent is used deliberately. Rewarding motion toward a distant path point would reward cutting through
  the circle (a chord), while a chord's projection on the local tangent is smaller than following the path (D).

### 3.9 The QP and its solution

- OSQP solves min ½xᵀPx + qᵀx subject to l ≤ Ax ≤ u.
- With P = blockdiag(I, diag ρ_g), the KKT stationarity gives q̈* − q̈_ref = −Σᵢ λᵢ aᵢ − λ_box, with dual variables
  λ ≥ 0. This exact attribution of the QP correction to constraint families was used in the TPPC on/off campaign.
- It **requires** P_qq = I. For v4, P_qq = I + λw ccᵀ, and the attribution becomes
  q̈* − q̈_ref = −P_qq⁻¹(Σλᵢaᵢ + λ_box + λw e₀ c) (D). This campaign therefore uses **paired fixed-state solves**
  instead (chapter 6.5).

---

## 4. The TPPC versions, one by one

### 4.0 Genealogy

```
go-around (shipped, utils/go_around.py)       Wei et al. circulation (R4, comparator)
  reactive engagement on h̄, fixed side,         fixed joint-pair direction, activation at
  bias on the QP target                         h ≈ 0, q̇ ≈ 0; lexicographic soft solve
            │                                              │ (machinery reused by v1)
            ▼                                              │
TPPC v0 (R6 it. 1–2, 2026-12-02)  ◄────────────────────────┘
  predictive engagement from the task preview, goal-side tangent, external bias
            │
            ├──► v1 (R6 it. 3): v0 + soft row in a SECOND lexicographic QP + normal guard     [hybrid]
            │        └──► v2 (R6 it. 4): v1 + 4-policy rollout selection of the tangent        [hybrid + predictive selection]
            │
            ├──► v3 (this campaign): NO bias; soft row inside the SINGLE QP, w in the price   [constraint-only]
            ├──► v4 (this campaign): NO bias; quadratic tracking term in the objective        [objective-only]
            └──► v5 (this campaign): v3 + task-aware predictive tangent (EE-consistent)       [constraint-only + selection]
```

What is **common** to every version (V, code):
- the CP choice: the smallest-h̄ obstacle row;
- the preview and `predict_conflict` (§3.5); the engagement law w and its rate limit;
- the speed law a_des (§3.6) with k_c = 3, v_c = 0.25, a_max = 2.5;
- the safety QP (chapter 2).

What **differs**, and is the research question:
- **where circulation enters:** target, second QP, row, or objective;
- **how the direction is chosen:** goal-side geometry, rollouts, or task-aware scoring.

Classification:

| class | definition | versions |
|---|---|---|
| external reference modification | changes q̈_ref before the QP | v0 (and the bias part of v1, v2) |
| constraint-only circulation | a soft inequality in the QP, no bias | v3, v5 |
| objective-only circulation | a term in the QP cost, no bias, no row | v4 |
| hybrid | bias + row | v1, v2 |
| hierarchical optimisation | a second QP below the safety QP's optimum | v1, v2 |
| predictive direction selection | the tangent chosen by predicting outcomes of candidates | v2 (numerical rollouts), v5 (closed-form, EE-consistent) |

### 4.1 TPPC v0: predictive, task-consistent bias (external reference modification)

**1. Why it was introduced.**
- The shipped go-around stalled on the static obstacle. Its fixed side was opposed by the task on 98.5 % of engaged
  ticks, so the net tangential acceleration was about 0.002 m/s² (E0 decomposition, R).
- It engaged reactively, on the current barrier.

**2. Problem addressed.**
- The tie between side and task (P1);
- late engagement (P2);
- the task-blind inward-push cut (P7).

**3. Formulation (V, `tppc.tppc_step`).** At each tick, with the CP geometry (h̄, J_p, n̂, p, o, v_o):

    w      ← rate_limit( smoothstep((h_e − ĥ)/h_e) )                                    (§3.5)
    t̂      ← select_tangent: P_n r_goal normalised  (else −P_n v_o, else the fastest direction),
              blended toward the candidate with time constant 0.3 s, never flipped while h̄ < 0.05 m
    a_t    = t̂ᵀ J_p q̈_nom ;   a_c = clip(3 (0.25 − t̂ᵀ(J_p q̇ − v_o)), ±2.5)
    d_t    = w · (max(a_t, a_c) − a_t)          tangential floor: never reduces the task's own push
    a_n    = n̂ᵀ J_p q̈_nom ;   w_n = w · smoothstep((h_cut − h̄)/h_cut)
    d_n    = −w_n a_n  if (a_n < 0 and closing) else 0     inward push removed, only near and closing
    b_raw  = J_p^{+,DLS}(d_t t̂ + d_n n̂)   (damping 0.05 m),   ‖b_raw‖ ≤ 8 rad/s²
    b      ← b + clip_norm(b_raw − b, 10 rad/s³ · Δt)        jerk limit
    q̈_ref  = q̈_nom + b

**Integration with the QP:** the target only; the safety QP is unchanged.

**4. Predictive mechanism.** Engagement on the predicted task clearance ĥ over 1.5 s of preview. The obstacle is
extrapolated at constant velocity.

**5. Tangent selection.**
- The shortest way around a sphere toward the exit point lies in span{r₀, r_goal}, so t̂ = P_n r_goal/‖·‖ (D).
- Head-on fallbacks:
  1. the side the obstacle comes from;
  2. otherwise the fastest Cartesian direction, oriented by the current motion.

**6. Activation.** Smoothstep on ĥ with a rate limit. t̂ is forgotten at w = 0. Without a fresh preview (older than
0.2 s) or a geometry, w decays to 0.

**7. Interaction with the nominal controller.** The floor "max(a_t, a_c)" means v0 never fights the task's
tangential push. But the nominal often pushes *against* t̂, and then the bias must cancel that first:
- the nominal opposed t̂ on 98 % (S1) and 76 % (M1) of valid ticks (R, TPPC on/off campaign);
- so most of the bias cancels the nominal, rather than adding circulation.

**8. Interaction with the QP.** The QP sees only a different target. In the paired fixed-state solves of the TPPC
on/off campaign, the bias changed the QP output's tangential acceleration by a median 0.34 (S1) and 0.13 (M1) of the
bias's own tangential component (R). The HOCBF rows would have produced part of the same tangential correction anyway.

**9. Parameters.**

| parameter | value | unit |
|---|---|---|
| r_o (direction-only sphere radius) | 0.05 | m |
| h_e (engage margin) | 0.10 | m |
| h_cut (inward-push cut margin) | 0.10 | m |
| h_commit (no-flip zone) | 0.05 | m |
| k_c | 3 | 1/s |
| v_c | 0.25 | m/s |
| a_max | 2.5 | m/s² |
| max bias | 8 | rad/s² |
| jerk limit | 10 | rad/s³ |
| DLS damping | 0.05 | m |
| turn time constant | 0.3 | s |
| preview max age | 0.2 | s |

**10. Complexity.**
- K = 10 preview points;
- one 3×7 DLS solve;
- under 0.1 ms per tick;
- no extra QP variable or row.

**11. Pseudocode.**

```
on each QP tick:
  geom ← closest obstacle row;  prev ← fresh preview or None
  w ← rate_limit(smoothstep((h_e − predict_conflict(prev, geom))/h_e))
  if w > 0: t̂ ← select_tangent(...)  ;  b ← jerk_limit(DLS(w·floor_t·t̂ + cut_n·n̂))
  q̈_ref ← q̈_nom + b ;  solve the safety QP with q̈_ref
```

**12. Implementation.** `utils/tppc.py::{predict_conflict, select_tangent, tppc_step}`;
`nodes/cbf_safety_filter.py` STEP 3b''; preview in `nodes/pentagon_qddot_commander.py`.

**13. Earlier evidence (R, n = 1 each; older architectures).**
- **T01, static, pre-REF:** passes behind the ball on 5 of 5 cycles; min 0.129 m; rejoin 2.5–3 s later through the
  circle interior.
- **T02, moving:** safe (0.159 m), withdrawal unchanged.
- **TPPC on/off campaign, REF with the cap on:**
  - S1: worse task preservation than HOCBF only; passes by diving 22–33 cm toward the base.
  - M1: within the spread of the HOCBF-only run.
- **This campaign** (V0 = L01 / L02, the cap off; chapter 7):
  - S1: 0.123 m; contour RMS 0.182 m vs B's 0.104; every pass on the base side, 0.31 m deep.
  - M1: within the yardstick of B; 2.9 mm below d_safe for 0.22 s, perception 2.3 cm optimistic.
  - Paired effect 0.36 / 0.22 of the bias's tangential request.

**14. Advantages.**
- Simple; cannot loosen a constraint;
- predictive;
- the direction is derived from the task.

**15. Limitations.**
- Mostly cancels the nominal's opposition: the bias is an external target fighting another target.
- The QP may attenuate or replace it.
- Its "goal-side" tangent often points toward the base (see v1).
- High jerk (p99 roughly 1.2–2.3× the baseline in earlier runs).

**16. Status.** The reference TPPC (in REF since D-8-4).

### 4.2 TPPC v1: lexicographic soft circulation row (hybrid, hierarchical)

**1. Why.** On the moving obstacle an objective bias can be cancelled by the barrier rows (E0, P8), and v0 did not
reduce the withdrawal.

**2. Idea.** Make circulation a QP row with **strictly lower priority** than safety, solved lexicographically with
the R4 machinery. v0's bias is kept.

**3. Formulation (V, `tppc.circulation_row`, `tppc.soft_guarded_problem`, `cbf_safety_filter._solve_tppc`).**
1. Solve the baseline QP with q̈_ref = q̈_nom + b_v0. This gives q̈_base and the family slacks s*.
2. Solve a second QP:

       min ½‖q̈ − q̈_ref‖² + ½Σρ_g s_g² + ½ρ_r s_c²
       s.t.  every baseline row and box;  s_g ≤ s*_g + 10⁻⁶  (every family);
             cᵀq̈ + s_c ≥ a_req − t̂ᵀJ̇_p q̇,   s_c ≥ 0,   a_req = w · clip(k_c(v_c − v_t), ±a_max);
             n̂ᵀJ_p q̈ ≥ n̂ᵀJ_p q̈_base        (normal guard)

3. Accept the second solution only if it solved, the caps hold and the guard holds; otherwise emit q̈_base.
   ρ_r = 1000.

**4–6. Prediction, tangent, activation:** v0's.

**7. Interaction with the nominal:** through v0's bias, which is unchanged.

**8. Interaction with the QP.**
- By construction, no family slack exceeds the baseline's (+10⁻⁶).
- The normal guard forbids the circulation's side effect from reducing the CP's away-from-obstacle acceleration.
- **Weakness of the deactivation:** w scales the **demand** a_req, not the price. At w → 0 the row becomes
  cᵀq̈ ≥ −t̂ᵀJ̇_p q̇, which can still bind. In practice the row is only built when w > 0, so it switches off
  discontinuously.

**9. Parameters.** v0's, plus ρ_r = 1000 and a slack tolerance of 10⁻⁶.

**10. Complexity.**
- A second OSQP solve per active tick, with 15 variables and n_c + 2 rows.
- 99.9 Hz held in T03.

**12. Implementation.** `utils/tppc.py` (v1 block); `cbf_safety_filter._solve_tppc`, `_wei_osqp`, `_wei_accept`.

**13. Earlier evidence (R).**
- **T03, moving:** 0.165 m, the largest clearance of all arms.
  - Row satisfied 71 %, relaxed 26 %, priority-rejected 3 %.
  - |κ| p50 0.18, p95 0.59.
  - Before encounters t̂ pointed toward the base on 27–68 % of lines, so the row **enforced** a longer anticipatory
    pull-back: unnecessary depth time 2.9 → 5.5 s.
- **V01–V06, 2026-12-15:**
  - static: 20 % on path, 0.132 m;
  - combined scenario: **0.089 m, 0.50 s below d_safe**.

**14–15. Advantages and limitations.**
- **Advantage:** the only version with a structural, family-level guarantee that circulation never increases safety
  slack.
- **Limitations:**
  - two QPs and the bias: hybrid complexity;
  - the guard and the caps make the second QP stiff;
  - the deactivation is discontinuous;
  - it enforces v0's direction, including toward-base tangents.

**Evidence in this campaign (R, flags only, cap off; V101r1 / V102):**
- S1: 0.126 m; contour RMS 0.170 m; base-side passes 0.31 m deep.
- M1: no violation (0.130 m), but the arm loses the task (contour RMS 0.314 m, 13 % within 5 cm) and swings behind
  the base.
- QP 97.2–97.5 Hz; jerk p99 2–3× B.
- TPPCV1 counts (S1): satisfied 1673, relaxed 549, priority-rejected 16, failed 2.

**16. Status.** Not adopted. Kept for comparison.

### 4.3 TPPC v2: multi-policy rollout selection (hybrid, hierarchical, predictive selection)

**1. Why.** v1's tangent, the projected exit goal, is sometimes withdrawal-directed. A single geometric candidate
cannot weigh progress against clearance.

**2. Idea.** Choose the tangent among four policies spanning the tangent plane, by short numerical rollouts. Keep
v0's bias and v1's row and guard.

**3. Formulation (V, `tppc.candidate_basis`, `rollout_cost`, `select_policy`, `tppc_step_v2`).**
- **Candidates:** ±t₁, ±t₂, with t₁ = P_n r_goal (or the projected task direction) and t₂ = n̂ × t₁.
- **Rollout per candidate:** H = 1.0 s in N = 10 steps.
  - q̈ = J_p^{+,DLS} a; Jacobian frozen at the CP; joint state integrated and clipped to the caps and limits.
  - Cartesian command a = task PD (K_p 25, K_d 10) + v0's reshaping along u + a modelled HOCBF response
    a_n ≥ −2γḣ − γ²h with γ = 4.
- **Cost:**

      −4·progress + 2·dev + 200·margin + 50·viol + 4·pull_back + 1·saturation + 10·limits + 0.002·Δq̈

- **Selection:**
  - hysteresis bonus 0.2 for the held policy;
  - dwell 0.4 s between changes;
  - override when the held policy is predicted to violate d_safe and another is not.
- **Period:** run every 0.1 s.

**4. Prediction:** v0's engagement, plus the rollouts (a numerical forward model of the arm, the task and the
obstacle).

**8. Interaction with the QP:** v1's second QP.

**9. Parameters:** above, plus v0's and v1's.

**10. Complexity.**
- 4 × 10 Python rollout steps every 0.1 s, in the QP thread.
- About 2.6 ms offline. 25 ms mean and 59 ms max wall clock at RTF 0.3 in T04.
- T04's QP rate fell to 96.7 Hz, below this project's 97 Hz validity gate.

**13. Earlier evidence (R).**
- **T04, moving:** **0.064 m, 0.54 s below d_safe**, during a perception blind interval after v2 raised the hand.
  - Rollout costs barely discriminate (cost spread p10 0.03, p50 1.6).
  - 14 switches; jerk p99 196.
- **V-runs, 2026-12-15:** static **0.017 m, 2.05 s below d_safe** (perception blind 1.2 s twice).

**14–15. Advantages and limitations.**
- **Advantage:** the only version that evaluates candidate outcomes before choosing a side.
- **Limitations:**
  - a heuristic eight-weight cost on a crude model;
  - low discrimination;
  - expensive;
  - hybrid on top of v1's two solves;
  - the modelled HOCBF response is not the QP's.

**Evidence in this campaign (R, flags only, cap off; V201r1 / V202r1):**
- QP **87–89 Hz**, below the 97 Hz gate on both attempts; the selector takes 32–33 ms mean.
- S1: the only formulation that passes on the **far side** (4 of 5), and it touches the ball (−0.023 m, 2 contacts)
  while perception reads 0.16–0.20 m.
- M1: safe (0.165 m) but the task is lost: the hand spends most of the episode behind the base.

**16. Status.** Not adopted.

### 4.4 TPPC v3: constraint-only circulation in the single QP (new)

**1. Why.** In v0 the bias mostly fights the nominal, and the QP may override it. v1 has the row, but also the bias,
two QPs and an ill-posed deactivation.

**2. Question.** Is circulation represented **only** as a soft inequality in the existing QP a better compromise?

**3. Formulation (D, implemented `utils/tppc_qp.py`, `cbf_safety_filter._circ_qp`).** No bias, q̈_ref = q̈_nom:

    min_{q̈, s, s_c}  ½‖q̈ − q̈_nom‖² + ½Σ_g ρ_g s_g² + ½ρ_c s_c²
    s.t.   all REF_TPPC_NO_LINK_SPEED rows and boxes (unchanged),
           √w (cᵀq̈ − r) + s_c ≥ 0,     s_c ≥ 0,          c = J_pᵀt̂,  r = a_des − t̂ᵀJ̇_p q̇

**Why √w on the row instead of w on the demand.**
1. At the optimum, s_c = √w·max(0, r − cᵀq̈), because s_c is the smallest feasible value of a priced variable. So
   the price paid is

       ½ρ_c s_c² = ½ (wρ_c) · max(0, −e(q̈))²,

   **a squared hinge of the residual weighted by w**. Engagement scales the price smoothly.
2. **Exact deactivation:** at w = 0 the row is 0·q̈ + s_c ≥ 0, met by s_c = 0 at zero cost, so the QP is the
   HOCBF-only QP exactly. Tested: `test_zero_weight_row_reproduces_the_family_qp…`.
   - Contrast: scaling the right-hand side to w·a_des (v1) leaves cᵀq̈ ≥ −t̂ᵀJ̇_p q̇. That is **not** a deactivation
     (the request's §5.1 warning).
3. **Fixed sparsity pattern:** the row and the s_c column are always allocated. When there is no circulation the row
   is written −s_c ≤ +∞, inert like a padding row. So OSQP never needs a new setup because of the formulation.

**Closed form without other active rows (D).**
- If e₀ = cᵀq̈_nom − r < 0, the optimum moves q̈ only along c:

      Δq̈ = −e₀ · wρ_c c/(1 + wρ_c‖c‖²)

  and achieves the fraction wρ_c‖c‖²/(1 + wρ_c‖c‖²) of the shortfall.
- If e₀ ≥ 0, nothing changes. **When the desired tangential velocity is already reached** (v_t ≥ v_c, hence
  a_des ≤ 0), the row only forbids braking the circulation harder than a_des.

**When braking becomes necessary.** The obstacle rows demand normal deceleration and the circulation row demands
tangential acceleration. Because of κ (§3.7) these can conflict. The QP resolves the conflict by prices: per unit of
violation, the obstacle slack costs ρ_obs = 1000, the circulation slack wρ_c ≤ 100.
- So the **circulation yields first**, but not strictly. A finite price ratio is **not** a lexicographic priority.
- If both rows bind and are nearly parallel, the obstacle slack can still rise by a fraction of order ρ_c/ρ_obs of
  the conflict (D).
- This is the explicit cost of a single solve. The obstacle slack is monitored (chapter 7).

**Interaction with the nominal.** No bias: the nominal is the target, and the row pulls the solution only as far as
its price allows. The opposition between nominal and tangent becomes the QP trading ½‖Δq̈‖² against ½wρ_c e², not two
additive targets.

**Interaction with the HOCBFs.** The row is one more soft row. Its minimum-norm correction is along c, and its normal
side effect κ is resisted by the obstacle rows at their price (no v1 guard).

**4–6. Prediction, tangent, activation:** v0's, verbatim. Tested equal to v0's w and t̂ over a tick sequence.

**9. Parameters.**
- **ρ_c = 100 (rad/m)²** (`tppc_circ_rho`).
  - A free-space demand is then realised to ρ_c‖c‖²/(1 + ρ_c‖c‖²): 86–87 % at the 5th percentile of ‖c‖
    (0.25–0.28 m/rad) and about 95 % at the median (0.44–0.51) (R, replay).
  - ρ_c is one order below ρ_obs.
- Everything else is v0's. Chosen once before any run; no sweep.

**10. Complexity.**
- One QP per tick, unchanged in count.
- Allocated variables 14 → 15; rows +1 (always present).
- Effective variables: 11 + s_c while engaged.

**11. Pseudocode.**

```
on each QP tick:
  w ← v0 engagement;  if w > 0: t̂ ← v0 select_tangent
  if w > 0 and t̂: c ← J_pᵀt̂;  r ← clip(k_c(v_c − v_t), ±a_max) − t̂ᵀJ̇_p q̇;  row ← (√w c, √w r)
  else:           row ← inert
  solve  min ½‖q̈ − q̈_nom‖² + ½Σρ_g s_g² + ½ρ_c s_c²  s.t. REF rows, row, boxes
```

**12. Implementation.**
- `utils/tppc_qp.py::{engage, circulation_terms, row_coeffs, augment_row, objective_row}`;
- `cbf_safety_filter._circ_init, _circ_step, _circ_qp, _circ_done`;
- `tppc_formulation: row`.

**Evidence in this campaign (R; V301 / V302r1):**
- **S1:**
  - 0.112 m; contour RMS 0.142 m, the best TPPC version, but worse than B's 0.104;
  - base-side passes 0.22 m deep, the shallowest of the passing versions.
- **M1:** within the yardstick of B on tracking; **22.9 mm below d_safe** for 0.61 s, perception 4.2 cm optimistic.
- **Row:** binding on 85 % / 59 % of engaged ticks; s_c median 0.03 / 0.01 m/s².
- **Paired effect:** 0.94 / 0.74 of the demand.

**Difference from v1.**

| | v1 | v3 |
|---|---|---|
| bias | v0's bias kept | no bias |
| QPs per tick | two | one |
| slack caps, normal guard | yes | no |
| how w enters | the demand | the price, √w on the row |
| deactivation | discontinuous | exact and continuous |

**Open questions.**
- Is the 10× price ratio enough in practice, or is a lexicographic priority needed?
- Does the κ side effect matter?

### 4.5 TPPC v4: objective-only circulation (new)

**2. Question.** Is optimising circulation **jointly with nominal tracking** better than imposing it through a row?

**3. Formulation (D, implemented).** No bias, no extra row or variable:

    min_{q̈, s}  ½‖q̈ − q̈_nom‖² + ½Σ_g ρ_g s_g² + ½λ_c w (cᵀq̈ − r)²

OSQP form ½xᵀPx + fᵀx: expanding ½λw(cᵀq̈ − r)² = ½λw q̈ᵀccᵀq̈ − λw r cᵀq̈ + const gives

    P_qq = I + λ_c w ccᵀ,      f_q = −q̈_nom − λ_c w r c

(verified against the implementation by a numerical-gradient test).
- **Convexity:** P_qq = I + λw ccᵀ ⪰ I ≻ 0: strictly convex for any w ≥ 0 (D).
- **Implementation:**
  - P's 7×7 block is stored as a **dense upper triangle with explicit zeros**, and the value array is replaced
    through `update(Px=…)` every tick. The sparsity pattern never changes, so no re-setup.
  - OSQP re-factorises the KKT matrix when Px changes; that is the cost.
  - At w = 0, P_qq = I and f = −q̈_nom exactly: the HOCBF-only QP (tested).

**Tracking versus minimum versus bias (D).**

| mechanism | what it does |
|---|---|
| v4 (tracking a demand) | a two-sided pull of e toward 0. It also **slows** circulation that exceeds the demand, and removes a nominal tangential push larger than a_des. |
| v3 (enforcing a minimum) | one-sided. It leaves any excess alone. |
| v0 (joint-space bias) | moves the target by a fixed vector. Its effect on the output depends entirely on which rows are active. |

**When v3 and v4 coincide (D).**
- With λ_c = ρ_c the two objectives are **identical on {e ≤ 0}**: v3's slack binds there and ½ρ_c s_c² = ½ρ_c w e².
  Hence v3 is exactly the squared hinge of v4's term.
- They differ only where e > 0, i.e. when the nominal or the HOCBF correction already exceeds the demand: v4 pulls it
  back, v3 does not. Tested: `test_v3_equals_v4_when_the_target_is_not_reached_and_differs_above_it`.
- This is why one key, `tppc_circ_rho` = ρ_c = λ_c = 100, sets both. The comparison v3 vs v4 then isolates exactly
  "one-sided vs two-sided".

**No hinge reformulation.** v4 is implemented as the plain quadratic, not as v3 in disguise.

**Attribution.** P_qq ≠ I, so the earlier dual identity is replaced by:
- the closed form without other active rows, Δq̈ = −λw e₀ c/(1 + λw‖c‖²), which is the same as v3's when e₀ < 0;
- paired fixed-state solves (chapter 6.5).

**9. Parameters.** λ_c = 100 (rad/m)²; the rest is v0's.

**10. Complexity.** One QP per tick; 14 allocated variables; rows unchanged; P has 28 + 7 stored upper-triangle
entries instead of 14; one re-factorisation per tick.

**12. Implementation.**
- `tppc_qp.{dense_triu_template, objective_hessian_data, objective_linear}`;
- `_circ_qp`;
- `tppc_formulation: objective`.

**Evidence in this campaign (R; V401 / V402):**
- S1: 0.112 m; contour RMS 0.159 m; base-side passes 0.27 m deep.
- M1: within the yardstick of B; **8.7 mm below d_safe** for 0.40 s, perception 5.1 cm optimistic.
- Paired effect: 0.91 / 0.84 of the gap.
- No measurable solve-time cost from the dense Hessian block.

**Open questions.**
- Does two-sidedness help (less overshoot) or hurt (it fights a useful nominal push)?

### 4.6 TPPC v5: task-preserving predictive circulation constraint (new)

**1. Why.** v3 and v4 change **how** circulation enters the QP, but keep v0's **direction**. The direction is
suspect: v1's runs showed v0's goal-side tangent pointing toward the base before encounters, and in the TPPC on/off
campaign v0 passed the static ball by diving toward the base.

**2. Question.** Can a task-compatible predictive direction, combined with v3's row, give genuine circumvention
rather than retreat or shortcut?

**3. Formulation (D, implemented `tppc_qp.{candidates, score, select_task_tangent}`).** v3's row and price, with t̂
from:

1. **Candidates** in the tangent plane P_n:
   - u_rejoin = P_n r_goal: v0's direction, toward the first clear preview point;
   - u_forward = P_n d̂: the local task direction projected;
   - u_± = ±n̂ × u_forward: the two binormal sides (over or under the obstacle, relative to the task).

   Directions toward or away from the obstacle are excluded by construction.
2. **What the QP will actually do with a demand along u.** With no other row active, the row's minimum-norm
   realisation of a unit tangential acceleration is Δq̈_u = c_u/‖c_u‖², with c_u = J_pᵀu (D, §4.4 closed form). It
   moves:
   - the CP by w_u = J_p Δq̈_u: tangential component exactly 1, plus the κ side effect;
   - **the end-effector** by e_u = J_ee Δq̈_u.

   This is where the CP and the EE are told apart: a direction that is "around" at the elbow can still pull the hand
   off the path.
3. **Cost** (dimensionless, lower is better):

       J(u) = −1·progress + 1·lateral + 0.25·effort + 4·clearance + 0.3·switch
         progress  = d̂ᵀe_u                         task advance induced at the EE
         lateral   = ‖(I − d̂d̂ᵀ)e_u‖                EE motion off the path, inward or outward alike
         effort    = σ̄/‖c_u‖ − 1,  σ̄ = ‖J_p‖_F/√3  joint effort per unit tangential acceleration, relative
         clearance = mean_k max(0, h_e − m_k)²/h_e²,  m_k = ‖G_k + v_c τ_k w_u − c(τ_k)‖ − r_o − offset − d_safe
         switch    = (1 − uᵀt̂_prev)/2              temporal consistency

   - **Clearance** uses the preview carried to the CP, displaced along the realised direction at the circulation
     speed, against the obstacle at constant velocity. It is a short geometric prediction, not a rollout.
   - **Progress** uses the **local** path tangent, so cutting to a distant point is not rewarded (§3.8). Lateral
     penalises shortcuts and detours alike.
4. **Consistency.** The winner is passed to v0's `select_tangent` as its target. So:
   - t̂ turns toward it with v0's 0.3 s time constant;
   - **never flips** while h̄ < 0.05 m (v0's commit rule);
   - the switch term additionally favours the held direction.

   A necessary change is still possible when another candidate's cost advantage exceeds 0.3, or after blending away
   from the commit zone.

**Assumptions (explicit).**
- No other QP row is active when computing e_u. A frozen Jacobian over the step.
- The preview carried rigidly to the CP; constant obstacle velocity.
- **The EE Jacobian** is computed in the filter's own hand-less model at the commander's measured TCP position, which
  can be a few ms old.
- No ground truth, no scenario rule: no base side, no up/down, nothing specific to the pentagon.

**Weights.** Fixed before any run, never tuned:
- progress = lateral = 1: same units, equal importance;
- effort 0.25: secondary;
- clearance 4: dominant near a predicted conflict;
- switch 0.3: below a typical cost difference.

**10. Complexity.**
- 4 candidates, closed form, plus one forward-kinematics pass for J_ee: 0.44 ms p50, 1.1 ms p99 per engaged tick
  (R, replay).
- One QP per tick, like v3.

**Pseudocode.**

```
on each QP tick: w ← v0 engagement
  if w > 0: J_ee ← FK(q) at p_ee;  for u in {rejoin, forward, +bin, −bin}: J(u) as above
            t̂ ← v0 select_tangent(target = argmin J)
  v3's row with this t̂
```

**Difference from v2.**

| | v2 | v5 |
|---|---|---|
| bias | v0's bias | no bias |
| QP | v1's lexicographic pair | one QP with one row |
| prediction | numerical rollouts with a modelled HOCBF response, task PD and 8 weights | closed-form realisation of exactly the QP's response to the row, with an explicit EE term and 5 weights |
| cost | 25 ms wall per selector run | about 0.4 ms per tick |

**Evidence in this campaign (R; V501 / V502):**
- S1: 0.116 m; contour RMS 0.167 m; base-side passes 0.28 m deep.
- M1: 0.101 m (no violation, 1 mm margin); contour RMS 0.191 m with the largest excursion (0.57 m).
- Tangent: cos with the task direction 0.80 / 0.79 (v3: 0.71 / 0.56); base-pointing share 24 % / 11 %.
- Picks: S1 rejoin 55 %, forward 28 %, −binormal 16 %; M1 forward 61 %, rejoin 32 %. No sign reversal.
- Paired effect: 0.94 / 0.81.
- **The task-aware direction did not change the closed-loop manoeuvre** (chapter 9).

**Open questions.**
- Is a one-step realisation model enough?
- Are the candidates rich enough? There is no "lead the obstacle" candidate.
- Equal weights: is progress worth more than lateral deviation?

### 4.7 Safety priority in v3–v5: what is and is not guaranteed

- **Guaranteed (D):**
  - the hard boxes, unchanged and exact;
  - feasibility, unchanged: the row is soft and the slack column is unbounded above (tested against a conflicting
    hard box);
  - with w = 0 the QP equals the HOCBF-only QP.
- **Not guaranteed:** that the obstacle slack equals the HOCBF-only obstacle slack while circulating.
  - A finite price ratio (ρ_obs/ρ_c ≥ 10) makes circulation yield first, not lexicographically.
  - v1 had that guarantee at family level by construction, at the cost of two solves and a guard.
- **The κ side effect is unguarded:** the obstacle rows resist it at their price.

---

## 5. Mathematical comparison

### 5.1 Comparison table

| | v0 | v1 | v2 | v3 | v4 | v5 |
|---|---|---|---|---|---|---|
| external bias | yes | yes (v0's) | yes (v0's) | **no** | **no** | **no** |
| additional constraint | – | 1 soft row + 1 hard guard + family slack caps (2nd QP) | as v1 | 1 soft row, √w-scaled | – | 1 soft row, √w-scaled |
| additional objective term | – | ½ρ_r s_c² (2nd QP) | as v1 | ½ρ_c s_c² | ½λ_c w (cᵀq̈ − r)² | ½ρ_c s_c² |
| additional decision variables | 0 | 1 (2nd QP) | 1 (2nd QP) | 1 (s_c) | 0 | 1 (s_c) |
| QP solves per tick | 1 | 2 when active | 2 when active | 1 | 1 | 1 |
| predictive horizon | 1.5 s preview | 1.5 s | 1.5 s + 1.0 s rollouts | 1.5 s | 1.5 s | 1.5 s preview, with the candidate displacement along it |
| direction selection | goal-side geometry | v0's | 4 policies, numerical rollouts, 8 weights | v0's | v0's | 4 candidates, closed-form QP-consistent EE effect, 5 weights |
| task-preservation mechanism | tangential floor (never reduces the task push) | v0's + row | rollout progress / deviation | none beyond the direction | none beyond the direction | EE progress / lateral in the direction choice |
| convexity | convex QP | two convex QPs | two convex QPs | convex | strictly convex | convex |
| feasibility | the REF's | the REF's (2nd may fall back) | as v1 | the REF's (soft row) | the REF's | the REF's |
| safety priority | target only, the QP decides | **lexicographic** at family level + normal guard | as v1 | price ratio ≥ 10 | price ratio (λw vs ρ_obs) | price ratio ≥ 10 |
| deactivation | continuous (w) | discontinuous (row built only for w > 0) | as v1 | exact, continuous | exact, continuous | exact, continuous |
| per-tick extra cost | < 0.1 ms | one extra solve | + 25 ms per 0.1 s | +1 row, +1 column | P re-factorisation | + about 0.4 ms |
| main assumptions | constant v_o, rigid preview, local sphere | + v0's | + crude rollout model | frozen t̂, a_o = 0 | as v3 | as v3 + no other active row in the selector |
| potential for theory | low (an external target) | medium (lexicographic) | low (heuristic cost) | **medium-high** (soft CLF-like row, exact deactivation) | **high** (a convex tracking cost, a CLF-QP analogue) | medium (closed-form selection, still weighted) |

### 5.2 Equivalences

- **v3 ≡ v4 on {e ≤ 0}** when λ_c = ρ_c (D, §4.5). The squared hinge versus the full square is the only difference.
- **v3 → v4 as the target is never exceeded.** If the nominal and the HOCBF correction never exceed the demand
  (e ≤ 0 always), v3 and v4 produce identical trajectories (D).
- **v0 vs v4 without active rows.** v0's output is q̈_nom + b. v4's is q̈_nom − λw e₀ c/(1 + λw‖c‖²), a change along
  c = J_pᵀt̂. v0's change is along J_p^{+}t̂ (DLS), a different joint direction realising the same Cartesian direction
  (D). They coincide in Cartesian effect only if J_pJ_pᵀ ∝ I. So even unconstrained, v0 and v4 move the arm
  differently in the null space.
- **v1 ≈ v3 + lexicographic priority + guard + bias.** v1 without the bias, the caps and the guard, and with
  w-scaled price, would be v3 (D).

### 5.3 Strongest theoretical motivation

- **v4** is the cleanest object: a strictly convex QP whose cost is "track the nominal" plus "track a first-order
  law of the relative tangential velocity". This is the structure of a CLF-QP with a quadratic CLF-rate penalty. It
  has an exact deactivation and a closed-form sensitivity.
- **v3** is its one-sided counterpart: a soft control-Lyapunov-like inequality v̇_t ≥ k_c(v_c − v_t) with price wρ_c.
- **v1** has the strongest **priority** guarantee. v2 and v5 rest on a weighted heuristic for the direction. v5's
  terms are at least derived from the QP's own response.

### 5.4 What is heuristic in every version

- the engagement smoothstep and its margins;
- the sphere model;
- the rate limits;
- the candidate set and weights (v2, v5);
- the price ρ_c / λ_c;
- the speed law's k_c, v_c, a_max;
- the CP choice: a single closest point.

**None of the versions has a convergence or circumvention proof.** Circulation is a performance objective; safety
rests on the HOCBF rows, which are soft and fed by imperfect perception.

## 6. Experimental methodology

### 6.1 Architecture and configurations

Every directly comparable run uses `REF_TPPC_NO_LINK_SPEED` (chapter 2). Only the TPPC formulation differs:

| config | TPPC | how it is selected | runs (seed 0) |
|---|---|---|---|
| **B** | off (v0 computed in shadow and logged, never applied) | `tppc_enabled=false; tppc_study_shadow=true` | B01 S1, B02 M1 (new) |
| **V0** | v0 | `tppc_enabled=true` (`tppc_formulation=bias`) | V001 = L01, V002 = L02 (**reused**, link_speed_ablation_20261218, identical configuration) |
| **V1** | v0 + v1 | `tppc_qp_row=soft` | V101, V102 (new; historical parameters, flags only) |
| **V2** | v0 + v1 + v2 | `tppc_qp_row=soft; tppc_policy=rollout` | V201, V202 (new; historical parameters, flags only) |
| **V3** | v3 | `tppc_formulation=row` | V301, V302 (new) |
| **V4** | v4 | `tppc_formulation=objective` | V401, V402 (new) |
| **V5** | v5 | `tppc_formulation=row_task` | V501, V502 (new) |

- v1 and v2 needed **no reconstruction**: they are still in the code behind their original flags, so the runs use
  them unchanged (V).
- The historical runs (T01–T04 of 2026-12-02; V01–V06 of 2026-12-15) used **older architectures**: the Link Speed Cap
  on, and some before the measured geometric term. They are quoted as history only, never pooled with this campaign.

### 6.2 Scenarios and run settings

- **S1** `pentagon_on_path`: a static ball on the circle.
- **M1** `pentagon_lateral_osc`: a ball oscillating laterally across the path.
- Both: seed 0, 30 s episodes, scene diag, real depth perception, RTF 0.3, QP 100 Hz, `episode_start legacy`, the
  same initial configuration and camera.
- Ground truth (Gazebo state) is used **only for evaluation**.

### 6.3 Validity criteria

- QP rate ≥ 97 Hz for the whole episode (runner gate), on AC power.
- A slow cell is set back to pending and rerun; invalid attempts are kept, never used.
- `ok` from the simexp runner (episode started and completed).
- **Runtime verification per cell** (`scripts/verify_cells.py` → `analysis/verify_cells.json`):
  - live parameters as expected (cap off, every legacy mechanism off, the formulation flags);
  - no Link Speed Cap row on any tick, and its slack zero;
  - for the study-logged cells, the QP target equal to the nominal (no bias applied in B, V3–V5).

### 6.4 Metrics

**Safety (truth):**
- minimum clearance over all robot control points;
- time below d_safe, maximum and integrated violation, contacts;
- minimum self-collision clearance; minimum singular value; joint-limit margins; reflex verdict.

**Task:**
- RMS and maximum geometric (contouring) distance of the hand from the circle;
- share within 5 cm;
- on-path forward progress ratio: forward phase advance counted only while within 5 cm, divided by the reference's;
- coverage: 10° sectors visited within 5 cm;
- on-path laps; rejoin times;
- maximum inward depth (toward the base) and the time spent retreating.

**Encounters** (`hc_metrics.py`, unchanged from the earlier campaigns):
- An encounter is a contiguous threat window. The ball's truth gap to the arm is < 0.25 m, or the ball is within
  0.25 m of the circle and 0.40 m of the hand; at least 0.3 s long, gaps < 1 s merged.
- It is **obstructing** if the ball lies on the circle arc within ±45° of the hand's phase.
- **Class**, first match:

  | class | condition |
  |---|---|
  | unsafe | min gap < d_safe |
  | stop | stopped ≥ 1 s and progress < 0.3 |
  | retreat | depth > 0.15 m or phase reversal > 20° |
  | shortcut | ≥ 30° of free arc skipped through the interior |
  | circumvention | progress ≥ 0.5, tangential share ≥ 0.5, rejoined within 3 s |
  | otherwise | partial, or censored by the episode end |

**Encounter geometry** (`enc_geometry.py`, descriptive, does not reclassify):
- whether the hand got past the ball's phase, and on which side (base side, far side, in plane);
- maximum toward-base depth in_max, minimum in-plane radius r_min, chord;
- arc left off-path (arc_off), split into the part blocked by the ball's clearance band (arc_block) and the rest
  (arc_skip).

The earlier campaign found the "skipped" metric misses shortcuts that run behind the path plane, so the geometry is
the authority on shortcuts.

**Genuine circumvention (this report's criterion, plan §7).** All must hold:
- passed on the task side;
- toward-base excursion ≤ 5 cm;
- no large skipped arc;
- rejoined;
- confirmed on video frames.

**TPPC-specific:**
- engaged share, w;
- tangent source and switches;
- v_t; demanded a_des vs achieved t̂ᵀ(J_p q̈_safe + J̇_p q̇);
- the residual e and s_c;
- whether the HOCBF-only solution already met the demand;
- obstacle slack;
- the tangent's cosine with the task direction and with the base direction (−x).

**Computation:**
- QP rate, solve time p50 and p99;
- allocated and effective variables, rows, solves per tick;
- command jerk p50 and p99; requested vs executed acceleration.

### 6.5 Fixed-state (paired) solves

- For V3, V4 and V5 (`circ_analysis.py`), 12 logged ticks with w ≥ 0.5 are picked, spread over the encounters, the
  nominal's shortfall largest first.
- Each tick's QP is re-solved with the formulation **off** (the family QP) and **on** (the row or the objective),
  from the logged G, h, boxes and target, with tight tolerances.
- Reported, per tick:
  - the incremental tangential effect Δa_t = cᵀ(q̈_on − q̈_off);
  - what was asked: the shortfall max(0, −e_off) for v3/v5, the full gap −e_off for v4;
  - the free-space ratio ρw‖c‖²/(1 + ρw‖c‖²);
  - the normal side effect; the obstacle slack off vs on;
  - the active families.
- For V0 the TPPC on/off campaign's method is reused (`tppc_analysis.py`).
- These are **local, fixed-state** estimates: they say how much the formulation changes one QP's answer, not what the
  closed loop does.

### 6.6 Known limitations of the method

- **One seed, one geometry per scenario.**
  - The only same-configuration repeats (REF, cap on) differ by up to tens of percent in the tracking metrics: that
    spread is the yardstick, **not** a confidence interval.
  - Rankings below are descriptive.
- **The encounter classifier was designed for the earlier campaigns.** Its thresholds (0.15 m retreat depth, 20°
  reversal) treat a deep dive behind the ball as "retreat", which is intended.
- **Perception errors dominate the moving scenario's safety outcomes** (earlier campaigns); every violation is
  reported with the perceived-minus-truth error.
- **Engagement differs across formulations.** v0's engagement is the same code in every TPPC arm, but the closed-loop
  trajectories differ, so "engaged share" is not a controlled quantity.

## 7. Experimental results

All numbers are R (one run per configuration and scenario, seed 0), unless labelled otherwise.

**Yardstick.** The only same-configuration repeats are the two REF runs with the cap on (link-speed campaign,
`analysis/compare.md` there). Their absolute differences:

| scenario | min clearance | contour RMS | within 5 cm | on-path progress ratio | on-path laps |
|---|---|---|---|---|---|
| S1 | 0.1 cm | 1.5 cm | 4.8 points | 0.03 | 0.13 |
| M1 | 1.4 cm | 2.8 cm | 7.9 points | 0.10 | 0.43 |

A difference smaller than this is not interpreted. A larger one is reported as a difference **in this run**, not as an
effect with a confidence level.

### 7.1 Validity and isolation (verified per cell)

From `analysis/verify_cells.json` and the per-cell analysis logs (V/R):

- **The Link Speed Cap is off in all 14 cells:** no cap row on any tick and its slack identically 0. Every other
  family is present (obstacle on 99.6–99.8 % of ticks, self-collision 51–79 %, joint-limit 0–51 %, singularity
  20–59 %).
- **Live parameters are as declared:**
  - the cap off; State Governor, Retreat Cap, go-around, lateral evasion, outrun, livelock escape and zone fade off;
  - geometric term `measured`; obstacle-acceleration term `off`; slew on with state-box priority;
  - the formulation flags as in §6.1.
  - The reused V0 cells predate the `tppc_formulation` key; their build had only the bias form.
- **No bias in B, V3, V4, V5:** the logged QP target equals the logged nominal **exactly** on every tick
  (max |target − nominal| = 0.0). B logs v0's shadow bias (up to 7.2 rad/s²) without applying it.
- **QP rate:**
  - 99.5–99.9 Hz for B, V0, V3, V4 and V5; 97.2 / 97.5 Hz for V1.
  - **V2: 87.3 (S1) and 89.1 Hz (M1)**, below the 97 Hz gate on both attempts. Its selector cost 32–33 ms mean and
    62–69 ms max per evaluation. Kept by the pre-set rule (§6.3) as an inherent cost; **V2's results are therefore
    not a clean comparison.**
- **Solver:** 100 % full solves, 0 fallback ticks, reflex PASS everywhere.
- **Harness reruns, unrelated to the formulations:** V302 (scorer IndexError at the episode end) and V101
  (controller-manager start-up race).

### 7.2 Complete tables

#### S1: safety (truth)

| config | min gap [m] | t < d_safe [s] | max viol [mm] | contacts | perception optimism max [m] | self-coll. min [m] | σ_min | q-limit margin [rad] | reflex |
|---|---|---|---|---|---|---|---|---|---|
| B (HOCBF only) | 0.142 | 0.00 | 0.0 | 0 | 0.080 | 0.076 | 0.096 | 0.163 | PASS |
| V0 v0 bias | 0.123 | 0.00 | 0.0 | 0 | 0.113 | 0.044 | 0.096 | 0.049 | PASS |
| V1 v1 (hist.) | 0.126 | 0.00 | 0.0 | 0 | 0.128 | 0.039 | 0.077 | 0.048 | PASS |
| V2 v2 (hist.) | -0.023 | 4.38 | 123.4 | 2 | 0.273 | 0.085 | 0.054 | 0.430 | PASS |
| V3 v3 row | 0.112 | 0.00 | 0.0 | 0 | 0.137 | 0.051 | 0.095 | 0.048 | PASS |
| V4 v4 objective | 0.112 | 0.00 | 0.0 | 0 | 0.114 | 0.045 | 0.098 | 0.049 | PASS |
| V5 v5 task row | 0.116 | 0.00 | 0.0 | 0 | 0.137 | 0.049 | 0.097 | 0.049 | PASS |

#### S1: task preservation

| config | contour RMS / max [m] | within 5 cm | on-path progress ratio | coverage | on-path laps | rejoin mean / max [s] | time-indexed RMS [m] |
|---|---|---|---|---|---|---|---|
| B (HOCBF only) | 0.104 / 0.254 | 53 % | 0.37 | 39 % | 1.74 | 0.47 / 0.78 | 0.195 |
| V0 v0 bias | 0.182 / 0.331 | 23 % | 0.20 | 33 % | 0.95 | 0.62 / 1.08 | 0.217 |
| V1 v1 (hist.) | 0.170 / 0.344 | 29 % | 0.26 | 42 % | 1.22 | 1.20 / 3.58 | 0.215 |
| V2 v2 (hist.) | 0.192 / 0.530 | 25 % | 0.24 | 72 % | 1.12 | 1.04 / 3.84 | 0.235 |
| V3 v3 row | 0.142 / 0.227 | 33 % | 0.33 | 36 % | 1.54 | 0.40 / 0.63 | 0.158 |
| V4 v4 objective | 0.159 / 0.286 | 25 % | 0.24 | 31 % | 1.11 | 0.49 / 0.70 | 0.182 |
| V5 v5 task row | 0.167 / 0.304 | 24 % | 0.24 | 31 % | 1.11 | 0.54 / 0.86 | 0.191 |

#### S1: circumvention (classifier + geometry)

| config | obstructing enc. | circ / stop / retreat / shortcut / unsafe / partial | passed (geometry) | of which base side | max depth toward base [m] | free arc skipped [°] | tangential share | encounter progress |
|---|---|---|---|---|---|---|---|---|
| B (HOCBF only) | 5 | 0 / 0 / 5 / 0 / 0 / 0 | 0 | 0 | 0.15 | 558 | 0.72 | 0.27 |
| V0 v0 bias | 4 | 0 / 0 / 4 / 0 / 0 / 0 | 4 | 4 | 0.31 | 365 | 0.79 | 0.52 |
| V1 v1 (hist.) | 4 | 0 / 0 / 4 / 0 / 0 / 0 | 3 | 3 | 0.31 | 176 | 0.76 | 0.57 |
| V2 v2 (hist.) | 5 | 0 / 0 / 1 / 0 / 4 / 0 | 4 | 0 | 0.28 | 391 | 0.71 | 0.72 |
| V3 v3 row | 5 | 0 / 0 / 5 / 0 / 0 / 0 | 5 | 5 | 0.22 | 611 | 0.78 | 0.67 |
| V4 v4 objective | 5 | 0 / 0 / 5 / 0 / 0 / 0 | 5 | 5 | 0.27 | 756 | 0.78 | 0.59 |
| V5 v5 task row | 5 | 0 / 0 / 5 / 0 / 0 / 0 | 5 | 5 | 0.28 | 762 | 0.79 | 0.58 |

#### S1: QP and command

| config | QP Hz | full solve | fallback ticks | solve ms p50 / p99 | rows mean / max | obstacle slack max / active | jerk p50 / p99 | req−exec acc RMS |
|---|---|---|---|---|---|---|---|---|
| B (HOCBF only) | 99.6 | 100 % | 0 | 2.87 / 11.48 | 23.6 / 27 | 8.02 / 42 % | 3.5 / 84 | 0.32 |
| V0 v0 bias | 99.9 | 100 % | 0 | 2.88 / 12.33 | 25.0 / 32 | 7.56 / 32 % | 9.2 / 139 | 0.53 |
| V1 v1 (hist.) | 97.2 | 100 % | 0 | 3.87 / 17.45 | 24.7 / 32 | 36.31 / 17 % | 10.8 / 282 | 0.66 |
| V2 v2 (hist.) | 87.3 | 100 % | 0 | 3.07 / 17.73 | 22.8 / 24 | 8.59 / 19 % | 11.0 / 257 | 0.68 |
| V3 v3 row | 99.7 | 100 % | 0 | 3.07 / 12.62 | 24.5 / 31 | 0.82 / 46 % | 6.8 / 159 | 0.43 |
| V4 v4 objective | 99.9 | 100 % | 0 | 2.88 / 13.43 | 24.6 / 32 | 1.71 / 46 % | 7.6 / 139 | 0.44 |
| V5 v5 task row | 99.7 | 100 % | 0 | 3.02 / 13.37 | 24.7 / 32 | 2.61 / 47 % | 6.9 / 144 | 0.43 |

#### M1: safety (truth)

| config | min gap [m] | t < d_safe [s] | max viol [mm] | contacts | perception optimism max [m] | self-coll. min [m] | σ_min | q-limit margin [rad] | reflex |
|---|---|---|---|---|---|---|---|---|---|
| B (HOCBF only) | 0.105 | 0.00 | 0.0 | 0 | 0.046 | 0.052 | 0.092 | 0.049 | PASS |
| V0 v0 bias | 0.097 | 0.22 | 2.9 | 0 | 0.053 | 0.038 | 0.081 | 0.049 | PASS |
| V1 v1 (hist.) | 0.130 | 0.00 | 0.0 | 0 | 0.044 | 0.029 | 0.055 | 0.048 | PASS |
| V2 v2 (hist.) | 0.165 | 0.00 | 0.0 | 0 | 0.037 | 0.028 | 0.049 | 0.045 | PASS |
| V3 v3 row | 0.077 | 0.61 | 22.9 | 0 | 0.053 | 0.043 | 0.077 | 0.049 | PASS |
| V4 v4 objective | 0.091 | 0.40 | 8.7 | 0 | 0.051 | 0.043 | 0.064 | 0.048 | PASS |
| V5 v5 task row | 0.101 | 0.00 | 0.0 | 0 | 0.048 | 0.037 | 0.052 | 0.049 | PASS |

#### M1: task preservation

| config | contour RMS / max [m] | within 5 cm | on-path progress ratio | coverage | on-path laps | rejoin mean / max [s] | time-indexed RMS [m] |
|---|---|---|---|---|---|---|---|
| B (HOCBF only) | 0.169 / 0.381 | 43 % | 0.44 | 100 % | 2.01 | 0.56 / 1.17 | 0.232 |
| V0 v0 bias | 0.168 / 0.372 | 36 % | 0.35 | 86 % | 1.63 | 1.09 / 2.17 | 0.232 |
| V1 v1 (hist.) | 0.314 / 0.811 | 13 % | 0.10 | 42 % | 0.47 | 5.07 / 11.79 | 0.434 |
| V2 v2 (hist.) | 0.626 / 1.032 | 6 % | 0.05 | 25 % | 0.23 | 22.24 / 22.24 | 0.699 |
| V3 v3 row | 0.168 / 0.382 | 41 % | 0.41 | 100 % | 1.91 | 0.95 / 2.84 | 0.231 |
| V4 v4 objective | 0.162 / 0.372 | 38 % | 0.38 | 86 % | 1.75 | 0.79 / 1.92 | 0.250 |
| V5 v5 task row | 0.191 / 0.568 | 35 % | 0.34 | 100 % | 1.58 | 0.65 / 1.29 | 0.256 |

#### M1: circumvention (classifier + geometry)

| config | obstructing enc. | circ / stop / retreat / shortcut / unsafe / partial | passed (geometry) | of which base side | max depth toward base [m] | free arc skipped [°] | tangential share | encounter progress |
|---|---|---|---|---|---|---|---|---|
| B (HOCBF only) | 3 | 0 / 0 / 3 / 0 / 0 / 0 | 3 | 2 | 0.37 | 458 | 0.66 | 0.59 |
| V0 v0 bias | 3 | 0 / 0 / 2 / 0 / 1 / 0 | 2 | 1 | 0.36 | 52 | 0.61 | 0.54 |
| V1 v1 (hist.) | 3 | 0 / 0 / 3 / 0 / 0 / 0 | 1 | 1 | 0.73 | 425 | 0.65 | 0.21 |
| V2 v2 (hist.) | 1 | 0 / 0 / 1 / 0 / 0 / 0 | 0 | 0 | 1.03 | 0 | 0.66 | 0.69 |
| V3 v3 row | 3 | 0 / 0 / 2 / 0 / 1 / 0 | 2 | 1 | 0.37 | 197 | 0.66 | 0.67 |
| V4 v4 objective | 3 | 0 / 0 / 2 / 0 / 1 / 0 | 2 | 1 | 0.34 | 30 | 0.68 | 0.39 |
| V5 v5 task row | 3 | 0 / 0 / 3 / 0 / 0 / 0 | 2 | 1 | 0.33 | 203 | 0.68 | 0.54 |

#### M1: QP and command

| config | QP Hz | full solve | fallback ticks | solve ms p50 / p99 | rows mean / max | obstacle slack max / active | jerk p50 / p99 | req−exec acc RMS |
|---|---|---|---|---|---|---|---|---|
| B (HOCBF only) | 99.7 | 100 % | 0 | 2.89 / 12.77 | 23.6 / 31 | 2.46 / 38 % | 5.6 / 130 | 0.42 |
| V0 v0 bias | 99.8 | 100 % | 0 | 2.96 / 11.97 | 24.0 / 32 | 0.70 / 45 % | 9.3 / 133 | 0.42 |
| V1 v1 (hist.) | 97.5 | 100 % | 0 | 3.86 / 16.06 | 24.7 / 32 | 0.54 / 44 % | 20.1 / 276 | 0.64 |
| V2 v2 (hist.) | 89.1 | 100 % | 0 | 3.00 / 14.41 | 26.0 / 34 | 2.76 / 26 % | 39.5 / 375 | 0.97 |
| V3 v3 row | 99.6 | 100 % | 0 | 3.04 / 13.05 | 23.6 / 31 | 1.05 / 45 % | 9.0 / 136 | 0.42 |
| V4 v4 objective | 99.5 | 100 % | 0 | 2.97 / 13.51 | 24.0 / 31 | 11.75 / 44 % | 10.3 / 156 | 0.52 |
| V5 v5 task row | 99.7 | 100 % | 0 | 3.09 / 13.20 | 23.7 / 32 | 0.63 / 43 % | 9.6 / 153 | 0.49 |


Full per-cell data: `analysis/summary.csv` (one row per configuration × scenario), `metrics/<ID>.json`,
`analysis/<ID>_encgeo.json`, `analysis/<ID>_{tppc,circ}.json`.

![summary](analysis/plots/summary.png)

### 7.3 Safety

| scenario | config | min truth clearance | below d_safe | perceived clearance at the minimum | label |
|---|---|---|---|---|---|
| S1 | all but V2 | 0.112–0.142 m | never | – | R |
| S1 | **V2** | **−0.023 m, 2 contacts** | 4.4 s over 4 windows | 0.16–0.20 m (**19–20 cm optimistic**) | R |
| M1 | B, V1, V2, V5 | 0.105, 0.130, 0.165, 0.101 m | never | – | R |
| M1 | V0 | 0.097 m | 0.22 s, 2.9 mm | 0.120 m (2.3 cm optimistic) | R (link-speed campaign) |
| M1 | **V3** | **0.077 m** | 0.61 s, 22.9 mm | 0.119 m (4.2 cm optimistic) | R |
| M1 | **V4** | **0.091 m** | 0.40 s, 8.7 mm | 0.142 m (5.1 cm optimistic) | R |

- **Every M1 violation falls in the same encounter** (the third pass of the oscillating ball, t ≈ 25.2–25.9 s), with
  2–5 cm of perception optimism at the minimum (R).
  - V5 reaches 0.101 m in that encounter; B 0.105 m.
  - V3's minimum is 2.8 cm below B's, beyond the 1.4 cm yardstick; V4's (1.4 cm) is at the yardstick.
  - **Not attributed causally (I).** The violation needs the perception error; whether a formulation makes it more
    likely by bringing the arm closer to a poorly perceived ball is plausible but unproven with one run.
- **V2's S1 contacts are perception-blind contacts (R).**
  - V2 is the only formulation that passes on the **far side** of the ball: 4 of 5 encounters, 21–29 cm away from the
    base.
  - There, perceived clearance stayed 0.16–0.20 m while the truth was ≤ 0, so the HOCBF had no information.
  - So a far-side pass is **not safe with this perception set-up**, independently of v2's 87 Hz (I: probably
    occlusion of the arm or ball from the camera; not investigated, per the restriction on perception work).
- **Other mandatory checks (R):**
  - self-collision ≥ 0.028 m in all cells; σ_min ≥ 0.049; joint-limit margin ≥ 0.045 rad; no reflex trip.
  - V1 and V2 reach the lowest σ_min and self-collision margins (0.028–0.039 m; 0.049–0.077).

### 7.4 Task preservation

**S1 (static ball):**
- **B preserves the task best** (R): contour RMS 0.104 m, 53 % within 5 cm, progress 0.37, 1.74 on-path laps.
- Every TPPC version is worse, all beyond the yardstick (contour RMS +3.8 to +8.8 cm; within 5 cm −20 to −30
  points).
- **Among the TPPC versions, V3 is best:**
  - contour RMS 0.142 m (V0 0.182), 33 % within 5 cm (V0 23 %), progress 0.33 (V0 0.20), 1.54 laps (V0 0.95);
  - all beyond the yardstick relative to V0.
- V4 and V5 are close to each other (0.159 / 0.167 m, 25 / 24 %, 0.24 / 0.24), between V3 and V0.

**M1 (moving ball):**
- **B, V0, V3, V4 and V5 are within the yardstick of one another** on contour RMS (0.162–0.191 m) and within 5 cm
  (35–43 %).
  - V5 has the largest single excursion (0.568 m max contour error vs 0.37–0.38 m).
  - Progress ratio 0.34–0.44; the spread is 0.10.
- **V1 and V2 lose the task:**
  - contour RMS 0.314 / 0.626 m; within 5 cm 13 % / 6 %; progress 0.10 / 0.05;
  - the hand swings **behind the robot base** (x down to −0.21 / −0.45 m);
  - V2 stays off the path for more than 20 s (rejoin 22 s).

### 7.5 Circumvention

**No configuration produces a genuine task-preserving circumvention (R, all 14 runs).** Every obstructing encounter
is classified retreat or unsafe, and the geometry agrees:

- **S1:**
  - B never gets past the ball (0 of 5): it reverses (147°), cuts back across the circle (chord) and skips about
    135° of free arc per cycle.
  - V0, V1, V3, V4 and V5 get past on **every** cycle, **always on the base side**:
    - maximum depth toward the base: 0.22 m (V3), 0.27 m (V4), 0.28 m (V5), 0.31 m (V0, V1);
    - each pass leaves the path over 240–300° of phase, of which about 94° is the ball's clearance band and the
      rest (150–210°) free arc traversed off-path through the interior.
  - V2 passes on the far side (4 of 5) and touches the ball (§7.3).
- **M1:**
  - All formulations, B included, show the same pattern: the first pass is not completed or completed through the
    interior; the second passes on the base side (0.29–0.38 m deep); the third passes near the path.
  - V1 and V2 dive much deeper (0.73 / 1.03 m) and lose the task (§7.4).

**What the circulation term changes, visibly (R):**
- With any TPPC version the arm passes the static ball **instead of turning back** (B). That is the only qualitative
  strategy change.
- Among the passing versions, v3 passes with the **shallowest** base-side dive (0.22 m vs v0's 0.31 m) and the
  smallest tracking loss.

### 7.6 Predictive activation and direction (V3, V4, V5 from the study log; V0 from the earlier analysis)

| | V3 S1 | V3 M1 | V4 S1 | V4 M1 | V5 S1 | V5 M1 |
|---|---|---|---|---|---|---|
| engaged ticks (w > 0) | 78 % | 64 % | 83 % | 62 % | 82 % | 61 % |
| w median | 1.0 | 0.99 | 1.0 | 1.0 | 1.0 | 0.91 |
| v_t median [m/s] (target 0.25) | 0.25 | 0.23 | 0.22 | 0.21 | 0.24 | 0.22 |
| a_des median [m/s²] | 0.01 | 0.06 | 0.10 | 0.14 | 0.04 | 0.10 |
| nominal below the demand | 69 % | 59 % | 65 % | 60 % | 64 % | 67 % |
| output below the demand | 85 % | 58 % | 85 % | 66 % | 82 % | 76 % |
| row binding (s_c > 0) | 85 % | 59 % | – | – | 82 % | 77 % |
| s_c median / max [m/s²] | 0.03 / 2.2 | 0.01 / 1.2 | – | – | 0.03 / 1.3 | 0.04 / 2.1 |
| cos(t̂, task direction) median | 0.71 | 0.56 | 0.74 | 0.47 | **0.80** | **0.79** |
| t̂ pointing toward the base (cos > 0.5) | 24 % | 21 % | 23 % | 22 % | 24 % | **11 %** |
| sign reversals of t̂ | 0 | 0 | 0 | 0 | 0 | 0 |

- **Engagement is long:** TPPC is engaged on 61–83 % of all ticks, about 4 s per encounter, starting about 1 s before
  the closest approach (R). v0's prediction triggers on almost the whole approach and recovery.
- **The speed target is essentially met:**
  - the circulating control point moves at v_t ≈ 0.21–0.25 m/s against a target of 0.25 m/s;
  - the demanded acceleration is small (median 0.01–0.14 m/s²);
  - the row binds often but with a small slack (median 0.01–0.04 m/s²).
  - Circulation **as defined** (relative tangential speed at the control point) **is achieved** (R).
- **The direction:**
  - v5's selector aligns t̂ better with the task direction (cos 0.80 / 0.79 vs 0.47–0.74), and in M1 halves the
    share of base-pointing tangents (11 % vs 21–24 %).
  - It picks *rejoin* and *forward* most of the time (S1: 55 % / 28 %, M1: 32 % / 61 %), −binormal 16 % in S1.
  - It switches candidates 105 / 71 times per run but never reverses t̂: v0's commit and turn rules hold.
  - **The closed loop did not change:** V5 passes on the base side as deeply as V4 (0.28 / 0.33 m) and tracks no
    better than V4 (R).

### 7.7 Constraint and objective influence: does the QP keep the circulation?

**Paired fixed-state solves** (12 engaged ticks per run, the largest nominal shortfall first; §6.5). Δa_t = cᵀ(q̈_on − q̈_off)
is the change the formulation makes to the tangential acceleration at one fixed state.

| run | ask (median) [m/s²] | Δa_t (median) [m/s²] | ratio Δa_t / ask (median) | free-space ratio | HOCBF-only already met it | normal side effect |
|---|---|---|---|---|---|---|
| V0 S1 (bias) | 1.95 (= tᵀJ_p b) | 0.65 | **0.36** | – | – | – |
| V0 M1 (bias) | 1.08 | 0.13 | **0.22** | – | – | – |
| V3 S1 | 0.76 | 0.71 | **0.94** | 0.98 | 0 of 12 | ≤ 0.002 m/s² |
| V3 M1 | 0.38 | 0.27 | **0.74** | 0.94 | 1 of 12 | ≈ 0 |
| V4 S1 | 0.51 | 0.46 | **0.91** | 0.98 | 0 of 12 | ≤ 0.002 |
| V4 M1 | 0.49 | 0.35 | **0.84** | 0.95 | 1 of 12 | ≈ 0 |
| V5 S1 | 0.88 | 0.83 | **0.94** | 0.98 | 0 of 12 | ≤ 0.001 |
| V5 M1 | 0.44 | 0.34 | **0.81** | 0.95 | 0 of 12 | −0.002 |

- **The QP keeps most of the in-QP circulation (R, local):**
  - v3 / v4 / v5 deliver 74–94 % of what they ask, close to the free-space bound ρw‖c‖²/(1 + ρw‖c‖²) ≈ 0.94–0.98;
  - v0 delivers 22–36 % of its (much larger) request.
  - In absolute terms the delivered tangential change is similar: v0 0.65 / 0.13 m/s², v3–v5 0.27–0.83 m/s².
  - **Direct integration removes the attenuation, not the magnitude of the push** (D from the table).
- **The fight with the nominal is resolved inside the QP,** where it is priced explicitly. The nominal is below the
  demand on 59–69 % of engaged ticks (it pulls the control point backward along t̂), as with v0 (64–98 % in the
  earlier campaigns).
- **Opposing families (R):**
  - At the paired ticks, the active families **with** circulation are the obstacle rows (all runs), plus joint-limit
    rows (V3 S1, V4, V5 S1) and singularity rows (V5 M1).
  - The obstacle slack at those ticks is unchanged or smaller with circulation (V3 S1 0.004 → 0.002).
  - Over whole runs the obstacle slack maximum is **not** smaller: V4 M1 reaches 11.8 (B 2.5), V5 S1 2.6 (B 8.0).
  - Whether a circulation price ever bought obstacle slack in the closed loop cannot be read from 12 ticks
    (**U** beyond those ticks).
- **v4's sensitivity is the right diagnostic.** P = I + λw ccᵀ, so the identity-Hessian dual attribution used for v0
  does not apply. The paired solve measures the full change of the minimiser, with the KKT system re-solved, so it is
  valid for v4 (D, §6.5).

### 7.8 Computation

| | B | V0 | V1 | V2 | V3 | V4 | V5 |
|---|---|---|---|---|---|---|---|
| QP solves per tick | 1 | 1 | 2 | 2 + selector | 1 | 1 | 1 |
| allocated / effective variables | 14 / ≤ 11 | 14 / ≤ 11 | 14, plus v1's second QP | 14, plus v1's second QP | 15 / ≤ 12 | 14 / ≤ 11 | 15 / ≤ 12 |
| rows mean (S1 / M1) | 23.6 / 23.6 | 25.0 / 24.0 | 24.7 / 24.7 | 22.8 / 26.0 | 24.5 / 23.6 | 24.6 / 24.0 | 24.7 / 23.7 |
| solve p50 [ms] (S1 / M1) | 2.87 / 2.89 | 2.88 / 2.96 | 3.87 / 3.86 | 3.07 / 3.00 | 3.07 / 3.04 | 2.88 / 2.97 | 3.02 / 3.09 |
| QP rate [Hz] | 99.6–99.7 | 99.8–99.9 | 97.2–97.5 | **87.3–89.1** | 99.6–99.7 | 99.5–99.9 | 99.7 |
| jerk p99 [rad/s³] (S1 / M1) | 84 / 130 | 139 / 133 | 282 / 276 | 257 / 375 | 159 / 136 | 139 / 156 | 144 / 153 |

- **Effective variables** = q̈ (7) plus the slacks whose family has rows on that tick: obstacle, self-collision,
  joint-limit, singularity, and the circulation slack for v3 and v5.
  - The joint-limit and singularity slacks count only on ticks with those rows.
  - The Link Speed Cap slack is never effective; neither are the two remaining allocated slack columns, whose
    families are off in REF.
- v3 adds one row and one column, always allocated, inert when w = 0. v5 adds about 0.4 ms of selector time.
- v4 makes the 7×7 Hessian block dense (28 stored upper-triangle entries instead of 7) and re-factorises each tick;
  no measurable solve-time cost (R).
- Command jerk: v3–v5 are like v0 (p99 1.0–1.9× B); v1 and v2 are 2–3× B.

## 8. Visual and qualitative analysis

### 8.1 Trajectories

![S1 trajectories](analysis/plots/traj_S1.png)

![M1 trajectories](analysis/plots/traj_M1.png)

Each column is one configuration over the whole 30 s episode. Top row: front view (the task plane). Bottom row: top
view, where lower x means toward the robot base.

- **S1, top view (R):**
  - B's loop stays within 0.15 m of the plane: it turns back before the ball.
  - V0, V1, V3, V4 and V5 all trace a **flattened loop toward the base**: the pass behind the ball happens 0.2–0.3 m
    inside the task plane.
  - V3's loop is the tightest, V0's and V1's the deepest.
  - V2's loop leaves the plane **outward** (x up to 0.65 m) and then far to +y: the far-side passes that touched the
    ball.
- **M1 (R):**
  - B, V0, V3, V4 and V5 look alike: inward excursions at the two lateral passes, and the path in between.
  - V1 and V2 leave the workspace region of the task: V2 spends most of the episode at x < 0, behind the base.

### 8.2 What happens in an encounter (S1, the first pass, t ≈ 3–8 s)

Verified on the rendered frames (§8.4).

- **B:** the hand approaches the ball along the circle, slows, turns back (phase reversal about 147°) and cuts across
  the circle's interior to the far side of the circle. It never passes the ball.
- **V0:** the hand keeps going, drops about 0.3 m toward the base under the ball, comes up behind it and rejoins
  0.6 s (mean) after the encounter ends.
  - In the 2nd and 3rd cycles it has then left the path over 271–277° of phase, 177–183° of it free arc.
  - The 1st encounter, 10 s long, is a slow pass that rejoins almost at once (5°).
- **V3:** the same manoeuvre with a shallower dip (0.22 m). It rejoins earlier (0.40 s mean), after leaving the path
  over 241–251° per cycle. It is the visually
  closest to "going around" among the TPPC versions, **but it is still a pass on the base side through the
  circle's interior**, not around the ball on the task side.
- **V4, V5:** between V3 and V0.
- **V2:** the hand swings outward, around the far side of the ball, with the arm body crossing the ball, a contact in
  the truth.

A passing manoeuvre can look convincing on video and still not be task-preserving. The criteria of §6.4 require the
pass on the task side with ≤ 5 cm toward-base excursion and little skipped free arc. **No run satisfies them.** The
TPPC versions *look* more like circumvention than B because the arm keeps moving and gets past the ball. Geometrically
they leave the path for 150–210° of **free** arc per cycle, which is the shortcut through the circle's interior.

### 8.3 Video index

> **Video retention (2026-12-20, C-130).** Kept: `overview_{S1,M1}_{full,clip}`, `pair_B_V0_S1_full`, `pair_V0_V3_S1_full`, `pair_V0_V3_M1_full`. The other videos named here were deleted; reasons and
> regeneration: [`TPPC_CLEANUP_SECOND_PASS.md`](../../TPPC_CLEANUP_SECOND_PASS.md).

All videos are in `~/franka_baseline_evidence/cbf_reactivity/tppc_unified_20261218/videos/`:
- `*_full.mp4`: the 30 s episode at real time;
- `*_clip.mp4`: a 6 s half-speed window (S1: 2.5–8.5 s, the first pass; M1: 22.5–28.5 s, the encounter with every M1
  violation).

**Layout:**
- Every panel uses the same fixed camera; the panels are synchronised on simulation time.
- The nominal path is drawn as green dots, the obstacle as a red sphere.
- Labels name the configuration and the cell. The title states "LINK SPEED CAP OFF".
- The strip under the panels shows:
  - truth clearance with d_safe;
  - contour and time-indexed tracking error;
  - on-path progress;
  - TPPC weight w and v_t;
  - the circulation residual e (v3–v5);
  - QP or fallback.
- **Arrows** (camera projection fitted in the on/off campaign, 1.5 px median error):
  - white circle: TPPC's control point;
  - cyan: n̂;
  - magenta: t̂·w;
  - yellow: the task direction (preview).
  - For B the arrows show v0's **shadow** tangent, not applied. V1 and V2 have no per-tick log, hence no arrows.

| file | configurations | scenario | watch at | what to observe | control |
|---|---|---|---|---|---|
| `overview_S1_full.mp4` / `_clip` | B, V0, V1, V2, V3, V4, V5 (4 + 3 grid) | S1 | 3–8 s, then every 6 s | B turns back; V0/V1/V3/V4/V5 pass under the ball toward the base (depth V3 < V4 ≈ V5 < V0); V2 passes on the far side and touches the ball | directly controlled (V2 at 87 Hz) |
| `overview_M1_full.mp4` / `_clip` | the same | M1 | 4–8 s, 14–18 s, 24–28 s | V1 and V2 lose the circle after the first pass; the others alike; the 25–26 s violation in V0, V3, V4 (strip row 1) | directly controlled (V2 at 89 Hz) |
| `pair_B_V0_{S1,M1}_*` | B vs V0 | both | S1 3–8 s | turn-back vs base-side pass; B's shadow t̂ vs V0's applied t̂ | directly controlled |
| `pair_V0_V3_{S1,M1}_*` | V0 vs V3 | both | S1 3–8 s; M1 24–27 s | same manoeuvre, shallower and earlier rejoin with v3; M1: v3's violation | directly controlled |
| `pair_V0_V4_{S1,M1}_*` | V0 vs V4 | both | as above | v4 ≈ between | directly controlled |
| `pair_V0_V5_{S1,M1}_*` | V0 vs V5 | both | as above | v5's tangent (magenta) closer to the yellow task direction, the same base-side pass | directly controlled |
| `pair_V3_V4_{S1,M1}_*` | V3 vs V4 | both | as above | constraint vs objective: nearly the same motion | directly controlled |

**Historical recordings.** v1 and v2 were rerun here under the frozen architecture (flags only), so no historical
video is needed for a like-for-like view. The earlier videos (T01–T04, V01–V06) are in their own campaign folders
and used older architectures.

### 8.4 Frame validation

`analysis/frames/` holds synchronised frames:
- `overview_S1_t{4.5,5.8,7.0}.png`: the S1 first pass;
- `overview_M1_t{25.0,25.7}.png`: the M1 violation encounter;
- `pair_B_V0_S1_4.6_5.6_6.6.png`: B (left) and V0 (right) enlarged.

What the frames show (R, visual, consistent with the geometry of §7.5):
- **S1, B:** the hand rises above and beside the ball and, by 6.6 s, has swung back across the circle to its right
  side (the turn-back and chord).
- **S1, V0:** the hand drops to the ball's height on the far side of the ball from the camera, then appears just
  above the ball in a compact posture.
  - The camera stands in front of the task plane (x ≈ 1.0 m), so "far side from the camera" is the base side,
    matching the geometry's base-side pass.
  - V3, V4 and V5 show the same posture at 5.8 s.
- **S1, V2:** the arm is extended outward, toward the camera and to the right, around the ball: the far-side pass.
- **M1, 25.7 s:**
  - B, V0, V3, V4 and V5 hold the hand next to the ball near the top of the circle;
  - V1's hand is below the circle;
  - V2's arm is stretched to the left, away from the task, behind the base.

**Limitation.** The fixed camera looks along the base direction from the front, so depth toward the base is
foreshortened. The depth numbers come from the truth geometry, not from the frames.

## 9. Scientific discussion

One seed per scenario, two scenarios. Every closed-loop statement below is about **these runs** (R). Mechanistic
statements are labelled D (derived) or I (inferred).

### 9.1 The central observation

**Circulation, as TPPC defines it, is achieved, yet it does not produce task-preserving circumvention.**

- **The definition:** a relative tangential speed of v_c = 0.25 m/s at the closest control point, along a tangent
  chosen in the obstacle's tangent plane.
- **It is met:**
  - with the in-QP formulations, the control point moves at 0.21–0.25 m/s along t̂ while engaged (§7.6);
  - the QP delivers 74–94 % of each demand at fixed state (§7.7).
- **Yet:**
  - the arm passes every static obstacle **on the base side**, 0.22–0.31 m inside the task plane;
  - it traverses 150–210° of free arc off the path per cycle;
  - it tracks worse than the HOCBF-only baseline (§7.4, §7.5).
- **Why (D, from the geometry):**
  - the tangent plane at the control point contains directions that go around the ball toward the base as well as
    away from it;
  - a speed demand along t̂ is satisfied by either;
  - nothing in v0–v5 penalises the depth of the excursion out of the task plane or the arc skipped;
  - the HOCBF's normal push and the nominal's pull toward the next target both have components toward the interior
    and the base, so the cheapest motion that meets "move tangentially at 0.25 m/s" is the inward one (I).
- **v5's improved direction** (cos with the task direction 0.80 vs 0.47–0.74) did not change this.
  - The tangent is chosen at the **control point** on the arm.
  - Its realisation was scored at the end effector **for one step**, but the closed loop is dominated by the
    nominal and the HOCBF over the next seconds (I).

### 9.2 Answers to the research questions

| question | answer | label |
|---|---|---|
| Does TPPC provide a meaningful improvement over the HOCBF-only baseline? | **No, not in these runs.** S1: every version tracks worse than B (contour RMS +3.8 to +8.8 cm, beyond the 1.5 cm yardstick). Its only qualitative change is passing instead of turning back, and the pass is a base-side shortcut. M1: v0/v3/v4/v5 are within the yardstick of B; v1/v2 are much worse. B never violated d_safe; v0, v3 and v4 did in M1 (perception-coupled), v2 touched the ball in S1. | R |
| Is direct QP integration preferable to external reference modification? | **On formulation grounds, yes.** One QP, no bias fighting the nominal outside the optimiser, exact deactivation at w = 0, and the conflict priced explicitly. Locally the QP keeps 74–94 % of the demand vs 22–36 % for v0. **In the closed loop, modestly:** v3 tracks better than v0 in S1 (beyond the yardstick) with a shallower dip; M1 is within the spread. | D (formulation), R (local and closed loop) |
| Is a circulation constraint preferable to a circulation objective? | **Not decided by these runs.** v3 vs v4: S1 tracking 0.142 vs 0.159 m (1.7 cm, at the yardstick) and dip 0.22 vs 0.27 m; M1 within the spread. v4's M1 violation was smaller (8.7 vs 22.9 mm, both perception-coupled). The local effect is similar. Theory: they coincide on {e ≤ 0} with ρ_c = λ_c; they differ only when the nominal already exceeds the demand, where v4 pulls the motion back and v3 does not. | R, D |
| Does direct integration reduce the conflict with the nominal controller? | **It moves the conflict inside the QP, where it is priced; it does not reduce it.** The nominal is still below the demand on 59–69 % of engaged ticks. What disappears is the attenuation of the push, not the opposition. | R, D |
| Does the task-aware direction selection improve genuine circumvention? | **No.** v5 aligns t̂ with the task direction better and halves the base-pointing tangents in M1, but the closed-loop manoeuvre is unchanged: base-side pass, depth 0.28 / 0.33 m, tracking ≈ v4. | R |
| Which formulation best preserves the nominal task? | **B (no TPPC)**, in S1 clearly, in M1 within the spread. Among TPPC versions: **v3**. | R |
| Which produces the smallest unnecessary deviations? | Among the versions that pass the ball: **v3** (depth 0.22 m, contour max 0.23 m in S1). B deviates less (0.15 m) but never passes. | R |
| Which has the strongest mathematical motivation? | **v3 and v4.** Derived from the tangential-velocity dynamics, a single convex QP, exact continuous deactivation, and a proven equivalence region. v5 adds a principled one-step realisation model but five weights. v1 and v2 rest on hierarchical stages and rollout heuristics. | D |
| Which is the most computationally efficient? | v0 and v4 (no extra variable), then v3 (one row and one column). All solve in ≈ 2.9–3.1 ms p50 at about 100 Hz. v5 adds about 0.4 ms; v1 adds a second QP (97 Hz); v2 cannot run at 100 Hz on this host (87–89 Hz). | R |
| Which is the most promising starting point for theoretical development? | **v3** (or v4, the same problem on {e ≤ 0}): the circulation demand sits inside one convex QP with the HOCBF, so its compatibility with the safety rows can be analysed in one place. | D, I |
| Which components could be a novel contribution? | (hypothesis level, not checked against the literature, **U**) the soft circulation row whose weight enters as √w, giving exact continuous deactivation and a priced, single-QP coexistence with HOCBFs; the QP-consistent realisation J_ee J_pᵀu / ‖J_pᵀu‖² for choosing a circulation direction at the end-effector level; the evaluation method (encounter geometry + paired fixed-state solves) that separates "circulates" from "preserves the task". | U |
| Which aspects remain heuristic? | The engagement law (smoothstep thresholds, 1.5 s preview, rate limit); v_c and k_c; the goal-projection tangent and its commit / turn rules; v5's candidate set and weights; ρ_c = λ_c = 100. | V (parameters), D |
| Which limitations prevent stronger safety or convergence claims? | Soft HOCBFs (no forward-invariance guarantee, slack observed); circulation priced not prioritised (ρ_obs / ρ_c = 10); perception errors of 2–20 cm at the closest approach; no liveness or convergence argument (no proof the arm gets past or rejoins); one seed and one geometry per scenario. | D, R |

### 9.3 Verified, derived, hypothesised

- **Verified (V/R):**
  - isolation (no bias, no cap rows, flags);
  - every number in chapter 7;
  - the base-side passes (geometry and frames);
  - v2's far-side passes and its perception-blind contacts;
  - the shared M1 violation window with perception optimism.
- **Derived (D):**
  - v3 = v4 on {e ≤ 0};
  - exact deactivation;
  - the free-space bound on the delivered fraction;
  - circulation speed does not determine the side of the pass.
- **Hypotheses (I):**
  - the inward pass is the cheapest way to meet the speed demand given the nominal and HOCBF pulls;
  - the far side is unsafe here because of occlusion;
  - a demand on the end effector (not the control point) would change the side.
- **Unverified (U):** novelty relative to the literature; whether any result holds on other seeds or geometries.

## 10. Recommended research direction (for discussion; nothing implemented)

### 10.1 Most promising formulation

**v3: constraint-only circulation in the single QP**, as the base.
- It is the simplest in-QP form: one row, one slack.
- Deactivation is exact.
- The fixed-state evidence shows the QP keeps the demand.
- It had the best task preservation among the TPPC versions here (S1, beyond the yardstick vs v0).

v4 should be kept as its analytical twin, not as a competitor: on {e ≤ 0} they are the same problem.

### 10.2 Most promising components across versions

- From v3: the √w-weighted soft row in the safety QP, with no bias.
- From v5: the **QP-consistent realisation** of a candidate direction, Δq̈_u = J_pᵀu / ‖J_pᵀu‖², scored at the
  end effector. It is the only piece that connects the control-point tangent to the task.
- From v0: the predictive engagement (it works, but is too long: 61–83 % of ticks) and the commit / turn rules
  (no reversals in any run).
- From the evaluation: the encounter geometry (side, depth, free arc skipped) and the paired fixed-state solves.
  Without them, "circulation achieved" and "task preserved" are easily confused.

### 10.3 Principal unresolved problems

1. **What circulation should demand.** A speed along an obstacle tangent at the closest control point does not
   distinguish a base-side shortcut from a task-side circumvention (§9.1). This is the main problem, more than the
   integration form.
2. **The side of the pass and its safety under perception.**
   - The only formulation that passed on the far side (v2) did so blind: 19–20 cm of perception optimism.
   - A task-side circumvention is only meaningful if the far side is perceived.
3. **Priority.** Circulation is priced (ρ_obs / ρ_c = 10), not lexicographic. The obstacle slack maximum was not
   reduced, and whether circulation ever bought obstacle slack is open.
4. **Engagement length.** 61–83 % of the episode is "engaged". It is unclear whether a shorter, better-timed
   engagement would reduce the excursion.
5. **No liveness or convergence argument** for getting past the obstacle and rejoining the path.

### 10.4 Potential theoretical improvements (to discuss)

- **Formulate circulation at the task level:**
  - a demand on the end effector's motion in the task plane, e.g. phase progress θ̇ along the path or the
    out-of-plane velocity;
  - or a CBF/CLF-style condition on a task-progress function;
  - instead of, or coupled to, the control-point tangential speed.
- **Add a side or depth term that is derived, not tuned:**
  - e.g. a soft bound on the end effector's normal distance to the task plane during engagement, with the same √w
    deactivation;
  - analyse its compatibility with the obstacle HOCBF (when does the intersection of the safe set and the
    "stay near the plane" set allow a pass?).
- **Study the compatibility of the circulation row and the HOCBF rows in the single QP:**
  - the conditions under which the circulation demand is feasible without obstacle slack;
  - a lexicographic variant only if those conditions fail often.
- **Replace the one-step realisation in v5** by a short linearised preview consistent with the QP. This is not an MPC:
  a few steps of the same linear map.

### 10.5 Potential experimental improvements

- More seeds and a third geometry (an obstacle placed off the task side) to separate the formulation from one geometry.
- A diagnostic run with the perception error measured at the far side (it is unclear whether the far side is
  observable at all with the current camera). This is not a perception redesign, and it needs your approval.
- The yardstick from repeated runs of B itself, not of the cap-on REF.
- Report per-encounter side, depth and free arc as primary metrics from the start.

### 10.6 Next steps (proposed; awaiting your decision)

1. Decide what TPPC should guarantee or demand at the task level (§10.3 item 1). This is a mathematical choice to
   discuss before any code.
2. If the choice is a task-plane or phase-progress term, derive it on top of v3's single QP, with the compatibility
   analysis of §10.4.
3. Re-measure the baseline spread with repeats of B on both scenarios.
4. Only then implement and test one new formulation against B and v3.

