# Audit: tangential-motion mechanisms of `cbf_safety_filter` (read-only, 2026-12-01, C-094)

**Scope.** This is a mathematical and implementation audit of every mechanism in the filter that moves
the arm *around* an obstacle instead of only *away* from it:

1. the tangential bias;
2. lateral evasion;
3. go-around;
4. outrun evasion;
5. livelock escape.

It is the starting point for the next research objective: an **adaptive circulation inequality inside
the HOCBF-QP**. That inequality is *not* implemented here. Nothing in this audit changed code or
defaults.

**Source.** Working tree of `experiment/cbf-reactivity` on 2026-12-01 (HEAD `f130548` plus the
uncommitted Stage 5/5x work and the opt-in `compute_opts`). Line numbers were read today. Chapter 06
§6.3–6.8 is the earlier, baseline-pinned description; where its line numbers differ, this file is
current.

**Labels.** V = Verified (code), D = Derived (mathematics), R = Runtime (recorded), I = Inferred,
U = Unverified (`00_INDEX.md` §2).

---

## 0. Summary

| # | Mechanism | Where it acts | Trigger | Direction source | Magnitude | Default: hardware launch | Default: Gazebo `full` |
|---|---|---|---|---|---|---|---|
| 1 | Tangential bias | **objective** (adds to q̈_nom) | any obstacle **or self-collision** row with h̄ < 0.30 m, and q̈_nom ≠ 0 | the nominal's component orthogonal to each row (joint space); fallback: q̇'s orthogonal component | 0.5 × Σ_rows w·‖·‖, capped 2 rad/s², EMA τ ≈ 95 ms | ON (gain 0.5) | ON (gain 0.5) |
| 2 | Lateral evasion | objective | closing, and stopping distance ≥ 0.7 × gap (acceleration box) | ⟂ obstacle velocity, away from its line of travel (Cartesian) | 1.5 rad/s² × urgency per row (Jᵀ, normalised), capped 3 | ON (`lateral_evasion: true`) | ON |
| 3 | Go-around | objective (+ an "inward cut") | closest obstacle row h̄ < 0.15 m (release at 0.225 m) | the task's own tangential intent, side **held** | speed loop to 0.25 m/s, ≤ 2.5 m/s² Cartesian, DLS, cap 8 rad/s², jerk 10 rad/s³ | **ON** (node YAML, the launch does not override it) | **OFF** in every condition |
| 4 | Outrun evasion | objective | closing speed ≥ 0.6 × 0.8 × retreat speed available (velocity box), h̄ < 0.30 m | blend of n̂ and the fastest direction ⟂ v_obs | 1.5 m/s² × w × closing-speed factor, DLS, cap 3 | OFF | OFF |
| 5 | Livelock escape | objective | QP bending the nominal (> 1.5 rad/s²) while the arm makes < 0.05 rad progress in 0.5 s, for 1 s | ⟂ v_obs (or ⟂ n̂ for static), projected onto the **null space** of the nearly binding rows | 2 rad/s² × ramp(0.3 s), ≤ 2 s, then 2 s cooldown | ON (`livelock_escape: true`) | ON |

**Headline conclusions.**

- **No mechanism is a constraint (V).** All five add a vector to q̈_nom. That changes only the QP's
  linear term (−q̈_nom). The barrier rows, the slack structure, the state box and the slew box are the
  same with or without them. A bias can therefore never *enlarge* the feasible set or produce motion
  the barrier forbids. It can only be clipped by the QP. The corollary: none of them can guarantee
  circulation. When the barrier binds, the QP projects any bias onto the feasible set, and a symmetric
  configuration (D, §6.2) defeats all of them except the livelock nudge, which arrives only after
  ≥ 1 s of stall.
- **The tangential bias is effectively always on (R, §7).** In the furnished DIAG scene it is non-zero
  on 91–99 % of logged ticks and sits at its 2 rad/s² cap at p95. The row that dominates it most
  often is a **self-collision** row (`sc:link5/hand`), not an obstacle. Its raw magnitude reaches
  18–113 rad/s² before the cap. In practice it behaves as a near-constant perturbation of the
  objective, whose direction is set by whichever row dominates. It is not an obstacle-circulation
  term.
- **Only go-around has a persistent side (V).** It is the one mechanism designed to circulate, with a
  held side, a speed loop and jerk limits. It is ON in the hardware default and OFF in every Gazebo
  condition, so **no simulation evidence exists for the only circulation mechanism the real robot
  runs** (F-8-142).
- **Lateral and outrun evasion are inert for a static obstacle (V).** They require a measured obstacle
  velocity (‖v_vec‖ ≥ 0.15 m/s; closing speed > 0). For a static obstacle the livelock direction is
  ⟂ n̂, with its sign fixed by a component tie-break, not by geometry (D, chapter 06 §6.7).
- **Five additive biases with independent triggers (V/D).** Their sum is unbounded by design
  (2 + 3 + 8 + 3 + 2 rad/s² of caps). Each is computed from the nominal *as already modified by the
  previous ones*, and the state governor fades the nominal *before* all of them (§6.1).

---

## 1. Common structure (V, `nodes/cbf_safety_filter.py::_qp_tick`)

The 100 Hz tick (Gazebo; `qp_rate_hz: 300` in the hardware YAML) shapes the nominal in this order:

```
q̈₀ = q̈_nom,received (or −k_brake q̇ if stale)                        STEP 2
q̈₁ = fade_gov(fade_zone(q̈₀))                                         STEP 3a / 3a+  (L1388, L1439)
q̈₂ = q̈₁ + T(q̈₁)            tangential bias, EMA a_tan                 STEP 3b   L1551–1592
q̈₃ = q̈₂ + G(q̈₂) + C(q̈₂)    go-around bias + inward cut               STEP 3b'  L1594–1617
q̈₄ = q̈₃ + E                 lateral evasion, EMA a_tan                STEP 3c   L1619–1640
q̈₅ = q̈₄ + O                 outrun, EMA a_out                         STEP 3d   L1642–1655
q̈₆ = q̈₅ + L                 livelock, EMA a_tan                       STEP 3e   L1657–1702
QP:  min ½‖W(q̈ − q̈₆)‖² + slack terms   s.t. barrier rows, boxes        STEP 4–5
```

- **EMA.** a = α^(Δt/0.01 s). At 100 Hz: a_tan = 0.90 (τ = −Δt/ln a ≈ 95 ms) and a_out = 0.80
  (τ ≈ 45 ms) (V, `__init__`; chapter 06 §6).
- **Update rates.** The geometry the mechanisms use (rows, J_p, n̂, obstacle velocity) comes from the
  **50 Hz constraint snapshot** (`ConstraintBuilder.build`). Mechanisms 2, 4 and 5 compute their
  direction there; mechanisms 1 and 3 compute it at the tick from snapshot geometry and the tick's
  q̇ (V).
- **Common gate.** Mechanisms 1, 2, 4 and 5 add their bias only when n_c > 0. Go-around runs every
  tick and fades by itself.
- **Relation to P2 (lexicographic slack, configuration B).** Stage A (min Σŝ) does not see q̈_nom.
  The biases act in stage B only, *after* the minimal slack is fixed (D, `cbf_qp_rows.py`). In the
  shipped family-slack QP (configuration A) the bias and the barrier trade off in one objective. A
  bias with a component *into* a row then raises the quadratic-slack leakage of F-8-90 (D).

---

## 2. Tangential bias (`utils/cbf_qp_assembly.py::tangential_bias` L340; node STEP 3b)

**Formulation (V/D).** E = {i : group_i ∈ {OBS, SC}, h̄_i < m}, with m = `cbf_tangential_engage_margin`
= 0.30 m. For each i ∈ E with ‖a_i‖² ≥ 1e-12:

```
â_i  = a_i/‖a_i‖                           (joint space; a_i = n̂ᵀJ_p for obstacle rows, ∂d_sc/∂q for sc rows)
p_i  = q̈₁ − (q̈₁ᵀâ_i) â_i                   nominal ⟂ row i
s_i  = smoothstep(clip(‖p_i‖ / (0.15‖q̈₁‖), 0, 1))
f_i  = (v_i/‖v_i‖)·clip(‖v_i‖/0.05, 0, 1)·‖q̈₁‖,   v_i = q̇ − (q̇ᵀâ_i)â_i
w_i  = clip((m − h̄_i)/m, 0, 1)
T_raw = g · Σ_i w_i (s_i p_i + (1 − s_i) f_i),    g = 0.5,   ‖T_raw‖ capped at 2.0 rad/s²
T ← a_tan T + (1 − a_tan) T_raw
```

**Activation and deactivation.**
- On: n_c > 0, at least one OBS or SC row with h̄ < 0.30 m, and ‖q̈₁‖ ≥ 1e-9.
- Off: none of these hold, in which case the raw bias is 0 and T decays with τ ≈ 95 ms.
- There is no hysteresis and no memory of side.

**Direction and magnitude.**
- *Direction.* Per row it is the nominal's own component orthogonal to that row, in the Euclidean
  **joint-space** metric. It is not a Cartesian tangent and it is not inertia-weighted.
- *Fallback.* When the nominal is nearly parallel to the row, the fallback is the current velocity's
  orthogonal component. The side is then "wherever the arm is already drifting".
- *Magnitude.* It scales with ‖q̈₁‖ (the nominal's own norm), with the depth weight w_i, and with the
  number of engaged rows. The cap sets the final value (R, §7).

**What it modifies.** The QP target only (V).

**Properties (D).**
- Each row's own contribution leaves that row's ḧ unchanged to first order: â_iᵀp_i = 0 and
  â_iᵀf_i = 0. With several rows, the contribution of row i generally has a component along â_j:
  **the sum is not orthogonal to the set of rows.** Livelock (§6) is the only mechanism that projects
  onto the joint null space.
- **Symmetric dead zone.** If q̈₁ ∥ â_i (nominal straight into the obstacle) and q̇ ⟂-component = 0,
  then p_i = 0 and f_i = 0, so the bias is exactly 0. This is precisely the CBF-QP undesired-equilibrium
  configuration (D). The tangential bias cannot break symmetry; it can only amplify an asymmetry that
  is already there.
- **Interaction with the governor.** The governor (configuration A) fades q̈₀ toward −k_brake q̇
  *before* this step. Because the bias is proportional to ‖q̈₁‖ and is built from q̈₁'s direction, a
  governor fade turns it into a sideways component of the *braking* command. It vanishes as the arm
  stops (D, ordering L1439 → L1551).
- **Self-collision rows are included,** with the same 0.30 m engage margin on h̄. Typical capsule gaps
  in the pentagon task are ~0.1 m, so at least one SC row is engaged almost permanently (R, §7). That
  makes the bias a standing objective perturbation unrelated to obstacles (F-8-141).

**Limitations.**
- No guarantee of circulation.
- No persistent side; the fallback flips with the sign of q̇⊥.
- Metric inconsistency (joint space versus the Cartesian geometry of the obstacle).
- Summation over rows scales with the discretisation into control points (the cap hides it).
- Tracking cost whenever it is engaged without need.

---

## 3. Lateral evasion (`utils/cbf_evasion.py`; builder `_escape_row` L4065; node STEP 3c)

**Formulation (V).** Per obstacle row in the 50 Hz build, with h̄ the tightened barrier value:

```
a_max = max(0, η Σ_j max(a_j lb_j, a_j ub_j)),  η = 0.5,  static acceleration box      (normal_brake_authority)
ḣ     = aᵀq̇ − v_o                                                                       (closing if < 0)
r     = (ḣ²/(2 a_max)) / max(h̄, 0.01);   w = 0 (r ≤ 0.7) … smoothstep … 1 (r ≥ 1);  w = 1 if a_max ≈ 0
ê     = d_⊥/‖d_⊥‖,  d = p_robot − p_obs,  d_⊥ = d − (dᵀv̂)v̂     if ‖d_⊥‖ ≥ 0.02 m        (escape_direction)
      = top eigenvector of MMᵀ, M = [u₁ᵀJ_p; u₂ᵀJ_p], sign toward d_⊥                    (head-on)
g_k   = J_pᵀê_k;   E_raw = 1.5 Σ_k w_k g_k/‖g_k‖ (‖g_k‖ ≥ 1e-3),  ‖E_raw‖ ≤ 3 rad/s²    (evasion_bias)
E    ← a_tan E + (1 − a_tan) E_raw,   added only while the snapshot carries a bias
```

**Activation.**
- `enable_lateral_evasion`.
- A row that is closing (ḣ < 0) faster than the robot can stop within 1/0.7 of the gap.
- ‖v_vec‖ ≥ 0.15 m/s.

**Deactivation.**
- Any of the above lapses.
- **F-3-16 (still present, V L1635–1640):** the filtered E stops being *added* in the same tick in
  which the snapshot stops carrying a bias. The q̈ target therefore steps by up to 3 rad/s².

**Direction and magnitude.**
- *Direction.* Cartesian, ⟂ to the obstacle's velocity, on the side the point already occupies. It
  grows the miss distance to first order.
- *Magnitude.* Fixed 1.5 rad/s² per unit urgency.
- *Mapping.* Joint mapping is by normalised **transpose** (F-3-17): its Cartesian effect J_pJ_pᵀê is
  not parallel to ê.

**What it modifies.** Objective only.

**Limitations.**
- Inert against static obstacles and against slow ones (< 0.15 m/s).
- The direction comes from the raw track velocity, while the trigger comes from the conditioned v_o
  (F-3-20).
- Authority from the *static* box (overstated, under-reports urgency).
- Engages only when braking is close to infeasible. It is a last-resort swerve, not a circulation
  policy.

---

## 4. Go-around (`utils/go_around.py::go_around_step` L86; node STEP 3b')

**Formulation (V).** Geometry (h̄, J_p, n̂) of the obstacle row with the smallest h̄ (`around_best`,
builder L3351). P = I − n̂n̂ᵀ, v = J_p q̇_cbf, a_task = J_p q̈₂, Δt = tick period.

```
w*     = smoothstep((0.15 − h̄)/0.15);   w ← w + clip(w* − w, ±4Δt)
engaged: h̄ < 0.15;   released (side forgotten): h̄ > 1.5·0.15 or no geometry
intent = P (v + 0.3 s · a_task)
side t̂: first engagement  → intent/‖intent‖ if ‖intent‖ ≥ 0.03 m/s, else ±P·(top left singular vector of P J_p), sign along P v
        held              → re-projected P t̂, turned toward intent at β = Δt/1 s ONLY if intentᵀt̂ > 0
a_t    = w · clip(3 (0.25 − t̂ᵀv), ±2.5)   [m/s²]
raw    = J_pᵀ(J_pJ_pᵀ + 0.05² I)⁻¹ (a_t t̂),  ‖raw‖ ≤ 8 rad/s²
bias  ← bias + clip_norm(raw − bias, 10Δt)            (jerk bound 10 rad/s³)
cut    = DLS(−w · min(n̂ᵀa_task, 0) · n̂)               (removes the task's push INTO the obstacle; not rate-limited)
```

**Activation and deactivation.**
- `enable_go_around` must be on, plus the closest obstacle row's h̄ < 0.15 m.
- It releases above 0.225 m (hysteresis) or when the geometry is lost. The weight and the bias then
  fade at their rate limits; the cut disappears in one tick (F-3-16).

**Direction and magnitude.**
- *Direction.* The task's own tangential intent (velocity plus 0.3 s of nominal acceleration), with
  the **side held** across ticks and only allowed to rotate within the same half-plane. Head-on, the
  arm's most-manipulable tangent is used.
- *Magnitude.* A proportional *speed* loop toward 0.25 m/s along t̂. Self-limiting: it pushes only
  until the tangential speed is reached, and *brakes* above it.

**What it modifies.** Objective only (bias + cut), V.

**Properties (D).**
- It is the only mechanism with side memory, a speed target instead of an acceleration impulse, and a
  jerk bound.
- It considers **one** row (the closest), and obstacle rows only, not self-collision.
- The cut along n̂ is mapped through DLS. M(M + λ²I)⁻¹ with M = J_pJ_pᵀ is not isotropic, so the cut
  also has a tangential part (chapter 06 §6.5).
- With a held (p_h = 0) row as the closest, the normal is the base-radial one (F-2-11 reach).

**Status.**
- ON in the hardware default: the node YAML has `enable_go_around: true` and
  `torque_control_stack.launch.py` exposes no argument for it.
- OFF in every Gazebo condition (`conditions.yaml`, "newest mechanism, no A/B evidence").
- **Never exercised in any recorded Gazebo cell of this study** (V: `cbf_params.enable_go_around:
  false` in the manifests; R: `ga=0.000` in every CBFDIAG line of the O1 cells, §7).

**Limitations.**
- Single closest row. With two obstacles, or with alternating closest rows (wedge), t̂ is re-projected
  onto a changing n̂ and the side can drift (I).
- The intent can be near zero exactly in the symmetric case. It then falls back to the manipulability
  tangent, a deterministic side choice, not a geometric one.
- No awareness of other rows: the tangential push can drive a different control point into a second
  obstacle; only the QP rows prevent it.

---

## 5. Outrun evasion (`utils/evasion_direction.py`; builder `_outrun_bias` L4149; node STEP 3d)

**Formulation (V).**

```
v_avail = max(0, Σ_j max(a_j q̇min_j, a_j q̇max_j))       velocity box, q̇max = qdot_box
r       = v_close / (0.8 · max(v_avail, 0.30))           (outrun_ratio)
w       = smoothstep((r − 0.6)/(1 − 0.6))                (blend_weight)
ê_lat   = argmax over 72 directions ⟂ v_obs of v_avail(êᵀJ_p), sign toward d_⊥   (lateral_direction)
ê       = normalise((1 − w) n̂ + w ê_lat)
gate    = smoothstep((0.30 − h̄)/(0.33·0.30)),  0 above h̄ = 0.30
O_k     = 1.0 · J_pᵀ(J_pJ_pᵀ + 0.05²I)⁻¹(1.5 · min(v_close/0.5, 1) · w · gate · ê)   ≤ 3 rad/s²
O_raw   = Σ_k O_k, ≤ 3 rad/s²;   O ← a_out O + (1 − a_out) O_raw,  added only while present (F-3-16)
```

**Activation.**
- `enable_outrun_evasion` (OFF everywhere).
- v_close > 0 and a track velocity.
- r > 0.6, h̄ < 0.30 m.

**Direction and magnitude.**
- *Direction.* Rotates continuously from the normal retreat to the fastest lateral direction as the
  obstacle becomes un-outrunnable.
- *Magnitude.* Proportional to the closing speed (saturating at 0.5 m/s).

**What it modifies.** Objective only.

**Limitations.**
- Moving obstacles only.
- For 0 < w < 1 it still contains a +n̂ component (D).
- Its trigger uses the velocity box, while lateral evasion's trigger uses the acceleration box: two
  different authority models for the same question (D).

---

## 6. Livelock escape (`utils/livelock.py::LivelockDetector` L85; builder `_livelock_direction` L4101; node STEP 3e)

**Formulation (V).**

```
blocked = n_c > 0 ∧ dir exists ∧ ‖q̈_nom,raw‖ > 1.0 ∧ ‖q̈_safe,prev − q̈₆,prev‖ > 1.5   [rad/s²]
moving  = ‖q(t) − q(t − 0.5 s)‖ > 0.05 rad
IDLE →(blocked ∧ ¬moving) STALLING →(1 s) ESCAPING: mag = min(τ/0.3, 1)
ESCAPING →(¬blocked or 2 s) RELEASING (mag ↓ at 1/0.3 s⁻¹) → COOLDOWN 2 s → IDLE
axis  = v_obs if ‖v_vec‖ ≥ 0.15 else n̂
ê     = lateral_direction(axis, J_p, qdot_box, d)       fastest direction ⟂ axis (72 samples)
g     = J_pᵀê,  A = [a_closest; up to 3 rows with h̄ < 0.05 m];   g ← (I − Aᵀ(AAᵀ)⁺A) g,  dir = g/‖g‖
L    ← a_tan L + (1 − a_tan) · 2.0 · mag · dir,   added while n_c > 0 (fades properly)
```

Rows are considered only if h̄ < `livelock_engage_gap` = 0.25 m.

**What it modifies.** Objective only. It is the **only** mechanism whose direction is projected onto
the null space of the nearly binding rows, so to first order it does not change any of those rows' ḧ.

**Properties (D).**
- **Breaks symmetry.** It is the only mechanism that can leave the exact symmetric equilibrium of §2:
  its direction does not depend on the nominal. It does so only after ≥ 1 s of stall, with a
  ≤ 2 s escape and then a 2 s cooldown, so a persistent equilibrium is attacked at most every ~5 s.
- **Static obstacle.** The side comes from the "largest component positive" tie-break, because
  d ∥ n̂ makes d_⊥ = 0 (chapter 06 §6.7). It is deterministic, but not chosen for the task.
- **The blocked test includes the biases themselves.** It compares against the *shaped* nominal of
  the previous tick, which includes the tangential, evasion and livelock biases. A large tangential
  bias that the QP clips therefore counts as "blocked" (I).
- **Interaction with the governor (I).** In configuration A, the faded nominal q̈₆ is close to −k q̇
  near the obstacle, and q̈_safe ≈ q̈₆. The blocked test then fails even when the task is stuck, so
  the governor can suppress the livelock escape. The recorded escape counts are in §7.

**Limitations.**
- Reactive (after a stall), not anticipatory.
- Fixed gain.
- Pre-defined durations unrelated to the geometry.

---

## 7. Recorded activity (R)

Script: `~/franka_baseline_evidence/cbf_reactivity/tangential_audit_20261201/scripts/tan_activity.py`.
It parses the filter's own CBFDIAG lines (printed when n_c > 0, throttled) and the LIVELOCK warnings
of the O1 cells. Results are in `tangential_audit_20261201/tables/`.

- Scene: furnished DIAG laboratory, real depth.
- Scenarios: `pentagon_static_baseline`, `pentagon_lateral_osc`, `pentagon_multi_mixed`.
- Configurations: A (governor ON) and B (governor OFF + P2 + P4 + PIECE).
- Executor: multi and single.
- Seeds: 0 and 1.

Full table: `tangential_audit_20261201/tables/tan_activity_o1.md`. CBFDIAG lines are printed only while n_c > 0, about
850 per 30 s episode.

**Activity by mechanism (all 24 cells).**

| Mechanism | Measured activity |
|---|---|
| Tangential bias | Non-zero on **91–100 %** of lines. Filtered magnitude p95 **1.90–1.97 rad/s²** against its 2.0 cap. Raw magnitude before the cap 16–121 rad/s² |
| Lateral evasion | Active on **≤ 1.2 %** of lines (moving and combined scenarios only); 0 in the static scenario |
| Outrun, go-around | 0: both off |
| Livelock escape | **0 escapes in all 24 cells** |

**Dominant row of the tangential bias** (`tanrow`, three cells read: O01 static A, O05 moving B, O12 combined B):

| Row | Share of lines |
|---|---|
| `sc:link5/hand` (self-collision) | 54–61 % |
| `fr3_link8` (obstacle) | 25–39 % |
| none | rest |

The tangential bias is therefore a **standing** objective perturbation, mostly produced by a self-collision pair. It
saturates its cap whenever the nominal is large, in A and B alike.

**Combined scenario: the task stalls, but the livelock escape never fires.** In `pentagon_multi_mixed` (static ball on
the path plus a moving ball) every cell completes only 0.02–0.04 laps in 30 s; one cell reads −0.08. The static
scenario completes 4–5 laps and the moving one about 3.

The livelock escape never fires. The sampled CBFDIAG lines of O12 show why:
- ‖q̈_safe − q̈_nom‖ exceeds the 1.5 rad/s² threshold only intermittently;
- the commander's nominal is mostly < 1 rad/s² (`qddot_nom_norm` 0.1–0.2 in the 100-tick lines);
- the arm keeps moving (robot speed 0.01–0.56 m/s).

So "blocked ∧ still for 1 s" is never met (I, from one cell). This is the stall a QP-level circulation constraint
would have to resolve. None of the five existing mechanisms does (§9).

---

## 8. Interactions (D unless marked)

1. **Order dependence.** Each bias is computed from the nominal *including* the earlier ones:
   - go-around's intent includes the tangential bias;
   - lateral evasion and outrun are computed in the build from a different q̇ (snapshot) and are
     independent of the nominal;
   - livelock's blocked test includes all of them.

   Reordering the steps changes behaviour.
2. **Additive, uncoordinated directions.** Tangential (from the nominal's orthogonal part), lateral
   (⟂ v_obs, side of d_⊥), go-around (held side from intent), outrun (fastest ⟂ v_obs) and livelock
   (null-space fastest) can point in different, even opposite, directions on the same tick. Nothing
   arbitrates between them. Their sum is limited only by the individual caps and the QP box/slew.
3. **Different metrics.** Tangential works in Euclidean joint space; the others work in Cartesian
   space, mapped by Jᵀ (lateral) or DLS (go-around, outrun) or projected (livelock). "Tangential" means
   something different for each.
4. **Different geometry sources.**
   - All rows within 0.30 m, including self-collision (tangential).
   - Per obstacle row (lateral, outrun).
   - The closest obstacle row (go-around).
   - The closest row plus ≤ 3 near-binding rows (livelock).
5. **Governor before biases.** In configuration A the state governor's fade is applied first.
   Tangential and go-around then scale with or follow a braking nominal, and livelock's blocked test
   is weakened (§6). In configuration B the biases act on the full task nominal.
6. **QP slew box.** At 100 Hz the hard slew box allows ≤ 0.5 rad/s² change per tick
   (`max_qddot_delta`). A bias step (F-3-16) or a direction flip is spread over several ticks. In the
   shipped QP the slew is ranked above the barriers (F-8-91).
7. **P2 lexicographic (B).** Biases cannot buy slack: stage A fixes ŝ* first. In the family-slack QP
   (A) a bias with a component into a row increases slack leakage (F-8-90). The tangential bias's
   multi-row sum (§2) is such a case.

---

## 9. Implications for an adaptive circulation inequality in the HOCBF-QP (design input; nothing implemented)

What the audit says a QP-level circulation term must do differently (D/I):

1. **Be a constraint (or a prioritised soft constraint), not a bias.**
   - All five mechanisms are objective terms. A bias can always be cancelled by the projection onto the
     barrier set, so it cannot remove the CBF-QP's boundary equilibria.
   - A circulation inequality of the form tᵀ(J_p q̈ + J̇_p q̇) ≥ −k_c (tᵀv − v_c*(h, ḣ, …)) would make
     tangential progress part of the feasible set.
   - For safety it must sit **below** the barrier priority. With P2 that means a stage after A, for
     example a slack-priced row in stage B or a third lexicographic stage. P3's stage-S machinery,
     `cbf_qp_rows.py`, already supports a middle stage. Then stage A's ŝ* is untouched, and
     circulation can never cost barrier slack.
2. **Hold the side.**
   - The tangential bias has no memory and its fallback flips with q̇⊥. Only go-around holds a side.
   - A circulation row needs a persistent orientation, a sign variable with hysteresis chosen at
     engagement as in go-around's `_pick_side`, or it will chatter between the two tangents of a
     symmetric obstacle.
3. **Break symmetry explicitly.** In the exact symmetric case every nominal-derived direction is zero
   (§2). The orientation must come from a rule independent of the nominal:
   - manipulability (go-around head-on case);
   - the null-space-fastest direction (livelock);
   - the obstacle velocity (lateral/outrun).
4. **Use smooth geometry.**
   - The Stage 5x lesson (F-8-115/116/119) applies directly: a tangent defined from a non-smooth
     closest-point normal inherits its jumps.
   - Self-collision: use the endpoint-piece rows' normals.
   - Several obstacles or wedges: closest-row switching rotates n̂ (the livelock wedge note). A blended
     or multi-row tangent is needed.
5. **Decide what replaces what.**
   - Tangential bias: to retire or set to gain 0. It is mostly driven by self-collision rows and
     always on (R, §7), so it would otherwise confound any circulation evaluation.
   - Go-around: to subsume.
   - Lateral and outrun: last-resort swerves for moving obstacles. They can stay as an urgency layer,
     or the urgency can become the circulation row's adaptive gain.
   - Livelock: to keep as a watchdog.
   - Without these decisions the evaluation measures a sum of five uncoordinated terms plus the new
     one.
6. **Make it adaptive.**
   - *Engage.* Natural engagement signals already exist: the barrier's binding state, ‖q̈_safe − q̈_nom‖,
     the stopping-distance ratio r (lateral), and the outrun ratio.
   - *Target.* The target speed v_c* can grow as h shrinks and as the normal component is blocked.
   - *Release.* It must vanish when the task's progress direction is free, or the robot circulates
     needlessly. The tangential bias's always-on behaviour is the counter-example.
7. **Feasibility and compute.**
   - A circulation row adds one or more rows to the P2 problem. With O2 (certificate skip) and O3
     (capacity buckets) the stage-A cost is unchanged when the barriers are slack-free.
   - The constraint must be built from the same 50 Hz snapshot, with the same stamping, as the
     barrier rows, so the two never disagree about where the obstacle is.
8. **Literature pointers.** The user named the literature as the source. These pointers are U: not
   re-read in this session.
   - Undesired boundary equilibria of CBF-QPs: Reis, Aguiar & Tabuada, IEEE L-CSS 2021; Tan &
     Dimarogonas, "On the undesired equilibria induced by control barrier function based safety
     filters".
   - Circulation / rotational vector-field and "circulation-embedded" CBF formulations for
     manipulators.
   - **Target formulation named by the user (2026-12-01):** Shiqing Wei et al., "Collision Avoidance for
     Convex Primitives via Differentiable Optimization Based High-Order Control Barrier Functions",
     **Section VII-B (circulation inequality)**. This is the reference for the next objective. It is not Xiao &
     Belta's HOCBF (TAC 2022), the only "Wei" entry in the paper draft's bibliography. U: the paper has not been
     read in this study, and nothing from it is implemented.

   The exact references must be checked before they are cited in a chapter.

---

## 10. Consequences of modification

| Change | Affects |
|---|---|
| Retire or zero the tangential bias | Every Gazebo baseline: it is active on > 90 % of ticks (R). It changes q̈ targets near self-collision as well as obstacles. Re-baseline before comparing circulation arms. |
| Enable go-around in Gazebo | Its first A/B evidence. It changes the "full = hardware minus go-around" contract of `conditions.yaml`. |
| Make any bias a row | QP size (P2 capacity, O3), feasibility, stage-A certificate (O2), slack accounting, `cbf_qp_rows.BARRIER_FAMILIES`. |
| Change the bias order | Go-around intent and the livelock blocked test (§8.1). |
| Fix F-3-16 (add while fading) | The lateral, outrun and go-around-cut steps on disengagement. |

## 11. Findings from this audit

F-8-141 (standing, self-collision-driven tangential bias), F-8-142 (go-around without simulation evidence), F-8-143 (combined-scenario stall the mechanisms do not resolve) and F-8-144 (no mechanism is a constraint; symmetric dead zone) (`PROGRESS.md` §4, chapter 16).
