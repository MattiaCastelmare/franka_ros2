# Architecture audit of the TPPC reference configuration REF (D-8-4, checkpoint C-116, 2026-12-16)

**Scope.** This document describes the control problem that **actually runs** in the reference configuration adopted
in D-8-4: R10 REF_NO_GOV, recorded instance **G01** (`G01_moving_s0_REFNG`, `pentagon_lateral_osc`, seed 0). It is
derived from three sources:
- the code at the working tree of 2026-12-16 (branch `experiment/obstacle-aware-reference`);
- the effective parameter set of G01, rebuilt layer by layer;
- G01's runtime logs.

It is not derived from the YAML defaults or from earlier chapters, which serve only as leads. No code, parameter or
default was changed for this audit, and no simulation was run.

**Labels** (`00_INDEX.md` §2):
- **V**: verified in code;
- **R**: runtime-recorded in G01;
- **D**: derived;
- **I**: inferred;
- **U**: unverified.

"ON" in the tables means **enabled in REF**. Whether a mechanism was **active** (produced a nonzero effect) or
**binding** in G01 is given separately, where the logs show it.

**Code locations:**
- `F` = `franka_experiments/franka_experiments/nodes/cbf_safety_filter.py`
- `CSR` = `utils/cbf_state_rows.py`
- `QPA` = `utils/cbf_qp_assembly.py`
- `HL` = `utils/cbf_hard_limits.py`
- `CMD` = `nodes/pentagon_qddot_commander.py`
- `Q2T` = `nodes/qddot_to_torque.py`
- `RTC` = `franka_rt_controllers/src/rt_torque_controller.cpp`

## 0. Effective configuration: how it is assembled (V + R)

The filter's parameters are built in five layers; each later layer overrides the earlier ones. The script
`scripts/effective_params.py` (evidence dir) rebuilds this set. Output: `analysis/audit/G01_effective_params.json`.

1. `franka_experiments/config/fr3_control.yaml` `params:`. The installed copy in the container is identical to the
   source (V, `diff`).
2. `torque_control_stack.launch.py::_filter_params` with the arguments of the simulation condition **`full`**
   (`franka_simulation_experiments/config/conditions.yaml`).
3. The harness's condition overrides `set:=lateral_evasion=false,livelock_escape=false,outrun_evasion=false,
   enable_go_around=false`.
4. `full`'s `cbf_params` (`enable_go_around=false`, `executor_mode=multi`, `qp_rate_hz=100`).
5. The harness's global `-p` overrides (`r5_wrap.launch.py`, `R5_FILTER_PARAMS`, `stage5_set`, launch arguments).

**Check (R).** The rebuilt set matches all **49** filter parameters that were read back live from G01
(`cell_result.json` `live_params`); there are 0 mismatches. The 7 other live entries are not filter parameters.

**Overrides that the YAML does not show** (F-8-197). They are not bugs, but a reader of `fr3_control.yaml` alone gets
REF wrong:

| Parameter | YAML | Effective in REF | Set by |
|---|---|---|---|
| `enable_zone_ladder` | false | **true** | condition `full` |
| `enable_uncertainty_margin` | false | **true** | condition `full` |
| `enable_latency_compensation` | (false) | **true** | condition `full` |
| `enable_velocity_standoff` | false | **true** | condition `full` |
| `enable_vobs_in_hdot` | false | **true** | condition `full` |
| `obstacle_velocity_source` | residual | **tracker** | condition `full` |
| `obstacle_velocity_normal_rot_max` / `obstacle_velocity_identity_jump` | 0 / 0 | **0.15 rad / 0.10 m** | condition `full` (guards on) |
| `obstacle_input_rate_hz` | – | 90 | camera profile 848x480x90 |
| `qp_rate_hz` | 300 | **100** | condition `full` |
| `enable_go_around` | true | **false** | condition + harness |
| `enable_lateral_evasion`, `enable_livelock_escape` | false | false (`full` turns them on; the harness turns them off again) | harness `set:=` |
| `tppc_enabled` | false | **true** | harness |
| `cbf_tangential_gain` | 0.5 | **0.0** | harness |
| `hocbf_geometric_term` | off | **measured** | harness |
| `retreat_cap_enabled` | true | **false** | harness |
| `state_governor_enabled` | true | **false** | harness (D-8-4) |
| `compute_opts`, `cbf_timing_diag` | '' / false | all / true | harness (computation and diagnostics only) |

The commander gets `governor_enabled=false` (phase governor), `governor_feedforward=original` and
`publish_task_preview=true`. Ground truth (`truth_topic`) is set globally, but only `experiment_logger` subscribes
to it (V, grep). **No controller node reads simulator ground truth.**

## 1. Nominal controller and trajectory generation (`CMD::_tick`, 100 Hz)

| Mechanism | Status | Mathematics | Purpose | Acts on | Parameter / location | Nature |
|---|---|---|---|---|---|---|
| Phase / timing law | ON | s, ṡ, s̈ from a C² soft-start, then constant rate 1/T (T = `path_cycle_time` 6 s) | Progress along the path | Nominal | `timing_law.py`; CMD 990–1001 | Design choice |
| Geometric path | ON | p_d(s) = circle, r = 0.25 m, centre [0.4, 0, 0.45] in the yz plane of `fr3_link0`, straight lead-in from the start pose; v_d = P′ṡ, a_d = P″ṡ² + P′s̈ | Task | Nominal | `path_type: circle`, `path_radius`, `path_center_xyz` (yaml); `trajectory.py` | Task definition |
| Cartesian PD + feedforward | ON | ẍ* = a_d + K_p e + K_d ė (position: K_p 20, K_d 9; orientation: 5, 6); ‖e_pos‖ clipped to `cart_err_max` 0.08 m | Tracking | Nominal | `path_kp_cart`, `path_kd_cart`, `kp_rot`, `kd_rot`, `cart_err_max` | Standard (the error clip is heuristic) |
| Damped least-squares inverse | ON | J⁺ = Jᵀ(JJᵀ + λ²I)⁻¹, λ² = λ²_min + (λ²_max − λ²_min)(1 − w/w_thr)² when w = √det(JJᵀ) < 0.05; λ² ∈ [1e-4, 5e-2] | Conditioning near singularities | Nominal | `lambda_sq_min/max`, `manip_thr` | Standard (Nakamura / Chiaverini) |
| Task acceleration | ON | q̈_task = J⁺(ẍ* − J̇q̇) | Resolved-acceleration control | Nominal | CMD 1063–1070 | Theoretically grounded |
| Null-space posture | ON | q̈_null = N(−k_n(q − q_home) − d_n q̇), N = I − J⁺J, k_n 5, d_n 2; q_home = the start pose | Damps redundant motion | Nominal | `k_null`, `d_null` | Standard |
| Joint clip | ON | q̈_nom = clip(q̈_task + q̈_null, ±q̈_max,j) (joint_limits.yaml) | Bounded output | Nominal | CMD 1093 | Physical |
| Task preview | ON | Publishes p_ref(t + τ_k), k = 1…10, over 1.5 s | Input to TPPC | – (data) | `publish_task_preview`, `task_preview_*` | – |
| Anti-windup soft/hard reset | ON | Blends or snaps the internal (q_d, q̇_d) toward (q, q̇) | Keeps the internal joint reference physical | **Nothing in this pipeline**: the reset touches only the `JointState` setpoint, which no node in the torque chain subscribes to (I, from the topic wiring); q̈_nom does not depend on it (V) | `soft/hard_reset_thr`, `avoid_near_m` | Heuristic, inert here (R: 8 resets in G01) |
| Singularity recovery | **ON** (yaml default) | If stuck (σ_min low, error not improving for `stall_s`): a joint-space quintic back to q_home replaces the task | Escapes singular stalls | Nominal (replaces it) | `singularity_recovery_enabled`; `singularity_recovery.py` | Heuristic. **Never fired in G01** (R) |
| Phase governor (proximity slows s) | OFF | – | – | – | `governor_enabled=false` | – |
| Obstacle-aware / deformed reference (R7, R9) | OFF | – | – | – | `pentagon_reference=time` | – |
| ISO stop in commander | OFF (ISO off) | q̈_nom = 0, phase held | – | – | – | – |

## 2. Mechanisms that modify the nominal before the QP (`F::_qp_tick` STEP 2–3e, 100 Hz)

| Mechanism | Status | Mathematics | Purpose | Acts on | Parameter / location | Nature | G01 |
|---|---|---|---|---|---|---|---|
| Stale / frozen / blind fallback | ON (fault paths) | q̈_ref = −k_brake q̇ (k_brake = 3) when the nominal is older than 0.5 s, the joint state is frozen, frames are empty, or distance is stale (> 0.5 s) | Degrade to braking, never pass through | Nominal (replaced) | `nom_timeout`, `distance_timeout`, F 1407–1467 | Safety fallback (heuristic gain) | Only during startup (R: the "stale → braking" log at startup) |
| Joint-state-stale brake | ON (fault path) | Publishes clip(−k_brake q̇, box) without solving | Same | Final command | `joint_state_timeout` 0.1 s | Fallback | Not observed |
| Zone-ladder task fade | **OFF** | – | – | – | `zone_task_fade_enabled=false` (D-8-2) | – | task = 1 on 596/596 lines (R) |
| State Governor (vel / sing / sc) | **OFF** (D-8-4) | – (implementation kept) | – | – | `state_governor_enabled=false`; `state_governor.py` | – | no `gov=` field, 0 holds (R) |
| Legacy tangential bias | **effectively OFF** | The code runs every tick, but `tangential_bias` returns 0 for gain ≤ 0 (V, QPA 440/516); its EMA stays 0 | – | – | `cbf_tangential_gain=0.0` | – | `tan` = 0 on all lines (R) |
| Go-around | OFF | – | – | – | `enable_go_around=false` | – | `ga` = 0 (R) |
| **TPPC v0** | **ON** | See §3, eq. (2) | Predictive tangential circulation | Nominal (QP target) | `tppc_*`; `utils/tppc.py::tppc_step` | Heuristic geometric policy (direction only; it never touches rows) | Weight > 0 on 71 % of lines (R) |
| Lateral evasion (esc bias) | OFF | – | – | – | `enable_lateral_evasion=false` | – | `esc` = 0 (R) |
| Outrun evasion | OFF | – | – | – | `enable_outrun_evasion=false` | – | `outr` = 0 (R) |
| Livelock escape | OFF | – | – | – | `enable_livelock_escape=false` | – | `lock` = 0 (R) |
| ISO SSM stop (STEP 0) | OFF | – | – | – | `iso_enabled=false` | – | – |
| R4 Wei circulation row; TPPC v1 row; TPPC v2 rollout | OFF | – | – | – | `wei_circulation=off`, `tppc_qp_row=off`, `tppc_policy=geometric` | – | – |

**TPPC is the only pre-QP shaping in normal operation: verified.**
- **Code (V):** the steps that can change q̈_nom between STEP 2 and STEP 5 are the fallbacks, the zone fade, the
  governor, the tangential bias, go-around, TPPC, esc, outrun and livelock. In REF all of them except TPPC and the
  fault fallbacks are off, or have zero gain.
- **Runtime (R):** on all 596 diagnostic lines of G01, `task` = 1.00 and `tan` = `esc` = `outr` = `ga` = `lock` = 0,
  with no `gov=` field.
- **Exceptions:** the fault fallbacks, which replace the nominal by braking (not shaping), and the commander's own
  singularity recovery (§1), which never fired.

## 3. QP decision variables (`F::_solve`, `QPA::build_qp_objective`)

x = [ q̈ ∈ ℝ⁷ ; s ∈ ℝ⁷ ], with one **family** slack per constraint family (`obstacle_slack_mode=family`;
`row_l1` per-row slots are off):

| Variable | Family | Rows in REF | Status |
|---|---|---|---|
| q̈ | – | – | ON |
| s_obs (G_OBS) | Obstacle HOCBF | 0 to ~20 | Used: > 1e-3 on 34 % of ticks (R) |
| s_sc (G_SC) | Self-collision HOCBF | 0–8 (present 83 %) | ≈ 0 (max 1e-4) (R) |
| s_qlim (G_QLIM) | Joint-position HOCBF | Per joint, within 0.3 rad | Used 3.7 % of ticks, max 0.43 (R) |
| s_sing (G_SING) | Singularity HOCBF | 0–1 | Used 2.1 %, max 0.047 (R) |
| s_cap (G_CAP) | Retreat cap | **0 (cap off)** | **Unused**: its column is zero in G; it decouples, s* = 0 (V + C-113 check) |
| s_spd (G_SPD) | Link speed | 0 to ~6 | Used 14.7 %, max 0.21 (R) |
| s_ssb (G_SSB) | Self-shadow rows | **0 (SSB off)** | **Unused** except by the row-padding rows: −s_ssb ≤ +∞, which is inert, so s* = 0 (V, `pad_rows_to_block`) |

Bounds (V, F ~388–409): 0 ≤ s_g ≤ 10⁶ on the identity block.
- `obstacle_slack_max` and `ssb_slack_max` are both 10⁶ in REF.
- `obstacle_slack_max = 0` would make the obstacle rows **hard**. That diagnostic switch exists but is not used.

The two unused columns cost only problem size; removing them is a layout change, not done (F-8-198).

## 4. QP objective

    min_x  ½ ‖q̈ − q̈_ref‖²  +  ½ Σ_g ρ_g s_g²                                              (3)

| Term | Status | Value | Purpose | Nature |
|---|---|---|---|---|
| ½‖q̈ − q̈_ref‖², **identity metric** (not mass- or task-weighted) | ON | – | Minimal deviation from the shaped nominal | Standard safety-filter form |
| Obstacle slack | ON | ρ_obs = 1000 | Soft barrier | Heuristic weight |
| Self-collision slack | ON | 20000 | | Heuristic |
| Joint-limit slack | ON | 200 | | Heuristic |
| Singularity slack | ON | 2000 | | Heuristic |
| Retreat-cap slack | inert | 100 | – | – |
| Link-speed slack | ON | 500 | | Heuristic |
| SSB slack | inert | 400 | – | – |
| Zone-ladder slack multiplier m_i on **obstacle** rows | ON (`enable_zone_ladder`) | Column coefficient −m_i, m = 1 / 0.5 / 0.25 (active / priority / hold zones), blended | Makes the same slack relax less deep inside: effective price ρ/m² | Heuristic |
| Risk-weighted slack | OFF | `enable_weighted_slack=false` | – | – |
| Row normalisation (P2) | OFF | `cbf_row_normalize=false`: a family slack is priced per unit of aᵀq̈, so rows with a larger ‖a‖ are effectively cheaper to relax (F-8-90) | – | – |
| Soft slew (`slew_priority=soft`) | OFF | `slew_priority=hard` | – | – |
| Linear / tangential terms | none | q = −q̈_ref only | – | – |

Solver: OSQP, warm start, `osqp_max_iter` 20000; inaccurate solutions accepted. Rows are padded to blocks of 16.
Rows are rebuilt at 50 Hz, the right-hand side is refreshed and the QP solved at **100 Hz**.
- **Failure policy:** brake (§8).
- **G01 (R):** 3400 ticks, 0 failures, 0 fallbacks; rows mean 33.2, max 54; solve p50/p99 2.7/13.5 ms (wall, RTF 0.3).

## 5. Soft constraint families (each relaxed by its family slack)

General row form (V, `QPA::build_row_rhs`, `G = [−A | −m·e_g]`):

    a_iᵀ q̈ + m_i s_g(i) ≥ −( k1_i ḣ_i + k0_i max(h̄_i, h_pen,i) + ċ_i + κ_i )            (4)

The rate-cap rows are the exception: they are upper bounds, eq. (5).

| Family | Status | Row (mathematics) | Purpose | Parameters / location | Nature | G01 |
|---|---|---|---|---|---|---|
| **Obstacle HOCBF** | ON | a = n̂ᵀJ_p(cp); h̄ = d̃ − d_safe − margins (§7); ḣ = aᵀq̇_f − v_n; ċ = n̂ᵀJ̇_p q̇; κ = R10 κ_lb | Collision avoidance with perceived obstacles | `d_safe` 0.10; CSR ~2730–3470 | HOCBF (theoretically grounded) on **perceived**, margin-tightened geometry; the margins are heuristic | Slack 34 % of ticks |
| **Self-collision HOCBF** | ON | a = n̂ᵀ(J_a − J_b) at the closest capsule points; h = gap − 0.02; ċ = n̂ᵀ(J̇_a − J̇_b)q̇ (`coded`); 12 capsules, 24 pairs, ≤ 8 rows; emitted when gap < 0.08 + lead·v_close | Self-collision | `self_collision_row_*`; CSR `SelfCollisionRowBuilder` | HOCBF on a capsule model (ċ omits normal-rotation terms, F-8-85 class) | Rows present 83 %, slack ≈ 0 |
| **Joint-position HOCBF** | ON | Upper: h = q_max − q, a = −e_j, ċ = 0 (lower symmetric); margin **0**; emitted when h < 0.3 rad | Joint limits | `joint_limit_row_margin` 0.0, `_horizon` 0.3; CSR `joint_limit_rows` | HOCBF (exact for a double integrator) | Slack max 0.43 |
| **Singularity HOCBF** | ON | h = σ_min(J̃) − 0.05 (rotational rows of J̃ scaled by 0.3); a = ∇σ_min; ċ = finite difference of ∇σ·q̇, clipped ≤ 0; emitted when h < horizon | Keep away from singularity | `singularity_*`; `cbf_singularity.py` | HOCBF on a non-smooth function (σ_min is not differentiable where singular values cross); the ċ estimate is heuristic | Slack max 0.047 |
| **Link-speed rows** | ON | Eq. (5): v̂ᵀJ_p(q̇ + T q̈) ≤ v_allow, T = 0.10 s, v̂ = J_p q̇ / ‖J_p q̇‖; v_allow = min(1.3, 1.0·d̃/d_safe, d_sc,min/0.20); emitted when ‖J_p q̇‖ ≥ 0.5 v_allow; one per kept obstacle row | Anti-tunnelling (obstacle term) + arm-wide self-collision speed limit | `link_speed_*`; CSR `link_speed_row` | Obstacle term: sampled-data argument with an assumed blind time. sc term and the activation gate: heuristic (F-8-194) | Slack 14.7 % of ticks |
| Retreat cap | **OFF** | – | – | `retreat_cap_enabled=false` | – | 0 rows |
| Self-shadow rows (SSB) | OFF | – | – | `ssb_rows_enabled=false` | – | – |
| ISO SSM speed rows; ISO reduced-speed row | OFF | – | – | `iso_*` | – | – |
| Torque-rate rows (P3) | OFF | – | – | `torque_rate_rows=false` | – | – |
| TPPC v1 / Wei circulation rows | OFF | – | – | – | – | – |

Rate-cap rows (V, `retreat_cap_rhs`):

    −a_capᵀ q̈ − s_g ≤ (v_allow − v̂ᵀJ_p q̇) / T                                              (5)

**All safety families are soft.** Consequences:
- The QP is **always feasible** while the hard box (§6) is non-empty (D).
- Safety therefore rests on the slack prices, not on feasibility. A slack > 0 means the barrier inequality was
  relaxed on that tick.
- "Binding" (an active constraint) is **not observable** from the logs: dual variables are not recorded, so slack > 0
  is the only recorded evidence of activity (F-8-194).

## 6. Hard constraints (identity block, never relaxed)

| Constraint | Status | Mathematics | Purpose | Parameters / location | Nature | G01 |
|---|---|---|---|---|---|---|
| Acceleration box | ON | \|q̈_j\| ≤ min(`qddot_accel_limits`_j, 10) = [6, 2.585, 3.5, 4, 6, 5.5, 6] rad/s² | Actuator authority | F ~200; `qddot_accel_limits`, `qddot_max_abs` | Physical (the values are a modelling choice) | – |
| Velocity box | ON | (v_lb − q̇)/Δ ≤ q̈ ≤ (v_ub − q̇)/Δ, with v_ub = min(0.7·q̇_max, 0.7·firmware envelope(q), √(2η a_b h_q)); Δ = 0.1 s below the cap, one tick above it | Velocity limits, FR3 position-dependent envelope | `velocity_box_margin` 0.7, `velocity_box_mode=nominal`, `state_box_relax_s`; HL `hard_accel_box` | Physical (firmware curve) with a heuristic margin | Box tighter than the acceleration limit on 71/596 lines (`vbite`) |
| Position braking curve | ON | Inside the velocity box above: h_q = q_max − 0.05 − q, η = 0.6 | Stop before the joint limit | `position_margin_rad` 0.05, `position_brake_eta` 0.6 | Physical (constant-deceleration stopping distance) | – |
| Feasibility guard | ON | ub ← max(ub, lb) (priority to lb) | Keep the box non-empty | HL | Heuristic tie-break | – |
| Slew (jerk) box | ON | \|q̈ − q̈_prev\| ≤ δ·(Δt_meas/Δt_nom), δ = 0.5 per tick (≈ 50 rad/s³), ratio capped; yields to the state box where the two are disjoint | Smoothness, trackability | `max_qddot_delta`, `slew_box_enabled`, `slew_yields_to_state_box`, `slew_rate_compensation` | Heuristic bound on a physical quantity | 11 conflict ticks (R) |
| Slack non-negativity | ON | s_g ≥ 0 | – | – | – | – |

## 7. HOCBF formulation, dynamic margins, filtering and conditioning (obstacle rows; CSR `build`)

**Barrier and row.** For every kept (control point, obstacle) pair from perception:
- d̃ is the perceived surface distance;
- n̂ is the perceived direction (CP point → obstacle point), J_p the point Jacobian.

    h_raw = d̃ − d_safe ;  h = EMA↑(h_raw)   (instant when decreasing, α = 0.8 when increasing)
    h̄ = h − h_unc − h_lat − h_std                                                            (6)
    ḣ = aᵀq̇_f − v_n,   v_n = clip(n̂ᵀv̂_o, ±2 m/s)  (tracker velocity once the track is ≥ 8 frames, or "fast")
                       else v_n = v_o (median of the last 5 approach speeds, ≥ 0, residual floor)
    ḧ ≈ aᵀq̈ + n̂ᵀJ̇_p q̇ + κ_lb   (the obstacle-acceleration term is omitted: R10 accel off)

| Element | Status | Mathematics | Nature | G01 |
|---|---|---|---|---|
| Gain schedule (zone ladder) | ON | k0, k1 by the row's perceived d̃: notice (12, 7), active (25, 10.5), priority/hold (50, 14), blended over 0.2·d_safe. Non-obstacle rows use the scalars (25, 10.5) | Heuristic (gain scheduling) | Closest row's zone: notice 58 %, active 42 % |
| Bounded depth push | ON | The k0 term uses max(h̄, −0.25·k1/k0), which caps the retreat speed asked by a deep violation | Heuristic | – |
| Uncertainty margin | ON | h_unc = min(2·√(n̂ᵀΣ_v n̂)·0.20 s, 0.25), EMA 0.8, × approach-gate weight | Robustness to velocity uncertainty (k-sigma, assumed latency) | Max 0.12 m, nonzero 68 % |
| Latency compensation | ON | h_lat = min(h_pred + 2σ, 0.25) over t_blind = 0.085 s (constant-velocity / acceleration prediction from the tracker), × gate | Sensor-to-actuation delay | Max 0.075 m, nonzero 68 % |
| Velocity standoff | ON | h_std = min(v_o·0.25 s, 0.35), asymmetric EMA | Extra distance for fast obstacles | Heuristic | Max 0.113 m, nonzero 90 % |
| Approach gate | ON | Uncertainty and latency margins weighted by approach speed | Heuristic | – |
| Obstacle velocity in ḣ (`vobs_in_hdot`) | ON | v_n from the tracker's 3-D velocity (see above) | Grounded (moving-obstacle HOCBF) | – |
| Tracker velocity source and guards | ON | Identity-jump reset at 0.10 m, normal-rotation guard 0.15 rad, residual floor, median of 5 | Estimation hygiene (heuristic thresholds) | Resets observed (e.g. F-8-193) |
| **R10 geometric term κ_lb** | ON | κ_lb = clip(k̂ − t₀.₉₇₅ σ, 0, ‖v_⊥‖²/‖p − c‖), with k̂ = (P_n ṅ̂_fit)ᵀv_rel and ṅ̂ fitted over 0.3 s | Lower bound on ṅ̂ᵀv_rel; **not valid for concave geometry** (F-8-185) | Active 71 % of lines |
| R10 obstacle-acceleration bound | OFF | – | – | – |
| Legacy curvature term (constant radius) | OFF | `enable_curvature_term=false` | – | – |
| Velocity feedforward (Phase 1) | OFF | – | – | – |
| Sensor-range uncertainty, evidence margin | OFF | – | – | – |
| Obstacle memory (N2 / R8) | OFF | `enable_obstacle_memory=false` | – | mem = 0/0 |
| Row-selection gates | ON | Drop a row if d̃ > 1.2 m, confidence < 0.2, or **‖a‖ < 0.05** (low leverage) | Heuristic; **a dropped row is an unconstrained control point** (D) | Logged when it happens |
| k1 velocity filter | ON | ḣ uses q̇_f = EMA(q̇) (the k1 term only) | Noise | Heuristic |
| Per-tick RHS refresh | ON | A, h̄, ċ from the 50 Hz snapshot; aᵀq̇ refreshed at 100 Hz | Sampled-data | – |
| Multi-obstacle per CP | ON | `multi_obstacle_k=2` (perception side) | – | – |

**TPPC v0** (`tppc_step`). It enters as an additive bias b_T on q̈_ref:

    q̈_ref = q̈_nom + b_T,   b_T = jerk_limit( DLS_{J_p}( w·(max(a_t, a_c) − a_t)·t̂ − w_n·[a_n]⁻·𝟙_closing·n̂ ) )   (2)
    a_c = clip(3·(0.25 − t̂ᵀ(v − v_o)), ±2.5),   a_t = t̂ᵀJ_p q̈_nom,   a_n = n̂ᵀJ_p q̈_nom

- w rises when the task preview, carried rigidly to the closest control point, predicts a conflict within the 1.5 s
  horizon (engage margin 0.10 m).
- t̂ ⟂ n̂ points toward the first clear preview point.
- The inward push is removed only near the obstacle and while closing (cut margin 0.10 m).
- ‖b_T‖ ≤ 8; jerk limit 10/s; DLS damping 0.05.
- It never changes a row, a margin or the box (V).

## 8. Post-QP processing and low-level torque control

| Stage | Status | Mathematics | Purpose | Acts on | Location | Nature | G01 |
|---|---|---|---|---|---|---|---|
| QP failure → brake | ON | q̈ = clip(−k_brake q̇, state box ∩ slew box) (`brake_slew_limited`); the warm start is discarded | Safe failure | Final | F `_solve`, `qp_failure_policy=brake` | Fallback | 0 failures |
| Brake-authority check | ON | Flags a fault if the emitted q̈ cannot brake | Diagnostic | Status only | F `_brake_authority_fault` | – | – |
| Publish q̈_safe | ON | /NS_1/qddot_safe at 100 Hz (`o9`: right after the solve) | – | – | F | – | – |
| Inverse dynamics | ON | τ_ff = M(q) q̈_safe + C(q, q̇) q̇ (no gravity; no armature compensation, `ff_armature=None`) | Feedforward torque | – | Q2T | Physical (model-based) | – |
| Effort / torque-rate limits in Q2T | **OFF** (applied only with ISO) | Flags only | – | – | Q2T `_limit_and_report` | – | – |
| rt_torque_controller (`update_rate` 1000 Hz) | ON | q̇_des += q̈_safe·dt, clamped to 0.95 × firmware velocity envelope; e = q̇_des − q̇ clamped to ±1.0 rad/s; q_des += q̇_des·dt; p = q_des − q clamped to ±0.15 rad; **τ = s(τ_ff)·τ_ff + K_p p + K_d e**, K_p = [120, 120, 120, 100, 40, 40, 20], K_d = [30, 30, 30, 25, 10, 10, 5]; s(·) = smoothstep fade of τ_ff near the envelope | Tracks the integrated q̈_safe reference | **Final torque** | RTC `update`; `rt_controllers_gazebo.yaml` | Standard (PD + feedforward); the clamps and fade are heuristic | Reflex torque-rate clipping counted 102× (reflex monitor) |
| Command timeout | ON | No torque command for > 0.1 s → PD hold at q_hold | Watchdog | Final | RTC | Fallback | – |
| Gravity | – | Compensated by the Franka firmware on hardware (RTC comment); in Gazebo, by the plant | – | – | – | **U** for Gazebo (not checked here) | – |

**The executed acceleration is not q̈_safe.** The plant follows τ through a joint PD on an integrated reference with
clamps. The QP's model ("one integration step of q̈ from the current q̇") therefore holds only approximately.
- G01 reached 0.73 of the firmware envelope while the QP box is 0.70 (R).
- That overshoot is this gap.

## 9. The complete control problem in REF

**Nominal** (commander, 100 Hz):

    q̈_nom = clip( J⁺(a_d + K_p e + K_d ė − J̇q̇) + N(−k_n(q − q_home) − d_n q̇), ±q̈_max )            (1)

**Pre-QP**: TPPC only, eq. (2). If the nominal is stale or the input is blind, q̈_ref = −k_brake q̇ (fault).

    q̈_ref = q̈_nom + b_T

**QP** (100 Hz; rows rebuilt at 50 Hz), x = [q̈; s_obs, s_sc, s_qlim, s_sing, s_cap, s_spd, s_ssb]:

    min  ½‖q̈ − q̈_ref‖² + ½(1000 s_obs² + 20000 s_sc² + 200 s_qlim² + 2000 s_sing² + 100 s_cap² + 500 s_spd² + 400 s_ssb²)
    s.t.  SOFT (eq. 4, 5):
            obstacle   a_iᵀq̈ + m_i s_obs  ≥ −(k1(d̃_i)ḣ_i + k0(d̃_i) max(h̄_i, h_pen) + ċ_i + κ_lb,i)
            self-coll. a_jᵀq̈ + s_sc       ≥ −(10.5 ḣ_j + 25 h_j + ċ_j)
            joint lim. ±q̈_k + s_qlim      ≥ −(10.5 ḣ_k + 25 h_k)
            singular.  ∇σᵀq̈ + s_sing      ≥ −(10.5 ḣ + 25 h + ċ_σ)
            link speed −v̂_iᵀJ_p,i q̈ − s_spd ≤ (v_allow,i − ‖J_p,i q̇‖)/0.10
          HARD:
            max(acc_lb, velocity / braking bounds) ≤ q̈ ≤ min(acc_ub, …)       (state box)
            |q̈ − q̈_prev| ≤ δ_eff   (yields to the state box)
            s ≥ 0                    (s_cap and s_ssb are decoupled: s* = 0)

**Output:**
- q̈_safe = q̈*; if OSQP fails: clip(−k_brake q̇, state box ∩ slew box).
- τ_ff = M q̈_safe + C q̇.
- τ = s·τ_ff + K_p(q_des − q) + K_d(q̇_des − q̇), with q_des and q̇_des integrated from q̈_safe and clamped.

**Pipeline (execution order):**

    camera 90 Hz → real_time_distance (per-CP d̃, n̂, track, v̂_o, Σ) ──────────────┐
    pentagon_qddot_commander 100 Hz: s(t) → p_d, v_d, a_d → PD + DLS + null space → q̈_nom; task preview
         │                                                                        ▼
    cbf_safety_filter, ConstraintBuilder 50 Hz: rows (obstacle with margins, κ_lb; sc; qlim; sing; speed)
    cbf_safety_filter, _qp_tick 100 Hz:
         STEP 1 state ok? → STEP 2 nominal fresh? → STEP 3 RHS refresh (zone gains, depth push)
         → [3a zone fade OFF] → [3a+ governor OFF] → [3b tangential gain 0] → [3b′ go-around OFF]
         → 3b″ TPPC v0 bias → [3c/3d/3e OFF] → STEP 4 hard state box + slew box → STEP 5 OSQP (brake on failure)
         → publish q̈_safe
    qddot_to_torque: τ_ff = M q̈_safe + C q̇  →  rt_torque_controller 1 kHz: integrate, clamp, PD + τ_ff  →  plant

## 10. Remaining weaknesses (no change made)

**Heuristic mechanisms still in REF:**
- the margin stack (uncertainty, latency and standoff: up to 0.12 + 0.075 + 0.11 m in G01) and its approach gate;
- the zone-ladder gain schedule and slack multipliers;
- the bounded depth push;
- the asymmetric h EMA;
- the leverage, confidence and horizon row gates;
- the link-speed self-collision term and activation gate (F-8-194);
- the TPPC v0 policy itself (direction selection, gains);
- the slew bound value;
- the commander's error clip and singularity recovery;
- the controller's e_max / p_max clamps and τ_ff fade;
- the slack weights.

**Potentially redundant protections (I):**
- **Joint position, three layers:** the soft joint-limit rows (margin 0, horizon 0.3 rad), the hard braking curve
  (margin 0.05 rad), and the firmware. The hard box is stricter in position, so the soft rows only shape the approach,
  and in G01 they needed slack where the box was doing the limiting.
- **Joint velocity, four layers:** the QP box (0.7 × envelope), the link-speed rows (task space), the controller's
  0.95 × envelope clamp, and the firmware reflex.
- **Self-collision, twice:** sc HOCBF rows plus the sc term inside the link-speed rows.

**Unused variables:** s_cap and s_ssb (decoupled, s* = 0), F-8-198.

**Hidden configuration:** five obstacle-row mechanisms and the QP rate are switched by the simulation condition
`full`, not by the YAML (§0, F-8-197). The tangential-bias code still runs every tick with gain 0.

**Safety limitations of soft constraints:**
- Every safety family is soft: no row is guaranteed, and the QP never reports infeasibility; obstacle slack was used
  on 34 % of ticks in G01.
- With family slacks, one deep row relaxes every row of the family by the same amount, scaled by m_i.
- Without row normalisation the slack price depends on ‖a‖.
- Only the box is hard, and it encodes joint limits, not collisions.
- No formal forward-invariance claim holds for REF.

**HOCBF modelling gaps:**
- The obstacle-acceleration term is omitted.
- κ_lb is not a valid bound for concave geometry.
- The self-collision ċ omits normal-rotation terms.
- σ_min is non-smooth.
- The sampled-data effects (50 Hz rows, 90 Hz perception, delay) are handled by heuristic margins, not by a derived
  robustness term.
- The executed acceleration differs from q̈_safe (§8).

**Perception limitations:**
- Clearance errors of 3–4 cm in both directions and phantom proximities of about 20 cm (F-8-193).
- Identity resets.
- A row is lost when leverage is low or the obstacle is out of range or confidence.
- Every row depends on the camera; there is no independent channel.
- G01 shows the closest row in the "active" gain zone (perceived d̃ ≈ d_safe) on 42 % of lines while the truth
  minimum stayed ≥ 0.167 m. The perceived-gap and ground-truth definitions have not been reconciled (U, open).

**Before any hardware deployment** (none planned):
1. Real-time: the tick time p50 is 12 ms and p99 46 ms of wall time at RTF 0.3 in simulation, against a 10 ms period
   at RTF 1. Real-time feasibility has not been shown.
2. A hard, viability-based treatment of joint limits and σ_min to replace what the governor did (F-8-196).
3. A perception error model with a calibrated margin, and a second sensing channel or a monitored stop.
4. Multi-seed and multi-scenario validation of REF (all R10 decisions rest on n = 1).
5. Resolve the concave-κ caveat, or disable κ where convexity is unknown.
6. Recheck the ISO layer, which is off in REF.
7. Torque-level validation: armature, gravity, and the rate limits of the real actuator.
