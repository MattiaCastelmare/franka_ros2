# 16 — Issues, bugs and discrepancies (consolidated)

> Stage 7, 2026-11-11. Baseline `ba68077`. This chapter consolidates every finding of Stages 0–7
> (F-0-1 … F-7-11, 125 findings) without renumbering. The **full original text** of each finding
> stays, unchanged, in [PROGRESS.md](PROGRESS.md) §4, which remains the authoritative log. This
> chapter adds the fields needed for a refactor: category, severity, priority, confidence,
> reproduction status, links and a corrective direction. It also holds the comparison with the old
> technical guide (Part E). **No fix is implemented in this stage.**

---

## Part A — How to read the tables

| Field | Values |
|---|---|
| **Sev** (severity, impact if the issue manifests) | **S1** can produce unsafe motion or hide a collision on hardware · **S2** a wrong result: control, estimate or evidence · **S3** functional or architectural defect with a workaround · **S4** cosmetic: comment, name, documentation |
| **Pri** (provisional priority) | **P0** investigate before hardware use · **P1** important correctness or reliability · **P2** functional and architectural improvement · **P3** cleanup, documentation, maintainability |
| **Conf** | confidence that the issue exists as stated: high / medium / low (the evidence label is in PROGRESS §4) |
| **Num** | numerically reproduced: the script name, or `static` (read in code only) or `—` |
| **CL** | closed-loop consequences tested: `no`, or `recorded` (seen in an older run, F-6-1), or `sim` |
| **Links** | other findings with the same root cause, or that refine this one |

Two rules from the stage prompt:
- a high severity was **not** given just because a numerical test shows unusual behaviour;
- a safety issue was **not** dismissed because Gazebo has not reproduced it.

Every P0 is "investigate", not "proven dangerous": most P0s are Verified in code and numerically
reproduced, but **none** has a closed-loop test at the baseline (the install problem, F-7-4, makes
every recorded run evidence about another revision).

---

## Part B — Findings by category

### B.1 Safety-critical control behaviour

| ID | Issue (files::functions) | Evidence / reproduction | Sev | Pri | Conf | Num | CL | Corrective direction | Links |
|---|---|---|---|---|---|---|---|---|---|
| F-7-1 | Singularity recovery: the quintic ends at q̇ = v₀; with \|v₀\| > 0.5 rad/s, `plan_duration` never converges (T ≈ 457 s) and the reference leaves the joint range by tens of rad. **Default ON** (`singularity_recovery.py::quintic_coeffs`, `plan_duration`; `pentagon_qddot_commander._tick_recovery`) | `check_unread_functions.py` 1–4; test covers v₀ = 0 only | S1 | **P0** | high | yes | no | true rest-to-rest quintic (c₂ = 0, solve with q̇(T) = 0); exclude τ = 0 from the bound or start from a braking phase; a test with v₀ ≠ 0 | F-4-5 (the box is the last defence) |
| F-4-12 | Before the first distance message, the QP has **no** rows (no joint-limit, self-collision or singularity rows) and no fault (`cbf_safety_filter._update_constraints`) | static (L958–961) | S1 | **P0** | high | static | no | build the joint-state-only families without `obs`; raise a fault until perception is alive | F-4-3 |
| F-4-5 | Stale-joint-state fallback is open-loop: −k·q̇_stale every tick, without rows, box or slew; the commanded velocity reverses and accelerates (`_qp_tick` L1099–1104) | `check_box_and_brake.py` 5 | S1 | **P0** | high | yes | no | brake against a time-integrated q̇ estimate, keep the box and slew, or hold zero acceleration and raise a fault | F-7-1 |
| F-4-8 | `CBFTorqueController` uses the commander's **nominal** q̈ while `/q_des_state` is fresh, bypassing `/qddot_safe` (opt-in, `minimal use_torque_controller:=cbf`) | static (`cbf_torque_controller.cpp`) | S1 | P1 (P0 if that option is used on hardware) | high | static | no | consume only `/qddot_safe`; or remove the option | F-1-9 |
| F-5-2 | The velocity filter fails open (stale or absent distances → pass-through; QP failure → 0.5·nominal); no joint-state age check (Pipeline B) | `check_velocity_cbf.py` | S1 | P1 (P0 if Pipeline B runs on hardware, Q-1) | high | yes | no | brake on stale distances; age-check the joint state | F-5-3, F-5-7 |
| F-5-3 | Pipeline B's post-QP rate clamp can undo the barrier (`cbf_velocity_filter`) | `check_velocity_cbf.py` | S1 | P1 (P0 if B on hardware) | high | yes | no | put the rate limit inside the QP as a box | F-5-2 |
| F-5-7 | `RtVelocityExecutorController` has no command watchdog; the last q̇ is held indefinitely | static (C++ header L88–89) | S1 | P1 (P0 if B on hardware) | high | static | no | implement the declared `timeout_threshold_s`/`timeout_ramp_s` | F-5-16 |
| F-5-6 | `pentagon_torque_commander` orientation-loop sign error → unstable (Pipeline C, test launch only) | `check_torque_commander.py` | S2 | P2 | high | yes | no | flip the sign, as `pentagon_qddot_commander` does | F-0-2 |
| F-3-16 | Lateral-evasion and outrun biases drop at once on disengagement (≤ 3 rad/s² step) | static | S2 | P1 | high | static | no | fade the filtered bias after disengagement | F-3-17 |
| F-3-15 | `StateGovernor.velocity_margin` scores a stopped joint against its upper envelope only | `check_nominal_shaping.py` | S2 | P2 | high | yes | no | use the binding side by position, not by sign(q̇) | — |
| F-5-17 | ISO stop-latch deadlock (dormant; needs `iso_enabled` + `iso_monitor_enabled`) | static | S2 | P2 | high | static | no | break the cycle between `fault_braking` and the monitor's STALE trip | F-5-19 |
| F-5-19 | ISO monitor liveness is one-sided (trips 30 ms after start; ignores a dead filter) | static | S2 | P2 | high | static | no | timestamped status; bidirectional heartbeat | F-5-17 |
| F-8-67 | Phase governor (CMD-3) A/B/C Gazebo campaign, 27 cells: OFF (σ = 1) tracks better, is smoother and keeps more clearance (S1/S2/S3 min 0.125/0.138/0.149 m vs A 0.111/0.102/0.135, B 0.100/0.117/0.121); about half of the governor's slowdown is caused by the table and furniture; OFF has more commander HARD resets (Q-8-1) | `governor_abc_20261123/` (Runtime) | S3 | P1 | medium (n = 3) | yes | sim | governor OFF by default (D-8-1); direction-aware redesign if slowing is needed | F-3-3, F-8-69, F-8-70 |
| F-8-69 | Decision D-8-1: governor OFF by default (node `governor_enabled` False, Gazebo `phase_governor` false, optional hardware launch args); F-3-3 correction kept opt-in; hardware default not validated on the robot | code, tests 1424/35/9 = HEAD's 35, sim smoke 3/3 | S3 | P1 | high | yes | sim | validate on hardware with approval; watch HARD resets (Q-8-1) | F-8-67, F-3-3 |
| F-8-70 | With the governor ON, S1 clearance went below d_safe in 3 of 8 cells (≤ 3.5 mm), OFF 0 of 4 | `governor_default_off_20261124/` (Runtime) | S3 | P2 | medium (small n) | yes | sim | none beyond D-8-1 | F-8-67 |
| F-8-72 | SHP-1 zone-ladder nominal fade (`_qp_tick` STEP 3a), A/B Gazebo study, 44 cells: never active in S1/S2/S3/S6e (identical code in both arms there); active only in S4e (pursuer, exact perception, barrier overpowered in both arms), where no clearance, safety, tracking or fluidity metric differs (n = 10); largely redundant with the inner-rung gains and slack multipliers | `zone_fade_ab_20261124/` (Runtime + code) | S3 | P1 | medium (n = 3 / 10, sim) | yes | sim | fade OFF by default (D-8-2); remove after hardware confirmation | F-8-73, F-8-74, F-8-76 |
| F-8-74 | Unresolved joint-position reflex trips with \|τ\|/limit spikes 8.7–20 in S4e, both fade settings (A 7/10, B 3/10 cells, Fisher p = 0.18); 95 % of A's trips at full fade hold; the simulated plant did not follow a q̈ command pointing away from the limit; mechanism Unverified (Q-8-2) | `zone_fade_ab_20261124/` (Runtime) | S2 | P1 | medium | yes | sim | per-trip analysis of the S4e bags (rows, slack, torque-rate clipping) before any claim | F-8-72, F-8-68 |
| F-8-76 | Decision D-8-2: SHP-1 fade OFF by default (`fr3_control.yaml` `zone_task_fade_enabled: false`; Gazebo and hardware launch argument `zone_task_fade_enabled`, the hardware one passed only when set; old `zone_task_fade:=` refused); gain schedule, slack multipliers and `enable_zone_ladder` unchanged; hardware default not validated on the robot | code, tests 1440/35/9 = `d930c32`'s 35, hardware-launch default expansion = `d930c32`, sim smoke S4e default / ON 2/2 | S3 | P1 | high | yes | sim | validate on hardware with approval | F-8-72 |
| F-8-78 | SHP-2 state-governor ablation, 270 Gazebo cells (uncommitted study switches): each term protects its own quantity where rows/box alone do not — σ floor (T2/T4e: 0 vs 1.85–1.98 s below), d_sc margin (T3: 0/10 vs 10/10 cells below 0.02 m), velocity box cap (T5/T3/S6e/S3: 0/10, 1/10, 1/10, 0/10 vs 10/10, 10/10, 8/10, 5/10); no safety endpoint improves without it; costs: T1 settle +0.18 s, jerk ×2.3, T5 residual error near j6's limit; S4e no effect beyond A/A; no decision recorded (Q-8-3) | `state_governor_shp2_20261124/` (Runtime) | S2 | P1 | medium (sim, n = 3/10) | yes | sim | keep all three terms; correct D1/D2/F-3 (F-8-82); a directional velocity term would need its own study | F-3-15, F-8-79…F-8-84 |
| F-8-79 | D1: after a directional (sing/sc) event the governor's 0.5 s resume ramp fades the whole task as a scalar (binding '-' takes the scalar branch); closed loop per cell S4e 0.37 s, S6e 0.31 s, S3 0.07 s | unit test, node probe, `state_governor_shp2_20261124/` | S3 | P2 | high | yes | sim | keep the family's directional fade during the ramp (arm C) | F-8-78, F-8-82 |
| F-8-80 | D2: in directional mode the governor ignores w_v < 1 (single argmin binding); probe: j1 still accelerates toward the envelope (+2.14 vs −4.81 rad/s²); closed loop per cell S4e 5.5 s, T3 1.4 s | node probe, `state_governor_shp2_20261124/` | S2 | P2 | high | yes | sim | compose the velocity fade with the directional one (arm C) | F-8-78, F-8-82 |
| F-8-83 | Q-8-2 narrowed: in all 25 S4e trip cells the QP output points away from the limit and the governor is at w = 0; two classes (slow creep with the plant not following the commanded braking; fast arrival at 1–3.3 rad/s); torque-rate clipping 14–31× on j1–j4 throughout S4e; F-8-74's posture-at-hold candidate not supported; plant-side cause Unverified | `tables/s4e_trips.jsonl` (Runtime) | S2 | P1 | medium | yes | sim | controller/plant study (rate limiter, q̇_des envelope clamp, gravity model) with approval | F-8-74, F-8-78 |
| F-8-84 | The filter's hard velocity box bounds the command, not the measured velocity: without the governor the measured \|q̇\| exceeds the 0.7-envelope cap by ≤ 0.042 rad/s (T5, S3, S6e, T3); firmware envelope never reached outside S4e | `state_governor_shp2_20261124/` (Runtime) | S3 | P2 | medium | yes | sim | keep the velocity term, or a tracking margin in the box | F-8-78 |
| F-8-94 | S4e trips (Q-8-2): q̈_safe pointed away from the limit at all 778 trip events in every arm; the ball is inside the robot (true gap −3 to −6 cm), so the obstacle rows are infeasible by construction (slack 16–31); joint-limit rows priced below obstacle rows (ρ 200 vs 1000); torque-rate clips 27–62/0.5 s; plant-side mechanism Unverified | `sg_rootcause_20261125/tables/s4e_trip_summary.txt` (Runtime) | S2 | P1 | medium | yes | sim | P5 realisation study; optional ρ ordering (P2) | F-8-74, F-8-83 |
| F-8-138 | Single − multi executor clearance (seed-paired, O1): negative in 9/12 pairs, mean −5.9 mm, moving B −17/−34 mm; no d_safe violation, contact or trip (min truth gap 107 mm); not significant (n = 2) | O1 metrics (Runtime) | S2 | P1 | low | yes | sim | ≥ 10 paired seeds before any executor default | F-8-61, F-8-63 |
| F-8-143 | `pentagon_multi_mixed` (static ball on the path): the task stalls in every cell (0.02–0.04 laps / 30 s, A and B, both executors); the livelock escape never fires ('blocked ∧ still' never met); no tangential mechanism resolves the stall | O1 metrics + CBFDIAG (Runtime; mechanism Inferred) | S2 | P1 | medium | yes | sim | QP-level circulation constraint (audit §9) | F-8-141, F-8-144 |

### B.2 CBF mathematical formulation

| ID | Issue | Evidence | Sev | Pri | Conf | Num | CL | Direction | Links |
|---|---|---|---|---|---|---|---|---|---|
| F-3-5 | Priority/hold rungs (k0, k1) = (50, 14): k1² − 4k0 < 0, so no two-stage class-K decomposition exists for those rows | `check_hocbf_gains.py` | S2 | P1 | high | yes | no | choose gains with real roots (k1² ≥ 4k0), or justify complex roots by another proof | F-4-1 |
| F-3-4 | Zone ladder: `d_notice` has no effect on the gains; docstrings disagree (YAML comment agrees: C-014 correction) | static | S4 | P3 | high | static | no | align the docstrings | — |
| F-3-6 | Two evidence gates on one track (raw 8 frames vs span-derived 24) | static | S2 | P2 | high | static | no | one rate-scaled gate | F-3-13, `set_input_rate` |
| F-3-14 | Damped-pseudoinverse null space leaks into the task space (≤ λ/2) | Derived | S3 | P2 | high | yes | no | use the undamped projector or a weighted one | F-3-3 |
| F-3-17 | Lateral evasion maps with J_pᵀ, while outrun/go-around use J⁺ | static + Derived | S3 | P2 | high | static | no | a common mapping | F-3-16 |
| F-3-20 | Evasion trigger is gated, its direction is raw (young-track prior can set it) | static | S2 | P2 | high | static | no | gate the direction on `frames_seen` | F-3-6 |
| F-5-4 | OSCBF obstacle row omits α₁ḣ | `check_oscbf.py` | S2 | P2 | high | yes | no | the HOCBF chain form | F-5-5 |
| F-5-5 | OSCBF obstacle path inert or optimistic (centre distance, hard-coded d_safe, QoS mismatch) | `check_oscbf.py` | S2 | P2 | high | yes | no | use the surface gap; fix the QoS | F-1-6, F-0-2 |
| F-5-8 | ISO S_h uses the measured approach speed, not the normative human speed | static | S2 | P2 (P1 if ISO is enabled) | high | static | no | the normative v_h | F-5-14 |
| F-5-14 | ISO standoff puts the human speed in the robot's stopping-time slot | `check_iso.py` | S3 | P2 | high | yes | no | T_s = v_r/a_s | F-5-8 |
| F-5-11 | `iso_v_pfl` = 0.68 m/s is the hands value; other body regions bind lower | `iso_pfl_speed.py` | S2 | P2 | high | yes | no | the minimum over reachable regions | F-5-9 |
| F-5-9 | The ISO layer cannot be enabled in this cell (floor 0.92 m > reach) | test `test_iso_dsafe_floor` | S3 | P2 | high | yes | no | a research decision (detection capability) | F-5-13 |
| F-3-1 | `cbf_constraints.py`: an unused HOCBF variant that differs from the live one | static | S4 | P3 | high | static | no | delete after approval (ch. 15 §4.4) | F-0-4 |
| F-8-81 | F-3-15 generalised (side chosen by sign(q̇) at both references; parked joint flips w ≈ 0 ↔ 1 with noise; S4e 0.42 s per cell) and the velocity term acts as a position-proximity term (envelope → 0 at q_ref; T5: neither A nor C settles at j6 goal 4.50); `directional_fade` sequential rows can leave a descending component (magnitude not measured) | unit tests, probe, `state_governor_shp2_20261124/` | S3 | P2 | high | yes | sim | q̇ deadband (arm C); review the envelope fraction near q_ref | F-3-15, F-8-78 |
| F-8-93 | The velocity box is a one-step bound with Δt = the nominal 0.01 s while commands are held 13–19 ms; overshoot ≤ \|q̈\|(Δt_k − 0.01); of 35 cap-excess samples (4 B cells) 21 HOLD, 8 BOX, 6 REAL (≤ 0.017 rad/s); explains F-8-84 | `cbf_hard_limits.velocity_accel_box`; `tables/vel_attrib.txt` (Verified + Derived + Runtime) | S3 | P2 | high | yes | sim | P4: measured-hold Δt in the bound (opt-in) | F-8-84 |
| F-8-115 | Capsule-gap barrier is semiconcave: near-parallel switching between the C¹ pieces of the minimum makes ḣ jump, always downward; I↔E switching alone does not (Danskin). Runtime: 363/363 fast ḣ events downward (median −32, min −116 mm/s), all fr3_link2/fr3_hand, \|cos θ\| p50 0.997, transit p50 0.25 ms; the +12 → −56 mm/s event is one of them | `switch_mech.py`, brute force, `test_stage5x_sc_pieces.py` (Derived + Verified + Runtime) | S1 | P0 | high | yes | sim | treat the minimum as a minimum (F-8-119) | F-8-96, F-8-116 |
| F-8-116 | Exact attribution h = h_IC + g∗r + Σ g·Δḣ: switching causes 80–100 % of the T3 breach without the governor (−8.9…−11.2 mm); QP residual + sampled data + realisation −3…+0.4 mm; 40 ms state age ≈ −5 mm; supersedes F-8-112's attribution | `depth_decomp.py` (reconstruction ≤ 0.06 mm) | S1 | P0 | high | yes | sim | — | F-8-112, F-8-115 |
| F-8-119 | Opt-in endpoint-piece sc rows (`self_collision_pieces`, default off, bit-identical) remove the switching term (kinks 0 vs −9…−10 mm); without the governor d_sc_min 19.5–19.9 mm: margin ridden (≤ 0.13 mm with P24), not kept; P3 not needed; the governor's sc term alone keeps it | batch 2, pre-registered (Runtime, 3 seeds) | S2 | P1 | high | yes | sim | Stage 6 candidate; residual = realisation | F-8-115, F-8-120 |
| F-8-141 | `tangential_bias` engages self-collision rows with the 0.30 m obstacle margin: it is non-zero on 91–100 % of ticks, capped at p95, dominated by `sc:link5/hand` — a standing objective perturbation, not obstacle circulation | O1 CBFDIAG (Runtime); code (Verified) | S3 | P2 | high | yes | sim | restrict or retire before evaluating circulation | F-8-144 |
| F-8-144 | No tangential mechanism is a constraint (all bias q̈_nom); the tangential bias is exactly zero in the symmetric case; lateral/outrun need a moving obstacle; only the livelock nudge breaks symmetry (after ≥ 1 s stall); five uncoordinated directions and metrics | `TANGENTIAL_MECHANISMS_AUDIT.md` (Verified + Derived) | S3 | P2 | high | static | — | circulation as a prioritised QP row with held side | F-8-141, F-8-143 |

### B.3 QP and slack handling

| ID | Issue | Evidence | Sev | Pri | Conf | Num | CL | Direction | Links |
|---|---|---|---|---|---|---|---|---|---|
| F-4-1 | **The shipped obstacle barrier is a penalty, not a constraint**: with family slack ½ρs², every binding row is violated by (b − aᵀq̈ₙ)/(1 + ρ‖a‖²) | `check_slack_and_priority.py`; S6B closed loop: obstacle slack on 46 % of ticks, true gap still ≥ 12.27 cm | S1 | **P0** | high | yes | no | quantify the violation in closed loop (first cell: S6B); consider `row_l1` (exact penalty) as the default | F-4-2, F-4-3, F-3-5 |
| F-4-2 | One slack per family couples the rows: an infeasible row relaxes all obstacle rows | `check_slack_and_priority.py` | S1 | **P0** | high | yes | no | per-row slack (`row_l1`) | F-4-1 |
| F-4-3 | The hard box (incl. the slew window 0.5 rad/s² per tick) has priority over every CBF row | `check_slack_and_priority.py`, `check_qp_assembly.py` | S2 | P1 | high | yes | no | document as a design priority, or widen the slew when a row binds | F-4-1 |
| F-4-4 | `accept_iterate` raises TypeError on OSQP's None array; the fallback is reached via the generic except | `check_slack_and_priority.py` | S3 | P2 | high | yes | no | check `res.info.status` first | F-4-10 |
| F-4-10 | OSQP tolerance 1e-3, polish off; residuals 7.8e-4, warm/cold differences 6.4e-3 rad/s² | `check_qp_assembly.py` | S3 | P2 | high | yes | no | tighter eps or polish for the relaxed rows | F-4-4 |
| F-4-11 | No workspace or torque rows in the running QP; the acceleration box is the only actuator constraint | static + numerical | S3 | P2 | high | yes | no | a torque-feasibility check | F-4-6 |
| F-5-15 | OSCBF cost Hessian condition number ~4.5·10⁶ | `check_oscbf.py` 5 | S3 | P3 | high | yes | no | rescale | F-4-10 |
| F-8-16 | `_solve` rebuilds the full sparse `A` (COO→CSC, `identity`, `vstack`) on every tick only to pass `.data` to `update(Ax=…)`: about 27 % of the tick's CPU vs about 3.5 % for OSQP's solve | code + profiler | S4 | P3 | high | `qpperf_replay_profile.py` | no | fill `Ax` directly for a fixed row count (bit-identical) | F-8-14 |
| F-8-56 | OSQP set up without `adaptive_rho_interval` (automatic, setup-time based): the executor-free replay was bit-identical in 11/12 runs; 1 run differed on 165 ticks (both 'solved', iterations differ, max \|Δq̈\| 0.038 rad/s²); not an R2 effect | `refactor_r2/02_sequential_identity/` | S4 | P2 | medium | yes | no | judge bit-identity on repeats or with a harness-only fixed interval; a production setting is its own step | F-8-14, F-8-49 |
| F-8-90 | **F-4-1 confirmed in closed loop and generalised to every family:** every barrier row is a quadratic penalty priced by ρ‖a‖²: emitted violation r/(1+ρ‖a‖²) > 0 whenever the target pushes into a row, even if zero slack is feasible; HOCBF equilibrium h = −s/k0. σ row ‖a‖ ≈ 0.14 → price ≈ 39. Closed form = QP (0.0726); predicted σ_min 0.047 vs measured 0.046 (B), 0.0499 vs 0.0501 (A); T2 A 134/134 violated ticks zero-slack feasible. Root cause of the σ-floor violations without the governor; the governor only reduces r | `sg_rootcause_20261125/tables/constraint_math.md`, `critical_tick_classification.csv` (Derived + Runtime) | S2 | P1 | high | yes | sim | P2: normalised rows + exact L1 slack price (opt-in; F-4-1 already proposed `row_l1`) | F-4-1, F-4-2, F-8-78, F-8-95 |
| F-8-91 | F-4-3 in closed loop: hard slew box (0.5 rad/s²/tick) outranks the soft barriers (priority inversion): slew-only-infeasible violated ticks T2 B 143/283, T4e B σ 198/286, T3 B sc 25/511 (largest, 0.08–0.85, each followed by a 3–5 mm d_sc drop); 0 of 2 041 violated row-ticks infeasible within the state box alone (one-step) | `critical_tick_classification.csv`, `t3_sc_trace_*.txt` (Runtime + Verified) | S2 | P1 | high | yes | sim | P3: slew bound soft, priced below every barrier, inside the hard state box (opt-in) | F-4-3, F-8-90 |
| F-8-95 | Offline single-tick re-solves with candidate corrections (same G/h/box/target): violated ticks V0 → V1 (P2) → V4 (P2 + P3): T2 B 283 → 143 → 0, T3 B 510 → 25 → 0, T4e B 698 → 197 → 0, T5 B 10 → 1 → 0, T2 A 132 → 0 → 0; target deviation +0–3 %; V4 exceeds the old slew bound ≤ 3.3 rad/s² (T3, 25 ticks); not closed loop | `tables/correction_offline.txt` (Runtime, offline) | S3 | P1 | medium | yes | sim | Stage 5/6 on approval (Q-8-5) | F-8-90, F-8-91 |
| F-8-96 | Self-collision ċ omits κ ≥ 0 and the closest-point sliding term ≤ 0: coded ḧ optimistic in 17/600 random engaged states (2.8 %), up to 0.75 m/s² at \|q̇\| ≤ 1 rad/s (interior closest points); obstacle row exact in a and conservative in ċ | `sg_stage5_20261125/tables/derivative_check.md` (Verified numerically + Derived) | S5 | P2 | medium | yes | sim + hw | ċ_exact = q̇ᵀ∇²h q̇ (directional 2nd difference) or its sliding part only; not implemented | F-8-90 |
| F-8-97 | Velocity excess (F-8-93) is mostly the q-dependent cap moving during the hold (CAPQ 64/93; HOLD 23, BOX 5, LAT 0, REAL 1), not the nominal Δt; `state_box_relax_s` already covers below-cap holds ≤ 100 ms | `tables/vel_attrib2.txt` (Runtime + Derived) | S5 | P1 | medium | yes | sim + hw | P4 `velocity_box_mode: horizon` (opt-in) | F-8-93, F-8-84 |
| F-8-98 | Correction of F-8-95: an L1 slack price is exact only above the row's dual multiplier; no fixed price is exact for every violation (counterexample in unit tests); lexicographic implemented instead | `test_stage5_row_slack_qp.py` (Derived + Verified) | S5 | P2 | high | yes | sim + hw | P2 `cbf_slack_mode: lexicographic` | F-8-95, F-4-1 |
| F-8-99 | Soft slew as one large price (ρ_slew 1e4) next to δ-bounded barrier slack: OSQP stage B reaches max_iter (50–80 ms); fixed by a 3rd lexicographic stage (barrier → slew → tracking) | unit instance (Runtime) + tests (Verified) | S5 | P2 | high | yes | sim + hw | done in `cbf_qp_rows.RowSlackQP` | F-8-91 |
| F-8-100 | Commanded-vs-realised q̈ gap in Gazebo = plant armature (inertia-like plant torque, r² up to 0.96, m ≈ ARMATURE + disk terms) closed by the 1 kHz PD; feedforward lag ≤ 0.05 N·m RMS; error scales with \|Δq̈_safe\| (corr 0.55); no torque-rate limiter in Gazebo | `tables/p5_*_T3_*.json` (Runtime, 2 cells) | S5 | P1 | medium | yes | sim | add the armature to the sim feedforward model (proposal; no controller change) | F-4-9, F-8-92 |
| F-8-101 | Stage 5 P1 stamp-pairing race (new `_nom` read with the previous stamp → spurious `none` brake) found in review, fixed before any run | `test_stage5_nominal_pairing.py` (Verified) | S5 | P3 | high | yes | sim + hw | fixed (two newest pairs) | — |
| F-8-102 | Q-8-4 answered: the late nominal is a stall of the RELIABLE commander→filter delivery (P16: DDS received − source p50 229 ms wall, executor wait p50 1.5 ms; joint_states in the same executor 0.1 ms; bag recorder got the writer on time); lag ≈ the writer's history depth 10; 1/17 cells, from start-up; not executor contention | probe batch, `tables/p1_probe.jsonl` (Runtime) + Inferred mechanism | S5 | P1 | high | yes | sim (hw Unverified) | stamped age gate (P1) + opt-in `nominal_qos_reliability: best_effort` / `nominal_pub_qos_depth: 1` | F-8-87, F-8-89 |
| F-8-103 | Stage 5 default path bit-identical to the pre-Stage-5 code on 7/7 SHP-2 cells (every QP field); one apparent deviation was OSQP load non-determinism (F-8-56) in a parallel replay | `tables/default_equivalence.md` (Verified) | S4 | P3 | high | `qp_replay_s5.py`, `eq_compare.py` | — | none; replay comparisons must run sequentially | F-8-56 |
| F-8-104 | Replay vs formulation-comparison disagreement explained: qfc's counterfactual slew centre; on P2's own captures both give T2 0, T4e 1, T3 26 + 2 failed / 28; P2 residuals = ticks where the hard slew box excludes zero slack | `tables/offline_reconciliation.md` (Verified) | S4 | P3 | high | `qp_formulation_compare.py` | — | none (tools agree) | F-8-91, F-8-95 |
| F-8-105 | Lexicographic QP cost (`utils/cbf_qp_rows.py::RowSlackQP`): 2–3 sequential OSQP solves; 100 Hz T4e: P2 18 missed / 77 overruns, P3 58 / 304, P34 123 / 458 (base 4 / 25), tick p99 13–20 ms; 300 Hz infeasible (T4e 140–205 Hz) | `tables/bench_summary.md` (Runtime) | S3 | P1 | high | `s5_bench.py` | sim | warm start across stages, skip stage A/S when zero slack is feasible, or a compiled solver path before any rate increase | F-8-99 |
| F-8-106 | RowSlackQP stages A/S reach OSQP max_iter on ≤ 5 per 2 100 T3 ticks (bench) and 1–2 per T3 cell (Gazebo); each such tick brakes (level 2) | `tables/bench_status_stages.txt`, `gz_metrics` (Runtime) | S3 | P2 | high | `s5_bench.py` | sim | solver settings / warm start; count brakes as a monitored metric | F-8-105 |
| F-8-107 | F-8-96 quantified: optimistic sc ċ costs ≤ 0.94 mm of gap on recorded states (T3 only); exact analytic ċ prototype (error ≤ 3.8e-7, 22/125 µs per pair); random-state prevalence corrected to 23/600 (first check used hand capsules +3 cm) | `tables/f896_impact_v2.json`, `fd_*_v2.json` (Derived + Verified + Runtime) | S2 | P2 | high | `f896_impact.py` v2 | recorded | opt-in `self_collision_cdot: coded \| exact \| slide_only` (not implemented; Q-8-7) | F-8-96 |
| F-8-110 | Closed loop, governor OFF: P2 removes the T2 σ-floor breach (1.85 s → 0), T4e 1.97 → 0.50 s (A 0.36–0.40); P4 removes velocity-box excess (T3, T5) and lets T5 settle; T3 self-collision margin breach remains (2.2–2.7 s, d_sc min 8–12 mm; A: none); T3 jerk p99 +30–40 % | `tables/closed_loop_compare.md` (Runtime, 1–3 seeds) | S1 | P0 | medium | `sg_metrics.py`, `s5_compare.py` | sim | keep the governor ON; Stage 6 targets the T3 mechanism (F-8-112) | F-8-112, F-8-85 |
| F-8-117 | Individual corrections (P24, P34, CD exact ċ, ARM armature ff, LAT, LATD20/40, PRED) do not remove the T3 breach without the governor: none acts on the switching term; P24 +1.3…+2.6 mm only; 40 ms state age −5 mm | batch 1, `s5x_compare_v2.md` (Runtime, 3 seeds) | S2 | P1 | high | yes | sim | — | F-8-116 |
| F-8-118 | Default path build 3 = build 2 on 7/7 cells; the one deviation is OSQP run-to-run non-determinism (two output classes, each holding both builds) | `default_equivalence_compare.txt` (Verified) | S4 | P3 | high | yes | — | — | F-8-103, F-8-56 |
| F-8-120 | Governor-free candidate B_P24.PIECE fails the pre-registered regression check: 7/10 cells not worse; T4e s0 σ-floor time +0.12 s; S3 no valid cell (QP 90–95 Hz < ±5 % gate; compute-limited); governor not removable on this evidence | batch 3 (Runtime, 2 seeds) | S1 | P0 | high | yes | sim | reduce per-tick cost before Stage 6 | F-8-119, F-8-105 |
| F-8-124 | Build-4 gates: default path build 4 ≡ build 2 (26/28 pairs bit-identical; every deviation reproduced by a same-build repeat: OSQP non-determinism, 20_T2_s0_B newly affected, 29_T5 cluster gap 0.028 rad/s²); pytest 1524/36/9 (35 known + F-8-125), 209/0 | `default_equivalence_b2_b4.jsonl`, pytest (Verified) | S4 | P3 | high | yes | — | — | F-8-118, F-8-56 |
| F-8-146 | Consolidation gate: default path of `18a034f` bit-identical to build 4 (26/28 pairs; the 2 exceptions = build-4 run-to-run outlier 20_T2_s0_B__b4, 2.358e-4, F-8-124); pytest 2323/35/9 (known set; F-8-125 fixed), 211/0 | `default_eq_b4/` (Verified) | — | — | high | yes | — | — | F-8-103, F-8-118, F-8-124 |
| F-8-126 | T3 slew-infeasible ticks (F-8-91) recur at the ≈ 0.44 s end-flip period of the capsule-piece switching and P3 adds nothing once piece rows exist: probably a symptom of F-8-115, not an independent cause | correlation (Inferred) | S4 | P3 | medium | — | sim | test by intervention only if P3 is revisited | F-8-91, F-8-115, F-8-119 |
| F-8-131 | P2 is the whole tick increase (solve +0.9 ms, 68 % of the tick); P4 ≈ 0; PIECE doubles the T3 rebuild (38.7 Pinocchio frame queries); DIAG rebuild = per-obstacle-row Python (both arms); tangential bias 0.13–0.31 ms | profiling L1 + cProfile (Runtime) | S3 | P1 | high | yes | both | O2–O9 (F-8-135) | F-8-105 |
| F-8-132 | Stage A (ε-regularised LP by ADMM) iteration tail p99 725–8 438, max 20 000 = `max_iter`; Ax/Px updated every tick for both stages | OSQP C timers (Runtime); code (Verified) | S3 | P2 | high | yes | both | active-set solver (O4); skip unchanged data (O8) | F-8-106 |
| F-8-133 | `RowSlackQP` capacity doubles and never shrinks; DIAG runs at R = 128 (263 × 135) with n_c p50 47–56; T3/T4e ≥ 50 % padding | code (Verified); profiling (Runtime) | S3 | P2 | high | yes | both | bucketed shrinking capacity (O3) | F-8-131 |
| F-8-134 | Stage-A optimum zero on 88–97 % of solves, certifiable cheaply on 33–73 %; on 5–96 solves per cell stage-A inexactness loosened stage B's barrier slack bound | witness replay (Runtime); certificate (Derived) | S3 | P2 | medium | yes | both | exact certificate skip (O2) | F-8-98 |
| F-8-135 | Equivalent optimisations O1–O11 ranked (proposal; nothing implemented); non-equivalent levers excluded | profiling README §5 (Inferred) | S4 | P1 | medium | — | both | one approved refactoring step at a time | F-8-129…F-8-134 |
| F-8-139 | compute_opts regression: rows bit-identical for all; o5/o6/o9 output bit-identical; o2/o3/o7/o8 differ like a 1-ulp target perturbation (P2 amplifies round-off via slew/EMA state and the stage-A max-iteration knife edge; T3 up to 1 rad/s² at moved fallbacks; fallbacks OFF 1.3 vs all 0.4 per replay under perturbation); OSQP `update` with identical values perturbs iterates ≈ 1e-16 | `compute_opts_20261201` (Runtime); OSQP test (Verified) | S3 | P2 | high | yes | — | judge equivalence against a perturbation control | F-8-106, F-8-118, F-8-134 |
| F-8-140 | compute_opts intrinsic cost: B tick 1.50–1.70 → 1.02–1.16 ms, p99 DIAG 4.2 → 2.6–3.2 ms, CPU/sim s 264–353 → 203–279 ms ≈ shipped A; o2, o3, o7, o5 carry the gain, o6 ≈ 0; T3 perturbed fallbacks OFF 1.3, all 0.4 per replay | L1 profile (Runtime) | S4 | P2 | high | yes | — | O4/O11 remain for p99 and 300 Hz | F-8-131, F-8-135, F-8-139 |

### B.4 Robot dynamics and torque realization

| ID | Issue | Evidence | Sev | Pri | Conf | Num | CL | Direction | Links |
|---|---|---|---|---|---|---|---|---|---|
| F-4-6 | `qddot_to_torque`: effort clip and rate limit only under `iso_enabled` (shipped false); no joint-state staleness check | static | S1 | P1 | high | static | no | always clip; age-check q | F-4-7, F-7-6 |
| F-4-7 | `RtTorqueController`: no torque clamp and no LPF, contrary to its plugin description | static (C++ L116–154) | S2 | P1 | high | static | no | clamp, or correct the description | F-1-8, F-7-6 |
| F-7-6 | `qddot_to_torque` comment "rt_torque_controller ALREADY clips" is false | static | S4 (misleading) | P1 | high | static | no | correct the comment together with F-4-6 | F-4-7 |
| F-4-9 | Gazebo plant has reflected rotor inertia; the Pinocchio model has none (feedforward realizes 3–86 % of q̈) | `check_torque_realization.py` | S2 | P1 | high | yes | recorded | the same armature in both, or document as a deliberate mismatch | F-6-7 |
| F-2-3 | Mass-matrix symmetrization depends on the Pinocchio version (4.0.0 fills both triangles) | `check_kinematics_dynamics.py` [C] (Pinocchio 4.0.0 only) | S3 | P3 | high | yes | no | symmetrize explicitly; a version test | — |
| F-1-8 | `lpf_alpha`, `tau_max_scale`, `urdf_path` written into the controller YAML but never declared → inert launch arguments | static | S3 | P2 | high | static | no | declare or remove | F-4-7 |
| F-1-3 | Torque-stack docstring: "rt_torque_controller adds g(q)" (it does not; firmware/plugin does) | static | S4 | P3 | high | static | no | correct the docstring | F-4-13 |
| F-4-13 | The same claim in `qddot_to_torque`'s module docstring | static | S4 | P3 | high | static | no | as above | F-1-3 |
| F-8-68 | Joint-6 torque-limit events in GUI runs are timing-induced: a ≥ 0.1 s τ_ff gap triggers `rt_torque_controller`'s HOLD, whose unbounded PD step exceeds 12 N·m for one tick; executed torque never exceeded 12 N·m (DART clamp; +0.2 N·m friction in the measurement); gone at RTF 0.30 | `governor_abc_20261123/torque_investigation/` (Runtime + code) | S3 | P2 | high | yes | sim | keep the stack fed (rate); bound the HOLD law only as an approved hardware-controller change | F-4-7, F-7-6 |
| F-8-92 | T3: d_sc rides at the 0.02 m margin with a commanded slack of 0.002–0.008 while \|q̈_real − q̈_safe\| is 0.3–3.5 rad/s²; the realised residual exceeds the commanded one by > 0.05 on 105/511 ticks; with F-8-91 this drives d_sc to 8.3 mm; not addressable by QP changes | `t3_sc_trace_*.txt`, `qa_23_T3_s0_B.json` (Runtime) | S2 | P1 | medium | yes | sim | P5: realisation-consistency study | F-8-83, F-8-91 |
| F-8-111 | Soft slew (P3): T3 command-step p99 1.24 → 2.2 rad/s², torque-rate max 263 → 365–402 N·m/s (< 1000), realised-error p99 +10–14 %; T4e unchanged | `tables/p3p5_steps.jsonl` (Runtime) | S3 | P2 | high | `p3p5_steps.py` | sim | bound the soft-slew excess (e.g. a second, hard outer slew box) if steps matter on hardware | F-8-100, F-8-99 |
| F-8-112 | T3 margin breach (governor OFF) driven by realised/stale-state acceleration violating the sc row (realised r < 0 on 28–34 % of engaged ticks, commanded 13–29 %; P3's QP slack ≤ 2.6e-5) rather than by QP infeasibility alone; ideal boundary never crosses | `tables/t3_mechanism.jsonl` (Runtime reconstruction + Inferred) | S1 | P0 | medium | `t3_mechanism.py` v2 | sim | predictive margin for realisation/snapshot age (what the governor provides); hardware realisation unmeasured | F-8-100, F-8-110 |

### B.5 Perception and tracking

| ID | Issue | Evidence | Sev | Pri | Conf | Num | CL | Direction | Links |
|---|---|---|---|---|---|---|---|---|---|
| F-2-11 | During the LPF hold, a held entry carries `closest_point_human` = (0,0,0) with `valid = True` | `check_held_entry.py` | S1 | **P0** | high | yes | no | invalidate or repair the held point | F-3-2, F-3-10, F-3-13, F-5-12 |
| F-3-2 | No stage rejects the (0,0,0) point; v = 0 and the row uses a base-radial normal; go-around can take its geometry from it (audit C-018) | `check_held_row.py` | S1 | **P0** | high | yes | no | as F-2-11 | F-2-11 |
| F-3-13 | A held row **loosens** while a tracked obstacle closes (evidence-gated margins drop) | `check_held_row.py` (C-018 correction on the intervals) | S1 | **P0** | high | yes | no | keep the margins through a hold | F-2-11, F-3-6 |
| F-3-10 | F-2-11 reaches the RL commander (spiking v_obs observation; C-018 correction on Δt) | static + Derived | S2 | P2 | medium | yes | no | as F-2-11 | F-2-11 |
| F-2-4 | 11 spheres, not capsules: the hand is not covered (94 % of its vertices outside, up to 6.84 cm); links 0–3 have no CP; 3.2 cm gaps on the forearm | `check_geometry_and_so3.py` | S1 | P1 | high | yes | no | capsules or more CPs; a hand CP | F-2-9 |
| F-2-9 | The hand mesh in the mask is rotated by 45° (posed with link8's TF, not the hand joint) | `check_hand_mesh.py` | S2 | P1 | high | yes | no | use the `fr3_hand` frame | F-2-4 |
| F-2-7 | TF `base → camera_link` is from an old calibration (0.276 m, 5.14° off); distances unaffected (the node reads the file); C-correction: 5 later calibrations, matching `e5fcdb2` | `check_camera_extrinsics.py` | S2 | P1 | high | yes | no | regenerate from the current calibration, or derive the TF from the file at launch | F-6-14 |
| F-2-8 | Mask-dilation margin subtracted from every obstacle pixel: distances biased low by 2.8–5.6 cm (conservative) | Derived; magnitudes in `check_perception_numbers.py` | S3 | P2 | high | yes | no | subtract at the mask edge only, or document as margin | — |
| F-2-1 | Segment 5 has zero length, so 2 of 11 CPs are duplicates | `check_geometry_and_so3.py` (200 random q) | S3 | P2 | high | yes | no | drop the duplicate CP | F-2-10, F-3-12 |
| F-2-10 | Duplicate CPs make labels flip (`fr3_link6#1` ↔ `#0.2`) with `multi_obstacle_k ≥ 2` | `check_cp_labels.py` | S2 | P1 | high | yes | no | label by CP index, not position | F-2-1, F-3-12 |
| F-3-12 | Per-label state resets on a flip (C-014 correction: half of the state) | `check_cp_label_rows.py` | S2 | P1 | high | yes | no | as F-2-10 | F-2-10 |
| F-3-19 | RL `cp:fr3_link3` never matches the robot's labels (audit C-018 confirmed) | static | S2 | P2 | high | static | no | align `franka_rl/config.yaml` | F-0-10 |
| F-2-5 | Five consumers cache the joint-state index map from the first message | static | S2 | P2 | high | static | no | map per message (see the scrambled-order lead) | — |
| F-2-6 | `resolve_frame_id` falls back to a substring match | static | S3 | P3 | high | static | no | exact match, or raise | — |
| F-2-12 | Hand-eye: docstring says LM, code uses TRF + Huber (f_scale 1, quadratic zone) | static | S4 | P3 | high | static | no | correct the docstring or set f_scale | — |
| F-6-14 | The Gazebo camera is rendered from the calibration file, so sim cannot reproduce a calibration error | static | S3 | P2 | high | static | no | an optional extrinsic perturbation in sim | F-2-7 |
| F-8-9 | The barrier's h̄ uses capture-time geometry (`pr − ph` from the message); the measured sim capture age (p50 112 / p95 154 ms) exceeds `latency_t_blind` 85 ms; ≤ 16/22 mm optimism at S6A's closing rate | S6A.1 (Runtime + code) | S3 | P2 | high | S6A.1 | sim | measure the age on hardware; derive `t_blind` from it; consider FK-refreshing `pr` at the QP rate | F-8-7, F-3-6 |
| F-8-21 | The depth self-filter deletes any obstacle pixel inside the robot's dilated silhouette less than 0.16 m in front of the modelled arm surface (`depth_gate_bias_m` 0.06 + `depth_gate_tol_m`), and the distance pipeline reads the deletion as free space; E3-04: every ball pixel masked from about t0 + 0.05 to t0 + 0.65 s | `fr3_complete.yaml` L255–L262, L430; E3-04 (Runtime, recorded); PREREGISTRATION §2 (V5) | S1 | **P0** | high | — (replay lost, Unverified as a reproduction) | recorded | treat masked pixels near the arm as unknown, not free; a scenario that births an obstacle inside the zone | F-8-20, F-2-11 |
| F-8-73 | With the real depth chain the SHP-1 fade cannot activate against a ball even at contact: the F-8-21 blind shell kept the perceived gap ≥ 0.106 m while the true gap reached −0.076 m (pilots P1/P2); on the real chain its activation follows perception error, not geometry | `zone_fade_ab_20261124/` pilots (Runtime) | S2 | P1 | high | yes | sim | as F-8-21 | F-8-21, F-8-72 |

### B.6 Simulation fidelity

| ID | Issue | Evidence | Sev | Pri | Conf | Num | CL | Direction | Links |
|---|---|---|---|---|---|---|---|---|---|
| F-6-7 | Sim "contact" is sphere–sphere; obstacles have no collision geometry, so Gazebo never registers a hit | static | S2 | P1 | high | static | sim (by construction) | true robot–obstacle geometry in the metric | F-2-4 |
| F-6-8 | Emulated perception clamps the gap at 0 and uses one track ID | `check_scoring.py` | S2 | P1 | high | yes | no | do not clamp; per-obstacle IDs | — |
| F-6-9 | Seeds vary only the start timing (98 of 100 scenarios) | `check_obstacle_laws.py` | S2 | P2 | high | yes | no | geometric seed variation | — |
| F-6-12 | The pentagon ignores the episode clock: its phase at the start depends on boot timing | static | S2 | P2 | high | static | no | start the trajectory on `/sim/episode_start` | F-6-9 |
| F-6-4 | Phase 5 conditions run 300 Hz + go-around; their QP-rate gate is UNKNOWN | `check_conditions.py` 4 | S2 | P1 | high | yes | recorded | add `qp_rate_hz` to those conditions | F-1-16 |
| F-1-16 | One recorded cell: rebuild 35.1 Hz vs 50 Hz configured | runtime (recorded) | S3 | P2 | medium | — | recorded | measure at the baseline | F-6-4 |
| F-4-9 | (listed in B.4) plant armature ≠ model | | | | | | | | |

### B.7 Logging and experimental validity

| ID | Issue | Evidence | Sev | Pri | Conf | Num | CL | Direction | Links |
|---|---|---|---|---|---|---|---|---|---|
| F-6-5 | Ground-truth holes up to 0.84 s, aligned with the 5 s save; a 200 ms hole hid a 3 cm penetration in a synthetic test; S6B: holes grow 91 → 562 ms over 30 s in the bare scene, one at a pass minimum; S6B.1: filled from the bag's measured joints (exact match), pass 3 min 0.12313 m inside the hole | `check_scoring.py`, `check_sim_runs.py` | S2 | **P1** (before any sim evidence) | high | yes | recorded | save off the executor thread, or once at exit | — |
| F-6-1 | No recorded run is at the baseline (1226 manifests, 11 SHAs, 1195 dirty) | `check_sim_runs.py` | S2 | P1 | high | yes | recorded | the baseline runs of REFACTORING_READINESS §9 | F-6-11, F-7-4 |
| F-6-6 | Batch `ok` means "valid data point", not "safe" (75 ok cells with contact) | `check_scoring.py` | S2 | P1 | high | yes | recorded | separate validity from outcome in reports | Q-6-2 |
| F-6-10 | Rescore uses current code and writes into old run directories | static | S2 | P2 | high | static | no | write rescores elsewhere, with the code revision | F-6-11 |
| F-6-11 | The provenance snapshot is never called | static | S2 | P1 | high | static | no | call it per run | F-5-27, F-6-1 |
| F-6-13 | F-5-21 scope: logger CSVs are affected, batch scores are not | `check_scoring.py` | S3 | P2 | high | yes | no | — | F-5-21 |
| F-5-21 | `experiment_logger` records corrupted arm rows in ≈ 25 % of samples (the finger-only JointState publisher) | `check_observability.py` | S2 | P1 | high | yes | recorded | map by name; drop partial messages | F-1-15, F-6-13 |
| F-1-15 | `/NS_1/joint_states` has two publishers (30 Hz arm + 10 Hz fingers) | runtime (recorded) | S2 | P2 | high | — | recorded | separate topic for the fingers | F-5-21, F-2-5 |
| F-5-22 | The run bag lacks `/rosout`, `/NS_1/iso_safety`, `/NS_1/torque_saturation`, `/NS_1/q_des_state` | static | S3 | P2 | high | static | no | add them | — |
| F-5-23 | Logger holds stale values with no age check; q̈ is a finite difference of 30 Hz data | static | S2 | P2 | high | static | no | age columns | F-5-25 |
| F-5-24 | The experiment log lacks the QP's own diagnostics (`/cbf_status` 41 fields) | static | S3 | P2 | high | static | no | log `/cbf_status` | F-5-25 |
| F-5-25 | Misleading logger columns (`min_h` is the logger's own d − d_safe, …) | static | S2 | P2 | high | static | no | rename, or use the filter's h | F-5-24 |
| F-5-18 | Two meanings of "S_p" on `/cbf_status[5]` | static | S3 | P3 | high | static | no | split the field | — |
| F-5-27 | `run_metadata.write_runtime_metadata` has no caller | static | S3 | P3 | high | static | no | call it, or remove it | F-6-11 |
| F-3-7 | Commander CSV `qddot_nom` is the open-loop model (C-014: the published one is `qddot_des_*`) | static | S3 | P3 | high | static | no | rename the columns | — |
| F-7-5 | A test run from the repository root imports the installed copy | probe | S2 | **P0** (for any validation) | high | probe | no | run from the package dir; a guard in every run log | F-7-4 |
| F-8-8 | `_qp_tick gap` warning: wall-clock gap vs a threshold from the sim period (3 × 10 ms); at RTF 0.63 it fires at ~1.9 periods (54 warnings vs 26 sim gaps > 30 ms) | S6A.1 (code + Runtime) | S4 | P3 | high | S6A.1 | sim | measure the gap on the node clock, or scale the threshold by the measured RTF | F-8-5 |
| F-8-10 | Sim-time timing metrics (QP rate, ages, `rows_latency`, gap counts) depend on RTF and host; perception is wall-bound, so low RTF makes it look faster; `rtf_run`/`rtf_min_window` include the startup window | S6A.1 (Runtime, Derived) | S3 | P2 | high | S6A.1 | sim | report RTF per phase; compare timing only at similar RTF; decide the RTF bar (Q-6-3) | F-8-5, F-8-7, Q-6-3 |
| F-8-12 | q̈_safe − q̈_nom in the bag is not evidence of QP intervention: the QP targets an unpublished shaped nominal (zone / governor / tangential bias …); far from the obstacle ‖Δ‖ > 0.2 on 727 / 1246 ticks with `dnorm` p95 0; no per-tick active set | S6B (code + Derived) | S3 | P2 | high | S6B | sim | log the shaped nominal and the binding rows per tick (needs approval); attribute only via slack / violation / CBFDIAG until then | F-8-11, F-4-1 |
| F-8-13 | `truth.npz` pairs each joint sample with the last received obstacle pose (queues 50 vs 100): after each save stall 49–50 ms ahead for 235–431 ms (7 % of S6B samples); no effect for a static obstacle, up to \|v\|·50 ms for a moving one | S6B.1 (code + Runtime) | S3 | P2 | high | S6B.1 | sim | pair by stamp (needs approval); until then check `t − t_pose` per sample | F-6-5 |
| F-8-19 | E3-01 aborted by a false postflight mismatch: two listings sorted under different locales (`C.UTF-8` vs `en_US.UTF-8`); 56/56 files SHA-identical; harness fixed (`LC_ALL=C`), E3-01 stays ABORTED | `runs/01_s0_multi/post_abort_review/` | S4 | P3 | high | — | — | none (fixed in the harness) | — |
| F-8-20 | The obstacle's birth phase on the commander's path is not controlled: the commander starts on a fixed `TimerAction`, not gated on the controller, and the legacy supervisor gates only on controller active, streams and warm-up; E3-04 birth 0.0589 m from the arm (inside d_safe) after a lost `list_controllers` and 4 HARD resets | E3-04 `launch.log`, `s6b1_reconstruction.npz` (Verified code/log; Runtime) | S2 | P1 | high | — | recorded | H2 phase-aligned start (harness, opt-in); gate the commander on the controller (production question) | F-8-21, F-8-33, F-8-36 |
| F-8-23 | H2: a lost `list_controllers` response froze the supervisor's controller polling (no timeout on the pending future) | `episode_supervisor.py` (static) | S2 | P1 | high | unit tests (C-067) | no | **fixed** C-067: bounded request, staleness, sim-clock watchdog | F-8-20 |
| F-8-24 | H2: the start timeout counted from the qualifier's first poll, not from the supervisor's first tick as pre-registered (worst case about 2 × 90 s) | static | S3 | P2 | high | unit tests (C-067) | no | **fixed** C-067: deadline from the first sim tick | — |
| F-8-25 | H2: "controller active on every tick" is sampled at the 0.2 s poll period; phase mode keeps a 5 Hz `list_controllers` load for the whole run | static; load Inferred | S3 | P3 | high | static | no | event-based status, or stop polling after the birth | F-8-34 |
| F-8-26 | H2 depends on `ee_desired`/`ee_actual` with KEEP_LAST depth 1; on a starved supervisor samples can be overwritten (only delays qualification) | static; loss rate Unverified | S4 | P3 | high | static | no | deeper queue | — |
| F-8-27 | H2's phase estimator supports only simple closed curves: `lissajous` self-intersects, `plane: front` uses a runtime frame not reproduced | static; effect Inferred | S3 | P3 | high | static | no | refuse unsupported curves (launch already requires pentagon) | — |
| F-8-28 | H2 phase mode does not apply `start_offset_s` (recorded as `start_offset_s_not_applied`) | static (docstring) | S4 | P3 | high | static | — | none (deliberate); see F-8-35 | F-8-35 |
| F-8-29 | Every container start runs `vcs import` and a network `git fetch` in the gitignored `libfranka` and `franka_description` checkouts (FETCH_HEAD rewritten; commits and trees unchanged) | `docker inspect`, mtimes, reflog | S4 | P3 | high | — | — | record it in provenance; corrects S2's "wrote nothing" | — |
| F-8-30 | The qualifier's `controller_active_since` is its first sample (7.55 s in E3-05), not the activation (4.74 s, `controller_history`) | E3-05 manifest; `phase_start.py` L141, L172 | S4 | P3 | high | — | sim | report activation from `controller_history` | — |
| F-8-31 | E3-05 qualified with 0.2 mm of margin on `track_err_max` 20 mm (window began during settling; last cycle 4.7 mm); E3-06…10 also within 0.5 mm | E3 manifests | S4 | P3 | high | — | sim | none (pre-registered rule); a run that cannot qualify fails cleanly | — |
| F-8-32 | E3-05 (multi, H2) 67.1 vs E3-03 (multi, legacy) 86.9 ticks/sim s, same per-operation times; cause not established | E3-03/05 `gate.txt` | S3 | P2 | high | — | sim | see F-8-34 (weakened), F-8-37, F-8-39 | F-8-34, F-8-37, F-8-39 |
| F-8-34 | H2 runs vs legacy runs: supervisor +28 % of a core, RTF 0.62 → 0.70, +1 busy core; the hypothesis that this lowered multi's rate is **weakened** by E3-07 (same load, 82.9 Hz) | `s6b_*.json` runs 03–08 (cause Inferred) | S4 | P3 | medium | — | sim | none; superseded as an explanation by F-8-37/F-8-39 | F-8-32, F-8-37 |
| F-8-35 | Under H2 the seed changes nothing the run uses (start offset not applied; depth noise off, dropout 0): seeds 1, 2 are nominal repeats | resolved configurations; launch files | S3 | P2 | high | — | sim | vary initial conditions explicitly (new pre-registration) for generalisation claims | F-8-28 |
| F-8-39 | Multi's QP rate rose over the session (66.8 → 82.7 → 89.1 ticks/sim s; wall 46.8 → 53.6 → 56.1) while RTF and host load fell; single flat (99.0–99.8); cause Unverified | `s6b_*.json` runs 05–10 | S3 | P2 | medium | — | sim | counterbalanced, interleaved repeats; record host load | F-8-37 |
| F-8-40 | Per-tick: single is late only when a rebuild is due (P 0.40–0.49 vs 0.000) and tracks local RTF (r ≈ +0.95); multi is also late without a rebuild (0.10–0.16), its wall rate ignores RTF (wall-throughput ceiling) and its late fraction rises with `n_rows`; core frequencies identical across runs | `s6b_series.npz`, `s6b_host.json` runs 05–10 (mechanism Inferred) | S4 | P3 | medium | — | sim | mechanism experiment M1/M2 (`R1_E3_MECHANISM_AND_VALIDATION_PLAN.md` §4) | F-8-14, F-8-39 |
| F-8-41 | The E3/H2 gate (V4 g_min, R13/R14 reconstruction) assumes a static obstacle, and `e3_run.sh` hard-codes scenario and start phase; moving-obstacle cells need a new addendum and harness copy | `e3_h2_metrics.py`, `e3_analyze.sh`, `e3_run.sh` | S3 | P2 | high | — | sim | add v_obs to g_min and \|v_obs\|·0.05 m to the conservative bound before any moving cell (C-078: done in the harness, F-8-62) | F-8-13, F-8-62 |
| F-8-45 | `build` resets the `diag_*` fields the tick then writes (`diag_tan*`, `diag_ga*`) and `format_cbf_diag` reads them with `con`: under `multi` a CBFDIAG line can mix snapshots or show a reset 0 | code (L2471, L1317, `logging_utils` L404) | S4 | P3 | high | static | no | move tick-written diagnostics to the node (P6) | F-8-44 |
| F-8-47 | M1 analysis defects D-M1-1 (numpy bool JSON, pre-data) and D-M1-2 (`missed_slots` −1 at the window edges, post-data) fixed; recomputation 0 differences; regression tests detect both | `refactor_r1_m1/protocol/ADDENDUM_0{1,3}.md`, `test_m1_tools.py` | S4 | P3 | high | yes | — | none (fixed in the analysis tool) | — |
| F-8-50 | M3 harness defects (runner `set -u`, single-sample thermal guard false abort → Addendum 01, worker-count regex, F-8-44 test pose search skipped) caught before any counted result | `refactor_r1_m3/` (protocol, attempt0, analysis) | S4 | P3 | high | yes | — | none (fixed in the tools) | F-8-47 |
| F-8-51 | Unplanned host suspend (18 → 19 Nov) between M3 runs m3_17 and m3_18; m3_18 valid, verdicts unchanged without it; harness has no suspend inhibitor | `journalctl`, `attempt1/logs/batch.txt` | S4 | P3 | high | yes | — | add `systemd-inhibit` to campaign harnesses (approval) | F-8-50 |
| F-8-55 | Triage of the 35 suite-1 failures: 25 unimplemented-spec, 1 checker false positive, 1 outdated expectation, 8 stale golden; no new defect; none blocks R2; the golden is unaffected by R2's YAML edit | `refactor_r1_m3/00_regression_tests/`, code | S4 | P3 | high | yes | — | regenerate the golden as its own step; decide Q-7-2 | F-8-2, F-0-3, F-7-7, F-7-9, F-8-1 |
| F-8-57 | The E3-05 parameter file pins `executor_mode: multi`; earlier replays overrode it with `-p` (as intended); a shipped-default replay must remove the key; Gazebo `full` after R2 tests the shipped value, not the no-override path | `refactor_r2/04_perf/preflight/` | S4 | P2 | high | yes | no | R2 default arm (copy without the key, override removed and recorded) | F-8-53 |
| F-8-60 | R2 performance regression, sealed protocol, 12/12 valid: A_L0 / B_L0 / C_L1 reproduced (C_L1 94.1 ticks/sim s, not 100); A_L1 not reproduced by one 1 ms quantum of gap p99 in 1 of 3 runs (threshold set at M3's observed value, no spread allowance); overall NOT_REPRODUCED | `refactor_r2/04_perf/` | S4 | P2 | high | yes | no | user (msg 16): NOT accepted; verdict stays NOT_REPRODUCED, unresolved; non-blocking for investigation | F-8-48, F-8-52 |
| F-8-61 | R2 Gazebo static campaign (sealed, 4/4 valid, 2 comparable pairs): D (shipped `single`) 98–99 vs M 61–65 ticks/sim s, snapshot p95 14–15 vs 37 ms, smoother; all clearances ≥ 0.116 m, LB ≥ d_safe; Q1 NO (D − M −9.3 / −7.1 mm vs 5 mm) → Q6 DOES_NOT_SUPPORT | `refactor_r2/05_gz_static/` | S3 | P2 | high | yes | sim | pre-registered repetition to settle Q1 before the moving phase or merge | F-8-60, F-8-63 |
| F-8-62 | F-8-41 harness correction (`scripts_h3`, C1–C6 + R23): two more static places (`e3_h2_bag` refuses moving laws → every moving run would STOP; closing speed at p0); g_min 0.2991 m (supremum 0.4464 m/s), not 0.2975; tests 17/17 + 10/10; addendum sealed, not run | `refactor_r2/06_f841/` | S3 | P2 | high | yes | no | use `scripts_h3` for any moving run; R23 first | F-8-41, F-8-13 |
| F-8-63 | Q1/Q4 tolerances calibrated on 3 E3 pairs; 10-run clearance spread 9.3 mm (per-pass sd 1.2–3.7 mm) | `05b_gz_static_posthoc/` | S3 | P2 | high | Derived | — | set tolerances from the observed spread (or absolute criteria) before data | F-8-60, F-8-61 |
| F-8-64 | `r2gz_summary.py` E3 references print `None` (reads `r2gz_extra.json`, absent in E3 runs); informational only; computed post hoc | `summary/r2gz_summary.txt` | S4 | P3 | high | yes | — | compute `r2gz_extra` for reference runs in the tool | F-8-61 |
| F-8-75 | Identical-code Gazebo cells differ enough to fake a 3-vs-3 separation (SHP-1 study: S3 HARD resets 9/8/9 vs 12/13/16; one S1 outlier with 11 resets); 3-seed reset / jerk / tracking comparisons are not evidence alone (bears on Q-8-1) | `zone_fade_ab_20261124/tables/` (Runtime) | S2 | P1 | high | yes | sim | A/A controls and ≥ 10 seeds for such metrics | F-8-67, F-8-72 |
| F-8-85 | Start-up hangs in 37/307 SHP-2 launches (spawner cannot contact the controller manager, controller already loaded, or `rt_torque_controller` never activated with no FATAL); rate ≈ 7 % → 25 %; `fastdds shm clean` did not help; by arm A 3/56, B 7/58, C 12/61 (Fisher C vs A 0.026, post hoc); mechanism unknown | `batch_notes.md` (Runtime) | S3 | P2 | high | yes | sim | hang watchdog in every batch; investigate the controller-manager start-up | F-8-20, F-8-77 |
| F-8-88 | In Gazebo the commander HARD reset is a consequence of tracking error, not a cause: q_d/dq_d go only to the logger and `/NS_1/q_des_state`, which `rt_torque_controller` ignores (only the hardware `cbf_torque_controller` consumes it); the "HARD reset" metric measures error > 5 cm with d_min ≥ 0.30 m; hardware Unverified | `static_event_order.md` §6 (Verified + Runtime) | S3 | P2 | high | yes | sim | document; re-check on hardware | Q-8-1, F-8-87 |
| F-8-108 | Start-up hang (F-8-85 class) in 4/42 Stage 5 launches (3/20 in the probe batch); watchdog-stopped, kept, rerun | `logs/s5_batch.log` (Runtime) | S3 | P2 | high | — | sim | per-cell validity check stays mandatory | F-8-85 |
| F-8-114 | Stage 5 extension recovery; the start-up-hang CPU-MHz correlate is reverse-causal (first-5 s samples overlap); 12/86 hangs incl. plain ORIG controls: no arm dependence; `run_batch_v2.sh` rerun bug fixed | batch logs (Runtime) | S4 | P3 | high | yes | sim | keep watchdog + reruns | F-8-85 |
| F-8-122 | 27 Nov compute benchmark v2 confounded (identical base code 75.9 Hz / exec p99 56 ms vs 100 % / 9.9 ms on 26 Nov; repeats 38–91 Hz); cause Unverified; only within-run orderings usable | `bench_summary_v2.md` (Runtime) | S3 | P2 | high | `s5_bench.py` | — | superseded by the 1 Dec profiling | F-8-105, F-8-123 |
| F-8-127 | H2 phase start never starts the episode with GUI + DIAG furnished scene + real perception (no clean 6 s qualifying cycle, Inferred); 2 attempts; legacy start used | viz 2026-12-01 (Runtime) | S3 | P2 | medium | — | sim | relax or redefine the qualifier for perception scenes, or seed-matched legacy starts | F-8-23 |
| F-8-128 | DIAG visual A vs B (n = 1): B (P2+P4+PIECE, governor OFF) rate-invalid in all 3 scenarios (66–80 Hz; exec p50 40–49 ms vs 33 ms wall budget at RTF 0.3); A valid (96–97 Hz); no safety event in any arm | `viz_p24piece_20261201` (Runtime) | S2 | P1 | high | yes | sim | reduce per-tick wall cost before any B evidence | F-8-120, F-8-129 |

### B.8 ROS 2 integration

| ID | Issue | Evidence | Sev | Pri | Conf | Num | CL | Direction | Links |
|---|---|---|---|---|---|---|---|---|---|
| F-6-2 | `obstacle_row_osqp_eps_rel` reaches the node as the string `'1e-05'` (works by accident) | `check_conditions.py` 3 | S3 | P2 | high | yes | no | numeric literal; typed declaration | — |
| F-1-1 | `NS_1` hard-coded across files; it comes from `franka_bringup` | static | S3 | P3 | high | static | no | one namespace parameter | — |
| F-1-2 | `robot_ip`/`namespace` launch defaults always overridden by the bringup file | static + recorded | S3 | P3 | high | static | recorded | remove the dead defaults | — |
| F-1-5 | `start_move_group` defaults true; no Pipeline A node uses MoveIt | static | S3 | P3 | high | static | no | default false | — |
| F-1-6 | Pipeline C: no launch, `/NS_1/torque_safe` has no consumer, QoS mismatch | static | S3 | P2 | high | static | no | decide C's status (Q-1) | F-0-2, F-5-5 |
| F-1-7 | Conflicting static TFs (`world → fr3_link0`, `base → camera_color_optical_frame`) in minimal/thales/velocity stack | static | S2 | P2 | medium | static | no | one TF authority | F-2-7 |
| F-1-9 | Topics with no consumer (`/human_robot/distance`, `/NS_1/rl_status`, `q_des_state`) | static + recorded | S4 | P3 | high | static | recorded | remove or document | F-4-8 |
| F-1-12 | `robot_config_path` passed to `cbf_safety_filter` but never declared | static | S3 | P3 | high | static | no | remove or declare | — |
| F-5-10 | ISO wiring gaps: preflight sees only the YAML; overrides never preflight-checked (subagent report, spot-checked) | static | S2 | P2 (P1 if ISO is enabled) | medium | static | no | pass the effective parameters to the preflight | F-5-20 |
| F-5-20 | The preflight placeholder gate exists only in the preflight | static | S2 | P2 | high | static | no | the same gate in `_iso_configure` | F-5-10 |
| F-7-9 | `handeye_eye_in_hand_node` builds its parameter dict from the private `rclpy.node.Node._parameters` (L200); the old guide reports that `test_node_self_references` fails on it | static (E9); test not run | S4 | P3 | medium | static | no | use `get_parameters`/the declared list | — |
| F-7-10 | `params.py` helpers drop their `description` (no `ParameterDescriptor`); bounds are not registered with ROS; validation only at declaration | static (03 §9) | S4 | P3 | high | static | no | pass a descriptor with description and ranges | — |
| F-7-11 | The Stage 0 data-directory exclusion hides one tracked tool (`franka_logs/plot_franka_log.py`) from the ledger | `check_docs.py` 4 | S4 | P3 | high | static | no | none (recorded; ch. 15 §6.3 classifies it) | F-1-18 |
| F-8-14 | `cbf_safety_filter.main`'s `MultiThreadedExecutor(3)` does not keep the QP tick independent of the rebuild ("must never wait on perception"): the GIL serialises the threads; replay: late ticks only with a rebuild overlap (P 7–27 % vs ≤ 0.5 %), 0–1 late under a single-threaded executor | QP-performance analysis (isolated benchmark; GIL by elimination) | S3 | P1 | high | `qpperf_executor_replay.py` | no | opt-in single-threaded executor: implemented as R1 (`executor_mode`, default `multi`, uncommitted, 2026-11-12); a Gazebo A/B is pending approval | F-8-5, F-8-15, F-8-17 |
| F-8-15 | Most of the filter's CPU is executor overhead, not callback bodies (MT3 at RTF 0.62: 63–71 % of a core vs bodies 23–28 %; Python wait loop driven by 1 kHz `/clock` + 1 kHz joint states) | QP-performance analysis (isolated benchmark) | S3 | P2 | high | `qpperf_executor_replay.py` | no | fewer executor threads and events; measure on hardware without `/clock` | F-8-14, F-8-10 |
| F-8-17 | Under the default MT3, about 50 % of QP ticks use the previous period's constraint snapshot (rebuild and tick due together on different threads; no ordering between the groups): snapshot age p50 8.7 ms, max 22–28 ms vs 0.17 / 11 ms single-threaded; these ticks carry most of the output deviation from a schedule-ideal replay (p95 0.41 vs 0.055 rad/s²) | R1 executor A/B (isolated benchmark, 5 runs × 2 conditions) | S3 | P2 | high | `r1_snapshot_attribution.py`, `r1_compare.py` | no | `executor_mode: single` (R1) or an explicit ordering; validate in Gazebo | F-8-14 |
| F-8-42 | M1 replay (identical inputs/workload, 3 reps/arm, 9/9 valid): single / MT(1) / MT(3) rebuild 2.57 / 4.10 / 6.80 ms, solve 0.37 / 0.67 / 1.20 ms, CPU 49 / 64 / 72 %; snapshot age 3.5 / 3.5 / 19 ms; no tick loss at RTF 0.7 idle; reading H-AB (type and worker count both matter; GIL not instrumented) | `refactor_r1_m1/analysis/` (isolated benchmark) | S3 | P1 | high | `m1_analyze.py` | no | P1 `executor_mode: single` default after the R1_M1 §6 tests; M3 for headroom | F-8-14, F-8-15, F-8-17, F-8-40 |
| F-8-43 | Event handling is about 60 % of the filter's CPU in every executor (single: loop 228–247 + remainder 180–194 of 679–743 ms per sim s); MT(1) has the costliest loop | M1 per-thread CPU | S3 | P2 | high | `m1_tables.txt` | no | measure a decimated joint-state stream offline before any change; re-check on hardware (no `/clock`) | F-8-15 |
| F-8-44 | `_qp_tick` gives the governor σ from `ConstraintBuilder.diag_sigma` (mutable, set mid-build L3350) but `d_sc_min` from the snapshot; `ConstraintSnap` has no σ: under `multi` the pair can come from two builds | code (L1244, L3350, L1842) | S3 | P2 | high | static | no | carry σ in `ConstraintSnap` (P2 of R1_M1 §5) | F-8-17 |
| F-8-46 | `set_input_rate` (I/O callback) rewrites `_min_frames_eff` that `build` reads inside its loops: under `multi` one snapshot can mix two gate values; docstring assumes `single` | code (L2317, L2766, L3010) | S4 | P3 | high | static | no | apply the new rate at the top of `_update_constraints` | F-8-44 |
| F-8-48 | M3 (synthetic host load ≈ E3, 18/18 valid): L1 QP ticks/sim s single / MT(1) / MT(3) 99.94 / 89.39 / 79.95 (E3 single 99.5, multi 79.5); L0 all 100; load inflates per-op CPU 2.5–3.7× in every arm; MT threads reach 1.04–1.05 cores; GIL not instrumented; synthetic load ≠ Gazebo | `refactor_r1_m3/attempt1/analysis/` (isolated benchmark) | S3 | P1 | high | `m3_analyze.py` | no | R2 `executor_mode: single` default (R1_M3 §7.3) | F-8-42, F-8-17, F-8-41 |
| F-8-49 | F-8-44 reproduced deterministically (T1–T7): governor w and nominal change (bounded \|Δw\| ≤ 0.23 per rebuild period at FR3 limits), constraints never; also in `single` on the singularity-row exception path; σ term never engaged in E3 | `tools/f844/` test, `refactor_r1_m3/02_f844/` | S3 | P2 | high | yes | no | P2: σ in `ConstraintSnap` as its own step | F-8-44 |
| F-8-52 | M3b (rate 1.0, single, 6/6 valid): idle 99.99 ticks/sim s (PASS, margin 1.71×); E3-like load 89.44 [86.36, 92.21] (FAIL, Python threads 0.92–0.96 core, constraints still fresh, p95 16 ms); offline statistics, not hardware RT | `refactor_r1_m3b/data/analysis/` (isolated benchmark) | S2 | P1 | high | `m3b_analyze.py` | no | R2 with a relative claim; P3 / P5 load reduction before hardware | F-8-48, F-8-43 |
| F-8-53 | Gazebo `full` condition pins `executor_mode: multi` (`conditions.yaml` L109): a default change in `fr3_control.yaml` alone would not reach `full` cells | code, git | S3 | P1 | high | static | no | R2 changes the pin to `single` (key kept); consistency test T-R2-1 | F-8-17 |
| F-8-54 | `smoke_cbf_safety_filter.py` spins its own 4-thread executor: no smoke test exercises the shipped executor | code | S4 | P2 | high | static | no | smoke variant with `make_executor(P.executor_mode)` (T-R2-3) | — |
| F-8-59 | Executor `shutdown()` while its spin thread waits aborts the process (rc 134 after PASSED, 3/6 runs of the new smoke v1); fixed in the test; production `main()` not exposed | `refactor_r2/01_offline_tests/` | S4 | P3 | high | yes | no | join spin threads before shutdown in multi-executor tests | F-8-54 |
| F-8-33 | The startup race recurred in E3-06: the spawner's `list_controllers` got no result in 10 s, controller active only at 12.88 s, 5 HARD resets before; H2 contained it (V1–V7 VALID) | E3-06 manifest, `launch.log` | S2 | P1 | high | — | sim | gate the commander on the controller; investigate the lost response | F-8-20, F-8-36, F-8-38 |
| F-8-36 | The lost `list_controllers` call occurred in E3-03 (multi) and every single run E3-04/06/08 (followed by 4–6 HARD resets); no mechanism through the filter is known | `launch.log` runs 01, 03–08 | S3 | P2 | medium | — | sim | see F-8-38 (inconclusive) | F-8-33, F-8-38 |
| F-8-37 | Multi delivered about 47–56 QP ticks per wall s, so its per-sim rate moves with RTF and run-to-run throughput (67–89); single stays at its 100-per-sim-s period; per-operation times about 2× (rebuild) and 2.7× (solve) longer under multi on matched workload | `s6b_*.json`, `compare_*` (interpretation Inferred) | S3 | P1 | high | — | sim | R1 `executor_mode: single` candidate; mechanism-isolation experiment | F-8-14, F-8-15, F-8-17, F-8-5 |
| F-8-38 | With the order reversed (seed 2, single first) the race occurred in neither arm; over 8 runs executor and run position have identical splits (3/4 vs 1/5): association inconclusive | `launch.log` runs 01, 03–10; addendum 01 | S4 | P3 | high | — | sim | counterbalanced repeats or controller_manager instrumentation | F-8-36 |
| F-8-87 | Late-nominal mode: the filter uses a ≈ 95 ms-old nominal refreshed every ≈ 80–100 ms (joint states current), bimodal, in 11/270 SHP-2 cells of every arm (A 2, B 4, C 3, VOFF 1, AA 1) and in DIAG static OFF 9.5–23.5 s; all 11 oscillate (q̈_nom at its clamps), HARD resets ×2, jerk ×1.5–3; 144 ms delay margin, delay + 100 ms hold gives a limit cycle in a 1-D model; cause of the static oscillation, not the governor; lateness mechanism Unverified (Q-8-4) | `sg_rootcause_20261125/tables/static_event_order.md`, `nom_latency_all.jsonl` (Runtime + Derived) | S1 | **P0** | medium | yes | sim | P1: publish stamp + own callback group + publish-age gate (opt-in), after a discriminating experiment | F-8-14, F-8-89 |
| F-8-89 | `qddot_nom` (`Float64MultiArray`) carries no timestamp; `_on_qddot_nom` stamps `NomSnap` at receipt and `nom_timeout` is 0.5 s, so a 95 ms-old nominal passes as fresh; the subscription shares `grp_io` with 1 kHz joint states | `cbf_safety_filter._on_qddot_nom`, `_qp_tick` STEP 2 (Verified) | S2 | P1 | high | yes | sim+hw | P1a/P1c | F-8-87 |
| F-8-109 | `nominal_source: stamped` with no stamped publisher (e.g. `scenario_commander`) brakes every tick with only a 2 s WARN; no start-up check; 12 harness cells invalid (zero motion) | `gz/G10_*/launch.log`, bag (Verified) | S3 | P2 | high | static + `gz_metrics` | sim | start-up error/check that the selected nominal source has a publisher | F-8-102 |
| F-8-113 | P1 closed loop: age 4–11 ms, 100 % fresh, rejection → brake works (P1rej); late mode absent in the 4 stamped cells, so the QoS switches are untested against it; P1 = detection + brake, not elimination | `tables/p1_closed_loop.jsonl` (Runtime) | S2 | P1 | high | `p1_diag.py` | sim | deterministic reproduction (Q-8-6) before claiming elimination | F-8-102, F-8-87 |
| F-8-121 | DDS late mode reproduced outside Gazebo once (RELIABLE reader, depth-10 writer, 2 s reader stall: age ≈ 91 ms, 29 Hz for the rest of the run); repeat recovered; 0/2 depth-1, 0/4 best-effort | 48-run micro-matrix (Runtime) | S2 | P1 | medium | `dds_lag_micro.py` | sim | deterministic reproduction (×10), then P1 vs P1q | F-8-102, F-8-113 |
| F-8-123 | Stage 5x validation chain hung: `kill -INT` hit the `ros2 run` wrapper, the filter survived and `wait` blocked (orphan ≈ 67 h); build-4 gates and checkpoint missing until 1 Dec; F-8-109 phases 1–3 as expected, default path PASS on rerun with `setsid timeout` | logs (Verified + Runtime) | S3 | P2 | high | yes | — | launch test nodes in their own session with a hard timeout; check the process list before timing runs | F-8-109, F-8-122 |
| F-8-129 | B's live rate failure = the same ≈ 27× in-situ wall inflation as A on 1.4–2.0× more intrinsic work; duty 0.91–0.94 vs 0.76–0.77 of the 33 ms budget | profiling L3 tick-matched (Runtime) | S2 | P1 | high | yes | sim | reduce intrinsic cost and executor overhead (F-8-135); measure in-situ thread CPU | F-8-128, F-8-130 |
| F-8-130 | MultiThreadedExecutor: 34–62 % of tick wall is waiting, CPU ×1.1–1.7, 2/8 runs at 1.0× collapse to 21–28 Hz (both arms); single executor 0 % wait, 99.3–100 Hz | profiling L2, 32 runs (Runtime) | S2 | P1 | high | yes | sim+hw | test `executor_mode=single` for B (O1); no default change | F-8-61, F-8-129 |
| F-8-137 | O1 headless DIAG (24 cells): both executors × A/B pass the 100 Hz gate (98.2–100); F-8-128's B rate failure was GUI load. Single vs multi: snapshot age p95 10 vs 20 ms, exec p99 7–28 vs 41–58 ms, > 1.5T gaps 0–14 vs 1–112 | `o1_executor_20261201` (Runtime) | S3 | P1 | high | yes | sim | run B evidence headless; executor choice still open | F-8-128, F-8-130, F-8-61 |
| F-8-145 | Step 3 DIAG real depth, compute_opts=all, multi: 12/12 valid (99.6–100 Hz), same birth phase; vs O1 multi: B > 1.5T gaps −28…−76, exec p99 −8…−21 ms, tracking and safety unchanged (no violation, min gap 120 mm); moving B clearance −4/−19 mm within spread; combined-scenario stall unchanged | `opt_diag_20261201` (Runtime) | S4 | P2 | medium | yes | sim | more seeds before any default; hardware untested | F-8-137, F-8-138, F-8-143 |
| F-8-147 | Visual A vs B, combined scenario, compute_opts=all, multi: both valid (100.00 / 99.89 Hz), no violation (gap 138 / 139 mm, d_sc 76 / 70 mm), both stall at the static ball (0.04 / 0.03 laps); periodic Gazebo state log loses one-time placements (static ball drawn as truth marker) | `viz_opt_ab_20261201` (Runtime) | S4 | P2 | medium | yes | sim | n = 1; stall = F-8-143 | F-8-143, F-8-145 |
| F-8-148 | Wei §VII-B circulation reproduced: official eg1 (baseline stalls 0.406 m short, circulation reaches 6 mm, circulation row removed stalls 0.381 m short) and an independent Example 1 (stall at (0, −2.8) without, escape with); the printed Φ of Example 1 circulates opposite to Fig. 4(b); paper and code parameters differ (η, d₁…d₃, velocity term, time gate) | `wei_circulation_20261201/stage1/` (Runtime, their simulator) | S4 | P3 | high | yes | sim | none (literature record) | F-8-149 |
| F-8-149 | Opt-in `wei_circulation` (off/hard/soft) integrated; default off; OFF bit-identical on 42/42 replay comparisons; pytest 2340/35/9 (known set) and 213/0 | `R4_WEI_PROGRESS.md` (Verified) | — | — | high | yes | — | — | F-8-146 |
| F-8-150 | Hard circulation row infeasible on every active tick of the combined-scenario replay (246/246): activation only with h already < 0, d saturates near L·d₁ = 27 m/s², ‖c‖ ≈ 0.6 → demand above the slew box (96 %) and the state box (74 %); per-tick cost off 0.85 / hard 0.96 / soft 1.26 ms mean | `stage4/` (Runtime offline + Derived) | S4 | P2 | high | yes (Gazebo, F-8-154) | sim | report as-is; not tuned | F-8-154 |
| F-8-151 | `wei_circulation=off` through a YAML-parsed override becomes bool False and is rejected at start-up (same trap as `'off'` keys) | static | S4 | P3 | high | yes | — | omit the key for off | — |
| F-8-152 | `pentagon_multi_static` starts with the second ball 6 cm inside `link8`'s margin at t = 0.001 s in every arm → 0.31–0.35 s below d_safe per cell (spawn artefact) | `stage6/` (Runtime) | S3 | P2 | high | 5/5 arms | sim | move the spawn or exclude the first second from multi-static safety metrics | F-8-20 |
| F-8-153 | Moving, seed 1, Dh: truth gap 0.75 mm / 1.48 s below d_safe from a 0.7 s perception dropout of the moving ball (perceived h_min +0.12…+0.31 m); circulation row inert throughout, never solved-and-active in the run; Dh vs OFF commands differ at solver-noise level | `stage6/P09_divergence.json` (Runtime + Verified) | S2 | P1 | high | n = 1 | sim | perception: occlusion / self-mask blind zone (Inferred) | F-8-21, F-8-154 |
| F-8-154 | Wei circulation pilot (n = 3 paired): no effect on the static on-path stall (φ median 78–96 mm, ‖q̇‖ ≈ 1 rad/s; activation φ < 0.9 mm on 0.2–1.6 % of ticks); combined Ds +0.03…+0.38 laps vs go-around +1.17; moving Ds −1 lap, +25…+49 mm clearance; Ds jerk p95 +40…+86; hard ≈ A | `stage6/` (Runtime, descriptive) | S4 | P2 | medium | n = 3 | sim | literature baseline only; not a candidate default | F-8-143, F-8-150 |
| F-8-155 | Open-loop replay tool ignored the cell's parameter overrides. | `qp_replay_s5.py`; R5_E0 §Context | S3 | P2 | medium | – | offline | fix the tool before any further replay attribution | F-8-154 |
| F-8-156 | κ run `20261106/174342` (true contact, min truth gap −89.6 mm) is absent from `evidence_trust_20261106/RESULTS.md`. | R5_E0 §2.5; `results/kappa_nearmiss.txt` | S1 | P1 | high | n = 3+3 | sim | κ stays off; reporting gap | – |
| F-8-157 | Perception optimistic on the moving ball. | R5_E0 §2.6 | S1 | P1 | high | 40 k samples | sim | visibility-aware bound (E5) | F-8-153 |
| F-8-158 | **Wei solve raises `TypeError: ufunc 'isfinite'` inside the E0 offline replay harness** (Dh/Ds excluded from the decomposition). Production not shown affected. | R5_E0 §Context | S4 | P3 | low | – | offline | harness issue | F-8-150 |
| F-8-159 | Go-around push cut is task-blind. | R5_E0 §2.1, §2.4 | S3 | P2 | medium | n = 3 (on-path = 1) | sim | gate the cut on closing (E4c) | – |
| F-8-160 | The nominal opposes go-around with equal magnitude. | R5_E0 §2.2–2.3 | S2 | P1 | high | n = 3 (on-path = 1) | sim | task-consistent side (E4a), progress-coupled reference (E4b) | F-8-141, F-8-154 |
| F-8-161 | Moving-obstacle withdrawal is unnecessary and margin-driven. | R5_E0 §2.4 | S2 | P1 | high | n = 3 | sim | closed-loop check = E3 | – |
| F-8-162 | Commander per-joint q̈ clip distorts the task direction. | R5_E0 §2.4 | S3 | P2 | medium | n = 3 | sim | uniform scaling (E4c) | – |
| F-8-163 | **Correction of the R5 Phase-1 inference: the State Governor does not fade the task at the on-path stall** (0.1 % of near ticks); the low σ (p10 0.066) appears on the rim return. In combined / moving C it fades 18 % / 32 % of near ticks (σ_min 0.058 combined). | R5_E0 §2.3 | S3 | P2 | medium | n = 3 | sim | – | supersedes the Phase-1 inference (not a filed finding) |
| F-8-164 | **On-path seeds 0–2 are near-replicates** (per-seed spread ≤ 0.01 on every decomposition term): the effective n of on-path claims is 1; independent variation needs scenario variants. | R5_E0 §Conventions | S4 | P2 | medium | – | sim | use p5 / p6 / mirror variants | F-8-154 |
| F-8-165 | **TPPC v2 (T04, moving, seed 0) violated d_safe: truth min 0.064 m, 0.54 s below 0.10 m.** From t = 6.21 to 6.44 s the hand (fr3_link8#2) was truly 0.111 → 0.075 m from the ball while perception published NO obstacle row near it (closest row = self-collision pair, perceived d_min 0.24–0.31 m). The ball reappeared at 6.50 s at 0.091 m, already inside d_safe. The v1 row and guard were not the cause: the safety rows never had the obstacle. The cause is a perception blind interval entered by v2's raised-hand configuration (Inferred: self-mask or occlusion). v2 not adopted. | R6 iter. 4 | S4 | P1 | high | – | sim | check the perception for that configuration (self-mask, occlusion) before any v2 retest | F-8-158 |

### B.9 Configuration inconsistencies

| ID | Issue | Evidence | Sev | Pri | Conf | Num | CL | Direction | Links |
|---|---|---|---|---|---|---|---|---|---|
| F-7-4 | **The install is a mixed tree, mostly `fr3-student-sim` (`42df80e`)**: neither the baseline nor any revision | `check_install_provenance.py` | S1 | **P0** | high | yes | no | clean, revision-stamped build (14 §5.3) | F-2-2, F-6-3, F-7-5 |
| F-6-3 | Installed workspace ≠ source (d_safe 0.15 vs 0.10; different nodes) | `check_installed.py` | S1 | **P0** | high | yes | no | as F-7-4 | F-7-4 |
| F-2-2 | The installed `franka_experiments` is stale (lacks `configure_control_points`) | probe | S1 | **P0** | high | probe | no | as F-7-4 | F-7-4 |
| F-1-10 | `d_safe` read from the installed YAML by the commander's governor and the sim start check: a ROS-parameter override reaches the filter only | Derived | S2 | P1 | high | static | no | one source for `d_safe` | F-6-3 |
| F-1-11 | `fr3_control.yaml` and the launch defaults disagree on 9 filter mechanisms + 2 keys | static (ch. 03 §5.1); `stage3_verification/effective_params.py` resolves the effective set | S2 | P1 | high | static | no | one effective-parameter table, generated | — |
| F-1-13 | `conditions.d/mppi_it08.yaml` has no reader | static | S4 | P3 | high | static | no | remove (after approval) | — |
| F-1-14 | Dead config: 3 files, 6 keys, 2 launch defaults | static | S4 | P3 | high | static | no | remove (after approval) | ch. 15 §6.2 |
| F-1-17 | Two joint-limit sources (`franka_description` vs `fr3_control.yaml`) | static | S2 | P2 | high | static | no | one source | — |
| F-5-12 | `iso_distance_hold_max_s` acts without `iso_enabled` (contrary to "ALL FALSE … adds no behaviour") | static | S3 | P2 | high | static | no | gate or document | F-2-11 |
| F-5-13 | `fr3_control.yaml` comment says d_safe 0.15; value is 0.10; tests repeat 0.15 | static | S4 | P3 | high | static | no | correct the comments | F-6-3, ch. 14 §7.4 |
| F-5-16 | Stale velocity-executor YAML (`rt_velocity_blender.yaml`) and `[ACTIVE]` diagnostics | static | S3 | P3 | high | static | no | remove the stale file, or wire it | F-5-7 |
| F-3-8 | `path_kp_cart` units in comments are N/m (actual s⁻²) | static | S4 | P3 | high | static | no | correct the comments | — |
| F-7-7 | `test_rate_scaling.py::test_the_shipped_config_states_durations` asserts `tracking.max_coast_s == 0.167`; the shipped `fr3_complete.yaml` says 0.8 (since 2026-11-01): the test must fail at the baseline | `check_guide_vs_code.py` E7 (static; not run) | S3 | P2 | high | static | no | update the test or the value, after Q-2-2 | Q-2-2, F-7-5 |
| F-8-58 | `--set executor_mode` is accepted only by the `full` condition (the only one with the key); every other condition rejects it and runs the installed default (`single` after R2) | code, runtime call | S4 | P2 | high | yes | no | add the key to conditions that need an A/B, or a global `cbf_params` entry, as its own step | F-8-53 |
| F-8-142 | Go-around ON in the hardware default (`enable_go_around: true`, no launch argument) but OFF in every Gazebo condition: the only circulating mechanism has no simulation evidence | YAML, launch, `conditions.yaml` (Verified); `ga=0` in O1 (Runtime) | S2 | P1 | high | — | sim | test it in Gazebo or disable it on hardware until tested | F-8-144 |

### B.10 Code structure and maintainability

| ID | Issue | Evidence | Sev | Pri | Conf | Num | CL | Direction | Links |
|---|---|---|---|---|---|---|---|---|---|
| F-7-2 | 4 of the 22 `TODO[LEGACY]` markers are false or misleading | `inventory.py`; ch. 15 §5 | S3 | P2 | high | static | no | rewrite the markers from the inventory | F-0-4 |
| F-8-18 | The xacro URDFs from `kinematics.build_urdf_with_sc` / `build_urdf_no_hand` (`NamedTemporaryFile(delete=False)`) are never deleted: one or two `/tmp/fr3_*.urdf` per node start (38 743 in the container before R1) | code + `docker diff` | S4 | P3 | high | static | no | unlink after `buildModelFromUrdf`, as `load_pinocchio_model` does | — |
| F-0-2 | 6 of 22 console scripts are started by no production launch | static | S4 | P3 | high | static | no | ch. 15 classification | F-1-6 |
| F-0-3 | `static_scene.py`, `surface_velocity.py` imported only by each other and tests ("not yet wired") | static | S4 | P3 | high | static | no | user decision (Q-7-2) | F-0-4 |
| F-0-4 | Modules reached by no executable (candidates; Stage 7 confirmed against dynamic use, ch. 15 §4.4) | static, confirmed | S4 | P3 | high | static | no | ch. 15 §9 removal rules | F-3-1, F-3-18, F-7-2 |
| F-0-5 | `simexp` imports two `franka_experiments` scripts by relative source path | static | S3 | P2 | high | static | no | move them into the package | ch. 15 §6.3 |
| F-0-6 | `franka_rt_controllers` not declared in `franka_experiments/package.xml` | static | S3 | P3 | high | static | no | declare it | — |
| F-0-7 | `rt_velocity_executor_controller` is implemented in `rt_velocity_blender_controller.cpp` | static | S4 | P3 | high | static | no | rename (careful: plugin name) | — |
| F-0-8 | Parameters declared through helpers; the per-node surface is not visible | Extracted → resolved in ch. 03 | S4 | P3 | high | static | no | generated parameter docs | — |
| F-0-10 | `find_sim_root` looks for `franka_sim`; the directory is `franka_rl` (parity tests skip) | static (skip effect Unverified) | S3 | P2 | high | static | no | fix the name | F-3-19 |
| F-3-18 | `avoidance.py` docstring claims a user that does not exist; a velocity-commander docstring promises C² | static | S4 | P3 | high | static | no | correct the docstrings | F-0-4 |
| F-3-11 | `test_phase_governor.py` mirrors the node with stale defaults (a replica test) | static | S3 | P2 | high | static | no | test the node function itself | F-3-3, ch. 14 §7.4 |
| F-3-3 | Phase governor breaks the chain rule (v_d, a_d not the derivatives of p_d under σ) | `check_timing_governor.py` | S2 | P1 | high | yes | no | scale ṡ by σ and include σ̇ | F-3-11 |
| F-3-9 | `CompositePath` is only C⁰ in velocity at the junction | `check_timing_governor.py` | S2 | P2 | high | yes | no | a C¹/C² blend | — |
| F-0-1 | An untracked test file vanished before Stage 0 (not in any commit) | git | S4 | P3 | high | — | — | none (recorded only) | — |
| F-8-1 | The torque-stack launch golden (`97db307`) is stale: 8 failures, 2 leaves (`robot_config_path` of `real_time_distance` and `cbf_safety_filter`); the launch has no green regression guard | S5 run (Runtime) | S3 | P2 | high | S5 | no | the user decides: regenerate the golden after reviewing the two leaves | F-8-2 |
| F-8-2 | No green automated gate: pytest red by construction (35 known), `colcon test` exits 0 and skips the `franka_simulation_experiments` suite | S5 run (Runtime) | S3 | P1 | high | S5 | no | judge runs by the failing set; register the simexp suite; fix or mark the known failures | F-0-3, F-7-7, F-7-9, F-8-1 |
| F-8-3 | `smoke_cbf_construct.py`: stale `FakeKin` stub (no `configure_control_points`) and exit 0 on failure | S5 run (Runtime) | S4 | P3 | high | S5 | no | update the stub; exit non-zero on failure | F-8-2 |
| F-8-4 | `franka_simulation` fails its own `ament_lint_auto` (1155 checks); cppcheck self-skips in both C++ packages | S5 colcon test | S4 | P3 | high | S5 | no | clean up or narrow the linters | — |
| F-8-5 | `full` misses its QP rate in Gazebo at the baseline: 73.6 vs 100 Hz unpinned (sim-time timer and gate, so not a clock artefact; ≈ 46 per wall s; S6A.1: tied to constraint rebuilds, in-process contention Inferred; S6B: 88.4 per sim s, filter process ≈ 1.06 cores over 4 threads, GIL Inferred; QP-performance replay: not compute-bound, late ticks only during rebuilds under MT3, 0–1 under a single-threaded executor, magnitude not reproduced, F-8-14); every `full` cell is `ok = False` on this host | S6A run (Runtime) | S2 | P1 | high | S6A | sim | decide: nominal rate, build cost, a validated `--filter-cpu`, governor | F-6-4, F-8-2 |
| F-8-6 | Unclean Gazebo teardown after DONE: `gz_server` SIGABRT in the ign_ros2_control destructor; Python nodes raise on SIGINT (double `rclpy.shutdown`) | S6A `launch.log` | S4 | P3 | high | S6A | sim | clean shutdown handling; exclude teardown from the "no process died" check | — |
| F-8-7 | Sim perception delivers 30.7 Hz of a 90 Hz camera (about 57–65 ms wall per frame; frames dropped by design, wall-bound, S6A.1); distances reach the filter 112 ms old (median) | S6A run (Runtime) | S3 | P2 | high | S6A | sim | profile `real_time_distance`; decide the bound before moving-obstacle cells | F-6-8, F-6-14 |
| F-8-22 | The "pentagon" commander and scenario run a circle (`path_type: circle`) | `fr3_control.yaml` L2642; E3 banner | S4 | P3 | high | static | — | rename or document | — |
| F-8-66 | `ConstraintBuilder.build` (`utils/cbf_state_rows.py` L2335–3816) is one 1,482-line method with about 25 interleaved row families and about 97 attributes carried between rebuilds; `cbf_safety_filter._qp_tick` is 474 lines and `__init__` 396; the state shared between the two is where F-8-44 / F-8-45 arise | `ast` line counts on `humble-mattia` (C-080) | S3 | P2 | high | static | no | decompose by row family behind output-identity characterisation tests, after the B-2 baseline review (integration record §7) | F-8-44, F-8-45 |
| F-8-82 | Arm C (D1/D2/F-3 corrected; switches `state_governor_mode_fix`, `governor_qdot_deadband`, off by default) is non-inferior to the shipped governor on every measured endpoint; no measured safety gain; true D1 and F-3 exposure 0 | `state_governor_shp2_20261124/` (Runtime + unit tests) | S3 | P2 | medium | yes | sim | adopt only on the user's decision (Q-8-3) | F-8-79, F-8-80, F-8-81 |
| F-8-86 | SHP-2 instrumentation in the working tree (uncommitted; defaults bit-identical): governor term/deadband/mode switches, shadow governor, 50-field `/NS_1/state_governor_diag`, Gazebo arguments `state_governor*`, five `shp2_t*` scenarios, 2 test files | `source/working_tree.patch` | S4 | P3 | high | yes | — | commit or drop on the user's decision | F-8-78 |
| F-8-125 | `test_stage5x_stamped_check.py`: the stand-in `_Log` sets `self.info = []`, shadowing its `info()` method, so the compatible-publisher test fails with `TypeError` although `_check_stamped_nominal` is correct (corrected copy passes 4/4); **fixed 2026-12-01 (C-094)** | pytest build 4 (Verified) | S4 | P3 | high | yes | — | rename the list attribute (one line + assertion) | F-8-109, F-8-124 |
| F-8-136 | First `compute_opts` spec (`('str', dict())`) rejected the empty default: the filter would not start on the shipped YAML; caught by the replay regression, fixed (`allow_empty=True`) with a spec-path test | replay log; `test_compute_opts.py` (Verified) | S3 | P2 | high | yes | — | test every new key through `declare_from_spec`, not only the YAML | F-8-125 |

### B.11 Documentation inconsistencies

| ID | Issue | Evidence | Sev | Pri | Conf | Num | CL | Direction | Links |
|---|---|---|---|---|---|---|---|---|---|
| F-0-9 | The technical guide predates 19 commits that touch the packages (20 by `git rev-list`, Part E.1) | git | S4 | P3 | high | — | — | Part E | F-7-8 |
| F-1-4 | Velocity-stack docstring names the wrong distance topic | static | S4 | P3 | high | static | no | correct the docstring | — |
| F-5-1 | `bypass_cbf` defaults to false (QP active); the launch docstring and ch. 01 said true (ch. 01 corrected) | `check_velocity_cbf.py` 4 | S3 | P3 | high | yes | no | correct the docstring | — |
| F-5-26 | Stale tool defaults (`watch_obstacle_tracks` listens to an unpublished topic, …) | static | S4 | P3 | high | static | no | update the defaults | — |
| F-7-3 | `select_gamma` docstring: γ ≈ 6.0 at δ = 0.1 m (code: 3.65) | `check_unread_functions.py` 5 | S4 | P3 | high | yes | no | correct the docstring | — |
| F-1-18 | Stage 0 extractor missed a file (fixed in the tool) | ledger | S4 | P3 | high | — | — | none (fixed) | — |
| F-7-8 | The old technical guide is stale (E.3: QP size, fallback, slew rule, FIFO, logger truth) and misses the 10 mechanisms of E.4; its config values still match but 51 keys are missing | `check_guide_vs_code.py` (21 checks) | S3 | P3 | high | yes | — | Part E; do not use the guide as reference | F-0-9 |
| F-8-11 | S6A record overstated "no obstacle row bound / only the box" (`n_act` = count h̄ < 0; slew bound and the gap-dependent link-speed cap also acted) and F-8-5's budget argument; corrected by dated notes | S6A.1 (code + Derived) | S4 | P3 | high | S6A.1 | — | none beyond the notes; read binding from per-row data in future runs | F-5-23, F-8-5 |
| F-8-65 | `humble-mattia` carries the R2 documentation and tools (cherry-picked `0895a2c`, `68e2cdd`, `62c0c5f`) but not R2's code (`cadaf62`, `359dd7c`); those documents cite R2-branch hashes, and R2-specific tools assume the R2 install (`r2gz_resolve.py` requires an installed `executor_mode: single`; `r2_default_replay.py` would build MT(3) on this install) | integration record §2 | S4 | P3 | high | yes | — | run R2 tools only from the R2 branch and install; the integration record maps the hashes | F-8-61 |
| F-8-71 | The fake-hardware param capture (`sim_reference_contract/fake_hw/params/NS_1__pentagon_qddot_commander.yaml`, `ac528f1`) still shows `governor_enabled: true`; not compared by `graph_contract.py`; kept as a dated record | static | S4 | P3 | high | static | no | note on recapture | F-8-69 |
| F-8-77 | SHP-1 side observations: filter comment says the fade starts at `zone_r_priority`·d_safe (it starts at 0.06 m = (r_prio + blend/2)·d_safe); band 1.5–6 cm ≈ depth calibration spread; resume ramp on the nominal Δt; start-up hangs in 4 of ≈ 57 launches (F-8-20 family, Inferred) | `SHP1_ANALYSIS.md` §8 (code), batch logs | S4 | P3 | high | static | — | correct the comment if the fade is kept | F-8-20, F-8-72 |

Total: 290 findings (B.6 repeats F-4-9 only as a pointer). `tools/stage7_verification/check_docs.py`
asserts that every ID of PROGRESS §4 has exactly one row here.

---

## Part C — Duplicates, shared causes and contradictions

### C.1 Groups with one root cause (fix the root, close the group)

| Root cause | Findings | Note |
|---|---|---|
| R1 the install is not the source | F-2-2 → F-6-3 → **F-7-4** (cause) → F-7-5 (tests) | Q-6-1 answered by F-7-4. One clean build closes F-2-2/F-6-3/F-7-4; F-7-5 needs a run rule |
| R2 the held distance entry | **F-2-11** → F-3-2, F-3-13 (loosening), F-3-10 (RL), F-5-12 (hold is not ISO-gated) | One fix in `distance_engine`/`perception_msgs` |
| R3 duplicate control points | **F-2-1** → F-2-10 → F-3-12 | Removing the duplicate CP closes the chain |
| R4 the soft barrier | **F-4-1**, F-4-2, F-4-3, F-4-10, F-3-5 | A design choice, not one bug: the safety claim must be restated or the slack mode changed  *(2026-11-25: F-8-90, F-8-91, F-8-95 extend R4 to every family and to the hard slew box; it is the root cause of the SHP-2 σ / d_sc violations without the state governor.)* |
| R5 gravity and torque-limit claims in comments | F-1-3, F-4-13, F-7-6 (comments) ↔ F-4-6, F-4-7, F-1-8 (behaviour) | The comments are wrong in the reassuring direction |
| R6 Pipeline C unwired | F-0-2, F-1-6, F-5-4, F-5-5, F-5-6, F-5-15 | Status decision (Q-1) before any fix |
| R7 logger validity | F-1-15 → F-5-21 → F-6-13; F-5-23, F-5-24, F-5-25 | Joint-state mapping by name closes F-5-21 |
| R8 provenance | F-5-27, F-6-11, F-6-1, F-6-10 | One provenance call per run closes the first two |
| R9 `d_safe` value drift (0.10 vs 0.15) | F-5-13, F-6-3, F-1-10, ch. 14 §7.4 (test docstrings) | The value is 0.10 in the source; 0.15 is in comments, tests and the install |
| R10 unused modules | F-0-3, F-0-4, F-3-1, F-3-18, F-7-2 | Ch. 15 §4.4 is the consolidated list |
| R11 ISO layer | F-5-8 … F-5-14, F-5-17 … F-5-20 | Dormant while `iso_enabled` is false |
| R12 phase governor | F-3-3, F-3-11 | The test mirrors the buggy function, so it cannot catch the fix or a regression |
| R13 the nominal's age (2026-11-25) | **F-8-87** (late mode, static oscillation) ← F-8-89 (no stamp, receipt-time gate); consequences F-8-88 (HARD resets), Q-8-1 | The mechanism of the lateness is open (Q-8-4) |

### C.2 Corrected findings: the latest interpretation, with history kept

| Finding | Original claim | Corrected to | Where |
|---|---|---|---|
| F-2-7 | "as of `d4e4028`", "three recalibrations of September" | the matching calibration is `e5fcdb2`; **five** later calibrations; the 0.276 m / 5.14° conclusion stands | PROGRESS §4 (correction text) |
| F-3-4 | the YAML comment also wrong | the YAML comment agrees with the code; only the module and class docstrings are wrong (C-014) | PROGRESS §4 |
| F-3-7 | the CSV `qddot_nom` is mistaken for the published command | the CSV also logs `qddot_des_*`, the header calls the nominal "ideal"; the defect is naming (C-014) | PROGRESS §4 |
| F-3-10 | spike from the 90 Hz interval | Δt is the 100 Hz policy tick (C-018) | PROGRESS §4 |
| F-3-12 | "resets that state" | half right: only on a flip to a NEW key (C-014) | PROGRESS §4 |
| F-3-13 | "while the true gap shrinks 4.4 cm" | the two intervals were mixed; corrected numbers (C-018) | PROGRESS §4 |
| F-5-1 | ch. 01 said the velocity QP is bypassed by default | it is active by default; ch. 01 corrected, old wording kept | 01 §4.2, 10 §2.1 |
| F-5-24 … F-5-27 | recorded as F-5-16 … F-5-19 by a parallel session | renumbered at C-035; the original numbers stay with the earlier rows | PROGRESS §4 |
| Q-6-1 | "why does the install differ?" | answered by F-7-4 | PROGRESS §5 |
| ch. 06 singularity recovery | "a profiled return" | F-7-1 (6.R1) | 06 §4.4 note |

### C.3 Contradictory evidence, discussed

- **The `TODO[LEGACY]` markers versus the import graph (F-7-2).** The markers were written on
  2026-09-01. Later commits re-wired `self_collision.py` into the row builder and kept Pipeline B
  alive, so the code moved and the markers did not. The import graph at the baseline wins.
- **Torque clipping (F-4-7 versus the comments).** The plugin description and the
  `qddot_to_torque` comment say the controller clips; the C++ source says "nessuna saturazione SW"
  and has no clamp. The source wins. Whether `franka_hardware`/libfranka/firmware clip is outside
  this repository (Unverified).
- **The ground-truth rate (F-6-5 versus the lead "truth.npz 448–688 Hz").** The lead measured an
  average rate. F-6-5 shows the average is fine (909–997 Hz in 39 recent runs) and the defect is
  **holes**, aligned with the 5 s save. Both observations are compatible; the hole is what breaks
  derivatives and hides contacts.
- **`d_safe` 0.10 versus 0.15 (R9).** All evidence agrees once the install (F-7-4) is separated from
  the source: the source is 0.10, everything that says 0.15 is a comment, a test docstring, the
  installed `fr3-student-sim` copy, or a recorded run of an older revision.

---

## Part D — Risk-based prioritization (provisional)

### D.1 P0: investigate before any hardware use

| # | Findings | Why P0 | First investigation (proposal, not executed) |
|---|---|---|---|
| 1 | F-7-4, F-6-3, F-2-2, F-7-5 | the code that would run is not the documented code (`d_safe` 0.15, different filter); every later validation depends on this | clean revision-stamped build (14 §5.3) + `check_install_provenance.py` |
| 2 | F-4-1, F-4-2 (+ F-4-3, F-3-5) | the obstacle barrier is soft and coupled; every binding tick violates the HOCBF inequality | closed-loop measurement of the per-row violation in Gazebo (protocol Phase 4) |
| 3 | F-2-11, F-3-2, F-3-13 | the barrier loosens during a perception hold while an obstacle closes | a Gazebo scenario with a forced hold during an approach |
| 4 | F-4-12 | no joint-limit, self-collision or singularity rows, and no fault, until the first distance message | start-up test with perception delayed |
| 5 | F-4-5 | the stale-joint-state fallback can drive a joint backwards open-loop | fault injection: freeze `/NS_1/joint_states` |
| 6 | F-7-1 | the default-on singularity recovery requests a reference far outside the joint range | unit test with v₀ ≠ 0; a sim run that triggers it |
| 7 | F-8-21 (+ F-8-20) | an obstacle within 0.16 m in front of the arm is deleted from the depth image and read as free space (seen in E3-04, Gazebo) | a scenario that births or moves an obstacle into the zone, with the mask replay (added 2026-11-18, C-073) |
| — | conditional: F-4-8, F-5-2, F-5-3, F-5-7 | P0 **if** `use_torque_controller:=cbf` or Pipeline B is used on hardware | Q-7-1 |

### D.2 P1: important correctness or reliability

F-4-6, F-4-7, F-7-6, F-2-4, F-2-9, F-2-7, F-2-10, F-3-12, F-3-3, F-3-16, F-4-3, F-4-9, F-6-4, F-6-5,
F-6-6, F-6-7, F-6-8, F-6-1, F-6-11, F-5-21, F-1-10, F-1-11, F-3-5.

### D.3 P2: functional and architectural

F-2-1, F-2-5, F-2-8, F-3-6, F-3-9, F-3-10, F-3-11, F-3-14, F-3-15, F-3-17, F-3-19, F-3-20, F-4-4,
F-4-10, F-4-11, F-1-6, F-1-7, F-1-8, F-1-15, F-1-16, F-1-17, F-0-5, F-0-10, F-5-4, F-5-5, F-5-6,
F-5-8, F-5-9, F-5-10, F-5-11, F-5-12, F-5-14, F-5-17, F-5-19, F-5-20, F-5-22, F-5-23, F-5-24, F-5-25,
F-6-2, F-6-9, F-6-10, F-6-12, F-6-13, F-6-14, F-7-2, F-7-7.

### D.4 P3: cleanup and documentation

F-0-1, F-0-2, F-0-3, F-0-4, F-0-6, F-0-7, F-0-8, F-0-9, F-1-1, F-1-2, F-1-3, F-1-4, F-1-5, F-1-9,
F-1-12, F-1-13, F-1-14, F-1-18, F-2-3, F-2-6, F-2-12, F-3-1, F-3-4, F-3-7, F-3-8, F-3-18, F-4-13,
F-5-1, F-5-13, F-5-15, F-5-16, F-5-18, F-5-26, F-5-27, F-7-3, F-7-8, F-7-9, F-7-10, F-7-11.

---

## Part E — The old technical guide versus the code

> Stage 7, 2026-11-11 (checkpoint C-046). Subject: `franka_experiments/docs/FRAMEWORK_COMPLETE_TECHNICAL_GUIDE.md`
> (5,813 lines, last changed in `ce80f36`, 2026-11-04), compared with the **baseline** `ba68077`.
> The guide was used only as a source of leads (CLAUDE.md). Every row below cites the baseline
> source; nothing here trusts the guide. Reproduction:
> `python3 -I -B docs/framework_study/tools/stage7_verification/check_guide_vs_code.py` (host,
> reads `git show ba68077:<path>` only; 21 of 21 checks PASS, output in
> `tools/stage7_verification/results/observed_2026-11-11.txt`).

### E.1 Method, and what the guide's revision really is

- **The guide describes dirty working trees, not commits.** Its §15.6 and §15.11.5 say so, and the
  script confirms it. `torque_control_stack.launch.py` differs between the commit `ce80f36` and the
  baseline (the `cbf_param_overrides` hatch was added in between), but the SHA-256 the guide
  recorded for it **equals** the baseline blob (check E11). So "the guide's revision" is defined
  here by the guide's own digests, not by `ce80f36`. (Verified)
- **20 commits** touching `franka_experiments` or `franka_simulation_experiments` lie between `ce80f36`
  and the baseline (`git rev-list --count ce80f36..ba68077 -- <the two packages>`). F-0-9 says 19.
  The difference is a counting detail of Stage 0 (the baseline commit itself is included here). F-0-9
  stays as written; this count supersedes its number. (Verified)
- **Compared mechanically (script):** §15.2 configuration values, §15.3 node parameter index, §15.6 /
  §15.11.5 file digests, every relative link, every identifier in the "Implementation" column of
  §15.1 and the "Entry points" of §15.4, every `d_safe` statement, and eleven specific statements
  (E1–E11).
- **Compared by reading** (guide section against the baseline function and against chapters 04–13,
  which were themselves verified against the baseline): §1.1, §6.7, §7.3–7.4, §8.7, §9.1–9.4, §10.2–
  10.4, §12.7, and the 57-row findings table §13.1. The other guide sections (§2–§5, §11, §12.1–12.6,
  §14) were **scanned for the mechanisms that changed after the guide**, not re-derived line by line.
  Their mathematics is covered independently by chapters 04, 05, 10, 13 and was not compared
  equation by equation (coverage gap, E.8).

### E.2 Mechanical comparison (Verified, `check_guide_vs_code.py`)

| Section of the guide | Result at the baseline | Meaning |
|---|---|---|
| §15.2, 10 YAML blocks | **0 changed values**, 0 keys removed; **51 keys added** since the guide (45 in `fr3_control.yaml params`, 6 in `fr3_complete.yaml distance`). `launch_defaults.yaml`, `fr3_distance.yaml`, `oscbf_params.yaml`, the four extrinsics files and `fake_hw_controller_params.yaml` are identical. | The listed values are still right; the list is incomplete. Every added key belongs to a mechanism of E.4. |
| §15.3, 21 nodes, 384 parameter rows | 0 parameters gone; 40 rows at another line; 1 literal declaration not listed (`experiment_logger.truth_topic`, restored by `7da68ac`). | The node-local parameter index is still usable as an index; its line numbers are not. `cbf_safety_filter`'s spec-declared parameters are not in §15.3 by design (the guide sends the reader to §15.2). |
| §15.6 + §15.11.5 digests (267 paths) | 217 still equal the baseline blob; **19 differ**; 31 are absent from this repository (`franka_description/` is git-ignored here, `analysis/` is not tracked). | The 19 changed files are exactly where the post-guide mechanisms live: `cbf_safety_filter.py`, `cbf_state_rows.py`, `cbf_qp_assembly.py`, `cbf_hard_limits.py`, `config.py`, `experiment_logger.py`, `real_time_distance.py`, `distance_engine.py`, `mask_builder.py`, `perception_msgs.py`, `kinematics.py`, `logging_utils.py`, both YAMLs, five tests. |
| Relative links (248) | 23 targets absent at the baseline: `../../franka_description/...` (ignored), `../Papers/*.pdf`, `paper_draft/*.pdf`, `../../KINEMATICS_*.md`, `../../analysis/...`. | The guide's quantitative claims that rest on `analysis/` scripts and JSON (§15.11: the 4.458×10⁻¹⁴ N·m dynamics agreement, the DIAG-bag numbers) **cannot be reproduced from this repository**. They stay Unverified. |
| §15.1 + §15.4 identifiers (359) | all 359 are defined somewhere at the baseline. | No mechanism the guide names was renamed or deleted. What changed is **added** mechanisms and **changed defaults**. |

### E.3 Outdated equations and changed control laws

| # | Guide statement | Baseline | Evidence | Effect if a reader trusts the guide |
|---|---|---|---|---|
| E-1 | (1.1), §9.1: x = [u; s] ∈ ℝ¹³, **six** family slacks (obstacle, self-collision, joint, singularity, retreat, point speed). | x ∈ ℝ¹⁴ in the shipped `family` mode: **seven** families (+ `s_ssb`, the self-shadow barrier); ℝ^(14+K) = ℝ⁴⁶ in `row_l1` mode (K = `obstacle_row_slack_slots` = 32). | `cbf_state_rows.py` `N_SLACK = 7`, `NX = NV + N_SLACK` (L1513–1515); at `ce80f36` `N_SLACK = 6`; ch. 08 (8.2); check E1 | Wrong matrix sizes in any reimplementation or log parser (the status array, the slack columns). |
| E-2 | (9.2)–(9.4): one penalty ½ρ_g s_g² per family; "ten obstacle inequalities use one s_obs". | Still the **default** (`obstacle_slack_mode: family`), but `row_l1` exists: one slot per obstacle row with an ℓ1 + ℓ2 price (`rho_slack_l1`) and a tighter `obstacle_row_osqp_eps_rel`; rows beyond the slots fall back to the shared slack. | `fr3_control.yaml` L225–229; ch. 08 (8.14); F-4-1, F-4-2; check E3 | The guide's coupling analysis is right **for the default**, and silent on the mode that removes the coupling (Q-4-1). |
| E-3 | §9.4 (9.15)–(9.16): failed QP → **box-only QP with the same objective first** ("can continue toward the nominal target with no obstacle rows"), then the brake. | `qp_failure_policy: brake` is the shipped value: a failed QP goes **directly** to (8.16) q̈ = clip(−k_brake q̇, state box ∩ slew window). The box-only rung exists only under `qp_failure_policy: box_only`. The brake is slew-limited (`brake_slew_limited: true`). | `cbf_safety_filter._solve` L1624–1725 (`getattr(self.P, 'qp_failure_policy', 'brake') == 'box_only'`); `fr3_control.yaml` L2297, L693; commit `25be305`; ch. 08 §5.2; check E2 | **Changed control law.** The guide's §13.1 row "ordinary failed QP first drops barriers and continues toward target" no longer describes the default. Its risk is now behind a non-default flag. |
| E-4 | §8.7, §13.1: in a disjoint case the slew window wins and the final box leaves the state interval ("postponing required braking"). | `slew_yields_to_state_box: true` (shipped): for a joint where the slew window and the state box are disjoint, the **state box wins**. `slew_rate_compensation` and `slew_dt_ratio_max` scale the window with the measured tick. | `fr3_control.yaml` L679; ch. 08 §2.4, L184–185; commit `25be305` | The guide's warning is superseded by default. It is still the behaviour with `slew_yields_to_state_box: false`. |
| E-5 | (7.7)–(7.8): the drift c = n̂ᵀJ̇_p q̇ "omits both ṅᵀv_rel and −nᵀa_h". | Still true **by default**. The optional curvature term κ = ‖(I − n̂n̂ᵀ)v_rel‖²/ρ_c (`enable_curvature_term`, off) adds the ṅᵀv_rel part; −n̂ᵀa_o is still omitted. Row: h_qp = k₁(Aq̇_cbf − v_obs) + k₀ max(h̄, h_pen) + c [+ b_ff] [+ κ]. | `cbf_qp_assembly.build_row_rhs` docstring; ch. 07 (7.5), (7.10); commit `8394f89`; check E5 | Equation correct for the default; the guide does not know the term exists. |
| E-6 | §7.4: the margin stack h̄ = h_geom − (brake, uncertainty, latency, range, standoff margins). | Adds the **evidence margin** h_ev (per evidence class: fresh / young / coasting / untracked; `enable_evidence_margin`, off) and the **obstacle memory** (`enable_obstacle_memory`, off): (7.12) h̄ = h − h_brake − h_unc − h_lat − h_rng − h_std − h_ev. | `cbf_state_rows.evidence_margin` L1588, `build` L2440–2444; ch. 07 (7.12); commit `5aa81df`; check E5 | Missing mechanism (default off). |
| E-7 | No self-shadow barrier anywhere in the guide. | `ssb_rows_enabled` (filter) and `distance.ssb_enabled` (perception) exist, both **off**; own slack family `s_ssb` (always in x, see E-1). | `fr3_control.yaml` L240; `fr3_complete.yaml distance.ssb_*`; commit `ba68077`; ch. 05, 08 | Missing mechanism (default off), but it changes the QP size even when off (E-1). |
| E-8 | §10.3: "the main filter attempts a SCHED_FIFO priority of 50 for the QP thread". | `qp_thread_fifo_prio: 0`: no per-thread elevation (GIL inversion, see the PROGRESS §7 lead). | `fr3_control.yaml` L301–304; ch. 02 L123; check E4 | Changed default. Latency reasoning in the guide that assumes FIFO is outdated. |
| E-9 | §12.7, §13.1: "`ExperimentLogger` no longer declares `truth_topic`/`truth_n_cp`; the CSV truth columns are absent". | Both are declared again (`experiment_logger.py` L158–159). | commit `7da68ac`; check E6 | Superseded: the guide's "harness targets a deleted API" is no longer true. |
| E-10 | §6.7 (6.24): recovery quintic ends at q̇(T) = v₀; increasing T cannot repair it. | **Agreement.** `singularity_recovery.py` is byte-identical at `ce80f36` and the baseline. F-7-1 adds what the guide did not quantify: with \|v₀\| > `recovery_vmax` the duration loop never converges and the reference leaves the joint range by tens of rad. | check E10; F-7-1; `check_unread_functions.py` 1–4 | The guide classed it as a reference discontinuity; it is a P0 candidate (D.1 #6). |

### E.4 Mechanisms added after the guide (missing from it)

All of them are Verified at the baseline in the chapter named. "Default" is the shipped value
(`fr3_control.yaml` / `fr3_complete.yaml`, and the torque launch where it overrides).

| Mechanism | Commit | Default | Chapter |
|---|---|---|---|
| Per-row ℓ1 obstacle slack (`obstacle_slack_mode`, `obstacle_row_slack_slots`, `rho_slack_l1`, `obstacle_row_osqp_eps_rel`, `obstacle_row_slack_eps`, `obstacle_slack_max`) | `25be305` | `family` (off) | 08 (8.14) |
| QP failure policy and slew-limited brake (`qp_failure_policy`, `brake_slew_limited`) | `25be305` | **brake (on)** | 08 §5.2 |
| Slew box yields to the state box (`slew_yields_to_state_box`, `slew_rate_compensation`, `slew_dt_ratio_max`) | `25be305` | **on** | 08 §2.4 |
| Curvature term κ of ḧ (`enable_curvature_term`, `curvature_*`) | `8394f89` | off | 07 (7.5) |
| Evidence-conditioned margin and obstacle memory (`enable_evidence_margin`, `evidence_*`, `enable_obstacle_memory`, `memory_*`) | `5aa81df`, `9884c4e` | off | 07 §3.6 |
| Self-shadow barrier (`ssb_*` in both YAMLs) | `ba68077` | off | 05, 08 |
| QP-thread FIFO switch (`qp_thread_fifo_prio`) | (key added by the time of `ba68077`, `git log -S`) | **0 (off)** | 02 |
| Static-scene hold and surface-velocity estimator (`static_scene.py`, `surface_velocity.py`) | `2402e58` | not wired (F-0-3) | 15 |
| `cbf_param_overrides` launch hatch | (described by the guide §15.10.7, hashed equal) | empty | 03, 12 |
| Simulation: `wander` law, QP-rate gate per condition, mesh sampling, isolation arms, run freezing | `277d446`, `12e135f`, `4db4af2`, `9884c4e`, `bf20c5c` | — | 12 |

### E.5 Configuration and launch defaults

- **No configuration value the guide prints has changed** (0 of 263 + 102 + … compared keys). The
  guide's `d_safe` statements already use 0.10 m and record the 1 November change from 0.15
  (guide L1470, L2889, L5556). The baseline agrees: `params.d_safe: 0.1`, `d_safe_default: 0.15`
  (the second is dead configuration, F-1-14). (Verified)
- **Launch defaults are unchanged**: the guide's digests of `launch_defaults.yaml`,
  `torque_control_stack.launch.py`, `minimal.launch.py` and `velocity_cbf_control_stack.launch.py`
  equal the baseline (E11). The guide's statement that "the torque launch enables several CBF
  features whose raw YAML value is false" agrees with F-1-11. (Verified)
- The guide prints configuration **file values**. The value a running node uses is the **installed**
  file (F-1-10, F-6-3, F-7-4), which at the time of this study belongs to another branch. The guide
  never mentions this route. (Verified, ch. 14)

### E.6 The guide's own findings table (§13.1) at the baseline

Status: **holds** (still true at the baseline), **superseded** (a later commit changed it),
**not re-checked** (no Stage 0–7 reading covers it; a lead only).

| Guide §13.1 row (short) | Status at `ba68077` | Our finding / chapter |
|---|---|---|
| Rigid-offset derivative and six-point interpolation corrected in the main path | holds (corrections present) | ch. 04 (Verified, 126/126 checks) |
| Python dynamics velocity torque `nle − g` | holds | ch. 09 |
| Barrier is not the smooth distance the row differentiates | holds | ch. 07 §2, F-2-8 |
| HOCBF omits normal and obstacle-acceleration drift | holds by default; κ optional (E-5) | ch. 07 (7.5) |
| State envelope can lose to slew continuity | **superseded** by default (E-4) | ch. 08 §2.4 |
| Ordinary failed QP first drops barriers | **superseded** by default (E-3) | ch. 08 §5.2, F-4-4 |
| Accepted inaccurate / clipped iterate not residual-gated | holds | F-4-10, ch. 08 §5.2 |
| Invalid numeric inputs are not rejected at ingress (shape-only check of `qddot_nom`) | not re-checked | — |
| No first perception message also gates internal barriers | holds | **F-4-12** (P0) |
| Empty scenes and absent geometry are not verified free space | holds: the empty-frame fault exists only with `iso_enabled` | ch. 08 §5.1 row 5, ch. 11 §6.4 |
| Phase governor omits derivative rescaling | holds | **F-3-3** |
| Geometry frozen between rebuilds | holds | ch. 08 §1, F-1-16 |
| Point-speed rows depend on accepted obstacle rows | not re-checked | ch. 07 §4 (`spd_pts`) |
| Soft constraints allow physical violations ("six shared finite slacks") | holds, now **seven** families (E-1) | **F-4-1, F-4-2** |
| Negative barrier floor weakens recovery | holds | ch. 07 (7.11) |
| Limited self-collision coverage | holds | ch. 08 (8.10) |
| Singularity row can disappear near flat minima | holds (not quantified) | ch. 08 |
| Raw tracker velocity bypasses denoising | holds | ch. 07 (7.14), F-3-13 |
| Kalman covariance is not a coverage guarantee | holds | ch. 05 §7 |
| Velocity diagnostic assigned before the median | not re-checked | — |
| `find_sim_root` searches `franka_sim` | holds | **F-0-10** |
| A shipped-configuration test contradicts the shipped configuration | **holds** (statically, E7) | **F-7-7** (new) |
| Association gate no longer sized to the coast | holds | Q-2-2 |
| Go-around steers off rejected geometry; tangent to one row only | not re-checked as a finding (ch. 06 §5 reads `go_around_step`) | — |
| Approach-gate diagnostic covers one of two margins | not re-checked | — |
| The covariance margin is priced against closing speed (`margin_gate_on_approach`) | holds as a description: w_gate = smoothstep(v_o/0.15) on h_unc and h_lat | ch. 07 §3.6 L329 |
| Recovery quintic does not end at rest | **holds**, worse than stated | **F-7-1** |
| Older torque orientation error sign | holds | **F-5-6** |
| Runtime feedback changes the QP acceleration | holds | ch. 09, F-4-9 |
| Converter saturation log overstates downstream clipping | holds | **F-4-6, F-4-7, F-7-6** |
| Independent torque / acceleration ages | holds | ch. 09 §4 |
| Velocity post-filtering invalidates the CBF guarantee | holds | **F-5-3** |
| Velocity executor has no watchdog | holds | **F-5-7** |
| OSCBF upper-bound coefficient and missing α₁ḣ | α₁ḣ holds (**F-5-4**); upper-bound coefficient not re-checked | F-5-4 |
| OSCBF obstacle QoS mismatch | holds | **F-1-6** |
| `CBFTorqueController` setpoint bypasses the safe acceleration | holds | **F-4-8** |
| ISO mode inconsistent with defaults | holds | **F-5-9**, F-5-10 |
| Stop-reset feedback can sustain the fault | holds | **F-5-17** |
| Capture-timestamp fallback does not reject old data | not re-checked | — |
| Logging/visualisation are not synchronised metrology | holds | F-5-21, F-5-23 |
| Frame fallback is permissive | holds | **F-2-6** |
| Rectifier map cache omits R | not re-checked | — |
| `iso_constants_measure.py` broken paths | not re-checked (read at interface level) | ch. 11 |
| Perception display switches are not control switches | not re-checked | — |
| Simulation and converter use different inertia | holds | **F-4-9** |
| Emulated perception bypasses the estimator ablations | holds | **F-6-8** |
| Simulation logger targets a deleted API | **superseded** (E-9) | — |
| Simulation limit monitor is passive | holds | ch. 12 §6 |
| Start-up timers are not readiness evidence | holds | ch. 14 §8 |
| Calibration node reads private `self._parameters`; the self-reference test fails | code holds (E9); test outcome not re-run | **F-7-9** (new) |
| `motion_source:=none` undocumented, does not gate MoveIt | not re-checked | F-1-5 (related) |
| `fr3_control.yaml joint_limits` effort column 500 N·m | holds (E8) | **F-1-17** |
| The two ablation arms ran at different QP rates | holds for that recorded batch; the per-cell QP-rate gate was added later (`12e135f`) | F-6-4, F-6-1 |
| Two ablated terms already off in the baseline | holds (`enable_velocity_feedforward`, `enable_sensor_range_uncertainty` false, L1743, L2392) | ch. 07 |
| The new parameter route into the filter has no test | not re-checked | — |

**Count:** the guide table has 57 rows; E.6 has 54 (the three kinematics/dynamics rows are one, the two
go-around rows are one). 40 hold, 3 superseded, 11 not re-checked. Of those that hold, 1 was not yet
in our log (F-7-7), and 1 is new as a code fact (F-7-9). The guide anticipated F-7-1, F-4-12, F-3-3,
F-4-1/F-4-2, F-4-8 and F-5-4 independently, which raises the confidence in those findings.

### E.7 Incorrect or unsafe assumptions to avoid when reading the guide

1. **"Six slack families", "13 variables".** Wrong at the baseline (E-1).
2. **"A failed QP continues toward the target without barriers".** No longer the default (E-3).
   The opposite hazard now applies: the brake is open-loop in q̇ and slew-limited (ch. 08 §5.2,
   F-4-5 for the stale-state variant).
3. **"The state box can lose to the slew window".** Not with the shipped flag (E-4).
4. **"The hashes identify the current tree".** They identify dated dirty trees (E.1); 19 files moved.
5. **The guide's file values are what runs.** Only if the install matches the source (F-7-4).
6. **The guide's numeric evidence (§15.9–15.11) is reproducible.** Its scripts and JSON live in
   untracked `analysis/` directories and are not in this repository (E.2). Unverified.

### E.8 What Part E did not do

- The guide's §2–§5 (kinematics, calibration, depth geometry, tracking), §11 (alternatives), §12.1–
  12.6 and §14 (worked example) were not compared equation by equation. Their subject is covered by
  chapters 04, 05, 10, 13 from the baseline, so nothing in the refactor depends on the guide. A
  line-by-line audit of those sections would only measure the guide's quality.
- The 11 "not re-checked" rows of E.6 are leads, recorded here, not findings.
- No test was run (`pytest` needs approval): F-7-7's failure is derived from the assertion and the
  shipped YAML, not observed.

### E.9 Consequences for the refactor

- The guide must not be used as the reference for any change. The reference is this documentation
  at the baseline. The guide's §13.1 rows that **hold** are useful as an independent second opinion.
- Any later edit of the guide should start from E.3 (outdated statements) and E.4 (missing
  mechanisms). That is a documentation task, outside the read-only phase.
