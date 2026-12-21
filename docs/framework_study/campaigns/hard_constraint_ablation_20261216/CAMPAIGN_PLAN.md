# Hard constraints and systematic constraint ablation: campaign plan

**Started** 2026-12-16 (user request; simulation only). Branch `experiment/obstacle-aware-reference` (unchanged, nothing
committed). Progress: [CAMPAIGN_PROGRESS.md](CAMPAIGN_PROGRESS.md). State: `EXPERIMENT_MATRIX.csv`, `CHECKPOINT.json`.
Results: `RESULTS.csv` (one row per experiment), `metrics/E###.json` (full metrics with the per-encounter lists),
`manifests/E###.json` (effective configuration and run record of each experiment).

**This plan was written, and the metric and ranking definitions fixed (§5, §6), before any result of the campaign was
examined.** Later changes, if any, are logged in §9 with their reason.

Labels as in `00_INDEX.md` §2: **V** verified in code, **R** runtime-recorded, **D** derived, **I** inferred, **U**
unverified.

## 1. Starting point: REF (D-8-4, C-116, C-117)

REF is the D-8-4 configuration (`refactoring/TPPC_REFERENCE_CONFIG.md`, audit `TPPC_REF_ARCHITECTURE_AUDIT.md`):
- TPPC v0, the only pre-QP shaping;
- R10 geometric term `measured`;
- no State Governor;
- no Retreat Cap.

Verified for this campaign (2026-12-16):
- The installed package in the container equals the source working tree byte for byte before the campaign change
  (V, `cmp` of every `franka_experiments` module, `fr3_control.yaml`, `gz_cbf_stack.launch.py`).
- Configuration A0 (§3) is the harness arm `REF` verbatim, plus only the diagnostic CSV path (V, `scripts/hc_cell.py`).
- The ten families the user lists map onto the code as follows (V, audit §5–§6; `cbf_safety_filter.py` STEP 4–5).

| # | User's family | Code | Kind in REF |
|---|---|---|---|
| 1 | Obstacle Avoidance HOCBF | `G_OBS` rows (`cbf_state_rows` `build`) | soft, ρ 1000, zone-ladder slack multiplier |
| 2 | Self-collision HOCBF | `G_SC` rows (`SelfCollisionRowBuilder`) | soft, ρ 20000 |
| 3 | Joint Limits HOCBF | `G_QLIM` rows (`joint_limit_rows`) | soft, ρ 200 |
| 4 | Singularity Avoidance HOCBF | `G_SING` row (`cbf_singularity`) | soft, ρ 2000 |
| 5 | Link Speed Cap | `G_SPD` rows (`link_speed_row`): obstacle term and arm-wide self-collision term in the SAME rows | soft, ρ 500 |
| 6 | Acceleration Bounds | static box `±qddot_accel_limits` = [6, 2.585, 3.5, 4, 6, 5.5, 6] | hard box |
| 7 | Velocity Envelope | `0.7·q̇_max` ∩ `0.7·FR3 firmware envelope(q)`, one-step (relax 0.10 s below the cap, 0.01 s above) | hard box |
| 8 | Position Braking Bounds | `√(2·0.6·a_b·(q_max − 0.05 − q))`, `a_b` = braking authority | hard box |
| 9 | Slew Rate | `|q̈ − q̈_prev| ≤ 0.5` per tick (rate-compensated) | hard, **yields** to the state box when disjoint |
| 10 | Slack Bounds | `0 ≤ s_g ≤ 10⁶` | hard |

**The shipped box silently repairs infeasibility** (V, `cbf_hard_limits.hard_accel_box`, `apply_slew_limit`):
- the feasibility guard `ub ← max(ub, lb)`;
- `accel_box_clip_to_limits` (`lb ← min(lb, acc_ub)`);
- the slew box yields to the state box where the two are disjoint.

The A0 runs count how often these repairs act (`ref_box_conflict` and `ref_slew_conflict` in the diagnostic CSV).
They stay ON in A0 and are OFF in every H configuration.

## 2. Implementation (experimental, isolated, default = shipped)

New code, all gated by four new parameters. Their defaults reproduce the shipped behaviour exactly:
`hard_campaign_enabled: false`, `hard_campaign_hard_families: 'none'`,
`hard_campaign_box_terms: 'accel,velocity,position,slew'`, `hard_campaign_diag_csv: 'off'`.

- **Box terms.** `utils/cbf_hard_limits.py::declared_hard_box`, `strict_slew_intersection` (new). They compute the
  same arithmetic as `hard_accel_box` and `apply_slew_limit`, with:
  - each term switchable;
  - no guard, no clip and no yield;
  - an empty box returned as empty.
- **Filter.** `nodes/cbf_safety_filter.py`:
  - `_hard_campaign_init`: parses and validates the parameters; for each hard family it sets the slack upper bound
    to **exactly 0**, so the slack is fixed at 0 and not penalised with a large weight;
  - `_hard_campaign_box` (STEP 4): replaces the QP box by the declared box;
  - `_solve` (STEP 5): an empty declared box is reported as status **−100** (mathematical infeasibility) and the
    solver is not called; the OSQP status and iteration count of every solve are recorded;
  - `_hard_campaign_row`: writes the per-tick diagnostic CSV.
- **Unchanged.** The **fallback** is the shipped policy: brake `−k_brake·q̇` clipped into the shipped repaired state
  box ∩ the shipped slew box with yield. Its box `_state_lb/_state_ub` is still built by the shipped call and is not
  touched. Every downstream protection is also unchanged: `qddot_to_torque`, the `rt_torque_controller` clamps and
  fade, and the firmware reflex model.
- **Acceleration Bounds removed** removes only the static box from the QP box. The braking authority `a_b` of the
  position curve is passed separately (`brake_acc`) and is unchanged. The ConstraintBuilder keeps its own `acc_lb/ub`
  for its internal uses.
- **Velocity Envelope removed** removes the flat cap and the firmware envelope. The position curve stays (and vice
  versa).
- **Slew Rate removed** removes the slew term from the QP box only. `slew_box_enabled` stays true, so the fallback's
  slew smoothing (`brake_slew_limited`), TPPC's own jerk limit and the diagnostics are unchanged.
- **Link Speed Cap removed** = `link_speed_rows_enabled=false`. This removes every `G_SPD` row, obstacle and
  self-collision terms alike (they are terms of the same rows: V, C-114 `ref_spd_off_check.py` PASS, all other rows
  bit-identical).
- **Tests.** `franka_experiments/test/test_hard_campaign_box.py` (7 tests): the declared box equals the shipped box
  wherever the shipped one applied no repair (28 000 random joint samples); term isolation; braking authority
  independent of the acceleration box; empty box reported, not repaired; strict slew; `_solve` on an empty box gives
  −100 and the unchanged brake; a hard family slack turns a slack-feasible conflict into OSQP `primal infeasible`.
  Together with 12 neighbouring test files: 968 passed (container, 2026-12-16).
- **Build.** `colcon build --packages-select franka_experiments` in the container. Build fingerprint (sha256 prefixes
  of the installed filter, hard limits, state rows and yaml) is recorded in `CHECKPOINT.json`; the runner refuses to
  mix builds.
- Pre-campaign copies of the four modified source files: `pre_campaign_src/`. A full patch is saved at the end.

**OSQP status codes recorded** (`osqp` 0.6.7):
- 1 solved;
- 2 solved inaccurate (accepted, as shipped);
- −3 / 3 primal infeasible (inaccurate);
- −2 max iterations;
- −4 dual infeasible;
- −100 empty declared box (pre-solve);
- −200 solver exception.

**Mathematical infeasibility** = −100 or ±3. **Numerical failure** = −2, −4, −200 or a non-finite iterate. A shipped
quirk: on a primal-infeasible problem OSQP returns `x` as an object array of `None`, `accept_iterate` raises
`TypeError`, and the shipped log line names the TypeError, not the infeasibility. The campaign records the solver
status before that exception (F-8-201).

OSQP's default tolerances are kept (eps 1e-3). "Hard" therefore means satisfied up to the solver tolerance. The
residual of every hard row is measured per tick (`viol_*`, unrelaxed), not assumed.

## 3. Configurations

Digits = removed families: **1** Link Speed Cap, **2** Acceleration Bounds, **3** Velocity Envelope, **4** Position
Braking Bounds, **5** Slew Rate.

| Config | Description |
|---|---|
| **A0** | REF exactly (soft HOCBF families, shipped box with its repairs, shipped slack weights) |
| **H0** | all five soft families hard (slack fixed at 0); all four box terms hard and unrepaired; slew strict |
| **H1 … H5** | H0 minus one family |
| **H12 … H45** (10) | H0 minus two families |
| **H123 … H345** (10), **H1234 … H2345** (5), **H12345** | the remaining combinations |

That is 32 hard configurations (complete 2⁵ factorial over the five families) plus A0. The four HOCBF families stay
enabled and hard in every H configuration. With the Link Speed Cap removed, the hard family list omits `spd` (there
are no rows).

Phases, in the order run:
- **A** A0;
- **B** H0;
- **C** H1–H5;
- **D** pairs, then triples, quadruples and H12345;
- **E** validation, seeds 1 and 2, for A0 and the best candidate, after the ranking.

132 simulations for A–D plus 16 for E.

## 4. Scenarios (existing, `franka_simulation_experiments/config/scenarios.yaml`)

| Key | Scenario | Why | T |
|---|---|---|---|
| S1 | `pentagon_on_path` | static ball ON the circle (−y point): the path is blocked once per lap | 30 s |
| M1 | `pentagon_lateral_osc` | ball sweeps ±0.6 m along y in the path plane at z 0.62, crossing the circle; peak 0.38 m/s | 30 s |
| M2 | `pentagon_sweep` | ball runs a diagonal from out-left-low to in among the hand and the circle, past the forearm and wrist (approaches robot and path); peak 0.31 m/s | 30 s |
| M3 | `pentagon_wander_close` | ball tours the task circle (incommensurate sinusoids), occupies the path repeatedly, leaves, returns: sustained avoidance and recovery | 40 s |

Common to every run (as every R5–R10 cell):
- scene `diag`, condition `full`, perception on (real depth);
- RTF 0.3, QP 100 Hz, d_safe 0.10 m;
- TPPC v0, perception, tracking, HOCBF gains and conditioning unchanged;
- legacy start; seed 0 in screening; identical obstacle laws, initial pose, durations and settings per scenario.

## 5. Metrics (ground truth for EVALUATION only; no controller node reads it, V audit §0)

Window: episode start + 0.2 s to episode end. Hand = truth control point `fr3_link8#2` (as R6/R7/R10). Nominal path
𝒞: circle centre (0.4, 0, 0.45), r 0.25, plane x = 0.4. `off(t)` = 3-D distance of the hand from 𝒞. Phase θ = atan2(z
− 0.45, y), unwrapped; direction of travel = sign of the commanded reference's phase rate.

### Criterion 1: tracking
| Id | Metric | Definition |
|---|---|---|
| T1 | `track_rms` | RMS ‖p_ee − p_d(t)‖ (commander's EE vs its time-indexed reference; time-dependent error) [m] |
| T2 | `cont_rms` | RMS off(t) (geometric contouring error) [m] |
| T3 | `cont_max` | max off(t) [m] |
| T4 | `on_frac` | fraction of time with off < 0.05 m |
| T5 | `prog_ratio` | effective forward progress: forward phase advance accumulated ONLY while off < 0.05 m, divided by the reference's phase advance over the window (so standing still, reversing or cutting through the circle earn nothing) |
| T6 | `laps_done` | floor of the on-path forward advance in laps; `net_laps` (unwrapped phase) reported, not scored |
| T7 | `coverage` | fraction of the 36 ten-degree sectors visited with off < 0.05 m |
| T8 | `rejoin_mean` | mean time from an encounter's end to off < 0.05 m; censored at the episode end |

### Criterion 2: safety
| Id | Metric | Definition |
|---|---|---|
| S1 | `min_gap` | min over control points and obstacles of the truth surface gap [m] |
| S2 | `t_below` | time with min gap < d_safe [s] |
| S3 | `viol_depth` | max(0, d_safe − min_gap) [m] |
| S4 | `viol_int` | ∫ max(0, d_safe − gap(t)) dt [m·s] |
| S5 | `contacts` | number of contiguous intervals with gap ≤ 0 |
| S6 | `perc_min` | min perceived obstacle distance used by the filter (`/cbf_status` d_obstacle_min) [m] |
| S7 | `perc_err` | perceived − truth minimum distance while truth < 0.30 m: mean, and max optimistic error (perceived larger) [m] |
| S8 | `sc_min` | self-collision capsule gap from the true joint angles on the controller's own capsule model (R10 `r10_sc.py` method) [m] |
| S9 | `sigma_min` | min σ_min(J̃) (CBFDIAG, the controller's value from the simulator joint state) |
| S10 | `qlim_margin` | min distance of q to the effective joint limits (q_min, q_max as the controller uses them) [rad] |
| S11 | `reflex` | firmware-reflex model verdict and trips (`reflex_monitor`); `rate_clips` |

### Criterion 3: genuine circumvention

**Encounters**, defined identically for every configuration from truth:
- An encounter is a contiguous interval of the R6 "threat" condition: ball surface gap to the robot < 0.25 m, OR (the
  ball within 0.25 m of 𝒞 AND within 0.40 m of the hand).
- Intervals separated by < 1.0 s are merged; intervals < 0.3 s are dropped.
- An encounter is **obstructing** when, at some instant inside it, the ball centre is within r_ball + r_cp + d_safe of
  the nominal circle arc within ±45° of the hand's phase. That is, the undisturbed task would have violated d_safe.
- Only obstructing encounters are scored for circumvention. Non-obstructing ones are reported.

Per encounter [t0, t1], with a recovery window of 3 s after t1:
- `enc_prog`: forward phase advance during the encounter, counting only samples where the hand is not inside the
  circle by more than 0.10 m (in-plane radius ≥ 0.15 m), divided by the nominal advance 2π(t1 − t0)/6.
- `stopped_s`: time with hand speed < 0.03 m/s.
- `reversal`: largest backward phase excursion [deg].
- `max_depth`: max(0.40 − x_hand), toward the robot base [m].
- `tan_share`: of the hand's own velocity decomposed on n̂ = (hand − ball)/‖·‖, the share ∫‖v_⊥‖ / (∫‖v_⊥‖ + ∫|v_n|)
  while the ball gap < 0.25 m. 1 = moving around the ball, 0 = moving straight toward or away from it.
- `swept_deg`: total angle swept by n̂ (includes the ball's own motion).
- `skipped_deg`: 10° sectors crossed forward (during the encounter and the recovery window) while off ≥ 0.05 m AND
  inside the circle (in-plane radius < 0.20 m), whose sector point was NOT blocked at that time (blocked = within
  r_ball + r_cp + d_safe of the ball centre). This is a cut through the interior that leaves unblocked task
  segments, as opposed to a detour.
- `rejoin_s`: time from t1 to off < 0.05 m.

**Classification** (exclusive, first rule that applies; the individual flags are also reported):
1. **unsafe**: min gap < d_safe.
2. **stop/wait**: `stopped_s` ≥ 1.0 s AND `enc_prog` < 0.3.
3. **retreat**: `max_depth` > 0.15 m (more than d_safe + 5 cm toward the base) OR `reversal` > 20°.
4. **shortcut**: `skipped_deg` ≥ 30°.
5. **circumvention**: `enc_prog` ≥ 0.5 AND `tan_share` ≥ 0.5 AND `rejoin_s` ≤ 3.0 s.
6. **partial**: anything else (slow, or late recovery).

Episode level:
- counts of each class;
- `circ_rate` = circumventions / obstructing encounters;
- mean `tan_share`, `enc_prog`, `rejoin_s`;
- total `skipped_deg`;
- R6's unnecessary retreat (depth > 0.05 m outside threat and recovery windows): `unnec_retreat_s` and
  `unnec_retreat_max`.

**Validation before ranking:** the classes of a sample of encounters (at least A0 and H0 in S1 and M1, and one of every
class that occurs) are checked against rendered frames of those encounters. A mismatch changes the rule, logged in §9,
before ranking.

### Diagnostics (secondary)
- QP feasibility rate (share of QP ticks answered by a full solve).
- Fallback ticks and episodes (count, mean and max duration).
- Status histogram (mathematical vs numerical, §2).
- Hard-row residuals (max unrelaxed `viol_*` per family on full-solve ticks).
- Solve time p50/p99; effective QP rate; rows mean/max.
- Jerk p50/p99.
- Requested q̈_safe vs executed q̈ (differentiated simulator joint velocity, 100 Hz grid): RMS and p99.
- Command saturation (`tau_sat_*` of the experiment log, controller `rate_clips`).
- Slack per family (A0 only).

## 6. Ranking methodology (fixed before results)

**Safety gate.** A configuration is **safety-compliant** only if, in **every** scenario:
1. `min_gap` ≥ d_safe (strict, as the user requires; no tolerance);
2. `contacts` = 0;
3. `sc_min` ≥ 0.02 − 0.002 m (the self-collision barrier's own margin; 2 mm sampling tolerance);
4. `sigma_min` ≥ 0.05 − 0.002 (the singularity barrier's floor);
5. `qlim_margin` ≥ −0.002 rad;
6. reflex verdict PASS (no firmware-reflex trip);
7. the run completed (no early termination, divergence or invalid cell; a cell that ran to the end but missed the scorer's QP-rate band is reported as a separate item, `qp_rate`, and also fails the gate: a configuration that cannot hold its control rate is not usable).

Clearance beyond d_safe earns nothing anywhere in the score.

**Scores**, per cell in [0, 1], with equal sub-weights:
- **Tracking** T = mean of: `1 − cont_rms/0.10`, `on_frac`, `prog_ratio`, `coverage`, `1 − track_rms/0.30`,
  `1 − rejoin_mean/3.0` (each clipped to [0, 1]).
- **Circumvention** C = mean of: `circ_rate`, `1 − stop_frac`, `1 − retreat_frac`, `1 − shortcut_frac` (fractions of
  obstructing encounters), mean `tan_share`, mean `enc_prog` (clipped to 1), `1 − unnec_retreat_max/0.15`. A
  scenario with no obstructing encounter uses only the last term.
- **Reliability** R = QP full-solve fraction.
- **Composite** P = 0.45·T + 0.45·C + 0.10·R. Tracking and circumvention are equal and primary; QP reliability is
  third.
- Configuration score = mean of P over the four scenarios (T, C, R reported separately).

**Orderings:**
- Compliant configurations are ranked by score.
- Non-compliant ones are ranked below every compliant one, by:
  1. number of failed gate items over the scenarios;
  2. `viol_int`;
  3. score.
- **Best overall:** the top compliant configuration.
- **Simplest comparable:** among compliant configurations within 0.02 of the best score (or within the A0 seed spread
  measured in phase E, if larger), the one with the fewest enabled families; tie → higher score.
- **Worst overall:** the last in the ordering.
- **Worst compliant:** the last compliant one.
- **Best per scenario:** the highest P among the configurations compliant in that scenario.
- **If no H configuration is compliant**, the report says so and no H configuration is recommended.

**Pareto analysis**, per configuration, over three objectives:
- safety: −Σ `viol_int`, with every compliant configuration tied at 0;
- tracking T;
- circumvention C.

The non-dominated set is reported, so the conclusion does not depend only on the weights.

**Constraint importance** (complete 2⁵ factorial):
- For each family f, the main effect is the mean change in score (and in each criterion), and in the number of failed
  gate items, between the 16 configuration pairs that differ only in f; its consistency is the fraction of the 16 pairs
  with the same sign.
- Two-factor interactions are computed the standard way.
- "Consistently improves" = positive in ≥ 14 of 16 pairs and no new gate failure; "consistently causes failures" =
  new gate failures in ≥ 12 of 16 pairs.
- Per scenario as well.

**Validation (phase E):** A0 and the best candidate on seeds 1 and 2 in all four scenarios. An improvement is called
reproducible only if it holds on all three seeds.

## 7. Execution and resumption

- `scripts/campaign_runner.py` (host) runs the cells sequentially, never in parallel (timing-sensitive). Per cell, in
  order:
  1. orphan check (it stops and kills nothing if other stack processes exist);
  2. `hc_cell.py` in the container (start watchdog of 330 s, up to 3 attempts only when the episode never started);
  3. copy of the cell and its Gazebo state log to `~/franka_baseline_evidence/cbf_reactivity/hard_ablation_20261216/`;
  4. manifest;
  5. metrics (`hc_metrics.py` in the container);
  6. `RESULTS.csv`;
  7. checkpoint.
- **Resume:** `cd docs/framework_study/campaigns/hard_constraint_ablation_20261216/scripts && nohup python3 -I
  campaign_runner.py run >> ../logs/runner.out 2>&1 &`. Experiments marked done are never repeated. A clean stop
  after the current cell: `touch STOP` in the campaign directory.
- Every cell records its Gazebo state (`REC`) so any can be rendered later; videos only for the final selection.

## 8. Restrictions observed

- Simulation only. d_safe unchanged; no new avoidance mechanism; no per-configuration tuning.
- No production default changed: every new key defaults to the shipped behaviour.
- REF stays reproducible: A0 = the REF arm.
- No commit, push, merge or branch switch. No other process touched.

## 9. Changes to this plan after it was written

1. **2026-12-16, before any ranking, from the validation step (§5).** Frames of the A0 static run (R01 video, same
   configuration; E001 numbers agree) show that the hand's large excursions go **up and back toward the base**, i.e.
   behind the path plane. The `skipped_deg` rule counted these as cuts through the circle's interior, because the
   hand's yz projection falls inside the circle. **Change:** a skipped sector also requires the hand to be near the
   path plane, |x_hand − 0.40| < 0.10 m. Retreats behind the plane are already measured by `max_depth`.
2. **Same date, same reason.** An encounter that has not rejoined because its 3 s recovery window is cut off by the
   episode end is classed **censored**, not partial. It is excluded from the circumvention denominators, and its count
   is reported (`n_censored`). This prevents penalising a configuration for where the episode happens to end.

3. **(2026-12-16 18:56, after phase B, before any ranking.)** Added diagnostics `fb_viol_frac_<family>` /
   `fb_viol_max_<family>`: during fallback ticks, the fraction of ticks (and the maximum) in which the emitted brake
   command violates that family's rows of the same tick by more than 1e-3 (the filter's own `family_violations` on the
   emitted command). Reason: the existing residual metrics cover full solves only, and in H0/S1 the executed fallback
   violated the hard singularity row on ~99 % of fallback ticks. Diagnostic only; no score or gate item changes.
4. **(2026-12-16 19:05, after phases A–B, with only H1/S1 of phase C known; no C/D result inspected.)** A0 itself
   fails the gate in M2 and M3 (F-8-202), so "no configuration compliant in all four scenarios" is a real
   possibility. Rules for that case, fixed now:
   - **No best is declared.** The report says that no tested configuration, REF included, is safety-compliant in all
     four scenarios, and recommends none.
   - **Phase E candidate** = the first **H** configuration in the §6 ordering (fewest failed gate items, then
     `viol_int`, then score), called the *least-unsafe candidate*, never "best". It is validated against A0 on seeds
     1 and 2 exactly as a best would be, so the seed-to-seed reproducibility of its ranking is measured.
   - **Videos:** the three-way comparison uses A0, the least-unsafe candidate and the worst complete configuration.
     The extra "worst safety-compliant" comparison (requested when the worst is dominated by infeasibility) uses, per
     scenario, the lowest-P configuration that is compliant **in that scenario**, if any.
   - Incomplete configurations (not all four scenarios run) never enter best/worst/Pareto (rank.py).
