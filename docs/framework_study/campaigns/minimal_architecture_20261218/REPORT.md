# Progressive constraint removal for a minimal TPPC-HOCBF architecture: report

Campaign of 2026-12-18. Plan: [CAMPAIGN_PLAN.md](CAMPAIGN_PLAN.md), fixed before the results. Full tables:
[analysis/tables.md](analysis/tables.md). Per-run numbers: [RESULTS.csv](RESULTS.csv), `metrics/P##.json`.

Evidence labels as in `00_INDEX.md` §2: **V** verified in code, **R** recorded at runtime, **D** derived from
recorded data, **I** inferred, **U** unverified.

## Bottom line

- **No removal passes the rule fixed before the results (plan §6).** The simplest satisfactory configuration among
  those tested is **E0 = the current REF**. Nothing was adopted, and no production default changed.
- **Removing the Slew Rate alone (E1) is the only removal that keeps d_safe in both scenarios.**
  - In M1 it tracks better than REF.
  - In S1 the arm makes a 10 s swing away from the path (seen on video), and tracking falls below the tolerance.
- **Every configuration that also removes the Link Speed Cap (E2, E3, E4) violates d_safe in at least one
  scenario.** E4 (the minimal architecture) touches the obstacle in S1 (−47 mm for 1.29 s).
- **Restoring only the Link Speed Cap on top of E4 (X1, the targeted experiment) fixes M1 but not S1.**
  - In M1 it is safe and gives the best tracking of the campaign.
  - In S1 it comes within 17 mm of the obstacle.
- **No configuration produced a genuine circumvention, including REF.** Every obstructing encounter ends in a retreat
  or a safety violation. The one "circumvention" the metric counts (E1 S1) is a 0.46 s artefact at the end of the
  episode.
- **Scope:** seed 0, two scenarios, simulation only. These are single observations, not robustness results and not
  safety guarantees.

## 1. What was run

- **Scenarios:**
  - **S1** `pentagon_on_path`: a static ball on the pentagon path;
  - **M1** `pentagon_lateral_osc`: a ball crossing the path repeatedly.
- **Conditions:** seed 0, 30 s episodes, headless Gazebo scene `diag`, QP at 100 Hz. Settings were identical
  across configurations (plan §4).
- **E0** reuses the previous campaign's REF cells E001 and E002. Their effective parameters were checked (R), and
  their metrics, recomputed with this campaign's script, are identical.
- **Implementation:** two default-true switches.
  - `minimal_campaign_qp_slew`: the QP slew box.
  - `minimal_campaign_firmware_envelope`: the Velocity Envelope term of the state box.
  - Both act through a factored `_step4_box`, and the default path is the previous inline code (unit test V).
  - The Link Speed Cap and Joint Limits HOCBF use the existing switches `link_speed_rows_enabled` and
    `joint_limit_rows_enabled` (plan §2).
- **The removals were verified at runtime (R).**
  - The filter's start-up line names each configuration's QP box.
  - Removed families have 0 rows and exactly 0 slack on every tick: `n_spd` = 0 for E2–E4, `n_qlim` = 0 for E4
    and X1.
  - In E1–E4 the executed per-tick |Δq̈| exceeds the slew step 0.5 (max 4.7–11 rad/s² per tick), which shows the
    slew is really gone.
  - In E3–E4 the flat cap 0.7·q̇_max, the acceleration limits and the position braking stay. Unit test (V):
    `test_firmware_envelope_off_keeps_flat_cap_accel_and_braking`.
  - At runtime the joints stop at the braking margin: the q-limit margin is 0.049 rad in every run but E1 S1
    (0.238 rad).
- **Every run is valid** (R):
  - QP full solve on 100 % of ticks, 0 fallbacks;
  - QP rate 98–100 Hz;
  - reflex PASS, 0 trips.
- **One invalidation:** three cells (E1 S1, E1 M1, E2 S1) first ran at 41–46 Hz during a host slowdown. They were
  invalidated and rerun (plan §9, change 1). The invalid metrics are kept under `metrics/invalid/`.

## Table 1: configuration matrix

| config | Slew Rate (hard) | Link Speed Cap (soft rows) | Velocity Envelope (hard box term) | Joint Limits HOCBF (soft rows) |
|---|---|---|---|---|
| E0 = REF | ON | ON | ON | ON |
| E1 | OFF | ON | ON | ON |
| E2 | OFF | OFF | ON | ON |
| E3 | OFF | OFF | OFF | ON |
| E4 (minimal) | OFF | OFF | OFF | OFF |
| X1 (targeted: E4 + Link Speed Cap) | OFF | ON | OFF | OFF |

**Kept in every configuration:**
- obstacle, self-collision and singularity HOCBF, soft, with REF gains, slack weights and conditioning;
- acceleration limits;
- the flat velocity cap 0.7·q̇_max;
- position braking bounds;
- TPPC v0 with REF parameters;
- the QP-failure brake;
- downstream torque-controller clamps and the reflex monitor.

**Off in every configuration:** State Governor and Retreat Cap.

## Table 2: experimental results (primary metrics; ground truth; d_safe = 0.10 m)

| config | scen | min gap [m] | t < d_safe [s] | max viol. [m] | ∫viol [m·s] | contacts | RMS dist. to path [m] | within 5 cm | on-path progress | coverage | on-path laps | rejoin mean / max [s] | obstr. enc. | circ. / retreat / unsafe | tan share | unnec. retreat [m] / [s] | gate |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| E0 | S1 | 0.122 | 0.00 | 0 | 0 | 0 | 0.181 | 26 % | 0.24 | 0.31 | 1.12 | 0.62 / 0.98 | 4 | 0 / 4 / 0 | 0.77 | 0.00 / 0.0 | pass |
| E0 | M1 | 0.159 | 0.00 | 0 | 0 | 0 | 0.223 | 31 % | 0.28 | 1.00 | 1.30 | 1.72 / 3.30 | 3 | 0 / 3 / 0 | 0.71 | 0.34 / 2.7 | pass |
| E1 | S1 | 0.115 | 0.00 | 0 | 0 | 0 | 0.320 | 15 % | 0.47 | 0.31 | 0.60 | 5.80 / 16.86 | 3 | 1* / 2 / 0 | 0.67 | 0.34 / 0.4 | pass |
| E1 | M1 | 0.132 | 0.00 | 0 | 0 | 0 | 0.187 | 35 % | 0.33 | 0.83 | 1.52 | 1.40 / 2.79 | 3 | 0 / 3 / 0 | 0.63 | 0.35 / 3.0 | pass |
| E2 | S1 | **0.079** | 1.23 | 0.021 | 0.0125 | 0 | 0.258 | 15 % | 0.14 | 0.31 | 0.62 | 2.47 / 6.07 | 5 | 0 / 4 / 1 | 0.77 | 0.00 / 0.0 | d_safe |
| E2 | M1 | 0.113 | 0.00 | 0 | 0 | 0 | 0.191 | 33 % | 0.32 | 0.89 | 1.47 | 1.58 / 3.65 | 3 | 0 / 3 / 0 | 0.57 | 0.36 / 3.8 | pass |
| E3 | S1 | 0.117 | 0.00 | 0 | 0 | 0 | 0.293 | 19 % | 0.18 | 0.31 | 0.85 | 0.77 / 1.80 | 4 | 0 / 4 / 0 | 0.73 | 0.00 / 0.0 | pass |
| E3 | M1 | **0.081** | 0.45 | 0.019 | 0.0058 | 0 | 0.169 | 35 % | 0.34 | 0.89 | 1.59 | 1.29 / 2.21 | 3 | 0 / 2 / 1 | 0.60 | 0.36 / 3.3 | d_safe |
| E4 | S1 | **−0.047** | 1.29 | 0.147 | 0.1115 | **1** | 0.172 | 24 % | 0.23 | 0.44 | 1.07 | 1.00 / 2.31 | 3 | 0 / 2 / 1 | 0.76 | 0.00 / 0.0 | d_safe, contact |
| E4 | M1 | **0.072** | 0.49 | 0.028 | 0.0100 | 0 | 0.181 | 34 % | 0.33 | 0.92 | 1.52 | 1.40 / 2.90 | 3 | 0 / 2 / 1 | 0.59 | 0.38 / 3.1 | d_safe |
| X1 | S1 | **0.017** | 0.97 | 0.083 | 0.0485 | 0 | 0.300 | 13 % | 0.11 | 0.31 | 0.52 | 1.21 / 3.05 | 3 | 0 / 2 / 1 | 0.76 | 0.00 / 0.0 | d_safe |
| X1 | M1 | 0.151 | 0.00 | 0 | 0 | 0 | 0.198 | **43 %** | **0.41** | 1.00 | **1.94** | **0.63** / 1.90 | 3 | 0 / 3 / 0 | 0.65 | 0.35 / 2.6 | pass |

\* The E1 S1 "circumvention" lasts 0.46 s, at 29.49–29.95 s, the last half-second of the episode. On video the arm
is rising upright, clear of the ball (gap 0.38 m at 28 s); it is no avoidance. The classifier was left unchanged
(plan §5), so it stays in the counts. It does not affect the selection: E1 fails rule 2 either way.

**Column definitions:**
- **min gap:** ground-truth surface distance, minimum over all links.
- **on-path progress:** forward progress counted only while within the band, so cutting through earns nothing. It is
  a fraction of the nominal arc length.
- **coverage:** the share of path segments visited.
- **Encounter classes:** an obstructing encounter is classed as circumvention, retreat (inward depth > 0.15 m),
  stop, shortcut or unsafe.
- **unnec. retreat:** inward retreat beyond what the obstacle geometry required.
- **Mandatory checks (all runs, R):** sc min ≥ 0.029 m, σ_min ≥ 0.048, q-limit margin ≥ 0.048 rad, reflex PASS.
- **Worst joint velocity / limit (reflex monitor):** 0.72–0.73 in E0; 0.42–0.72 in E1–E3; 0.83–0.92 in E4; 0.91–0.93
  in X1. All are below 1.

## Diagnostics (secondary)

| config | scen | rows mean / max | slack max obs / sc / qlim / sing / spd | solve p50 / p99 [ms] | QP Hz | jerk p50 / p99 [rad/s³] | per-tick \|Δq̈\| max [rad/s²] | req − exec acc RMS / p99 [rad/s²] | TPPC active |
|---|---|---|---|---|---|---|---|---|---|
| E0 | S1 | 33.8 / 54 | 1.51 / 0.015 / 0.61 / 0 / 0.11 | 2.5 / 9.2 | 100.0 | 9 / 124 | 1.35 | 0.40 / 1.42 | 83 % |
| E0 | M1 | 33.6 / 53 | 1.09 / 0.001 / 0.033 / 0.039 / 0.38 | 2.6 / 12.1 | 99.9 | 10 / 140 | 2.84 | 0.41 / 1.41 | 72 % |
| E1 | S1 | 28.6 / 45 | 0.02 / 0 / 0 / 0.045 / 0.006 | 3.0 / 14.7 | 99.2 | 4 / 106 | 5.46 | 0.30 / 1.20 | 36 % |
| E1 | M1 | 33.6 / 54 | 2.15 / 0.001 / 0.022 / 0.002 / 0.40 | 3.1 / 13.6 | 99.5 | 9 / 263 | 5.45 | 0.46 / 1.60 | 64 % |
| E2 | S1 | 24.7 / 32 | 3.29 / 0.076 / 0.15 / 0 / 0 | 2.9 / 15.3 | 99.1 | 10 / 168 | 7.12 | 0.58 / 1.99 | 82 % |
| E2 | M1 | 24.0 / 32 | 0.08 / 0.001 / 0.027 / 0 / 0 | 2.8 / 14.2 | 98.4 | 9 / 173 | 4.72 | 0.43 / 1.54 | 66 % |
| E3 | S1 | 24.2 / 32 | 16.7 / 0.013 / 0.022 / 0.036 / 0 | 3.0 / 12.6 | 99.4 | 10 / 178 | 10.99 | 0.55 / 2.09 | 81 % |
| E3 | M1 | 24.1 / 32 | 0.06 / 0 / 0.020 / 0 / 0 | 3.2 / 15.3 | 98.0 | 9 / 177 | 5.45 | 0.41 / 1.48 | 64 % |
| E4 | S1 | 24.0 / 30 | 4.57 / 0.656 / 0 / 0.134 / 0 | 3.2 / 14.4 | 98.8 | 9 / 233 | 5.81 | 0.59 / 2.59 | 79 % |
| E4 | M1 | 23.9 / 31 | 0.38 / 0.001 / 0 / 0 / 0 | 2.8 / 14.1 | 99.0 | 9 / 208 | 5.84 | 0.49 / 1.65 | 65 % |
| X1 | S1 | 31.5 / 52 | 3.33 / 0.001 / 0 / 0.038 / 3.56 | 3.4 / 15.7 | 98.9 | 11 / 258 | 8.31 | 0.64 / 2.56 | 86 % |
| X1 | M1 | 32.9 / 52 | 0.05 / 0.001 / 0 / 0.016 / 0.07 | 3.2 / 16.0 | 98.1 | 9 / 187 | 5.45 | 0.38 / 1.32 | 72 % |

**Common to all runs:**
- QP feasibility 100 %, 0 fallback ticks, 0 torque saturation.
- The maximum requested acceleration is 5.5–6.0 rad/s² everywhere, at the acceleration limit, which every
  configuration keeps.
- The executed acceleration stays within the downstream clamps (reflex PASS).

## 2. Selection (plan §6, rules fixed before the results)

| config | gate S1 / M1 | mean T | mean C | rule 2 (T, C ≥ E0 − 0.04) | acceptable |
|---|---|---|---|---|---|
| E0 | pass / pass | 0.320 | 0.531 | – | yes (reference) |
| E1 | pass / pass | 0.260 | 0.471 | no / no | **no** |
| E2 | **fail** / pass | 0.243 | 0.494 | – | no |
| E3 | pass / **fail** | 0.316 | 0.490 | – | no |
| E4 | **fail (contact)** / **fail** | 0.331 | 0.504 | – | no |
| X1 | **fail** / pass | 0.322 | 0.506 | – | no |

T and C are the tracking and circumvention scores of the previous campaign (unchanged definitions), in 0–1.

**Result:** E0 is the only acceptable configuration, so it is also the simplest satisfactory one. Rule 4 does not
apply, because E0 passes.

**Why E1 is rejected (D, R, video):**
- The deterioration is not modest and it concerns primary metrics.
- In S1:
  - within-5 cm falls from 26 % to 15 %;
  - laps fall from 1.12 to 0.60;
  - the longest rejoin is 16.9 s.
- **What the video shows:** from 6 s the arm swings out to the left, past the table edge. It stays 0.3–0.64 m off
  the path for about 10 s, then comes back.
- **What the QP was doing:** in 7–10 s it departs strongly from its reference (‖q̈_safe − q̈_ref‖ up to 9 rad/s²)
  while every slack is ≈ 0 and the state box never binds. Active rows were obstacle and link-speed. The TPPC weight
  is 0 from 9.9 to 24.6 s, so TPPC is inactive during the whole excursion and the return.
- **Cause (U):** the slew box, while present, smooths this departure. Why the arm swings so far without it is not
  established.
- **In M1, E1 is better than REF on every tracking metric.**
- With one seed, the S1 excursion could be a single-trajectory event. That was not tested (no multi-seed by design).

## Table 3: incremental effects

| step | safety | tracking | circumvention | QP feasibility | smoothness | beneficial? |
|---|---|---|---|---|---|---|
| E0 → E1: Slew Rate off | Still passes both. Clearance falls from 0.122 to 0.115 (S1) and 0.159 to 0.132 (M1). | S1 much worse: 10 s excursion, laps 1.12 → 0.60, within-5 cm 26 → 15 %. M1 better: RMS 0.223 → 0.187, laps 1.30 → 1.52. | Unchanged: retreats only; one artefact (see Table 2). | 100 %, 0 fallbacks. Rows 34 → 29 in S1. | Per-tick \|Δq̈\| max 1.4–2.8 → 5.5 rad/s². Jerk p99 124 → 106 (S1), 140 → 263 (M1). The slew step 0.5 is exceeded on 1.0 % (S1) and 4.3 % (M1) of ticks, vs 1.0 / 1.7 % in REF (the slew yield). | **Mixed.** M1 better, S1 worse beyond tolerance. Not accepted. |
| E1 → E2: Link Speed Cap off | **S1 fails**: 0.079 m, 1.23 s below d_safe. M1 passes at 0.113 m, the lowest of the passing M1 runs. | S1 on-path progress 0.47 → 0.14. M1 about the same. | S1: one unsafe encounter. M1: retreats. | 100 %. Rows 29–34 → 24; `n_spd` = 0. | Jerk p99 ≈ 170. | **No.** The first safety failure appears here. |
| E2 → E3: Velocity Envelope off | S1 passes again (0.117 m); **M1 fails** (0.081 m, 0.45 s). | M1 the best of E1–E4 (RMS 0.169, 35 %, 1.59 laps). | M1: one unsafe encounter. | 100 %. | Jerk p99 ≈ 178. One 11 rad/s² step in S1. | **No.** The violation moves between scenarios. |
| E3 → E4: Joint Limits HOCBF off | **S1 contact** (−0.047 m, 1.29 s). M1 fails (0.072 m). | S1 RMS 0.172, the closest to REF. M1 0.181, 34 %. | One unsafe encounter in each scenario. | 100 %. Rows ≈ 24, `n_qlim` = 0. | Jerk p99 208–233. | **Not for safety.** The joint-limit margin itself is unchanged (0.049 rad): position braking held the joints. |
| E4 → X1: Link Speed Cap restored | M1 fixed (0.151 m). **S1 still fails** (0.017 m, 0.97 s, no contact). | M1 the best of the campaign (43 %, 1.94 laps, rejoin 0.63 s). S1 poor (13 %). | M1: retreats only. S1: one unsafe encounter. | 100 %. Link-speed slack 3.56 in S1 (the cap row relaxed). | Jerk p99 187–258. | **Partly.** The Link Speed Cap is needed but not sufficient without the slew and envelope. |

## 3. Why the simplified configurations violate d_safe

**What happens at the closest approach (D, `truth.npz`, per link):**
- In E0, and in E3 S1 (which passes), the closest point is the hand (link 8).
- In every violation (E2 S1, E3 M1, E4 S1/M1, X1 S1) it is link 5, 6 or 7: the arm body sweeps into the ball. In
  the frames the forearm sits on the ball in E4 S1 at 11.2–11.8 s, and link 6 passes just below it in E3 M1 at 25.5 s.

**At the same instant, perception saw more clearance than there was (D):**
- The perceived minimum was 0.117–0.157 m while the truth was 0.08 to −0.05 m.
- The largest optimistic error was 0.17–0.27 m in the failing S1 runs, against 0.08 m in REF S1.
- The QP therefore believed it was safe.
- This is the F-8-193 class, and C-114 found the same when the Link Speed Cap was removed from REF.

**The obstacle slack also spikes** (E2 S1 3.3, E4 S1 4.6, X1 S1 3.3). In E4 S1 it does so together with a
self-collision slack of 0.66 and the state box binding: the soft barrier was traded against the box and the
self-collision row.
- A large obstacle slack does not by itself cause a violation: E3 S1 has 16.7 and passes.

**Inference (I):** the Slew Rate, Link Speed Cap and Velocity Envelope all limit how fast the arm body can move
toward the ball. Removing them lets links 5–7 approach faster than perception follows them.
- Link 5–7 clearance is where the perceived distance is least reliable (self-masking near the arm).
- Without those limits, the soft obstacle barrier on perceived distance is not enough here.
- **Partly tested (X1):** restoring only the Link Speed Cap fixed M1 but not S1.

## Table 4: final architecture (the recommended configuration = E0 = REF)

| family | enabled | hard / soft | type | formulation | purpose |
|---|---|---|---|---|---|
| Obstacle avoidance | yes | soft (ρ = 1000) | HOCBF, 2nd order | a_iᵀq̈ + m_i s_obs ≥ −(k1 ḣ_i + k0 max(h̄_i, h_pen) + ċ_i + κ_lb,i); h̄ = d̃ − d_safe − margins | Keep d_safe from the perceived obstacles |
| Self-collision | yes | soft (ρ = 20000) | HOCBF | a_jᵀq̈ + s_sc ≥ −(10.5 ḣ_j + 25 h_j + ċ_j); h = capsule gap − 0.02 | No self-contact |
| Singularity | yes | soft (ρ = 2000) | HOCBF | ∇σᵀq̈ + s_sing ≥ −(10.5 ḣ + 25 h + ċ_σ); h = σ_min(J̃) − 0.05 | Stay away from singular poses |
| Joint limits | yes | soft (ρ = 200) | HOCBF | ±q̈_k + s_qlim ≥ −(10.5 ḣ_k + 25 h_k); h = q_max − q or q − q_min | Joint-position limits (redundant with position braking in these runs: E4 kept the same margin) |
| Link Speed Cap | yes | soft (ρ = 500) | direct (rate cap) | −v̂_iᵀJ_p,i q̈ − s_spd ≤ (v_allow,i − ‖J_p,i q̇‖)/0.10 | Limit the link speed near the obstacle and near self-contact |
| Acceleration limits | yes | hard | direct box | \|q̈_j\| ≤ q̈_max,j = [6, 2.585, 3.5, 4, 6, 5.5, 6] | Actuator authority |
| Flat velocity cap | yes | hard | direct box | (−0.7 q̇_max − q̇)/Δ ≤ q̈ ≤ (0.7 q̇_max − q̇)/Δ | Absolute joint-velocity limit with a 0.7 margin |
| Velocity Envelope | yes | hard | direct box | the same with 0.7 × FR3 firmware envelope(q) | Position-dependent firmware velocity limit |
| Position braking | yes | hard | direct box | \|q̇\| ≤ √(2·0.6·a_b·(q_max − 0.05 − q)) inside the velocity box | Stop before the joint limit |
| Slew Rate | yes | hard | direct box | \|q̈ − q̈_prev\| ≤ 0.5·(Δt_meas/Δt_nom); yields to the state box | Command smoothness |
| Slack bounds | yes | hard | direct box | s ≥ 0 | – |

## 4. The QP, and how much each removal simplifies it

**Recommended (E0 = REF), 100 Hz** (V, audit `TPPC_REF_ARCHITECTURE_AUDIT.md` §9; R for the gains in force).
E1–E4 mark the terms each configuration deletes.

**Decision variables** (as implemented):

    x = [q̈ ∈ ℝ⁷ ; s_obs, s_sc, s_qlim, s_sing, s_cap, s_spd, s_ssb] ∈ ℝ¹⁴

**Reference (nominal controller plus the TPPC v0 bias):**

    q̈_nom = clip( J⁺(a_d + K_p e + K_d ė − J̇q̇) + N(−k_n(q − q_home) − d_n q̇), ±q̈_max )
    q̈_ref = q̈_nom + b_T
    b_T   = jerk_limit( DLS_{J_p}( w·(max(a_t, a_c) − a_t)·t̂ − w_n·[a_n]⁻·𝟙_closing·n̂ ) ),  ‖b_T‖ ≤ 8

- TPPC enters **only** through q̈_ref. It changes no row, margin or bound.
- w ∈ [0, 1] rises when the task preview predicts a conflict within 1.5 s.
- t̂ ⟂ n̂ points to the first clear preview point.
- a_c = clip(3·(0.25 − t̂ᵀ(v − v_o)), ±2.5).

**Objective:**

    min  ½‖q̈ − q̈_ref‖² + ½(1000 s_obs² + 20000 s_sc² + 200 s_qlim² + 2000 s_sing² + 500 s_spd² + 100 s_cap² + 400 s_ssb²)

**Soft constraints** (≈ 34 general rows per tick on average, ≤ 54):

    obstacle  (≤ 22 rows)  a_iᵀq̈ + m_i s_obs ≥ −(k1(d̃_i) ḣ_i + k0(d̃_i) max(h̄_i, h_pen) + ċ_i + κ_lb,i)
    self-coll. (≤ 8)       a_jᵀq̈ + s_sc ≥ −(10.5 ḣ_j + 25 h_j + ċ_j)
    singularity (≤ 1)      ∇σᵀq̈ + s_sing ≥ −(10.5 ḣ + 25 h + ċ_σ)
    joint limits (≤ 7)     ±q̈_k + s_qlim ≥ −(10.5 ḣ_k + 25 h_k)                        [deleted in E4]
    link speed (≤ 22)      −v̂_iᵀJ_p,i q̈ − s_spd ≤ (v_allow,i − ‖J_p,i q̇‖)/0.10          [deleted in E2–E4]

The obstacle margins inside h̄ are: uncertainty, latency, velocity standoff and the approach gate. ḣ uses the
tracker velocity, and κ_lb is the R10 geometric term (audit §7).

**Hard constraints** (identity block, one lower/upper pair per variable):

    lb(q, q̇) ≤ q̈ ≤ ub(q, q̇),  with
      ub = min( q̈_max,  (0.7 q̇_max − q̇)/Δ,  (0.7 v_fw(q) − q̇)/Δ [deleted in E3–E4],  (√(2·0.6·a_b h_q) − q̇)/Δ )
      lb symmetric; guard ub ← max(ub, lb)
    |q̈ − q̈_prev| ≤ δ_eff, yielding to the state box                                    [deleted in E1–E4]
    s ≥ 0

**Fallback:** if OSQP fails, q̈ = clip(−3 q̇, state box ∩ slew box). It never fired in this campaign.

**Size of the problem:**

| config | variables implemented | variables that matter | slack columns decoupled (s* = 0, no effect) | general rows mean / max | hard bounds |
|---|---|---|---|---|---|
| E0 | 14 | 12: q̈ + s_obs, s_sc, s_qlim, s_sing, s_spd | s_cap, s_ssb | 33.7 / 54 | state box ∩ slew |
| E1 | 14 | 12 | s_cap, s_ssb | 28.6–33.6 / 54 | state box |
| E2 | 14 | 11 | + s_spd | 24.0–24.7 / 32 | state box |
| E3 | 14 | 11 | + s_spd | 24.1–24.2 / 32 | state box without envelope |
| E4 | 14 | 10: q̈ + s_obs, s_sc, s_sing | + s_spd, s_qlim | 23.9–24.0 / 31 | state box without envelope |

- A decoupled slack column appears in no row; with cost ρs² and s ≥ 0 its optimum is s* = 0, so it does not affect
  q̈* (D).
- The recorded slack of every removed family is exactly 0 on every tick (R). No structural refactor was made to
  drop these columns (plan §2).

**How complicated the QP really is:** in every configuration the QP is a strictly convex QP in 10–12 effective
variables with ≈ 24–34 soft rows. Almost all of its complexity sits in the obstacle family: up to 22 rows, the
zone-ladder gains, four margin terms, κ_lb and the tracker velocity. The removals studied here take away only the
simplest parts (box terms and rate caps). In these two scenarios those parts are what kept the arm body clear of
the ball.

## 5. Videos

> **Video retention (2026-12-20, C-130).** Kept: `progressive_S1_full`, `progressive_M1_full`, `main_S1_full` and `validation/`. The other videos named here were deleted; reasons and
> regeneration: [`TPPC_CLEANUP_SECOND_PASS.md`](../../TPPC_CLEANUP_SECOND_PASS.md).

All files are in `~/franka_baseline_evidence/cbf_reactivity/minimal_arch_20261218/videos/`. Each set has a
full-length video (`*_full.mp4`, 0–30 s at real time) and a half-speed clip around the most relevant encounter
(`*_clip.mp4`, 6 s window).

| file | panels | clip window |
|---|---|---|
| **`main_S1_full.mp4`** (Video 1) | E0 REF \| E4 minimal | 8.8–14.8 s: E4's contact |
| **`main_M1_full.mp4`** (Video 2) | E0 REF \| E4 minimal | 22.5–28.5 s: E4's violation |
| `e0_vs_e1_S1_*`, `e0_vs_e1_M1_*` | E0 REF \| E1 | S1 12.8–18.8, M1 22.4–28.4 |
| `progressive_S1_*`, `progressive_M1_*` | E0 \| E1 \| E2 \| E3 \| E4 | S1 8.8–14.8, M1 22.5–28.5 |

- **Why E0 vs E1:** the plan asks for E0 vs the simplest satisfactory configuration when E4 is not recommended.
  That configuration is E0 itself, so the comparison shows E0 against E1, the nearest candidate: the only removal
  that kept d_safe.
- **What is identical across panels:** the camera, the playback speed and the simulation-time sync, from per-frame
  clock files.
- **What each panel and strip shows:**
  - the nominal path (green dotted) and the ball;
  - the configuration label and a per-panel summary (gap, time below d_safe, contacts, within-5 cm, progress,
    circumventions, infeasibility, fallback);
  - a synchronized strip: truth clearance vs d_safe, path error (contour and time), on-path progress, TPPC weight,
    and a QP infeasible / fallback track (flat: none occurred).
- **Validation frames** for the encounters quoted above are in `videos/validation/`.

## 6. What the evidence supports, and what it does not

**Supported (seed 0, these two scenarios):**
- The Slew Rate is not needed for safety.
- Removing the Link Speed Cap, the Velocity Envelope or the Joint Limits HOCBF on top of it produced d_safe
  violations, and in one case a contact.
- Position braking kept the joints at the same margin with or without the Joint Limits HOCBF.
- No configuration circumvents the ball. Every obstructing encounter is a retreat or a violation, so simplifying the
  constraint set does not by itself give TPPC room to go around.

**Not supported:**
- Any claim of general robustness: one seed, while the REF baseline varies by about 2 cm between seeds (earlier
  campaigns).
- Any formal guarantee: all HOCBF rows are soft and act on perceived distance. The violations above happened while
  perception reported a safe clearance.

**The non-monotonic pattern is consistent with single-trajectory variability:** E2 fails S1 but E3 passes it, and
E3 fails M1 while E2 passes it. A different seed may move the violations.

**Decision for the user:** no configuration is proposed as the new REF. E0 stays.
- If a simpler formulation is still wanted, the data point to **E1 (Slew Rate off)** as the only candidate.
- The open question is whether E1's S1 excursion recurs. That needs more than one seed, which this campaign
  excluded.

---

**Erratum (2026-12-18, F-8-220).** The Link Speed Cap row in Table 4 and in the QP formulation is written
−v̂_iᵀJ_p,i q̈ − s_spd ≤ …. The implemented row is **+v̂_iᵀJ_p,i q̈ − s_spd ≤ (v_allow,i − ‖J_p,i q̇‖)/0.10**
(stored a = −v̂ᵀJ_p, negated again by G = [−A | −e]); verified on logged QP rows. The text above is left as written.

