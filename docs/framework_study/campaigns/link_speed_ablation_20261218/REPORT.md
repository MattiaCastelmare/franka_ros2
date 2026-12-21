# Isolated Link Speed Cap ablation: REF vs REF_NO_LINK_SPEED

**Campaign:** `link_speed_ablation_20261218` (2026-12-18). The plan, interpretation rules and decision table were
fixed before the runs (`CAMPAIGN_PLAN.md`).

**Scope:** simulation, seed 0, scenarios S1 `pentagon_on_path` and M1 `pentagon_lateral_osc`, two new runs.
- REF reuses E001 / E002 (as in the minimal-architecture campaign).
- No tuning, no replacement for the cap, no TPPC change, no production default changed, nothing committed.

**Labels** (`00_INDEX.md` §2): **V** verified, **D** derived, **I** inferred, **U** unverified, **R** runtime
(recorded). Two simulations on one seed support no claim of robustness and no safety guarantee.

## Summary

1. **Safety deteriorated on M1 (R).** Without the cap, L02 goes below d_safe once: minimum truth clearance
   **0.097 m** (2.9 mm deep, 0.22 s, encounter 3 at 25.7 s). Both REF runs of M1 keep d_safe (0.159 m and
   0.145 m). S1 is unchanged (0.123 m against 0.122 / 0.121 m). No contact, no reflex trip, no self-collision,
   singularity or joint-limit problem in any run.
2. **The violation is not where the cap would have acted (D/R).**
   - At the violation, the fastest control point moved at 0.31 m/s. The cap's allowance there would have been
     0.65 m/s, and the cap only emits a row above half the allowance (0.33 m/s). So the cap, if enabled, would
     have produced **no row** at that moment.
   - The perceived clearance was **2.3 cm optimistic** at the minimum (0.120 m perceived, 0.097 m true).
   - In the REF run (E002), the same encounter also had no cap rows.
   - So the violation comes from a different closed-loop trajectory plus a perception error, not from a locally
     missing cap row (I).
3. **Tracking: unchanged by the pre-set rule (R).** S1: on-path laps 0.95 against 1.12 / 1.25 (worse beyond the
   spread), the other two tracking metrics within it. M1: RMS path distance 0.168 m against 0.223 / 0.195 m (better
   beyond the spread), the other two within it. Neither scenario reaches "2 of 3 beyond the spread".
4. **Circumvention: no genuine circumvention with or without the cap (R, checked on video frames).** The arm still
   passes the static ball only by a base-side dive (22–31 cm without the cap, 22–33 cm with it). Retreat depth on
   M1 is lower without the cap (0.36 m against 0.46 / 0.37 m), but one M1 encounter becomes unsafe.
5. **TPPC interaction (D/R).**
   - On S1, without the cap TPPC's tangential velocity rises (v_t +0.22 against +0.17 m/s on TPPC-active ticks),
     the obstacle rows oppose TPPC on 11 % of valid ticks instead of 42 %, and the fastest control point reaches
     0.66 m/s instead of 0.36 m/s. Forward progress does **not** improve.
   - On M1, v_t is unchanged (+0.21 against +0.20 m/s). In REF the cap opposed TPPC on 11 % of valid ticks and
     **helped** it on average (+0.14 m/s² along t̂).
6. **Recommendation (decision table): safety deteriorated → temporarily retain the Link Speed Cap.** The evidence
   against the cap's removal is weak (one 2.9 mm violation, not at a moment the cap would have acted), but it repeats
   the earlier R10 ablation (F-8-193: 0.087 m, the same perception-error pattern). The rule decides, not the
   mechanism. REF is unchanged; the decision is the user's.

## 1. Effective configuration verification

| check | result | label |
|---|---|---|
| live `link_speed_rows_enabled` | REF (E001/E002) true; L01/L02 **false** | R: `cell_result.json` live probe and `live_param_dump.yaml` |
| every other compared live filter parameter | identical: 43 keys against E002 and 49 against P04 (the TPPC campaign's REF run on the current build); the only differences are the per-cell log paths | R |
| TPPC | `tppc_enabled` true; `tppc_*` parameters equal to the yaml (gain 3.0, speed 0.25, max_bias 8.0, …); start-up line "EXPERIMENT tppc v0: preview /NS_1/task_preview, r_o=0.05 m, engage=0.1 m, cut=0.1 m, commit=0.05 m, k=3, v=0.25 m/s" identical to E002's | R |
| slew | `slew_box_enabled` true, `slew_priority` hard, `slew_yields_to_state_box` true, `slew_rate_compensation` true, `minimal_campaign_qp_slew` true (unchanged) | R |
| other families | `joint_limit_rows_enabled`, `self_collision_rows_enabled`, `singularity_rows_enabled` true; box terms `accel,velocity,position,slew` | R |
| legacy mechanisms | `retreat_cap_enabled` false, `state_governor_enabled` false, `zone_task_fade_enabled` false; harness `sets` lateral_evasion / livelock_escape / outrun_evasion / enable_go_around = false, identical to E0 | R |
| no link-speed rows | diagnostic CSV: `n_spd` = 0 on all 3450 ticks of each L cell. Study log: no `G_SPD` row in 3492 (L01) / 3470 (L02) QP problems | V |
| slack decoupled and zero | `s_spd` column of G identically 0; x[s_spd] = 0 in every logged solution; `slack_spd` = 0 in the CSV | V |
| other families present | share of ticks with rows: obstacle 99.7 / 99.8 %, self-collision 66 / 76 %, joint limit 18 / 15 %, singularity 20 / 25 % (L01 / L02) | R |
| validity | QP 99.9 / 99.8 Hz (gate 97 Hz); both episodes complete; full solve 100 %, 0 fallback ticks | R |

**What the switch removes (V, code; `CAMPAIGN_PLAN.md` §1).** One row per accepted obstacle point, with allowance
min(obstacle term, self-collision term). So both the obstacle-related and the self-collision-related contributions
go, and nothing else. The `iso_*` row that also uses these points is off in REF.

**Sign convention (V, code + runtime; finding F-8-220).** The row in the QP is
**+v̂ᵀJ_p q̈ − s_spd ≤ (v_allow − ‖J_p q̇‖)/T**, T = 0.10 s, i.e. v̂ᵀJ_p(q̇ + T q̈) ≤ v_allow + T s_spd. Checked on
19 794 logged rows (G·q̇ > 0 always, slack column −1). The technical guide (8.18) has this sign. The
minimal-architecture report wrote −v̂ᵀJ_p q̈; that report now carries an erratum. No code was changed.

**What the cap actually limits in REF (R; F-8-221).** On every logged sample with cap rows (E001, E002, P02), the
binding allowance was the self-collision term d_sc/0.20 s (0.44–0.55 m/s), never the obstacle term. In REF the cap
is a speed limit set by the arm's own self-collision gap, applied to the links near the obstacle.

## 2. Static obstacle, S1 (Table 1)

- REF = R01 (E001). NO_LINK_SPEED = L01. REF repeat = P02 of `tppc_on_off_20261218` (same REF, current build).
- Spread = |REF repeat − REF|. A difference smaller than the spread is "unchanged".

| metric | REF (cap ON) | NO_LINK_SPEED (cap OFF) | OFF − ON | REF repeat | spread | beyond spread? |
|---|---|---|---|---|---|---|
| min truth clearance [m] | 0.122 | 0.123 | +0.001 | 0.121 | 0.001 | no |
| time below d_safe / violation / contacts | 0 / 0 / 0 | 0 / 0 / 0 | | 0 / 0 / 0 | | |
| min self-collision clearance [m] | 0.044 | 0.044 | 0 | 0.045 | 0.001 | no |
| min singular value | 0.091 | 0.096 | +0.005 | 0.046 | 0.045 | no |
| min joint-limit margin [rad] | 0.049 | 0.049 | 0 | 0.049 | | no |
| joint velocity, worst ratio to the limit | 0.72 | 0.72 | 0 | 0.71 | | no |
| reflex verdict / trips | PASS / 0 | PASS / 0 | | PASS / 0 | | |
| RMS distance to path [m] | 0.181 | 0.182 | +0.001 | 0.166 | 0.015 | no |
| max distance to path [m] | 0.327 | 0.331 | +0.004 | 0.352 | 0.024 | no |
| within 5 cm of path | 26.2 % | 23.4 % | −2.8 pts | 31.0 % | 4.8 pts | no |
| on-path forward progress | 0.236 | 0.203 | −0.033 | 0.268 | 0.032 | yes (worse) |
| coverage | 0.31 | 0.33 | +0.03 | 0.56 | 0.25 | no |
| on-path laps | 1.12 | 0.95 | −0.17 | 1.25 | 0.13 | yes (worse) |
| rejoin mean / max [s] | 0.62 / 0.98 | 0.62 / 1.08 | | 0.20 / 0.60 | 0.42 / 0.38 | no |
| max inward retreat in encounters [m] | 0.326 | 0.306 | −0.020 | 0.316 | 0.010 | yes (better) |
| unnecessary retreat | 0 | 0 | | 0 | | |
| encounters: circumvention / retreat / stop / shortcut / unsafe | 0/4/0/0/0 | 0/4/0/0/0 | | 0/3/0/0/0 | | |
| tangential share near obstacle | 0.77 | 0.79 | +0.03 | 0.71 | 0.06 | no |
| encounter progress | 0.48 | 0.52 | +0.04 | 0.40 | 0.08 | no |

## 3. Moving obstacle, M1 (Table 2)

REF = R02 (E002). NO_LINK_SPEED = L02. REF repeat = P04 (attempt P04r2, valid at 99.9 Hz).

| metric | REF (cap ON) | NO_LINK_SPEED (cap OFF) | OFF − ON | REF repeat | spread | beyond spread? |
|---|---|---|---|---|---|---|
| min truth clearance [m] | 0.159 | **0.097** | −0.062 | 0.145 | 0.014 | **yes (below d_safe)** |
| time below d_safe [s] | 0 | **0.22** | +0.22 | 0 | 0 | yes |
| max / integrated violation | 0 / 0 | **0.0029 m / 0.0004 m·s** | | 0 / 0 | | yes |
| contacts | 0 | 0 | 0 | 0 | | |
| min self-collision clearance [m] | 0.030 | 0.038 | +0.008 | 0.033 | 0.003 | yes (better) |
| min singular value | 0.051 | 0.081 | +0.030 | 0.087 | 0.036 | no |
| min joint-limit margin [rad] | 0.048 | 0.049 | +0.001 | 0.049 | | no |
| joint velocity, worst ratio to the limit | 0.73 | 0.66 | −0.07 | 0.64 | | no |
| reflex verdict / trips | PASS / 0 | PASS / 0 | | PASS / 0 | | |
| RMS distance to path [m] | 0.223 | 0.168 | −0.055 | 0.195 | 0.028 | yes (better) |
| max distance to path [m] | 0.559 | 0.372 | −0.186 | 0.413 | 0.146 | yes (better) |
| within 5 cm of path | 30.6 % | 36.0 % | +5.4 pts | 38.4 % | 7.9 pts | no |
| on-path forward progress | 0.275 | 0.352 | +0.077 | 0.373 | 0.098 | no |
| coverage | 1.00 | 0.86 | −0.14 | 1.00 | 0 | yes (worse) |
| on-path laps | 1.30 | 1.63 | +0.33 | 1.74 | 0.43 | no |
| rejoin mean / max [s] | 1.72 / 3.30 | 1.09 / 2.17 | | 0.96 / 1.47 | 0.76 / 1.83 | no |
| time-tracking RMS [m] | 0.310 | 0.232 | −0.078 | 0.260 | 0.050 | yes (better) |
| max inward retreat in encounters [m] | 0.458 | 0.359 | −0.099 | 0.371 | 0.087 | yes (better) |
| unnecessary retreat max / duration | 0.340 m / 2.71 s | 0.355 m / 3.15 s | | 0.366 m / 3.41 s | 0.026 / 0.70 | no |
| encounters: circumvention / retreat / stop / shortcut / unsafe | 0/3/0/0/0 | 0/2/0/0/**1** | | 0/3/0/0/0 | | |
| tangential share near obstacle | 0.71 | 0.61 | −0.10 | 0.66 | 0.05 | yes (worse) |
| encounter progress | 0.47 | 0.54 | +0.07 | 0.54 | 0.06 | yes (better) |

Several M1 "better" entries sit between REF's two runs or next to the repeat (P04): for RMS path distance, within
5 cm, progress and laps, L02 is within or close to the REF range {E002, P04}. The REF spread on M1 is large.

**The violation (L02, encounter 3; R/D).**

| t − t_min [s] | truth clearance [m] | perceived clearance [m] | fastest control point [m/s] | cap allowance (not enforced) [m/s] |
|---|---|---|---|---|
| −0.6 | 0.128 | 0.152 | 0.16 | 0.67 |
| −0.3 | 0.113 | 0.150 | 0.24 | 0.66 |
| −0.1 | 0.099 | 0.123 | 0.29 | 0.66 |
| 0 (25.71 s) | **0.097** | 0.120 | 0.31 | 0.65 |
| +0.1 | 0.100 | 0.112 | 0.30 | 0.65 |

- The cap emits a row only when the speed is at least 0.5 × allowance (`link_speed_activate_frac`), here ≥ 0.33 m/s.
  The speed stayed below that, so an enabled cap would have added **no row** here (D, from the code's activation rule
  and the logged speeds).
- The perceived clearance was 2.3–3.7 cm **optimistic** through the approach (R).
- In E002, the same encounter (minimum 0.162 m at 24.9 s) also had no cap rows (CBFDIAG `vlink` 0/0).
- Inferred (I): the violation follows from a different closed-loop history (the arm reached encounter 3 in a
  different configuration) combined with the perception error. The mechanism is not a missing cap row at the moment
  of the violation.

**Earlier evidence with the same switch (R, F-8-193, C-114).** The R10 ablation REF_NO_SPEED (cell S01, the C-113
REF with the State Governor still on, a moving scenario, seed 0) also violated d_safe once: 0.087 m for 0.355 s.
- The same pattern: the perceived clearance was 3–4 cm optimistic at the violation, and the cap would not have
  bound at those speeds.
- So two independent removals of the cap, under two REF versions, each produced one violation, while the REF runs
  kept d_safe in those scenarios.
- Neither shows a local mechanism. Together they are a weak but repeated signal that the cap's indirect effect on
  the closed loop (keeping the arm slower and in other configurations) keeps it out of situations where the
  perception error matters (I).

## 4. Qualitative comparison of obstacle avoidance (Table 3)

Per-encounter geometry from ground truth (`enc_geometry.py`), checked on video frames.

| scenario | REF (cap ON) | NO_LINK_SPEED (cap OFF) |
|---|---|---|
| S1 | Passes the ball in all 4 encounters, always by a **base-side dive** of 22–33 cm, cutting a chord (min radius 3–6 cm) and leaving 176–201° of unblocked path per pass. Classifier: 4 × retreat. | **The same strategy**: passes in all 4, base side, dive 22–31 cm, chords (min radius 3–7 cm), 177–183° unblocked arc skipped in encounters 2–3. Classifier: 4 × retreat. Frames (encounter 2, 15.5–19.5 s): the hand comes down from above, folds beside the ball on the base side, then swings back up onto the path: the same motion as REF. |
| M1 | Encounters 1–2: drops 36 / 46 cm toward the base without passing; encounter 3: base-side pass, 23 cm dip. 3 × retreat. | Encounter 1: 36 cm drop, chord, no pass. Encounter 2: base-side pass with a 29 cm dive. Encounter 3: stays near the path (18 cm dip) and the ball comes within **0.097 m** (unsafe). Frames (encounter 3, 24.0–27.0 s): REF lifts the hand **over** the ball (hand above it at 25.7–26.2 s). Without the cap the hand stays **below and beside** the ball and the forearm passes next to it at 25.5–25.7 s (the 0.097 m minimum), before the arm lifts away. Both rise off the path after the pass. |

**Does removing the cap allow genuine circumvention?** No (R). No encounter of either configuration is a
circumvention by the plan's criteria. The S1 strategy is unchanged. On M1 the arm retreats less deeply, and one
encounter becomes unsafe.

**Video patch (documented).** During the two L renders the mouse pointer rested over the Gazebo window, and a GUI
hover tooltip ("Type name: ign_gazebo_components…") was captured in the right panel for the whole video. In the
four main videos the tooltip box (1570–1900 × 186–246 px) is replaced by the same region of the left (REF) panel at
the same timestamp. Both panels use the identical camera, and that region shows only static wall and sky (left-panel
temporal std ≤ 1.9 grey levels at the 99.9th percentile). The unpatched originals are in `videos/unpatched/`. The
validation frame strips are unpatched.

## 5. Interaction between TPPC and the Link Speed Cap

Valid ticks: w ≥ 0.5 and |m_t(b)| ≥ 0.2 m/s² (TPPC campaign definition). REF per-tick values come from the
log-matched REF runs P02 (S1) and P04 (M1); E0 has no per-tick log.

| question | S1 | M1 | label |
|---|---|---|---|
| Is the cap active when TPPC requests tangential acceleration? | Cap rows present on 65 % (E001) / 54 % (P02) of TPPC-on ticks (w ≥ 0.5), but binding (slack > 1e-3) on only 6.2 % / 2.1 %. Active (dual > 0) on 3.5 % of valid ticks; on those it opposes t̂, cancelling against obstacle rows (near-degenerate pair, F-8-217). | Rows present on 75 % (E002) of TPPC-on ticks, binding on 27.6 %. Active on 16.9 % of valid ticks (P04), opposing on 10.7 %, but its mean contribution along t̂ is **+0.14 m/s²** (it helps on average). | R / D |
| Does removal increase tangential relative velocity? | **Yes, moderately:** v_t on TPPC-on ticks +0.22 vs +0.17 m/s (P02); per encounter 0.17–0.27 vs 0.14–0.19. Fastest control point max 0.66 vs 0.36 m/s (E001). | **No:** v_t +0.21 vs +0.20 m/s (P04). Fastest control point p99 0.55 vs 0.51 m/s. | R |
| Better forward task progress? | **No:** on-path progress 0.203 vs 0.236 / 0.268; laps 0.95 vs 1.12 / 1.25. | Within the REF range: 0.352 vs 0.275 / 0.373. | R |
| Does the obstacle HOCBF compensate? | It opposes TPPC **less**: opposing share on valid ticks 11 % (L01) vs 42 % (P02); TPPC's bias "survives" the QP on 97 % vs 84 % of valid ticks. | It is active **more**: on 95 % of valid ticks vs 74 %, opposing on 45 % vs 35 %; obstacle slack active 45 % of ticks vs 35 / 37 %. | D/R |
| Larger obstacle HOCBF slack? | Max 7.56 vs 1.50 / 3.44 (a short spike); active share 32 % vs 27 / 34 % (within). | Active share **higher** (45 % vs 35 / 37 %); max lower (0.70 vs 1.09 / 0.85). | R |
| Does the safety deterioration coincide with perception error or excessive link velocity? | – (no deterioration) | **Perception error, not link speed**: 2.3 cm optimistic at the minimum; speed 0.31 m/s, below the cap's activation threshold. | R/D |
| Local causal effect of TPPC (12 paired solves) | median 0.36 of m_t(b) (P02: 0.33) | median 0.22 (P04: 0.13) | D |

## 6. QP complexity and computational performance

| | S1 REF / repeat | S1 OFF | M1 REF / repeat | M1 OFF |
|---|---|---|---|---|
| QP inequality rows, mean / max | 33.8 / 54; 30.5 / 54 | **25.0 / 32** | 33.6 / 53; 33.7 / 54 | **24.0 / 32** |
| link-speed rows, mean | 8.8; 6.5 | 0 | 9.7; 9.7 | 0 |
| obstacle rows, mean | 21.7; 21.6 | 21.8 | 21.5; 21.4 | 21.5 |
| effective decision variables (q̈ plus slack columns referenced by a row), mean / max | – ; 9.7 / 12 | 9.1 / 10 | – ; 9.7 / 11 | 9.2 / 11 |
| allocated decision variables | 14 | 14 (s_spd decoupled, = 0) | 14 | 14 |
| solve time p50 / p99 [ms] | 2.46 / 9.15; 3.00 / 15.68 | 2.88 / 12.33 | 2.57 / 12.07; 3.08 / 15.05 | 2.96 / 11.97 |
| QP rate [Hz] | 100.0; 99.7 | 99.9 | 99.9; 99.9 | 99.8 |
| full solve / fallback | 100 % / 0 | 100 % / 0 | 100 % / 0 | 100 % / 0 |
| requested accel max / RMS [rad/s²] | 5.48 / 2.10; 6.00 / 2.50 | 6.00 / 2.46 | 6.00 / 2.46; 5.30 / 2.11 | 5.22 / 2.05 |
| requested − executed accel RMS / p99 | 0.40 / 1.42; 0.47 / 1.65 | 0.53 / 2.12 | 0.41 / 1.41; 0.41 / 1.43 | 0.42 / 1.63 |
| jerk p50 / p99 [rad/s³] | 9 / 124; 10 / 133 | 9 / 139 | 10 / 140; 9 / 147 | 9 / 133 |
| slew step p99 / max | 0.53 / 1.35; 0.55 / 2.02 | 0.55 / 2.95 | 0.55 / 2.84; 0.57 / 1.88 | 0.55 / 3.88 |
| controller torque-rate clips | 47; 140 | 90 | 108; 110 | 95 |

- Removing the cap removes about 9–10 rows on average and 22 at the peak. The rest of the QP is unchanged.
- Solve time does not drop measurably. The REF repeats, which carry the same per-tick log as L, solve at
  3.0 ms p50, and L at 2.9 ms. E0 (without the log) is faster than both.
- The cap's slack column stays allocated: the implemented QP keeps 14 variables, the minimal formulation would
  have 13.

## 7. Final recommendation

**Answers:**

1. **Does removing the Link Speed Cap compromise obstacle safety?** On this seed, **yes in M1, marginally**: one
   2.9 mm, 0.22 s violation of d_safe, with no contact (R). It is not explained by a cap row that was missing at
   that moment (D). Its likely cause is a different closed-loop trajectory plus a 2–4 cm optimistic perception error
   (I). S1 is unchanged.
2. **Does it improve trajectory tracking?** **No, by the pre-set rule.** S1 is slightly worse (laps −0.17, progress
   −0.03, beyond the spread). M1 is better on RMS path distance beyond the spread, but within the REF range on the
   other metrics (R).
3. **Does it improve genuine obstacle circumvention?** **No** (R, video-checked). The S1 strategy (base-side dive)
   is unchanged. On M1 no encounter becomes a circumvention, and one becomes unsafe.
4. **Does it reduce unnecessary retreat?** Not outside encounters: unnecessary retreat is 0 on S1 and the same on
   M1 (3.15 s against 2.71 / 3.41 s). Inside encounters the maximum dive is smaller on M1 (0.36 m against
   0.46 / 0.37 m) and on S1 (0.31 m against 0.33 / 0.32 m) (R).
5. **Does the Slew Rate provide sufficient command regularity?** **Yes, in these runs:** jerk p50 / p99 and slew step
   p99 are within the REF range. Requested-vs-executed error rises slightly on S1 (RMS 0.53 against 0.40 / 0.47). The
   largest single slew step rises (2.95 / 3.88 against at most 2.84), from the existing slew-yields-to-state-box
   events, which REF also has. No reflex trip, no joint-velocity issue (worst ratio ≤ 0.72) (R).
6. **Is there sufficient evidence to remove the cap from the experimental REF?** **Not under the pre-set decision
   table.** "Safety deteriorated" applies (L02 below d_safe where both REF runs stay above it), so the table says
   **temporarily retain** the cap. Caveats:
   - the deterioration is small;
   - the cap would not have acted at the moment of the violation;
   - the other evidence (tracking, circumvention) shows no benefit from removing it;
   - so the cap neither clearly helps nor clearly hurts. Its removal saves about 9 rows and one slack variable,
     with no measurable solve-time gain.
   - the same switch produced one violation in the earlier R10 ablation too (F-8-193), with the same
     perception-error pattern. That repetition is the strongest reason to keep the cap for now.

**Verified vs hypothesis:**
- Verified or recorded: configuration isolation (§1), all metrics (§2–§3, §6), the speed and allowance at the
  violation, and the perception error.
- Inferred, not shown: that the violation is a closed-loop divergence rather than a cap effect. Showing it would
  need more seeds, which this campaign excludes.

**REF is not changed.** The cap stays enabled in the experimental REF unless you decide otherwise.

## Files

> **Video retention (2026-12-20, C-130).** Kept: `main_S1_full`, `main_M1_full`, `main_M1_clip` and `validation/`. The other videos named here were deleted; reasons and
> regeneration: [`TPPC_CLEANUP_SECOND_PASS.md`](../../TPPC_CLEANUP_SECOND_PASS.md).

- `CAMPAIGN_PLAN.md`, `CAMPAIGN_PROGRESS.md`, `EXPERIMENT_MATRIX.csv`, `CHECKPOINT.json`.
- `metrics/` (R01, R02, L01, L02), `manifests/`, `analysis/compare.md` (full tables, `scripts/compare_ls.py`).
- Scripts in `scripts/` (copies of the TPPC campaign's, plus `vlink_series.py`, `compare_ls.py`, `ref_inter.py`).
- Evidence in `~/franka_baseline_evidence/cbf_reactivity/link_speed_20261218/`:
  - `videos/main_S1_full.mp4`, `videos/main_M1_full.mp4`: 30 s, REF (left) | NO_LINK_SPEED (right), 1×, sim-time
    synchronised, identical camera. The strip shows clearance vs d_safe, path error (contour and time), on-path
    progress, TPPC w, QP / fallback, and the fastest control point's speed with the cap allowance (dashed =
    enforced, REF; dotted = not enforced, reference only).
  - `videos/main_{S1,M1}_clip.mp4`: 6 s at 0.5× around the closest approach (S1 1.7–7.7 s, M1 22.7–28.7 s).
  - `videos/validation/`: frame strips; `videos/unpatched/`: the videos before the tooltip patch.
  - `analysis/`: per-tick decomposition (`L0*.npz`, `.json`), encounter geometry, link-speed series.
