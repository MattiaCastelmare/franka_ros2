# TPPC ON vs OFF: what TPPC v0 contributes to the frozen REF

**Campaign:** `tppc_on_off_20261218` (2026-12-18). The plan was fixed before the results (`CAMPAIGN_PLAN.md`; its
§9 lists the changes made after the start).

**Scope:** simulation, seed 0, two scenarios. No tuning and no redesign; no production default changed; nothing
committed.

**Labels** (`00_INDEX.md` §2): **V** verified, **D** derived, **I** inferred, **U** unverified, **R** runtime
(recorded). Everything here is one seed: no claim of robustness or of a safety guarantee.

> **Status: complete** (S1 and M1; M1 valid at the third attempt, plan §9 changes 1–2).

## 0. Summary

1. **Safety (R).**
   - S1: both arms keep d_safe with no contact. TPPC lowers the minimum truth clearance (0.142 → 0.121 m), and
     the E0 run gives 0.122 m.
   - M1: **B violates d_safe** (0.059 m, 0.41 s, 41 mm deep) and T does not (0.145 m; E0 0.159 m). B's violation
     coincides with a perception dropout: the perceived clearance read 0.29–0.34 m while the truth was 0.07–0.11 m.
     So the M1 safety difference is **not attributable to TPPC** on this evidence (I).
2. **Task preservation (R).**
   - S1: TPPC tracks **worse**, beyond the run-to-run spread: RMS path distance +64 %, within 5 cm 53 % → 31 %,
     on-path laps 1.78 → 1.25.
   - M1: **unchanged**; every tracking difference is within the spread.
3. **Avoidance strategy (R, checked on video frames and from ground truth).** Neither arm circumvents.
   - S1: the strategy is **qualitatively different**.
     - **B never gets past the ball.** In each of its 4 encounters it stops about 50° before it, drops 15 cm toward
       the base, cuts a chord through the circle (minimum radius 3 cm) and rejoins near 0°, skipping about 136° of
       unblocked path per lap.
     - **T (and E0) push the hand past the ball**, but by a deep dive on the **base side** (22–33 cm). T also makes
       failed **far-side** excursions (21–26 cm away from the base) that reverse.
   - M1: **no visible difference**. B and T are almost frame-identical in encounter 1 and follow the same
     base-side fold in encounter 2.
   - The existing classifier labels every encounter "retreat", except B's unsafe M1 encounter.
4. **The QP barely opposes TPPC; the nominal does (D/R).**
   - S1, on T's valid ticks: m_t(q̈_nom) = −1.08 m/s² (opposite to t̂ on 98 % of valid ticks); TPPC's bias +1.18 mostly cancels it,
     the reference ends at +0.10, and the QP changes it by only −0.11.
   - M1: the nominal opposes less (−0.28, 76 %); the reference ends at +0.31, and the QP removes −0.21. The bias
     "survives" on 69 % of valid ticks (S1 84 %).
5. **Local causal effect (D, 12 paired solves per scenario).** TPPC changes the QP output along t̂ by a median
   **0.34** (S1) and **0.13** (M1) of its intended m_t(b).
   - It is not mainly clipped. Without TPPC, the QP itself would already add a correction along +t̂ at these states
     (median ≈ 1.3 m/s² S1, 0.6 m/s² M1). TPPC largely **replaces** that correction instead of adding to it.
6. **Prediction (R/D).** TPPC engages 3–5 s before the closest approach, on the goal-side tangent, with no side
   flips. It is on for 67–81 % of the episode.

## 1. Configuration verification (Table 1)

| check | B: HOCBF only | T: HOCBF + TPPC v0 | evidence |
|---|---|---|---|
| `tppc_enabled` (live) | false | true | R: `manifests/P01.json`, `P02.json` live probe |
| other live parameters (37 compared) | identical | identical | R: the only other difference is the per-cell `hard_campaign_diag_csv` path |
| legacy mechanisms (go-around, lateral evasion, livelock, outrun, retreat cap, state governor, zone fade, obstacle memory) | off | off | R: live probe; harness `sets` identical |
| geometric term / obstacle-acceleration term | measured / off | measured / off | R |
| families: obstacle, self-collision, joint-limit, singularity HOCBF and Link Speed Cap (soft); accel, velocity envelope, position braking, slew with state-box priority, slack bounds (hard) | on | on | R: live probe (`link_speed_rows_enabled`, `joint_limit_rows_enabled`, `singularity_rows_enabled`, `slew_box_enabled`, `slew_yields_to_state_box`, …) |
| QP target, every tick | −q[:7] = q̈_nom, error **0.0** over 2995 ticks | −q[:7] = q̈_nom + b, error **0.0** over 2999 ticks | V: `tppc_analysis.py` on the per-tick log |
| TPPC bias in the QP | 0 on every tick (shadow ‖b‖ up to 6.98, never applied) | ‖b‖ up to 8.0 (= `max_bias`) | V |
| start-up lines | "EXPERIMENT tppc v0 SHADOW (computed, NEVER applied)" | "EXPERIMENT tppc v0" | R: `launch.log` |
| shadow does not change the rows | bit-identical A, h̄, J̇q̇, groups vs TPPC off | – | V: `test/test_tppc_study.py` |
| QP rate (validity ≥ 97 Hz) | S1 99.6 Hz | S1 99.7 Hz | R |
| KKT attribution residual p99 | 0.003 | 0.063 | V (P = I on the q̈ block) |

**Conclusion (V/R):** TPPC is the only intentional algorithmic difference. B still computes the TPPC geometry and
the bias in shadow. That costs CPU, as in T, and changes no row.

## 2. Static obstacle, S1 `pentagon_on_path` (Table 2)

- B = P01, T = P02, E0 = R01 (REF, earlier run without the study log).
- The |T − E0| column is the run-to-run spread of the **same** algorithm on this seed. A T − B difference smaller
  than it is not interpreted.

| metric | B: HOCBF only | T: HOCBF + TPPC | T − B | (T − B)/B | E0 | \|T − E0\| | interpretable? |
|---|---|---|---|---|---|---|---|
| min truth clearance [m] | 0.142 | 0.121 | −0.021 | −14 % | 0.122 | 0.001 | yes |
| time below d_safe [s] | 0 | 0 | 0 | | 0 | 0 | |
| max / integrated violation | 0 / 0 | 0 / 0 | 0 | | 0 / 0 | | |
| contacts | 0 | 0 | 0 | | 0 | | |
| min self-collision clearance [m] | 0.077 | 0.045 | −0.032 | −42 % | 0.044 | 0.001 | yes |
| RMS distance to path [m] | 0.101 | 0.166 | +0.065 | +64 % | 0.181 | 0.015 | yes |
| max distance to path [m] | 0.252 | 0.352 | +0.100 | +40 % | 0.327 | 0.024 | yes |
| within 5 cm of path | 53.0 % | 31.0 % | −21.9 pts | | 26.2 % | 4.8 pts | yes |
| on-path forward progress (fraction of nominal) | 0.382 | 0.268 | −0.113 | −30 % | 0.236 | 0.032 | yes |
| coverage (36 sectors) | 0.39 | 0.56 | +0.17 | +43 % | 0.31 | 0.25 | **no** |
| on-path laps | 1.78 | 1.25 | −0.53 | −30 % | 1.12 | 0.13 | yes |
| rejoin mean / max [s] | 0.42 / 0.53 | 0.20 / 0.60 | | | 0.62 / 0.98 | 0.42 / 0.38 | **no** |
| time-tracking RMS [m] | 0.189 | 0.307 | +0.118 | +63 % | 0.228 | 0.079 | yes |
| max inward retreat in encounters [m] | 0.149 | 0.316 | +0.167 | +112 % | 0.326 | 0.010 | yes |
| unnecessary retreat (outside encounters) | 0 | 0 | | | 0 | | |
| encounters: circumvention / retreat / stop / shortcut / unsafe | 0/4/0/0/0 | 0/3/0/0/0 | | | 0/4/0/0/0 | | |
| tangential share near the obstacle | 0.71 | 0.71 | 0 | | 0.77 | 0.06 | no difference |
| encounter progress | 0.26 | 0.40 | +0.14 | +56 % | 0.48 | 0.08 | yes |
| QP full solve / fallback | 100 % / 0 | 100 % / 0 | | | 100 % / 0 | | |
| obstacle slack max | 5.70 | 3.44 | −2.27 | −40 % | 1.50 | 1.93 | weak |
| jerk p99 [rad/s³] | 87 | 133 | +46 | +53 % | 124 | 10 | yes |
| TPPC w > 0.05 | (shadow 74 %) | 81.5 % | | | 82.9 % | | |

**Encounter geometry (Table 2b; ground truth, `enc_geometry.py`, descriptive).** "Passed" means the hand got past
the ball's phase in the task direction.

| run | encounter [s] | passed the ball? | side | toward base max [m] | away from base max [m] | min in-plane radius [m] | arc left off-path [°] (blocked by ball / unblocked) |
|---|---|---|---|---|---|---|---|
| B | 3.1–6.8, 9.1–12.8, 15.1–18.8, 21.1–24.8 (identical) | **no** | – | 0.15 | 0.00 | 0.03 (chord) | 230 (94 / **136**) |
| T | 3.1–13.1 | yes, at the 2nd attempt | **base side** | 0.26 | 0.26 (1st attempt, far side, reversed) | 0.08 (chord) | 331 (94 / 237) |
| T | 15.1–24.5 | no | – | 0.04 | 0.21 (far side, reversed 232°) | 0.01 | −4 (returned behind the leave point) |
| T | 27.1–30 | censored | | 0.32 | 0.01 | 0.21 | – |
| E0 | 4 encounters | **yes, all 4** | **base side** | 0.22–0.33 | 0.00 | 0.03–0.06 (chords) | 271–296 (95 / 176–201) |

**Video check:** `main_S1_full.mp4`, plus frame strips of T 3–14 s and B 3–8 s at 1–2 Hz.
- **B:**
  - descends onto the ball from above;
  - holds about 15 cm toward the base;
  - swings back across the middle of the circle to its right side.
- **T:**
  - first swings out toward the camera, away from the base;
  - folds back;
  - on the second approach goes down beside the ball on the base side;
  - then crosses the circle's interior.
- These descriptions agree with Table 2b.
- Classifier "retreat" for every encounter: **confirmed**. None is a circumvention by the plan's criteria: B never
  passes, and T and E0 pass only through a 22–33 cm dive toward the base.

## 3. Moving obstacle, M1 `pentagon_lateral_osc` (Table 3)

- B = P03 (attempt P03r2, QP 98.2 Hz), T = P04 (attempt P04r2, 99.9 Hz), E0 = R02. Attempts 0 and 1 of both were
  invalid: QP below 97 Hz from display-modeset events, then battery power (plan §9 changes 1–2).
- Same |T − E0| rule as Table 2.

| metric | B: HOCBF only | T: HOCBF + TPPC | T − B | (T − B)/B | E0 | \|T − E0\| | interpretable? |
|---|---|---|---|---|---|---|---|
| min truth clearance [m] | **0.059** | 0.145 | +0.086 | +146 % | 0.159 | 0.014 | yes, but see the perception note |
| time below d_safe [s] | **0.41** | 0 | −0.41 | | 0 | 0 | yes |
| max / integrated violation | **0.041 m / 0.0102 m·s** | 0 / 0 | | | 0 / 0 | | yes |
| contacts | 0 | 0 | 0 | | 0 | | |
| min self-collision clearance [m] | 0.027 | 0.033 | +0.006 | +21 % | 0.030 | 0.003 | marginal |
| RMS distance to path [m] | 0.184 | 0.195 | +0.011 | +6 % | 0.223 | 0.028 | no |
| max distance to path [m] | 0.373 | 0.413 | +0.039 | +11 % | 0.559 | 0.146 | no |
| within 5 cm of path | 39.4 % | 38.4 % | −1.0 pts | | 30.6 % | 7.9 pts | no |
| on-path forward progress (fraction of nominal) | 0.384 | 0.373 | −0.011 | −3 % | 0.275 | 0.098 | no |
| coverage (36 sectors) | 1.00 | 1.00 | 0 | | 1.00 | 0 | no difference |
| on-path laps | 1.78 | 1.74 | −0.04 | −3 % | 1.30 | 0.43 | no |
| rejoin mean / max [s] | 0.77 / 1.82 | 0.96 / 1.47 | | | 1.72 / 3.30 | 0.76 / 1.83 | no |
| time-tracking RMS [m] | 0.256 | 0.260 | +0.003 | +1 % | 0.310 | 0.050 | no |
| max inward retreat in encounters [m] | 0.364 | 0.371 | +0.007 | +2 % | 0.458 | 0.087 | no |
| unnecessary retreat max / duration | 0.363 m / 3.58 s | 0.366 m / 3.41 s | | | 0.340 m / 2.71 s | 0.026 / 0.70 | no |
| encounters: circumvention / retreat / stop / shortcut / unsafe | 0/2/0/0/**1** | 0/3/0/0/0 | | | 0/3/0/0/0 | | |
| tangential share near the obstacle | 0.62 | 0.66 | +0.04 | +7 % | 0.71 | 0.05 | no |
| encounter progress | 0.51 | 0.54 | +0.02 | +4 % | 0.47 | 0.06 | no |
| QP full solve / fallback | 100 % / 0 | 100 % / 0 | | | 100 % / 0 | | |
| obstacle slack max | 12.17 | 0.85 | −11.32 | −93 % | 1.09 | 0.24 | yes (B's spike is at its violation) |
| obstacle slack active | 41.1 % | 36.8 % | −4.2 pts | | 35.4 % | 1.5 pts | yes |
| jerk p99 [rad/s³] | 145 | 147 | +2 | +1 % | 140 | 7 | no |
| TPPC w > 0.05 | (shadow, per-tick log 55 %) | 67.4 % | | | 72.0 % | | |

**Perception note (R; not investigated further, per §11).** B's violation (17.18–17.58 s, minimum 0.059 m at
17.42 s) coincides with a perception dropout. From 0.3 s to 0.1 s before the minimum, the perceived clearance read
0.29–0.34 m while the truth was 0.07–0.11 m: optimistic by up to 25 cm (`perc_err_max_optimistic` 0.25 m in B,
0.03 m in T). The HOCBF then had no reason to act until the perceived distance fell back to 0.08 m at the minimum.
The safety difference between B and T on M1 is therefore **not attributable to TPPC** on this evidence (I): T may
simply not have met the same dropout, because its arm was elsewhere.

**Encounter geometry (Table 3b; ground truth, `enc_geometry.py`, descriptive).** The ball oscillates across the
path, so "passed" (the hand got past the ball's phase) is less meaningful than on S1.

| run | encounter [s] | passed the ball? | side | toward base max [m] | min in-plane radius [m] | arc left off-path [°] (blocked / unblocked) |
|---|---|---|---|---|---|---|
| B | 3.9–7.5 | no | – | 0.36 | 0.03 (chord) | 65 (66 / −1) |
| B | 14.1–17.9 (**unsafe**) | yes | base side | 0.29 | 0.23 | 255 (97 / 158) |
| B | 24.1–27.8 | yes | on path | 0.17 | 0.24 | 72 (59 / 13) |
| T | 3.9–7.4 | no | – | 0.37 | 0.01 (chord) | 33 (33 / 0) |
| T | 14.2–17.6 | yes | base side | 0.34 | 0.13 (chord) | 308 (94 / 214) |
| T | 24.0–28.0 | yes | on path | 0.18 | 0.24 | 78 (58 / 20) |
| E0 | 3.9–6.5 / 13.8–17.5 / 23.7–28.3 | no / no / yes (base side) | | 0.36 / 0.46 / 0.23 | 0.18 / 0.04 / 0.22 | −14 / 91 / 238 |

**Video check** (frame strips at 1–2 Hz from the raw renders; `videos/validation/{B,T}_M1_enc*_zoom.png`):
- **Encounter 1 (3.5–7.5 s):** B and T are **almost frame-identical**. The arm lowers the hand toward the base, folds
  the wrist, and lets the ball pass in front and above it.
- **Encounter 2 (14.5–17.6 s):** both lift the hand, then fold down on the base side with the gripper turned
  sideways while the ball crosses in front of the wrist. In B the ball passes visibly closer to the folded wrist at
  17.4 s (the 0.059 m minimum).
- **Encounter 3 (B, 24.5–27.5 s):** the forearm reaches over the ball, the hand lifts away, and the ball passes
  beneath: the arm stays near the path (17 cm dip), matching Table 3b.
- **Conclusion (R):** on M1, TPPC does **not** change the avoidance strategy visibly. The classifier's "retreat"
  labels are confirmed. B's "unsafe" is the same motion as T's encounter 2, with a closer pass.

## 4. Encounter-level behaviour (Table 4)

| scenario | B: HOCBF only | T: HOCBF + TPPC v0 |
|---|---|---|
| S1 | Stops about 50° before the ball, retreats 15 cm toward the base, **never passes**. Cuts a chord through the circle and rejoins near 0° (136° of free path skipped per lap). The same pattern 4 times (R). | Gets past the ball in 1 of 2 complete encounters in this run (4 of 4 in the E0 run), always **behind it on the base side** (dive 22–33 cm). Before that it makes 1–2 outward excursions of 21–26 cm that reverse (up to 232°). No stopping. Rejoins within 0.6 s (R). |
| M1 | Encounter 1: drops 36 cm toward the base and lets the ball sweep past above (chord). Encounter 2: folds down on the base side while the ball crosses; the ball passes 0.059 m from the arm (**unsafe**, during a perception dropout). Encounter 3: small 17 cm dip, stays near the path. No stopping (R). | The **same pattern** in each encounter: 37 cm drop and chord in encounter 1, a 34 cm base-side dive with a 214° unblocked shortcut in encounter 2, a 18 cm dip in encounter 3. No violation. Tracking equal to B within the run-to-run spread (R). |

## 5. TPPC contribution and constraint influence (Table 5)

| item | S1 | M1 |
|---|---|---|
| **intended contribution** m_t(b) on valid ticks (w ≥ 0.5, \|m_t(b)\| ≥ 0.2) | +1.18 m/s² mean (1850 ticks); ‖b‖ saturates at 8.0 | +0.59 m/s² mean (723 ticks); ‖b‖ ≤ 5.6, never saturates |
| **what it acts against** | the nominal: m_t(q̈_nom) = −1.08 mean, opposite to t̂ on **98 %** (< 0) / 97 % (< −0.1) of valid ticks. In B (shadow t̂), −0.34 mean, opposite on 77 % / 69 % (D/R; corrected 2026-12-18 22:45: the first draft gave 96 % for T and 43 % for B, the B value computed over all ticks with geometry instead of the valid ticks) | the nominal again, but weaker: m_t(q̈_nom) = −0.28 mean, opposite on 76 % (< 0) / 72 % (< −0.1). B (shadow): −0.10, opposite (< −0.1) on 37 % (D/R) |
| **reference after TPPC** m_t(q̈_ref) | +0.10 mean. TPPC acts as a floor that lifts the tangential reference to its target a_c = 3(0.25 − v_t) (D from `tppc_step`) | +0.31 mean: here the bias does more than cancel the nominal |
| **QP correction along t̂** m_t(Δq̈_QP) | −0.11 mean, median −0.03, p10 −0.41 | −0.21 mean, median −0.00, p10 −0.73 |
| **closed-loop classes** of c = −m_t(Δq̈_QP)/m_t(b) (not causal) | survives 84 %, attenuated 9 %, cancelled 3 %, reversed 3 % | survives 69 %, attenuated 9 %, cancelled 8 %, reversed 13 % |
| **output** m_t(q̈_safe) | −0.01 mean (B: −0.13) | +0.10 mean (B: +0.03) |
| **tangential relative velocity** v_t in encounters (TPPC's own estimate) | +0.14 to +0.19 m/s (B shadow: −0.01 to −0.06) | +0.14 to +0.29 m/s (B shadow: +0.04 to +0.25; the moving ball itself supplies relative tangential motion) |
| **local causal effect** (12 paired solves) m_t(Δ_eff)/m_t(b) | median **0.34**, range 0.003–0.52 | median **0.13**, range −0.06 to 0.47 |
| **why below 1** (paired split) | Without TPPC, the QP already adds +0.26 … +2.0 m/s² along t̂ (median ≈ 1.3); with TPPC that correction mostly disappears (on−ref ≈ 0 at 10 of 12). Direct opposition only at t = 6.1 s (obstacle, −0.74) and 18.3 s (obstacle + singularity, −1.22) | Same mechanism, stronger: without TPPC the QP adds along +t̂ at 9 of 12 states (median +0.62 m/s²); with TPPC, \|on − ref\| ≤ 0.3 at 9 of 12. Direct opposition at 13.7 s (obstacle, −0.59) and 22.2 s (obstacle + Link Speed Cap, −1.71) |
| **opposing families** (exact dual attribution, valid ticks) | **Obstacle HOCBF:** active on 66 % of ticks; opposes t̂ on 42 %; median contribution −0.02. **Link Speed Cap:** active on 3.5 % (7.5–8.9 s), always together with obstacle rows; the pair's duals reach ~500 and cancel (net −0.17), a near-degenerate active set. **Singularity:** 7.9 %. **Slew:** 5.5 %. **State box:** 3.2 %. Self-collision and joint-limit rows: ≈ 0 | **Obstacle HOCBF:** active 74 %, opposes t̂ on 35 %, mean contribution −0.41. **Link Speed Cap:** active 17 %, opposes on 11 %, mean contribution **+0.14** (helps on average). Slew 2.6 %, state box 0.8 %. Self-collision, joint-limit and singularity rows: 0 |
| **mapped vs Cartesian** | J̇_p q̇ along t̂: −0.03 (T), −0.04 (B) mean, small against b | −0.04 (T), +0.09 (B) mean |
| **perception limitation** | Perceived minimum clearance 0.092–0.10 m (B) against truth 0.142 m: the perceived distance is 4–5 cm pessimistic at the hand (R; not investigated, per §11) | Mean error 2–3 cm pessimistic, but B's violation coincides with an **optimistic** dropout of up to 25 cm (Table 3 note) |
| **task-preservation effect** | worse: RMS +64 %, within 5 cm −22 pts, laps −30 % (beyond the run-to-run spread) | unchanged: every tracking difference is within the run-to-run spread |

## 6. Predictive component (§8 of the request)

| | S1 B (shadow) | S1 T | M1 B | M1 T |
|---|---|---|---|---|
| tangent source | goal 100 % | goal 99.8 % | goal 100 % | goal 100 % |
| side flips | 0 | 0 | 0 | 0 |
| activation lead before the perceived closest approach | 3.1–3.9 s | 3.2–3.6 s (encounters 2 and 3); 0.24 s for the re-engagement in encounter 1 | 4.1 s, **0.06 s** (encounter 2, the unsafe one), 4.2 s | 4.1, 4.7, 3.9 s |
| predicted conflict time τ at activation | 1.5 s (= the horizon end) | 1.5 s; 0.15 s at the encounter-1 re-engagement | 0.75, 0.15, 1.5 s | 0.9, 0.45, 1.5 s |
| predicted min clearance at activation | 0.106–0.185 m | 0.102–0.179 m | 0.162, 0.042, 0.052 m | 0.161, 0.142, 0.110 m |
| actual truth min clearance | 0.142 m | 0.121–0.149 m | 0.182, **0.059**, 0.138 m | 0.165, 0.150, 0.145 m |
| w > 0.05, share of the episode | 74 % | 81 % | 55 % (per-tick log) | 67 % |
| t̂ vs preview direction, cos | −0.24 mean (63 % < 0) | +0.15 (28 % < 0) | +0.22 (33 % < 0) | +0.33 (25 % < 0) |
| t̂ toward the base, cos | −0.08 (9 % > 0.3) | −0.03 (26 % > 0.3) | +0.35 (58 % > 0.3) | −0.07 (26 % > 0.3) |

## 7. Answers

Labels per item. One seed: none of these is a robustness claim.

1. **Does TPPC improve the current HOCBF framework?**
   - **Not on this evidence.** S1: task preservation is worse beyond the run-to-run spread, and safety is
     unchanged (R).
   - M1: tracking is unchanged. Safety is better in T, but B's only violation coincides with a perception dropout
     that T did not meet, so it cannot be credited to TPPC (R for the numbers, I for the attribution).
2. **Does it produce genuine obstacle circumvention?** **No** (R, video-checked).
   - On S1 it changes the strategy: the hand gets past the static ball, which B never does, but by a deep dive on
     the base side.
   - On M1 it changes nothing visible.
3. **Does it improve task preservation?** **No**: worse on S1, unchanged on M1 (R).
4. **Is its predictive activation effective?**
   - It engages early: 3–5 s before the closest approach, as soon as the 1.5 s preview touches the engage band. It
     then stays on for most of the episode (67–81 %). Early, not late (D/R).
   - In B's shadow log on M1 the activation for the unsafe encounter came only 0.06 s before the closest
     approach. That is the same perception dropout: the preview cannot predict an obstacle the perception does not
     report (R/I).
5. **Is its circulation direction appropriate?**
   - The tangent is always the goal-side one, with no flips, and mostly along the task direction (cos +0.15 S1,
     +0.33 M1). It points toward the base on about a quarter of ticks (cos > 0.3 on 26 %).
   - On S1 the nominal pulls against it on 98 % of valid ticks: the nominal wants the other way around the ball, or
     through it. The realised pass is on the base side, so the direction TPPC commands is not the one the arm ends
     up taking (I).
6. **Does the QP preserve its contribution?**
   - In the closed loop it mostly passes the biased reference through: c "survives" on 84 % (S1) and 69 % (M1) of
     valid ticks.
   - Locally (paired solves) the output changes by only 0.34 (S1) and 0.13 (M1) of b along t̂. The QP would have
     produced part of that tangential motion anyway, and TPPC replaces it (D).
   - Direct opposition is rare: obstacle rows at 4 of 24 paired states, once with the singularity rows and once
     with the Link Speed Cap.
7. **Principal limitations of v0** (I, from both scenarios):
   - The bias is spent cancelling the nominal tangential pull: an additive floor on a reference that opposes it.
   - Its tangent overlaps with the tangential part the obstacle HOCBF already produces, so the net effect is a
     third (S1) or less (M1) of what it requests.
   - It is on almost all the time near the obstacle and does not change how far the arm drops toward the base. In
     M1 the drops are 34–37 cm with or without it.
   - It inherits the perception's blind spots: no preview, no circulation.
8. **What to investigate first:**
   - the interaction between t̂ and the nominal: the sign and size of t̂ᵀJ_p q̈_nom;
   - the additive-floor law a_c = 3(0.25 − v_t) against a replacement of the tangential reference;
   - the overlap with the HOCBF's own tangential correction (J_p J_pᵀ anisotropy);
   - the vertical / base-ward component of the avoidance, which TPPC v0 does not shape;
   - the engage law (1.5 s preview, 0.10 m margin).

## 8. Outputs

> **Video retention (2026-12-20, C-130).** Kept: `main_S1_full`, `main_M1_full` and `validation/`. The other videos named here were deleted; reasons and
> regeneration: [`TPPC_CLEANUP_SECOND_PASS.md`](../../TPPC_CLEANUP_SECOND_PASS.md).

- `metrics/` (R01, R02, P01–P04), `analysis/compare.md`, `EXPERIMENT_MATRIX.csv`, `CHECKPOINT.json`.
- Evidence in `~/franka_baseline_evidence/cbf_reactivity/tppc_on_off_20261218/`:
  - `analysis/`: per-tick decomposition (`P0*.npz`, `.json`), encounter geometry, `diag_S1.png`, `diag_M1.png`;
  - `videos/`: `main_S1_full.mp4`, `main_S1_clip.mp4`, `main_M1_full.mp4`, `main_M1_clip.mp4`;
  - `videos/validation/`: the frame strips used for the video checks.
