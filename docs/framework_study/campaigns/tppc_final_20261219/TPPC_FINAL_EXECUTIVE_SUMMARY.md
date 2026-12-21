# TPPC: final executive summary (campaign tppc_final_20261219, 2026-12-19)

Simulation only (Gazebo FR3). One seed, one run per cell. The full argument, the equations and the evidence labels
are in `TPPC_FINAL_RESEARCH_REPORT.md`; the numbers are in `analysis/final_tables.md`.

## 1. Final proposed formulation: TPPC v3 with predictive activation

One soft circulation row inside the existing HOCBF-QP, at the acceleration level:

    min_{q̈, s, s_c}  ½‖q̈ − q̈_nom‖² + ½ Σ_g ρ_g s_g² + ½ ρ_c s_c²
    s.t.  all REF_TPPC_NO_LINK_SPEED rows (obstacle, self-collision, joint-limit and singularity HOCBFs, soft;
          acceleration, velocity, position-braking, slew and slack bounds, hard)
          √w (cᵀq̈ − r) + s_c ≥ 0,   s_c ≥ 0

- **The row's terms:**
  - c = J_pᵀt̂;
  - r = a_des − t̂ᵀJ̇_p q̇;
  - a_des = clip(k_c (v_c − v_t), ±a_max), with v_t = t̂ᵀ(J_p q̇ − v̂_o);
  - k_c = 3 /s, v_c = 0.25 m/s, a_max = 2.5 m/s², ρ_c = 100.
- **Engagement:** w = smoothstep((h_e − ĥ)/h_e), with h_e = 0.10 m and a 4 /s rate limit.
  - **Predictive activation:** ĥ = the minimum predicted gap along the 1.5 s task preview, against a
    constant-velocity obstacle.
  - **Reactive activation:** ĥ = the current perceived gap.
- **Tangent:** from the preview's exit point, projected on the tangent plane.
- **Exact meaning:** the row adds ½ρ_c w [r − cᵀq̈]₊² to the cost, a squared hinge on the tangential acceleration
  shortfall. It is inert at w = 0 (V, unit tests).
- **It is not a safety priority:** a finite ρ_c trades against the finite HOCBF slack prices.

## 2. Main comparative results (R)

| | S1 static ball | M1 ball 0.38 m/s | M2 ball 0.75 m/s | X1 static box |
|---|---|---|---|---|
| **truth min gap** A / R / P (d_safe 0.10 m) | 0.142 / 0.127 / 0.112 | 0.105 / **−0.039** / **0.077** | 0.255 / 0.236 / 0.250 | 0.118 / **0.095** / **0.058** |
| **obstacle passed** A / R / P | 0/5 / 1/4 / **5/5** | 3/3 / 1/3 / 1/3 | 0/1 / 1/2 / 1/2 | 0/5 / 1/2 / 1/3 |
| **contour RMS** A / R / P | 0.104 / 0.132 / 0.142 | 0.169 / 0.167 / 0.168 | 0.485 / 0.491 / 0.364 (rerun 0.481) | 0.123 / 0.285 / 0.329 |
| **on-path laps** A / R / P | 1.74 / 1.19 / 1.54 | 2.01 / 1.93 / 1.91 | 0.92 / 0.86 / 0.65 | 1.38 / 0.72 / 0.30 |
| **engaged fraction** R / P | 0.60 / 0.77 | 0.28 / 0.63 | **0.03** / 0.52 | 0.74 / 0.89 |

- **Configurations:**
  - A: HOCBF-only;
  - R: v3 with reactive activation;
  - P: v3 with predictive activation.
- **Violations** are the bold gap figures:
  - **RM1: contact**, 1.84 s below d_safe, 138.7 mm;
  - **PM1:** 22.9 mm;
  - **RX1:** 4.6 mm;
  - **PX1:** 41.9 mm.
- **Every v3 pass is a large deviation.** The passes are on the base side in S1, M1 and X1. In M2, R passed in the
  path plane outside the circle and P on the base side. The side is reported, not penalised.
- **QP, all cells:** 99.6–100 Hz, solve p50 2.9–3.1 ms, 0 fallbacks. The circulation row costs ≈ 0.1–0.2 ms.

## 3. Principal findings

1. **HOCBF-only kept d_safe in all four scenarios.** v3 violated it in two of four with each activation.
2. **Three of the four violations, including the contact, are perception failures the controller could not see.**
   The perceived gap stayed above d_safe:
   - **obstacle self-occlusion:** the obstacle side facing the arm is hidden from the camera (ball 4.8 cm, box
     8.4–9.4 cm optimistic);
   - **the self-filter blind shell:** the ball within 16 cm in front of a link is deleted as robot.
   - Both arise when the arm passes on the base side, with the obstacle between the camera and the arm. HOCBF-only
     stays blocked on the camera side and never meets them.
3. **The fourth violation (RX1, 4.6 mm) had accurate perception.** The soft obstacle row gave way, and paired
   solves exclude the circulation row as its cause.
4. **Under the pre-registered decision rules (plan §8)**, neither "v3 better than HOCBF-only" nor "predictive better
   than reactive" is supported. Findings 5 and 6 are observations, not those claims.
5. **Predictive activation's clear effect:** it turns "blocked" into "passed" for a static obstacle on the path (S1
   5/5 vs 0/5 for A and 1/4 for R).
6. **For a fast obstacle, reactive activation practically never engages.** Predictive does. Its M2 contour gain
   (0.364 m) did not reproduce in the display rerun (0.481 m).
7. **The box (X1) is the worst case for v3:** laps 0.30–0.72 vs 1.38, and both activations violated d_safe. The
   display rerun repeats it: PX1v went to 0.031 m for 4.4 s; there the controller saw the violation and the soft
   obstacle row gave way.
8. **No task-preservation gain anywhere:** the passes are chords through the circle, up to 157°.
9. **The circulation row trades obstacle slack through the other control points' rows**: κ < −0.3 against an
   active row in 21–63 % of engaged ticks; median +0.046 slack in PX1. This is the one control-side interaction
   demonstrated.

## 4. Remaining limitations

- One seed per cell (a second, display-only sample exists from the video reruns, report §14.3).
- One camera pose.
- One path.
- Simulation only.
- The link speed cap was off, and the hardware needs it on.
- No formal guarantee: all HOCBF rows are soft.
- The literature search was focused, not systematic (`LITERATURE_REVIEW.md`).

## 5. Final development decision

**Freeze TPPC v3 with predictive activation as the research method: no v6.**
- **The formulation** is simple, convex, cheap and exactly characterised.
- **The failures** found are perception-side, or a known property of soft rows. Another control variant would not
  fix them.
- **The evidence** supports v3 only for static-obstacle passage. It is not "validated".

The essential remaining work is a **perception correction**: Flacco's occluded-space rule (F-8-238) and a review of
the blind shell (F-8-240). The plan froze perception, so this awaits your approval and is not implemented.

## 6. Readiness for real-robot experiments

**Not ready for obstacle experiments** (`TPPC_REAL_ROBOT_EXPERIMENTAL_PROTOCOL.md` §7):
- **B1 perception:** demonstrated in simulation, including a contact;
- **B2:** the hardware launch cannot enable the task preview;
- **B3:** v3 has never been simulated with the cap on;
- **B4:** one seed.

The protocol's phases 0–1 (dry runs, shadow mode, no obstacle) can start once the configuration is reproduced.

## 7. Seven questions, short answers

| question | answer |
|---|---|
| v3 better than HOCBF-only? | **Not supported** (pre-registered rule): more passages, but worse tracking in S1 and X1 and safety failures A does not have. Observation: S1 passage 5/5 vs 0/5 |
| predictive better than reactive? | **Not shown** (pre-registered rule): better on S1 passage and M1 margin, worse on X1. Observation: only P engages for the fast ball |
| generalises? | Not demonstrated (box) |
| simple and efficient? | Yes |
| further algorithmic change needed? | Not to the control law on this evidence. Perception first |
| original contribution? | Candidate: predicted-conflict activation plus a preview-based tangent, on perceived distances, as one soft HOCBF row. Pending a systematic search |
| ready for hardware? | No. Conditions: B1–B3 closed, then phases 0–1 |

## 8. Where things are

**In the campaign directory** (`docs/framework_study/campaigns/tppc_final_20261219/`):
- `TPPC_FINAL_RESEARCH_REPORT.md`
- `TPPC_REAL_ROBOT_EXPERIMENTAL_PROTOCOL.md`
- `TPPC_PAPER_OUTLINE.md`
- `LITERATURE_REVIEW.md`
- `analysis/final_tables.md`
- `RESULTS.csv`
- `plots/`

**Videos:** `~/franka_baseline_evidence/cbf_reactivity/tppc_final_20261219/videos/final3_<S1|M1|M2|X1>_{full,clip}.mp4`.
- Each shows HOCBF-only | Reactive Activation | Predictive Activation.
- Panels marked "recording rerun" are the display-only second sample.
