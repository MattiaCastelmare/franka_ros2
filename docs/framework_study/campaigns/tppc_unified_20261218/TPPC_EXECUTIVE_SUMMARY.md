# TPPC: executive summary (2026-12-19)

Campaign `tppc_unified_20261218`. Simulation only, FR3 in Gazebo. The full study is in
`TPPC_COMPLETE_MATHEMATICAL_AND_EXPERIMENTAL_REPORT.md`, in the same folder.

## Objective

**TPPC (Task-Preserving Predictive Circulation)** adds a *circulation* tendency to an HOCBF safety filter. When a
collision is predicted, the arm should move **around** the obstacle and keep doing its task. The alternatives it is
meant to avoid are:
- stopping;
- retreating toward its base;
- shortcutting through the task path.

The research questions of this campaign:
- How should circulation enter the safety QP: as an external bias, a soft constraint, or an objective term?
- Does a task-aware choice of the circulation direction help?

All runs use the frozen research architecture **`REF_TPPC_NO_LINK_SPEED`**: the previous REF with the Link Speed Cap
off.
- Turning the cap off is your research decision for simplicity. It is not a safety claim: without the cap, REF went
  2.9 mm below d_safe once.
- Unchanged: d_safe 0.10 m, all other constraints and gains, perception, the nominal controller, 100 Hz.

## Version genealogy

```
v0  external bias (predictive engagement, goal-side tangent)          ── in REF since D-8-4
 ├─ v1  v0 + lexicographic soft circulation row (2 QPs)               ── hybrid, historical
 │   └─ v2  v1 + multi-policy rollout selector                        ── hybrid + predictive selection, historical
 └─ v3  NO bias; one soft circulation row in the single QP            ── constraint-only (new)
     ├─ v4  NO bias; circulation as a quadratic objective term         ── objective-only (new; = v3 when below target)
     └─ v5  v3 + task-aware predictive tangent (4 candidates, EE-scored) ── constraint + task-aware direction (new)
```

## The formulations

| | how circulation enters | extra QP size | solves per tick | direction | QP rate |
|---|---|---|---|---|---|
| B | none (HOCBF only) | – | 1 | – | 99.6 Hz |
| v0 | bias added to q̈_nom before the QP | – | 1 | goal projected on the tangent plane | 99.9 Hz |
| v1 | v0 + a second QP with a soft row | 2nd QP | 2 | v0's | 97 Hz |
| v2 | v1 + rollouts of 4 policies every 0.1 s | 2nd QP + rollouts | 2 + selector | best of ±t1, ±t2 | **87–89 Hz** |
| v3 | soft row √w(cᵀq̈ − r) + s_c ≥ 0, price ½ρ_c s_c² | +1 row, +1 variable | 1 | v0's | 99.7 Hz |
| v4 | ½λw(cᵀq̈ − r)² in the objective | dense 7×7 Hessian | 1 | v0's | 99.5–99.9 Hz |
| v5 | v3's row | +1 row, +1 variable | 1 | 4 candidates scored by their end-effector effect | 99.7 Hz |

The symbols:
- c = J_pᵀt̂;
- r = a_des − t̂ᵀJ̇_p q̇;
- a_des = clip(3(0.25 − v_t), ±2.5) m/s².

## Main results (seed 0, one run per cell)

**Static obstacle on the path (S1):**

| | min clearance | contour RMS | within 5 cm | passes the ball? | depth toward base |
|---|---|---|---|---|---|
| B | 0.142 m | **0.104 m** | **53 %** | no: turns back, cuts across | 0.15 m |
| v0 | 0.123 m | 0.182 m | 23 % | yes, base side | 0.31 m |
| v1 | 0.126 m | 0.170 m | 29 % | yes, base side | 0.31 m |
| v2 | **−0.023 m (contact)** | 0.192 m | 25 % | far side, perception-blind | – |
| v3 | 0.112 m | **0.142 m** (best TPPC) | 33 % | yes, base side | **0.22 m** |
| v4 | 0.112 m | 0.159 m | 25 % | yes, base side | 0.27 m |
| v5 | 0.116 m | 0.167 m | 24 % | yes, base side | 0.28 m |

**Moving obstacle (M1):**
- B, v0, v3, v4 and v5 track alike, within the run-to-run spread.
- v1 and v2 lose the task: the arm swings behind the base.
- **Safety-distance violations**, all in the same encounter at about 25.5 s and all with 2–5 cm of optimistic
  perception: v3 22.9 mm, v4 8.7 mm, v0 2.9 mm.
- B (0.105 m) and v5 (0.101 m) stayed above d_safe.

**What the QP does with the circulation (fixed-state re-solves):**
- v3, v4 and v5 deliver 74–94 % of what they ask.
- v0 delivers 22–36 %.
- In-QP integration removes the attenuation.

**What circulation achieves:**
- The control point does move tangentially at about the target speed of 0.25 m/s.
- **Yet no run produced a genuine task-preserving circumvention.** Every pass is on the base side, with 150–210° of
  free path skipped per cycle.

## Advantages and disadvantages

- **In-QP circulation (v3, v4):**
  - single convex QP, exact deactivation, no external bias, no attenuation;
  - v3 is the best-tracking TPPC version.
  - Still worse than no TPPC on the static obstacle.
- **v5's task-aware direction:**
  - the tangent is much better aligned with the task (cos 0.80 vs 0.47–0.74);
  - but the closed-loop manoeuvre did not change.
- **v1 and v2:**
  - extra solves and lost tasks;
  - v2 cannot run at 100 Hz and touched the ball.
- **Common limitation:** the demand "move tangentially at the closest control point" does not decide **on which side**
  the arm passes. The cheapest way to meet it here is the inward dive.

## Recommendation

- Keep **v3** (constraint-only circulation in the single QP) as the base formulation, with v4 as its analytical twin.
- The next problem is **what circulation should demand**, not how it enters the QP. The options to discuss:
  - a task-level demand: phase progress or plane deviation at the end effector;
  - a derived side / depth term with the same √w deactivation;
  - a compatibility analysis with the HOCBF rows.
- No new REF or formulation is adopted until you decide.

## Videos

> **Video retention (2026-12-20, C-130).** Kept: `overview_{S1,M1}_{full,clip}`, `pair_B_V0_S1_full`, `pair_V0_V3_S1_full`, `pair_V0_V3_M1_full`. The other videos named here were deleted; reasons and
> regeneration: [`TPPC_CLEANUP_SECOND_PASS.md`](../../TPPC_CLEANUP_SECOND_PASS.md).

All in `~/franka_baseline_evidence/cbf_reactivity/tppc_unified_20261218/videos/`:
- `overview_S1_full.mp4`, `overview_M1_full.mp4`: all 7 configurations side by side (`_clip`: half-speed key
  encounter);
- pairwise comparisons, each for S1 and M1:
  - `pair_B_V0_*`;
  - `pair_V0_V3_*`;
  - `pair_V0_V4_*`;
  - `pair_V0_V5_*`;
  - `pair_V3_V4_*`.

## Open questions for the discussion

1. Should TPPC's demand live at the control point (obstacle geometry) or at the end effector (task geometry), or
   couple both?
2. Is a base-side pass ever acceptable? If not, what is the principled, not tuned, term that excludes it?
3. Should circulation stay priced (ρ_obs / ρ_c = 10) or become lexicographically below safety?
4. Is the far side of the obstacle observable with the current camera? v2's contact says possibly not.
5. Which repeat protocol (seeds, baseline repeats) do you want before claiming any difference?
