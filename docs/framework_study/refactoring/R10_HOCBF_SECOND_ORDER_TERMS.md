# R10 — The two omitted terms of the distance barrier's ḧ (geometric κ, obstacle acceleration)

> **Request (2026-12-15, user).** Keep the TPPC v0 architecture unchanged and investigate the two terms the obstacle
> HOCBF row omits: the geometric term from the rotation of the normal (κ) and the obstacle-acceleration term −n̂ᵀa_o.
> Rules: one simulation per configuration, `pentagon_lateral_osc`, seed 0, d_safe = 0.10 m, both terms opt-in and
> default off, no new heuristic layer, no ground truth as a controller input, no real robot, no commit.
>
> **Branch / state.** `experiment/obstacle-aware-reference` (HEAD `6f0b2b4` plus the uncommitted R7–R9 tree), R10
> changes uncommitted. Evidence: `~/franka_baseline_evidence/cbf_reactivity/r10_hocbf_terms_20261215/`.
>
> Labels: V verified in code/data, D derived, R runtime (recorded, n = 1), I inferred, U unverified.

> **Video retention (2026-12-20, C-130).** Kept: `ABC_comparison_seed0`, `ABC_comparison_seed1` and the `*_annotated_full` versions of
> `B_vs_BNOCAP`, `REF_vs_REFNOGOV`, `REF_vs_REFNOSPEED`. The `strips/` plots were deleted too; their series data is kept. The other videos named here were deleted; reasons and
> regeneration: [`TPPC_CLEANUP_SECOND_PASS.md`](../TPPC_CLEANUP_SECOND_PASS.md).

## 1. Mathematics

### 1.1 The exact second derivative (D)

Control point (CP) p on a capsule axis; obstacle set O(t) that **translates rigidly** with velocity v_o and
acceleration a_o; φ(x) = dist(x, O); h = φ(p) − r − m − d_safe (capsule radius, dilation margin, constants). Where φ
is twice differentiable (p ∉ O, unique closest point o):

```
ḣ = n̂ᵀ v_rel,                       n̂ = ∇φ = (p − o)/‖p − o‖,   v_rel = J_p q̇ − v_o
ḧ = n̂ᵀJ_p q̈ + n̂ᵀJ̇_p q̇ + κ − n̂ᵀa_o,   κ = v_relᵀ ∇²φ v_rel = ṅ̂ᵀ v_rel
```

The shipped row is aᵢᵀq̈ + s ≥ −[k₁ḣ + k₀h̄ + n̂ᵀJ̇_p q̇] (V, `cbf_qp_assembly.build_row_rhs`): it assumes κ = 0 and
a_o = 0. With L_κ ≤ κ and L_a ≤ −n̂ᵀa_o, the row

```
n̂ᵀJ_p q̈ + s ≥ −[k₁ḣ + k₀h̄ + n̂ᵀJ̇_p q̇ + L_κ + L_a]
```

implies ḧ + k₁ḣ + k₀h̄ ≥ −s, i.e. the HOCBF condition on the **true** ḧ (for the perceived h, ḣ). Both terms sit in the
existing `ConstraintSnap.kappa` RHS slot (V), which is `None` when every flag is off.

### 1.2 Geometric facts (D)

| Fact | Statement | Consequence |
|---|---|---|
| G1, any closed set | ‖x‖² − φ(x)² = max_a(2aᵀx − ‖a‖²) is convex ⇒ ∇²φ ⪯ (I − n̂n̂ᵀ)/φ ⇒ **κ ≤ ‖v_⊥‖²/φ** | A universal **upper** cap, no shape assumption |
| G2, convex O | ∇²φ = Σ kᵢ/(1 + kᵢφ) eᵢeᵢᵀ ⪰ 0 ⇒ κ ≥ 0 | Sign only; no positive lower bound |
| G3, sphere of radius R | κ = ‖v_⊥‖²/(R + φ) = ‖v_⊥‖²/‖p − c‖ | The user's formula |
| G4, flat / concave | κ = 0 / κ < 0 | A positive κ there is unsafe |
| G5, rigid translation | κ = ṅ̂ᵀv_rel for **any** C² geometry | κ is **observable** from the perceived normal's rotation |

**No positive lower bound of κ exists without either a shape model or a measurement.** The legacy
`enable_curvature_term` (ρ_c = d_ctr + 0.30 m on every row) is a shape assumption; E0 §2.5 recorded 3 of 3 near-misses
or contacts with it on `pentagon_wander_close` (furniture rows relaxed). It is **not** reused.

### 1.3 Geometric term as implemented (`hocbf_geometric_term: measured`)

Per CP row, `utils/hocbf_terms.py`:

1. **Normal rate.** Least-squares slope ŝ of the perceived n̂ = (p_r − p_h)/‖·‖ over the last W = 0.30 s of
   **perception frames** (one sample per capture time; fewer than 4 samples → no term), with the per-component
   standard error se from the fit residuals. The radial part of ŝ is removed (a unit vector's rate is tangential).
2. **Estimate.** κ̂ = ŝᵀ v_rel, v_rel = J_p q̇ − v_track (the same track velocity that is already in ḣ).
3. **Uncertainty.** σ² = Σⱼ v_rel,ⱼ² seⱼ² + ŝᵀP_vv ŝ (slope error; tracker velocity covariance from the wire).
4. **Lower bound.** κ_lb = κ̂ − t₀.₉₇₅(N − 2)·σ (Student t, one-sided 97.5 %).
5. **Into the row.** L_κ = min(max(κ_lb, 0), ‖v_⊥‖²/d_ctr), d_ctr = ‖p_r − p_h‖.

Properties (D unless marked):
- **No shape is assumed** (G5). A flat or concave surface produces κ̂ ≤ 0, hence L_κ = 0 (unit-tested).
- max(·, 0): never tighter than the shipped row, which already assumes κ = 0. A negative κ (concave obstacle) is
  therefore **not** corrected: that pre-existing optimism of the shipped row stays (limitation, not introduced here).
- **Correction (2026-12-15, user review; F-8-185).** L_κ is therefore **not a valid lower bound of κ in general.** It
  is a lower bound only where κ ≥ 0 (locally convex geometry, G2). Where the geometry is concave, κ < 0 and
  max(κ_lb, 0) = 0 > κ: the term then matches the shipped row's own κ = 0 assumption but is **not conservative**. A
  valid lower bound would keep κ_lb (or a convexity-independent bound) when it is negative, which tightens the row.
  The wording "lower bound" in this record and in the `utils/hocbf_terms.py` docstring ("never be more permissive
  than the true second derivative") must be read with this restriction. Code and docstring unchanged at the user's
  request (no implementation changes in the replication step); a concave-geometry treatment is pending with option 3.
- The cap is G1. If the perceived point lies on the true surface, the perceived d_ctr ≥ the true axis distance, so
  the cap is conservative (D, under that visibility assumption).
- Only rows whose tracked velocity is in ḣ (`enable_vobs_in_hdot` gate, confirmed track) get it: v_rel needs v_o.
  Untracked, memory, self-collision and joint-limit rows are unchanged.

**Assumptions (each can fail):**

| # | Assumption | Failure mode |
|---|---|---|
| A1 | The obstacle translates rigidly (no rotation, no deformation) | A rotating / articulated limb adds ω-terms to ṅ̂ |
| A2 | The perceived closest point follows the true one smoothly within the window | Argmin jumps between surface patches; identity changes reset the window (V) |
| A3 | The rate at the window centre (≈ W/2 = 0.15 s old) represents the current one | κ falling faster than the confidence margin; measured below (§2) |
| A4 | Residuals are independent, homoscedastic | EMA-correlated noise understates se (I) |

### 1.4 Obstacle-acceleration term (`hocbf_obstacle_accel`)

- **`bound` (robust, used in run C).** With a **declared** ‖a_o‖ ≤ a_max: L_a = −a_max on every tracked row. Exact as a
  bound for every n̂ (D). The bound is a **modelling assumption on the obstacle class**, not a measurement. In run C,
  a_max = 0.25 m/s²: the scenario's scripted ball peaks at Aω² = 0.60·(2π/10)² = 0.237 m/s² (V, `scenarios.yaml`), so
  the assumption holds **by construction of the test**; it would not hold for a human hand (several m/s²).
- **`estimate` (directional, uncertainty-aware; implemented, not run).** L_a = clip(−n̂ᵀâ − 1.96σ_a, −a_max, 0) with â
  the tracker's Kalman acceleration (on the wire) and σ_a its 1-σ uncertainty. **P_aa is not on the wire**; the only
  value the perception chain can justify is its own model's steady state: σ_a = 0.64 m/s² (D, Riccati iteration of
  the CA model with q_jerk 2.0, σ_meas 0.01 m, 30 Hz; `obstacle_tracker.py`). Then −n̂ᵀâ − 1.96·0.64 < −0.25 whenever
  |n̂ᵀâ| < 1.0 m/s², i.e. **the estimate is never tighter than the bound** in this scenario (unit-tested). Capped at 0:
  â is one perception latency old and no jerk bound is available to certify a relaxation.
- **Directional box bound** (per-axis |a_o,ⱼ| ≤ āⱼ ⇒ L_a = −Σⱼ|n̂ⱼ|āⱼ): not implemented. Its only use here would be
  "the ball moves along y", which is scenario knowledge, not perception.
- No numerical differentiation anywhere.

## 2. Offline check on the recorded S02 (A-arm recording of 2026-12-14), before any run

`scripts/k_offline.py`: the estimator on the perceived messages the filter received, scored against truth (sphere of
the recorded ball; robot CP velocity from truth in place of J_p q̇). Tracked ball rows with perceived gap < 0.30 m (R):

| Quantity | W = 0.20 s | W = 0.30 s |
|---|---|---|
| Rows / with a fit | 4594 / 4430 | 4594 / 4435 |
| κ_true p5 / p50 / p95 [m/s²] | 0.008 / 0.188 / 0.512 | same |
| κ̂ p5 / p50 / p95 | −0.033 / 0.155 / 0.508 | 0.002 / 0.153 / 0.465 |
| σ p50 | 0.077 | 0.058 |
| L_κ > 0 (active) | 47 % | 62 % |
| **L_κ > κ_true** (bound violated, at receipt time) | **0.24 %** (excess p95 0.056) | **0 %** |
| Σ L_κ / Σ κ_true | 0.23 | 0.31 |

Window W = 0.30 s chosen from this check (two values, offline only). Acceleration on the same rows: true −n̂ᵀa_o
p5/p50/p95 = −0.115 / 0.021 / 0.145 m/s², |max| 0.214; tracker estimate error SD **0.053 m/s²** (R, ground truth),
i.e. 12× smaller than the model's own σ_a = 0.64 — the estimator is better than it can certify, and the 0.053 figure
is a ground-truth calibration, not usable as a controller input.

## 3. Implementation (all opt-in, defaults off)

| File | Change |
|---|---|
| `utils/hocbf_terms.py` (new) | `normal_rate_fit`, `geometric_kappa_lower_bound`, `obstacle_accel_lower_bound`, `t975` |
| `utils/cbf_state_rows.py` | Per-row bounds on tracked rows, added to the κ slot; per-CP normal history reset on identity change; diagnostics `diag_r10_*` |
| `utils/logging_utils.py` | CBFDIAG field `r10=geo/ngeo/acc/nacc/krow`, only when a flag is on |
| `utils/config.py`, `config/fr3_control.yaml` | `hocbf_geometric_term` (off/measured), `hocbf_geometric_window_s` (0.30), `hocbf_obstacle_accel` (off/bound/estimate), `hocbf_obstacle_accel_max` (0.0), `hocbf_obstacle_accel_sigma` (0.64) |
| `nodes/cbf_safety_filter.py` | Start-up checks: exclusive with `enable_curvature_term`; a_max > 0 required when on |
| `test/test_hocbf_terms.py` (new), `test/_cbf_builder_harness.py` | 26 tests (§4) |

Per-run selection: `R5_FILTER_PARAMS` (global `SetParameter`, harness `r5_wrap.launch.py`); no launch file changed.

## 4. Tests

`test/test_hocbf_terms.py` (26): ḧ decomposition vs finite differences on a sphere with an accelerating obstacle;
G1/G2 on random spheres; exact slope on linear data; noise-free sphere pass (0.9 κ_true < L_κ ≤ κ_true); plane and
concave surface → 0; coverage under normal noise (< 5 % of 2000 draws above truth); P_vv only lowers the bound;
forged slope capped; acceleration bound valid for every admissible a_o; estimate bracketed and never tighter than
the bound at σ_a = 0.64; builder: flags off → `kappa is None`; geometric on → RHS shifted by exactly L_κ, other arrays
bit-identical; acceleration only on tracked rows; terms add; yaml defaults off.

## 5. Runs and results (R, n = 1 per configuration)

**Protocol.** `pentagon_lateral_osc` (ball R = 0.06 m oscillating along y, A = 0.60 m, T = 10 s), scene `diag`, seed 0,
30 s, condition `full`, RTF 0.3, QP 100 Hz, State Governor ON, d_safe = 0.10, go-around off, TPPC v0 on in all three
(`r5_cell.py` arms T / TG / TGA). One build for all three (install = source after the R10 edit, `logs/working_tree.patch`
SHA-256 `2bce9d1e…9a48`). A was **re-run** rather than reusing S02 (2026-12-14): S02 ran on an older install (before
R7–R9 and R10), so identity of configuration could not be shown. Live parameters read back from the running filter
(`cell_result.json` `live_params`). Ground truth used for evaluation only.

| Metric | A: v0 (X01) | B: v0 + κ (X02) | C: v0 + κ + a_o bound (X03) |
|---|---|---|---|
| Min truth clearance [m] (control point, t) | **0.0996** (link5#0, 15.03 s) | 0.119 (link5#1, 15.30 s) | 0.174 (link8#2, 16.04 s) |
| Time below d_safe [s] | **0.053** (0.4 mm under) | 0 | 0 |
| Contact | no | no | no |
| Max unnecessary withdrawal (depth, outside threat/rejoin) [m] | 0.378 | 0.337 | 0.377 |
| Unnecessary off-path / depth > 5 cm [s] | 7.0 / 3.8 | 6.1 / 2.9 | 6.4 / 4.3 |
| Tracking error EE vs reference rms / p50 / p95 [m] | 0.368 / 0.250 / 0.665 | 0.376 / 0.249 / 0.652 | 0.298 / 0.269 / 0.526 |
| On path (< 5 cm) / sector coverage | 34 % / 0.92 | 32 % / 0.92 | 30 % / 0.94 |
| Arc on path / net laps | 1.59 / 1.69 | 1.52 / 1.73 | 1.29 / 1.73 |
| Encounters (gap < 0.25 m): passed the ball / total; rejoin [s] | 1 / 3; 1.6, 2.8, 0.0 | 1 / 3; 1.0, 3.8, 0.0 | 2 / 4; 1.5, 3.6, 1.6, 1.6 |
| Off-path time in rejoin windows [s] | 4.4 | 4.0 | 6.5 |
| Joint jerk ‖Δq̈_safe‖/Δt p50 / p99 [rad/s³] | 9.2 / 122 | 10.5 / 149 | 9.8 / 148 |
| Largest family slack, every tick: max / p99 / ticks > 1e-3 / ∫ [s] | 0.55 / 0.37 / 1211 / 0.43 | 0.62 / 0.25 / 1334 / 0.33 | 1.20 / 0.28 / 1455 / 0.32 |
| QP rate [Hz] / RTF | 100.0 / 0.299 | 99.93 / 0.298 | 99.93 / 0.299 |
| κ term: CBFDIAG lines with any row > 0 / max per line p50, p95, max [m/s²] | – | 68 % / 0.08, 0.32, 0.41 | 72 % / 0.10, 0.33, 0.50 |
| κ on the d_min row: lines > 0 / p95 | – | 14 % / 0.09 | (combined with a_o, below) |
| a_o term: lines with a tracked row carrying −0.25 / d_min row < 0 | – | – | 99 % / 27 % (net d_min-row term never > 0) |
| κ bound vs truth (offline on this run, gap < 0.30) | – | > truth on 1 of 5316 rows (+0.004) | 0 of 3709 |

**Equivalent barrier shift.** A term L in the RHS is worth L/k₀ of h̄: κ (0.1–0.5 m/s² when active) ≈ 0.4–2 cm of
relaxation; the a_o bound (−0.25) ≈ 1 cm of tightening (D, k₀ = 25).

### 5.1 Reading (labels as marked)

- **Safety.** A violated d_safe by 0.4 mm for 53 ms (R; F-8-181). B and C did not. **This is not evidence that B or C
  is safer:** S02 — the same A configuration on the 2026-12-14 build — had 0.143 m; A vs S02 differ by 4.3 cm, which
  is larger than any plausible direct effect of either term (≈ 1–2 cm of h̄) and matches the documented single-seed
  spread σ ≈ 2.27 cm (`R5_E0_DECOMPOSITION.md` §2.5). The A/B/C clearance ordering is therefore attributed to
  trajectory divergence, not to the terms (I).
- **Geometric term.** The lower bound held against truth on 13,460 rows in three recordings (0 excess on 9,144 rows
  of S02/X03, one row +0.004 m/s² in X02) and recovered 27–31 % of the true κ (R). On the binding (d_min) row it was
  positive on only 14 % of the diagnostic lines (p95 0.09 m/s² ≈ 4 mm of h̄): small, as E0 predicted (§2.5 there).
  Unnecessary withdrawal and its duration were slightly lower in B (0.34 vs 0.38 m; 2.9 vs 3.8 s), jerk p99 higher
  (149 vs 122); none of these differences is distinguishable from run-to-run variation at n = 1 (I).
- **Obstacle-acceleration bound.** Active on 99 % of lines (every tracked row), on the binding row 27 %. C had the
  largest clearance and two passes past the ball, but also the lowest on-path arc (1.29 laps) and the longest rejoin
  time (6.5 s); its slack peak was the highest (1.20). As a constant 1 cm tightening it is expected (D) to bias towards
  conservatism, which the arc/rejoin numbers are consistent with; the n = 1 data cannot separate that from variance.
- **Directional / uncertainty-aware alternatives.** With the only σ_a the perception chain can justify (0.64 m/s²), the
  estimate mode equals the bound whenever |n̂ᵀâ| < 1 m/s² (D; offline |n̂ᵀâ| ≤ 0.21 here). A directional box bound would
  need scenario knowledge. Neither can reduce the conservatism defensibly with the information on the wire. Measured,
  the tracker's â is far better than it certifies (error SD 0.054–0.056 m/s² in X02/X03 vs 0.64): publishing a
  calibrated P_aa (message change, not done) is the only route found to an uncertainty-aware term.
- The numerically differentiated truth acceleration peaks at 0.265 m/s² in X02, above the analytic 0.237 of the law:
  an artefact of differentiating the recorded truth velocity, used for scoring only (I).

### 5.2 Recommendation

| Term | Keep? | Why |
|---|---|---|
| Geometric κ lower bound (`hocbf_geometric_term: measured`) | **Keep as opt-in, do not make default** | Mathematically justified (no shape assumption, statistically valid lower bound, universal cap), held against truth in closed loop. Effect small (mm-scale on the binding row); behavioural benefit not shown at n = 1. Before any default: replicated seeds and a scene with tracked non-convex / flat obstacles. |
| Obstacle-acceleration bound (`hocbf_obstacle_accel: bound`) | **Keep as opt-in research switch only; do not adopt** | Exact only under a declared a_max that here comes from the scripted scenario. For a human hand (several m/s²) it would tighten every tracked row by ≈ 10–20 cm of h̄ — prohibitive. No defensible way to reduce it with current perception outputs. |
| `estimate` mode | Do not use | Dominated by the bound at the model's own σ_a. |

No configuration is adopted; every default is unchanged (yaml `off`). No formal safety guarantee is claimed: the
bounds certify the true ḧ only for the perceived h and ḣ, under A1–A4 and the declared a_max, and do not cover
perception blindness, latency or the dilation/visibility offsets (F-8-165, F-8-168, F-8-178).

### 5.3 Artefacts

- Videos (1× sim time, same camera, episode-aligned 30 s): `videos/A_X01_moving_s0_T.mp4`,
  `videos/B_X02_moving_s0_TG.mp4`, `videos/C_X03_moving_s0_TGA.mp4`, `videos/ABC_comparison_seed0.mp4` (renamed from `ABC_comparison.mp4` on 2026-12-15, + `_sync.json`).
- Metrics: `analysis/r10_metrics.jsonl` (`scripts/r10_metrics.py`), offline κ/a_o checks `analysis/k_offline_X02_X03.jsonl`
  and §2 (S02). Cells: `container/cells/X0{1,2,3}_*`. Logs: `logs/batch.log`, `logs/render.out`.
- Tests: `test_hocbf_terms.py` 26/26; full `franka_experiments` suite 2434 passed / 35 failed / 9 skipped, failing set
  identical (ID by ID) to the C-094 known set.

## 6. Option 1: two more matched seeds (2026-12-15, user request; R, n = 3 per configuration)

**Protocol.** Unchanged code, install and parameters; arms T / TG / TGA on seeds 1 and 2 (cells Y01–Y06), same runner,
30 s, all valid, QP 99.8–100.0 Hz. In `pentagon_lateral_osc` the seed changes **only** the start phase within one
camera frame (≤ 11 ms; `scenario_catalog.resolve`, no `jitter_m`): obstacle law, q0 and everything else are identical.
Seed 0 = X01–X03 (§5). No tuning, no code change.

| Metric (seed 0 / 1 / 2) | A: v0 | B: + κ | C: + κ + a_o bound |
|---|---|---|---|
| Min truth clearance [m] | **0.100** / 0.152 / 0.167 | 0.119 / 0.177 / 0.172 | 0.174 / 0.198 / 0.188 |
| Time below d_safe [s] / contact | **0.053** / 0 / 0; none | 0 / 0 / 0; none | 0 / 0 / 0; none |
| Passes past the ball (side at crossing) | under / under, over / under, front | under / under, front / under, over | under, over / under / under, front |
| Max unnecessary withdrawal [m] | 0.38 / 0.38 / 0.37 | 0.34 / 0.33 / 0.33 | 0.38 / 0.37 / 0.38 |
| Unnecessary depth > 5 cm [s] | 3.8 / 4.3 / 2.8 | 2.9 / 3.4 / 2.4 | 4.3 / 4.2 / 5.4 |
| Arc travelled on the path [laps] | 1.59 / 1.82 / 1.78 | 1.52 / 1.30 / 1.83 | 1.29 / 1.19 / 1.08 |
| On path (< 5 cm) | 34 / 40 / 39 % | 32 / 31 / 40 % | 30 / 28 / 26 % |
| Off-path time in rejoin windows [s] | 4.4 / 3.9 / 4.4 | 4.0 / 5.2 / 3.6 | 6.5 / 7.5 / 6.2 |
| Tracking rms [m] | 0.368 / 0.301 / 0.295 | 0.376 / 0.290 / 0.298 | 0.298 / 0.305 / 0.297 |
| Joint jerk p99 [rad/s³] | 122 / 113 / 140 | 149 / 138 / 130 | 148 / 140 / 150 |
| Slack max / ∫ | 0.55, 0.43 / 0.51, 0.14 / **31.2**, 3.34 | 0.62, 0.33 / **12.4**, 0.84 / 0.55, 0.13 | 1.20, 0.32 / 0.54, 0.20 / 1.86, 0.26 |
| QP tick wall ms p50 / p99 | 11.4, 32.9 / 13.1, 37.7 / 12.0, 34.0 | 12.3, 43.6 / 11.8, 45.0 / 12.5, 48.3 | 12.3, 43.7 / 12.3, 44.0 / 12.2, 43.4 |
| κ active (lines) / on d_min row > 0 | – | 68 / 72 / 69 % ; 14 / 20 / 20 % | 72 / 74 / 75 % ; 0 / 1 / 1 % |
| a_o on d_min row < 0 | – | – | 27 / 31 / 34 % |

(Side at crossing: hand − ball z > +0.08 m over, < −0.08 m under, else front; from `r6_behaviour.py`. The `net_laps`
figure is not used: the projected unwrap jumps by a full lap in A s1/s2, the same defect recorded for T01, C-100.)

### 6.1 Reading

- **Clearance (R).** Ordering C > B > A in 3 of 3 seeds (one A/B tie within 5 mm at s2). C − A = +7.5 / +4.6 / +2.1 cm. If
  the three were exchangeable, C largest in all three seeds has probability 1/27: a **signal**, n = 3. Direction
  consistent with C's constant tightening; the size is 2–7× its direct barrier-equivalent shift (≈ 1 cm), so the
  closed loop does amplify it (the user's caution is confirmed, I).
- **Circumvention (R).** C does **not** consistently produce the over-the-ball manoeuvre: over-passes A 1, B 1, C 1 (of
  3 seeds each); passes per run identical in total (5 / 5 / 5). The seed-0 C video is one instance of a manoeuvre all
  three configurations produce sometimes.
- **Task cost of C (R).** Lowest on-path arc in 3/3 seeds (−0.30 / −0.63 / −0.70 laps vs A), lowest on-path fraction
  3/3, longest off-path rejoin time 3/3 (+2.1 / +3.6 / +1.8 s vs A), jerk p99 above A 3/3. Maximum withdrawal equal to A.
  **C is more conservative, not a better circumventer.**
- **B (R).** Clearance ≥ A 3/3, least unnecessary depth time 3/3 (2.9 / 3.4 / 2.4 vs A 3.8 / 4.3 / 2.8 s) and the
  smallest max withdrawal 3/3 (0.33–0.34 vs 0.37–0.38): consistent with κ relaxing the over-constraint on sideways
  motion (the mechanism predicted in §1). Progress mixed (−0.07 / −0.52 / +0.05 laps), jerk p99 above A 2/3.
- **Safety.** Only A s0 went below d_safe (F-8-181). Slack spikes occurred in A s2 (31.2) and B s1 (12.4), not in C;
  causes not analysed.
- **Computational cost (R + D).** QP rate unaffected; QP-tick wall p50 unchanged, **p99 +7…+14 ms in all six B/C
  runs vs all three A runs** (F-8-187). The per-row cost of the new functions is 41 µs (geometric) and 0.4 µs
  (acceleration) on the host, i.e. < 1 ms per 50 Hz rebuild for ~20 tracked rows; that the p99 growth comes from
  the rebuild competing with the QP tick under the GIL (cf. F-8-130) is Inferred, not measured.

### 6.2 Interaction with the TPPC tangent at the divergence (`scripts/r10_interact.py`, brief)

- **No clean attribution of the split time.** Hand trajectories of two arms first differ by 3 cm at 2.7–6.1 s; but
  the **same** A configuration run twice (S02 2026-12-14 vs X01, builds differing only in default-off code) already
  differs by 3 cm at 2.1 s and 10 cm at 6.5 s. Divergence time is at the nondeterminism floor (R).
- **Macroscopic split = a two-way choice at the second encounter (≈ 13.9 s) in seeds 1 and 2 (R, video-checked).**
  Outcome 1 (A s1, A s2, B s2): the arm reaches up and over the ball (hand ends 0.17 m above, 0.35 m behind); TPPC
  engaged 95 %, w ≈ 0.8, relative tangential speed vt ≈ 0.08 m/s (the hand moves with the ball). Outcome 2 (B s1, C s1,
  C s2): the arm stays upright, hand drawn in beside the ball, which passes; w ≈ 0.95, vt ≈ 0.36 m/s — the ball's own
  speed past a nearly still hand, **not** circulation. Seed 0 splits earlier (B vs C at 6.0 s).
- In the outcome-2 windows the new term on the binding row was +0.07 m/s² mean (B s1) and −0.05 (C s1, s2); in
  outcome 1 for B s2 +0.01. Inferred mechanism: C's −0.25 m/s² on every tracked row lowers the TPPC-preferred
  over-the-ball branch's feasibility margin at the moment the side is committed, tipping the choice toward waiting.
  Not verified (no counterfactual replay; the tangent vector itself is not logged, only its source, which is `goal`
  throughout).

### 6.3 Recommendation for TPPC development

- **Do not retain C as the basis for subsequent TPPC work.** Over three matched seeds it buys 2–7 cm of clearance
  with a consistent loss of task progress and longer rejoin, without more or better circumvention; and its
  acceleration bound is justified here only by scenario knowledge (F-8-183).
- **B (geometric term) is the more interesting of the two** for TPPC: less unnecessary withdrawal in 3/3 seeds with no
  safety cost observed, which is the behaviour TPPC exists to obtain. Keep it opt-in; the concave-geometry restriction
  (F-8-185) must be resolved (option 3) before it can be called conservative.
- The two-way branch at the second encounter matters more for the visible behaviour than either term; it is a TPPC
  side/commit question, not an HOCBF one.
- Options 2 and 3 remain pending.

Artefacts: `videos/{A,B,C}_{X0?,Y0?}_*.mp4` (9), `videos/ABC_comparison_seed{0,1,2}.mp4`; `analysis/r10_metrics_Y.jsonl`,
`behaviour.jsonl`, `timing.jsonl`, `interact_s{0,1,2}.json`; cells `container/cells/Y0?_*`; `logs/batch.log`, `renderY.out`.

## 7. PIECE: endpoint-piece self-collision rows on top of B (2026-12-15, user request; R, n = 1)

**Protocol.** Reference = X02 (B: TPPC v0 + `hocbf_geometric_term: measured`, acceleration term off, pair
self-collision rows), seed 0, reused. One new cell Z01 (arm `TGP`) = B + `self_collision_pieces: endpoints`; same
build, runner, scenario, seed, parameters (d_safe 0.10, `self_collision_row_margin` 0.02, governor, slack, 100 Hz QP).
**PIECE active at runtime (V):** live parameter read back `endpoints`; filter warning `EXPERIMENT
self_collision_pieces=endpoints`; up to 27 self-collision rows per tick (B: max 8). Obstacle path B vs B_PIECE
differs by ≤ 1.0 cm (start phase 20 ms apart, the episode alignment absorbs it).
**Confound (R).** My offline `r10_sc.py` job ran in the container during 77 s of Z01's 129 s wall time. Sim time
is paced (RTF 0.298 in both) and the QP rate held (99.67 Hz), but the wall-clock timing of Z01 is not clean.

Self-collision clearance = min over the non-excluded capsule pairs of the controller's own model, evaluated on the
**truth** joint angles (evaluation only); it matches the node's own `d_sc` to 1.6 / 1.8 mm (p95). "Binding" per tick
is not logged by the filter; the only per-tick evidence is sc rows present and sc slack > 1e-6 (a lower bound of
binding). Measuring binding exactly needs a logging change, not made.

| Metric | B (X02) | B_PIECE (Z01) |
|---|---|---|
| Min truth obstacle clearance / time < d_safe | 0.119 m (≈ 15.2 s) / 0 | 0.144 m (23.6 s) / 0 |
| Min self-collision clearance / time < 0.02 m | 24.9 mm (23.0 s, link2/link7) / 0 | 39.3 mm (10.6 s, link2/hand) / 0 |
| Passes past the ball | 1 (enc. 1, under) | 1 (enc. 1, under) |
| Max unnecessary withdrawal / time > 5 cm | 0.337 m / 2.9 s | 0.337 m / 2.4 s |
| Arc on path / on-path fraction / tracking rms | 1.52 laps / 32 % / 0.376 m | 1.86 laps / 41 % / 0.302 m |
| Off-path time in rejoin windows (enc. 2 rejoin) | 4.0 s (3.8 s) | 3.2 s (3.9 s) |
| Joint jerk p99 | 149 | 114 |
| Obstacle slack max / ∫ | 0.43 / 0.20 | 0.58 / 0.10 |
| Self-collision slack max / ∫ / ticks > 1e-6 | 0.002 / ≈ 0 / 4.0 % | < 0.0005 / ≈ 0 / 1.0 % |
| sc rows present / mean when present / max | 88 % / 2.5 / 8 | 84 % / 3.5 / 27 |
| QP rate; solve p50/p99; tick p50/p99 [ms] | 99.93 Hz; 2.9/13.9; 12.3/43.6 | 99.67 Hz; 3.2/16.3; 12.7/51.6 (confounded) |

### 7.1 Reading

- **Trajectories (R).** Hand within 3 cm of B until **14.2 s**, 10 cm at 15.2 s (second encounter). In 13.0–14.6 s
  B_PIECE had **no** extra self-collision rows (row count identical); extra piece rows occurred on 15 % of the
  episode, first at 2.2 s and 4.0–4.3 s, then 5–7 rows vs 2–3 from 14.6 s. The split is therefore not caused by piece
  rows active at the moment of the split (R); whether earlier piece rows seeded it cannot be told from run-to-run
  divergence (same-config A/A: 3 cm at 2.1 s, §6.2) (I).
- **Encounter 2 (video 13.8–16.8 s).** B folds the forearm down beside the ball (obstacle gap 0.119 m at ≈ 15.2 s);
  B_PIECE stays upright with the hand raised (gap ≥ 0.20 m), then comes down beside the ball at ≈ 16.4 s. The
  self-collision clearance is **7 cm in both** (B 7.2, B_PIECE 6.7 cm at 15.5 s) and sc slack is ≈ 0: the visible
  difference is not the piece rows holding the arm off a self-collision (R for the numbers, I for the reading).
- **Encounter 3 (22.5–25.5 s).** Different approach after the split; B_PIECE's closest obstacle approach (0.144 m).
- **Self-collision safety.** Neither run approached the 20 mm margin; B's 24.9 mm minimum is at 23.0 s, after the
  trajectories split, in a pose B_PIECE never visited. A higher sc minimum in one run is not evidence that PIECE
  improves self-collision safety here.
- **Behaviour.** B_PIECE is better on progress, tracking, rejoin, jerk and obstacle-slack integral in this run, but
  all except jerk fall inside B's own seed spread (§6: arc 1.30–1.83, tracking 0.290–0.376, gap 0.119–0.177);
  jerk 114 is below B's 130–149 (n = 1).
- **Cost.** Rows per tick up to 27 vs 8; solve p99 +2.4 ms, tick p99 +8 ms, confounded by the concurrent offline job.

### 7.2 Recommendation

PIECE does not materially change obstacle circumvention in this run and gave no measurable self-collision benefit (no
run came near the margin). Keep it **opt-in**, as the Stage 5 correctness fix of the non-smooth capsule minimum it was
built for, but **not as a lever for TPPC development**. Before using it in a TPPC configuration: a clean timing
measurement (27 rows vs the 8-row cap) and a scene that actually drives self-collision.

Artefacts: `videos/BP_Z01_moving_s0_TGP.mp4`, `B_vs_BPIECE_seed0.mp4`, `B_vs_BPIECE_annotated_full.mp4`,
`B_vs_BPIECE_annotated_encounters.mp4`, `B_vs_BPIECE_slowmo_enc2.mp4`, `B_vs_BPIECE_slowmo_enc3.mp4`;
`analysis/r10_metrics_Z.jsonl`, `piece_sc_timing.jsonl`, `series/`, `strips/`; scripts `r10_sc.py`, `piece_plots.py`,
`annot_piece.py`, `batchZ.sh`; cell `container/cells/Z01_moving_s0_TGP`.

## 8. Retreat Cap ablation on B (2026-12-16, user request; R, n = 1)

**Protocol.** Reference X02 (B, seed 0) reused: same build, runner, scenario and parameters. One new cell N01 (arm
`TGN`) = B + `retreat_cap_enabled=false` (global parameter override, `r5_wrap.launch.py`); nothing else changed
(link-speed rows, joint boxes, governor, slack, d_safe 0.10, sc margin 0.02, PIECE off, acceleration term off).
**Cap off at runtime (V):** live parameter `retreat_cap_enabled = False`; every CBFDIAG line of N01 (600/600) reads
`retreat=+0.000/0.000` (no cap rows), against 598/598 lines with cap rows in X02; slack_cap ≡ 0. No other job ran in
the container during N01 (the PIECE confound of §7 was avoided). Hand divergence B vs B_NO_CAP: 3 cm at 5.7 s, 10 cm
at 14.0 s.

**What is observable about the cap (and what is not).** The cap row is n̂ᵀJ(q̇ + q̈T) ≤ v_cap (T = 0.15 s), one per
kept obstacle row. Its **binding** is not observable: per-row a, v_cap and the q̈T term are not logged. Logged:
CBFDIAG `retreat=rtr/rtr_cap` (≈ 20 Hz) = max over cap rows of n̂ᵀJq̇ / min over cap rows of v_cap — possibly
different rows, and without the q̈T term, so rtr ≈ rtr_cap is an indication, neither necessary nor sufficient; and
/cbf_status slack_cap per tick. With the per-family quadratic slack, slack_cap > 0 at the optimum means some cap row
is tight in its relaxed form, i.e. the cap and another constraint (or the objective) conflict; it is not the same as
"the cap binds" (a cap row can bind at zero slack). Values below 1e-4 are solver tolerance (57 % of ticks > 1e-6,
4.1 % > 1e-4).

| Metric | B (X02) | B_NO_CAP (N01) |
|---|---|---|
| Min truth obstacle clearance / time < d_safe / contact | 0.119 m / 0 / no | 0.174 m / 0 / no |
| Passes past the ball (side) | 1 (enc. 1 under) | 2 (enc. 1 under, enc. 2 front) |
| Max unnecessary withdrawal / time > 5 cm | 0.337 m / 2.9 s | 0.34 m / 3.5 s |
| Max normal retreat speed (truth, CPs with gap < 0.30 m) | 0.264 m/s (13.2 s) | 0.444 m/s (16.9 s) |
| Arc on path / on-path fraction | 1.52 laps / 32 % | 1.34 laps / 30 % |
| Tracking rms | 0.376 m | 0.292 m |
| Off-path time in rejoin windows (enc. 2 rejoin) | 4.0 s (3.8 s) | 4.9 s (3.9 s) |
| Joint jerk p99 | 149 | 126 |
| Obstacle slack max / ∫ | 0.43 / 0.20 | 0.51 / 0.10 |
| Retreat-cap slack: ticks > 1e-3 / > 1e-2 / max / ∫ | 1.7 % / 1.6 % / 0.41 / 0.08 | none (no rows) |
| CBFDIAG lines with rtr ≥ 0.9·rtr_cap / ≥ rtr_cap | 5.0 % / 2.3 % | – |
| Min self-collision clearance (capsules, truth q) | 24.9 mm | 31.3 mm |
| QP rows per tick: mean / p50 / max | 55.6 / 56 / 78 | 33.3 / 36 / 53 |
| QP rate; solve p50/p99; tick p50/p99 [ms] | 99.93 Hz; 2.9/13.9; 12.3/43.6 | 99.93 Hz; 2.9/15.1; 12.6/50.0 |

### 8.1 Reading

- **Where the cap is close to restrictive in B (R).** rtr ≥ 0.9·rtr_cap in five short windows: 11.8–12.4 s
  (gap 0.38 m), 13.19 s (0.386 vs 0.389 m/s, gap 0.29 m, ball closing 0.27 m/s — the retreat just before the
  encounter-2 decision), 15.50 s (0.134 vs 0.135, gap 0.125 m), 22.6–22.9 s (0.44 vs 0.40, gap 0.32 m),
  25.6–26.0 s (0.26 vs 0.12, gap 0.16 m).
- **Cap–HOCBF conflict (R).** Material cap slack (> 1e-2) occurs almost only at 22.26–22.70 s: slack_cap up to 0.41
  **together with** obstacle slack 0.43, gap 0.32 m, ball closing 0.36 m/s: the barrier demanded a faster retreat than
  the cap allowed, and both relaxed. Plus a 0.017 blip at 15.57 s. Without the cap the obstacle-slack integral
  halved (0.20 → 0.10); its peak rose (0.43 → 0.51, isolated spikes at 15.6, 16.1, 16.7, 17.0 s).
- **Encounter 2 (video 13.5–16.5 s).** B holds back on the near side of the ball (closest 0.119 m at ≈ 15.2 s);
  B_NO_CAP retreats faster (up to 0.44 m/s at 16.9 s) and its hand crosses in front of the ball (hand − ball y from
  +0.43 to −0.26 m at 13.5–16.5 s) while keeping 0.18 m or more. **Observed, not shown causal**: the runs already differ by 3 cm at
  5.7 s, and B itself passes at encounter 2 in seeds 1 and 2 (§6: under+front, under+over). That B was at its cap
  at 13.19 s, just before the side was chosen, is consistent with the cap having tipped B toward holding back
  (Inferred, no counterfactual replay).
- **Withdrawal and task (R).** Removing the cap allowed faster but not deeper retreat (max unnecessary withdrawal
  equal); unnecessary-withdrawal time +0.6 s; tracking better, on-path arc lower, rejoin longer: **mixed**, and every
  figure inside or at the edge of B's seed spread (§6: gap 0.119–0.177, arc 1.30–1.83, tracking 0.290–0.376,
  depth time 2.4–3.4 s); jerk 126 just below B's 130–149.
- **QP simplification (R).** 40 % fewer rows per tick (mean 56 → 33), no safety loss in this run. Wall-time p99 is
  not lower (50.0 vs 43.6 ms): tick p99 varies by ±7 ms between runs of one configuration (§6.1), so this
  run does not resolve a timing effect of the row count.

### 8.2 Recommendation

- The cap is a heuristic rate limit (proportional to v_obs, ramped by distance); with TPPC + HOCBF it rarely comes near
  restricting the solution (≤ 5 % of lines), and the one material episode is a **conflict** with the obstacle barrier,
  resolved by slack. Removing it simplified the QP by ~40 % of rows and caused no safety degradation in this run.
- **Candidate for removal from the TPPC configuration** (default unchanged; not adopted). Before removing it: (a) a
  fast-approach scenario, since the cap's stated purpose is to stop violent retreat from a slow obstacle and here
  retreat speed rose 0.26 → 0.44 m/s (still far below the link-speed rows' and the cap's own 1.1 m/s ceiling);
  (b) more than one seed.
- **Replacement:** none is needed on this evidence. The Cartesian speed of every control point is already bounded by the
  link-speed rows and the joint velocity box. If a retreat-rate limit turns out to be wanted, it should come from an
  explicit requirement (e.g. a speed bound tied to separation distance, ISO/TS 15066-style) rather than this
  heuristic.

Artefacts: `videos/NC_N01_moving_s0_TGN.mp4`, `B_vs_BNOCAP_seed0.mp4`, `B_vs_BNOCAP_annotated_full.mp4`,
`B_vs_BNOCAP_annotated_encounters.mp4`, `B_vs_BNOCAP_slowmo_enc2.mp4`, `B_vs_BNOCAP_slowmo_enc3.mp4`;
`analysis/nocap_a.jsonl`, `nocap_cap.jsonl`, `capseries/`, `capstrips/`; scripts `r10_cap.py`, `cap_plots.py`,
`batchN.sh`; cell `container/cells/N01_moving_s0_TGN`.

## 9. Decision: B_NO_CAP becomes the TPPC reference configuration (2026-12-16, user, D-8-3)

The user adopted B_NO_CAP (§8) as the reference for TPPC development: TPPC v0, `hocbf_geometric_term=measured`,
obstacle-acceleration term off, PIECE off, State Governor on, `retreat_cap_enabled=false`, everything else unchanged.
The Retreat Cap implementation is kept for reproducibility and ablations; global and hardware defaults are unchanged;
no replacement mechanism. Specification, launch recipe (harness arm `REF` = `TGN`) and the lightweight verification
(no cap rows when disabled; the cap slack column is zero in G and does not influence q̈*):
`TPPC_REFERENCE_CONFIG.md`. Broader validation (fast approach, seeds, other scenarios) remains pending.

## 10. Link Speed Cap ablation on REF (2026-12-16, user request; R, n = 1) — SAFETY VIOLATION, not adopted

**Protocol.** Reference N01 (REF = B_NO_CAP, D-8-3) reused; same build, runner, scenario, seed. One new cell S01
(arm `REFNS`) = REF + `link_speed_rows_enabled=false`. That single switch removes **every** task-space speed row:
the rows are emitted per kept obstacle control point (`ConstraintBuilder`, `spd_pts`), and each row's limit is
min(obstacle term 1.0·clearance/d_safe, self-collision term d_sc_min/0.20 s, 1.3 m/s), so the obstacle-related and the
self-collision-related caps live in the **same** rows. The ISO reduced-speed row also needs `spd_pts`, but ISO is off.
`link_speed_reaction_s` stays in use as the uncertainty margin's latency (unchanged).
**Runtime (V):** live `link_speed_rows_enabled = False`, `retreat_cap_enabled = False`, every other live parameter
as REF. 610/610 CBFDIAG lines read `vlink=+0.000/0.000` and `retreat=+0.000/0.000`, against 341 lines with speed
rows in N01. slack_spd ≡ 0. No concurrent job.
**Slack decoupling (D + R):** `scripts/ref_spd_off_check.py`: speed rows on 2 → off 0, other rows bit-identical, the
G_SPD slack column all zero in G, q̈* identical for ρ_spd = 1 / 1e-3 / 1e4 and with the column removed, s_spd* = 0
(PASS).

| Metric | REF (N01) | REF_NO_SPEED (S01) |
|---|---|---|
| Min truth obstacle clearance / time < d_safe / contact | 0.174 m / 0 / no | **0.087 m / 0.355 s** / no |
| Min self-collision clearance / time < 0.02 m | 31.3 mm / 0 | 31.6 mm / 0 |
| Passes past the ball | 2 (enc. 1 under, enc. 2 front) | 2 (enc. 1 under, enc. 2 under) |
| Tangential speed near the obstacle, mean / max (truth, gap < 0.30 m) | 0.277 / 0.63 m/s | 0.224 / 0.90 m/s |
| — during encounter 2 (12–18.5 s), mean | 0.329 m/s | 0.179 m/s |
| Max Cartesian point speed (truth) | 0.521 m/s | 0.579 m/s |
| Max unnecessary withdrawal / time > 5 cm | 0.34 m / 3.5 s | 0.365 m / 1.9 s |
| Arc on path / on-path fraction / coverage | 1.34 laps / 30 % / 1.00 | 1.51 laps / 37 % / 0.97 |
| Tracking rms | 0.292 m | 0.296 m |
| Off-path time in rejoin windows | 4.9 s | 4.1 s |
| Joint jerk p99 | 126 | 175 |
| Obstacle slack max / ∫ | 0.51 / 0.10 | **6.36 / 1.72** |
| Self-collision slack max / ∫ | 0.0003 / ≈ 0 | 0.0003 / ≈ 0 |
| Link-speed slack max / ∫ / ticks > 1e-3 | 0.22 / 0.065 / 12.7 % | none (no rows) |
| QP rows per tick mean / max | 33.3 / 53 | 23.7 / 32 |
| QP rate; solve p50/p99; tick p50/p99 [ms] | 99.93 Hz; 2.9/15.1; 12.6/50.0 | 99.70 Hz; 3.2/16.3; 13.5/50.3 |

### 10.1 The violation and its proximate cause (R)

- **17.03–17.38 s, control point `fr3_link5#1`, min 0.0867 m at 17.25 s** (no contact). In that window perception
  reported link5 at 0.12–0.20 m (`/cbf/per_link_distances`, all valid) while truth was 0.087–0.10 m: the clearance was
  **over-estimated by 3–4 cm**. The filter's own d_min stayed ≥ 0.094 m on other links. The barrier never saw the
  violation.
- **13.04–13.61 s, phantom proximity:** perception suddenly reported link7/link8 at 0.05–0.06 m while truth was
  ≥ 0.27 m. Over the same 0.1 s the identity-reset counter jumped 415 → 477. Up to 17 rows were violated and obstacle
  slack reached 6.36. The command changed abruptly (‖q̈_safe − q̈_nom‖ up to 9.1) and the trajectories split (10 cm
  at 13.3 s).
- **Was it caused by removing the speed cap? Not demonstrated.**
  - At the violation, the point speeds (0.30–0.40 m/s) were below what REF's caps would have allowed at the
    *perceived* clearances: obstacle term ≥ 1.2 m/s, self-collision term ≈ 0.7 m/s.
  - The q̈T part of the row would have bound only above about 3.5 m/s² along the motion (D).
  - The violation occurred in a state reached only after the runs diverged.
  - The direct cause is a perception error (R). Whether the different motion without speed rows produced the
    perception errors (a different pose, self-mask, occlusion) is plausible but unverified (I).
  - **The run is unsafe and the configuration is not adopted.**

### 10.2 What the speed cap does in REF (R; binding not observable)

- Speed rows existed on 65 % of CBFDIAG lines. Logged max speed ≥ 0.9 × tightest cap on 16.9 % of lines, ≥ cap on
  5.9 %. The speed / cap ratio cannot detect binding: the row v̂ᵀJ(q̇ + q̈T) ≤ v_allow (T = 0.10 s) also limits
  **acceleration** along the motion while the speed is below the cap. Per-row a, v_allow and q̈T are not logged.
- **Obstacle vs self-collision term:** the tightest cap came from the **self-collision term** on 66 % of the lines with
  speed rows. Median d_sc was 0.084 m, i.e. a cap of ≈ 0.42 m/s on **every** control point. Example: 17.6–18.3 s, cap
  0.15–0.20 m/s with d_sc ≈ 0.03–0.04 m, speed slack up to 0.22.
- Speed slack > 1e-3 on 12.7 % of ticks; 38 % of those with simultaneous obstacle slack. Episodes:
  - 2.84–3.45 s, 0.094: the runs first differ by 3 cm at 3.08 s;
  - 15.59 s, 0.11, with obstacle slack 0.51;
  - 17.98–18.26 s, 0.22;
  - 22.12–22.65 s, 0.20, with obstacle slack 0.13.
- **Tangential motion:** removing the cap did **not** produce more tangential motion. Mean tangential speed near the
  obstacle was lower (0.22 vs 0.28 m/s; in encounter 2, 0.18 vs 0.33 m/s), with higher peaks (0.90 m/s) and higher jerk.
  Progress and on-path time improved and rejoin was shorter (R). All of these are single-run observations inside
  run-to-run variability, except the violation itself.

### 10.3 Recommendation

- **Do not remove the Link Speed Cap; REF stays as is** (no promotion was requested, and this run is unsafe).
- **Reformulate rather than remove.** The row bundles two different things:
  - The **obstacle anti-tunnelling term** (clearance / blind time) has a sampled-data justification. It could be
    replaced by an explicit sampled-data robustness margin on the obstacle HOCBF, derived from the measured blind time
    and point speed. That is a design study, not a parameter change.
  - The **self-collision term** caps every control point by the closest self-collision gap. It was the tightest
    limit two thirds of the time. It is the more heuristic part: it couples the whole arm to one pair's gap. Restricting
    it to the points of the near pair, or folding it into the self-collision HOCBF, is the candidate simplification.
  - Each would need its own ablation.
- The decisive problem this run exposed is **perception reliability** on link5/link7 in this pose (over- and
  under-estimation by 3–20 cm). That limits any claim about speed caps, in either direction.

Artefacts: `videos/NS_S01_moving_s0_REFNS.mp4`, `REF_vs_REFNOSPEED_seed0.mp4`, `REF_vs_REFNOSPEED_annotated_full.mp4`,
`REF_vs_REFNOSPEED_annotated_encounters.mp4`, `REF_vs_REFNOSPEED_slowmo_13s.mp4`, `REF_vs_REFNOSPEED_slowmo_17s.mp4`;
`analysis/nospeed_all.txt`, `spdseries/`, `spdstrips/`; scripts `r10_spd.py`, `spd_plots.py`, `perc_check.py`,
`ref_spd_off_check.py`, `batchS.sh`; cell `container/cells/S01_moving_s0_REFNS`.

## 11. State Governor ablation on REF (2026-12-16, user request; R, n = 1) — safe run, not adopted

**Protocol.** Reference N01 (REF, D-8-3) reused: same build, runner, scenario and seed. One new cell, **G01**
(arm `REFNG`), runs REF with the launch argument `state_governor:=false` → `state_governor_enabled=false`.
- That removes all three terms (velocity, singularity, self-collision) at once.
- There is no shadow governor, because `state_governor_diag` stays false.
- The Link Speed Cap is on and the Retreat Cap off, as in REF.

**Runtime (V):**
- The live parameters were `state_governor_enabled = False`, `zone_task_fade_enabled = False`,
  `link_speed_rows_enabled = True`, `retreat_cap_enabled = False`; geometric term measured; acceleration term off;
  PIECE off; d_safe 0.10.
- The CBFDIAG `gov=` field appears on 600/600 REF lines and on 0/596 G01 lines.
- No `GOVERNOR hold` log appears.
- **TPPC is the only active pre-QP shaping:**
  - zone `task=` < 1 on 0 lines (33 in REF, all from the governor's scalar fade);
  - `tan`, `esc`, `outr`, `ga` = 0 on every line of both runs;
  - TPPC weight > 0 on 71 % of lines in both.

Valid run: QP 99.9 Hz, RTF 0.298. The process deaths in the log come after the SIGINT shutdown, as in N01.

| Metric | REF (N01) | REF_NO_GOV (G01) |
|---|---|---|
| Min truth obstacle clearance / time < d_safe / contact | 0.174 m / 0 / no | 0.167 m / 0 / no |
| Min self-collision clearance (truth) / time < 0.02 m | 31.3 mm / 0 | 55.2 mm / 0 |
| Min σ_min (node) / lines < floor 0.05 / < governor band top 0.09 | 0.086 / 0 / 3 | **0.055** / 0 / 21 |
| Joint position margin min (truth) / violation | 0.078 rad (j4) / 0 | 0.078 rad (j4) / 0 |
| Governor velocity margin min (truth, 0.65 × envelope) / time < 0 | +0.045 rad/s / 0 | **−0.090 rad/s / 0.98 s** (j4 4.61–4.80 s, j2 16.36–17.14 s) |
| Reflex: worst velocity ratio to the firmware envelope / trips | 0.60 / 0 (PASS) | 0.73 / 0 (PASS) |
| Passes past the ball | 2 (enc. 1 under, enc. 2 in front) | 2 (enc. 1 under, enc. 2 **over**, z +0.15 m) |
| Tangential speed near the obstacle, mean / max | 0.277 / 0.63 m/s | 0.260 / 1.02 m/s |
| Max unnecessary withdrawal / time > 5 cm | 0.34 m / 3.5 s | 0.354 m / 2.6 s |
| Arc on path / on-path fraction / coverage | 1.34 laps / 30 % / 1.00 | 1.67 laps / 38 % / 1.00 |
| Tracking rms | 0.292 m | 0.282 m |
| Off-path time in rejoin windows | 4.9 s | 3.0 s |
| Joint jerk p99 | 126 | 113 |
| Slack max / ∫: obstacle | 0.51 / 0.096 | 0.44 / 0.106 |
| — joint limits (qlim) | 0.010 / 0.003 | **0.43 / 0.021** |
| — singularity | 0 / 0 | **0.047 / 0.008** (13.64–14.27 s) |
| — self-collision | ≈ 0 | ≈ 0 |
| — link speed | 0.22 / 0.065 | 0.21 / 0.052 |
| QP rows mean / max | 33.3 / 53 | 33.2 / 54 |
| QP rate; solve p50/p99; tick p50/p99 [ms] | 99.93 Hz; 2.9/15.1; 12.6/50.0 | 99.9 Hz; 2.7/13.5; 12.1/46.1 |

### 11.1 What the governor does in REF (R)

- **Active on 10.5 % of CBFDIAG lines**, in three windows:
  - 4.27–5.86 s: velocity term, then self-collision term; w down to 0.06;
  - 17.34–18.66 s: same sequence; w down to 0.09;
  - 23.72–23.84 s: singularity term, w ≥ 0.98, negligible.
- When active, the binding term was velocity 58 %, self-collision 35 %, singularity 5.5 %.
- **The "velocity" term is in fact joint-limit proximity (V + R).** At those times the truth joint speeds were only
  about 0.35 of the URDF limit. The term binds because the FR3 velocity envelope (`fr3_velocity_envelope`) shrinks as
  joint 4 approaches its lower limit (q4 = −2.89 and −2.99 vs −3.077).
- The joint-limit rows needed small slack at exactly those times (4.85–5.18 s, 17.74–17.92 s; max 0.010).
- **Size of the correction:** a scalar fade removes (1 − w)·|q̈_nom + k_brake q̇|, up to ≈ 7 rad/s² (estimate,
  p95 6.6 while active). That is as large as the QP's own correction |q̈_safe − q̈_nom| (max 7.3).
  - The directional mode removes at most that.
  - The TPPC bias magnitude is not logged, only its weight.

### 11.2 Without the governor (R; causation not demonstrated)

- **The state bounds hold, but through slack.**
  - Joint 4 (4.61–4.80 s) and joint 2 (16.36–17.14 s) went past the governor's 0.65 envelope, up to −0.09 rad/s. The
    executed speed reached 0.73 of the firmware envelope; the QP box is 0.70. No reflex trip.
  - The joint-limit rows used slack up to 0.43 (∫ 0.021), 7× REF's integral.
  - σ_min fell to 0.055, just above the 0.05 floor. The singularity rows took slack (0.047) at 13.64–14.27 s: the
    over-the-ball pass at encounter 2, with joint 6 near its envelope at 14.8 s.
  - The joint-limit and singularity rows are **soft** (slack), so they bound but do not guarantee these limits. What
    the governor does here is keep the task demand away from soft limits, which then rarely need slack.
- **Self-collision got better, not worse:** minimum 55 mm vs 31 mm.
  - REF's 31 mm happened **during** its own governor hold (17.98–18.66 s, sc binding).
  - So the governor did not prevent the self-collision approach; holding the arm in place may have contributed to it
    (I). This is the failure mode `state_governor_directional` was written for.
- **Task:**
  - more arc on path (1.67 vs 1.34 laps), shorter off-path time while rejoining (3.0 vs 4.9 s), lower jerk p99, less
    time withdrawn > 5 cm;
  - at encounter 2 the arm went **over** the ball instead of in front of it.
  - All of these are within REF-family run-to-run spread (rejoin 4.1–4.9 s, arc 1.34–1.51 over N01/S01; A/A divergence
    of 3 cm at 2 s). The obstacle clearance is essentially unchanged.

### 11.3 Recommendation

- **Keep the governor in REF for now. Do not adopt REF_NO_GOV** (not requested, and not shown to be better).
- **Replace it progressively with QP constraints; this is the direction the run supports.**
  - Its dominant term (velocity) duplicates a joint-limit-envelope problem the QP already models. The governor only
    fades the task early so that the **soft** joint-limit rows need no slack.
  - Grounded replacement: make the joint-position and velocity-envelope rows a **hard**, viability-based constraint
    (braking-distance / envelope bound as a hard row with a fallback), not a task fade.
  - Same reasoning for singularity: a hard σ_min row or a manipulability-aware TPPC direction, instead of fading the
    task.
  - The self-collision term was not protective in this run.
  - Each replacement is a separate step needing its own approval, and must be checked on a scenario that pushes joint
    4 and σ_min harder than this one.
- **Not demonstrated:**
  - that removing the governor is safe in general: one seed, and the soft state rows were used;
  - that it improves avoidance: one seed, inside variability.

Artefacts:
- Videos: `videos/NG_G01_moving_s0_REFNG.mp4`, `REF_vs_REFNOGOV_seed0.mp4`, `REF_vs_REFNOGOV_annotated_full.mp4`,
  `REF_vs_REFNOGOV_annotated_encounters.mp4`, `REF_vs_REFNOGOV_slowmo_{5s,14s,18s}.mp4`.
- Analysis: `analysis/nogov_all.txt`, `govseries/`, `govstrips/`.
- Scripts: `r10_gov.py`, `velmargin.py`, `gov_plots.py`, `batchG.sh`; `annot_piece.py` now takes `STRIP_H`, `STRIP_Y0`
  and `STRIP_AH` from the environment, with the old values as defaults.
- Cell: `container/cells/G01_moving_s0_REFNG`.

## 12. Decision D-8-4: REF_NO_GOV becomes the TPPC reference (2026-12-16, user)

The user adopted REF_NO_GOV (G01) as the experimental reference.
- **Effect:** State Governor off; TPPC the only pre-QP shaping; the QP owns safety and feasibility. Everything else
  is as in G01.
- **Superseded:** the D-8-3 reference (governor on), now harness arm `REF_C113`.
- **Unchanged:** global and hardware defaults.
- **Records:**
  - specification and verification: `TPPC_REFERENCE_CONFIG.md`;
  - full code-derived inventory of the running control problem (eight categories, formulation, pipeline,
    weaknesses): `TPPC_REF_ARCHITECTURE_AUDIT.md`.
- **Findings:** F-8-197 (configuration set outside the yaml), F-8-198 (unused slack columns), F-8-199 (redundant
  protections, and the soft-only safety rows).

## 13. Visual assessment of REF (D-8-4) on a static and a moving obstacle (2026-12-16, C-117)

**Request (user).** View the C-116 reference in two representative scenarios: a static ball on the path and a
moving ball crossing it. One seed each. Compare against the governor-on reference where a matching recording exists.
No change to code, parameters or defaults.

**Cells** (evidence `r10_hocbf_terms_20261215/`).

| Cell | Scenario | Configuration | Origin |
|---|---|---|---|
| R01 | `pentagon_on_path` (static ball r 0.05 at (0.4, −0.25, 0.45), on the circle) | REF, seed 0 | **new run** |
| G01 | `pentagon_lateral_osc` (moving ball) | REF, seed 0 | **reused**: same arm and build (V) |
| N01 | `pentagon_lateral_osc` | previous reference REF_C113 (governor on), seed 0 | reused, for comparison only |

- **Static comparison: none.** No governor-on static recording matches REF_C113. The older TPPC on-path runs had the
  Retreat Cap on, no κ term and an older build.
- **Runtime verification of R01 (V).**
  - Recorded sets, filter parameters, launch arguments and perception are identical to G01's.
  - The live read (`ros2 param get`) **timed out after 39 of 57 keys**, at the 30 s limit. All 39 equal G01's,
    including Retreat Cap off, link-speed rows on, PIECE off and the R10 terms.
  - The missing keys are confirmed from the run itself:
    - the launch passes `state_governor_enabled:=False`;
    - the filter's startup log shows `geometric=measured`, `obstacle_accel=off`, TPPC v0 and `d_safe=0.1 m`;
    - the `gov=` field is absent and `retreat=+0.000/0.000` on all 593 diagnostic lines.
- **Static passes.** `r6_behaviour.py`'s "crossed" test is undefined for a static ball, which has no motion axis.
  `scripts/ref_passes.py` counts instead the hand's phase on the circle passing the ball's phase in the direction
  of travel. A pass is successful when the truth gap stays ≥ 0.10 m within ±1.5 s.

**Results** (ground truth used for evaluation only; one seed each).

| | R01 REF static | G01 REF moving | N01 previous REF moving |
|---|---|---|---|
| Obstacle min gap (truth) / time < d_safe | 0.121 m / 0 s | 0.167 m / 0 s | 0.174 m / 0 s |
| Self-collision min / time < 0.02 m | 37 mm (link2/hand, 30.2 s) / 0 s | 55 mm / 0 s | 31 mm / 0 s |
| σ_min / time < 0.05 | 0.095 / 0 | 0.055 / 0 | 0.086 / 0 |
| Joint-limit violations (truth) | 0 (min margin 0.078 rad, j4) | 0 | 0 |
| Passes | 5 forward, all ≥ 0.121 m; 1 reversal at 25.3 s (net 4) | crossings at 4.5 s and 14.9 s; enc. 3 not crossed | crossings at 4.6 s and 14.2 s; enc. 3 not crossed |
| Hand phase progress (truth, net laps; nominal 5.0) | 3.54 | 2.73 | 1.73 |
| On-path arc (laps) / time on path / coverage | 1.01 / 23 % / 31 % | 1.67 / 38 % / 100 % | 1.34 / 30 % / 100 % |
| Tracking rms / p95 | 0.219 / 0.375 m | 0.282 / 0.529 m | 0.292 / 0.528 m |
| Rejoin | 2.37 / 2.55 / 2.40 s after passes 1–3; never after 4–5 | max 4.7 s (enc. 2) | max 3.9 s (enc. 2) |
| Max unnecessary withdrawal | 0 by the r6 rule (see note) | 0.354 m (2.6 s > 5 cm) | 0.34 m (3.5 s) |
| Jerk p99 [rad/s³] | 168 | 113 | 126 |
| Slack max: obstacle / sc / qlim / sing / speed | **1.388** / 0.011 / 0.338 / 0 / 0.096 | 0.444 / 0.0001 / 0.429 / 0.047 / 0.207 | 0.510 / 0.0003 / 0.010 / 0 / 0.220 |
| Obstacle slack ∫ / ticks > 1e-3 | 0.245 / 31 % | 0.106 / 34 % | 0.096 / 34 % |
| TPPC engaged (CBFDIAG w > 0) | 82 % | 71 % | 72 % |
| QP rate / RTF | 99.8 Hz / 0.299 | 99.9 Hz / 0.298 | 99.9 Hz / 0.298 |

Notes:
- **Withdrawal (R01).** The r6 rule counts any off-path time near the ball as threat-driven, and a ball sitting on
  the path is always "near". So 0 here does not mean that the static detours are small.
- **Slack.** The slack and cap/ssb columns are dead in REF (F-8-198).

**Reading.**
- **Static (R01).** Every pass is safe (≥ 0.121 m). The manoeuvre is a large detour, though:
  - each pass pulls the hand 0.24–0.32 m off the circle, mostly toward the base (depth 0.22–0.31 m);
  - TPPC is at w = 1 for about 4 s of each 6 s lap;
  - the hand is on the path only 23 % of the time and visits 31 % of the circle within 5 cm.
- **Pass 4 (23.3 s) is followed by a reversal at 25.3 s.** This is the run's largest obstacle slack (1.39 at
  ≈ 23.7 s) and biggest off-path excursion (0.35 m at 25 s). The hand then re-passes at 29.0 s.
- **Moving.** Without the governor, REF behaves as recorded in §11:
  - same encounters, a different path at encounter 2 (over the ball rather than in front);
  - lower jerk, more progress;
  - joint-limit and singularity slack used where the governor used to act.
- **Static vs moving obstacle slack.** The static scenario demands far more obstacle slack than the moving one
  (max 1.39 vs 0.44, ∫ 0.245 vs 0.106). With all safety rows soft (F-8-199), this is the scenario that leans hardest
  on the slack prices.

**Videos** (`videos/refviz/`):
- individual: `REF_static_onpath_s0_R01.mp4`, `REF_moving_s0_G01.mp4`;
- annotated, full / encounters: `REF_static_annotated_{full,encounters}.mp4`, `REF_moving_annotated_{full,encounters}.mp4`;
- slow motion (4× slower): `REF_static_slowmo_{pass1,reversal}.mp4`, `REF_moving_slowmo_enc2.mp4`;
- comparison with the governor-on reference (moving only): `REFC113_vs_REF_moving_s0.mp4`,
  `REFC113_vs_REF_annotated_{full,encounters}.mp4`, `REFC113_vs_REF_slowmo_{enc1,enc2}.mp4`.

All are rendered from Gazebo state playback with the R6 fixed camera, at 1× sim time unless slowed. The nominal path
is drawn as green dots (`render_ref.sh`, visualisation only). G01 and N01 were re-rendered for this; the earlier raw
renders are in `videos/raw/pre_refviz/`. Overlay panels:
- truth obstacle clearance;
- truth self-collision clearance;
- hand distance from the nominal circle;
- TPPC weight;
- σ_min;
- obstacle slack;
- state-family slacks.

**Limits.** n = 1 per scenario; run-to-run spread is known to be comparable to the moving-scenario differences
(§6, §11). The live parameter read is incomplete for R01 (39 of 57 keys); the remaining keys are covered by the
launch arguments and startup logs.
