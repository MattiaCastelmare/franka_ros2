# R3 — opt-in computational optimisations of `cbf_safety_filter` (`compute_opts`, 2026-12-01, C-092…C-094)

**Approval.** The user's message of 2026-12-01, step 2: "Implement and validate O2, O3, O5, O6, O7, O8
and O9 incrementally, with independent regression checks for each optimization. Preserve the
mathematical formulation, safety constraints and solver tolerances." The same message forbids
changing production defaults, touching `humble-mattia`, pushing, or starting Stage 6.

**Branch.** CLAUDE.md asks for one branch per refactoring step, but also forbids switching branches.
The optimisations act on code that exists **only** in the uncommitted Stage 5/5x tree of
`experiment/cbf-reactivity`:

- `cbf_qp_rows.py` (P2) is untracked;
- the P4 and PIECE paths are uncommitted.

They were therefore added in that working tree, opt-in and default off, following the Stage 5
precedent. **Nothing is committed.**

**Switch.** `compute_opts` (`fr3_control.yaml`, type str, default `''`) takes a comma-separated subset
of `o2, o3, o5, o6, o7, o8, o9`, or `all`. Unknown tokens refuse to start the node
(`utils/compute_opts.py::parse_compute_opts`). For Gazebo runs it is on the `stage5_set:=` allow-list
of `gz_cbf_stack.launch.py`. The empty default runs every historical code path unchanged (V, §3).

O1 (single executor) is an existing key (`executor_mode`) and has no code. O4 (dense active-set QP),
O10 and O11 were not requested.

---

## 1. What each optimisation does, and why it is exact

| Token | Files | Change | Equivalence argument | Label |
|---|---|---|---|---|
| `o2` | `utils/cbf_qp_rows.py` (`RowSlackQP._zero_slack_certificate`, lexicographic branch of `solve`) | Before stage A, test two candidates: clip(target, lb, ub) and the previous command (only if inside the box). A candidate is a certificate if it satisfies **every** normalised barrier row exactly (`Âx ≥ b̂`, no tolerance). If one passes, stage A is skipped and ŝ* = 0. Stage B gets the bound the formulation defines for ŝ* = 0: barrier slack ≤ δ (= `cbf_lex_delta`, unchanged), warm-started at the certificate. | Stage A minimises Σŝ ≥ 0 over the physical box. A feasible point with zero slack proves the optimum is 0. Stage B's bound is then ŝ ≤ 0 + δ + LEX_REL·0 = δ, exactly what the original builds from a stage-A optimum of 0. The original obtains ŝ* from OSQP to tolerance (≈ 1e-5); o2 uses the exact value. Off when torque-rate rows (P3) are on. | D + V (unit tests) |
| `o3` | `cbf_qp_rows.py` (`_bucket`, `_size_capacity`, `BUCKETS`, `SHRINK_DWELL`) | P2 capacity R is set to the bucket of n_c (8, 16, 24, 32, 40, 48, 56, 64, 80, 96, 112, 128, then doubling). It grows at once and shrinks after 50 consecutive ticks below the next lower bucket. One OSQP instance is cached per (stage, R). | Padded rows are inert in both stages: â = 0, l = −∞, u = +∞, ŝ ∈ [0, 0]. The optimum is the same for any R ≥ n_c. Iterates differ (different KKT size), but stay within the unchanged eps_abs/eps_rel. | D + V |
| `o5` | `utils/evasion_direction.py::lateral_direction(fast=True)`; `utils/cbf_state_rows.py::_median_exact` | (a) The 72-candidate lateral-direction search is scored in one array operation, with the same candidates, the same score and the same sequential "> best + 1e-12" selection. (b) The obstacle-velocity median is taken by sorting (same value as `np.median`). **Subset of O5:** the full vectorised obstacle-row rebuild (profiling §5) was *not* implemented. | Same arithmetic per candidate; the selection loop is unchanged. A median of sorted values equals `np.median`'s partition result. | V (bit-identical, 500 random cases) |
| `o6` | `utils/kinematics.py::CBFKinematics` (`frame_cache`) | Pinocchio frame quantities (frame Jacobian, its time variation, frame angular velocity) are cached per frame between two `update()` calls. The point arithmetic is unchanged. | Same Pinocchio call, same arguments, same state; the cache is invalidated by `update()`. | V (bit-identical) |
| `o7` | `utils/cbf_qp_assembly.py::tangential_bias_vec` | Same map as `tangential_bias`: every engaged row projected at once (einsum), the same smoothsteps, fallback, weights, cap and diagnostics. Contributions are accumulated in row order. | Same formula; only the floating-point evaluation order differs (≤ 1e-12 relative, 200 random snapshots). | V |
| `o8` | `cbf_qp_rows.py::_Structured.solve` (`skip_unchanged`) | OSQP `update(Ax=…)` / `update(Px=…)` is called only when the values changed since the last setup or update (`np.array_equal`). | Identical solver data. OSQP keeps the last Ax/Px. **Iterates are equal only up to round-off:** OSQP re-scales and refactors on every update, even with identical values (≈ 1e-16, §3). | V (data); R (round-off) |
| `o9` | `nodes/cbf_safety_filter.py::_qp_tick`, `_report` | q̈_safe is published right after the solve, together with the slew diagnostics that must read `_qddot_prev` before `_publish` updates it. The governor diagnostic row, the family residuals, the brake-authority check, `/cbf_status` and the report follow. The per-tick "solve > 5 ms" info line is limited to 1 per second (node clock). | q̈_safe and every diagnostic value are computed from the same inputs. Only the publication order changes, plus the number of slow-solve log lines. The brake-authority fault flag still reaches `/cbf_status` on the same tick. | V |

**Not changed by any token (V).** Barrier rows, gains, margins, d_safe, slack weights, EPS_A,
EPS_L, LEX_REL, δ, eps_abs/eps_rel, max_iter, polish, rho and the box, slew and state-box logic.
The QP and rebuild rates, the executor, the topics and the defaults are also unchanged.

---

## 2. Unit tests (`franka_experiments/test/test_compute_opts.py`, 798 cases, V)

- Parsing (empty, `all`, case, separators, unknown tokens rejected); YAML default `''`;
  `CBF_PARAM_SPEC` entry; `RowSlackQP` defaults are the historical ones.
- o7: `tangential_bias_vec` against `tangential_bias` on 200 random snapshots (0–8 rows, all
  groups, degenerate rows, zero nominal or velocity, gain 0, caps): rtol 1e-12, same diagnostics.
- o5: `lateral_direction(fast=True)` bit-identical on 200 random cases; `_median_exact`
  bit-identical to `np.median` on 300 cases, including ties.
- o6: cached against uncached `point_jacobian` / `point_jacobian_pos`, bit-identical. Repeated
  queries, cache invalidation on `update()`.
- o2:
  - same optimum as the original on 40 instances (half certificate-feasible);
  - skip count, single solve and `lex_sum == 0` when certified;
  - no certificate with conflicting rows;
  - exactness: violated by 1e-12 → None;
  - box check.
- o3:
  - bucket map;
  - grow at once, shrink after 50 ticks, instances kept;
  - same optimum as `grow` on 30 sequences of 6 well-posed instances.
- o8: same iterates (1e-6) over 6-tick sequences with unchanged and changed A; skips counted.
- Spec path: the whole shipped params block goes through `declare_from_spec` on a stub node. This test was added after F-8-136.

**Observation recorded while writing the tests (R, unit level).** For instances that need slack, the
lexicographic stage B inherits stage A's tolerance-level error. OSQP's adaptive-rho schedule depends
on time, so even two identical calls can differ. Such cases are therefore compared against
same-configuration repeats in the replay regression (§3), not with a fixed tolerance. This is the
unit-level face of F-8-118/124.

---

## 3. Offline regression (production node, recorded cells)

Evidence: `~/franka_baseline_evidence/cbf_reactivity/compute_opts_20261201/`.

**Method.**
- Scripts: `scripts/reg_batch.sh`, `eq_opts.py`, `ulp_replay.py`; outputs in `out/eq_all.jsonl` and `pert/`.
- `qp_replay_s5.py` (Stage 5 tool, unchanged) builds the production node with the run's live parameters and feeds it the
  recorded joint states, nominals and distances in bag order (open loop in the plant). It captures every solve
  (rows G, h, target, x) and every published q̈_safe.
- Cells:
  - VSM = DIAG combined (B recording);
  - VMV = DIAG moving (A recording);
  - T3 = self-collision;
  - T4e = combined singularity.
- Base A = shipped QP, governor ON. Base B = governor OFF + P2 + P4 + PIECE.
- Each optimisation is compared alone against the OFF replay, then all together. Two controls:
  - **OFF_rep**: the same configuration replayed again, which measures solver non-determinism;
  - **ULP**: OFF with the QP target moved by one ulp per element, the same size of change o7 and o8 make.

**Results (Runtime).** 4 cells × (B: 10, A: 7) replays + controls.

| Check | Result |
|---|---|
| Constraint rows G, h | **bit-identical for every optimisation, every cell** (100 % of ticks) |
| QP target | identical, except o7/`all`: ≤ 7e-15 (summation order) |
| o5, o6, o9 (B) | q̈_safe **bit-identical** on every tick of every cell |
| o5, o6 (A) | bit-identical where OFF_rep is (VMV, T3); elsewhere equal to OFF_rep's own spread (A-path OSQP uses time-based adaptive rho, F-8-118) |
| o9 (A, VMV) | one deviation (≤ 2.7e-3); the repeat is bit-identical, so this is solver timing, not o9 |
| o7, o8, o2, o3, `all` (B) | differences of the same class as the ULP control. VSM: max 1.7–2.9e-2 vs 2.4e-2 (ULP); VMV: ≤ 1.0e-3 vs 3.0e-4; T4e: ≤ 1.8e-4 vs 2.2e-4 rad/s² |
| T3 (B) | up to 1.0 rad/s² on ≤ 21 of 752 ticks for o3/o7/o8/`all`, 0.5 for ULP. All at the **location of a stage-A max-iteration fallback** (F-8-106), which any last-bit change moves (OFF at tick 377; o7/o8 at 601; slew-limited recovery over 8 ticks) |
| T3 fallbacks under 10 seeded 1e-15 perturbations | OFF 1.3 per replay (0–2); `all` 0.4 (0–1) |

**o8 correction (Verified, test).** OSQP 0.6.7's `update(Ax=…, Px=…)` with **identical** values changes the next iterate
by about 1e-16, because it re-scales and refactors. So o8 gives the same data but iterates that differ by round-off; it
is not bit-identical. The §1 label for o8 is accordingly "identical data, iterates equal up to round-off".

**Interpretation (D/I).** Each of o2, o3, o7 and o8 changes the computation at round-off level (o7, o8) or at solver
tolerance (o2, o3). The P2 controller then amplifies such changes through its internal state: the slew box around the
previous command, the EMA biases, and the stage-A max-iteration knife edge. The resulting differences match what a
one-ulp change of the target produces with every optimisation off, so they are a property of the controller, not of an
optimisation. The **safety constraints are untouched**: rows are bit-identical and every bound is unchanged.

**Finding while running the regression: F-8-136.** The first version of the key could not be declared with its empty
default. The regression caught it before any Gazebo use.

## 4. Intrinsic cost (L1, cumulative)

`scripts/prof_cum.sh` + `prof_replay_copts.py` (the profiling tool, with `tangential_bias_vec` timed under the same name):
4 cells × 10 configurations × 2 repeats in alternating order, single thread, idle container. Table:
`tables/prof_cum.md`. Mean of 2 repeats.

| Cell | Config | Tick mean (ms) | Tick p99 | P2 solve mean | Rebuild mean | CPU ms / sim s |
|---|---|---|---|---|---|---|
| VSM | B → B + all | 1.70 → 1.16 | 4.26 → 3.15 | 1.09 → 0.66 | 3.27 → 2.83 | 353 → 279 |
| VMV | B → B + all | 1.67 → 1.02 | 4.23 → 2.61 | 1.09 → 0.57 | 3.12 → 2.51 | 342 → 246 |
| T3 | B → B + all | 1.68 → 1.11 | 6.2 → 4.8 | 1.07 → 0.72 | 1.65 → 1.59 | 264 → 203 |
| T4e | B → B + all | 1.50 → 1.05 | 2.75 → 1.91 | 0.96 → 0.61 | 2.02 → 1.59 | 271 → 205 |
| VSM / VMV / T3 / T4e | A → A + all | 0.89/0.89/0.64/0.81 → 0.74/0.81/0.59/0.71 | — | — | 3.23/3.15/0.73/2.03 → 2.52/2.66/0.72/1.54 | 270/267/114/203 → 218/235/108/168 |

**Increment of each step (B, DIAG cells).**

| Step | Effect |
|---|---|
| o7 | tangential bias 0.21–0.23 → 0.09 ms |
| o8 | about −0.02–0.04 ms |
| o9 | about 0 offline (no DDS) |
| o2 | stage A 0.48–0.51 → 0.22–0.23 ms |
| o3 | stage A → 0.145 ms; P2 0.74–0.78 → 0.58–0.61 ms; tick p99 −1 ms |
| o6 | no measurable gain (T3 rebuild −0.09 ms); the profiling estimate (point Jacobians 0.81 → 0.2 ms) assumed the full rigid-body shift, not implemented |
| o5 | rebuild −0.4 to −0.6 ms (DIAG, T4e), more than estimated: the 72-direction search also runs for the livelock direction of every engaged row |

B + all costs about as much CPU per simulated second as shipped A (DIAG 246–279 vs 267–270 ms).

**T3 fallback counts in the profile replays.** OFF 1/0, +o8 2/2, +o9 0/2, +o3 onwards 3/3 in the 2 repeats. These single
realisations are chaotic (§3). The seeded-perturbation estimate for o3 alone is in §5.

## 5. Gazebo (step 3)

Evidence: `~/franka_baseline_evidence/cbf_reactivity/opt_diag_20261201/` (design `README_design.txt`, table
`tables/s3_vs_o1.md`, raw cells `raw_cells/`). F-8-145.

**Design.**
- Scene and harness: furnished DIAG laboratory, real depth, headless, RTF 0.3, phase start (phase 0.0, qualifier
  tolerance 0.05 m), 30 s, condition `full`.
- Executor: **multi** (the shipped one, and the harder case for the rate).
- Arms: A and B, both with `compute_opts=all`.
- Scenarios: static, moving, combined; seeds 0/1.
- Each cell is paired with the O1 multi cell of the same scenario, configuration and seed: same harness, same build,
  no `compute_opts`.

**Results (Runtime).**

| Quantity | O1 multi (no opts) | Step 3 multi (all) |
|---|---|---|
| Valid (`cell_ok`) | 12/12 | **12/12** |
| QP ticks per sim s | 98.2–100 | 99.6–100 |
| Ticks with gap > 1.5T (B) | 28–112 | **1–13** |
| Ticks with gap > 1.5T (A) | 1–34 | 0–2 |
| Tick exec p99 (wall, RTF 0.3) | 41–58 ms | **30–39 ms** |
| Obstacle birth (commander s mod 1) | 0.42 | 0.42 (one cell two cycles later after a pre-start HARD reset) |
| Min truth gap | 122–150 mm | 120–143 mm |
| d_safe violation / contact / reflex trip | 0 / 0 / 0 | 0 / 0 / 0 |
| Self-collision min | 36–81 mm | 39–83 mm |
| Tracking p50 / p95, laps, jerk | — | within the seed spread |

**Clearance OPT − O1, paired by seed.**

| Scenario | A | B |
|---|---|---|
| static | −0.1 / +0.1 mm | +0.5 / −0.5 mm |
| moving | +8.4 / +2.7 mm | −3.9 / −19.4 mm |
| combined | +0.4 / +0.5 mm | +1.7 / +0.4 mm |

The moving-B s1 change (150 → 130 mm) lies within the moving scenario's own spread (107–150 mm across O1 cells,
F-8-138).

**Verdict.**
- With `compute_opts=all`, both configurations meet the 100 Hz criterion with the shipped multi-threaded executor and
  miss far fewer deadlines.
- Safety margins are unchanged within the seed spread, and tracking is unchanged.
- n = 2 seeds per cell; no hardware evidence.

**Also observed.** The combined scenario stalls in every cell (F-8-143), with or without the optimisations.

**Full suites (V, 2026-12-01, install = source).**
- `franka_experiments`: 2322 passed, 36 failed, 9 skipped. The 36 failures are **the same set** as the build-4
  baseline (35 known + F-8-125). The 798 new tests account for the 1524 → 2322 increase.
- `franka_simulation_experiments`: 211 passed / 0 failed (209 + the 2 new launch-argument tests).

Logs: `compute_opts_20261201/logs/pytest_*.txt`.

## 6. Consequences of modification

- Any change to `RowSlackQP` stage logic (EPS_A, LEX_REL, δ, barrier families) must keep
  `_zero_slack_certificate` consistent. The certificate tests exactly the rows stage A relaxes.
- Adding a row family (for example a circulation inequality, `TANGENTIAL_MECHANISMS_AUDIT.md` §9):
  - add it to `BARRIER_FAMILIES` if it is a barrier;
  - the certificate must then also satisfy it;
  - if it is a lower-priority row, it must not enter the certificate.
- o9 changes the order of `/cbf_status` relative to q̈_safe on the wire. Consumers that pair them by
  arrival (none known, V: `grep`) would see the command first.
- o3 keeps one OSQP instance per visited bucket (memory ≤ 12 small instances per stage).
