# Hard constraints and systematic constraint ablation — final report

**Campaign:** 2026-12-16 → 2026-12-17, simulation only (Gazebo, scene `diag`, RTF 0.3, QP 100 Hz).
**Branch:** `experiment/obstacle-aware-reference`; nothing committed.
**Plan:** [CAMPAIGN_PLAN.md](CAMPAIGN_PLAN.md). The metrics and the ranking rules were fixed before any result was
examined; the four later changes are logged in plan §9 with their times.
**Data:** `RESULTS.csv` (148 rows × 127 columns), `metrics/E###.json` (per-encounter detail), `manifests/E###.json`
(effective configuration of every run), `analysis/` (ranking, effects, tables).
**Evidence:** `~/franka_baseline_evidence/cbf_reactivity/hard_ablation_20261216/` (cells, recordings, videos).

Labels as in `00_INDEX.md` §2: **R** runtime-recorded, **D** derived from recorded data, **I** inferred, **V** verified
in code.

## 0. Answer in brief

1. **No configuration is safety-compliant in all four scenarios** (R). That includes the current REF (A0), which
   breaches d_safe in M2 (`pentagon_sweep`, contact on all three seeds) and in M3 (`pentagon_wander_close`, all three
   seeds). No all-hard configuration fixes this. Per the pre-registered rule, **no configuration is recommended as
   the new REF**.
2. **Making every constraint hard (H0) is strictly worse than REF** (R): the QP is mathematically infeasible on
   7–81 % of ticks, the shipped brake fallback then runs the arm, and in M1/M2/M3 the moving obstacle reaches the
   braking arm (contacts in 3 of 4 scenarios; REF has a contact in M2 and a d_safe breach without contact in
   M3). There were **0 numerical solver failures** in the whole campaign: every failure to solve was a genuine
   primal infeasibility.
3. **Slew Rate is the one family whose removal clearly matters** (R, factorial, 16 of 16 pairs): with the slew row
   hard, primal infeasibility averages 18 % of ticks; without it 0.9 %. Cells with a contact fall from 45 to 19 of
   64, and the number of failed gate items falls in 14 of 16 pairs. Hard slew is incompatible with hard HOCBF rows.
4. **Velocity Envelope and Position Braking are jointly necessary for the physical velocity limit** (R): once slew is
   removed, removing both of them produces firmware velocity-reflex trips (H345, H1345, H2345, H12345: 104–413
   trips); keeping the Velocity Envelope prevents them in every case but one (H145 M3, 24 trips), keeping Position
   Braking in every case. **Acceleration Bounds** removal lets the QP request up to 663 rad/s²
   (H2345 M3), absorbed by the downstream clamps; it changes the safety outcome little. **Link Speed Cap** has no
   consistent effect.
5. **No configuration genuinely circumvents the obstacle** (R, D): of 478 obstructing encounters at seed 0,
   27 are classified as circumventions, 26 of them the same late M2 pass (t ≈ 22 s) that almost every
   configuration makes; the rest are retreats (284), unsafe encounters (145), stops (4) and partial or censored
   ones (18). The best
   configurations retreat, they do not go around.
6. The least-unsafe hard configuration at seed 0, **H45** (Position Braking and Slew removed), **did not
   reproduce**: its seed-0 M2 pass (0.134 m) became contacts at −0.05 m on seeds 1 and 2, worse than REF there.

## 1. What was run

### 1.1 Constraint families and implementation

The ten families map onto the code as in plan §1 (V). The four HOCBF families stay present in every configuration;
in H configurations their slack upper bound is **exactly 0** (no large penalty), the Link Speed Cap too. The QP box
of an H configuration is the declared box with the selected terms and **no repair**: no feasibility guard, no clip,
no slew yield; an empty box is reported (status −100) and the solver is not called. The fallback, its box and every
downstream protection (`qddot_to_torque`, the `rt_torque_controller` clamps and fade, the firmware reflex model) are
the shipped ones. Implementation, isolation tests and build fingerprint: plan §2. Patch of the code changes:
`code_changes.patch`.

Runtime checks (R):
- every H cell logged the start-up warning with the hard families and box terms of its configuration, and the
  parameter string in the launch log;
- the two families not in the user's list (Retreat Cap, self-shadow rows) contributed 0 rows on every tick checked;
- hard-row residuals during full solves: p99 ≤ 0.003 for every family in every H cell (OSQP tolerance 1e-3);
  the maximum exceeds 0.05 in only 2 of 128 cells, both with no box at all (H2345), where the solution reaches
  10² –10³ rad/s² and the OSQP tolerance is relative to that scale.

### 1.2 Scenarios (existing, `scenarios.yaml`)

| key | scenario | duration | obstacle |
|---|---|---|---|
| S1 | `pentagon_on_path` | 30 s | static ball on the nominal circle |
| M1 | `pentagon_lateral_osc` | 30 s | ball oscillating across the circle |
| M2 | `pentagon_sweep` | 30 s | ball sweeping through the workspace toward the arm |
| M3 | `pentagon_wander_close` | 40 s | ball wandering close to the path for most of the run |

Identical obstacle laws, start pose, nominal circle, durations and seeds across configurations; d_safe 0.10 m;
TPPC v0, HOCBF gains, perception, nominal controller and rates unchanged (plan §4).

### 1.3 Matrix

148 experiments, all completed: A0 and H0 (4 each), H1–H5 (20), all 26 remaining combinations (104), phase E
validation of A0 and H45 on seeds 1 and 2 (16). 5 starts (in 4 experiments) stalled before the episode START
(harness race, F-8-204) and were retried by the runner's watchdog; no result comes from a stalled attempt. Every cell held its
QP rate (99.8–100.0 Hz).

## 2. Section A — configuration matrix

See [analysis/tables.md §A](analysis/tables.md). Configuration names list the removed families:
1 = Link Speed Cap, 2 = Acceleration Bounds, 3 = Velocity Envelope, 4 = Position Braking, 5 = Slew Rate
(H0 = nothing removed, H12345 = all five removed; the four HOCBF families are always present and hard).

## 3. Section B — complete results

One row per experiment: [analysis/tables.md §B](analysis/tables.md) (primary metrics and key diagnostics) and
`RESULTS.csv` (all 127 columns). Per-encounter lists: `metrics/E###.json`.

## 4. Section C — aggregated comparison (seed 0)

Full table: [analysis/tables.md §C](analysis/tables.md). Ordering (plan §6): no configuration is compliant, so all 33
are ordered by failed gate items, then violation integral, then score.

| rank | config | removed | S1 | M1 | M2 | M3 | failed items | ∫viol [m·s] | T | C | R | P |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| 1 | H45 | Pos. Braking + Slew | ✓ | ✓ | ✗ sc 17.9 mm | ✗ d_safe | 2 | 0.023 | 0.281 | 0.491 | 0.968 | 0.444 |
| 2 | H345 | Vel. + Pos. + Slew | ✓ | ✗ reflex | ✓ | ✗ d_safe, reflex | 3 | 0.0002 | 0.306 | 0.533 | 0.985 | 0.476 |
| 3 | **A0 (REF)** | – | ✓ | ✓ | ✗ contact | ✗ d_safe | 3 | 0.100 | 0.357 | 0.529 | 1.000 | 0.499 |
| 4 | H1235 | all but Pos. Braking | ✓ | ✓ | ✗ | ✗ | 3 | 0.104 | 0.355 | 0.537 | 1.000 | 0.502 |
| 5 | H15 | Link Speed + Slew | ✓ | ✓ | ✗ | ✗ | 3 | 0.105 | 0.362 | 0.564 | 0.986 | 0.515 |
| … | | | | | | | | | | | | |
| 30 | H0 | – (all hard) | ✗ σ | ✗ | ✗ | ✗ | 7 | 1.055 | 0.407 | 0.508 | 0.666 | 0.479 |
| 33 | **H3** | Velocity Envelope | ✗ contact | ✗ | ✗ | ✗ | 8 | 2.361 | 0.403 | 0.502 | 0.739 | 0.481 |

T, C, R, P as in plan §6 (P = 0.45 T + 0.45 C + 0.10 R). The ranks of 1–2 rest on margins of millimetres (H45's
self-collision failure is 17.9 mm against an 18 mm gate; H345's M3 breach is 1.7 mm deep) and, for H45, on one seed
(§7).

**Identifications required by the brief** (plan §6 and §9 change 4):
- best overall: **none** (no compliant configuration);
- simplest configuration with comparable performance: **not defined** (needs a compliant best);
- worst overall: **H3** (removing only the Velocity Envelope: contacts in all four scenarios, S1 included);
- worst among the safety-compliant: **none overall**. Per scenario, the lowest-P configuration compliant in that
  scenario is H12345 in S1, H45 in M1, H345 in M2 (the only one), none in M3;
- best per scenario (highest P among configurations compliant in that scenario): S1 **H15** (0.527), M1 **H5**
  (0.504), M2 **H345** (0.557, the only compliant one), M3 **none** (no configuration keeps d_safe in M3);
- Pareto set over (−Σ∫viol, T, C): A0, H12345, H1235, H15, H2, H235, H24, H25, H345, H4. Because no configuration
  is compliant, the safety axis is the violation integral; the set mixes the near-safe ones (H345, A0) with ones
  that track well only because they pass through the obstacle (H24: highest T and C, ∫viol 1.83 m·s).

## 5. Section D — constraint importance

Evidence: factorial main effects ([analysis/tables.md](analysis/tables.md), `analysis/effects.csv`, 16 pairs per
family), mechanism diagnostics with the family present vs removed over all 32 H configurations
([analysis/family_evidence.md](analysis/family_evidence.md)), and the per-scenario contact counts quoted below. All
seed 0 (R, D).

### 5.1 Slew Rate (removing it: helps safety strongly; necessary? no — harmful when hard)

- Infeasibility: 18.1 % of ticks with slew present vs 0.86 % removed (mean over 64 cells each); longest fallback
  2.8 s vs 0.14 s. QP reliability R rises in **16 of 16** pairs (+0.17).
- Safety: failed gate items fall in **14 of 16** pairs (mean −2.6); cells with a contact 45 → 19 of 64; the M1 contacts
  vanish (13 → 0 cells), M3 15 → 5. Min clearance averaged over cells −0.006 → +0.072 m.
- Cost: the tracking score T falls in **16 of 16** pairs (−0.06), because configurations with hard slew pass
  through or past the obstacle (high on-path fraction, contacts) while those without it retreat. C rises slightly
  (+0.02).
- Mechanism (V + R): the hard slew box ±0.5 rad/s² per tick (rate-compensated) bounds how fast the QP can change
  q̈; a hard HOCBF row that tightens faster than that has no feasible point. In REF the slew box yields to the state
  box and the HOCBF slack absorbs the rest (REF repairs: 4–14 box-guard ticks and 5–16 slew-yield ticks per run).
  When the QP is infeasible, the brake fallback (which carries no HOCBF row) executes — and violates the hard obstacle
  rows of the same tick on most fallback ticks in the moving scenarios (`fb_viol_frac_obs`: median 100 %, minimum
  55 %, over the 71 moving-scenario cells with more than 20 fallback ticks).
- Scenario dependence: largest effect in M1 and M3; in M2 contacts persist either way (M2 P falls in 14 of 16 pairs
  on removal, because the slew-present arms that collide also track better).
- **Verdict:** as a hard constraint, Slew Rate conflicts with hard HOCBF rows; it is the main cause of H0's
  infeasibility. It is not shown to be necessary for safety in these runs (no configuration fails a gate item because
  slew is missing, except through the velocity interaction in 5.3). Its smoothing role is real: jerk p99 rises
  from 130 to 245 rad/s³ on removal.

### 5.2 Acceleration Bounds (removing it: small, mixed)

- Infeasibility 11.9 % → 7.1 %; R up in 14 of 16 pairs (+0.05); failed items −0.31 on average (4 up, 8 down);
  score +0.015 (12 of 16 pairs).
- Requested acceleration: max 5.8 → 22.8 rad/s² on average, up to **663 rad/s²** (H2345 M3, every box term
  removed); requested-vs-executed error p99 up to 8.2 rad/s². The downstream protections absorb it: torque-rate clips
  up to 544 per run, torque saturation ≤ 0.4 % of samples; no reflex trip is attributable to it alone.
- Braking authority of the position curve unchanged by construction (V, test).
- **Verdict:** not shown to be necessary for the safety outcome in simulation; its removal transfers the limiting to
  the downstream clamps (log only — not a basis for removing physical protections). Weak and scenario-independent.

### 5.3 Velocity Envelope and Position Braking (individually redundant, jointly necessary once slew is gone)

- **Velocity Envelope alone** (H3) is the worst configuration: contacts in all four scenarios including the static
  S1 (−4 mm), 43 % infeasible in S1. Removing it raises failed items in 9 of 16 pairs (+0.44).
- **Position Braking alone** (H4): mixed (failed items +0.19, 7 up / 6 down); P_S1 falls in 13 of 16 pairs.
- **Together:** the firmware velocity-reflex trips (joint velocity above the limit; 24–413 trips per run, verdict
  FAIL) occur only when Slew Rate is removed **and** both Velocity Envelope and Position Braking are removed (H345,
  H1345, H2345, H12345), plus one case in H145. Either of the two prevents them. Strongest interaction in the
  factorial for gate items: Link Speed Cap × Position Braking (+0.94), Position Braking × Slew Rate (+0.56).
- **Verdict:** with slew present, the two are partly redundant with each other; once slew is removed, at least one of
  them is necessary to keep the physical joint-velocity limit. Their importance depends on the slew state.

### 5.4 Link Speed Cap (no consistent effect)

- Score −0.007 (8/8 split), failed items +0.06 (5 up / 6 down); P_M1 falls in 13 of 16 pairs; P_M2 rises
  slightly. Its removal also removes the self-collision term of the same rows (V, C-114); sc_min stays ≥ 18 mm in
  all H cells but two (H23 M2 16.7 mm, H45 M2 17.9 mm), both with the cap present.
- **Verdict:** no evidence that it is necessary or that it limits motion in these four scenarios; it interacts with
  Position Braking (above).

### 5.5 The HOCBF families themselves (not ablated, by design)

Made hard, they are the source of the infeasibility that slew turns into fallback, and the fallback then breaks them
(the brake violates the hard singularity row on 99 % of fallback ticks in H0 S1 and leaves the arm parked at
σ_min 0.033 for 20 s; F-8-203). "Hard" in this QP therefore does not mean "always satisfied": it means "satisfied
when the QP is feasible, otherwise replaced by a brake that ignores it".

## 6. Criterion 3 — circumvention, and the validation of its metric

Encounter definition, classes and thresholds: plan §5 (with the §9 changes 1–2 made after the R01 frames and before
any ranking). Over all seed-0 cells: 478 obstructing encounters: 284 retreat, 145 unsafe, 27 circumvention (26 in M2 at
t ≈ 22 s, 1 in M3), 13 partial, 5 censored, 4 stop, 0 shortcut.

Video check (§9 validation, frames in `videos/validation/`): done after the ranking, on the cells rendered for the
videos (an honest deviation from the brief, which asks for the check *before* ranking: only R01 frames were checked
before; the class thresholds were **not** changed after this check). Frame strips at 0.6–1.0 s spacing, selected by
frame index with the same clock-pair anchoring as the videos (`scripts/val_frames.py`), compared with the hand
trajectory in the series (R):

| class | cell (encounter) | metric values | what the frames show | verdict |
|---|---|---|---|---|
| retreat | E001 A0 S1 (2.74–7.0 s) | depth 0.318 m, prog 0.45, tan 0.75 | the hand leaves the circle at the static ball and folds down beside the base (3.5→5.5 s), then returns | **correct** |
| unsafe | E003r1 A0 M2 (11.92–14.68 s) | gap −13 mm, skipped 50° | the ball passes through the hand/flange at 13.2–13.8 s | **correct** |
| circumvention | E019 H3 M2 (21.57–25.33 s) | depth 0.113 m, prog 0.91, tan 0.70, rejoin 0 s | the hand ducks low and inward as the ball crosses (22.4–23.2 s), then reaches past it and continues along the path (24.0–25.6 s) | **correct with a caveat** |
| (non-obstructing) | E067 H45 M2 (19.77–20.07 s) | 0.3 s, gap 0.26 m | no interaction; not counted in the 27 | n/a |

Caveat (R, seed 0): **every** one of the 27 circumventions contains an inward dip toward the base of 0.088–0.140 m
(median 0.108), just below the 0.15 m retreat threshold; 23 of 27 exceed 0.10 m. They are genuine in the sense of the
definition (progress ≥ 0.5, mostly tangential motion, immediate rejoin), but they are "duck-and-pass" manoeuvres, not
a lateral detour at d_safe. Sensitivity (R, recomputed in a scratch copy, nothing in `analysis/` changed): reclassing
as retreat the 23 seed-0 circumventions deeper than 0.10 m leaves the
33-configuration ordering, the candidate, the worst and the worst-compliant **unchanged**; the best in M2 stays H345
(the one M2-compliant cell with a circumvention; P 0.557 → 0.515); the Pareto set gains H1245 and H234.

## 7. Phase E — reproducibility (seeds 0, 1, 2)

[analysis/phaseE_table.md](analysis/phaseE_table.md):

| config | scenario | gate pass (of 3 seeds) | min gap per seed [m] | contacts | on5 mean | prog mean | circ/obstr | infeasible mean | T mean | C mean | P mean |
|---|---|---|---|---|---|---|---|---|---|---|---|
| A0 | S1 | 3/3 | 0.122 / 0.118 / 0.118 | 0 | 0.21 | 0.20 | 0/12 | 0.000 | 0.285 | 0.605 | 0.501 |
| A0 | M1 | 3/3 | 0.159 / 0.160 / 0.170 | 0 | 0.35 | 0.32 | 0/9 | 0.000 | 0.386 | 0.457 | 0.479 |
| A0 | M2 | 0/3 | -0.013 / -0.015 / -0.018 | 6 | 0.63 | 0.66 | 2/9 | 0.000 | 0.625 | 0.588 | 0.646 |
| A0 | M3 | 0/3 | 0.071 / 0.085 / -0.007 | 1 | 0.09 | 0.08 | 0/14 | 0.000 | 0.119 | 0.489 | 0.373 |
| H45 | S1 | 3/3 | 0.105 / 0.121 / 0.115 | 0 | 0.20 | 0.18 | 0/11 | 0.005 | 0.277 | 0.607 | 0.498 |
| H45 | M1 | 3/3 | 0.140 / 0.150 / 0.166 | 0 | 0.38 | 0.36 | 0/10 | 0.022 | 0.396 | 0.403 | 0.457 |
| H45 | M2 | 0/3 | 0.134 / -0.051 / -0.050 | 2 | 0.60 | 0.61 | 2/10 | 0.016 | 0.597 | 0.535 | 0.608 |
| H45 | M3 | 0/3 | 0.057 / 0.021 / -0.051 | 1 | 0.09 | 0.07 | 0/15 | 0.051 | 0.118 | 0.565 | 0.402 |

- A0 is stable: it passes S1 and M1 and fails M2 (contact, −13 to −18 mm) and M3 on all three seeds; its score
  varies 0.482–0.519 between seeds (spread 0.037).
- H45's seed-0 lead does **not** reproduce: in M2 its 0.134 m on seed 0 becomes −0.051 and −0.050 m with contact on
  seeds 1 and 2 (A0 −0.015, −0.018); its violation integral is 0.18–0.19 m·s on seeds 1–2 vs A0's 0.10–0.13. On the
  other criteria H45 and A0 are within the seed spread (P 0.444/0.510/0.520 vs 0.499/0.482/0.519).
- Conclusion (R): **no reproducible improvement over REF** was found among the tested hard configurations.

## 8. Section E — recommendation

- **Adopt none of the tested configurations as REF.** None is safety-compliant in all four scenarios; the
  least-unsafe one at seed 0 did not reproduce; REF itself fails M2 and M3 (F-8-202). This is the outcome the brief
  asks to be reported explicitly.
- **Do not make the HOCBF families hard in this QP as it stands.** The all-hard formulation converts the conflicts
  the slack used to absorb into primal infeasibility, and the fallback that then runs is neither HOCBF-aware nor
  obstacle-aware. A hard formulation would need a fallback that is itself safe (a theoretical requirement, not tested
  here).
- **If constraints are to be simplified,** the evidence supports, in this order:
  1. never combine a **hard Slew Rate** with hard HOCBF rows (largest, most consistent effect);
  2. keep **at least one of Velocity Envelope / Position Braking** (physical velocity limit);
  3. Acceleration Bounds and Link Speed Cap are not shown to change the safety outcome — but their removal was tested
     only in simulation and only together with the downstream clamps, which then do the limiting.
- **Empirical vs theoretical.** Everything above is empirical: four scenarios, one seed for the screening, three for
  A0/H45. No configuration here carries a formal safety guarantee: with soft slack (A0) the barrier can be traded;
  with hard rows (H*) feasibility is not guaranteed and the fallback ignores the barriers.
- The failure in M2/M3 is common to every formulation tested and is a behaviour problem (the arm retreats or brakes
  instead of going around a moving obstacle), not a constraint-set problem. Removing constraints did not create
  circumvention.

## 9. Videos

> **Video retention (2026-12-20, C-130).** Kept: `main_S1_full`, `main_M3_full`, `worstsafe_m2_M2_full` and `validation/`. The other videos named here were deleted; reasons and
> regeneration: [`TPPC_CLEANUP_SECOND_PASS.md`](../../TPPC_CLEANUP_SECOND_PASS.md).

Folder: `~/franka_baseline_evidence/cbf_reactivity/hard_ablation_20261216/videos/` (raw renders in `raw/`,
validation strips in `validation/`). Seed 0. Every video uses the identical fixed camera, the same Gazebo state-log
playback settings and 30 fps. Panels are synchronised on simulation time through clock pairs (`*_sync.json`), with
the nominal circle (green dots) and the ball visible. Each panel carries its configuration label and a one-line
summary: min truth gap, time below d_safe, contacts, on-path %, progress, circumventions, infeasible % and
fallback %. The strip below the panels shows, with a moving cursor:
- truth clearance with d_safe, shaded where any run is below it;
- contour error (solid) and time-tracking error (dashed);
- on-path progress against the nominal (dotted);
- TPPC weight;
- QP status: fallback steps; × marks mathematical infeasibility.

| set | panels | files | clip window (sim s, 0.5× speed) |
|---|---|---|---|
| main | A0 REF · H45 least-unsafe (phase E candidate) · H3 worst (last complete in the ordering) | `main_{S1,M1,M2,M3}_full.mp4` (1×) | — |
| main, clips | same | `main_{S1,M1,M2,M3}_clip.mp4` | S1 16.2–22.2, M1 11.6–17.6, M2 0–6, M3 35.7–40 (around the lowest clearance of the three runs) |
| worst safe, S1 | A0 · H45 · H12345 (worst config compliant in S1) | `worstsafe_S1_{full,clip}.mp4` | 6–12 |
| worst safe, M2 | A0 · H45 · H345 (the only config compliant in M2) | `worstsafe_m2_M2_{full,clip}.mp4` | 11–17 (REF's contact at 13.2 s) |

H3 is the worst complete configuration, but it is **not** dominated by immediate infeasibility: 12–43 % of ticks are
mathematically infeasible depending on the scenario, and every run reaches the end of the episode. The worst-safe
comparisons are added anyway, per scenario, wherever a compliant configuration exists other than those already shown:
- S1: H12345;
- M2: H345, the only compliant one.

M1's worst compliant configuration is H45, already in the main set. M3 has no compliant configuration. The four main
full-length videos were opened in VLC at the end of the campaign.

## 10. Reproduction

- Resume/continue: `CAMPAIGN_PROGRESS.md` (one command); `scripts/campaign_runner.py status`.
- Re-rank: `python3 -I scripts/rank.py [--seeds 0]`, `python3 -I scripts/make_tables.py`,
  `python3 -I scripts/family_evidence.py`.
- Videos: `scripts/render_set.sh <cells>` (after all simulation), then `scripts/make_videos.py`.
- REF reproducibility: A0 = harness arm REF verbatim; E001 reproduces R01 (0.122 vs 0.121 m). The campaign flags
  default to the shipped behaviour (`hard_campaign_enabled: false`).
