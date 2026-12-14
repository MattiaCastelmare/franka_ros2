# R5 E1–E3 and perception comparison (simulation only, diagnostic)

> **Status.** In progress (2026-12-02). Approved by the user on 2026-12-02: preserve E0, then E1, E2, E3
> sequentially with intermediate analysis, plus a small emulated-perception versus real-depth comparison,
> synchronized 1x videos, then STOP. Constraints: d_safe = 0.10 m on truth with **no tolerance**; any margin removal
> is diagnostic and simulation-only; record every violation; adopt nothing; no controller source change, no default
> change, curvature term off, no E4–E7, no commit or push, no real robot.
>
> Background and definitions: [R5_E0_DECOMPOSITION.md](R5_E0_DECOMPOSITION.md). Evidence:
> `~/franka_baseline_evidence/cbf_reactivity/r5_e123_20261202/` (container copy `/home/user/r5_20261202/`).

## 1. Design

**Harness** (outside the repository; `scripts/` of the evidence directory).
- `r5_cell.py`: copy of the R4 cell runner (`wei_cell.py`: simexp runner, Gazebo RTF 0.3, scorer unchanged) with
  the arm table below. Every arm shares R4's common settings: condition `full`, DIAG scene, real depth (unless
  `em`), QP 100 Hz, State Governor on (yaml), zone task fade off, `compute_opts=all`, `cbf_timing_diag=true`,
  `episode_start:=phase` (phase 0, track error ≤ 0.05 m), 30 s episodes, legacy mechanisms off
  (`lateral_evasion`, `livelock_escape`, `outrun_evasion` false; `cbf_tangential_gain=0.0`).
- After the episode start, `r5_cell.py` reads the **live** parameters of `cbf_safety_filter` and of the commander
  (`ros2 param get`) and stores them in `cell_result.json` (`live_params`): the record of what actually ran.
- `r5_wrap.launch.py`: for `go_around_gain`, which neither `set:=` nor `stage5_set:=` exposes. It is a global
  `SetParameter` followed by the **unmodified** `gz_cbf_stack.launch.py`; used only by the E2 arms.
- `r5_batch.sh`: R4 batch (orphan kill, start-up watchdog, up to 3 attempts); `REC=1` records the Gazebo state
  for rendering after the runs.
- Analysis: the R4 metric pipeline (unchanged), the E0 replay recipe (`e0_cmd.py`, `e0_replay.py` via
  `r5_replay.sh`, which passes the cell's wrapper parameters to the replay), `r5_analyse.py` (E0 analysis + vt
  sign-flip rate), `r5_withdrawal.py` (E0 withdrawal budget + unnecessary-withdrawal depth), `r5_table.py`.

**Arms.**

| Arm | Definition | Role |
|---|---|---|
| A | CBF only (go-around off) | reference (jerk rule, perception) |
| C | A + go-around (shipped gain 3.0) | matched baseline |
| CPG | C + `phase_governor:=true governor_feedforward:=consistent` | E1, diagnostic only |
| CG45 / CG6 | C + `go_around_gain` 4.5 / 6.0 | E2, gradual |
| CnoSO / CnoUNC | C + `velocity_standoff` false / `uncertainty_margin` false | E3, diagnostic only |
| Aem / Cem | A / C with `perception:=emulated` (truth gap, no dilation, no visibility loss) | perception comparison |

**Matched baselines.** The R4 A/C cells (`wei_circulation_20261201`, seeds 0–2 of on-path, moving, combined) ran on
the same installed build (install unchanged since 2026-12-01 17:52) and the same harness settings; they are reused
as baselines, not re-run. One fresh C replicate (on-path seed 0) measures run-to-run reproducibility. Independent
on-path geometries: `pentagon_on_path` (ball at the −y point of the circle), `pentagon_pos_p6` (bottom) and
`pentagon_ball_left` (mirror, +y), all in the DIAG scene (`ball_left` is pinned to `diag_bare` in the catalog
because of the rig scene; DIAG is explicit here, as for every other cell). Moving and combined vary by seed.

**Metrics.** Truth safety (minimum gap, time and episodes below 0.10 m, contact), laps, backward time, tracking
error, commanded-jerk p95, QP rate; go-around balance along the held side t̂ (nominal versus bias versus QP),
vt p50 and sign-flip rate while engaged (±0.02 m/s deadband), reference-lead share; withdrawal episodes and
unnecessary-withdrawal depth (episodes whose minimum truth gap stays > 0.20 m).

**Stop rules (E2).** Stop raising the gain at the first oscillation sign: vt sign-flip rate above C's, or jerk p95
> 1.5 × A. Any truth sample below 0.10 m disqualifies the setting.

## 2. E1 — C ± phase governor (diagnostic)

*Pending.*

## 3. E2 — go-around gain 3 → 4.5 → 6

*Pending.*

## 4. E3 — moving: C without velocity standoff / without uncertainty margin (diagnostic)

*Pending.*

## 5. Perception: emulated versus real depth

*Pending.*

## 6. Videos

*Pending.*

## 7. Summary, findings and consequences

*Pending.*
