# R9 — Deformed reference path (the circle goes around the obstacle)

Status: **implemented, opt-in, default off (`pentagon_reference: time`), uncommitted.** Branch
`experiment/obstacle-aware-reference`. Approved 2026-12-14, simulation only. Labels: `00_INDEX.md` §2. Follows
`R8_MEMORY_ALL_CONTROL_POINTS.md`. The CBF rows are untouched and remain the only safety guarantee.

## 1. Behaviour (Verified in `utils/path_deform.py`)

`P_d(s) = P(s) + D(phi)`; s is continuous and never jumps. The rule depends on what is perceived:

| Seen near the path | Reference |
|---|---|
| nothing | bit-identical to the shipped `LinearTimingLaw` |
| still obstacle only | elastic detour round it (`relax`): leaves the circle late, hugs the sphere, returns at once |
| moving obstacle | one direction, smallest displacement, pace slowed or stopped while the way is closed |
| still + moving (`mixed_range` 0.40 m) | only the moving detour; **the reference crosses the still ball and the filter alone keeps the hand off**, as with the shipped reference |

- `ObstacleStore`: sphere centres from surface points. An obstacle is moving only after a real displacement
  (`moved_m` 0.06 m in 1 s; a new fast track is on 0.3 s probation). Points on one sphere of radius r_o are replaced by
  its fitted centre (`fit_tol`).
- `PacedPhase`: slows for hand lag, bends (`accel_max` 3 m/s²), speed (`speed_max` 0.45 m/s); every stop is bounded.
- Files: new `utils/path_deform.py`, `nodes/path_deform_commander.py`, tests `test_path_deform.py` (20) and
  `test_path_deform_commander.py` (2); edited `setup.py`, `torque_control_stack.launch.py`, `gz_cbf_stack.launch.py`,
  two launch tests. `pentagon_qddot_commander.py` unchanged.
- Run without TPPC and without obstacle memory (F-8-172, F-8-176).

## 2. Result of the final version (Runtime; DIAG, 30 s, about 100 Hz, truth metrics)

"On path" = hand within 5 cm of the circle, after the first 2.5 s. "Touched" = `coverage` of `r7_metrics.py`.

| Scenario | Arm | Cells (seeds) | On path % | Touched % | Min gap [m] |
|---|---|---|---|---|---|
| Static | TPPC, time reference | S01, J05 (0, 1) | 13, 17 | 31, 31 | 0.130, 0.128 |
| Static | **R9** | K01, K06 (0, 1) | 61, 62 | 64, 64 | 0.150, 0.150 |
| Moving | TPPC, time reference | S02, J10 (0, 1) | 32, 40 | 100, 100 | 0.143, 0.139 |
| Moving | **R9** | K02r1 (0) | 32 | 64 | 0.196 |
| Combined | TPPC, time reference | S03, J08 (0, 1) | 24, 35 | –, 44 | 0.125, 0.111 |
| Combined | **R9** | K03, K04, K05 (0, 1, 2) | 36, 34, 39 | 58, 64, 64 | 0.139, 0.135, 0.138 |

No sample below d_safe = 0.10 m and no contact in these cells. Readings:

- **Static: clear gain**, repeated in J01, J04, J11 (61, 64, 62 %; same static behaviour, before the mixed rule).
- **Moving: no gain in path time**, and less of the circle is touched than with TPPC. Larger gap, cleaner shape. J02, J09
  (previous build): 31, 34 %.
- **Combined: small gain in path time, overlapping ranges** (34–39 against 24–35); 7.5–8.0 s of waiting in 30 s, and the
  hand stands still off the path for 1.8–4.5 s (`defects.py`).

## 3. Variants tried and rejected (Runtime, seed 0 unless stated)

| Variant | Cells | Outcome |
|---|---|---|
| one straight shift | D03, D06, D11 | static on path 50 %, but leaves the circle early (190 deg missed per 6 s) |
| deformed path + TPPC | F02, F10 | static min gap **0.090 m, 0.46 s below d_safe**; combined 16 % |
| TPPC for the still, detour for the moving (hybrid) | F04, F07 | static = TPPC alone (16 %); combined 13 % |
| pass BEHIND the still ball | H01, H03, H04, I01–I03 | follows the circle seen from the front, then sticks at the joint 4 limit; combined 9–14 % |
| two detours at once, still and moving | F09, G03, I05, J03, J06, J12 | combined 37, 36, 39, 26, 33, 29 %; median jerk 15–26 against 4–7 (`jerk_p50`) |
| moving detour only, forced (`HN`) | F08, G05, J07, J13 | combined 35, 34, 37, 35 %: became the automatic rule |
| filter obstacle memory 2 s | D01, D02 | table point remembered as a wall, hand pushed 0.4 m away (F-8-172) |

Ball at +y (`pentagon_ball_left`): H06, H07 (TPPC), I03, I06 all read 0.087–0.092 m, only in the first 0.4 s: the ball
is born next to the hand. Not caused by the reference.

## 4. Limits

- With d_safe 0.10 m, the capsule radius and the mask dilation, the hand centre line must stay about 0.245 m from the ball
  centre, i.e. one circle radius (Derived): about 120 deg of the circle cannot be approached within 5 cm, whatever the
  detour. Coming closer needs a smaller d_safe, not a better reference.
- One to three runs per cell type; seeds change only the start phase and the perception noise.
- Every parameter was tuned on these scenarios. Obstacles are modelled as spheres of 0.05 m; the camera position is
  hard-coded for the DIAG scene. Not for the real robot as it stands.
- The whole-arm desk check (`arm_check.py`) had shown joint 4 at its limit for the passage behind the ball; Gazebo
  confirmed that this signal must count as a rejection.

## 5. Consequences of modification

- Removing `pentagon_reference: deformed` touches only the new node, its launch choice and the `def_*` keys.
- `entries_from_links(..., with_tracks=True)` (R7 `utils/reference_phase.py`) is shared: R7 cannot be dropped alone.
- A change of capsule radii, mask dilation or d_safe changes the displacement directly (`off` in `ObstacleStore`).

Evidence: `~/franka_baseline_evidence/cbf_reactivity/r9_deformed_path_20261214/` (cells, scripts, `path_deform_snapshot_*`,
videos in `videos/finali/`). First comparison videos (`videos/1_*`…) show the superseded one-shift version.

> **Video retention (2026-12-20, C-130).** Kept: `finali/1_statico`, `finali/3_misto`, `tppc_v0_v1_v2/3_misto`. The other videos named here were deleted; reasons and
> regeneration: [`TPPC_CLEANUP_SECOND_PASS.md`](../TPPC_CLEANUP_SECOND_PASS.md).

## 6. User verdict (2026-12-15)

After watching `videos/finali/` the user prefers solo TPPC **visually**: TPPC looks like it goes around the obstacle,
while the R9 reference jumps and the circle no longer looks like a circle. The higher on-path share of R9 does not
outweigh this. Consequence: "% of time within 5 cm of the path" alone is not an acceptance metric for this goal;
smoothness and the shape of the traced loop must be judged too (videos plus a jerk/shape measure). R9 stays opt-in,
default off; no further R9 work until the user picks a direction.
