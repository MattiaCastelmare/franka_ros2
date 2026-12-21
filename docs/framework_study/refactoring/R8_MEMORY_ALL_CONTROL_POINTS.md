# R8 — Obstacle memory on every control point, with its own ḣ

Status: **implemented, opt-in, default off, uncommitted; not recommended as it stands.** Branch
`experiment/obstacle-aware-reference`. Approved 2026-12-14, simulation only. Labels: `00_INDEX.md` §2. Follows
`R7_OBSTACLE_AWARE_REFERENCE.md`.

## 1. Change (Verified)

- `memory_all_control_points` (false): `ConstraintBuilder.build` keeps one entry per (track, control point); the trigger
  gap is tested on the track's closest point. False = shipped single row.
- `memory_hdot_terms` (false): the row's v_obs is n̂ᵀv (clamped by `vobs_hdot_max`) + erosion rate, the missing part of
  ḣ in F-8-166. Checked against the numerical derivative of h.
- Files: `cbf_state_rows.py`, `config.py`, `fr3_control.yaml`, test harness, `test_cbf_memory_all_cp.py` (9 tests).
  Suites: 2385 passed / the same 35 known failures; 214 passed.

## 2. Runs (DIAG, TPPC v0, R7 reference, memory 2 s, seed 0, 30 s, n = 1; Runtime)

| | Static A01 | Moving A02 | Combined A03 |
|---|---|---|---|
| Truth min gap [m] | 0.127 | 0.117 | 0.162 |
| Below d_safe / contact | 0 s / no | 0 s / no | 0 s / no |
| Within 5 cm of the path (single-row memory: R04/R05/R06) | 40 % (43) | 13 % (36) | 65 % (67) |
| Arc on the path [laps] (R04/R05/R06) | 1.20 (1.61) | 0.40 (1.61) | 1.00 (1.14) |

**The runs do not show that R8 works.** No ball was lost in any of the three, so the new rows never did their job
(`r8_ghosts.py`). What the memory remembered was almost only table points (6.7 of 7.0 track-seconds in A01): phantom rows
(F-8-170). In A02 the low path time starts before the first memory row: the 4 s wait expired and the target jumped to
the far side while the ball was still moving.

Open loop on the recorded violations (`r8_openloop.py`, motion not corrected by the row; Derived):

- R02, `fr3_link8#0`: the new row reads 0.08 m when the truth is 0.129 m; it would have acted before d_safe was reached.
- R05, `fr3_link5#0`: the new row reads 0.14 m at a true 0.101 m; little help. Cause there: F-8-171.

## 3. User verdict on the R7/R8 behaviour (2026-12-14)

Rejected: the arm gets stuck in a minimum, oscillates with the moving obstacle, or deviates too much; "it must still
try to follow the trajectory". Confirmed on truth (`defects.py`): hand deep inside the circle (r < 0.15 m) 25 % of the
time in R04 and 23 % in A01 against 17 % in S01; direction reversals 12 and 10 in R06 and A03 against 2 in S03. No full
stop off the path was found. Cause (Verified, `ObstacleAwarePhase._skip`): the target jumps beyond the blocked arc and the
hand takes the chord through the circle, so the arc near the ball is never attempted.

## 4. Proposed direction (not approved)

A deformed path instead of a jumping target: s stays continuous, P(s) is displaced just enough to keep the hand clear.
Geometry only, hand control points, static on-path ball (`detour.py`, Derived): with a true gap of 0.12 m the displacement
exceeds 5 cm on 33 % of the circle, max 0.22 m, mean 0.05 m. Passing on the camera side costs the same and keeps the arm
where perception is conservative (F-8-171). Not checked: other links, joint limits, self-collision.

Evidence: `~/franka_baseline_evidence/cbf_reactivity/r8_memory_20261214/`.
