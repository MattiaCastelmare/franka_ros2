# R7 — Obstacle-aware reference for the pentagon commander

Status: **implemented, opt-in, default off, uncommitted. Not validated: d_safe is violated in the moving scenario** (F-8-169). Branch
`experiment/obstacle-aware-reference`. Approved by the user on 2026-12-14. Labels: `00_INDEX.md` §2. Simulation only.

## 1. Problem

The shipped `pentagon_qddot_commander` advances its phase with time, also while the filter holds the arm away from the
path. The arm falls behind and cuts through the circle: in S01–S03 (TPPC v0) it is within 5 cm of the path for
18 / 35 / 26 % of the episode (Runtime).

User decisions: stop in advance; with a still obstacle move the target forward on the circle; wait about 1 s before that.

## 2. What was added

| File | Content |
|---|---|
| `franka_experiments/utils/reference_phase.py` | `ObstacleAwarePhase(TimingLaw)`, `RefPhaseConfig`, `ObstacleSet`, `clearance`, `entries_from_links`. Pure NumPy |
| `franka_experiments/nodes/obstacle_aware_commander.py` | Subclass of `PentagonQddotCommander`; overrides `_build_timing_law` and extends `_tick`. Same node name and topics. Publishes `/NS_1/reference_state` |
| `setup.py`, `torque_control_stack.launch.py`, `gz_cbf_stack.launch.py` | entry point; `pentagon_reference:=time\|obstacle_aware` (default `time`); `ref_*` keys in `stage5_set`; topic bagged; mode in the manifest |
| `test_reference_phase.py`, `test_obstacle_aware_commander.py`, additions to two launch tests | 18 + 3 + 2 tests |

The filter, TPPC and the shipped commander are unchanged (Verified, `git diff`).

States (Verified, `ObstacleAwarePhase`):

- **RUN.** Nominal rate. Brakes with bounded phase acceleration so as to stop before the first point predicted occupied
  in the next 1.5 s of motion, or at once if the measured hand gap is below d_safe + 0.02 m. Until the first
  constraint the output is bit-identical to `LinearTimingLaw` (tested).
- **WAIT.** s frozen. → RUN when the path ahead is free and the hand is within 5 cm of P(s) (or after 3 s). → SKIP when
  the blocker has been still for 1 s, or after 4 s.
- **SKIP.** s jumps forward to the first free point beyond the blocked arc, zero rate. → RUN when the hand is within
  5 cm. Next free point after 5 s.

Occupied: C(s, τ) < d_safe + 0.03 m; free: C > d_safe + 0.05 m. C uses the sphere model and rigid hand translation of
`tppc.predict_conflict`, with the obstacle moved at its tracked velocity.

**Deviations from the approved plan, both from recorded data.**

- The margins are 0.03 / 0.05 m (plan: 0.05 / 0.08 m). Perceived gaps are already about 5 cm smaller than the true ones
  (F-2-8), and the planned values left the free arc marginal (free probability 0.6 at 270–285° with the current ones).
- Points below z = 0.05 m (the table) do not stop the reference: the table reads 0.11 m at the bottom of the circle, so
  the reference would have stopped on every lap of an empty scene. The CBF keeps its table rows.

## 3. Runs (DIAG scene, `pentagon_on_path`, seed 0, 30 s, TPPC v0, real depth, n = 1; Runtime)

| | S01, reference on time | R01, **invalid** (F-8-167) | R02, obstacle-aware |
|---|---|---|---|
| Truth min gap | 0.130 m | 0.130 m | **0.025 m** |
| Time below d_safe | 0 s | 0 s | **1.43 s** |
| Contact | no | no | no |
| Within 5 cm of the path, whole episode | 18 % | 17 % | 44 % |
| … excluding WAIT | 18 % | 17 % | 48 % |
| Arc travelled on the path | 0.67 laps | 0.71 laps | 1.68 laps |
| Coverage (10° sectors) | 31 % | 31 % | 56 % |
| Net laps of the hand | 3.55 | 3.52 | 0.82 |
| Jerk p50 / p99 | 8.8 / 170 | 8.3 / 158 | 4.4 / 150 |

R01 never received a distance message, so it is a replicate of the shipped reference. In R02 the reference does what
was asked: 4 stops before the ball (about 1 s each), 4 skips, 3 resumes; RUN 13.4 s, WAIT 4.0 s, SKIP 12.4 s. Net laps
are lower because the arm now goes back and forth around the ball (the wrapped angle does not count that as a lap).

**Safety criterion failed.** On the 4th skip (t = 27.2 s) the perception lost the ball for 1.45 s while the hand was
behind it on the camera's line of sight. No obstacle row existed, and `link8#0` closed to 25 mm. See F-8-168. The
planned `moving` and `combined` cells were run only after the user approved the obstacle memory (§3.1).

Evidence: `~/franka_baseline_evidence/cbf_reactivity/r7_reference_20261214/` (`container/cells`, `analysis/r7_metrics.jsonl`,
`scripts/r7_metrics.py`, `scripts/r7_viol.py`, `scripts/r7_blind.py`, `scripts/r7_line_of_sight.py`,
`scripts/r7_viol_mov.py`;
`videos/0_statico_PRIMA_della_memoria_non_sicuro.mp4` is S01 vs R02).

### 3.1 With the filter's obstacle memory held for 2 s (approved 2026-12-14, simulation only, no source change)

Overrides `enable_obstacle_memory=true; memory_hold_s=2.0` through `r5_wrap.launch.py`; every other memory parameter as
shipped (erosion 0.20 m/s, no occlusion test). Arm `TRM`, seed 0, n = 1 per scenario (Runtime). S01–S03 ran **without**
memory, so the comparison changes two things at once. R03 was a first static run before a fix: an unreached SKIP target
advanced to the next lap (3.20 → 4.19) instead of the next free point (`_free_point(beyond=False)`, test tightened).

| | Static S01 → R04 | Moving S02 → R05 | Combined S03 → R06 |
|---|---|---|---|
| Truth min gap [m] | 0.130 → 0.144 | 0.143 → **0.094** | 0.125 → 0.158 |
| Time below d_safe [s] | 0 → 0 | 0 → **0.42** | 0 → 0 |
| Within 5 cm of the path | 18 → 43 % | 35 → 36 % | 26 → 67 % |
| … excluding WAIT | 18 → 49 % | 35 → 71 % | 26 → 76 % |
| Arc travelled on the path [laps] | 0.67 → 1.61 | 1.54 → 1.61 | 1.01 → 1.14 |
| Coverage | 31 → 56 % | 100 → 100 % | 36 → 47 % |
| WAIT / SKIP [s] | 5.4 / 11.7 | 15.6 / 0 | 12.6 / 5.9 |
| Jerk p50 / p99 | 8.8/170 → 4.2/126 | 8.8/137 → 8.5/146 | 9.4/168 → 7.6/159 |

R03 (static): 0.150 m, 1.60 laps. No contact in any cell. Reading:

- Static: clear gain, safe in both runs. Same-seed runs are near-replicates (F-8-164), so this is one scenario.
- Combined: more time on the path, but mostly by standing on it; the arc travelled grows by 13 % only.
- Moving: **no gain** (the reference waits half of the episode) and d_safe violated (F-8-169).

Videos: `1_statico_confronto.mp4`, `2_dinamico_confronto.mp4`, `3_misto_confronto.mp4`.

> **Video retention (2026-12-20, C-130).** Kept: `0_statico_PRIMA_della_memoria_non_sicuro`, `2_dinamico_confronto`. The other videos named here were deleted; reasons and
> regeneration: [`TPPC_CLEANUP_SECOND_PASS.md`](../TPPC_CLEANUP_SECOND_PASS.md).

## 4. Consequences of modification

- The reference does not create the blind interval, but SKIP makes the arm pass slowly and closely behind the ball,
  where the self-mask hides it. Any motion generator that does so meets the same hole (F-8-21, F-8-153, F-8-165).
- Do not use `pentagon_reference:=obstacle_aware` outside simulation.
- While the reference waits for a moving obstacle the arm is free to drift behind it, into the self-mask.
- Proposed next step (needs approval, changes the filter): memory for every control point that saw the track, not only
  the last one, together with the missing ḣ terms (F-8-166).
