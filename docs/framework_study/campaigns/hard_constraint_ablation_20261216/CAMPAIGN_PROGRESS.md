# Campaign progress: hard constraints and constraint ablation

Plan: [CAMPAIGN_PLAN.md](CAMPAIGN_PLAN.md). Machine state: `EXPERIMENT_MATRIX.csv`, `CHECKPOINT.json` (always current).
This file is the human log, newest entry last.

**Resume (one command)** — from the repository root:

    cd docs/framework_study/campaigns/hard_constraint_ablation_20261216/scripts && nohup python3 -I campaign_runner.py run >> ../logs/runner.out 2>&1 &

`python3 -I campaign_runner.py status` prints the counts and the next experiment. Done experiments are never repeated.
After phase D: rank (`scripts/rank.py`), append phase E with `campaign_runner.py add-validation A0 <best>`, run, re-rank,
render videos.

## Log

### 2026-12-16 18:17 — set-up, phases A–B started
- Implementation of the experimental flags (plan §2); 7 new tests + 12 neighbouring files: 968 passed; container
  rebuilt (`colcon build --packages-select franka_experiments`); build fingerprint in `CHECKPOINT.json`.
- Matrix: 132 experiments (A 4, B 4, C 20, D 104). Runner started `--until B` to smoke-test the flags in real runs.
- E001 (A0 S1) reproduces the recorded R01 (same configuration, earlier build, flags absent): min gap 0.122 vs 0.121 m,
  on-path 26 % vs 23 %, max depth 0.33 vs 0.31 m.
- Metric validation on the R01 frames → plan §9 changes 1–2 (shortcut needs the hand near the path plane; censored
  encounters), made before any ranking.
- Finding F-8-201 (shipped, pre-existing): OSQP 0.6.7 returns `x` as an object array of `None` on a primal-infeasible
  problem; `accept_iterate`'s `np.isfinite` raises `TypeError`, which `_solve` catches → brake. The arm brakes as
  intended, but the log line reports a TypeError, not infeasibility. The campaign records the solver status first.

### 2026-12-16 18:53 — phases A–B done, C–D started
- A0: S1 0.122 m, M1 0.159 m comply. **M2 −0.013 m (contact) and M3 0.071 m fail the gate** (F-8-202). 0 of 14 A0
  obstructing encounters are circumventions (12 retreats).
- H0: hard slack really 0 (start-up WARN; the retreat-cap and self-shadow families have 0 rows in every tick, checked
  on 25 k ticks). Primal infeasible 81 / 23 / 7 / 22 % of ticks (S1/M1/M2/M3), 0 numerical failures, 0 empty declared
  boxes. S1 safe but stopped and σ_min 0.033; M1–M3 contacts during brake fallback (F-8-203).
- Start-up stalls E003, E008 retried successfully (F-8-204).
- `metrics --all` re-run (E001/E002 had metrics errors: script installed after they ran). Runner relaunched for C–D
  (`run`, 124 experiments).
- Gate implication: if A0 itself fails M2/M3, a config compliant in all four scenarios must beat REF on safety. Plan §6
  already orders non-compliant configs by failed items, violation integral, then score; no unsafe config will be
  called the winner.

### 2026-12-16 21:58 — phase D in progress
- 73/132 done, 0 failed (start-up stalls retried by the watchdog). Runner pid 435242 (`run`, until D).
- Plan §9 changes 3 (fallback-violation diagnostics) and 4 (no-compliant-winner rules) made at 18:56 and 19:05, before
  any phase C/D result was inspected.
- Interim (not a conclusion): H5 (slew removed) cuts primal infeasibility to 0–2 % of ticks; no configuration is yet
  compliant in all four scenarios.

### 2026-12-17 03:25 — campaign complete
- 148/148 experiments done, 0 failed: phases A–D (132) and phase E (A0 and H45 on seeds 1–2, 16 cells). Five
  start-up stalls in four experiments were retried by the watchdog.
- Ranking (`analysis/`, seed 0, plan §6): **no configuration, A0 included, is compliant in all four scenarios.**
  Phase E candidate (least-unsafe): H45. Worst: H3.
- Phase E: H45's lead does not reproduce (M2 contact on seeds 1–2). A0 is stable across the three seeds.
  Recommendation: adopt none (REPORT §8).
- Metric validation by video (after the ranking, an acknowledged deviation): retreat, unsafe and circumvention
  classes confirmed on E001, E003r1 and E019. Circumventions are duck-and-pass manoeuvres with a 0.09–0.14 m inward
  dip. A 0.10 m retreat-threshold sensitivity check leaves the ordering unchanged (REPORT §6).
- 14 cells rendered from the Gazebo state logs. 12 comparison videos composed (main ×4 full + 4 clips; worst-safe
  S1 and M2). Fixed in `compose3.py`: drawtext texts are now passed as files (a `%` in the summaries had suppressed
  them). The four main videos were opened in VLC.
- Records: REPORT.md complete; F-8-207 addendum; CHECKPOINTS C-119. Nothing committed; no default changed; REF
  unchanged (D-8-4).
- **Resume:** nothing left to run. `python3 -I scripts/campaign_runner.py status` reports 148 done.
