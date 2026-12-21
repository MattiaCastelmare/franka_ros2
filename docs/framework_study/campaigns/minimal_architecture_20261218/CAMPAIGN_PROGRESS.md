# Minimal-architecture campaign: progress log

Plan: [CAMPAIGN_PLAN.md](CAMPAIGN_PLAN.md). State: `EXPERIMENT_MATRIX.csv`, `CHECKPOINT.json`. Results: `RESULTS.csv`,
`metrics/P##.json`, `manifests/P##.json`.

**Resume (one command):**
`cd docs/framework_study/campaigns/minimal_architecture_20261218/scripts && nohup python3 -I campaign_runner.py run >> ../logs/runner.out 2>&1 &`
(start the container first if it is stopped: `docker start franka_ros2`). A done experiment is never rerun.

### 2026-12-18 15:48 — set-up done, E1–E4 started
- The container was stopped (host reboot); restarted. Install = source at the start (fingerprint 8da4d651).
- Implementation (plan §2): `_step4_box` plus 2 default-true switches. Tests: 3 new tests pass, plus the 6
  previous-campaign box tests. 19 pre-existing failures in 2 perception-side files, identical on the
  pre-campaign code. Rebuilt.
- E0 = REF reused from the previous campaign's E001 / E002: matrix rows P01, P02. Metrics recomputed with this
  campaign's script, identical to before (gap 0.1221 / 0.1587 m) plus the new slew-step columns (REF: step > 0.5 on
  1.0 / 1.7 % of ticks, the slew yield).
- Runner started for P03–P10.

### 2026-12-18 16:12 — P03–P05 invalid, rerun
- First pass at 41–46 Hz (host slowdown; plan §9 change 1). Reruns P03r1–P05r1 at 99 Hz. Invalid metrics in
  `metrics/invalid/`.

### 2026-12-18 16:25 — targeted extra X1 (plan §9 change 2)
- All ten main cells valid. E1 is the only removal passing the gate, and it fails the T / C tolerance; E2–E4 fail
  d_safe. X1 = E4 + Link Speed Cap added as P11 (S1) and P12 (M1). Both done by 16:31.

### 2026-12-18 17:27 — campaign complete
- Renders for P03r1–P12; E0 renders reused from the previous campaign. Videos: main (E0 | E4), e0_vs_e1,
  progressive (5 panels), full and half-speed clips. Validation frames checked.
- REPORT.md written. Records: CHECKPOINTS C-121, PROGRESS F-8-208…F-8-213. `code_changes.patch` saved.
- Outcome: simplest satisfactory configuration = E0 (REF). Nothing adopted. Waiting for the user.
