# TPPC ON vs OFF: campaign progress

The plan is `CAMPAIGN_PLAN.md`. The matrix is `EXPERIMENT_MATRIX.csv`; the machine state is `CHECKPOINT.json`.

## Resume

```
cd /home/mattia/Git/franka_ros2/docs/framework_study/campaigns/tppc_on_off_20261218/scripts && nohup python3 -I campaign_runner.py run >> ../logs/runner.out 2>&1 &
```

- Run it **on AC power only**: on battery the QP misses the 97 Hz validity gate.
- `scripts/ac_waiter.sh` waits for AC and then starts the runner.
- The runner skips finished cells.

## Log

| time (2026-12-18) | event |
|---|---|
| 19:33 | Campaign created. R01/R02 = E0 cells reused as the run-to-run reference. Build fingerprint a791a8b6 / 564fbaa1 / 1d6d5440. |
| 19:36 | P01 (B, S1) done, QP 99.6 Hz. |
| 19:39 | P02 (T, S1) done, QP 99.7 Hz. |
| 19:42–19:45 | P03/P04 (M1) invalid: QP 67.5 / 67.9 Hz after display-modeset events (plan §9 change 1). |
| 19:50–19:53 | P03r1/P04r1 invalid: QP 93 / 71 Hz, laptop on battery (plan §9 change 2). The AC waiter was started. |
| 19:54–20:04 | S1 rendered. Camera intrinsics fitted for the arrows (`analysis/camera_calib.json`, median 1.5 px on the path markers). S1 videos built. |
| 20:05–20:15 | S1 analysis: encounter geometry (`enc_geometry.py`); paired solves extended with the active families of both solves. |
| 22:20–22:28 | AC online. P03r2 (B, M1) 98.2 Hz and P04r2 (T, M1) 99.9 Hz: valid. |
| 22:33–22:45 | M1 analysis (`tppc_analysis.py`, `enc_geometry.py`, `compare.py`, `plot_diag.py`), M1 renders, frame checks. B's M1 violation coincides with a perception dropout (F-8-222); paired effect 0.13 (F-8-223). REPORT.md completed; S1 Table 5 nominal-opposition shares corrected. |
