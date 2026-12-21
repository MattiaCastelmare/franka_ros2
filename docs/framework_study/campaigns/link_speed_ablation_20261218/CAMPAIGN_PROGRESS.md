# Isolated Link Speed Cap ablation: progress

The plan is `CAMPAIGN_PLAN.md`; the matrix is `EXPERIMENT_MATRIX.csv`; the state is `CHECKPOINT.json`.

## Resume (on AC power only; after the TPPC campaign's M1 cells)

```
cd /home/mattia/Git/franka_ros2/docs/framework_study/campaigns/link_speed_ablation_20261218/scripts && nohup python3 -I campaign_runner.py run >> ../logs/runner.out 2>&1 &
```

`scripts/after_tppc_waiter.sh` does this automatically: it waits for the TPPC runner to exit, AC power and no other
runner or render.

## Log

| time (2026-12-18) | event |
|---|---|
| 20:23 | Matrix initialised: R01 and R02 = E0 (E001 and E002 reused), L01 and L02 pending. R01 / R02 metrics identical to the TPPC campaign's. |
| 20:25–20:40 | Code and runtime check of the cap (sign, binding term: F-8-220, F-8-221). `vlink_series.py` written; strip panel added. Plan written. Waiter queued (host on battery). |
| 22:28–22:33 | L01 (S1) 99.9 Hz and L02 (M1) 99.8 Hz: valid. Runtime checks (a)–(e) passed: n_spd = 0, no G_SPD row, s_spd ≡ 0, other families present, 43–49 live keys identical to REF apart from the switch. |
| 22:35–22:50 | Metrics, `compare_ls.py`, `tppc_analysis.py`, `enc_geometry.py`, `vlink_series.py`; L02 violates d_safe by 2.9 mm (F-8-224); TPPC interaction (F-8-225). |
| 22:43–22:53 | L01/L02 rendered; a GUI tooltip under the resting mouse pointer was captured in both. |
| 22:55–23:00 | Main videos and clips built; tooltip box replaced by the same static region of the REF panel (REPORT §4); frame checks; REPORT.md complete. Decision table: safety deteriorated → retain temporarily. |
