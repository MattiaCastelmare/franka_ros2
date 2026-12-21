# Campaigns: status (2026-12-20)

Central entry point: `../TPPC_RESEARCH_INDEX.md`. Raw evidence is under `~/franka_baseline_evidence/cbf_reactivity/<evidence dir>/`.
**Historical** campaigns are not developed further. Their raw recordings were losslessly compressed on 2026-12-20
(`*.db3`, `*.csv`, `*.log`, `*.tlog`, `*.pkl`, `*.txt`, `*.tar`, `*.json` ≥ 1 MB → `*.zst`). Their intermediate
video renders were removed (cleanup C-129). Each evidence directory has a `CLEANUP_20261220.md` that lists what
changed and how to restore it.

| campaign (docs) | evidence dir | status | role |
|---|---|---|---|
| `tppc_final_20261219/` | `tppc_final_20261219` | **ACTIVE, final** (untouched by the cleanup) | final A/R/P comparison, final reports, paper outline, literature, hardware protocol |
| `tppc_unified_20261218/` | `tppc_unified_20261218` | **ACTIVE dependency** + historical | v0–v5 history; 4 cells reused by the final campaign (B01, B02, V301, V302r1: untouched, uncompressed) |
| `link_speed_ablation_20261218/` | `link_speed_20261218` | historical | Link Speed Cap removal decision (D-8-6) |
| `tppc_on_off_20261218/` | `tppc_on_off_20261218` | historical | TPPC v0 contribution analysis |
| `minimal_architecture_20261218/` | `minimal_arch_20261218` | historical | progressive constraint removal; REF (E0) freeze (D-8-5) |
| `hard_constraint_ablation_20261216/` | `hard_ablation_20261216` | historical | all-hard 2⁵ factorial ablation |

**Videos:** since the second cleanup pass (C-130) each historical campaign keeps only a few representative videos. List and
reasons: `../TPPC_CLEANUP_SECOND_PASS.md` §3.

Older studies (R4–R10, State Governor, zone fade, Stage 5/5x, …) have their records in `../refactoring/`,
`../PROGRESS.md` §4 and `../CHECKPOINTS.md`. The map is in `../TPPC_RESEARCH_INDEX.md` §9.

**Container paths:** the historical campaigns' scripts read `/home/user/<campaign>` in the `franka_ros2` container.
Those copies were deleted on 2026-12-20, being byte-identical duplicates of the host evidence. To re-run a
historical script, `docker cp` the host evidence directory back, or point the script at the host path. Restore any
`*.zst` first with `zstd -d --keep`.
