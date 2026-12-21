# Second cleanup pass: curated evidence (executed 2026-12-20, checkpoint C-130)

Scope: `~/franka_baseline_evidence/` (`EV/`) only. It follows the first cleanup (C-129, `TPPC_CLEANUP_REPORT.md`) and
applies a scientific selection instead of a duplicate check. Every historical video was reviewed against its campaign
report.

## 1. Result

| | before | after |
|---|---|---|
| Historical videos | 129 | **37** (92 deleted, 97 MB) |
| Final-campaign videos (protected) | 52 | 52 |
| Files deleted in total | – | 7,725 (1.10 GB) |
| Free disk space | 319.59 GB | 320.67 GB (**+1.07 GB**) |

- **Videos were a clutter problem, not a space problem:** all 129 took 158 MB. About
  89 % of the space came from 6,834 automatic per-cell plots.
- **What still fills `EV/` (≈ 35 GB)** is raw recordings (`.npz` 15.8 GB, `.zst` 14.3 GB, `.db3` 1.8 GB). They are
  protected by the request and were not touched.

## 2. Videos, campaign by campaign

| campaign (`EV/cbf_reactivity/`) | question | outcome | relevance now | before | kept | deleted | deleted MB |
|---|---|---|---|---|---|---|---|
| `tppc_unified_20261218` | TPPC v0–v5 in one architecture | v3 best compromise; none beats HOCBF-only | relevant: source of the method choice | 24 | **7** | 17 | 23.4 |
| `link_speed_20261218` | Is the Link Speed Cap needed? | 2.9 mm violation without it; removed for research (D-8-6) | relevant: design decision | 8 | **3** | 5 | 6.6 |
| `tppc_on_off_20261218` | What TPPC v0 adds to the frozen REF | different strategy, worse tracking in S1 | relevant: design history | 4 | **2** | 2 | 1.4 |
| `minimal_arch_20261218` | Which constraints can be removed? | none safely; REF (E0) frozen (D-8-5) | relevant: design decision | 12 | **3** | 9 | 6.8 |
| `hard_ablation_20261216` | All-hard vs soft constraints (2⁵) | no configuration safe everywhere | relevant: likely reviewer question | 12 | **3** | 9 | 9.1 |
| `r10_hocbf_terms_20261215` | Second-order HOCBF terms, Retreat Cap, State Governor, PIECE, speed cap | geometric term adopted; Retreat Cap and Governor off (D-8-3, D-8-4) | relevant: design decisions | 17 | **5** | 12 | 12.4 |
| `r9_deformed_path_20261214` | Deformed reference path | rejected by the user on video | abandoned approach | 9 | **3** | 6 | 5.1 |
| `r8_memory_20261214` | Obstacle memory on every control point | rows never acted; rejected | abandoned approach | 3 | **0** | 3 | 2.1 |
| `r7_reference_20261214` | Obstacle-aware reference | two d_safe violations (F-8-168, F-8-169); not validated | abandoned approach | 4 | **2** | 2 | 1.3 |
| `tppc_v0_3scen_20261214` | TPPC v0 in three scenarios | baseline of R7–R9 | superseded by the unified campaign | 3 | **0** | 3 | 3.0 |
| `r5_e123_20261202` | First TPPC prototypes v0–v2 vs go-around (R6) | v0 circulates; v2 violates d_safe | superseded by the unified campaign | 4 | **1** | 3 | 3.4 |
| `wei_circulation_20261201` | Literature baseline: Wei et al. circulation (R4) | does not remove the on-path stall | relevant: comparison with the literature | 4 | **2** | 2 | 3.8 |
| `viz_opt_ab_20261201` | QP formulation A vs B, valid visual run | both stall at the static ball (F-8-143) | motivates circulation | 1 | **1** | 0 | 0.0 |
| `viz_p24piece_20261201` | Same A vs B, preliminary | all B runs invalid (QP rate) | superseded | 3 | **0** | 3 | 3.4 |
| `state_governor_onoff_viz_20261125` | State Governor on/off, visual | no safety difference, single seed | superseded by SHP-2 and R10 | 3 | **0** | 3 | 3.3 |
| `state_governor_shp2_20261124` | State Governor ablation (270 cells) | protects three margins in targeted scenarios | legacy mechanism, off | 9 | **2** | 7 | 5.1 |
| `zone_fade_ab_20261124` | Zone fade on/off | never active in realistic scenarios; disabled | legacy mechanism, off | 5 | **1** | 4 | 4.5 |
| `governor_abc_20261123` | Phase governor A/B/C | costs throughput, buys no clearance | legacy mechanism, off | 3 | **2** | 1 | 1.9 |
| `cmd3_governor_20261123` | Phase governor pilot | every cell fails the rate gate | superseded by governor_abc | 1 | **0** | 1 | 0.6 |
| **total** | | | | **129** | **37** | **92** | **97.4** |

Campaigns without videos, reviewed and left as they are except for per-cell plots (§5): `compute_opts`, `o1_executor`,
`opt_diag`, `profiling_p24piece`, `r5_e0_decomposition`, `sg_rootcause`, `sg_stage5`, `sg_stage5x`,
`tangential_audit`, `governor_default_off`, `zone_fade_default_off`, `container_preserve_20261201`. The sealed
`baseline_f708991`, `refactor_*`, `integration_*` and `cbf_monoliths_prep_*` have no videos and were not touched.

## 3. The 37 videos kept, and why

| campaign | file (under `videos/`) | reason |
|---|---|---|
| `tppc_unified_20261218` | `overview_M1_clip.mp4` | half-speed violation encounter of all versions (talk / paper supplement) |
| `tppc_unified_20261218` | `overview_M1_full.mp4` | main v0-v5 comparison (7 panels), moving ball; v0/v3/v4 violation at 25-26 s |
| `tppc_unified_20261218` | `overview_S1_clip.mp4` | half-speed first pass of all versions (talk / paper supplement) |
| `tppc_unified_20261218` | `overview_S1_full.mp4` | main v0-v5 comparison (7 panels), static ball; cited by both reports |
| `tppc_unified_20261218` | `pair_B_V0_S1_full.mp4` | what circulation adds: HOCBF-only turns back, v0 passes the ball |
| `tppc_unified_20261218` | `pair_V0_V3_M1_full.mp4` | negative result: d_safe violation of v3 with the moving ball |
| `tppc_unified_20261218` | `pair_V0_V3_S1_full.mp4` | why v3 was selected: shallower pass and earlier rejoin than v0 |
| `link_speed_20261218` | `main_M1_clip.mp4` | half-speed view of the violation encounter |
| `link_speed_20261218` | `main_M1_full.mp4` | Link Speed Cap on/off, moving ball: the 2.9 mm violation |
| `link_speed_20261218` | `main_S1_full.mp4` | Link Speed Cap on/off, static ball (decision D-8-6) |
| `tppc_on_off_20261218` | `main_M1_full.mp4` | HOCBF-only violation (59 mm) during a perception dropout |
| `tppc_on_off_20261218` | `main_S1_full.mp4` | TPPC v0 contribution with the Link Speed Cap on: turn-back vs base-side pass |
| `minimal_arch_20261218` | `main_S1_full.mp4` | large view of the E4 contact: why the minimal set was rejected (D-8-5) |
| `minimal_arch_20261218` | `progressive_M1_full.mp4` | all five architectures E0-E4: E3 and E4 violations |
| `minimal_arch_20261218` | `progressive_S1_full.mp4` | all five architectures E0-E4: E1 excursion, E2 violation, E4 contact |
| `hard_ablation_20261216` | `main_M3_full.mp4` | no hard/soft configuration is safe (dense fallback bars of H3) |
| `hard_ablation_20261216` | `main_S1_full.mp4` | soft REF, least-unsafe hard (H45) and worst hard (H3), static ball |
| `hard_ablation_20261216` | `worstsafe_m2_M2_full.mp4` | contact of the soft REF at 13.2 s against the only compliant hard set (H345) |
| `r10_hocbf_terms_20261215` | `ABC_comparison_seed0.mp4` | effect of the second-order HOCBF terms; basis of the adopted geometric term |
| `r10_hocbf_terms_20261215` | `ABC_comparison_seed1.mp4` | two-way branch at the second encounter (R10 section 6.2); seed 2 repeats it |
| `r10_hocbf_terms_20261215` | `B_vs_BNOCAP_annotated_full.mp4` | Retreat Cap on/off: basis of D-8-3 |
| `r10_hocbf_terms_20261215` | `REF_vs_REFNOGOV_annotated_full.mp4` | State Governor on/off under TPPC: basis of D-8-4 |
| `r10_hocbf_terms_20261215` | `REF_vs_REFNOSPEED_annotated_full.mp4` | safety violation (87 mm) without the speed cap, perception error (F-8-193) |
| `r9_deformed_path_20261214` | `finali/1_statico.mp4` | abandoned R9: the jumpy behaviour the user rejected by video (static) |
| `r9_deformed_path_20261214` | `finali/3_misto.mp4` | abandoned R9: same, static plus moving obstacle |
| `r9_deformed_path_20261214` | `tppc_v0_v1_v2/3_misto.mp4` | only v0-v2 comparison in the combined scenario; v1 violation (89 mm) |
| `r7_reference_20261214` | `0_statico_PRIMA_della_memoria_non_sicuro.mp4` | abandoned R7: 25 mm near-contact while the ball is unseen (F-8-168) |
| `r7_reference_20261214` | `2_dinamico_confronto.mp4` | abandoned R7: d_safe violation (94 mm) and no gain with the moving ball (F-8-169) |
| `r5_e123_20261202` | `r6_iter4_moving_C_v0_v1_v2_sync_1x.mp4` | go-around, v0, v1 and v2 in one video; v2 violation (64 mm) |
| `wei_circulation_20261201` | `combined_5arms_sync_1x.mp4` | literature baseline: the only scenario where soft circulation helps a little |
| `wei_circulation_20261201` | `onpath_5arms_sync_1x.mp4` | literature baseline (Wei et al. VII-B): the static stall is not removed |
| `viz_opt_ab_20261201` | `static_moving_A_vs_B_sync_1x.mp4` | the stall at the static ball in both QP formulations: motivates circulation (F-8-143) |
| `state_governor_shp2_20261124` | `S4e_side_by_side_AB.mp4` | position trips with an overpowered barrier; plant-side cause still unverified (F-8-74) |
| `state_governor_shp2_20261124` | `T3_side_by_side_AB.mp4` | clearest State Governor effect: self-collision margin lost without it |
| `zone_fade_ab_20261124` | `S4e_side_by_side.mp4` | the only scenario where the zone fade acts; contact in both arms |
| `governor_abc_20261123` | `S1_side_by_side.mp4` | phase governor: lost throughput beside the path |
| `governor_abc_20261123` | `S2_side_by_side.mp4` | phase governor: presses on the barrier at the on-path ball |

Known defect: in both kept R9 videos a Gazebo side panel covers the right edge of the second view. The robot and the
obstacle are visible. Both are kept because they are what the user's verdict was based on.

## 4. The 92 videos deleted

| campaign | files (under `videos/`) | reason | source |
|---|---|---|---|
| `tppc_unified_20261218` | `pair_B_V0_M1_clip`, `pair_B_V0_S1_clip`, `pair_V0_V3_M1_clip`, `pair_V0_V3_S1_clip` | half-speed cut of a kept or overview video | state log |
| `tppc_unified_20261218` | `pair_B_V0_M1_full` | both arms are in overview_M1_full | state log |
| `tppc_unified_20261218` | `pair_V0_V4_M1_clip`, `pair_V0_V4_M1_full`, `pair_V0_V4_S1_clip`, `pair_V0_V4_S1_full`, `pair_V0_V5_M1_clip`, `pair_V0_V5_M1_full`, `pair_V0_V5_S1_clip`, `pair_V0_V5_S1_full`, `pair_V3_V4_M1_clip`, `pair_V3_V4_M1_full`, `pair_V3_V4_S1_clip`, `pair_V3_V4_S1_full` | v4 and v5 behave almost like v3; both are in the overview videos | state log |
| `link_speed_20261218` | `main_S1_clip` | cut of main_S1_full; no safety event | state log |
| `link_speed_20261218` | `unpatched/main_M1_clip`, `unpatched/main_M1_full`, `unpatched/main_S1_clip`, `unpatched/main_S1_full` | same video before the tooltip patch; patch documented in REPORT.md | state log |
| `tppc_on_off_20261218` | `main_M1_clip`, `main_S1_clip` | half-speed cut of the kept full video | state log |
| `minimal_arch_20261218` | `e0_vs_e1_M1_clip`, `e0_vs_e1_S1_clip`, `main_M1_clip`, `main_S1_clip`, `progressive_M1_clip`, `progressive_S1_clip` | half-speed cut of a full video | state log |
| `minimal_arch_20261218` | `e0_vs_e1_M1_full`, `e0_vs_e1_S1_full`, `main_M1_full` | every panel is contained in the progressive video | state log |
| `hard_ablation_20261216` | `main_M1_clip`, `main_M2_clip`, `main_M3_clip`, `main_S1_clip`, `worstsafe_S1_clip`, `worstsafe_m2_M2_clip` | half-speed cut of a full video | state log |
| `hard_ablation_20261216` | `main_M1_full`, `worstsafe_S1_full` | no behaviour beyond the kept comparisons; numbers in REPORT.md | state log |
| `hard_ablation_20261216` | `main_M2_full` | the REF contact is in worstsafe_m2_M2_full; the H3 manoeuvre is in the kept strip validation/val_circ_E019_H3_M2_zoom.png | state log |
| `r10_hocbf_terms_20261215` | `ABC_comparison_seed2` | repeats the seed-1 branch | state log |
| `r10_hocbf_terms_20261215` | `B_vs_BNOCAP_annotated_encounters`, `B_vs_BPIECE_annotated_encounters`, `REF_vs_REFNOGOV_annotated_encounters`, `REF_vs_REFNOSPEED_annotated_encounters`, `refviz/REFC113_vs_REF_annotated_encounters`, `refviz/REF_moving_annotated_encounters`, `refviz/REF_static_annotated_encounters` | slow-motion cut of an annotated full video | state log |
| `r10_hocbf_terms_20261215` | `B_vs_BPIECE_annotated_full` | PIECE not adopted; n = 1; numbers in R10 section 7 | state log |
| `r10_hocbf_terms_20261215` | `refviz/REFC113_vs_REF_annotated_full` | same cells (N01, G01) as REF_vs_REFNOGOV | state log |
| `r10_hocbf_terms_20261215` | `refviz/REF_moving_annotated_full`, `refviz/REF_static_annotated_full` | REF is panel E0/A0 of the kept minimal-architecture and hard-ablation videos | state log |
| `r9_deformed_path_20261214` | `1_statico`, `2_dinamico`, `3_misto` | superseded one-shift version of R9 | state log |
| `r9_deformed_path_20261214` | `finali/2_dinamico` | same verdict as the two kept R9 videos | state log |
| `r9_deformed_path_20261214` | `tppc_v0_v1_v2/1_statico`, `tppc_v0_v1_v2/2_dinamico` | v0-v2 rerun under the frozen architecture in the unified campaign | state log |
| `r8_memory_20261214` | `1_statico_memoria_completa`, `2_dinamico_memoria_completa`, `3_misto_memoria_completa` | abandoned; the new rows never acted in these runs, verdict and numbers in R8 | state log |
| `r7_reference_20261214` | `1_statico_confronto`, `3_misto_confronto` | abandoned approach; safe runs, numbers in R7 section 3.1 | state log |
| `tppc_v0_3scen_20261214` | `1_ostacolo_statico`, `2_ostacolo_dinamico`, `3_statico_e_dinamico` | the same v0 runs are the left panel of the kept R7 (static, moving) and v0-v1-v2 (combined) videos | state log |
| `r5_e123_20261202` | `r6_iter1_onpath_C_vs_TPPCv0_sync_1x` | camera drift (render artefact); go-around stall documented in R6 | state log |
| `r5_e123_20261202` | `r6_iter2_moving_C_vs_TPPCv0_sync_1x`, `r6_iter3_moving_C_vs_TPPCv0_vs_TPPCv1_sync_1x` | every panel is in iter4 | state log |
| `wei_circulation_20261201` | `moving_5arms_sync_1x`, `multi_5arms_sync_1x` | effects reported in the R4 results table; no contact | state log |
| `viz_p24piece_20261201` | `moving_A_vs_B`, `static_A_vs_B`, `static_moving_A_vs_B` | every B run is INVALID (QP 67-80 Hz); superseded by the valid viz_opt_ab video | **bag only** |
| `state_governor_onoff_viz_20261125` | `moving_governor_ON_vs_OFF`, `static_governor_ON_vs_OFF`, `static_moving_governor_ON_vs_OFF` | single seed, no safety difference; governor inert or near-identical in two of three; results table in README; State Governor covered by SHP-2 T3/S4e and R10 | **bag only** |
| `state_governor_shp2_20261124` | `S1_side_by_side_AB`, `S2_side_by_side_AB`, `S3_side_by_side_AB`, `S6e_side_by_side_AB`, `T1_side_by_side_AB`, `T2_side_by_side_AB`, `T5_side_by_side_AB` | arms visually identical or similar (README section 7); tables decide | **bag only** |
| `zone_fade_ab_20261124` | `S1_side_by_side`, `S2_side_by_side`, `S3_side_by_side`, `S6e_side_by_side` | the fade never activates: both arms ran identical code | **bag only** |
| `governor_abc_20261123` | `S3_side_by_side` | the three arms are statistically indistinguishable | **bag only** |
| `cmd3_governor_20261123` | `lab_governor_side_by_side` | phase-governor pilot: every cell fails the rate gate; superseded by governor_abc | **bag only** |

- **state log** (73 videos): every cell shown has its Gazebo state log, so the video can be rendered again.
- **bag only** (19 videos): November live screen captures without a state log. The exact frames **cannot** be
  recreated. The rosbag and ground truth of each run are kept, so the motion can be replotted or animated.

### Regenerating a "state log" video (procedure from the scripts; not re-tested in this pass)

1. Read the panels and cells in `videos/<name>_sync.json` (kept for almost every deleted video;
   `tppc_v0_3scen` has none: its cells are S01, S02, S03).
2. Find the recording: `EV/cbf_reactivity/<campaign>/{rec,container_rec,container/rec}/<cell>/state.tlog.zst`. For
   R5–R10 and TPPC v0 it may be in `EV/cleanup_20261219/container_residual/<campaign>/rec/<cell>/`.
3. Start the `franka_ros2` container. Copy the cell and its `rec/` folder back to `/home/user/<campaign>/` with
   `docker cp`, then run `zstd -d --keep` on the `.zst` files.
4. Render the cells: `scripts/render_set.sh <cell> …` (campaigns of 16–18 December, scripts in
   `campaigns/<name>/scripts/`), `scripts/r5_render.sh` (R5–R10), or `scripts/render_all.sh` (R4). It needs a screen.
5. Compose: `make_videos.py`, `compose_r5.py` or `compose_wei.py` in the same folder.

## 5. Other obsolete material removed

| rule | what | files | MB | still available |
|---|---|---|---|---|
| S2 | automatic logger plots of every cell (`joint_positions.png`, `cbf_min_h.png`, …), cited nowhere | 6,834 | 973.1 | the cell CSV next to each; `cleanup/scripts/replot_experiment_log.py` redraws them |
| S3 | copies of campaign plots in `container_preserve_20261201` | 19 | 4.6 | identical file in the campaign `plots/` |
| S4 | R10 plot overlays used to compose annotated videos | 41 | 4.0 | `analysis/**/*_series.npz` + the plot scripts |
| S5 | contact sheets in `state_governor_onoff_viz_20261125/frames/` | 10 | 6.4 | results table in its README |
| S6 | PDF plots of the official Wei et al. example | 116 | 9.6 | its `.pkl.zst` data, analysis JSON, `example1.png` |
| S7 | title and label text files for ffmpeg | 368 | 0.0 | rewritten by `make_videos.py` |
| S8 | logs and sync files of two framing tests (their metrics are kept) | 14 | 0.0 | – |
| S9 | Python bytecode, process-id files | 231 | 3.3 | – |
| – | empty directories outside protected and sealed trees | 113 | 0 | – |

**Replot check (R):** 8 cells from 5 campaigns were redrawn before the deletion. All 50 plots were produced; at most
3.3 % of the pixels differ noticeably. Two plots compared by eye have the same curves, with small font and margin
differences (probably another matplotlib version). Log: `second_pass_20261220/replot_check.log`.

**Plots kept:** the campaign summary figures (`plots/`), the video validation strips cited in the reports, and the
TPPC ON/OFF diagnostics.

## 6. Verification (V)

| check | result |
|---|---|
| Files removed vs plan (SHA-256 of all 68,624 files before and after) | identical sets: 7,725; no other file changed except the manifest, which was appended |
| Protected: final campaign, the 4 reused cells with `rec/`, backup | 1,582 / 1,582 identical; directory tree identical; backup `SHA256SUMS` OK |
| Sealed baseline/refactor directories and container-only files | 5,302 / 5,302 identical |
| Raw recordings, metrics, configurations, reports | none deleted (checked by file type against the hash lists) |
| Remaining videos | 89 / 89 readable (37 historical + 52 final) |
| Evidence paths cited in the documentation | all resolve |
| Repository | HEAD unchanged; only documentation under `docs/framework_study/` changed |

## 7. Kept because uncertain, or not removable

| item | size | reason |
|---|---|---|
| `baseline_f708991/00_pre_rebuild/container/ros2_ws_build.tar` | 1.09 GB | old colcon build tree, probably obsolete, but sealed and cited with its checksum by the baseline study. The largest remaining candidate: your decision |
| 28 empty directories in `refactor_r1_e3` and `refactor_r2` | 0 | sealed evidence, half of them under write-protected parents; permissions were not changed |
| 117 logger plots in `baseline_f708991`, `refactor_*`; 53 images in `container_residual` | ≈ 25 MB | sealed, or part of the first cleanup's record |
| `container_preserve_20261201/home_user/viz_abc_20261123_v(1, 2, 3)_*` | 0.57 GB | raw recordings of superseded camera tests; unique, so kept by the rule on raw recordings |
| Zero-byte log files | 0 | no content, but part of the recorded run directories |

- The old `SHA256SUMS*` lists of some campaigns now report the deleted files as missing. This is expected.
- The `franka_ros2` container was stopped when this pass started. It was not needed and was not started, so its two
  working copies were not checked again.

## 8. Records

- Plan and decisions: `EV/cleanup_20261219/second_pass_20261220/` (`VIDEO_DECISIONS.tsv`, `PLAN.tsv`, hashes before and
  after, `execute.log`).
- Manifest: 7,725 rows marked `C-130` appended to `TPPC_CLEANUP_MANIFEST.tsv`.
- Per campaign: section "Second pass" in each `CLEANUP_20261220.md`.
- Scripts: `cleanup/scripts/second_pass.py`, `cleanup/scripts/replot_experiment_log.py`.
