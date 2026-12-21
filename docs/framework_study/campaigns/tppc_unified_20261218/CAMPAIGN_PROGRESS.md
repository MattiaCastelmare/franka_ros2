# TPPC unified campaign: progress

| phase | content | status |
|---|---|---|
| A | consolidate minimal_arch / tppc_on_off / link_speed (CAMPAIGN_PLAN §1) | done |
| B | freeze `REF_TPPC_NO_LINK_SPEED` (D-8-6; `refactoring/TPPC_REFERENCE_CONFIG.md` §00); runtime verification per cell (`analysis/verify_cells.json`) | done |
| C | v0 / v1 / v2 reconstruction and genealogy (report ch. 4) | done |
| D | v3 / v4 / v5 derived, implemented opt-in (`tppc_formulation`), 17 tests (39 pass with the TPPC and solver suites) | done |
| E | 12 new valid cells plus 2 reused (matrix below) | done |
| F | 14 renders; 2 overview (7 panels) + 5 pairwise videos per scenario, each full + half-speed clip (24 files); frames in analysis/frames | done |
| G | report (ch. 1–10), executive summary, PROGRESS / CHECKPOINTS / TPPC docs | done |

## Experiments (EXPERIMENT_MATRIX.csv)

| ID | config | scenario | cell | QP Hz | note |
|---|---|---|---|---|---|
| V001 | V0 | S1 | L01 (link-speed campaign, reused) | 99.9 | |
| V002 | V0 | M1 | L02 (reused) | 99.8 | |
| B01 | B | S1 | B01 | 99.6 | |
| B02 | B | M1 | B02 | 99.7 | |
| V301 | V3 | S1 | V301 | 99.7 | |
| V302 | V3 | M1 | V302r1 | 99.6 | V302: scorer IndexError at the episode end, rerun |
| V401 | V4 | S1 | V401 | 99.9 | |
| V402 | V4 | M1 | V402 | 99.5 | |
| V501 | V5 | S1 | V501 | 99.7 | |
| V502 | V5 | M1 | V502 | 99.7 | |
| V101 | V1 | S1 | V101r1 | 97.2 | V101: controller-manager start-up race, rerun |
| V102 | V1 | M1 | V102 | 97.5 | |
| V201 | V2 | S1 | V201r1 | 87.3 | below the gate twice (89.2, 87.3 Hz): kept, cost inherent to v2 (plan §4) |
| V202 | V2 | M1 | V202r1 | 89.1 | below the gate twice (87.5, 89.1 Hz): kept, the same rule |

## Resume

Everything is complete. To regenerate the analysis:
1. `docker exec franka_ros2 bash /home/user/tppc_unified_20261218/scripts/analyze_all.sh B01:B01 B02:B02 V001:L01 V002:L02 V101:V101r1 V102:V102 V201:V201r1 V202:V202r1 V301:V301 V302:V302r1 V401:V401 V402:V402 V501:V501 V502:V502`
2. `python3 -I scripts/build_tables.py`
3. Videos: `scripts/render_set.sh <cells>`, then `scripts/make_videos.py`.
