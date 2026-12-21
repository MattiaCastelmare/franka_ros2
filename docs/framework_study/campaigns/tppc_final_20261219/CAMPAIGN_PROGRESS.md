# TPPC final campaign: progress log

Resume state: `CHECKPOINT.json` and `EXPERIMENT_MATRIX.csv`. Resume command: see `CHECKPOINT.json`
(`resume_command`). The runner waits for AC power and never re-runs a `done` cell.

## 2026-12-19

**Set-up (before any new run):**
- Plan written and pre-registered: `CAMPAIGN_PLAN.md` (§4 matrix, §5 side-neutral criteria, §8 decision rules).
- Code:
  - `tppc_activation` switch (predictive | reactive) in `utils/tppc_qp.py::engage`, `config.py`, `fr3_control.yaml`
    (default `predictive` = v3 as run);
  - 5 unit tests.
- Simulation-only code:
  - two new scenarios, `pentagon_lateral_osc_fast` (M2) and `pentagon_on_path_box` (X1);
  - box obstacle support in `gz_world.py`, `truth_geometry.py`, `scenario_catalog.py` and `ground_truth_node.py`;
  - 5 box tests.
- Tests: all pass (36 TPPC, 49 scenario / gz_world, 5 box, 98 cross-suite). colcon build OK.
- Reuse check, `analysis/reuse_check.json`: AS1 = B01, AM1 = B02, PS1 = V301, PM1 = V302r1. Identical filter
  parameters, stage5 set, extra args, scenario and duration.

**Analysis without new runs:**
- Re-scoring:
  - The four reused cells were re-scored with this campaign's box-aware `hc_metrics.py`. The result is identical,
    field for field, to the unified campaign's metrics (sphere case).
  - Side-neutral re-evaluation of all 14 unified cells: `analysis/reeval/`, F-8-234.
- §7.1, the V302r1 violation:
  - `scripts/violation_probe.py`, `scripts/occlusion_check.py` → `analysis/probe/`;
  - obstacle self-occlusion, F-8-235;
  - the distance engine omits Flacco et al.'s occluded-point rule, F-8-238;
  - a phantom-CP engagement drop, F-8-236.
- §7.3, the coupling κ: `scripts/kappa_analysis.py` → `analysis/kappa/`, F-8-237.
- §7.2, engagement timing (P and A shadow cells): `scripts/activation_analysis.py` → `analysis/act/`. The R cells
  are pending.
- §9, literature: `LITERATURE_REVIEW.md`.
- Decision D-8-7 recorded: v3 is the final research reference.

**Blocked:** from 20:04 the laptop is on battery. The runner (pid 553286) waits for AC power, as the plan §4 validity
gate requires (runs on battery fall below 97 Hz). The 8 new cells are pending, in the order RS1, RM1, AM2, RM2, PM2,
AX1, RX1, PX1.

**Drafted while blocked (20:05–20:27):**
- `LITERATURE_REVIEW.md`;
- `TPPC_REAL_ROBOT_EXPERIMENTAL_PROTOCOL.md` (blockers B1–B6; B6 pending the new results; new finding F-8-239, the
  hardware launch cannot enable the task preview);
- `TPPC_PAPER_OUTLINE.md`;
- `TPPC_FINAL_RESEARCH_REPORT.md` ch. 1–9 (ch. 10–14 after the runs).

**Post-run pipeline ready:**
- `final_tables.py` (tested on the 4 reused cells) and `final_plots.py` (tested; dataviz palette slots 1–3);
- render and video scripts adapted (box marker; the reused cells' raw renders are copied from the unified campaign).

**21:02–21:07 update.**

**The 8 new cells ran on AC power** (20:31–20:55):
- all passed the gate at 99.6–100.0 Hz, with 0 fallbacks;
- the flags were verified (`analysis/verify_cells.json`).

**Analysis done:**
- `final_tables.md`;
- activation, κ, violation probes;
- blind shell (`scripts/blindshell_check.py`) and visible-surface model (`scripts/visible_gap_model.py`);
- the box-aware `occlusion_check.py` (`--mincos`).

**Findings:** F-8-240 to F-8-245.

**Written:**
- report chapters 10–14 (the pre-registered rules applied: v3 > A not supported; P > R not shown);
- the executive summary;
- protocol B1 and B6 final;
- `code_changes.patch` (this campaign's delta over the unified patch).

**Setup error (F-8-245):** no Gazebo state recording, because `bin/ign` was missing. The phase-V reruns (`RS1v` …
`PX1v`) are running, for the videos only (plan §11 change 4).

**Next:**
1. analyse the V cells (display numbers);
2. renders, `make_videos.py final3 A R P`, frame checks;
3. plots for all four scenarios;
4. report §14.3;
5. C-127;
6. open the videos in VLC.

**22:30: campaign complete.**
- The phase-V reruns ran (all valid). They are analysed as display-only numbers (F-8-246).
- Renders: 8 new plus 4 reused. The Gazebo tooltip was patched (report §10.7; originals in `videos/raw/unpatched/`).
- Videos: `final3_<S1|M1|M2|X1>_{full,clip}.mp4`; frames checked.
- `plots/`: 5 figures.
- C-127 written. STOP for the user's decision.
