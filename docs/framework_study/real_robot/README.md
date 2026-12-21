# TPPC real-robot phase: records (not started)

Created 2026-12-20 (cleanup C-129). This folder holds the documentation of the hardware phase. The raw data go to
`~/franka_baseline_evidence/real_robot/`.

## Read first

- **Protocol:** `../campaigns/tppc_final_20261219/TPPC_REAL_ROBOT_EXPERIMENTAL_PROTOCOL.md`. It covers the checklist,
  the stages (static, then dynamic), metrics, acceptance and abort criteria, and **blockers B1–B6**.
- **Perception issues to examine on the robot first** (user decision, 2026-12-19: investigate on hardware before any
  perception change):
  - F-8-238: occluded-space rule;
  - F-8-240: self-filter blind shell;
  - F-8-241: box self-occlusion.

## Hardware configuration (as shipped; not changed by the research campaigns)

- **Launch:** `franka_experiments/launch/torque_control_stack.launch.py`.
- **Parameters:** `franka_experiments/config/fr3_control.yaml`.
  - The shipped defaults are `tppc_formulation: 'bias'`, `link_speed_rows_enabled: true` and
    `tppc_activation: 'predictive'`.
  - The research configuration (`REF_TPPC_NO_LINK_SPEED` + `tppc_formulation=row`) is a simulation configuration.
  - **The Link Speed Cap removal is not authorised for hardware.**
- **Known gap (protocol blocker):** the hardware launch has no switch for `publish_task_preview`, so TPPC v3 cannot
  engage on hardware without a reviewed launch change.

## Planned contents

| file | content |
|---|---|
| `HW_SESSION_<YYYYMMDD>_<stage>.md` | one per session: configuration hash, checklist, runs, incidents, abort events, metrics |
| `HW_CONFIG_<YYYYMMDD>.md` | the exact parameter set and launch arguments used, with `ros2 param dump` paths |
| `HW_VALIDATION_REPORT.md` | consolidated hardware results (later) |
