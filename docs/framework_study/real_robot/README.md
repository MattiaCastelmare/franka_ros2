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
- **B2 (task preview), addressed in code on 2026-12-21:** `torque_control_stack.launch.py` now has the launch argument
  `publish_task_preview:=true|false` (empty = node default, off; parameter list unchanged). The launch refuses
  `cbf_param_overrides` with `tppc_enabled=true` unless `publish_task_preview:=true`. Tests:
  `franka_experiments/test/test_governed_phase.py` (last three). Not yet run on hardware.

## Starting the hardware phase on the robot PC (for a new Claude Code session)

1. The user pulls the branch `experiment/obstacle-aware-reference` (the CLAUDE.md git rules forbid Claude to switch
   branches: the user does it).
2. Read `/CLAUDE.md`, `PROGRESS.md` §0, the newest `CHECKPOINTS.md` entry, this file and the protocol.
3. Rebuild before any run: `colcon build` installs `config/` by copy (not symlink), so a new `fr3_control.yaml` key
   is invisible until rebuilt. Ask the user first (CLAUDE.md).
4. Every hardware run needs an explicit, verified parameter set (protocol §3; F-8-239 b): the shipped yaml differs
   from the research architecture. Keep the Link Speed Cap ON (B3). Blockers B1, B3, B4, B6 stay open.
5. One stage per approval; nothing runs on the robot without the user's explicit go.

## Planned contents

| file | content |
|---|---|
| `HW_SESSION_<YYYYMMDD>_<stage>.md` | one per session: configuration hash, checklist, runs, incidents, abort events, metrics |
| `HW_CONFIG_<YYYYMMDD>.md` | the exact parameter set and launch arguments used, with `ros2 param dump` paths |
| `HW_VALIDATION_REPORT.md` | consolidated hardware results (later) |
