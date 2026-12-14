# franka_experiments — pre-refactoring analysis (read-only)

> **Status of this document:** complete for source, launch, configuration and scripts; tests only partly read (§11.6). Integrity verified (§11.7). 2026-12-03.
>
> Deliverable of the "analisi conoscitiva preliminare" requested on 2026-12-03. No source, launch,
> configuration or test file was modified; nothing was built, tested, launched or committed (§11.7).

## 0. How to read this report

### 0.1 Subject and code state

| Item | Value |
|---|---|
| Repository | `~/Git/franka_ros2` |
| Branch | `experiment/cbf-reactivity` |
| HEAD | `a8811efcccc8c871c2256adff175f5bb79543b25` (2026-12-01, "docs: visual A vs B in the combined scenario …") |
| Code state analysed | **Working tree** = HEAD + uncommitted edits + untracked files (user decision, 2026-12-03) |
| Package | `franka_experiments/` (ROS 2 Humble, `ament_python`) |
| Analysis date | 2026-12-03 |

Uncommitted / untracked items inside `franka_experiments/` at the start of the analysis [Verified, `git status`]:

| Path | State | What it carries (summary) |
|---|---|---|
| `config/fr3_control.yaml` | modified (+50) | `wei_circ_*` (R4) and `tppc_*` (R6) keys, all default off |
| `franka_experiments/nodes/cbf_safety_filter.py` | modified (+318) | wiring of Wei circulation (R4) and TPPC v0/v1/v2 (R6) into the QP tick |
| `franka_experiments/nodes/pentagon_qddot_commander.py` | modified (+26) | opt-in `publish_task_preview` (default false): publishes a reference preview `p_ref(s+ṡτ_k)` on `/NS_1/task_preview` for TPPC (R6) |
| `franka_experiments/utils/cbf_state_rows.py` | modified (+20) | `ConstraintSnap.tppc_geom/tppc_jd` capture for TPPC |
| `franka_experiments/utils/config.py` | modified (+38) | 11 `wei_circ_*` + 24 `tppc_*` entries in `CBF_PARAM_SPEC` |
| `franka_experiments/utils/logging_utils.py` | modified (+8) | `tppc=` field in the CBFDIAG line |
| `franka_experiments/utils/wei_circulation.py` | **untracked** (203) | R4: circulation inequality after Wei et al. §VII-B |
| `franka_experiments/utils/tppc.py` | **untracked** (517) | R6: tangent-plane pass-around (TPPC) prototype v0/v1/v2 |
| `test/test_wei_circulation.py`, `test/test_tppc.py` | **untracked** | unit tests of the two modules |

Outside the package, also uncommitted: `franka_simulation_experiments/launch/gz_cbf_stack.launch.py`,
`franka_simulation_experiments/test/test_stage5_launch_args.py` (modified), `franka_simulation_experiments/test/test_wei_launch_args.py`
(untracked) and several `docs/framework_study/` files. They are read where they use this package.

Every item marked **(uncommitted)** or **(untracked)** in this report belongs to that list. Such code is
experimental by construction: it is not in any commit and an accidental `git checkout`/`clean` would lose it.

### 0.2 Evidence labels

The labels of `docs/framework_study/00_INDEX.md` §2 are used:

| Label | Meaning here |
|---|---|
| **[V] Verified** | Read in the code (file:line given) or confirmed by a recorded grep / git command. |
| **[D] Derived** | Computed mechanically from the code (metrics, AST, import graph) or follows directly from verified facts. |
| **[I] Inferred** | A reasoned conclusion not directly confirmed (e.g. "probably used manually"). |
| **[U] Unverified** | Not checked, or not checkable from the code (runtime behaviour, hardware, intent). |

Runtime claims (rates, clearances, timings) come only from earlier recorded evidence in
`docs/framework_study/` and are cited as such; nothing was run for this report.

### 0.3 Identifier scheme

| Prefix | Section | Meaning |
|---|---|---|
| `INV-n` | §2 | inventory fact |
| `MOD-…` | §3 | module card |
| `FEAT-<area>-n` | §4 | functional feature |
| `CL-n` | §5 | cleanup candidate |
| `ALT-n` | §6 | group of alternative / redundant implementations |
| `SQ-n` | §7 | structural-quality issue |
| `CM-n` | §8 | comment / documentation finding |
| `TST-n`, `RISK-n` | §9 | test asset / regression risk |
| `DEC-n` | §10 | decision to put to the user |

Cleanup status classes (§5): **DU** demonstrably unused · **PU** probably unused · **OW** optional, working ·
**EX** experimental · **LG** legacy still usable · **UN** status undeterminable.

### 0.4 Method

1. **Baseline snapshot** (HEAD, `git status --porcelain --ignored`, SHA-256 of `git diff` and of every untracked file,
   stash list, `check_state.py` output) saved before any reading; compared again at the end (§11.7).
2. **Mechanical inventory** by a standard-library script (`ast`, `tokenize`): line kinds, symbols, lengths,
   approximate cyclomatic complexity, intra-package import graph and cycles, external imports, every
   `create_publisher/subscription/service/client/timer` and `declare_parameter/get_parameter` call,
   commented-out-code heuristic; `pyflakes` for unused imports/variables; a repository-wide identifier
   index for reference counting. Tables in Appendix B.
3. **Full reading** of every source, launch, config and script file (tests: 13 in full, 19 in part, the rest
   by structure — §11.6), split into eight groups read in
   parallel by read-only sub-agents with a common note template (responsibility, features, activation and
   shipped default, ROS interfaces, users, alternatives, cleanup candidates with grep evidence, valuable
   comments, regression-sensitive elements, tests). Coverage per file is in Appendix A.
4. **Verification** by the main analyst: every "demonstrably unused" claim re-grepped over the whole
   repository (including `franka_simulation_experiments`, `franka_rt_controllers`, `franka_rl`, launch
   strings and YAML), spot-reading of the cited lines, read-only `git log` for the history of alternatives.
5. The pre-existing documents are used **as leads only**: `franka_experiments/LEGACY.md` (re-audit of
   2026-09-10 at `2debdff`), `README.md`, `SAFETY.md`, `docs/FRAMEWORK_COMPLETE_TECHNICAL_GUIDE.md`
   and the `docs/framework_study/` chapters (documented baseline `ba68077`; `check_state.py` reports
   REVIEW for 49 paths changed since). Where they disagree with the code, the code wins and the
   disagreement is noted.

Static tools are not trusted blindly: ROS 2 resolves executables by string (`setup.py` entry points,
launch `executable=`), parameters by string, and several modules are re-export facades, so "no
importer" is checked by text search too, and every unused-looking symbol is classified with a confidence.

## 1. Executive summary

[D] `franka_experiments` is a 43.7 k-line ROS 2 Python package (90 modules, 24 nodes, 7 launch files, 15 YAML files,
27 scripts, 119 test modules). Most of it supports one production pipeline, the **acceleration-level CBF
safety filter for the Franka FR3**:

> depth camera → `real_time_distance` (perception, per-control-point surface gaps + obstacle tracks)
> → `cbf_safety_filter` (OSQP QP over HOCBF rows at 300 Hz) ← `pentagon_qddot_commander` (nominal q̈)
> → `qddot_to_torque` (τ = M q̈ + n − g) → `rt_torque_controller` (C++, `franka_rt_controllers`).

Around that pipeline the package keeps, side by side:

- **three filter generations**: a velocity CBF (legacy), the acceleration CBF (production) and an operational-space
  torque CBF (OSCBF, no launch);
- **seven "sideways" mechanisms** that steer the arm around an obstacle;
- **three task-slowing governors**;
- an opt-in **ISO 10218 / TS 15066 evidence layer**;
- two **hand-eye calibration** tools;
- a large collection of offline evidence scripts.

The core is heavily parameterised: 328 spec keys in one YAML file, plus launch defaults that switch on about ten
features the YAML ships off.

**What the refactor must know first:**

1. **Two sources of truth decide what actually runs** (§3.5, RISK-1).
   - `config/fr3_control.yaml` is kept "flags off, bit-identical".
   - `config/launch_defaults.yaml`, through `torque_control_stack.launch.py`, switches on the tracker, lateral
     evasion, livelock escape, the zone ladder, v_obs in ḣ, the velocity standoff, the uncertainty margin, the
     rotation/identity guards and k = 2 obstacles.
   - So the YAML alone does not describe a robot run.
2. **The complexity sits in two functions**, `ConstraintBuilder.build` (1,500 lines, cc 215) and
   `CBFSafetyFilter._qp_tick` (616 lines, cc 132). Most of their branches are opt-in experiments gated by flags
   whose off-state is bit-identical to the shipped behaviour (§7).
3. **Dead code is concentrated in whole files**, not inside the hot path (§5).
   - About 4 k lines are demonstrably unused (old QP/constraint modules, dead visualisation/debug modules, two
     velocity commanders without a launch, the OSCBF node).
   - A further about 3.7 k lines form the legacy velocity pipeline, which still launches.
4. **Alternatives are the main source of conceptual weight** (§6). Each "sideways" mechanism, governor and
   slack-shaping variant was added as an opt-in A/B lever. The study record in `docs/framework_study/` holds the
   evidence for which ones helped. Several have no demonstrated benefit and remain off.
5. **The test suite is large but uneven** (§9).
   - It has 1,514 test functions; the last recorded run had 35 known failures.
   - About 25 tests check copies of production logic rather than the production code.
   - The node-level QP tick, the launch layering and the hand-eye code have little or no direct coverage.
   - Bit-identity tests for the "off" state of the newest mechanisms (TPPC, Wei) are missing.
6. **Several latent defects were found** (they are listed in §7 and in the RISK and CL registers):
   - an off-by-one risk in self-detection keys;
   - a broken RL auto-discovery path;
   - wrong ISO evidence manifest parameters;
   - two broken script modes;
   - `CBF_PARAM_SPEC` fallback defaults that differ from the YAML in a test harness that claims "shipped values";
   - a velocity filter that fails open on stale input.

Nothing was modified. §10 lists the 18 decisions the user must take before a refactor plan can be written.

## 2. Quantitative inventory

All numbers are [D] (computed by the inventory script on the working tree; Appendix B has the full tables).
"Package source" = `franka_experiments/franka_experiments/**.py` (the installed Python package).

### 2.1 Directory structure

```
franka_experiments/                     ament_python package (setup.py, setup.cfg, package.xml, resource/)
├── franka_experiments/                 the Python package (installed)
│   ├── __init__.py                     empty
│   ├── nodes/        24 .py            ROS 2 nodes (23 have a console entry point; distance_visualization_node has none)
│   │   └── experiment_logs/            !! 42 MB of run outputs INSIDE the package dir (git-ignored)
│   └── utils/        65 .py            libraries: CBF rows/QP, perception, kinematics, config, logging, …
├── launch/            7 .launch.py     torque stack (canonical), velocity stack, minimal, thales, bag_replay, 2× hand-eye
├── config/           15 .yaml, 3 .rviz, safety/watchman_profile.md
├── scripts/          27 .py + 1 .sh    offline analysis, experiment drivers, ISO evidence tools (installed to share/)
├── test/            116 .py + 2 .sh    pytest suite, harnesses, smoke scripts; test/launch (3 manual launches),
│                                       test/config, test/data (golden snapshots), test/scripts
├── docs/              4 .md + node-graph script/images (tracked); paper_draft/ (182 MB, git-ignored); plots/
├── franka_logs/       plot_franka_log.py (tracked) + 36 CSV/PNG run logs (669 MB, mostly git-ignored)
├── Papers/ (21 MB), Videos/ (59 MB)    git-ignored reference material
├── LEGACY.md, README.md, SAFETY.md     tracked package-level docs
└── .claude/, .pytest_cache/, __pycache__/   tooling / caches (git-ignored)
```

### 2.2 Files by kind

| Kind | Files | Lines | Code | Comment | Docstring | Blank | Git |
|---|---:|---:|---:|---:|---:|---:|---|
| Package source — nodes | 24 | 18,583 | 12,421 | 2,358 | 1,675 | 2,129 | 22 tracked, 2 modified |
| Package source — utils (+ `__init__`) | 66 | 25,151 | 12,146 | 3,055 | 6,665 | 3,285 | 60 tracked, 3 modified, 2 untracked |
| **Package source total** | **90** | **43,734** | **24,567** | **5,413** | **8,340** | **5,414** | |
| Launch | 7 | 3,609 | 2,605 | 369 | 348 | 287 | tracked |
| Tests (.py) | 119 | 26,245 | 16,054 | 1,167 | 3,659 | 5,365 | 2 untracked |
| Scripts (.py) | 27 | 8,571 | 6,242 | 384 | 909 | 1,036 | tracked |
| Other tracked Python (`setup.py`, `franka_logs/plot_franka_log.py`, `docs/make_ros_node_graph.py`) | 3 | 835 | 628 | 54 | 44 | 109 | tracked |
| Config (YAML/RViz/md) | 19 | 5,351 | — | — | — | — | 1 modified |
| Test data (snapshots, README, test_defaults) | 5 | 3,568 | — | — | — | — | tracked |
| Package docs (`*.md`, `docs/*.md`) | 7 | 7,337 | — | — | — | — | tracked |
| Git-ignored Python under `docs/paper_draft/` | 32 | 2,624 | 2,315 | 177 | 2 | 130 | ignored |
| Data artifacts (CSV, NPZ, PNG, logs, videos) | 98 + | ≈ 830 MB | — | — | — | — | ignored (1 CSV tracked) |
| Generated (LaTeX build output, caches) | 33 + | 26 MB | — | — | — | — | ignored |

- **INV-1** [D]: the installed package is 43.7 k lines, of which **56 % code, 19 % docstrings, 12 % comments,
  12 % blank**. The comment+docstring share (31 %) is high and, as §8 shows, much of it is mathematical or
  evidential documentation, not noise.
- **INV-2** [D]: tests (26.2 k) are 60 % of the package source size; scripts add 8.6 k.
- **INV-3** [D]: symbols in package source: 113 classes, 380 top-level functions, 671 methods (+ 20 nested functions).
- **INV-4** [V]: `franka_experiments/nodes/experiment_logs/` (42 MB, 9 run folders from 2026-04-28) sits inside the
  importable package directory. It is git-ignored and not listed in `setup.py` `packages`/`data_files`, so it is not
  installed [V `setup.py:10-25`], but it pollutes the source package tree.

### 2.3 Largest files (package source, launch, config)

| # | File | Lines | Code | Notes |
|---:|---|---:|---:|---|
| 1 | `utils/cbf_state_rows.py` (modified) | 4,622 | 1,968 | 1,336 comment lines (29 %): the row physics with evidence notes |
| 2 | `nodes/cbf_safety_filter.py` (modified) | 3,058 | 1,886 | one class, 41 methods |
| 3 | `config/fr3_control.yaml` (modified) | 2,883 | — | ≈ 300 CBF keys + per-node sections |
| 4 | `nodes/handeye_calibration_node.py` | 2,561 | 1,758 | eye-to-hand calibration |
| 5 | `nodes/pentagon_qddot_commander.py` (modified) | 1,762 | 1,102 | canonical nominal-motion commander |
| 6 | `launch/torque_control_stack.launch.py` | 1,569 | 1,076 | canonical robot launch |
| 7 | `utils/avoidance_math.py` | 1,309 | 793 | velocity-pipeline avoidance math (legacy, §6) |
| 8 | `nodes/real_time_distance.py` | 1,255 | 805 | perception node |
| 9 | `nodes/experiment_logger.py` | 1,125 | 862 | default-on CSV logger |
| 10 | `utils/obstacle_tracker.py` | 1,048 | 430 | Kalman/IMM tracks |
| 11 | `utils/distance_engine.py` | 1,014 | 466 | point-cloud → per-control-point distances |
| 12 | `nodes/cbf_OSCBF_filter.py` | 971 | 637 | alternative torque filter (no launch) |
| 13 | `nodes/handeye_eye_in_hand_node.py` | 962 | 749 | eye-in-hand calibration |
| 14 | `config/fr3_complete.yaml` | 930 | — | robot geometry, control points, perception |
| 15 | `utils/config.py` (modified) | 888 | 487 | config loaders + `CBF_PARAM_SPEC` |
| 16 | `utils/trajectory.py` | 887 | 445 | pentagon / path generators |

- **INV-5** [D]: the top 5 package-source files hold **13,258 lines = 30 %** of the package; the top 10 hold 42 %.
- **INV-6** [D]: the CBF filter core (`cbf_safety_filter.py` + `cbf_state_rows.py` + `cbf_qp_assembly.py` +
  `cbf_qp_rows.py` + `cbf_hard_limits.py` + `cbf_zones.py` + `state_governor.py` + `config.py` spec) is ≈ 11.5 k lines,
  about a quarter of the package, plus the ≈ 2.9 k-line YAML that parameterises it.

### 2.4 Largest and most complex functions / classes

| Symbol | Location | Length | cc |
|---|---|---:|---:|
| `ConstraintBuilder.build` | `utils/cbf_state_rows.py:2584` | **1,500** | **215** |
| `PentagonQddotCommander.__init__` | `nodes/pentagon_qddot_commander.py:86` | 649 | 22 |
| `CBFSafetyFilter._qp_tick` | `nodes/cbf_safety_filter.py:1326` | 616 | 132 |
| `CBFSafetyFilter.__init__` | `nodes/cbf_safety_filter.py:155` | 609 | 61 |
| `RealTimeDistance.__init__` | `nodes/real_time_distance.py:96` | 433 | 30 |
| `PentagonQddotCommander._tick` | `nodes/pentagon_qddot_commander.py:840` | 369 | 50 |
| `DistanceEngine.compute` | `utils/distance_engine.py:315` | 338 | 33 |
| `format_cbf_diag` | `utils/logging_utils.py:211` | 302 | 24 |
| `HandEyeCalibrationNode._auto_timer_cb` | `nodes/handeye_calibration_node.py:975` | 293 | 40 |
| `RLPolicyCommander.__init__` | `nodes/rl_policy_commander.py:108` | 279 | 32 |
| `RealTimeDistance._process_depth_impl` | `nodes/real_time_distance.py:757` | 253 | 41 |
| `RowSlackQP.solve` | `utils/cbf_qp_rows.py:315` | 150 | 47 |

Classes: `CBFSafetyFilter` 2,815 lines (41 methods), `ConstraintBuilder` 2,277 (13 methods), `HandEyeCalibrationNode`
2,216 (30), `PentagonQddotCommander` 1,671 (20), `RealTimeDistance` 1,149 (19), `ExperimentLogger` 1,001 (35).

- **INV-7** [D] complexity distribution (package source, 1,051 functions/methods): 783 (74 %) have cc ≤ 5,
  160 have 6–10, 77 have 11–20, 25 have 21–40, **6 exceed 40**. By length: 632 ≤ 20 lines, 15 exceed 200 lines.
  The complexity is concentrated: the two functions above 100 cc (`build`, `_qp_tick`) are the single per-tick
  safety path.
- **INV-8** [D] tests are simple (1,973 functions, none above cc 20); scripts have 3 functions above cc 40.

### 2.5 Dependencies (mechanical)

- **INV-9** [D] intra-package import graph: **one cycle**, `utils.cbf_state_rows ↔ utils.evasion_direction`
  (§7). Highest fan-in: `cbf_state_rows` (imported by 7 package modules and ≈ 44 test files), `kinematics`
  (19 package modules), `config` (14), `constants`, `logging_utils`, `perception_msgs` (≈ 10 each).
  Highest fan-out: `nodes/cbf_safety_filter` imports **20** package modules, including another node
  (`nodes/qddot_to_torque`).
- **INV-10** [D] external imports of package source: numpy (75 modules), rclpy (29), sensor_msgs (19),
  pinocchio (18), std_msgs (17), franka_msgs (12), cv2 (11), scipy (10), cv_bridge (7), geometry_msgs (9),
  plus qpsolvers/osqp (CBF QP), onnxruntime (RL policy, optional), matplotlib (logger plots),
  tf2_ros, visualization_msgs, std_srvs.
- **INV-11** [D] ROS API calls found by AST: 675 (publishers, subscriptions, timers, services,
  `declare_parameter`, `get_parameter`); per-file counts in Appendix B.

### 2.6 Non-source material

| Path | Size | Git | Nature |
|---|---:|---|---|
| `franka_logs/` | 669 MB | only `plot_franka_log.py` tracked; CSV/PNG ignored | run CSVs/PNGs from Sept–Nov 2026 + `plot_franka_log.py` |
| `docs/paper_draft/` | 182 MB | ignored | LaTeX paper/extended abstract, build outputs, 32 analysis scripts, videos |
| `Videos/` | 59 MB | ignored | videos |
| `franka_experiments/nodes/experiment_logs/` | 42 MB | ignored | 9 bag/log folders (2026-04-28) inside the package |
| `Papers/` | 21 MB | ignored | reference papers (PDF) |
| `docs/` (tracked) | ≈ 0.6 MB | tracked | technical guide (5,813 lines), 3 study reports, node graph |
| `.claude/`, `.pytest_cache/`, `__pycache__/` | < 1 MB | ignored | tooling and caches |

- **INV-12** [D]: ≈ 97 % of the bytes under `franka_experiments/` are git-ignored artifacts, not code. They do not
  affect the build (not in `setup.py`), but they make the package directory heavy to copy and to search.

## 3. Architecture

### 3.1 Layers

[D from the import graph and node wiring] The package has five layers. Arrows mean "imports" or "publishes to".

```mermaid
flowchart TB
  subgraph L5["Launch & config"]
    TCS["torque_control_stack.launch.py (canonical)"]
    VCS["velocity_cbf_control_stack (legacy)"]
    MIN["minimal / thales / handeye×2 / bag_replay"]
    Y1["fr3_control.yaml (params, topics)"]
    Y2["fr3_complete.yaml (geometry, perception)"]
    Y3["launch_defaults.yaml (launch args)"]
  end
  subgraph L4["Nodes (24)"]
    RTD[real_time_distance]
    CBF[cbf_safety_filter]
    CMD[pentagon_qddot_commander / rl_policy_commander]
    Q2T[qddot_to_torque]
    ISO[iso_safety_monitor / iso_evidence_logger]
    LOG[experiment_logger, overlays]
  end
  subgraph L3["Safety-filter library"]
    ROWS["cbf_state_rows (ConstraintBuilder)"]
    QPA["cbf_qp_assembly / cbf_qp_rows"]
    HL["cbf_hard_limits / cbf_zones / cbf_singularity / self_collision"]
    MECH["state_governor, go_around, livelock, evasion_direction, cbf_evasion, tppc*, wei_circulation*"]
  end
  subgraph L2["Perception library"]
    DE["distance_engine, mask_builder, tf_manager"]
    TR["obstacle_clusters → obstacle_tracker → obstacle_track_pipeline"]
    PM[perception_msgs]
  end
  subgraph L1["Foundations"]
    KIN["kinematics (Pinocchio, CBFKinematics)"]
    CFG["config (CBF_PARAM_SPEC), params, constants"]
    LU["logging_utils, rate_scaling, math_utils, launch_support, ros facade"]
  end
  L5 --> L4
  L4 --> L3
  L4 --> L2
  L3 --> L1
  L2 --> L1
```

`*` marks untracked files.

Layering violations [V]:

- `nodes/cbf_safety_filter` imports `nodes/qddot_to_torque`, a node imported by a node.
- `cbf_state_rows` imports `evasion_direction` lazily, and `evasion_direction` imports `cbf_state_rows`. This is a
  cycle.
- `tppc` imports private helpers of `go_around`.
- `real_time_distance` reads `fr3_control.yaml` (the control config) inside the perception node.

### 3.2 End-to-end pipelines

#### P-A: acceleration/torque pipeline (production, real robot and Gazebo)

```mermaid
flowchart LR
  CAM["RealSense D455 depth 848×480@90 (real) / Gazebo depth camera (sim)"] -->|/camera/camera/depth/image_rect_raw| RTD
  TF[(TF: fr3 links)] --> RTD
  RTD["real_time_distance<br/>mask → distance_engine → clusters → IMM tracks"] -->|"/cbf/per_link_distances<br/>MultiLinkDistance, BEST_EFFORT"| CBF
  JS["/NS_1/franka/joint_states (fast)"] --> CBF
  JS --> CMD
  CMD["pentagon_qddot_commander<br/>(circle path, task PD + DLS + null space)"] -->|/NS_1/qddot_nom| CBF
  RL["rl_policy_commander (motion_source:=rl)"] -.->|/NS_1/qddot_nom| CBF
  CBF["cbf_safety_filter<br/>rows @50 Hz, QP @300 Hz (OSQP)"] -->|/NS_1/qddot_safe| Q2T
  CBF -->|"/NS_1/cbf_status (Float64MultiArray, schema v3)"| CMD
  Q2T["qddot_to_torque<br/>τ = M q̈ + (n − g)"] -->|/NS_1/torque_cmd| RT["rt_torque_controller (C++, franka_rt_controllers)"]
  RT --> ROBOT["FR3 (libfranka) / Gazebo plant"]
  ISO["iso_safety_monitor (opt-in)"] -->|/NS_1/iso_safety| CBF
  ISO --> Q2T
  CBF --> LOG["experiment_logger (CSV 100 Hz)"]
  RTD --> LOG
```

Per-tick order inside `cbf_safety_filter._qp_tick` [V A1, `nodes/cbf_safety_filter.py:1326-1942`]:

| Step | What happens |
|---|---|
| 0 | ISO stop check |
| 1 | Stale joint state: brake to `clip(−k q̇)` |
| 2 | Pick the nominal (fresh or stamped). A stale nominal brakes. |
| 3 | Row snapshot to RHS (`build_row_rhs`) |
| 3a | Zone task fade (opt-in) |
| 3a+ | State governor (default on) |
| 3b | Tangential bias (on) |
| 3b′ | Go-around (on) |
| 3b″ | TPPC (untracked, off) |
| 3c | Lateral EMA (launch on) |
| 3d | Outrun (off) |
| 3e | Livelock (launch on) |
| 4 | Position/velocity/acceleration box, then the slew limit, which yields to the state box |
| 5 | Solve. Dispatch order: Wei QP (untracked, off), then TPPC v1 QP (off), then the family-slack QP or, if P2/P3 is enabled, the row-slack QP. |
| 6 | Fallback ladder: FULL, then box-only, then braking |
| 7 | Publish `qddot_safe` and status |

Rows are rebuilt at 50 Hz by `ConstraintBuilder.build`. The QP re-evaluates the snapshot at 300 Hz, with an optional
self-collision tick refresh.

#### P-B: velocity pipeline (legacy, still launchable)

`velocity_cbf_control_stack.launch.py` → `ee_pentagon_velocity_commander` (`/NS_1/tracking_qdot`) →
`cbf_velocity_filter` (zeroing CBF on q̇, qpsolvers) → `/NS_1/qdot_cmd` → `rt_velocity_executor_controller`.

- Perception is the same `real_time_distance`. The filter also reads `fr3_distance.yaml`.
- [V A4] The filter **fails open**: it has no staleness check on `qdot_nom`, and on stale distances it passes the
  nominal through.

#### P-C: OSCBF torque pipeline (dead)

`pentagon_torque_commander` → `cbf_OSCBF_filter` → τ. [V A4, A6]

- The filter has an entry point but no launch and no test.
- The commander is started only by the manual `test/launch/test_torque_fake.launch.py`.
- The two were never wired together in a shipped launch. `check_topics.sh oscbf` targets a launch file that never
  existed.

#### P-D: offline replay and simulation

- `bag_replay.launch.py` replays depth, TF, joint states and `qddot_nom` through the shipped `real_time_distance`
  and `cbf_safety_filter`. It imports `torque_control_stack.launch.py` as a module and reuses its private helpers.
- Gazebo (`franka_simulation_experiments/launch/gz_cbf_stack.launch.py`) includes `torque_control_stack.launch.py`
  **unchanged**, with `external_plant:=true`, `enable_camera:=false` and a generated perception YAML. It also adds
  global `SetParameter`s (`use_sim_time`, governor/zone-fade switches, `ff_armature`, Stage-5 keys).
- An emulated-perception path (`emulated_perception.py`) can replace `real_time_distance` but reuses
  `perception_msgs.build_cp_messages`. [V A6]

### 3.3 ROS interfaces of the runtime nodes

[V A1, A3, A4, A5; topic names from `fr3_control.yaml:1-65`]

| Node | Subscribes | Publishes | Timers / services | Started by |
|---|---|---|---|---|
| `real_time_distance` | depth image + camera_info (`/camera/camera/depth/*`), TF | `/cbf/per_link_distances` (BEST_EFFORT, depth 1); `/human_robot/multi_distance` (legacy); `/human_robot/distance` (constant fallback only); `/real_time_distance/overlay_image` | compute thread (drop-oldest queue, depth 2); visualise timer 10 Hz | TCS, minimal, thales, VCS, bag_replay, gz |
| `cbf_safety_filter` | `/NS_1/franka/joint_states`; `/NS_1/qddot_nom` or `_stamped`; `/cbf/per_link_distances`; `/NS_1/iso_safety`; `/NS_1/task_preview` (TPPC, untracked) | `/NS_1/qddot_safe`; `/NS_1/cbf_status` (≈ 41 fields, schema v3); optional timing / governor / nominal / circulation diagnostics | QP timer 300 Hz (`grp_ctrl`); rows timer 50 Hz (`grp_perc`); I/O group; executor `multi` (configurable) | TCS, bag_replay |
| `pentagon_qddot_commander` | fast joint states; `/NS_1/cbf_status` (index 4 = d_obs, for the opt-in phase governor and the `near` flag); `/NS_1/iso_safety` | `/NS_1/qddot_nom` (+ stamped); `/NS_1/ee_desired`, `/NS_1/ee_actual`; `/NS_1/q_des_state`; optional `/NS_1/task_preview` | control timer; CSV log `pentagon_run_*.csv` | TCS (`motion_source:=pentagon`), gz_circle_demo |
| `rl_policy_commander` | `/NS_1/joint_states` (30 Hz, not the fast topic); distances; status | `/NS_1/qddot_nom` | inference timer (ONNX) | TCS (`motion_source:=rl`) |
| `qddot_to_torque` | `/NS_1/qddot_safe`, joint states, `/NS_1/iso_safety` | `/NS_1/torque_cmd` | callback-driven | TCS, gz_circle_demo |
| `iso_safety_monitor` | distances, joint states | `/NS_1/iso_safety` (Float64MultiArray[5]) | tick timer at `qp_rate_hz`; latch; Trigger reset service `/NS_1/safety_reset` (std_srvs) | TCS if `iso_monitor_enabled` |
| `iso_evidence_logger` | distances, status, ISO topics | CSV + manifest files | — | TCS if `start_iso_evidence_logger` |
| `experiment_logger` | 9 subscriptions (joint states, q̈ nom/safe, τ, status, distances, ISO, …) | `experiment_log.csv` (`schema experiment_log/2`), plots | 100 Hz | TCS, minimal, thales, VCS |
| `trajectory_overlay_node` / `trajectory_visualization_node` | color image, ee_desired/actual | overlay image / markers | — | TCS (overlay on by default; markers opt-in) |
| `cbf_velocity_filter` + `ee_pentagon_velocity_commander` | see P-B | `/NS_1/qdot_cmd`, `/NS_1/tracking_qdot` | — | VCS only |
| `handeye_calibration_node` / `handeye_eye_in_hand_node` (+ `image_rectifier_node`, `tag_overlay_node`) | AprilTag detections, images, joint states | `camera_extrinsics.yaml` / `camera_EE_extrinsic.yaml` | motion via `rt_velocity_executor_controller` | the two hand-eye launches |
| `cbf_oscbf_filter`, `ee_circle_*`, `ee_random_waypoints_*`, `capsule_overlay_node`, `frame_grabber` | — | — | — | **nothing** (entry point only) |
| `distance_visualization_node` | — | — | — | **no entry point** |

The full per-file list of `create_publisher`, `create_subscription`, `create_timer`, `declare_parameter` and similar
calls (675 calls) is in Appendix B.

### 3.4 Module cards (MOD-)

Status: **P** production path · **O** opt-in · **L** legacy · **D** dead · **X** experimental. "(m)" marks a module
modified in the working tree; "(u)" marks an untracked one.

#### Nodes

| ID | Module | LOC | Responsibility | Status |
|---|---|---:|---|---|
| MOD-N1 | `cbf_safety_filter` (m) | 3,058 | Acceleration-level CBF QP node. Owns timers, row snapshots, task-side levers, box/slew, solver dispatch, fallback and diagnostics. | P |
| MOD-N2 | `real_time_distance` | 1,255 | Depth to per-control-point gaps, with tracks, gating and a heartbeat | P |
| MOD-N3 | `pentagon_qddot_commander` (m) | 1,762 | Nominal q̈ from a task-space path (circle by default): PD, adaptive DLS, null space, singularity recovery, optional phase governor and ISO hold | P |
| MOD-N4 | `qddot_to_torque` | 370 | Inverse dynamics; ISO τ clip and rate limit; sim-only armature feedforward | P |
| MOD-N5 | `experiment_logger` | 1,125 | CSV run log + manifest + plots. Contains a dead `cfg_topics` block. | P (default on) |
| MOD-N6 | `iso_safety_monitor` | 417 | ISO SSM monitor with latch and reset | O |
| MOD-N7 | `iso_evidence_logger` | 621 | ISO evidence CSV/manifest. The launch does not pass `iso_mode`/`iso_enabled` (§7). | O |
| MOD-N8 | `rl_policy_commander` | 753 | ONNX policy commander; auto-discovery broken (`franka_sim` → `franka_rl`) | O / broken path |
| MOD-N9 | `trajectory_overlay_node` | 449 | Projects the EE path on the colour image | P (on) |
| MOD-N10 | `trajectory_visualization_node` | 171 | RViz markers; superseded | O |
| MOD-N11 | `handeye_calibration_node` | 2,561 | Eye-to-hand calibration; writes `camera_extrinsics.yaml` (a live input). ≈ 170 dead lines; duplicates `handeye_solver`. | O (tool) |
| MOD-N12 | `handeye_eye_in_hand_node` + `image_rectifier_node` + `tag_overlay_node` | 962 + 107 + 160 | Wrist-camera calibration; its output is read by no runtime code | O (tool) |
| MOD-N13 | `cbf_velocity_filter` + `ee_pentagon_velocity_commander` | 623 + 360 | Velocity pipeline | L |
| MOD-N14 | `cbf_OSCBF_filter` | 971 | Operational-space torque CBF (Morton & Pavone) | D (no launch) |
| MOD-N15 | `pentagon_torque_commander` | 496 | Torque-level commander for OSCBF | L (manual test only) |
| MOD-N16 | `ee_circle_velocity_commander`, `ee_random_waypoints_velocity_commander` | 472 + 537 | Velocity demos | D |
| MOD-N17 | `capsule_overlay_node` | 796 | Human-capsule overlay from franka_simulation MediaPipe | D / L |
| MOD-N18 | `frame_grabber` | 155 | Manual image capture | O (manual) |
| MOD-N19 | `distance_visualization_node` | 402 | Standalone renderer | D (no entry point) |

#### Safety-filter library

| ID | Module | LOC | Responsibility | Status |
|---|---|---:|---|---|
| MOD-C1 | `cbf_state_rows` (m) | 4,622 | `ConstraintBuilder.build`: every CBF row family (obstacle, memory, joint limit, singularity, self-collision, SSB, caps, ISO), h-tightenings, v_obs estimation, slack weights, evasion vectors, snapshot | P |
| MOD-C2 | `cbf_qp_assembly` | 668 | RHS from snapshot (`build_row_rhs`), objective, slack layout | P |
| MOD-C3 | `cbf_qp_rows` | 464 | `RowSlackQP` (per-row slack, P2/P3) | O |
| MOD-C4 | `cbf_hard_limits` | 489 | Firmware envelope, position/velocity/acceleration box, slew limit | P |
| MOD-C5 | `cbf_zones` | 356 | Zone ladder, gains per zone, task fade | O (launch on) |
| MOD-C6 | `cbf_singularity`, `self_collision` | 214 + 224 | Singularity rows; self-collision capsule rows (the TODO[LEGACY] header is wrong: the module is active) | P |
| MOD-C7 | `state_governor` | 302 | Directional task scaling from state margins | P (on) |
| MOD-C8 | `go_around`, `livelock`, `evasion_direction`, `cbf_evasion` | 160 + 163 + 281 + 306 | Sideways mechanisms (§6.2) | P / O |
| MOD-C9 | `tppc` (u), `wei_circulation` (u) | 517 + 203 | R6 tangent-plane pass-around; R4 circulation inequality | X (off) |
| MOD-C10 | `compute_opts`, `sc_tick_refresh`, `stamped_nominal`, `node_runtime`, `cbf_diagnostics` | 47 + 116 + 131 + 170 + 65 | Opt-in speed-ups; SC refresh per tick; stamped nominal; executor/FIFO helpers; status schema | P / O |
| MOD-C11 | `cbf_qp`, `cbf_constraints`, `cbf_kinematics`, `cbf_utils` | 114 + 218 + 9 + 46 | First-generation QP and rows | D |
| MOD-C12 | `surface_velocity`, `static_scene` | 279 + 505 | Unwired v_obs estimators | X (not wired) |

#### Perception library

| ID | Module | LOC | Responsibility | Status |
|---|---|---:|---|---|
| MOD-P1 | `distance_engine` | 1,014 | Depth-space argmin per control point, depth gate, margins, multi-obstacle extras, conservative EMA, bounded hold | P |
| MOD-P2 | `mask_builder`, `tf_manager`, `distance_utils` | 312 + 223 + 307 | Robot mask/z-buffer; TF with 3 fallback levels; control-point placement (≈ 150 dead lines in `distance_utils`) | P |
| MOD-P3 | `obstacle_clusters`, `obstacle_tracker`, `obstacle_track_pipeline` | 376 + 1,048 + 312 | Clustering; constant-acceleration Kalman and IMM tracks; point→track lookup | P (launch on) |
| MOD-P4 | `perception_msgs` | 484 | Message building; the `link#k[.rank]` label contract | P |
| MOD-P5 | `self_detection`, `calibration_check` | 226 + 235 | Rigid-offset self-detection; calibration drift diagnostic | P |
| MOD-P6 | `self_shadow` | 685 | Self-shadow barrier (SSB) perception and rows | X (off) |
| MOD-P7 | `ballistic_prediction`, `obstacle_sim` | 202 + 153 | Predicted hits; injected sphere | O (off) |
| MOD-P8 | `visualization` | 154 | Overlay rendering | P |
| MOD-P9 | `rtd_debug` | 370 | Profilers | D |

#### Motion, foundations and infrastructure

| ID | Module | LOC | Responsibility | Status |
|---|---|---:|---|---|
| MOD-M1 | `trajectory`, `timing_law`, `singularity_recovery` | 887 + 183 + 205 | Path generators, phase/timing law (governed phase), singularity recovery | P |
| MOD-M2 | `kinematics`, `math_utils` | 693 + 87 | Pinocchio model, `CBFKinematics` control points, J̇q̇, `so3_log`, xacro→URDF | P |
| MOD-M3 | `rl_policy` | 499 | Observation layout, ONNX wrapper, sim-root discovery (broken) | O |
| MOD-M4 | `avoidance` | 165 | Tangential redirect + β governor (reverted from the commander) | D at runtime (test-only) |
| MOD-M5 | `avoidance_math`, `ros_setup` | 1,309 + 200 | Fork of franka_simulation's avoidance math for the velocity pipeline | L |
| MOD-I1 | `config`, `params`, `constants` | 888 + 293 + 18 | YAML loaders, `CBF_PARAM_SPEC` (328 keys), parameter declaration helpers | P |
| MOD-I2 | `logging_utils`, `rate_scaling`, `trajectory_overlay`, `trajectory_trace` | 512 + 199 + 322 + 258 | Throttled logs, CBFDIAG line (a parser contract), rate-independent counts, overlay helpers | P |
| MOD-I3 | `launch_support`, `ros` (facade), `node_utils`, `simulation_imports`, `camera_yaml`, `run_metadata` | 589 + 245 + 42 + 96 + 17 + 36 | Launch helpers (temp YAML, controllers YAML), re-export facades | P / L / D |
| MOD-I4 | `iso_ssm`, `handeye_solver` | 210 + 422 | ISO 13855/TS 15066 formulas; hand-eye least squares | O |

### 3.5 Configuration layering

```mermaid
flowchart LR
  LD["launch_defaults.yaml<br/>(launch-arg defaults)"] -->|"_DEFAULTS = {**launch_defaults, **franka_bringup}"| TCS
  FB["franka_bringup franka.config.yaml"] -->|"always overrides 6 robot keys"| TCS
  CLI["ros2 launch … key:=value"] --> TCS
  TCS["torque_control_stack.launch.py"] -->|"node parameters<br/>(≈ 25 pass-throughs + cbf_param_overrides)"| NODE["cbf_safety_filter"]
  FC["fr3_control.yaml params (328 spec keys)"] -->|"load_cbf_config + declare_from_spec<br/>(missing key → KeyError)"| NODE
  FCOMP["fr3_complete.yaml"] -->|"rewritten to /tmp/fr3_complete_launch_&lt;pid&gt;.yaml<br/>(tracking, depth rate, overlay)"| RTD["real_time_distance"]
  GZ["gz_cbf_stack: conditions.yaml cbf: + SetParameter"] --> TCS
```

[V A6] Precedence for a `cbf_safety_filter` parameter, from lowest to highest:

1. the `fr3_control.yaml` value;
2. the launch pass-through (from `launch_defaults.yaml` or the command line);
3. `cbf_param_overrides`;
4. in Gazebo, global `SetParameter`s for the keys that TCS passes only when they are non-empty.

The effective differences on a bare `torque_control_stack` launch:

| Key | `fr3_control.yaml` | Effective |
|---|---|---|
| `obstacle_velocity_source` | residual | **tracker** |
| `enable_uncertainty_margin` | false | **true** |
| `enable_lateral_evasion` | false | **true** |
| `enable_livelock_escape` | false | **true** |
| `enable_zone_ladder` | false | **true** |
| `enable_vobs_in_hdot` | false | **true** |
| `enable_velocity_standoff` | false | **true** |
| `obstacle_velocity_normal_rot_max` | 0.0 | **0.15** (hard-coded in the launch) |
| `obstacle_velocity_identity_jump` | 0.0 | **0.10** (hard-coded in the launch) |
| `perception.multi_obstacle_k` | 1 | **2** |
| `fr3_complete tracking.enabled` | false | **true** |
| `publish_overlay_image` | false | **true** |

[V] Six robot keys in `launch_defaults.yaml` (`robot_ip` 192.168.1.10, `namespace` '', `load_gripper` true, …) are
always overridden by `load_franka_config_defaults()` (`utils/config.py:187-234`). The effective values are
`192.168.2.10`, `NS_1` and `false`.

[V] Other config facts:

- `cbf_safety_filter` reads joint limits from `franka_description/robots/fr3/joint_limits.yaml`, not from the
  `joint_limits` section of `fr3_control.yaml`. That section is read by the commanders and the legacy filters.
- A second set of keys has a code fallback that differs from the YAML value; the fallback is used only if the key
  is absent:

  | Key | YAML | Code fallback |
  |---|---|---|
  | `qp_rate_hz` in `qddot_to_torque` | 300 | 100 |
  | `path_radius` | 0.25 | 0.30 |
  | `governor_r_full` | 1.5 | 0.25 |

### 3.6 Launch files, scripts and packaging

| Launch | Role | Status |
|---|---|---|
| `torque_control_stack.launch.py` (1,569 lines, 81 args, 13 functions) | Canonical real-robot stack. Gazebo includes it unchanged. | P |
| `bag_replay.launch.py` | Open-loop replay through the shipped perception and filter | P (offline) |
| `minimal.launch.py` | Driver + bare controller; base for the hand-eye launches. Contains a dead argument and a dead branch. | L (calibration base) |
| `handeye_calibration_bringup`, `handeye_eye_in_hand_calibration` | Calibration | O |
| `velocity_cbf_control_stack.launch.py` | Velocity pipeline. Its docstring says `bypass_cbf` defaults to true; the code says false. | L |
| `thales.launch.py` | Velocity executor + logger + rosbag, no CBF; included by nothing | L / PU |

[V A6] Packaging:

- `setup.py` has 22 console scripts.
- `package.xml` declares `trajectory_msgs` and `pymoveit2`, which nothing imports.
- `package.xml` omits `realsense2_camera`, `apriltag_ros`, `apriltag_msgs`, `controller_manager`,
  `franka_rt_controllers`, `rviz2` and `rqt_image_view`, all of which are used.
- `start_move_group` defaults to true, and its comment says MoveIt is "used by pentagon_qddot_commander". The
  commander contains no MoveIt code (0 grep hits). [V]

[V A7] Scripts:

- 28 scripts are installed to `share/franka_experiments/scripts`. Only `pin_rt_thread.sh` and
  `iso_preflight_check.py` are launched.
- `compare_vobs.py`, `ball_throw_eval.py`, `cbf_scenarios.py` and `approach_probe.py` act as libraries for other
  scripts and for `franka_simulation_experiments`.
- `test_scenario_laws.py` pins the **source text** of `cbf_scenarios.run_scenario`.

### 3.7 Simulation vs real robot

| Aspect | Real robot | Gazebo (`franka_simulation_experiments`) |
|---|---|---|
| Plant | `franka_bringup` + libfranka | `gz_fr3_plant.launch.py`, `external_plant:=true` |
| Perception | RealSense D455 → `real_time_distance` | simulated depth → `real_time_distance`, or emulated perception |
| Code paths that exist only for sim | — | `ff_armature` in `qddot_to_torque`; `motion_source:=none`; `use_sim_time` |
| Code paths that exist only for real | RealSense includes, `camera_link_extrinsics` TF, `image_publisher`, `rt_pin_cpu`/`pin_rt_thread.sh`, `move_group` (unused), ISO preflight, hand-eye | — |
| Config | `launch_defaults.yaml` | `conditions.yaml cbf:` mirrors `launch_defaults.yaml`; pinned by `test_conditions.py` |

[V A6] Sim/real coupling hazard: the simulation relies on argument names, on the TCS "pass only when non-empty"
convention, and on `_STAGE5_KEYS ⊂ CBF_PARAM_SPEC`. Renaming a launch argument or a spec key breaks the simulation
package silently, unless its tests run.

### 3.8 Users outside the package

[V A6, A7] These packages and files use `franka_experiments`:

- **`franka_simulation_experiments`** (about 35 sites):
  - launch: `gz_cbf_stack` includes TCS; `gz_circle_demo` starts the executables.
  - `scripts/simexp/*` imports `cbf_state_rows`, `cbf_hard_limits`, `config`, `kinematics`, `perception_msgs`,
    `distance_engine`, `trajectory`, `cbf_diagnostics`, `trajectory_trace` and `launch_support`.
  - About 20 tests import, or read the source of, package modules, launch files and scripts.
- **`franka_rt_controllers/launch/rt_torque.launch.py`** imports the `utils.ros` facade. This dependency is
  undeclared.
- **`franka_rl`**:
  - `scripts/extract_sc_capsules.py` imports `kinematics` and `self_collision`;
  - `envs/cbf_filter.py` is a hand-copied mirror;
  - the config comments require d_safe and other values to stay in sync.
- **`docs/paper_draft`** (git-ignored) imports `RealTimeDistance`.

Every public name used by these packages is a refactor constraint (RISK-6).

## 4. Feature catalogue

### 4.0 How to read the tables

Each row gives the nine attributes the brief asks for:

1. the problem the feature solves;
2. how it works;
3. where it lives (`file:line`);
4. how it is activated, with the shipped value as YAML value / effective value on a bare `torque_control_stack`
   launch (§3.5);
5. what it depends on;
6. what depends on it;
7. its status;
8. alternatives;
9. the consequence of removing it.

**Status values:**

- **default**: on in a bare robot launch;
- **optional**: off, but a supported switch;
- **experimental**: off, with no shown benefit or still under study;
- **unused**: not reachable;
- **uncertain**: status not determinable from the code.

**Sources:** [V] from the agents' full reading (A1–A6) and the main analyst's checks. Paths are relative to
`franka_experiments/franka_experiments/`. `cbf_state_rows` line numbers refer to the build phases of §7.2.

### 4.1 Perception (FEAT-PER)

| ID | Feature | Problem | How | Where | Activation (YAML / effective) | Depends on | Used by | Status | Alternatives | If removed |
|---|---|---|---|---|---|---|---|---|---|---|
| FEAT-PER-1 | Depth-space distance per control point | Distance robot ↔ unknown obstacle without a model of the obstacle | Unprojects a pixel grid (stride 6) inside an ROI; per-CP argmin of `dist − r − margin`, clamped at 0 | `distance_engine.py:315-652` | always | mask_builder, tf_manager, `fr3_complete.yaml` | every CBF obstacle row; ISO; logger | default | `distance_utils.compute_closest_distance_from_segments` (dead) | no obstacle avoidance at all |
| FEAT-PER-2 | Robot exclusion mask + depth gate | Do not see the robot itself as an obstacle | Silhouette mask dilated 12/24 px plus a z-buffer. A masked pixel is kept only if it lies in front of the model by more than `bias + tol` | `mask_builder.py:139-295`, `distance_engine.py:371-466` | tol 0.10 m, bias 0.06 m | link meshes, extrinsics | FEAT-PER-1 | default | SSB (FEAT-PER-9) recovers what the gate removes | phantom obstacles on the arm |
| FEAT-PER-3 | Conservative EMA + spike limiter + bounded hold | Depth noise vs fast approach | Approaching: raw value. Receding: smoothed. Implied speed > 2 m/s is rate-limited and must be confirmed. A held value expires after 0.10 s, then `valid=False` | `distance_engine.py:806-912` | `lpf_tau_s` 0.048 | rate_scaling | CBF rows | default | `lpf_alpha` (legacy key, ignored) | noisy rows, chatter |
| FEAT-PER-4 | Multi-obstacle rows (k) | One argmin per CP hides a second obstacle | Connected-component labels; per-cluster minima; ≤ 24 extra rows | `distance_engine.py:532-548, 759-802` | k = 1 / **2** | obstacle_clusters | CBF obstacle loop | default (via launch) | — | single nearest obstacle only |
| FEAT-PER-5 | Obstacle tracking (clusters → IMM Kalman tracks) | The CBF needs the obstacle velocity v_obs | Depth-aware clustering, base-frame centroids, CA Kalman / IMM (generic + ballistic), GNN association, M-of-N confirmation, coasting | `obstacle_clusters`, `obstacle_tracker`, `obstacle_track_pipeline`; RTD 355-427 | `tracking.enabled` false / **true**; `imm_enabled: true # TEMPORARY` | scipy csgraph | v_obs (`obstacle_velocity_source: tracker`), ballistic prediction | default (via launch) | residual estimator in `cbf_state_rows._obstacle_speed` (YAML default); `surface_velocity` (unwired) | v_obs falls back to the residual estimator |
| FEAT-PER-6 | Rate-independent lifecycle | Tuning breaks when the camera rate changes | Frame counts are derived from durations at the measured rate | RTD 534-654; `rate_scaling` | always | — | tracker, self-detection | default | legacy frame counts | rate-dependent behaviour |
| FEAT-PER-7 | Self-detection | Track velocities on parts of the robot | Rigid obstacle-to-CP offset while the CP moves: suppresses the velocity only, never the distance | `self_detection.py`; RTD 1143-1175 | enabled | tracking | `annotate_track_fields` | default | — | spurious v_obs near the arm. Latent key off-by-one (RISK-9) |
| FEAT-PER-8 | Calibration drift check | Extrinsic drift goes unnoticed | Median/MAD of measured minus model depth on the front surface, every 10 s | `calibration_check.py`; RTD 1108-1141 | enabled, no baseline (reports only) | mask z-buffer | logs | default (diagnostic) | `iso_constants_measure uncertainty` (broken) | no drift signal |
| FEAT-PER-9 | Self-shadow barrier (SSB) | The obstacle hides in the robot's depth shadow | Ray classification, model-explained rejection, signed shadow gap, extra HOCBF row | `self_shadow.py`; `distance_engine` 681-755; `cbf_state_rows` phase H | `ssb_enabled` false; `ssb_rows_enabled` false | cKDTree | — | experimental (Gazebo-measured) | — | nothing at runtime |
| FEAT-PER-10 | Ballistic impact prediction | Fast thrown objects arrive before rows react | Propagates confirmed fast tracks; adds predicted hits (`cluster_id=-2`) | `ballistic_prediction.py` | `prediction.enabled` false | tracker | CBF rows (`zone='predicted'`) | experimental (YAML: little gain, more false interventions) | lead terms in rows (latency compensation) | nothing at runtime |
| FEAT-PER-11 | Injected sphere | Bench obstacle without a person | Ray-cast sphere written into the depth image | `obstacle_sim.py`; RTD 448-471 | `sim_obstacle` false | — | scripts | optional | Gazebo scenes | scripts lose a bench |
| FEAT-PER-12 | Heartbeat + contact regime + legacy topics | The consumer must tell "alive, no obstacle" from "dead" | Empty `MultiLinkDistance`; contact regime at confidence 0.5; `MultiDistance` and a constant `HumanRobotDistance` fallback | RTD 896-957, 1222-1242 | on | — | CBF staleness logic; logger (`MultiDistance`) | default; `/human_robot/distance` unused | — | the CBF would brake on silence |

### 4.2 CBF rows (FEAT-ROW)

| ID | Feature | Problem | How | Where | Activation | Depends on | Used by | Status | Alternatives | If removed |
|---|---|---|---|---|---|---|---|---|---|---|
| FEAT-ROW-1 | Obstacle HOCBF row | Keep d ≥ d_safe at the acceleration level | aᵀq̈ + s ≥ −k1ḣ − k0h − ċ, with h = d − d_safe and a = −n̂ᵀJ | `cbf_state_rows` phase C (2742-3421) | always; d_safe 0.10 | kinematics, perception | QP | default | velocity ZCBF (P-B); OSCBF (P-C) | no obstacle safety |
| FEAT-ROW-2 | v_obs in ḣ + estimator choice | A moving obstacle shrinks h faster than q̇ shows | ḣ includes −n̂ᵀv_obs. Source: tracker or the residual estimator (aᵀq̇ − ḋ) with age, floor and rotation/identity guards | phase C; `_obstacle_speed` 4481-4618 | `vobs_in_hdot` F / **T**; source residual / **tracker**; guards 0 / **0.15, 0.10** | FEAT-PER-5 | rows | default (via launch) | `surface_velocity` (unwired), `static_scene` (unwired) | rows blind to obstacle motion |
| FEAT-ROW-3 | Latency compensation | Perception delay of ≈ 50 ms | Shifts h by the predicted motion over the measured latency | phase C | T / T | stamps | rows | default | ballistic prediction | late reaction |
| FEAT-ROW-4 | Uncertainty margin | Track velocity variance | Tightens h by k_σ·σ along n̂ | phase C | F / **T** | tracker covariance | rows | default (via launch) | evidence margin | less margin under noise |
| FEAT-ROW-5 | Velocity standoff | Faster approach needs more distance | Adds a speed-proportional term to d_safe, capped | phase C | F / **T** | — | rows | default (via launch) | zone ladder gains | smaller margin at speed |
| FEAT-ROW-6 | Sensor-range uncertainty | Depth noise grows with range² | Quadratic σ_d(Z) added to h | phase C; `sensor_range_uncertainty` | F | `range_m` | rows | optional | — | — |
| FEAT-ROW-7 | Evidence / curvature / memory / feed-forward terms | Trust-weighted rows, curved surfaces, occluded obstacles, obstacle acceleration | Per-term h/ḣ tightenings and a remembered "PLACE" row | phases C–D | all F | — | rows | experimental | — | nothing at runtime |
| FEAT-ROW-8 | Joint-limit rows | Stay inside position and velocity limits | Position HOCBF rows (+ optional velocity horizon) | phase E | T | `franka_description joint_limits.yaml` | QP | default | box clamp (FEAT-QP-3); commander clamp | limit hits / reflexes |
| FEAT-ROW-9 | Singularity rows | Manipulability collapse | Row on manipulability with a drift term | phase F; `cbf_singularity.py` | T | kinematics | QP | default | `singularity_recovery` in the commander | singular configurations |
| FEAT-ROW-10 | Self-collision rows | Capsule-capsule self-contact | Capsule-pair distance rows; optional per-tick refresh | phase G; `self_collision.py`; `sc_tick_refresh.py` | T; refresh `snapshot` | URDF capsules | QP | default | — | self-collision |
| FEAT-ROW-11 | Speed caps: link speed, retreat cap, ISO speed rows | Bounded link speed; do not retreat faster than needed; ISO SSM speed | Rows on per-link Cartesian speed with h = v_max − v | phases J–K | link 1.3 m/s, retreat 1.1 m/s, ISO F | — | QP | default (ISO: optional) | ISO τ clip in `qddot_to_torque` | faster unsafe motion |
| FEAT-ROW-12 | Zone ladder | Gains per distance zone | Zone-dependent k0/k1 and slack weights | phase N; `cbf_zones.py` | F / **T** | — | rows, task fade | default (via launch) | state governor | single gain set |
| FEAT-ROW-13 | h_pen / fast-trust / residual floor | Penetration handling; trusting fast tracks | Penalty h; fast-track gating; floor on the residual estimate | phases C, O | T | — | rows | default | — | changes the clearance trade-off |
| FEAT-ROW-14 | Weighted / risk-weighted slack, row-L1 slots | Which rows may yield when infeasible | Per-row or per-family slack weights; L1 slots | phases P–Q; `cbf_qp_rows` | F; mode `family` | — | QP | optional | family slack (default) | — |

### 4.3 QP, box and fallback (FEAT-QP)

| ID | Feature | Problem | How | Where | Activation | Depends on | Used by | Status | Alternatives | If removed |
|---|---|---|---|---|---|---|---|---|---|---|
| FEAT-QP-1 | Family-slack OSQP QP | Minimal deviation from the nominal q̈ subject to the rows | min ‖q̈ − q̈_nom‖² + ρ‖s‖², with A = [G; I], dense pattern, row padding 16, warm start | `cbf_safety_filter._solve`, `cbf_qp_assembly` | always (`qp_solver: osqp`, the only choice) | osqp | everything downstream | default | `RowSlackQP` (FEAT-QP-2); qpsolvers `cbf_qp` (dead) | — |
| FEAT-QP-2 | Row-slack QP (P2/P3) | Per-row yielding | Separate per-row slacks | `cbf_qp_rows.RowSlackQP` | `cbf_slack_mode` family (off) | — | node `_solve_rows` | optional | FEAT-QP-1 | — |
| FEAT-QP-3 | Position/velocity/acceleration box + firmware envelope | Never command outside what the FR3 firmware accepts | Box from joint limits, the firmware velocity envelope and `qddot_accel_limits` | `cbf_hard_limits.position_velocity_accel_box`, `fr3_velocity_envelope` | always | — | QP bounds | default | `velocity_accel_box` (superseded) | firmware reflexes |
| FEAT-QP-4 | Slew limit that yields to the state box | Jerk limiting without trapping the state | Δq̈ bounded per tick unless the state box requires more | `apply_slew_limit`; node step 4 | T, `slew_yields_to_state_box` T | — | QP bounds | default | — | chatter or trapped state |
| FEAT-QP-5 | Fallback ladder | Infeasible or failed QP | FULL → box-only → brake −k q̇ (slew-limited) | node step 6 | `qp_failure_policy: brake`; `box_only` LEGACY | — | — | default | `box_only` policy | unsafe output on failure |
| FEAT-QP-6 | Staleness brakes | Stale joint state, nominal or perception | Brake on stale joint state or nominal. Stale distance → rows dropped by age/heartbeat logic | node steps 1-2 | always | timestamps | — | default | velocity filter (fails open) | fail-open behaviour |
| FEAT-QP-7 | Compute optimisations o2–o9 | Tick time | Alternative numerically equivalent paths (median, sparse updates, …) | `compute_opts.py` + call sites | `compute_opts: ''` (all off) | — | — | optional (validated offline) | the default code paths | none (keep the default) |
| FEAT-QP-8 | Executor/threading options | Timer starvation, GIL inversion | `executor_mode` multi/single; FIFO priority; GC disable | `node_runtime.py`; node | multi; FIFO 0; GC F | — | — | default multi; FIFO and GC experimental | single executor (R2 branch, not merged) | — |
| FEAT-QP-9 | Stamped nominal (P1) | Nominal age is unknown | `qddot_nom_stamped` + age check | `stamped_nominal.py` | `nominal_source: unstamped` | — | — | optional | unstamped | — |

### 4.4 Task-side levers and sideways mechanisms (FEAT-AVO)

| ID | Feature | Problem | How | Where | Activation | Status | Alternatives | If removed |
|---|---|---|---|---|---|---|---|---|
| FEAT-AVO-1 | State governor (directional) | The task pushes into a binding constraint | Scales the task component of q̈_nom along binding directions using state margins (vel, sing, sc) | `state_governor.py`; node 1527-1620 | T (directional) | default | phase governor, zone task fade | more slack use / chatter |
| FEAT-AVO-2 | Zone task fade (SHP-1) | Same goal, by zone | Fades task weight by zone | node 1482-1508; `cbf_zones` | F | optional (off since f130548) | AVO-1 | — |
| FEAT-AVO-3 | Phase governor (commander, F-3-3 GovernedPhase) | Slow the path phase near obstacles | Commander slows ṡ using `cbf_status` d_obs | `pentagon_qddot_commander`, `timing_law` | off (since d930c32) | optional | AVO-1 | — |
| FEAT-AVO-4 | Tangential bias | Head-on deadlock | Adds a tangential component (gain 0.5) to q̈_nom near obstacles | node 1643-1663; o7 duplicate `tangential_bias_vec` | on | default | AVO-5…9 | deadlocks in front of obstacles |
| FEAT-AVO-5 | Go-around | Pass around instead of stopping | Geometric side choice + bias | `go_around.py`; node 1670-1688 | `enable_go_around` T | default | AVO-4, 8, 9 | as above |
| FEAT-AVO-6 | Lateral evasion | Dodge a moving obstacle | EMA lateral escape direction | `evasion_direction`, `cbf_evasion`; node 1756 | F / **T** | default (via launch) | AVO-7 | — |
| FEAT-AVO-7 | Outrun evasion | Flee along the obstacle's motion | Velocity-aligned escape | node 1770 | F / F | experimental | AVO-6 | — |
| FEAT-AVO-8 | Livelock escape | Stuck with zero progress | Detects a stall and injects an escape | `livelock.py`; node 1782-1822 | F / **T** | default (via launch) | AVO-4/5 | stalls persist |
| FEAT-AVO-9 | TPPC v0/v1/v2 (R6, **untracked**) | Commit to a pass-around side using a task preview | Tangent-plane pass-around: v0 bias, v1 QP row, v2 rollout policy | `tppc.py`; node 1693-1738 + `_solve_tppc` | `tppc_enabled` F (requires go-around off and the commander's task preview) | experimental | AVO-4/5 | nothing at runtime |
| FEAT-AVO-10 | Wei circulation (R4, **untracked**) | Circulation inequality after Wei et al. §VII-B | Extra circulation constraint in a dedicated QP | `wei_circulation.py`; node solve dispatch | `wei_circulation: 'off'` | experimental | AVO-9 | nothing at runtime |

For all ten rows: **Depends on** the obstacle rows (FEAT-ROW-1) and `/cbf_status`; **used by** the node's nominal
reshaping before the QP. §6.2 compares them.

### 4.5 Motion generation (FEAT-MOT)

| ID | Feature | Problem | How | Where | Activation | Status | Alternatives | If removed |
|---|---|---|---|---|---|---|---|---|
| FEAT-MOT-1 | Task-space path tracking | Nominal motion for the experiments | Circle (default) or other path; PD in task space, `so3_log` orientation error, error cap 0.08, adaptive DLS, null-space posture | `pentagon_qddot_commander._tick` 840-1209; `trajectory.py` | `path_type: circle` | default | velocity commanders (L); torque commander (L, uses a divergent ½vee error) | no task |
| FEAT-MOT-2 | Singularity recovery | Commander stalls near singularities | Recovery mode in the null space | `singularity_recovery.py` | on | default | singularity rows | — |
| FEAT-MOT-3 | ISO hold | Pause the task on an ISO stop | Holds the phase while ISO says stop | commander | follows `iso_enabled` | optional | — | — |
| FEAT-MOT-4 | Isolation test | Per-joint plant identification | Excites one joint at a time | commander (marked TEMPORARY) | `isolation_test` F | experimental tool | — | `analyze_isolation_ab.py` loses its input |
| FEAT-MOT-5 | Task preview (**uncommitted**) | TPPC needs the future reference | Publishes `[t, p_ee, K, τ, P]` | commander | `publish_task_preview` F | experimental | — | TPPC unusable |
| FEAT-MOT-6 | RL policy commander | Learned nominal | ONNX policy on a 51-dim observation | `rl_policy_commander`, `rl_policy` | `motion_source:=rl` | optional, **auto-discovery broken** | pentagon commander | the RL comparison line is lost |

### 4.6 Torque realisation (FEAT-TRQ)

| ID | Feature | Problem | How | Where | Activation | Status | If removed |
|---|---|---|---|---|---|---|---|
| FEAT-TRQ-1 | Inverse dynamics | q̈ to τ | τ = M q̈ + (nle − g), Pinocchio; gravity is compensated by libfranka | `qddot_to_torque.py` | always | default | — |
| FEAT-TRQ-2 | ISO τ clip / rate limit | ISO power and force limit | Clip and rate-limit τ when `iso_enabled` | same | F | optional | — |
| FEAT-TRQ-3 | Armature feed-forward | Gazebo plant mismatch | Adds armature·q̈ | same; set by gz `SetParameter` | sim only | optional (sim) | the sim plant tracks worse |

### 4.7 ISO 10218 / TS 15066 layer (FEAT-ISO), all optional (`iso_enabled: false`)

| ID | Feature | How | Where | Notes |
|---|---|---|---|---|
| FEAT-ISO-1 | SSM monitor + latch + reset | Protective separation from ISO 13855 formulas; latched stop; Trigger reset | `iso_safety_monitor.py`, `iso_ssm.py` | `SAFETY.md` states the scope limits |
| FEAT-ISO-2 | ISO rows / reduced speed in the CBF | Speed rows and a reduced-speed mode | `cbf_state_rows` phases J–K | — |
| FEAT-ISO-3 | Preflight gate | Refuses to launch with placeholder constants | `scripts/iso_preflight_check.py` (launched by TCS) | — |
| FEAT-ISO-4 | Evidence logger + report | CSV/manifest → PASS/FAIL per check | `iso_evidence_logger.py`, `scripts/iso_evidence_report.py` | **The manifest is wrong**: the launch does not pass `iso_mode`/`iso_enabled` (RISK-11) |
| FEAT-ISO-5 | Constants measurement / PFL speed | Measures T_r, stop and C; computes v_PFL | `scripts/iso_constants_measure.py`, `iso_pfl_speed.py` | the `uncertainty` mode is broken |

### 4.8 Observability (FEAT-OBS)

| ID | Feature | Where | Status | Notes |
|---|---|---|---|---|
| FEAT-OBS-1 | `/cbf_status` (schema v3, ≈ 41 fields) | node `_publish_status`; `cbf_diagnostics.py` | default | index-based contract: the commander reads index 4; scripts read 0–3 |
| FEAT-OBS-2 | CBFDIAG log line | `logging_utils.format_cbf_diag` | default | key/value contract parsed by `docs/framework_study` tools and sim analysis |
| FEAT-OBS-3 | Experiment logger CSV | `experiment_logger.py` | default | column contract pinned by `test_experiment_log_columns.py` and `experiment_summary.py` |
| FEAT-OBS-4 | Optional diagnostics topics (timing, governor, nominal, circulation) | node | optional | — |
| FEAT-OBS-5 | Trajectory overlay / markers | `trajectory_overlay_node`, `trajectory_visualization_node` | default / optional | — |
| FEAT-OBS-6 | Perception overlay image + cv2 window | RTD + `visualization.py` | default (`visualize: true` opens a window on hardware) | — |

### 4.9 Calibration (FEAT-CAL)

| ID | Feature | Where | Status | Output used by runtime? |
|---|---|---|---|---|
| FEAT-CAL-1 | Eye-to-hand calibration (scene D455) | `handeye_calibration_node` (2,561 lines), `handeye_solver` | optional tool | **yes**: `camera_extrinsics.yaml` feeds RTD, overlays and the static TF |
| FEAT-CAL-2 | Eye-in-hand calibration (wrist D405) | `handeye_eye_in_hand_node` + rectifier + tag overlay | optional tool | **no**: `camera_EE_extrinsic.yaml` is read by nothing |

### 4.10 Infrastructure (FEAT-INF)

| ID | Feature | Where | Status | Notes |
|---|---|---|---|---|
| FEAT-INF-1 | `CBF_PARAM_SPEC` + `load_cbf_config` (a missing key is a startup error) | `config.py:385-886` | default | the strongest config guarantee in the package |
| FEAT-INF-2 | Temp-file config rewriting (perception YAML, controllers YAML, RViz) | `launch_support`, TCS `_rtd_config_with_overrides` | default | files in `/tmp` are never cleaned; a cached URDF is never refreshed |
| FEAT-INF-3 | RT thread pinning | `scripts/pin_rt_thread.sh` | default on the robot (`rt_pin_cpu=3`) | — |
| FEAT-INF-4 | Bag replay | `bag_replay.launch.py` | optional | depends on TCS private helpers |

## 5. Cleanup candidates (preliminary — no decision taken)

Status classes: **DU** demonstrably unused · **PU** probably unused · **OW** optional, working ·
**EX** experimental · **LG** legacy, still usable · **UN** undeterminable. "Conf." = confidence of the
classification. "Risk" = risk of a regression if removed (L/M/H). LOC are approximate. Every DU item was
re-checked by the main analyst with a repository-wide grep (all packages, launch strings, YAML, tests; `docs/`
excluded) — the command family is
`grep -rn --include=*.py --include=*.yaml --include=*.xml --include=*.sh --exclude-dir={.git,docs,__pycache__,paper_draft} <symbol> .`
and the result is quoted. File paths are relative to `franka_experiments/`; `pkg/` = `franka_experiments/franka_experiments/`.

`LEGACY.md` (package root, re-audit 2026-09-10 at `2debdff`) already lists many of these; where this analysis
confirms it, the row says "= LEGACY.md"; where it corrects it, the row says so.

### 5.1 Whole files / modules

| ID | Item | Class | Conf. | Risk | LOC | Evidence |
|---|---|---|---|---|---:|---|
| CL-1 | `pkg/utils/cbf_qp.py` (`CBFQP`, qpsolvers QP) | DU | high | L | 114 | no importer [V grep `utils.cbf_qp\b` → none]; TODO[LEGACY] header; = LEGACY.md |
| CL-2 | `pkg/utils/cbf_constraints.py` (old ZCBF/HOCBF rows, `predict_state`) | DU | high | L | 218 | no importer [V grep → none]; the node's `predict_state` is `sc_tick_refresh.predict_state`; = LEGACY.md |
| CL-3 | `pkg/utils/cbf_kinematics.py` (shim → `kinematics.CBFKinematics`) | DU after CL-2/CL-13 | high | L | 9 | importers: `cbf_constraints.py` (dead) and a function-local unused import at `cbf_OSCBF_filter.py:455` (pyflakes) [V] |
| CL-4 | `pkg/utils/rtd_debug.py` (profilers for real_time_distance) | DU | high | L | 370 | no importer [V grep → none]; = LEGACY.md |
| CL-5 | `pkg/utils/node_utils.py` (shim re-exporting PerfTimer + perception builders) | DU | high | L | 42 | only a comment mention in `logging_utils.py` [V]; all its imports flagged unused by pyflakes; = LEGACY.md |
| CL-6 | `pkg/utils/run_metadata.py` (`write_runtime_metadata`) | DU at runtime (test-only) | high | L | 36 (+30 test) | only `test/test_run_metadata.py` imports it [V]; docstring claims an "experiment runner" enables it — untrue today |
| CL-7 | `pkg/utils/avoidance.py` (tangential redirect + feasibility β governor) | DU at runtime (test-only) | high | L | 165 (+191 test) | only `test/test_avoidance.py` [V]; reverted from the commander in `4d4d450` (2026-09-01); docstring "Used by pentagon_qddot_commander" is stale |
| CL-8 | `pkg/utils/surface_velocity.py` (`SurfaceNormalSpeed`, LSQ slope of n̂ᵀp) | EX, not wired | high | L | 279 | only `test/test_cbf_surface_velocity.py` [V]; commit `2402e58` "not yet wired"; its 7 keys absent from `CBF_PARAM_SPEC`/YAML; 14 of the 35 known test failures |
| CL-9 | `pkg/utils/static_scene.py` | EX, not wired | high | L | 505 | only `test_cbf_static_scene.py`, `test_cbf_surface_velocity.py` import it [V]; 5 known failures; (A3 card in §3) |
| CL-10 | `pkg/nodes/distance_visualization_node.py` | DU (cannot be started) | high | L | 402 | no `setup.py` entry point, no launch, no test [V grep → none]; = LEGACY.md |
| CL-11 | `pkg/nodes/ee_circle_velocity_commander.py` | DU | high | L | 472 | referenced only by its `setup.py` entry point [V]; = LEGACY.md |
| CL-12 | `pkg/nodes/ee_random_waypoints_velocity_commander.py` | DU | high | L | 537 | entry point only [V]; trailing comment cites a launch file that no longer exists |
| CL-13 | `pkg/nodes/cbf_OSCBF_filter.py` (+ `config/oscbf_params.yaml`) | DU at runtime (entry point, no launch, no test; YAML loaded by nothing) | high | L | 971 + 63 | [V grep `cbf_oscbf_filter` → `setup.py` only; `oscbf_params` → docs only]. Scientific baseline value: see ALT-1, DEC-3 |
| CL-14 | `pkg/nodes/pentagon_torque_commander.py` | LG | high | L | 496 | started only by `test/launch/test_torque_fake.launch.py` (manual); still uses the orientation error the qddot commander documents as divergent (§7, RISK) |
| CL-15 | Velocity pipeline: `nodes/cbf_velocity_filter.py`, `nodes/ee_pentagon_velocity_commander.py`, `launch/velocity_cbf_control_stack.launch.py`, `utils/ros_setup.py`, `utils/avoidance_math.py`, `cbf_utils.select_gamma`/`skew` re-export, `test/launch/test_velocity_fake.launch.py` | LG | high | M (removes a whole control mode) | ≈ 3,250 | only `velocity_cbf_control_stack.launch.py` starts the filter [V]; `avoidance_math.py` is a near-verbatim fork of `franka_simulation/scripts/utils/avoidance_math.py` used only through `ros_setup` (≈ 25 of its functions dead here); = LEGACY.md unit B |
| CL-16 | `pkg/nodes/capsule_overlay_node.py` + `utils/simulation_imports.py` + `utils/camera_yaml.py` | PU / LG | medium | L | 796 + 96 + 17 | entry point, no launch [V]; depends on franka_simulation's MediaPipe topics and `utils.*` on `sys.path`; hard-coded capsule radii unrelated to the CBF control points |
| CL-17 | `pkg/utils/ros.py` facade (re-exports + `selfcheck_run`) | LG (facade still imported) + DU (`selfcheck_run` 153 LOC) | high | M | 245 | ≈ 15 import sites incl. `franka_rt_controllers/launch/rt_torque.launch.py` (another package) [V A5]; `selfcheck_run` has no caller |
| CL-18 | `launch/thales.launch.py` | LG | medium | L | 371 | included by nothing; last change 2026-05-12; imports `experiment_logger` constants (runs `resolve_log_dir()` at import) [V A5]; = LEGACY.md |
| CL-19 | `test/config/test_defaults.yaml` | DU (still installed by `setup.py`) | high | L | 38 | no reader [V A8]; = LEGACY.md |
| CL-20 | `config/fake_hw_controller_params.yaml`, `config/camera_intrinsics.yaml` (same content as `rgb_intrinsics.yaml`) | DU | high | L | 7 + 56 | no reader [V A6 grep]; `camera_intrinsics.yaml` differs from `rgb_intrinsics.yaml` only in the header stamp [V diff]; = LEGACY.md |
| CL-21 | `config/fr3_distance.yaml` | PU | medium | L | 23 | loaded only into the dead `experiment_logger.cfg_topics` block and by `cbf_velocity_filter` (legacy) [V A5] |
| CL-22 | `pkg/nodes/experiment_logs/` (42 MB, 9 run dirs, 2026-04-28) | DU (artifact) | high | L | — | git-ignored, inside the Python package dir, no code path writes there [V A7] |

### 5.2 Functions, classes, constants

| ID | Item | Class | Conf. | LOC | Evidence |
|---|---|---|---|---:|---|
| CL-30 | `handeye_calibration_node`: `generate_calibration_poses` (:678-768), `_wait_tag_stable` (:1425-1447), `_validate` (:2232-2282) + params used only by them (`settle_time_s`, `velocity_scaling`, `workspace_center_*`, `workspace_extent`, `max_tilt_deg`, `tag_stability_*`) + 3 unused imports | DU | high | ≈ 170 | in-file and repo grep [V A5] |
| CL-31 | `kinematics.load_pinocchio_model_from_urdf_path` (:74-83), `CBFKinematics.prepare_frame_cache` (:587-588, no-op) | DU | high | ≈ 12 | no callers [V A4] |
| CL-32 | `trajectory.CircularTrajectory` (:326-420); `LissajousPath/CircularPath.tangent/curvature` | DU / PU | high | ≈ 95 + 35 | only self-references [V A4] |
| CL-33 | `cbf_state_rows.retreat_speed_reachable`, `retreat_displacement_reachable` (:410-472) | PU (tests/docs only) | high | ≈ 63 | [V A2] |
| CL-34 | `cbf_state_rows.in_self_shadow` (:1936-1964), `segment_point_distance` (:1882-1888) | PU in the package (a sim script `check_self_occlusion.py` uses `in_self_shadow`) | high | ≈ 38 | [V A2]; `segment_point_distance` has zero non-test references [D symrefs] |
| CL-35 | `cbf_state_rows`: `self_r = P.memory_self_radius_m` (:3448) never used → the YAML/spec key `memory_self_radius_m` is dead | DU | high | 1 + key | pyflakes; [V A2] |
| CL-36 | `cbf_hard_limits.workspace_face_rows` (:387-418), `velocity_accel_box` (:421-489, "SUPERSEDED") | PU / LG (tests, scripts) | medium | 32 + 69 | [V A2]; franka_rl has its own copy |
| CL-37 | `ShadowRowBuilder(with_kappa, kappa_terms)`, `SingularityRowBuilder(drift_relaxes)` kwargs never passed | DU branches | high | ≈ 10 | [V A2] |
| CL-38 | Unused constants: `cbf_state_rows.EV_REMEMBERED`, `tppc.QP_ROW_MODES`, `self_shadow.VoidSphere`/`ShadowRow` (zero references), `state_governor.TERM_VEL/SING/SC`, `go_around.GoAroundState.extra`, `node_runtime._RT_CONTROLLER_NAME` | DU | high | ≈ 30 | [D symrefs zero-ref list] + [V A1] |
| CL-39 | `launch_support.build_wrapper_log_actions` (:527-589), `generate_cbf_base_yaml` alias (:103) | DU at runtime | high | ≈ 64 | only a `docs/` tool [V A5] |
| CL-40 | `params.declare_vec` (:190-222) | DU | high | 32 | only its definition matches [V A5] |
| CL-41 | `pentagon_qddot_commander`: `reset_thr_m` param + `self.reset_thr` (:128-129, :354); `self.traj` (:482-488) | DU | high | 4 | TODO[LEGACY]; [V A4] |
| CL-42 | `experiment_logger.cfg_topics` block (:112-123) | DU | high | 8 | built, never read; TODO[LEGACY] [V A5] |
| CL-43 | `cbf_safety_filter`: `import scipy.sparse` (:49), `ZONE_NAMES` import (:72), `self._qp2_last` (:2515), `_diag_brake_frac` (written, never published) | DU | high/med | 4 | pyflakes + grep [V A1, main analyst] |
| CL-44 | `tppc.tppc_step_v2` parameters `h_commit`, `turn_tau` never used (untracked) | DU | high | 2 | [V A1] |
| CL-45 | ≈ 124 unused imports, 14 unused locals, 12 placeholder-less f-strings across package, scripts and tests | DU | high (except facades) | ≈ 150 | `pyflakes` (Appendix B); facade modules `ros.py`, `node_utils.py`, `camera_yaml.py`, `cbf_utils.py`, `node_runtime.py`, `launch_support.py` re-export on purpose — their "unused" imports are re-exports, judged per item in CL-5/CL-17 |
| CL-46 | Getattr fallbacks `getattr(P, '<key>', default)` (≈ 60 sites in `cbf_state_rows`, ≈ 15 in the node) | OW (harness-only) | high | n/a | every key is in `CBF_PARAM_SPEC` and the YAML, and `load_cbf_config` raises on a missing key, so in the node the defaults are dead; SimpleNamespace test stubs rely on them [V A1, A2] |

### 5.3 Parameters, configuration and flags

| ID | Item | Class | Conf. | Evidence |
|---|---|---|---|---|
| CL-50 | `qp_solver` (choices only `('osqp',)`, used in one log line) | flag always one value | high | [V A1] |
| CL-51 | `qp_failure_policy: box_only` branch ("LEGACY, A/B only"); `qp_thread_fifo_prio > 0` path (≈ 70 LOC with docstring); `diag_disable_gc` ("TEMPORARY") | LG / EX | high | [V A1] |
| CL-52 | YAML keys marked dead by LEGACY.md: `ema_alpha`, `gamma`, `qp_smooth_weight`, `max_tau_delta`, `distance_ema_alpha`, `d_safe_default` (only `cbf_constraints`), `cbf_activation_margin`, `cbf_hysteresis`, `control_rate_hz` (legacy nodes only) | DU / LG | high | [V A6: the AST comparison of YAML keys vs `CBF_PARAM_SPEC` + grep of all .py] the first six are read by no code; the last three only by legacy nodes. `max_tau_delta` is kept on purpose "as a record" (YAML comment :938) |
| CL-53 | `launch_defaults.yaml` robot keys `robot_ip`, `arm_id`, `namespace`, `use_fake_hardware`, `fake_sensor_commands`, `load_gripper` are always overridden by `load_franka_config_defaults()` in the merge `{**launch_defaults, **bringup}` | DU (shadowed) | high | merge order in torque :102-104, minimal :62-64, thales :68-70, velocity :83-85 [V A5] |
| CL-54 | `launch_defaults.yaml` `start_human_pose`, `human_pose_delay_s` | DU | high | no consumer [V A6 grep]. **Correction to LEGACY.md**: `start_rviz` is a live TCS argument (it starts RViz), so it is not dead |
| CL-55 | Compute-opts duplicates kept for equivalence checking: `tangential_bias_vec` (o7, ≈ 68 LOC), `_median_exact` (o5), `lateral_direction(fast=)` (o5), `RowSlackQP` o2/o3/o8 paths | OW (opt-in, validated offline as bit- or ulp-identical) | high | `compute_opts: ''` default; validation in `refactoring/R3_COMPUTE_OPTIMISATIONS.md` |
| CL-56 | Rotation guard (`obstacle_velocity_normal_rot_max: 0.0`) and identity guard (`obstacle_velocity_identity_jump: 0.0`) ship OFF in the YAML, but `torque_control_stack.launch.py` hard-codes 0.15 / 0.10 (LEGACY.md §4) — so the code path is ON on the robot and OFF in the bare YAML | OW, double source of truth | high | TCS `_cbf_parameters` 417-424 [V A6] |


### 5.3b Launch, packaging and perception additions (A3, A6)

| ID | Item | Class | Conf. | LOC | Evidence |
|---|---|---|---|---:|---|
| CL-57 | `minimal.launch.py`: argument `real_time_distance_delay_s` (declared, never used) and the unreachable `else` at 384-393 | DU | high | ≈ 15 | [V A6] |
| CL-58 | TCS `start_move_group` + `move_group.launch.py` include (585-619) | PU | medium | ≈ 35 | the commander has 0 MoveIt/compute_fk hits [V]; the comment in `launch_defaults.yaml:148` is stale; other users of move_group on the robot [U] |
| CL-59 | `package.xml` exec_depends `trajectory_msgs`, `pymoveit2` | DU | high | 2 | 0 imports [V A6]. Conversely, 7 used dependencies are undeclared (fix, not cleanup) |
| CL-68 | `distance_utils`: `point_to_segment_distance_with_projection`, `compute_closest_distance_from_segments`, `get_robot_segments_from_transforms`, `compute_direction_vector`, `cam_to_base`, re-exports `yaml`/`find_pt_confidence`; `define_robot_segments` (only the dead viz node) | DU | high | ≈ 150 | [V A3 grep]; = LEGACY.md |
| CL-69 | `mask_builder.needs_rebuild` + its state, ctor args `skip_max`/`link_thresh_m`, `invalidate()` (a no-op that RTD still calls), `self._log` | DU | high | ≈ 25 | [V A3] |
| CL-70 | `perception_msgs.no_obs_warn` (452-484); `TFManager.lookup_best_effort`; `visualization` segment mode; `booleans.use_segment_distance` | DU after CL-5/CL-10 | high | ≈ 33 + 26 + 10 | only the dead node_utils / viz node [V A3] |
| CL-71 | `/human_robot/distance` publisher (publishes only the constant 2.0 fallback) and `MultiDistance` (logger-only consumer) | PU / LG | high / medium | ≈ 15 | [V A3]; `pipeline_rate_monitor.py` lists the topic |
| CL-72 | `obstacle_tracker.speed_variance_along`, `Cluster.contains`, `obstacle_track_pipeline.last_n_points`, `velocity_for_point` (fallback branch for test doubles) | PU (test-only) | high | ≈ 60 | [V A3] |
| CL-73 | `self_shadow.void_spheres_from_rays`/`_spread` (SSB-V, unwired: `shadow_row` is never called with `J_x`) | EX | high | ≈ 57 | [V A3] |
| CL-74 | `distance_engine` `transforms` parameter (never read); `assumed_frame_rate_hz` key (never set, so the hold-dt fallback is 1/30 s at 90 Hz) | DU / inconsistency | high | 2 | [V main analyst grep: the only hit is `distance_engine.py:261`] |
| CL-75 | Config files written by calibration (`camera_EE_extrinsic.yaml`, `dataset_handeye_eye_in_hand.yaml`, `ee_tag_extrinsics.yaml`), installed by the `config/*.yaml` glob | UN (data in config/) | medium | — | [V A6] |
| CL-76 | Duplicated launch helpers `_SINGLE_THREAD_BLAS`, `_as_bool` in 5 launch files | duplication | high | ≈ 30 | [V A6] |

### 5.4 Scripts and artifacts (see §3.6 for the per-script cards)

| ID | Item | Class | Conf. | Evidence |
|---|---|---|---|---|
| CL-60 | `scripts/throw_actuation.py`, `throw_clearance.py`, `cbf_phase4_check.py` | PU (one-off) | medium | one commit each, guide-only references [V A7] |
| CL-61 | `scripts/compare_vobs.py` estimator-comparison part (≈ 450 of 730 LOC) | broken LG | high | `make_residual_estimator` lacks attributes the current `ConstraintBuilder._obstacle_speed` reads → `AttributeError` on the 2nd sample [V A7]; its bag/TF helpers are a de-facto library for 4 scripts and `franka_simulation_experiments/scripts/simexp/estimator_metrics.py` |
| CL-62 | `scripts/iso_constants_measure.py uncertainty` sub-command | broken LG | high | indexes the `(R, p)` tuple from `TFManager.lookup_all` as a matrix; reads `median_abs` instead of `median_m` [V A7] |
| CL-63 | `test/e2e_pentagon_moveit.sh` | stale | high | premise (cbf_status 2-field freeze, MoveIt) no longer holds [V A7] |
| CL-64 | `test/scripts/check_topics.sh` branches `velocity`, `torque`, `oscbf`, `oscbf_obstacle` | LG | high | target pipelines are legacy/dead; `oscbf` targets a launch file that never existed |
| CL-65 | `smoke_cbf_construct.py` | broken, silent | high | `FakeKin` lacks `configure_control_points`; catches everything and exits 0 [V A8] |
| CL-66 | Test files that test copies, not production: `test_cbf_velocity_filter.py`, `test_phase_governor.py`, second half of `test_cbf_state_rows.py` (≈ 19 tests) | test debt | high | [V A8] |
| CL-67 | Git-ignored trees inside the package: `docs/paper_draft/` (182 MB, irim1/irim2 near-duplicate analysis trees), `Papers/` (third-party PDFs), `Videos/`, `franka_logs/*.csv` (669 MB) | artifacts | high | not built, not installed; decision is about location, not code |

### 5.5 Aggregate

[D] Removing only the **DU** items of §5.1–5.2 (CL-1…CL-5, CL-10…CL-13, CL-30…CL-32, CL-35, CL-37…CL-44, CL-57, CL-68…CL-70, without the velocity pipeline,
the OSCBF baseline being a separate decision) is ≈ 4,000 package lines (≈ 9 %). Adding the legacy velocity pipeline (CL-15) and
`pentagon_torque_commander` (CL-14) brings it to ≈ 7,700 lines (≈ 18 %). The large files of §2.3 (`cbf_state_rows`, the node, the commander)
contain almost no removable dead code: their size is live functionality, opt-in experiments and documentation (§6, §7, §8).

## 6. Alternative implementations and redundancies

**How to read this section.**

- Each group (ALT-n) covers the shared objective, the mathematical difference, the implementation, activation,
  integration status, pros and cons, and whether the alternatives could be merged.
- History comes from read-only `git log` (first and last commit per file, Appendix B).
- Runtime evidence is quoted from the existing study records and is labelled **[R]** (Runtime, recorded). It was
  not re-run.

### ALT-1: three safety-filter generations

All three keep the arm away from depth-sensed obstacles while following a nominal command.

| | Velocity CBF (`cbf_velocity_filter`) | Acceleration HOCBF (`cbf_safety_filter`) | OSCBF (`cbf_OSCBF_filter`) |
|---|---|---|---|
| Decision variable | q̇ | q̈ (+ slack) | τ (operational-space, after Morton & Pavone 2025) |
| Barrier | ZCBF on h, first order: ∇h q̇ ≥ −γ h | HOCBF, second order: aᵀq̈ ≥ −k1ḣ − k0h − ċ | task-consistent torque CBF |
| Solver | qpsolvers (OSQP backend) | OSQP directly, warm start, dense pattern | own QP |
| Rows | obstacle only (+ joint limits via `avoidance_math`) | obstacle, memory, joint limits, singularity, self-collision, SSB, speed caps, ISO | obstacle + joint limits; **no transport term** (OPEN_ISSUES F1) |
| Output stage | `rt_velocity_executor_controller` | `qddot_to_torque` → `rt_torque_controller` | τ directly |
| Fail-safe | **fails open** (no `qdot_nom` staleness check; passes through on stale distances) [V A4] | brakes on stale input; fallback ladder | hard-coded d_safe 0.15 |
| Launch | `velocity_cbf_control_stack` (legacy) | `torque_control_stack` (canonical) | **none** |
| History | 2026-05-12 → 2026-09-02, 4 commits | 2026-04-24 → 2026-12-01, 40 commits | 2026-05-12 → 2026-11-03, 3 commits |
| Tests | a replica test (tests a copy) | ≈ 44 test files touch the row builder | none |

- **Baseline role.** The velocity filter is the "first-order" baseline. OSCBF could serve as a literature baseline
  for a paper.
- **Merging.** None is possible. They are different control interfaces, so the decision is keep or retire (DEC-3).
- **Shared code.** The velocity pipeline drags in `avoidance_math` (1,309 lines, a fork of franka_simulation's
  copy), `ros_setup`, `fr3_distance.yaml` and the `cbf_utils` re-exports.

### ALT-2: seven "sideways" mechanisms (circulation around an obstacle)

**Objective.** Avoid deadlock in front of an obstacle, or dodge a moving one, instead of only braking.

**Shared math, for the five tracked mechanisms** [V, TANGENTIAL_MECHANISMS_AUDIT §0]:

- Each adds a vector to q̈_nom, so each changes only the QP's linear term.
- None of them can enlarge the feasible set.
- None can guarantee circulation: a symmetric configuration defeats all of them.

| ID | Mechanism | Trigger | Direction | Default (robot / Gazebo `full`) | Recorded activity [R] | First commit |
|---|---|---|---|---|---|---|
| a | Tangential bias | any obstacle **or self-collision** row with h̄ < 0.30 m | nominal ⟂ each row | ON / ON | non-zero on 91–100 % of logged lines; p95 at its 2 rad/s² cap; 54–61 % dominated by a **self-collision** row | in the node (40-commit history) |
| b | Go-around | closest obstacle h̄ < 0.15 m | task tangent, side held | **ON / OFF in every condition** | no simulation evidence (F-8-142) | 2026-11-03 `8bf658f` |
| c | Lateral evasion | closing + stopping-distance test | ⟂ v_obs | ON (launch) / ON | active on ≤ 1.2 % of lines; 0 in the static scenario | 2026-09-09 `0114a5f` |
| d | Outrun | closing speed vs retreat authority | blend n̂ / ⟂ v_obs | OFF / OFF | 0 | 2026-09-10 `b7cc621` |
| e | Livelock escape | stall ≥ 1 s while the QP bends the nominal | ⟂ v_obs or ⟂ n̂, null space | ON (launch) / ON | **0 escapes in 24 cells**, even when the task stalls | 2026-09-10 `b7cc621` |
| f | TPPC v0/v1/v2 (**untracked**) | task preview + geometry | tangent-plane pass-around; v1 adds a QP row, v2 is a rollout policy | OFF (and mutually exclusive with b) | prototype study, `refactoring/R6_TPPC_PROTOTYPE.md`, `TPPC_CURRENT_STATUS_AND_FORMULATION.md` | untracked |
| g | Wei circulation (**untracked**) | always when on | circulation inequality as a QP constraint (Wei et al. §VII-B) | OFF | off-state bit-identity checked: 42/42 comparisons identical (`R4_WEI_PROGRESS.md:151`) | untracked |

**Pros.**

- a–e are cheap and isolated behind flags.
- f and g are the first constraint-level designs (they change the feasible set, not only the objective), which is
  what the audit says is needed for guaranteed circulation.

**Cons.**

- Five additive biases with independent triggers. Their sum is unbounded: the caps alone add up to 2+3+8+3+2 rad/s².
- They are order-dependent: each sees the nominal as modified by the previous ones.
- They are scattered over `cbf_state_rows` (direction vectors), `cbf_evasion`, `evasion_direction`, `go_around`,
  `livelock`, `tppc`, `wei_circulation` and the node.
- `escape_direction` / `evasion_bias` exist under the same names in two modules.
- The import cycle `cbf_state_rows ↔ evasion_direction` comes from this group.

**Merging.**

- A single "nominal-shaping" stage with a common interface `(snapshot, q̈_nom) → q̈_nom′` and a declared order would
  remove the scattering without changing the math.
- Choosing *which* mechanisms survive is a user decision (DEC-4) that needs the recorded evidence above.
- The bit-identity tests of the off state must exist **before** any merge (TST gap, §9).

### ALT-3: three task-slowing governors

| | State governor | Zone task fade (SHP-1) | Phase governor (F-3-3 GovernedPhase) |
|---|---|---|---|
| Where | filter node, `state_governor.py` | filter node + `cbf_zones` | commander + `timing_law` |
| Signal | state margins (velocity, singularity, self-collision), directional | distance zone | `cbf_status` d_obs (index 4) |
| Acts on | the task component of q̈_nom along binding directions | task weight | path phase rate ṡ |
| Default | **ON** (directional) | OFF (since `f130548`) | OFF (since `d930c32`) |
| Notes | reads the live `self._rows.diag_sigma`, not a snapshot field (A1) | mode-switch tests are source-text tests | `test_phase_governor` tests a copy |

**Merging.** The three use one concept, "fade the task when margins shrink", at three different places in the chain.
A refactor could keep one interface with pluggable signals. The A/B records (C-081, C-082) are the evidence for
the current defaults.

### ALT-4: slack shaping

| Variant | Where | Default |
|---|---|---|
| Family slack, 7 families (`N_SLACK=7`, incl. SSB) | `cbf_qp_assembly`, node `_solve` | **default** |
| Row slack (P2/P3) | `cbf_qp_rows.RowSlackQP` | off (`cbf_slack_mode: family`) |
| Weighted / risk-weighted slack | `cbf_state_rows` phase P | off |
| Row-L1 slots | `cbf_state_rows` phase Q **and** a second, independent implementation in `cbf_qp_rows` | off |
| Per-obstacle slack mode | `obstacle_slack_mode: family` | family |

The two row-L1 implementations and the hard-coded `N_FAM` / `BARRIER_FAMILIES` in `cbf_qp_rows` duplicate
information owned by `cbf_state_rows`. **Merging is possible, but the RHS layout is a bit-identity contract**
(RISK-3).

### ALT-5: joint-limit protection, three ways

1. HOCBF joint-limit rows (phase E).
2. The position/velocity/acceleration box (`position_velocity_accel_box`) with the firmware envelope.
3. Clamps in the commanders.

There are three sources for the limits:

- `franka_description/joint_limits.yaml`, used by the filter;
- `fr3_control.yaml joint_limits`, used by the commanders and legacy nodes;
- the hard-coded box in `scripts/throw_actuation.py`.

The first two protection paths are complementary: rows act inside the QP, the box gives hard bounds. The duplicated
*limit data* is redundancy.

### ALT-6: obstacle-velocity estimation

| Estimator | Where | Status |
|---|---|---|
| Residual aᵀq̇ − ḋ, with age, floor and rotation/identity guards | `cbf_state_rows._obstacle_speed` | YAML default |
| Tracker (cluster → IMM Kalman) | perception (§4.1) | **effective default via launch** |
| Surface-normal slope (LSQ over ≈ 0.22 s) | `surface_velocity.py` | unwired, 14 failing tests |
| Static-scene hold (per track or voxel) | `static_scene.py` | unwired, 5 failing tests |
| Ballistic prediction | `ballistic_prediction.py` | off; duplicates `_fast_track` |

`scripts/compare_vobs.py` compared the first two. Its replay is now broken (CL-61).

### ALT-7: smaller redundancies

| Area | Duplicates |
|---|---|
| Path generators | circle ×3 (`trajectory.CircularPath`, `CircularTrajectory` (dead), the velocity commanders); quintic/smootherstep ×4; rate limiter ×3; smoothstep ×7+ |
| URDF build | xacro → URDF ×4 (`kinematics`, `launch_support`, scripts) |
| Joint-state handling | 4 flavours (name map vs index); topic choice varies (`/NS_1/joint_states` 30 Hz in the RL commander vs the fast topic elsewhere) |
| Hand-eye | `handeye_calibration_node` (older, 2026-03) re-implements what `handeye_solver` (2026-09) provides; ≈ 800–1,200 lines could go |
| Config loaders | `load_package_yaml` vs `load_package_config`; two different functions named `load_robot_config` |
| Visualisation | `visualization.py` (live), `distance_visualization_node` (dead), `trajectory_visualization_node` (superseded by `trajectory_overlay_node`), `capsule_overlay_node` (orphan) |
| Kalman code | `KalmanTrack` / `IMMTrack` predict/update (≈ 40 lines) |
| Geometry | quaternion → R ×2; base → pixel projection ×3 (truncation vs `rint`); zone thresholds ×2 |
| Scripts | sqlite bag reader ×4; QP replica ×2 (drifted: no SSB family, no L1); control-point segment table ×3; ISO constants ×3 ("keep in step") |
| Compute opts | `tangential_bias_vec` (o7), `_median_exact` (o5), `lateral_direction(fast=)`: kept on purpose as equivalence-checked alternatives |

## 7. Structural quality

### 7.1 Issues (SQ-)

| ID | Issue | Evidence | Effect |
|---|---|---|---|
| SQ-1 | **God function** `ConstraintBuilder.build`: 1,500 lines, cc 215, 20 phases (A–T) | `cbf_state_rows.py:2584-4083` [D] | Every row family, h-tightening, estimator and side product sits in one scope. A change to one feature risks the others. |
| SQ-2 | **God method** `CBFSafetyFilter._qp_tick`: 616 lines, cc 132, 18 steps | `cbf_safety_filter.py:1326-1942` [D] | Same, on the 300 Hz path |
| SQ-3 | Long constructors: `CBFSafetyFilter.__init__` (609), `PentagonQddotCommander.__init__` (649), `RealTimeDistance.__init__` (433) | Appendix B | Parameter plumbing mixed with object building |
| SQ-4 | **The snapshot is passed positionally**: `ConstraintSnap` is built with 17 positional arguments | `cbf_state_rows` phase T (4058-4083) [V A2] | Swapping two arguments is silent |
| SQ-5 | **Getattr defaults hide configuration**: ≈ 75 `getattr(P, key, default)` sites. In the node they are dead (spec-validated); in tests they become the "real" values | CL-46 | A harness passes with values the robot never runs (39 of 155 parameters differ, A8) |
| SQ-6 | **Two config truths** (`fr3_control.yaml` flags off vs `launch_defaults.yaml` flags on), plus guard thresholds hard-coded in the launch | §3.5 | The YAML misleads; the sim mirrors the launch through a pinned copy |
| SQ-7 | **Layering**: a node imports a node (`cbf_safety_filter` → `qddot_to_torque`); import cycle `cbf_state_rows ↔ evasion_direction` (lazy); `tppc` uses `go_around` private helpers; the perception node reads the control YAML | §3.1 | Modules cannot be moved independently |
| SQ-8 | **Index-based message contracts**: `/cbf_status` is a `Float64MultiArray` (≈ 41 fields, schema v3); `/iso_safety` [5]; the commander reads index 4, scripts read 0–3 | A1, A7 | Reordering a field breaks consumers silently |
| SQ-9 | **Parser contracts in log text**: CBFDIAG keys are parsed by study tools and sim analysis; tests pin the source text of `cbf_scenarios.run_scenario` and of launch files | A5, A7, A8 | Cosmetic edits break tests and tools |
| SQ-10 | **Private APIs used externally**: scripts drive `CBFSafetyFilter._qp_tick`, `_update_constraints`, `_on_*`, `RealTimeDistance._process_depth_impl`, `ConstraintBuilder._obstacle_speed`; `bag_replay` uses TCS `_cbf_parameters`, `_DEFAULTS`, … | A7 | Renaming a private member breaks scripts that the docs cite as evidence |
| SQ-11 | Duplicated logic (ALT-7): smoothstep ×7, brake construction ×4 in the node, publish code ×3 in the commander, joint-state buffer ×4 | A1, A4 | Drift between copies |
| SQ-12 | Data inside the source tree: `nodes/experiment_logs/` (42 MB) inside the Python package; `franka_logs/` is the default log dir **inside the repo** (`resolve_log_dir`) | INV-4, A7 | Heavy checkouts; risk of committing data |
| SQ-13 | Undeclared dependencies (7 ROS packages, onnxruntime, trimesh) and unused declared ones | A6 | Fresh-machine builds fail late |
| SQ-14 | Temp files never cleaned: `/tmp/fr3_complete_launch_<pid>.yaml`, controllers YAML, RViz, a cached URDF | A5, A6 | Stale URDF after a description change |
| SQ-15 | `real_time_distance._process_depth_impl` (253 lines, cc 41) and `DistanceEngine.compute` (338 lines, steps numbered out of order) | A3 | Same pattern as SQ-1 on the perception side |

### 7.2 Natural seams for a decomposition

[I, from A2 and A1] These are proposals, not decisions.

**`ConstraintBuilder.build`**:

1. obstacle-row pipeline (phase C, 2742-3421, sub-steps C1–C17);
2. h-tightening strategies (latency, uncertainty, standoff, sensor range, evidence, curvature) as an ordered list of
   pure functions;
3. memory rows (D);
4. a family-builder interface for joint limits (E), singularity (F), self-collision (G) and SSB (H);
5. a cap block (J–K);
6. zone gains (N);
7. slack shaping (O–Q);
8. side products: b_ff, κ, evasion vectors (R–S);
9. a typed snapshot dataclass instead of 17 positional arguments (T).

The **row order** and the **order of the tightenings** must be preserved (RISK-3).

**`_qp_tick`**:

1. guards (steps 0–2);
2. RHS;
3. nominal shaping (3a–3e, one ordered pipeline; see ALT-2/ALT-3);
4. bounds (step 4);
5. solve dispatch (step 5);
6. fallback;
7. publish.

The brake vector, built four times today, becomes one helper.

**Configuration**: one effective-config document, from which both the YAML and the launch defaults are generated or
checked (DEC-1).

### 7.3 Positive structure worth keeping

[V]

- `CBF_PARAM_SPEC` with a startup `KeyError` on a missing key.
- The fallback ladder.
- Rate-independent tuning (`rate_scaling`).
- The `perception_msgs.labelled_links` label contract and its test.
- Pure-function helpers in `cbf_hard_limits`, `cbf_zones` and `iso_ssm`.
- Bit-identity testing as the acceptance rule for opt-in features (R1–R4 records).
- Opt-in flags whose off-state is bit-identical.

## 8. Comments and documentation

[D] **Volume.** The package source holds 5,413 comment lines and 8,340 docstring lines, 31 % of all lines.
`cbf_state_rows` alone has 1,336 comment lines (29 %). Most of it is **evidence and math**, not noise. The risk is
staleness, not verbosity.

### 8.1 Content to preserve through any refactor (CM-)

| ID | Where | What it records |
|---|---|---|
| CM-1 | `cbf_state_rows` row docstrings and block comments | HOCBF row derivations, sign conventions (a = −n̂ᵀJ, h = d − d_safe), why each tightening exists, measured numbers behind gains |
| CM-2 | `distance_engine.py:11-40, 183-203, 242-257, 374-437, 604-608` | margin compensation; spike rejection; `lpf_tau_s` rationale; bounded hold; depth-gate derivation with the measured −6.1 cm case; `range_m` = optical Z |
| CM-3 | `obstacle_tracker.py:1-77, 127-146, 266-286, 374-435, 637-673, 971-981` | why constant acceleration; exact Q; `q_jerk` sweep table; a robust update tried and removed; Joseph form; IMM stay probability; association rationale |
| CM-4 | `self_shadow.py:5-122, 546-579` | ray taxonomy; signed-gap rationale; the full row derivative (κ ≥ 0 relaxes the row, so dropping it is conservative) |
| CM-5 | `real_time_distance.py:154-165, 565-615, 658-673, 896-927` | queue depth 2 (53 of 90 frames processed at depth 1); duplicate stamps; M-of-N scaling; contact-regime hole |
| CM-6 | `perception_msgs.py:156-162, 200-209, 232-273, 316-351` | per-CP publishing; row order for the OSQP warm start; "0.0 is valid"; label contract |
| CM-7 | `calibration_check.py:25-71` | sampling-density table cited by four other modules |
| CM-8 | `fr3_control.yaml` parameter comments | the justification of each value, often citing a script or bag (`ball_closed_loop`, `latency_budget`, `compare_vobs`) |
| CM-9 | `mask_builder.py:21-49, 198-208, 229-234` (partly in Italian) | silhouette vs z-buffer; deterministic stride; tie-to-EE margin |
| CM-10 | scripts: `compare_vobs.py:227-283, 473-481`; `iso_constants_measure.py:136, 343-357`; `ball_closed_loop.py:19-20, 610-659` | cross-correlation lag; static windows; v_obs sign; ISO 13855 C formula; plant identification; metric definitions |
| CM-11 | `launch_support` (Italian comments) | launch timing rationale; worth translating |
| CM-12 | `pentagon_qddot_commander` | why `so3_log` replaced the ½vee orientation error (the torque commander still uses ½vee) |

### 8.2 Stale or wrong comments (fix during the refactor)

[V by the agents' reading]

| Location | Says | Code / fact |
|---|---|---|
| `cbf_safety_filter` docstring; line 1323 | "100 Hz" | `qp_rate_hz` 300 |
| `cbf_safety_filter.py:598-622` | `/cbf_status` has 5 fields; only `frame_grabber` … | ≈ 41 fields, schema v3 |
| `fr3_control.yaml:275` | stale distance → passthrough | the node brakes / drops rows |
| `fr3_control.yaml:68-120` | d_safe discussion at 0.15 / 0.20 | value 0.10 |
| `fr3_control.yaml:1182` | `retreat_cap_max_speed` (0.6) | 1.1 |
| `launch_defaults.yaml:129-131` | overlay "off by default" | true |
| `launch_defaults.yaml:148` | MoveIt "used by pentagon_qddot_commander" | no MoveIt code |
| `launch_defaults.yaml:317` | standoff 0.20 s, max +0.20 m | YAML 0.25 / 0.35 |
| `self_collision.py` header | TODO[LEGACY] | active default rows |
| `cbf_state_rows.py:1-28`; `cbf_qp_assembly.py:1-25`; `cbf_hard_limits.py:21-28`; `cbf_zones` | old structure; "cost owned by node"; slew pins (it yields); d_safe 0.15 | changed |
| `real_time_distance.py:13, 34, 40-42, 530, 282-288` | tracking off by default; `Queue(maxsize=1)`; "no value hardcoded"; orphan header; misplaced ISO comment | launch on; depth 2; many fallbacks |
| `distance_engine.py:7-9, 489` | "no cdist self-filter"; "R_base maps base→camera" | depth gate and SSB exist; it is camera→base |
| `obstacle_track_pipeline.py:8-10`; `obstacle_clusters` / `obstacle_sim` | `nodes/obstacle_tracker_node`; "pixel_step 10" | folded into RTD (`3df2683`); 6 |
| `self_shadow.py:302-303, 356`; YAML 315 | 13,500 model samples | ≈ 3,375 at the shipped stride [D arithmetic] |
| `fr3_complete.yaml:276, 740` | `cbf.ssb_rows_enabled`; `imm_enabled … TEMPORARY` | key is `params.ssb_rows_enabled`; status undecided |
| `camera_link_extrinsics.yaml` | D435i offset; `FIX_GUIDE_franka_experiments.md` | D455 rig; the file does not exist |
| `velocity_cbf_control_stack.launch.py:19, 46`; README:213 | `bypass_cbf` default true | code default false |
| `minimal.launch.py` docstring | camera and RTD off by default | `launch_defaults.yaml` turns them on |
| `ee_pentagon_velocity_commander` | "min-jerk C2" | not min-jerk |
| `handeye_calibration_node` | "Manual default"; "LM" | auto; trf + Huber |
| `trajectory_overlay_node` | red | blue |
| `avoidance.py`, `run_metadata.py` | used by the commander / an experiment runner | test-only |
| `fr3_distance.yaml:1` | "loaded by experiment_logger only" | also `cbf_velocity_filter` |
| `perception_msgs.py:35-39, 243-250` | ~30 Hz; confidence per CP | 90 Hz; `n_pts` is frame-global |
| `test/README.md`, package `README.md:43-69, 186, 213, 251-258, 346-352` | OSCBF and velocity as first-class; old `robot_ip`; dead keys advertised | see §5 |

### 8.3 Package-level documents

| Document | Status [V/I] |
|---|---|
| `LEGACY.md` (2026-09-10, `2debdff`) | Mostly confirmed by this analysis. Corrections: `start_rviz` is live; `self_collision` is active; `fr3_distance.yaml` has two readers |
| `README.md` | partly stale (§8.2) |
| `SAFETY.md` (302 lines) | ISO scope statement: "not a compliant system, not certified, not a safety function"; requirement table; deviation register D1–D5 (no demonstrated detection capability; d_safe tuned, not ISO-derived; PFL calculated, not measured; cell-wide derate; manual reset latch); residual gaps. Consistent with the opt-in ISO layer [V headings + intro read; body not read line by line] |
| `docs/FRAMEWORK_COMPLETE_TECHNICAL_GUIDE.md` (5,813 lines) | leads only. §15 embeds per-script SHA hashes, so it goes stale on any edit. §13 lists known broken paths |
| `docs/approach_speed_envelope.md`, `ball_throw_closed_loop.md`, `reactivity_evasion_report.md` | point-in-time study reports (September–October 2026); evidence behind several parameter values |
| `docs/framework_study/` (repository root) | the code-derived study at baseline `ba68077`; `check_state.py` reports REVIEW (49 paths changed since) |

The mix of languages (Italian comments in `mask_builder`, `launch_support` and `bag_to_mp4`; an Italian study
report) conflicts with the English rule of `CLAUDE.md` for new documents. The content is valuable and should be
translated, not deleted.

## 9. Testability and regression protection

### 9.1 The test assets (TST-)

| ID | Asset | Facts |
|---|---|---|
| TST-1 | `franka_experiments/test/` | 110 `test_*.py` files with **1,514 test functions** [D]. Last recorded full run (study record): 2,354 passed / 35 failed / 9 skipped [R]. Not re-run for this report (CLAUDE.md: ask before `pytest`). |
| TST-2 | The 35 known failures | All have causes still present in the code [V A8]: <br>• 25 test **unwired** modules (`static_scene` 5, `surface_velocity` 14, self-reject 6); <br>• 1 is F-7-9 (node self-references); <br>• 1 is F-7-7 (`rate_scaling max_coast_s`); <br>• 8 compare against a **stale launch golden** (F-8-1). |
| TST-3 | The 9 skips | `franka_sim` auto-discovery: the directory is `franka_rl` (RL parity tests skip silently) [V] |
| TST-4 | Harness `_cbf_builder_harness` | Claims "shipped values", but 39 of 155 parameters differ (d_safe 0.15; many features off) [V A8] |
| TST-5 | Mirror tests | ≈ 25 tests assert on **copies** of production logic: `test_cbf_velocity_filter`, `test_phase_governor`, the second half of `test_cbf_state_rows` [V A8] |
| TST-6 | Stub-based private-method tests | 24 files call private methods on `SimpleNamespace` stubs, which depend on getattr defaults (SQ-5) |
| TST-7 | Source-text tests | `zone_task_fade`, `executor_mode`, `governed_phase`, `risk_weighted_slack`, `tangential_bias`; in the sim package, `test_stage5_launch_args`, `test_offline_and_attribution`, `test_scenario_laws` |
| TST-8 | Golden snapshots | `test/data/torque_control_stack_94cd7b0_snapshot.json`, `experiment_log_header_94cd7b0.json` (log column contract) |
| TST-9 | Broken or silent tools | `smoke_cbf_construct.py` is broken and exits 0; `test/config/test_defaults.yaml` has no reader; `test/README.md` is stale; `e2e_pentagon_moveit.sh` has a stale premise |
| TST-10 | Simulation package | `franka_simulation_experiments/test` (≈ 20 files) imports package modules, scripts and launch sources; slow Gazebo tests (`test/slow/*`) launch the real nodes |
| TST-11 | Offline evidence scripts usable as references | `bag_replay` + `ball_throw_eval score`; `ball_closed_loop` (closed-loop bench with the real filter class); `cbf_scenarios` / `approach_envelope` (synthetic double integrator; **QP replica drifted**); `smoothness_report`; `experiment_summary`; `latency_budget` (QP timings drifted) |
| TST-12 | Recorded runtime evidence | `docs/framework_study/` validation cells (R1–R6, O1, Stage 5), `TANGENTIAL_MECHANISMS_AUDIT.md`, `~/franka_baseline_evidence/` (outside the repo). The baseline σ of clearance across seeds is the reference for "no change" claims |

### 9.2 Coverage gaps

**Modules no test file references** [D: grep over both test trees for the module name; `ros` was excluded because the
word is too common]:

- **nodes**: `cbf_OSCBF_filter`, `cbf_velocity_filter`, `capsule_overlay_node`, `distance_visualization_node`,
  `ee_circle_*`, `ee_random_waypoints_*`, `frame_grabber`, `handeye_calibration_node`, `handeye_eye_in_hand_node`,
  `image_rectifier_node`, `iso_evidence_logger`, `tag_overlay_node`, `trajectory_overlay_node`,
  `trajectory_visualization_node`;
- **utils**: `avoidance_math`, `camera_yaml`, `cbf_constraints`, `cbf_kinematics`, `cbf_qp`, `launch_support`,
  `math_utils`, `node_runtime`, `node_utils`, `obstacle_sim`, `ros_setup`, `rtd_debug`, `simulation_imports`,
  `tf_manager`, `visualization`.

**Missing tests that matter for a refactor** [D/I]:

1. **Node-level `_qp_tick` golden test.** A recorded input sequence → `qddot_safe` and the status array, bit-exact
   with the shipped config. Today the tick is exercised only by `ball_closed_loop` (a script) and the Gazebo runs.
2. **Off-state bit-identity for TPPC (v0/v1/v2) and Wei at node level.** Wei has a recorded 42/42 bit-identity
   check, but no committed test. No test covers `_solve_tppc`, `tppc_step_v2`, `rollout_cost` or `select_policy`.
3. **Effective-configuration test.** The resolved parameter set of a bare TCS launch, compared against a golden
   value, so that the YAML vs launch-defaults layering (RISK-1) cannot drift silently.
4. **Producer-side label test** for `real_time_distance._self_detected` (RISK-9).
5. **The `iso_evidence_logger` manifest** (RISK-11).
6. **A harness with the real shipped values**, replacing or complementing `_cbf_builder_harness` (TST-4).
7. **`/cbf_status` field-index contract** with its consumers (commander index 4, scripts 0–3).

### 9.3 What a refactor must preserve

Each item gives the evidence; the RISK numbers are those of §9.4.

**Math and signs:**

- h = d − d_safe, with d the surface gap clamped ≥ 0 after margin subtraction (`distance_engine`);
- the direction is unit obstacle→CP in the base frame; a = −n̂ᵀJ;
- the row aᵀq̈ + s ≥ −k1ḣ − k0h − ċ;
- ḣ includes −n̂ᵀv_obs when `vobs_in_hdot` is on;
- `range_m` = optical Z;
- the shadow gap is signed (not clamped);
- κ ≥ 0 relaxes a row;
- the SC capsule radii with `self_collision_safety_distance` 0.0.

**Order of operations:**

- row order: obstacle → memory → q-limit → singularity → self-collision → SSB → caps (retreat, speed, ISO). This is
  the RHS layout and the OSQP warm-start contract;
- the order of the h-tightenings;
- the tick order of §3.2, including: the state governor runs **before** all sideways biases; the slew limit runs
  after the box and yields to the state box; `_retune_for_rate` runs before the tracker update.

**Numerics:**

- the asymmetric EMA (approach = raw);
- the spike limiter and pending-confirmation logic;
- v_obs clamps; `CAP_H_SENTINEL`;
- OSQP settings, the dense A pattern, row padding 16, warm start;
- `accept_inaccurate_qp`;
- the confidence floor 0.2 equals the consumer's `min_confidence` 0.2 with a strict `<` test (float32 passes);
- bit-identity relies on `None` for off terms.

**Safety constraints and fallbacks:**

- the fallback ladder FULL → box-only → brake (slew-limited);
- brake on a stale joint state or nominal;
- heartbeat semantics (empty message = alive, no obstacle);
- the bounded distance hold (0.10 s, then `valid=False`);
- the firmware envelope;
- the ISO latch and the reset service.

**ROS interfaces:**

- topic names (`fr3_control.yaml:1-65`) and QoS (per-link distances BEST_EFFORT depth 1);
- message field semantics (`link#k[.rank]` labels);
- `/cbf_status` field indices; `/iso_safety` [5];
- the CBFDIAG keys;
- the experiment-log columns (`schema experiment_log/2`);
- node and executable names (referenced by launch strings in two packages).

**Rates and timing:**

- QP at 300 Hz, rows at 50 Hz, perception at ≈ 90 Hz;
- the executor/callback-group layout (R1 records);
- the queue depth of 2 with drop-oldest;
- rate-independent counts.

**Configuration compatibility:**

- every `CBF_PARAM_SPEC` key (a missing key is a startup error);
- launch argument names (used by `gz_cbf_stack`, `bag_replay` and the sim tests);
- the "pass only when non-empty" convention;
- the `conditions.yaml` mirror of `launch_defaults.yaml`.

### 9.4 Regression-risk register (RISK-)

Ranked by severity × likelihood [I].

| ID | Risk | Why it is likely | Guard today | Needed guard |
|---|---|---|---|---|
| RISK-1 | Changing a "default" in `fr3_control.yaml` has no effect on the robot, or the reverse, because `launch_defaults.yaml` and TCS hard-codes win | Two truths; guard thresholds hard-coded in the launch | `test_conditions.py` (sim mirror only) | effective-config golden (§9.2-3) |
| RISK-2 | Splitting `build` / `_qp_tick` changes the output by a few ulps or reorders rows | Positional snapshot, order-dependent biases | unit tests on parts; Gazebo cells | node-level golden tick; bit-identity runs as in R1–R4 |
| RISK-3 | RHS/row layout change breaks warm start or slack-family indexing | `N_FAM`, `BARRIER_FAMILIES` hard-coded in `cbf_qp_rows`; `N_SLACK=7` | partial | layout assertion test |
| RISK-4 | Removing a "test-only" or "unused" symbol breaks the simulation package, `franka_rl`, `franka_rt_controllers` or scripts | private APIs and module paths used externally (§3.8, SQ-10) | sim tests (if run) | run both test trees + a script import smoke |
| RISK-5 | Source-text tests fail on harmless edits, or pass after a semantic change | TST-7 | — | replace with behavioural tests before the refactor |
| RISK-6 | Renaming launch args or executables breaks `gz_cbf_stack`, `bag_replay`, `gz_circle_demo` and slow tests | cross-package string references | `test_stage5x_launch_args` | keep names or add aliases |
| RISK-7 | The harness's "shipped values" differ from the robot's, so tests validate a configuration nobody runs | TST-4 | — | harness built from the spec + launch defaults |
| RISK-8 | Removing the velocity pipeline or OSCBF removes a comparison baseline still cited in documents | ALT-1 | — | user decision DEC-3 |
| RISK-9 | Self-detection key off-by-one in `real_time_distance._self_detected` (1157-1164) once a CP is held (`closest_obstacle_point=None`) while `labelled_links` still counts it | [V code; impact I] | consumer-side label test only | producer-side test; fix or confirm |
| RISK-10 | The fail-open velocity filter used for a real run | no staleness check on `qdot_nom`; passthrough on stale distances [V A4] | — | retire, or add the check (DEC-3) |
| RISK-11 | ISO evidence manifests record wrong `iso_mode`/`iso_enabled` | TCS passes only output/run/config/speed parameters to `iso_evidence_logger` [V] | — | pass the parameters; manifest test |
| RISK-12 | RL commander silently loses its sim-parity checks | `find_sim_root` looks for `franka_sim`; the repo has `franka_rl` [V] | 9 skips (silent) | fix the path or make the skip loud |
| RISK-13 | `distance_engine` hold-dt fallback assumes 30 Hz at 90 Hz (`assumed_frame_rate_hz` is never set) | [V grep] | — | decide and test |
| RISK-14 | Deleting `nodes/experiment_logs/` or `franka_logs/` data that some document cites as evidence | artifacts inside the tree | — | archive before deleting (DEC-15) |

## 10. Decisions for the user

**Order.** The decisions are ordered so that each depends only on earlier ones. DEC-1 to DEC-4 fix *what* the
refactor is about. DEC-5 to DEC-11 decide the fate of feature groups. DEC-12 to DEC-18 are structural and
housekeeping choices.

**Recommendations are non-binding.** They are the analyst's view, given for the interviewer to test.

### DEC-1: protect the uncommitted R4/R6 work before anything else

| | |
|---|---|
| **Area** | Code state |
| **Context** | §0.1 lists the uncommitted and untracked code: about 1,200 lines in `wei_circulation.py`, `tppc.py`, the node wiring, tests and launch keys. All of it is off by default. An accidental `git clean` or `git checkout` would lose it. |
| **Features** | FEAT-AVO-9, FEAT-AVO-10, FEAT-MOT-5 |
| **Question** | Before the refactor starts, should this work be (a) committed to its own experiment branch, (b) committed to the refactor base, or (c) dropped? |
| **Consequences** | (a) keeps the refactor base clean and the work safe. (b) makes the refactor carry two more mechanisms. (c) loses the R4/R6 study's code. |
| **Depends on** | — |
| **Recommendation** | (a) |

### DEC-2: which configuration is "shipped"?

| | |
|---|---|
| **Area** | Configuration |
| **Context** | `fr3_control.yaml` ships about 10 features off. `launch_defaults.yaml` and the TCS hard-codes turn them on (§3.5). Gazebo mirrors the launch through `conditions.yaml`. Tests and harnesses use yet another set (TST-4). |
| **Features** | FEAT-ROW-2/4/5/12, FEAT-AVO-6/8, FEAT-PER-4/5, FEAT-INF-1 |
| **Question** | Should a single source of truth state the robot's effective configuration? If so, which file, and is the YAML's "flags off, bit-identical" convention kept? |
| **Alternatives** | (a) Move the effective values into `fr3_control.yaml` and make the launch args override-only. (b) Keep both files, but add a generated "effective config" plus a golden test. (c) Keep as is. |
| **Consequences** | (a) changes the bit-identity baseline that the R1–R6 records compare against. (b) adds no behaviour change. (c) leaves RISK-1 open. |
| **Depends on** | — |
| **Recommendation** | (b) first, (a) later if desired |

### DEC-3: scope of the refactor (which pipelines)

| | |
|---|---|
| **Area** | Architecture |
| **Context** | There are three filter generations (ALT-1) and two commander families. Only P-A is canonical. |
| **Features** | P-A, P-B (velocity), P-C (OSCBF), the RL commander |
| **Question** | Is the refactor limited to P-A (perception → acceleration CBF → torque)? For each of the velocity pipeline (≈ 3.7 k lines, fails open), OSCBF (dead, a possible literature baseline) and `pentagon_torque_commander`, the options are keep, archive (tag + delete) or delete. |
| **Consequences** | Archiving P-B and P-C removes about 7.7 k lines (§5.5), `avoidance_math`, `ros_setup` and `fr3_distance.yaml`. It also removes a comparison baseline (RISK-8), and the README and guide must change. |
| **Depends on** | — |
| **Recommendation** | Archive P-B and P-C behind a git tag. Keep the RL commander only if it is still a thesis line (DEC-9). |

### DEC-4: the sideways mechanisms

| | |
|---|---|
| **Area** | Safety filter, nominal shaping |
| **Context** | There are seven mechanisms (ALT-2). The recorded activity shows that the tangential bias is a standing perturbation dominated by a self-collision row, that livelock never fired in 24 cells, and that go-around is ON on the robot with no simulation evidence. |
| **Features** | FEAT-AVO-4…10 |
| **Question** | Which mechanisms stay? Should the survivors be unified into one ordered "nominal-shaping" stage? Is the constraint-level circulation (Wei / TPPC v1) the intended successor? |
| **Consequences** | Removing mechanisms changes robot behaviour, so it needs new evidence. Unifying them without removal changes only the structure, provided bit-identity holds. |
| **Depends on** | DEC-1, DEC-2 |
| **Recommendation** | Unify the structure first, with no behaviour change. Decide removals per mechanism with Gazebo evidence, starting with go-around (no sim evidence) and the self-collision-driven tangential bias. |

### DEC-5: the task-slowing governors

| | |
|---|---|
| **Area** | Nominal shaping |
| **Context** | ALT-3: the state governor is on. The zone task fade and the phase governor are off by A/B decision (C-081, C-082). |
| **Question** | Keep only the state governor? Should the two off variants be kept as switches, or deleted? |
| **Consequences** | Deleting them removes about 300 lines plus several source-text tests. Re-adding them later would mean re-validation. |
| **Depends on** | DEC-4 |
| **Recommendation** | Keep the state governor. Delete the zone task fade and the phase governor unless a planned experiment needs them. |

### DEC-6: experimental terms in the row builder

| | |
|---|---|
| **Area** | CBF rows |
| **Context** | The row builder carries terms that are opt-in and shipped off, or not wired at all: evidence margin, curvature, memory rows, velocity feed-forward, sensor-range uncertainty, SSB (perception + rows + SSB-V), ballistic prediction, and the unwired `surface_velocity` / `static_scene` (19 failing tests). Earlier study records found no shown benefit for several of these terms. |
| **Features** | FEAT-ROW-6/7, FEAT-PER-9/10, ALT-6 |
| **Question** | For each term: keep it as an opt-in, move it to an experiments module, or delete it? Should the unwired estimators be wired, parked, or deleted together with their failing tests? |
| **Consequences** | Each deletion shrinks `build` (SQ-1) directly. Keeping a term means a test of its off-state. |
| **Depends on** | DEC-2 |
| **Recommendation** | Delete or park the unwired estimators with their failing tests. Keep SSB as an opt-in (it has Gazebo evidence and tests). Review the other terms with the evidence records. |

### DEC-7: slack-shaping variants and compute options

| | |
|---|---|
| **Area** | QP |
| **Context** | ALT-4: family slack is the default; there are two independent row-L1 implementations; `RowSlackQP` is opt-in. FEAT-QP-7: the compute options are validated equivalents. |
| **Question** | Keep `RowSlackQP` and which row-L1 implementation? Should the compute options become the default (collapsing the duplicates) or be removed? |
| **Depends on** | DEC-2 |
| **Recommendation** | Keep one row-L1 implementation. Promote the compute options that are bit-identical, delete the rest. |

### DEC-8: executor and threading options

| | |
|---|---|
| **Area** | Runtime |
| **Context** | `executor_mode` (`multi` shipped; R2's `single` default not merged), the FIFO path (≈ 70 lines, experimental), `diag_disable_gc` (TEMPORARY), the `box_only` failure policy (LEGACY). |
| **Question** | Which options remain configurable? |
| **Depends on** | R1/R2 decisions recorded in `docs/framework_study/refactoring/` |
| **Recommendation** | Keep `executor_mode`. Delete the FIFO path, the GC switch and `box_only` unless an experiment depends on them. |

### DEC-9: RL commander

| | |
|---|---|
| **Area** | Motion |
| **Context** | It works via `motion_source:=rl`, but auto-discovery is broken (`franka_sim` → `franka_rl`), 9 parity tests skip silently, and it uses the 30 Hz joint-state topic. |
| **Question** | Is the RL line still in scope? If yes, fix the discovery and the topic. If no, archive it with `plot_rl_timing` and the `check_topics rl` branch. |
| **Depends on** | DEC-3 |
| **Recommendation** | User's call (thesis scope). |

### DEC-10: ISO layer

| | |
|---|---|
| **Area** | Safety evidence |
| **Context** | The layer is opt-in. `SAFETY.md` states it is not a safety function. The evidence-logger manifest is wrong (RISK-11), and `iso_constants_measure uncertainty` is broken. |
| **Question** | Keep it as is and fix the two defects, or freeze it outside the refactor scope? |
| **Depends on** | DEC-3 |
| **Recommendation** | Keep it and fix the defects. Do not restructure it in the first refactor. |

### DEC-11: calibration tools

| | |
|---|---|
| **Area** | Calibration |
| **Context** | The eye-to-hand node (2,561 lines) duplicates `handeye_solver`, has about 170 dead lines and no tests, and its output is live. The eye-in-hand output is read by nothing. |
| **Question** | Refactor the eye-to-hand node onto `handeye_solver`? Keep the eye-in-hand tool? Should the calibration outputs stay in `config/` and be installed? |
| **Depends on** | — |
| **Recommendation** | Leave both tools out of the first refactor. Remove the dead lines. Move run outputs out of `config/`. |

### DEC-12: decomposition target for `build` and `_qp_tick`

| | |
|---|---|
| **Area** | Structure |
| **Context** | SQ-1, SQ-2, §7.2 |
| **Question** | Is the target decomposition of §7.2 acceptable? Is the acceptance rule "bit-identical output on recorded inputs plus unchanged Gazebo statistics within the baseline σ"? |
| **Depends on** | DEC-2, DEC-4, DEC-6 (each removal shrinks the job) |
| **Recommendation** | Yes, done in steps, one family at a time, each step with a golden tick test. |

### DEC-13: test strategy before the refactor

| | |
|---|---|
| **Area** | Tests |
| **Context** | §9.2 lists the missing guards. There are 35 known failures and about 25 mirror tests. |
| **Question** | Which guards must exist before the first structural change? What happens to the failing tests (fix, delete with their module, mark xfail)? Should the mirror tests be rewritten against production? |
| **Depends on** | DEC-6 |
| **Recommendation** | Add the golden tick, the effective-config test and the off-state identity tests for TPPC/Wei first. Remove the failing tests together with the unwired modules. Rewrite the mirror tests. |

### DEC-14: message and log contracts

| | |
|---|---|
| **Area** | Interfaces |
| **Context** | SQ-8, SQ-9: `/cbf_status` is an index-based `Float64MultiArray`; CBFDIAG text is parsed by tools. |
| **Question** | Introduce typed messages (a new `franka_msgs` message) or keep arrays with a documented, tested index map? |
| **Depends on** | DEC-13 |
| **Recommendation** | Keep the arrays for now, plus an index-map test. Typed messages can come in a later step. |

### DEC-15: artifacts inside the source tree

| | |
|---|---|
| **Area** | Repository hygiene |
| **Context** | 97 % of the package directory's bytes are ignored artifacts: `nodes/experiment_logs/` (42 MB, April), `franka_logs/` (669 MB, the default log dir), `docs/paper_draft/` (182 MB with irim1/irim2 near-duplicates), `Papers/`, `Videos/`. |
| **Question** | Move each tree out of the package (where to?), archive it, or delete it? Should the default log directory move outside the repo? |
| **Consequences** | Some documents cite these runs as evidence (RISK-14). The paper scripts import `RealTimeDistance`. |
| **Depends on** | — |
| **Recommendation** | Move the trees out of the package before the refactor. Delete `nodes/experiment_logs/` after a check. |

### DEC-16: scripts used as libraries

| | |
|---|---|
| **Area** | Scripts / external API |
| **Context** | `compare_vobs`, `ball_throw_eval`, `cbf_scenarios` and `approach_probe` are imported by other scripts and by the simulation package. `test_scenario_laws` pins source text. Two QP replicas have drifted. Two script modes are broken. |
| **Question** | Promote the shared helpers to a package module (e.g. `utils/bag_io.py`)? Should the QP replicas call the shipped QP assembly, or be frozen as historical evidence? Fix or retire the broken modes? |
| **Depends on** | DEC-13 |
| **Recommendation** | Promote the helpers. Make the replicas call the shipped code. Retire the `compare_vobs` replay. |

### DEC-17: dead code removal batch

| | |
|---|---|
| **Area** | Cleanup |
| **Context** | §5: the DU items, about 4 k lines. |
| **Question** | Approve the DU batch as the first refactor step, as one commit per group, after confirming that nothing outside the repo uses these items? |
| **Depends on** | DEC-3 (the velocity pipeline is excluded from this batch) |
| **Recommendation** | Yes. It is low-risk and makes later steps smaller. |

### DEC-18: latent defects found by this analysis

| | |
|---|---|
| **Area** | Correctness |
| **Context** | The defects are: <br>• the self-detection key off-by-one (RISK-9); <br>• `assumed_frame_rate_hz` (RISK-13); <br>• the ISO manifest (RISK-11); <br>• RL discovery (RISK-12); <br>• the `calibration_check.py:227` no-op expression; <br>• `position_velocity_accel_box(out_lb=None)`; <br>• the commander's `near` flag without a staleness check (`pentagon_qddot_commander.py:1147`); <br>• `start_move_group` on by default for no consumer; <br>• the undeclared dependencies; <br>• `booleans.visualize: true` opening a window on hardware; <br>• `imm_enabled: true # TEMPORARY`. |
| **Question** | Fix each before the refactor (as separate approved steps), during it, or record it and defer? Which "TEMPORARY" defaults are now permanent? |
| **Depends on** | — |
| **Recommendation** | Fix them before the refactor, one approved step each, so that the refactor's bit-identity baseline already includes the fixes. |

## 11. Conclusions

### 11.1 Architecture synthesis

[D] The production system is a single chain:

> depth → `real_time_distance` → `/cbf/per_link_distances` → `cbf_safety_filter` (rows at 50 Hz, OSQP QP at
> 300 Hz) ← `pentagon_qddot_commander` → `qddot_to_torque` → `rt_torque_controller`.

- `torque_control_stack.launch.py` starts it. Gazebo reuses that launch unchanged.
- Its parameters come from three layers: the YAML spec, the launch defaults and the overrides.
- The safety logic lives in two modules: `cbf_state_rows` builds the rows, `cbf_safety_filter` runs the tick.
- About a dozen helper modules hang off those two: governor, sideways mechanisms, box/slew, zones, singularity,
  self-collision.
- Around the chain sit:
  - two older filter generations (velocity, OSCBF);
  - an RL commander;
  - an opt-in ISO evidence layer;
  - calibration tools;
  - an offline evidence toolkit of 28 scripts, which the simulation package also uses.

### 11.2 Causes of complexity

1. **Accumulated opt-in experiments in the hot path** (SQ-1, SQ-2). Each study step (September to December 2026)
   added a flag-gated branch whose off-state is bit-identical. The branches were never removed, so `build` reached
   cc 215 and `_qp_tick` cc 132.
2. **Many alternatives for one goal** (§6):
   - seven sideways mechanisms;
   - three governors;
   - four or five slack-shaping variants;
   - five v_obs estimators;
   - three filter generations.
3. **Two configuration truths**, plus hard-codes in the launch (§3.5).
4. **Contracts expressed implicitly**: positional snapshots, index-based status arrays, parsed log text,
   source-text tests, private APIs used by scripts and by another package (SQ-4, SQ-8…SQ-10).
5. **Evidence kept beside the code**: dense comments, scripts that act as libraries, data trees inside the package.
   These are valuable, but they multiply what a change must keep consistent.

### 11.3 Cleanup opportunities

[D, §5]

- **Low risk.** About 4 k lines are demonstrably unused (first-generation QP/rows, dead visualisation/debug modules,
  dead velocity commanders, dead `distance_utils` functions, unused symbols and keys).
- **Needs DEC-3.** A further about 3.7 k lines form the legacy velocity pipeline and the OSCBF line.
- **Not cleanup, but decisions.** The experimental terms and mechanisms (§10, DEC-4…DEC-7).
- **Packaging and docs.** Undeclared dependencies, stale comments (§8.2), README and LEGACY.md corrections.
- **Repository hygiene.** About 970 MB of ignored artifacts inside the package directory.

### 11.4 Highest regression risks

[I, §9.4]

1. RISK-1: the configuration layering.
2. RISK-2: the decomposition of `build` / `_qp_tick` changing numerics or row order.
3. RISK-4 and RISK-6: breaking the simulation package, other packages and scripts through renamed private APIs,
   launch arguments or module paths.
4. RISK-7: tests validating a non-shipped configuration.

The strongest existing guards are the `CBF_PARAM_SPEC` key check and the bit-identity practice of the R1–R4 records.
The biggest missing guard is a node-level golden tick test.

### 11.5 Decision register

| ID | Decision | Depends on |
|---|---|---|
| DEC-1 | Protect the uncommitted R4/R6 work | — |
| DEC-2 | One effective configuration | — |
| DEC-3 | Refactor scope: P-A only? Fate of the velocity pipeline / OSCBF / torque commander | — |
| DEC-4 | Sideways mechanisms: keep which, unify how | 1, 2 |
| DEC-5 | Governors | 4 |
| DEC-6 | Experimental row terms and unwired estimators | 2 |
| DEC-7 | Slack variants and compute options | 2 |
| DEC-8 | Executor / threading options | R1/R2 |
| DEC-9 | RL commander | 3 |
| DEC-10 | ISO layer | 3 |
| DEC-11 | Calibration tools | — |
| DEC-12 | Decomposition target and acceptance rule | 2, 4, 6 |
| DEC-13 | Test strategy before refactoring | 6 |
| DEC-14 | Message / log contracts | 13 |
| DEC-15 | Artifacts in the tree | — |
| DEC-16 | Scripts used as libraries | 13 |
| DEC-17 | Dead-code batch | 3 |
| DEC-18 | Latent defects | — |

### 11.6 Limits and uncertainties

- **What was read.**
  - All 90 package-source files, all 7 launch files, every YAML except one data file, all scripts and the packaging
    files were read in full by the reading agents (Appendix A).
  - The main analyst re-checked the "demonstrably unused" claims by grep, and spot-read 10 cited `file:line` references chosen across sections (all matched) plus the targeted checks marked [V] in the text.
  - Not every agent statement was re-verified line by line; claims carry the agent's label.
- **Tests were not fully read.**
  - 13 test files were read in full and 19 in part.
  - About 88 were read for structure only: names, docstrings, imports and assertions, parsed with `ast`.
  - Claims about what those tests check are therefore [I] where a body was not read.
- **Nothing was executed.**
  - No build, no `pytest`, no launch, no script.
  - "Works" claims for scripts and nodes are static inferences.
  - Test pass/fail numbers come from the last recorded run in `docs/framework_study/`.
  - Runtime numbers (activity percentages, rates) are quoted from earlier recorded evidence **[R]**.
- **Dynamic references.** ROS resolves executables, parameters and topics by string. Scripts and other packages may
  be used outside this repository (shell history, other workspaces, notebooks). A "DU" label means unused **within
  this repository**.
- **Git-ignored material.** `docs/paper_draft/` was inventoried, not read. The data trees were sized only.
- **Untracked work.** TPPC and Wei were analysed as they stand on 2026-12-03. They may change.
- **Completeness.** Within its scope (the package, plus its uses in the rest of the repository), every source,
  launch, config and script file was examined in full. The test suite was not. **The analysis is therefore not
  complete for the tests.** Within that limit it covers every point of the brief.

### 11.7 Repository-integrity verification

A snapshot was taken before any reading (2026-12-03, Phase 0). It was compared with the state after the report was
written (Phase 6) [V, commands run by the main analyst]:

| Check | Before | After | Result |
|---|---|---|---|
| `git rev-parse HEAD` | `a8811efcccc8c871c2256adff175f5bb79543b25` | same | identical |
| Branch | `experiment/cbf-reactivity` | same | identical |
| `git diff \| sha256sum` (all uncommitted edits) | `78c4b68ad061a4f4…babbb0` | same | identical |
| `git stash list` (3 stashes) | — | same | identical |
| `git status --porcelain=v1 --ignored` | 513 lines | 514 lines | the only change is `?? docs/framework_study/refactoring/FRANKA_EXPERIMENTS_PRE_REFACTORING_ANALYSIS.md` |
| SHA-256 of every untracked file | 11 files | same 11 hashes + this report | identical, plus the report |

**Result: integrity holds.**

- No source, launch, configuration, test or documentation file was modified, moved or deleted.
- `PROGRESS.md` and `CHECKPOINTS.md` were not touched, by the user's decision.
- No build, test, launch, install, commit, checkout, branch, stash or worktree operation was run.

**The only new path in the repository is this report.** Working notes and the inventory scripts live in the session
scratchpad, outside the repository.

## Appendix A. File register

Paths relative to `franka_experiments/`. **Read** = how much of the file was read for this report; **By** = reading agent (A1–A8, §0.4) or the main analyst. Git-ignored data trees (`franka_logs/*.csv`, `docs/paper_draft/`, `Papers/`, `Videos/`, `nodes/experiment_logs/`, caches) were **listed and sized only** (§2.6) and are not itemised. Generated mechanically from the inventory and the agents' coverage statements.

Counts: full: 162, head: 2, headings: 5, listed: 5, partial: 20, skim: 3, skimmed: 3, structure: 88

| File | Lines | Git | Read | By |
|---|---:|---|---|---|
| `.gitignore` | — | tracked | listed only | A7 |
| `LEGACY.md` | 193 | tracked | full (used as leads) | main |
| `MANIFEST.in` | — | tracked | full | A6 |
| `README.md` | 438 | tracked | full | A6 |
| `SAFETY.md` | 302 | tracked | headings + intro | main |
| `config/camera_EE_extrinsic.yaml` | 51 | tracked | full | A6 |
| `config/camera_extrinsics.yaml` | 11 | tracked | full | A6 |
| `config/camera_intrinsics.yaml` | 56 | tracked | full | A6 |
| `config/camera_link_extrinsics.yaml` | 16 | tracked | full | A6 |
| `config/dataset_handeye_eye_in_hand.yaml` | 310 | tracked | partial (1-40, 280-310 + parsed) | A6 |
| `config/depth_intrinsics.yaml` | 56 | tracked | full | A6 |
| `config/ee_tag_extrinsics.yaml` | 11 | tracked | full | A6 |
| `config/fake_hw_controller_params.yaml` | 7 | tracked | full | A6 |
| `config/fr3_complete.yaml` | 930 | tracked | full | A6 + A3 |
| `config/fr3_control.yaml` | 2883 | modified | full | A6 |
| `config/fr3_distance.yaml` | 23 | tracked | full | A6 + A3 |
| `config/handeye_eye_in_hand_rviz.rviz` | 120 | tracked | skimmed (Class/Topic/Fixed Frame lines) | A6 |
| `config/handeye_rviz.rviz` | 150 | tracked | skimmed (Class/Topic/Fixed Frame lines) | A6 |
| `config/launch_defaults.yaml` | 335 | tracked | full | A6 |
| `config/oscbf_params.yaml` | 63 | tracked | full | A6 + A4 |
| `config/rgb_intrinsics.yaml` | 56 | tracked | full | A6 |
| `config/safety/watchman_profile.md` | 153 | tracked | full | A6 |
| `config/trajectory_rviz.rviz` | 120 | tracked | skimmed (Class/Topic/Fixed Frame lines) | A6 |
| `docs/FRAMEWORK_COMPLETE_TECHNICAL_GUIDE.md` | 5813 | tracked | headings (+ first lines) | A7 |
| `docs/approach_speed_envelope.md` | 227 | tracked | headings (+ first lines) | A7 |
| `docs/ball_throw_closed_loop.md` | 144 | tracked | headings (+ first lines) | A7 |
| `docs/make_ros_node_graph.py` | 298 | tracked | full | A7 |
| `docs/plots/bt3_nom_vs_safe.png` | — | tracked | listed only | A7 |
| `docs/plots/bt3_passes.png` | — | tracked | listed only | A7 |
| `docs/reactivity_evasion_report.md` | 220 | tracked | headings (+ first lines) | A7 |
| `docs/ros_node_graph.png` | — | tracked | listed only | A7 |
| `docs/ros_node_graph.svg` | — | tracked | listed only | A7 |
| `franka_experiments/__init__.py` | 0 | tracked | full | A5 |
| `franka_experiments/nodes/__init__.py` | 0 | tracked | full | A5 |
| `franka_experiments/nodes/capsule_overlay_node.py` | 796 | tracked | full | A5 |
| `franka_experiments/nodes/cbf_OSCBF_filter.py` | 971 | tracked | full | A4 |
| `franka_experiments/nodes/cbf_safety_filter.py` | 3058 | modified | full | A1 |
| `franka_experiments/nodes/cbf_velocity_filter.py` | 623 | tracked | full | A4 |
| `franka_experiments/nodes/distance_visualization_node.py` | 402 | tracked | full | A3 |
| `franka_experiments/nodes/ee_circle_velocity_commander.py` | 472 | tracked | full | A4 |
| `franka_experiments/nodes/ee_pentagon_velocity_commander.py` | 360 | tracked | full | A4 |
| `franka_experiments/nodes/ee_random_waypoints_velocity_commander.py` | 537 | tracked | full | A4 |
| `franka_experiments/nodes/experiment_logger.py` | 1125 | tracked | full | A5 |
| `franka_experiments/nodes/frame_grabber.py` | 155 | tracked | full | A5 |
| `franka_experiments/nodes/handeye_calibration_node.py` | 2561 | tracked | full | A5 |
| `franka_experiments/nodes/handeye_eye_in_hand_node.py` | 962 | tracked | full | A5 |
| `franka_experiments/nodes/image_rectifier_node.py` | 107 | tracked | full | A5 |
| `franka_experiments/nodes/iso_evidence_logger.py` | 621 | tracked | full | A5 |
| `franka_experiments/nodes/iso_safety_monitor.py` | 417 | tracked | full | A5 |
| `franka_experiments/nodes/pentagon_qddot_commander.py` | 1762 | modified | full | A4 |
| `franka_experiments/nodes/pentagon_torque_commander.py` | 496 | tracked | full | A4 |
| `franka_experiments/nodes/qddot_to_torque.py` | 370 | tracked | full | A4 |
| `franka_experiments/nodes/real_time_distance.py` | 1255 | tracked | full | A3 |
| `franka_experiments/nodes/rl_policy_commander.py` | 753 | tracked | full | A4 |
| `franka_experiments/nodes/tag_overlay_node.py` | 160 | tracked | full | A5 |
| `franka_experiments/nodes/trajectory_overlay_node.py` | 449 | tracked | full | A5 |
| `franka_experiments/nodes/trajectory_visualization_node.py` | 171 | tracked | full | A5 |
| `franka_experiments/utils/__init__.py` | 6 | tracked | full | A5 |
| `franka_experiments/utils/avoidance.py` | 165 | tracked | full | A4 |
| `franka_experiments/utils/avoidance_math.py` | 1309 | tracked | full | A4 |
| `franka_experiments/utils/ballistic_prediction.py` | 202 | tracked | full | A3 |
| `franka_experiments/utils/calibration_check.py` | 235 | tracked | full | A3 |
| `franka_experiments/utils/camera_yaml.py` | 17 | tracked | full | A5 |
| `franka_experiments/utils/cbf_constraints.py` | 218 | tracked | full | A2 |
| `franka_experiments/utils/cbf_diagnostics.py` | 65 | tracked | full | A1 |
| `franka_experiments/utils/cbf_evasion.py` | 306 | tracked | full | A2 |
| `franka_experiments/utils/cbf_hard_limits.py` | 489 | tracked | full | A2 |
| `franka_experiments/utils/cbf_kinematics.py` | 9 | tracked | full | A2 |
| `franka_experiments/utils/cbf_qp.py` | 114 | tracked | full | A2 |
| `franka_experiments/utils/cbf_qp_assembly.py` | 668 | tracked | full | A2 |
| `franka_experiments/utils/cbf_qp_rows.py` | 464 | tracked | full | A2 |
| `franka_experiments/utils/cbf_singularity.py` | 214 | tracked | full | A2 |
| `franka_experiments/utils/cbf_state_rows.py` | 4622 | modified | full | A2 |
| `franka_experiments/utils/cbf_utils.py` | 46 | tracked | full | A2 |
| `franka_experiments/utils/cbf_zones.py` | 356 | tracked | full | A2 |
| `franka_experiments/utils/compute_opts.py` | 47 | tracked | full | A1 |
| `franka_experiments/utils/config.py` | 888 | modified | full | A5 |
| `franka_experiments/utils/constants.py` | 18 | tracked | full | A5 |
| `franka_experiments/utils/distance_engine.py` | 1014 | tracked | full | A3 |
| `franka_experiments/utils/distance_utils.py` | 307 | tracked | full | A3 |
| `franka_experiments/utils/evasion_direction.py` | 281 | tracked | full | A2 |
| `franka_experiments/utils/go_around.py` | 160 | tracked | full | A1 |
| `franka_experiments/utils/handeye_solver.py` | 422 | tracked | full | A5 |
| `franka_experiments/utils/iso_ssm.py` | 210 | tracked | full | A2 |
| `franka_experiments/utils/kinematics.py` | 693 | tracked | full | A4 |
| `franka_experiments/utils/launch_support.py` | 589 | tracked | full | A5 |
| `franka_experiments/utils/livelock.py` | 163 | tracked | full | A1 |
| `franka_experiments/utils/logging_utils.py` | 512 | modified | full | A5 |
| `franka_experiments/utils/mask_builder.py` | 312 | tracked | full | A3 |
| `franka_experiments/utils/math_utils.py` | 87 | tracked | full | A4 |
| `franka_experiments/utils/node_runtime.py` | 170 | tracked | full | A1 |
| `franka_experiments/utils/node_utils.py` | 42 | tracked | full | A5 |
| `franka_experiments/utils/obstacle_clusters.py` | 376 | tracked | full | A3 |
| `franka_experiments/utils/obstacle_sim.py` | 153 | tracked | full | A3 |
| `franka_experiments/utils/obstacle_track_pipeline.py` | 312 | tracked | full | A3 |
| `franka_experiments/utils/obstacle_tracker.py` | 1048 | tracked | full | A3 |
| `franka_experiments/utils/params.py` | 293 | tracked | full | A5 |
| `franka_experiments/utils/perception_msgs.py` | 484 | tracked | full | A3 |
| `franka_experiments/utils/rate_scaling.py` | 199 | tracked | full | A1 |
| `franka_experiments/utils/rl_policy.py` | 499 | tracked | full | A4 |
| `franka_experiments/utils/ros.py` | 245 | tracked | full | A5 |
| `franka_experiments/utils/ros_setup.py` | 200 | tracked | full | A4 |
| `franka_experiments/utils/rtd_debug.py` | 370 | tracked | full | A3 |
| `franka_experiments/utils/run_metadata.py` | 36 | tracked | full | A5 |
| `franka_experiments/utils/sc_tick_refresh.py` | 116 | tracked | full | A1 |
| `franka_experiments/utils/self_collision.py` | 224 | tracked | full | A2 |
| `franka_experiments/utils/self_detection.py` | 226 | tracked | full | A3 |
| `franka_experiments/utils/self_shadow.py` | 685 | tracked | full | A3 |
| `franka_experiments/utils/simulation_imports.py` | 96 | tracked | full | A5 |
| `franka_experiments/utils/singularity_recovery.py` | 205 | tracked | full | A4 |
| `franka_experiments/utils/stamped_nominal.py` | 131 | tracked | full | A1 |
| `franka_experiments/utils/state_governor.py` | 302 | tracked | full | A1 |
| `franka_experiments/utils/static_scene.py` | 505 | tracked | full | A3 |
| `franka_experiments/utils/surface_velocity.py` | 279 | tracked | full | A2 |
| `franka_experiments/utils/tf_manager.py` | 223 | tracked | full | A3 |
| `franka_experiments/utils/timing_law.py` | 183 | tracked | full | A4 |
| `franka_experiments/utils/tppc.py` | 517 | untracked | full | A1 |
| `franka_experiments/utils/trajectory.py` | 887 | tracked | full | A4 |
| `franka_experiments/utils/trajectory_overlay.py` | 322 | tracked | full | A5 |
| `franka_experiments/utils/trajectory_trace.py` | 258 | tracked | full | A5 |
| `franka_experiments/utils/visualization.py` | 154 | tracked | full | A3 |
| `franka_experiments/utils/wei_circulation.py` | 203 | untracked | full | A1 |
| `franka_logs/plot_franka_log.py` | 468 | tracked | full | A7 |
| `launch/bag_replay.launch.py` | 201 | tracked | full | A6 |
| `launch/handeye_calibration_bringup.launch.py` | 166 | tracked | full | A6 |
| `launch/handeye_eye_in_hand_calibration.launch.py` | 335 | tracked | full | A6 |
| `launch/minimal.launch.py` | 526 | tracked | full | A6 |
| `launch/thales.launch.py` | 371 | tracked | full | A6 |
| `launch/torque_control_stack.launch.py` | 1569 | tracked | full | A6 |
| `launch/velocity_cbf_control_stack.launch.py` | 441 | tracked | full | A6 |
| `package.xml` | 47 | tracked | full | A6 |
| `resource/franka_experiments` | — | tracked | full (empty) | A6 |
| `scripts/analyze_isolation_ab.py` | 300 | tracked | full | A7 |
| `scripts/approach_envelope.py` | 124 | tracked | full | A7 |
| `scripts/approach_probe.py` | 416 | tracked | full | A7 |
| `scripts/bag_to_mp4.py` | 160 | tracked | full | A7 |
| `scripts/ball_closed_loop.py` | 780 | tracked | full | A7 |
| `scripts/ball_throw_eval.py` | 408 | tracked | full | A7 |
| `scripts/cbf_phase4_check.py` | 285 | tracked | full | A7 |
| `scripts/cbf_scenarios.py` | 734 | tracked | full | A7 |
| `scripts/check_control_derivatives.py` | 73 | tracked | full | A7 |
| `scripts/compare_range_noise.py` | 464 | tracked | full | A7 |
| `scripts/compare_vobs.py` | 730 | tracked | full | A7 |
| `scripts/experiment_summary.py` | 255 | tracked | full | A7 |
| `scripts/gen_zero_gain_controllers_yaml.py` | 79 | tracked | full | A7 |
| `scripts/iso_constants_measure.py` | 644 | tracked | full | A7 |
| `scripts/iso_evidence_report.py` | 678 | tracked | full | A7 |
| `scripts/iso_pfl_speed.py` | 155 | tracked | full | A7 |
| `scripts/iso_preflight_check.py` | 254 | tracked | full | A7 |
| `scripts/latency_budget.py` | 695 | tracked | full | A7 |
| `scripts/pass_plot.py` | 38 | tracked | full | A7 |
| `scripts/pin_rt_thread.sh` | 73 | tracked | full | A7 |
| `scripts/pipeline_rate_monitor.py` | 414 | tracked | full | A7 |
| `scripts/plot_rl_timing.py` | 123 | tracked | full | A7 |
| `scripts/range_noise_calibration.py` | 283 | tracked | full | A7 |
| `scripts/smoothness_report.py` | 163 | tracked | full | A7 |
| `scripts/throw_actuation.py` | 71 | tracked | full | A7 |
| `scripts/throw_clearance.py` | 46 | tracked | full | A7 |
| `scripts/throw_lead.py` | 46 | tracked | full | A7 |
| `scripts/watch_obstacle_tracks.py` | 153 | tracked | full | A7 |
| `setup.cfg` | 8 | tracked | full | A6 |
| `setup.py` | 69 | tracked | full | A6 |
| `test/README.md` | 401 | tracked | full | A8 |
| `test/_cbf_builder_harness.py` | 390 | tracked | full | A8 |
| `test/_launch_snapshot.py` | 138 | tracked | full | A8 |
| `test/_zone_fade_node_probe.py` | 108 | tracked | full | A8 |
| `test/config/test_defaults.yaml` | 38 | tracked | full | A8 |
| `test/data/README_snapshot.md` | 32 | tracked | full | A8 |
| `test/data/experiment_log_header_94cd7b0.json` | 341 | tracked | head + structure | A8 |
| `test/data/torque_control_stack_94cd7b0_snapshot.json` | 2756 | tracked | head + structure | A8 |
| `test/e2e_pentagon_moveit.sh` | 48 | tracked | full | A8 |
| `test/launch/test_rl_fake.launch.py` | 78 | tracked | skim (grep) | A8 |
| `test/launch/test_torque_fake.launch.py` | 108 | tracked | skim (grep) | A8 |
| `test/launch/test_velocity_fake.launch.py` | 99 | tracked | skim (grep) | A8 |
| `test/scripts/check_topics.sh` | 229 | tracked | full | A7 |
| `test/smoke_cbf_construct.py` | 110 | tracked | full | A8 |
| `test/smoke_cbf_safety_filter.py` | 180 | tracked | full | A8 |
| `test/smoke_rl_policy_commander.py` | 268 | tracked | full | A8 |
| `test/test_accel_box_decoupling.py` | 67 | tracked | structure only (names, docstrings, imports, asserts via ast) | A8 |
| `test/test_avoidance.py` | 191 | tracked | structure only (names, docstrings, imports, asserts via ast) | A8 |
| `test/test_ballistic_prediction.py` | 108 | tracked | structure only (names, docstrings, imports, asserts via ast) | A8 |
| `test/test_brake_slew_limited.py` | 100 | tracked | partial (key sections + all asserts) | A8 |
| `test/test_calibration_check.py` | 186 | tracked | structure only (names, docstrings, imports, asserts via ast) | A8 |
| `test/test_cbf_curvature_term.py` | 346 | tracked | structure only (names, docstrings, imports, asserts via ast) | A8 |
| `test/test_cbf_diag_line.py` | 191 | tracked | structure only (names, docstrings, imports, asserts via ast) | A8 |
| `test/test_cbf_evidence_trust.py` | 457 | tracked | structure only (names, docstrings, imports, asserts via ast) | A8 |
| `test/test_cbf_executor_mode.py` | 216 | tracked | partial (key sections + all asserts) | A8 |
| `test/test_cbf_fast_track.py` | 81 | tracked | structure only (names, docstrings, imports, asserts via ast) | A8 |
| `test/test_cbf_hard_constraints.py` | 405 | tracked | structure only (names, docstrings, imports, asserts via ast) | A8 |
| `test/test_cbf_latency_compensation.py` | 174 | tracked | structure only (names, docstrings, imports, asserts via ast) | A8 |
| `test/test_cbf_lateral_evasion.py` | 296 | tracked | structure only (names, docstrings, imports, asserts via ast) | A8 |
| `test/test_cbf_link_speed.py` | 151 | tracked | structure only (names, docstrings, imports, asserts via ast) | A8 |
| `test/test_cbf_link_speed_relative.py` | 39 | tracked | structure only (names, docstrings, imports, asserts via ast) | A8 |
| `test/test_cbf_multi_cp_qp.py` | 303 | tracked | structure only (names, docstrings, imports, asserts via ast) | A8 |
| `test/test_cbf_normal_rotation_guard.py` | 216 | tracked | structure only (names, docstrings, imports, asserts via ast) | A8 |
| `test/test_cbf_obstacle_identity.py` | 251 | tracked | structure only (names, docstrings, imports, asserts via ast) | A8 |
| `test/test_cbf_outrun_evasion.py` | 173 | tracked | structure only (names, docstrings, imports, asserts via ast) | A8 |
| `test/test_cbf_phase1_reactivity.py` | 286 | tracked | partial (key sections + all asserts) | A8 |
| `test/test_cbf_qp_fallback.py` | 199 | tracked | structure only (names, docstrings, imports, asserts via ast) | A8 |
| `test/test_cbf_retreat_authority.py` | 204 | tracked | structure only (names, docstrings, imports, asserts via ast) | A8 |
| `test/test_cbf_retreat_cap.py` | 347 | tracked | structure only (names, docstrings, imports, asserts via ast) | A8 |
| `test/test_cbf_risk_weighted_slack.py` | 330 | tracked | partial (key sections + all asserts) | A8 |
| `test/test_cbf_row_l1_slack.py` | 129 | tracked | partial (key sections + all asserts) | A8 |
| `test/test_cbf_row_padding.py` | 222 | tracked | structure only (names, docstrings, imports, asserts via ast) | A8 |
| `test/test_cbf_selfcollision_anticipation.py` | 243 | tracked | structure only (names, docstrings, imports, asserts via ast) | A8 |
| `test/test_cbf_sensor_range_uncertainty.py` | 227 | tracked | structure only (names, docstrings, imports, asserts via ast) | A8 |
| `test/test_cbf_singularity.py` | 198 | tracked | structure only (names, docstrings, imports, asserts via ast) | A8 |
| `test/test_cbf_state_rows.py` | 828 | tracked | partial (key sections + all asserts) | A8 |
| `test/test_cbf_static_scene.py` | 325 | tracked | structure only (names, docstrings, imports, asserts via ast) | A8 |
| `test/test_cbf_surface_velocity.py` | 561 | tracked | structure only (names, docstrings, imports, asserts via ast) | A8 |
| `test/test_cbf_tangential_bias.py` | 353 | tracked | partial (key sections + all asserts) | A8 |
| `test/test_cbf_tracker_source.py` | 400 | tracked | structure only (names, docstrings, imports, asserts via ast) | A8 |
| `test/test_cbf_uncertainty_margin.py` | 176 | tracked | structure only (names, docstrings, imports, asserts via ast) | A8 |
| `test/test_cbf_velocity_feedforward.py` | 159 | tracked | structure only (names, docstrings, imports, asserts via ast) | A8 |
| `test/test_cbf_velocity_filter.py` | 205 | tracked | partial (key sections + all asserts) | A8 |
| `test/test_cbf_velocity_standoff.py` | 81 | tracked | structure only (names, docstrings, imports, asserts via ast) | A8 |
| `test/test_cbf_vobs_rate_independent.py` | 414 | tracked | structure only (names, docstrings, imports, asserts via ast) | A8 |
| `test/test_cbf_zone_ladder.py` | 468 | tracked | structure only (names, docstrings, imports, asserts via ast) | A8 |
| `test/test_compare_range_noise.py` | 121 | tracked | structure only (names, docstrings, imports, asserts via ast) | A8 |
| `test/test_compute_opts.py` | 290 | tracked | structure only (names, docstrings, imports, asserts via ast) | A8 |
| `test/test_control_point_derivatives.py` | 109 | tracked | structure only (names, docstrings, imports, asserts via ast) | A8 |
| `test/test_cp_label_agreement.py` | 99 | tracked | structure only (names, docstrings, imports, asserts via ast) | A8 |
| `test/test_directional_fade.py` | 28 | tracked | structure only (names, docstrings, imports, asserts via ast) | A8 |
| `test/test_distance_surface_semantics.py` | 355 | tracked | structure only (names, docstrings, imports, asserts via ast) | A8 |
| `test/test_evasion_direction.py` | 192 | tracked | structure only (names, docstrings, imports, asserts via ast) | A8 |
| `test/test_experiment_log_columns.py` | 333 | tracked | structure only (names, docstrings, imports, asserts via ast) | A8 |
| `test/test_experiment_logger_truth_off_identical.py` | 64 | tracked | full | A8 |
| `test/test_fr3_velocity_envelope.py` | 186 | tracked | structure only (names, docstrings, imports, asserts via ast) | A8 |
| `test/test_go_around.py` | 64 | tracked | structure only (names, docstrings, imports, asserts via ast) | A8 |
| `test/test_governed_phase.py` | 236 | tracked | partial (key sections + all asserts) | A8 |
| `test/test_handeye_solver.py` | 209 | tracked | structure only (names, docstrings, imports, asserts via ast) | A8 |
| `test/test_iso_dsafe_floor.py` | 155 | tracked | structure only (names, docstrings, imports, asserts via ast) | A8 |
| `test/test_iso_evidence_report.py` | 246 | tracked | structure only (names, docstrings, imports, asserts via ast) | A8 |
| `test/test_iso_flags_off_identical.py` | 142 | tracked | partial (key sections + all asserts) | A8 |
| `test/test_iso_monitor.py` | 267 | tracked | partial (key sections + all asserts) | A8 |
| `test/test_iso_perception_failclosed.py` | 243 | tracked | structure only (names, docstrings, imports, asserts via ast) | A8 |
| `test/test_iso_pfl_ceiling.py` | 119 | tracked | structure only (names, docstrings, imports, asserts via ast) | A8 |
| `test/test_iso_speed_rows.py` | 206 | tracked | structure only (names, docstrings, imports, asserts via ast) | A8 |
| `test/test_iso_ssm.py` | 158 | tracked | structure only (names, docstrings, imports, asserts via ast) | A8 |
| `test/test_iso_status_contract.py` | 232 | tracked | structure only (names, docstrings, imports, asserts via ast) | A8 |
| `test/test_iso_torque_limits.py` | 211 | tracked | structure only (names, docstrings, imports, asserts via ast) | A8 |
| `test/test_kinematics_fix_regression.py` | 177 | tracked | structure only (names, docstrings, imports, asserts via ast) | A8 |
| `test/test_link_distance_track_fields.py` | 125 | tracked | structure only (names, docstrings, imports, asserts via ast) | A8 |
| `test/test_livelock.py` | 218 | tracked | structure only (names, docstrings, imports, asserts via ast) | A8 |
| `test/test_mask_depth_gate.py` | 338 | tracked | partial (key sections + all asserts) | A8 |
| `test/test_multi_obstacle_rows.py` | 294 | tracked | structure only (names, docstrings, imports, asserts via ast) | A8 |
| `test/test_node_self_references.py` | 219 | tracked | partial (key sections + all asserts) | A8 |
| `test/test_obstacle_clusters.py` | 263 | tracked | structure only (names, docstrings, imports, asserts via ast) | A8 |
| `test/test_obstacle_imm.py` | 270 | tracked | structure only (names, docstrings, imports, asserts via ast) | A8 |
| `test/test_obstacle_kalman.py` | 257 | tracked | structure only (names, docstrings, imports, asserts via ast) | A8 |
| `test/test_obstacle_scene_guard.py` | 111 | tracked | structure only (names, docstrings, imports, asserts via ast) | A8 |
| `test/test_obstacle_track_pipeline.py` | 267 | tracked | structure only (names, docstrings, imports, asserts via ast) | A8 |
| `test/test_obstacle_tracker.py` | 363 | tracked | structure only (names, docstrings, imports, asserts via ast) | A8 |
| `test/test_phase_governor.py` | 195 | tracked | partial (key sections + all asserts) | A8 |
| `test/test_phase_governor_staging.py` | 97 | tracked | partial (key sections + all asserts) | A8 |
| `test/test_range_noise_calibration.py` | 123 | tracked | structure only (names, docstrings, imports, asserts via ast) | A8 |
| `test/test_rate_scaling.py` | 388 | tracked | structure only (names, docstrings, imports, asserts via ast) | A8 |
| `test/test_retreat_excess_speed.py` | 42 | tracked | structure only (names, docstrings, imports, asserts via ast) | A8 |
| `test/test_rl_policy.py` | 772 | tracked | partial (key sections + all asserts) | A8 |
| `test/test_run_metadata.py` | 30 | tracked | structure only (names, docstrings, imports, asserts via ast) | A8 |
| `test/test_safety_failure_policy.py` | 78 | tracked | full | A8 |
| `test/test_self_detection.py` | 213 | tracked | structure only (names, docstrings, imports, asserts via ast) | A8 |
| `test/test_self_reject_and_obstacle_floor.py` | 179 | tracked | structure only (names, docstrings, imports, asserts via ast) | A8 |
| `test/test_self_shadow_derivatives.py` | 302 | tracked | structure only (names, docstrings, imports, asserts via ast) | A8 |
| `test/test_self_shadow_geometry.py` | 237 | tracked | structure only (names, docstrings, imports, asserts via ast) | A8 |
| `test/test_sensor_range_field.py` | 268 | tracked | structure only (names, docstrings, imports, asserts via ast) | A8 |
| `test/test_shipped_smoothness_config.py` | 54 | tracked | structure only (names, docstrings, imports, asserts via ast) | A8 |
| `test/test_singularity_recovery.py` | 162 | tracked | structure only (names, docstrings, imports, asserts via ast) | A8 |
| `test/test_ssb_perception.py` | 327 | tracked | structure only (names, docstrings, imports, asserts via ast) | A8 |
| `test/test_ssb_qp_rows.py` | 463 | tracked | structure only (names, docstrings, imports, asserts via ast) | A8 |
| `test/test_stage5_nominal_pairing.py` | 63 | tracked | partial (key sections + all asserts) | A8 |
| `test/test_stage5_row_slack_qp.py` | 227 | tracked | structure only (names, docstrings, imports, asserts via ast) | A8 |
| `test/test_stage5_stamped_nominal.py` | 146 | tracked | structure only (names, docstrings, imports, asserts via ast) | A8 |
| `test/test_stage5_velocity_horizon.py` | 89 | tracked | structure only (names, docstrings, imports, asserts via ast) | A8 |
| `test/test_stage5x_sc_cdot_refresh.py` | 230 | tracked | structure only (names, docstrings, imports, asserts via ast) | A8 |
| `test/test_stage5x_sc_pieces.py` | 198 | tracked | structure only (names, docstrings, imports, asserts via ast) | A8 |
| `test/test_stage5x_stamped_check.py` | 74 | tracked | structure only (names, docstrings, imports, asserts via ast) | A8 |
| `test/test_state_governor.py` | 199 | tracked | structure only (names, docstrings, imports, asserts via ast) | A8 |
| `test/test_state_governor_shp2.py` | 247 | tracked | structure only (names, docstrings, imports, asserts via ast) | A8 |
| `test/test_torque_stack_external_plant_off_identical.py` | 117 | tracked | full | A8 |
| `test/test_tppc.py` | 229 | untracked | structure only (names, docstrings, imports, asserts via ast) | A8 |
| `test/test_track_eviction.py` | 70 | tracked | structure only (names, docstrings, imports, asserts via ast) | A8 |
| `test/test_track_lifecycle.py` | 198 | tracked | structure only (names, docstrings, imports, asserts via ast) | A8 |
| `test/test_trajectory_overlay.py` | 290 | tracked | structure only (names, docstrings, imports, asserts via ast) | A8 |
| `test/test_trajectory_trace.py` | 304 | tracked | structure only (names, docstrings, imports, asserts via ast) | A8 |
| `test/test_vobs_in_hdot.py` | 127 | tracked | structure only (names, docstrings, imports, asserts via ast) | A8 |
| `test/test_wei_circulation.py` | 316 | untracked | partial (key sections + all asserts) | A8 |
| `test/test_zone_task_fade_switch.py` | 239 | tracked | partial (key sections + all asserts) | A8 |

## Appendix B — Mechanical metrics (generated by `inventory.py`, AST + tokenize, working tree)

Lines are physical lines. "code" = lines carrying a token; "comment" = comment-only lines; "doc" = docstring lines; "blank" = empty lines. "cc" = approximate cyclomatic complexity (1 + branches + boolean operators + comprehension filters), not radon-identical. [Derived]

### B. Files by class
| class | files | lines | code | comment | doc | blank | bytes | tracked | modified | untracked | ignored |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| config | 18 | 5351 | 0 | 0 | 0 | 0 | 296690 | 17 | 1 | 0 | 0 |
| data-artifact | 98 | 826786 | 0 | 0 | 0 | 0 | 743615832 | 0 | 0 | 0 | 98 |
| doc | 98 | 19166 | 0 | 0 | 0 | 0 | 249077433 | 11 | 0 | 0 | 87 |
| doc-script | 33 | 2922 | 2553 | 198 | 7 | 164 | 169871 | 1 | 0 | 0 | 32 |
| generated | 33 | 0 | 0 | 0 | 0 | 0 | 25825213 | 0 | 0 | 0 | 33 |
| launch | 7 | 3609 | 2605 | 369 | 348 | 287 | 180639 | 7 | 0 | 0 | 0 |
| other | 2 | 0 | 0 | 0 | 0 | 0 | 517 | 2 | 0 | 0 | 0 |
| packaging | 4 | 124 | 56 | 11 | 0 | 2 | 6091 | 4 | 0 | 0 | 0 |
| script | 29 | 9112 | 6576 | 406 | 948 | 1109 | 434972 | 29 | 0 | 0 | 0 |
| source | 90 | 43734 | 24567 | 5413 | 8340 | 5414 | 2087751 | 83 | 5 | 2 | 0 |
| test | 121 | 26522 | 16054 | 1167 | 3659 | 5365 | 1151579 | 119 | 0 | 2 | 0 |
| test-data | 5 | 3568 | 0 | 0 | 0 | 0 | 87365 | 5 | 0 | 0 | 0 |
| tooling | 1 | 27 | 0 | 0 | 0 | 0 | 1007 | 0 | 0 | 0 | 1 |

### B. Python files (all), sorted by lines
| path | class | git | lines | code | comment | doc | blank | classes | functions | methods | nested |
|---|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| franka_experiments/utils/cbf_state_rows.py | source | modified | 4622 | 1968 | 1336 | 932 | 386 | 9 | 32 | 28 | 1 |
| franka_experiments/nodes/cbf_safety_filter.py | source | modified | 3058 | 1886 | 623 | 377 | 172 | 1 | 3 | 41 | 2 |
| franka_experiments/nodes/handeye_calibration_node.py | source | tracked | 2561 | 1758 | 224 | 226 | 353 | 1 | 12 | 30 | 1 |
| franka_experiments/nodes/pentagon_qddot_commander.py | source | modified | 1762 | 1102 | 367 | 121 | 172 | 1 | 1 | 20 | 0 |
| launch/torque_control_stack.launch.py | launch | tracked | 1569 | 1076 | 249 | 150 | 94 | 0 | 13 | 0 | 0 |
| franka_experiments/utils/avoidance_math.py | source | tracked | 1309 | 793 | 55 | 225 | 236 | 0 | 28 | 0 | 0 |
| franka_experiments/nodes/real_time_distance.py | source | tracked | 1255 | 805 | 251 | 95 | 104 | 1 | 1 | 19 | 1 |
| franka_experiments/nodes/experiment_logger.py | source | tracked | 1125 | 862 | 99 | 54 | 110 | 1 | 1 | 35 | 1 |
| franka_experiments/utils/obstacle_tracker.py | source | tracked | 1048 | 430 | 122 | 374 | 122 | 3 | 3 | 41 | 0 |
| franka_experiments/utils/distance_engine.py | source | tracked | 1014 | 466 | 305 | 145 | 98 | 4 | 1 | 16 | 0 |
| franka_experiments/nodes/cbf_OSCBF_filter.py | source | tracked | 971 | 637 | 61 | 105 | 168 | 3 | 7 | 18 | 2 |
| franka_experiments/nodes/handeye_eye_in_hand_node.py | source | tracked | 962 | 749 | 56 | 57 | 100 | 1 | 5 | 31 | 0 |
| franka_experiments/utils/config.py | source | modified | 888 | 487 | 157 | 165 | 79 | 0 | 10 | 0 | 1 |
| franka_experiments/utils/trajectory.py | source | tracked | 887 | 445 | 94 | 204 | 144 | 8 | 2 | 29 | 0 |
| test/test_cbf_state_rows.py | test | tracked | 828 | 499 | 61 | 107 | 161 | 1 | 51 | 2 | 2 |
| franka_experiments/nodes/capsule_overlay_node.py | source | tracked | 796 | 589 | 66 | 52 | 89 | 1 | 1 | 13 | 0 |
| scripts/ball_closed_loop.py | script | tracked | 780 | 637 | 14 | 48 | 81 | 5 | 14 | 13 | 8 |
| test/test_rl_policy.py | test | tracked | 772 | 486 | 32 | 99 | 155 | 0 | 47 | 0 | 1 |
| franka_experiments/nodes/rl_policy_commander.py | source | tracked | 753 | 524 | 79 | 69 | 81 | 1 | 1 | 13 | 0 |
| scripts/cbf_scenarios.py | script | tracked | 734 | 572 | 56 | 51 | 55 | 3 | 9 | 12 | 0 |
| scripts/compare_vobs.py | script | tracked | 730 | 491 | 63 | 77 | 99 | 3 | 10 | 12 | 1 |
| scripts/latency_budget.py | script | tracked | 695 | 546 | 30 | 35 | 84 | 4 | 10 | 19 | 2 |
| franka_experiments/utils/kinematics.py | source | tracked | 693 | 413 | 37 | 134 | 109 | 2 | 13 | 21 | 0 |
| franka_experiments/utils/self_shadow.py | source | tracked | 685 | 261 | 56 | 273 | 95 | 3 | 11 | 2 | 1 |
| scripts/iso_evidence_report.py | script | tracked | 678 | 545 | 15 | 42 | 76 | 1 | 23 | 2 | 0 |
| franka_experiments/utils/cbf_qp_assembly.py | source | tracked | 668 | 252 | 71 | 270 | 75 | 0 | 11 | 0 | 0 |
| scripts/iso_constants_measure.py | script | tracked | 644 | 467 | 34 | 64 | 79 | 2 | 10 | 9 | 0 |
| franka_experiments/nodes/cbf_velocity_filter.py | source | tracked | 623 | 411 | 63 | 51 | 98 | 1 | 1 | 9 | 1 |
| franka_experiments/nodes/iso_evidence_logger.py | source | tracked | 621 | 448 | 42 | 62 | 69 | 1 | 2 | 17 | 1 |
| franka_experiments/utils/launch_support.py | source | tracked | 589 | 406 | 31 | 106 | 46 | 0 | 12 | 0 | 0 |
| test/test_cbf_surface_velocity.py | test | tracked | 561 | 335 | 17 | 98 | 111 | 3 | 41 | 0 | 5 |
| franka_experiments/nodes/ee_random_waypoints_velocity_commander.py | source | tracked | 537 | 359 | 86 | 22 | 70 | 1 | 1 | 7 | 0 |
| launch/minimal.launch.py | launch | tracked | 526 | 422 | 40 | 26 | 38 | 0 | 3 | 0 | 0 |
| franka_experiments/utils/tppc.py | source | untracked | 517 | 390 | 37 | 45 | 45 | 2 | 14 | 0 | 0 |
| franka_experiments/utils/logging_utils.py | source | modified | 512 | 177 | 80 | 188 | 67 | 3 | 6 | 14 | 0 |
| franka_experiments/utils/static_scene.py | source | tracked | 505 | 204 | 31 | 201 | 69 | 4 | 2 | 21 | 0 |
| franka_experiments/utils/rl_policy.py | source | tracked | 499 | 254 | 10 | 147 | 88 | 1 | 15 | 4 | 0 |
| franka_experiments/nodes/pentagon_torque_commander.py | source | tracked | 496 | 348 | 51 | 21 | 76 | 1 | 1 | 4 | 0 |
| franka_experiments/utils/cbf_hard_limits.py | source | tracked | 489 | 190 | 62 | 174 | 63 | 0 | 6 | 0 | 0 |
| franka_experiments/utils/perception_msgs.py | source | tracked | 484 | 196 | 73 | 170 | 45 | 0 | 7 | 0 | 0 |
| franka_experiments/nodes/ee_circle_velocity_commander.py | source | tracked | 472 | 316 | 57 | 32 | 67 | 1 | 3 | 4 | 0 |
| franka_logs/plot_franka_log.py | script | tracked | 468 | 334 | 22 | 39 | 73 | 1 | 8 | 3 | 3 |
| test/test_cbf_zone_ladder.py | test | tracked | 468 | 255 | 29 | 98 | 86 | 1 | 36 | 0 | 2 |
| franka_experiments/utils/cbf_qp_rows.py | source | tracked | 464 | 323 | 38 | 67 | 36 | 3 | 1 | 10 | 0 |
| scripts/compare_range_noise.py | script | tracked | 464 | 289 | 17 | 98 | 60 | 0 | 7 | 0 | 0 |
| test/test_ssb_qp_rows.py | test | tracked | 463 | 243 | 45 | 97 | 78 | 1 | 24 | 1 | 0 |
| test/test_cbf_evidence_trust.py | test | tracked | 457 | 273 | 32 | 65 | 87 | 0 | 30 | 0 | 0 |
| franka_experiments/nodes/trajectory_overlay_node.py | source | tracked | 449 | 294 | 34 | 61 | 60 | 1 | 3 | 15 | 0 |
| launch/velocity_cbf_control_stack.launch.py | launch | tracked | 441 | 330 | 26 | 44 | 41 | 0 | 3 | 0 | 0 |
| franka_experiments/utils/handeye_solver.py | source | tracked | 422 | 250 | 11 | 79 | 82 | 1 | 20 | 1 | 3 |
| franka_experiments/nodes/iso_safety_monitor.py | source | tracked | 417 | 237 | 34 | 91 | 55 | 1 | 2 | 9 | 0 |
| scripts/approach_probe.py | script | tracked | 416 | 331 | 14 | 37 | 34 | 0 | 9 | 0 | 4 |
| scripts/pipeline_rate_monitor.py | script | tracked | 414 | 278 | 27 | 51 | 58 | 3 | 5 | 7 | 0 |
| test/test_cbf_vobs_rate_independent.py | test | tracked | 414 | 244 | 30 | 68 | 72 | 0 | 23 | 0 | 2 |
| scripts/ball_throw_eval.py | script | tracked | 408 | 302 | 16 | 49 | 41 | 0 | 9 | 0 | 1 |
| test/test_cbf_hard_constraints.py | test | tracked | 405 | 266 | 40 | 20 | 79 | 0 | 28 | 0 | 0 |
| franka_experiments/nodes/distance_visualization_node.py | source | tracked | 402 | 278 | 22 | 34 | 68 | 2 | 1 | 9 | 0 |
| test/test_cbf_tracker_source.py | test | tracked | 400 | 221 | 32 | 63 | 84 | 0 | 35 | 0 | 1 |
| test/_cbf_builder_harness.py | test | tracked | 390 | 258 | 48 | 41 | 43 | 3 | 7 | 13 | 1 |
| test/test_rate_scaling.py | test | tracked | 388 | 236 | 18 | 43 | 91 | 0 | 37 | 0 | 0 |
| franka_experiments/utils/obstacle_clusters.py | source | tracked | 376 | 119 | 7 | 206 | 44 | 1 | 4 | 1 | 0 |
| launch/thales.launch.py | launch | tracked | 371 | 286 | 15 | 28 | 42 | 0 | 3 | 0 | 0 |
| franka_experiments/nodes/qddot_to_torque.py | source | tracked | 370 | 200 | 60 | 51 | 59 | 1 | 2 | 6 | 0 |
| franka_experiments/utils/rtd_debug.py | source | tracked | 370 | 267 | 11 | 17 | 75 | 8 | 4 | 38 | 0 |
| test/test_obstacle_tracker.py | test | tracked | 363 | 214 | 5 | 76 | 68 | 1 | 24 | 1 | 0 |
| franka_experiments/nodes/ee_pentagon_velocity_commander.py | source | tracked | 360 | 244 | 46 | 19 | 51 | 1 | 1 | 3 | 0 |
| franka_experiments/utils/cbf_zones.py | source | tracked | 356 | 122 | 14 | 173 | 47 | 2 | 2 | 8 | 0 |
| test/test_distance_surface_semantics.py | test | tracked | 355 | 190 | 22 | 65 | 78 | 2 | 19 | 2 | 2 |
| test/test_cbf_tangential_bias.py | test | tracked | 353 | 207 | 18 | 57 | 71 | 0 | 26 | 0 | 0 |
| test/test_cbf_retreat_cap.py | test | tracked | 347 | 160 | 23 | 87 | 77 | 0 | 24 | 0 | 2 |
| test/test_cbf_curvature_term.py | test | tracked | 346 | 215 | 16 | 43 | 72 | 0 | 25 | 0 | 2 |
| test/test_mask_depth_gate.py | test | tracked | 338 | 175 | 19 | 72 | 72 | 0 | 27 | 0 | 0 |
| launch/handeye_eye_in_hand_calibration.launch.py | launch | tracked | 335 | 252 | 24 | 33 | 26 | 0 | 3 | 0 | 0 |
| test/test_experiment_log_columns.py | test | tracked | 333 | 211 | 10 | 39 | 73 | 0 | 29 | 0 | 5 |
| test/test_cbf_risk_weighted_slack.py | test | tracked | 330 | 135 | 26 | 90 | 79 | 0 | 24 | 0 | 3 |
| test/test_ssb_perception.py | test | tracked | 327 | 205 | 23 | 39 | 60 | 0 | 22 | 0 | 0 |
| test/test_cbf_static_scene.py | test | tracked | 325 | 191 | 18 | 56 | 60 | 1 | 20 | 0 | 3 |
| franka_experiments/utils/trajectory_overlay.py | source | tracked | 322 | 162 | 14 | 100 | 46 | 1 | 8 | 4 | 0 |
| test/test_wei_circulation.py | test | untracked | 316 | 248 | 14 | 5 | 49 | 1 | 20 | 2 | 0 |
| franka_experiments/utils/mask_builder.py | source | tracked | 312 | 147 | 71 | 47 | 47 | 1 | 2 | 5 | 0 |
| franka_experiments/utils/obstacle_track_pipeline.py | source | tracked | 312 | 144 | 18 | 107 | 43 | 2 | 0 | 10 | 0 |
| franka_experiments/utils/distance_utils.py | source | tracked | 307 | 189 | 6 | 57 | 55 | 0 | 10 | 0 | 0 |
| franka_experiments/utils/cbf_evasion.py | source | tracked | 306 | 90 | 17 | 157 | 42 | 0 | 4 | 0 | 0 |
| test/test_trajectory_trace.py | test | tracked | 304 | 197 | 3 | 34 | 70 | 0 | 29 | 0 | 0 |
| test/test_cbf_multi_cp_qp.py | test | tracked | 303 | 169 | 22 | 54 | 58 | 0 | 17 | 0 | 0 |
| franka_experiments/utils/state_governor.py | source | tracked | 302 | 128 | 12 | 119 | 43 | 2 | 2 | 7 | 0 |
| test/test_self_shadow_derivatives.py | test | tracked | 302 | 231 | 4 | 33 | 34 | 0 | 13 | 0 | 1 |
| scripts/analyze_isolation_ab.py | script | tracked | 300 | 191 | 4 | 67 | 38 | 0 | 7 | 0 | 2 |
| docs/make_ros_node_graph.py | doc-script | tracked | 298 | 238 | 21 | 5 | 34 | 0 | 7 | 0 | 0 |
| test/test_cbf_lateral_evasion.py | test | tracked | 296 | 155 | 9 | 53 | 79 | 0 | 33 | 0 | 0 |
| test/test_multi_obstacle_rows.py | test | tracked | 294 | 222 | 5 | 7 | 60 | 2 | 19 | 4 | 1 |
| franka_experiments/utils/params.py | source | tracked | 293 | 106 | 5 | 137 | 45 | 0 | 7 | 0 | 0 |
| test/test_compute_opts.py | test | tracked | 290 | 218 | 11 | 11 | 50 | 3 | 18 | 6 | 1 |
| test/test_trajectory_overlay.py | test | tracked | 290 | 183 | 10 | 22 | 75 | 0 | 31 | 0 | 0 |
| test/test_cbf_phase1_reactivity.py | test | tracked | 286 | 202 | 6 | 41 | 37 | 2 | 8 | 9 | 1 |
| scripts/cbf_phase4_check.py | script | tracked | 285 | 204 | 14 | 25 | 42 | 1 | 1 | 4 | 0 |
| scripts/range_noise_calibration.py | script | tracked | 283 | 163 | 21 | 54 | 45 | 1 | 4 | 3 | 0 |
| franka_experiments/utils/evasion_direction.py | source | tracked | 281 | 138 | 3 | 103 | 37 | 0 | 6 | 0 | 0 |
| franka_experiments/utils/surface_velocity.py | source | tracked | 279 | 90 | 13 | 139 | 37 | 2 | 1 | 7 | 0 |
| test/test_obstacle_imm.py | test | tracked | 270 | 147 | 15 | 59 | 49 | 0 | 17 | 0 | 0 |
| test/smoke_rl_policy_commander.py | test | tracked | 268 | 194 | 21 | 17 | 36 | 1 | 2 | 5 | 1 |
| test/test_sensor_range_field.py | test | tracked | 268 | 160 | 15 | 32 | 61 | 3 | 17 | 2 | 2 |
| test/test_iso_monitor.py | test | tracked | 267 | 173 | 7 | 22 | 65 | 3 | 22 | 6 | 0 |
| test/test_obstacle_track_pipeline.py | test | tracked | 267 | 170 | 7 | 41 | 49 | 0 | 17 | 0 | 0 |
| test/test_obstacle_clusters.py | test | tracked | 263 | 142 | 12 | 53 | 56 | 0 | 20 | 0 | 0 |
| franka_experiments/utils/trajectory_trace.py | source | tracked | 258 | 139 | 9 | 74 | 36 | 1 | 3 | 8 | 0 |
| test/test_obstacle_kalman.py | test | tracked | 257 | 136 | 8 | 55 | 58 | 0 | 22 | 0 | 0 |
| scripts/experiment_summary.py | script | tracked | 255 | 190 | 4 | 22 | 39 | 0 | 10 | 0 | 0 |
| scripts/iso_preflight_check.py | script | tracked | 254 | 180 | 12 | 28 | 34 | 1 | 4 | 4 | 0 |
| test/test_cbf_obstacle_identity.py | test | tracked | 251 | 134 | 8 | 66 | 43 | 0 | 15 | 0 | 0 |
| test/test_state_governor_shp2.py | test | tracked | 247 | 168 | 4 | 28 | 47 | 0 | 19 | 0 | 0 |
| test/test_iso_evidence_report.py | test | tracked | 246 | 147 | 10 | 24 | 65 | 0 | 25 | 0 | 0 |
| franka_experiments/utils/ros.py | source | tracked | 245 | 151 | 36 | 14 | 44 | 0 | 1 | 0 | 0 |
| test/test_cbf_selfcollision_anticipation.py | test | tracked | 243 | 119 | 12 | 59 | 53 | 3 | 14 | 5 | 0 |
| test/test_iso_perception_failclosed.py | test | tracked | 243 | 144 | 5 | 32 | 62 | 2 | 20 | 4 | 0 |
| test/test_zone_task_fade_switch.py | test | tracked | 239 | 158 | 9 | 28 | 44 | 0 | 18 | 0 | 1 |
| test/test_self_shadow_geometry.py | test | tracked | 237 | 160 | 19 | 7 | 51 | 0 | 20 | 0 | 0 |
| test/test_governed_phase.py | test | tracked | 236 | 168 | 9 | 14 | 45 | 0 | 19 | 0 | 1 |
| franka_experiments/utils/calibration_check.py | source | tracked | 235 | 88 | 3 | 112 | 32 | 1 | 1 | 2 | 0 |
| test/test_iso_status_contract.py | test | tracked | 232 | 146 | 3 | 27 | 56 | 4 | 19 | 3 | 0 |
| test/test_stage5x_sc_cdot_refresh.py | test | tracked | 230 | 184 | 2 | 11 | 33 | 1 | 13 | 1 | 0 |
| test/test_tppc.py | test | untracked | 229 | 171 | 13 | 5 | 40 | 0 | 19 | 0 | 0 |
| test/test_cbf_sensor_range_uncertainty.py | test | tracked | 227 | 134 | 5 | 24 | 64 | 0 | 24 | 0 | 1 |
| test/test_stage5_row_slack_qp.py | test | tracked | 227 | 159 | 2 | 22 | 44 | 1 | 19 | 2 | 1 |
| franka_experiments/utils/self_detection.py | source | tracked | 226 | 84 | 6 | 101 | 35 | 1 | 0 | 7 | 0 |
| franka_experiments/utils/self_collision.py | source | tracked | 224 | 130 | 5 | 53 | 36 | 1 | 7 | 0 | 1 |
| franka_experiments/utils/tf_manager.py | source | tracked | 223 | 118 | 19 | 51 | 35 | 1 | 1 | 6 | 0 |
| test/test_cbf_row_padding.py | test | tracked | 222 | 119 | 16 | 46 | 41 | 0 | 12 | 0 | 1 |
| test/test_node_self_references.py | test | tracked | 219 | 145 | 2 | 35 | 37 | 0 | 10 | 0 | 1 |
| franka_experiments/utils/cbf_constraints.py | source | tracked | 218 | 137 | 19 | 21 | 41 | 1 | 3 | 0 | 0 |
| test/test_livelock.py | test | tracked | 218 | 141 | 10 | 21 | 46 | 0 | 18 | 0 | 1 |
| test/test_cbf_executor_mode.py | test | tracked | 216 | 142 | 5 | 19 | 50 | 1 | 17 | 2 | 1 |
| test/test_cbf_normal_rotation_guard.py | test | tracked | 216 | 104 | 10 | 64 | 38 | 0 | 12 | 0 | 0 |
| franka_experiments/utils/cbf_singularity.py | source | tracked | 214 | 80 | 16 | 84 | 34 | 1 | 0 | 5 | 0 |
| test/test_self_detection.py | test | tracked | 213 | 118 | 7 | 43 | 45 | 1 | 16 | 1 | 0 |
| test/test_iso_torque_limits.py | test | tracked | 211 | 128 | 4 | 18 | 61 | 4 | 20 | 8 | 0 |
| franka_experiments/utils/iso_ssm.py | source | tracked | 210 | 37 | 5 | 122 | 46 | 0 | 4 | 0 | 0 |
| test/test_handeye_solver.py | test | tracked | 209 | 139 | 8 | 12 | 50 | 0 | 20 | 0 | 0 |
| test/test_iso_speed_rows.py | test | tracked | 206 | 111 | 18 | 34 | 43 | 0 | 14 | 0 | 0 |
| franka_experiments/utils/singularity_recovery.py | source | tracked | 205 | 130 | 5 | 44 | 26 | 1 | 3 | 8 | 0 |
| test/test_cbf_velocity_filter.py | test | tracked | 205 | 112 | 19 | 24 | 50 | 0 | 8 | 0 | 1 |
| test/test_cbf_retreat_authority.py | test | tracked | 204 | 126 | 7 | 27 | 44 | 0 | 17 | 0 | 0 |
| franka_experiments/utils/wei_circulation.py | source | untracked | 203 | 112 | 10 | 46 | 35 | 0 | 10 | 0 | 0 |
| franka_experiments/utils/ballistic_prediction.py | source | tracked | 202 | 119 | 4 | 56 | 23 | 1 | 4 | 1 | 1 |
| launch/bag_replay.launch.py | launch | tracked | 201 | 141 | 2 | 32 | 26 | 0 | 5 | 0 | 0 |
| franka_experiments/utils/ros_setup.py | source | tracked | 200 | 130 | 6 | 24 | 40 | 0 | 5 | 0 | 2 |
| franka_experiments/utils/rate_scaling.py | source | tracked | 199 | 75 | 5 | 90 | 29 | 1 | 3 | 7 | 0 |
| test/test_cbf_qp_fallback.py | test | tracked | 199 | 136 | 8 | 18 | 37 | 0 | 13 | 0 | 0 |
| test/test_state_governor.py | test | tracked | 199 | 134 | 5 | 19 | 41 | 0 | 14 | 0 | 0 |
| test/test_cbf_singularity.py | test | tracked | 198 | 96 | 7 | 46 | 49 | 2 | 13 | 3 | 0 |
| test/test_stage5x_sc_pieces.py | test | tracked | 198 | 155 | 3 | 11 | 29 | 1 | 11 | 1 | 0 |
| test/test_track_lifecycle.py | test | tracked | 198 | 109 | 5 | 42 | 42 | 0 | 15 | 0 | 1 |
| test/test_phase_governor.py | test | tracked | 195 | 102 | 9 | 37 | 47 | 0 | 16 | 0 | 0 |
| test/test_evasion_direction.py | test | tracked | 192 | 126 | 4 | 16 | 46 | 0 | 19 | 0 | 0 |
| test/test_avoidance.py | test | tracked | 191 | 120 | 11 | 6 | 54 | 0 | 21 | 0 | 0 |
| test/test_cbf_diag_line.py | test | tracked | 191 | 119 | 4 | 27 | 41 | 1 | 14 | 0 | 0 |
| test/test_calibration_check.py | test | tracked | 186 | 94 | 8 | 34 | 50 | 0 | 19 | 0 | 0 |
| test/test_fr3_velocity_envelope.py | test | tracked | 186 | 105 | 7 | 33 | 41 | 0 | 13 | 0 | 0 |
| franka_experiments/utils/timing_law.py | source | tracked | 183 | 77 | 1 | 66 | 39 | 5 | 0 | 14 | 0 |
| test/smoke_cbf_safety_filter.py | test | tracked | 180 | 119 | 28 | 8 | 25 | 1 | 1 | 5 | 1 |
| test/test_self_reject_and_obstacle_floor.py | test | tracked | 179 | 102 | 6 | 38 | 33 | 0 | 12 | 0 | 0 |
| test/test_kinematics_fix_regression.py | test | tracked | 177 | 155 | 1 | 4 | 17 | 0 | 6 | 0 | 0 |
| test/test_cbf_uncertainty_margin.py | test | tracked | 176 | 91 | 4 | 33 | 48 | 0 | 18 | 0 | 1 |
| test/test_cbf_latency_compensation.py | test | tracked | 174 | 118 | 5 | 14 | 37 | 0 | 14 | 0 | 0 |
| test/test_cbf_outrun_evasion.py | test | tracked | 173 | 104 | 9 | 27 | 33 | 0 | 14 | 0 | 0 |
| franka_experiments/nodes/trajectory_visualization_node.py | source | tracked | 171 | 87 | 17 | 35 | 32 | 1 | 1 | 6 | 0 |
| franka_experiments/utils/node_runtime.py | source | tracked | 170 | 96 | 4 | 35 | 35 | 0 | 10 | 0 | 0 |
| launch/handeye_calibration_bringup.launch.py | launch | tracked | 166 | 98 | 13 | 35 | 20 | 0 | 1 | 0 | 0 |
| franka_experiments/utils/avoidance.py | source | tracked | 165 | 76 | 4 | 57 | 28 | 0 | 6 | 0 | 0 |
| franka_experiments/utils/livelock.py | source | tracked | 163 | 73 | 6 | 58 | 26 | 2 | 0 | 8 | 0 |
| scripts/smoothness_report.py | script | tracked | 163 | 121 | 8 | 13 | 21 | 0 | 4 | 0 | 0 |
| test/test_singularity_recovery.py | test | tracked | 162 | 117 | 4 | 11 | 30 | 0 | 13 | 0 | 0 |
| franka_experiments/nodes/tag_overlay_node.py | source | tracked | 160 | 114 | 9 | 12 | 25 | 1 | 2 | 5 | 0 |
| franka_experiments/utils/go_around.py | source | tracked | 160 | 95 | 3 | 40 | 22 | 1 | 4 | 0 | 0 |
| scripts/bag_to_mp4.py | script | tracked | 160 | 118 | 4 | 0 | 38 | 0 | 2 | 0 | 0 |
| test/test_cbf_velocity_feedforward.py | test | tracked | 159 | 70 | 7 | 42 | 40 | 0 | 12 | 0 | 2 |
| test/test_iso_ssm.py | test | tracked | 158 | 86 | 13 | 13 | 46 | 0 | 17 | 0 | 0 |
| franka_experiments/nodes/frame_grabber.py | source | tracked | 155 | 99 | 6 | 17 | 33 | 1 | 1 | 5 | 0 |
| scripts/iso_pfl_speed.py | script | tracked | 155 | 92 | 11 | 34 | 18 | 0 | 1 | 0 | 0 |
| test/test_iso_dsafe_floor.py | test | tracked | 155 | 84 | 9 | 22 | 40 | 2 | 12 | 4 | 0 |
| franka_experiments/utils/visualization.py | source | tracked | 154 | 102 | 9 | 18 | 25 | 1 | 3 | 0 | 0 |
| franka_experiments/utils/obstacle_sim.py | source | tracked | 153 | 53 | 27 | 54 | 19 | 1 | 0 | 5 | 0 |
| scripts/watch_obstacle_tracks.py | script | tracked | 153 | 87 | 8 | 37 | 21 | 1 | 1 | 4 | 0 |
| test/test_cbf_link_speed.py | test | tracked | 151 | 70 | 6 | 36 | 39 | 0 | 13 | 0 | 0 |
| test/test_stage5_stamped_nominal.py | test | tracked | 146 | 93 | 4 | 4 | 45 | 7 | 12 | 9 | 0 |
| test/test_iso_flags_off_identical.py | test | tracked | 142 | 91 | 4 | 16 | 31 | 0 | 11 | 0 | 0 |
| test/_launch_snapshot.py | test | tracked | 138 | 96 | 1 | 18 | 23 | 0 | 6 | 0 | 1 |
| franka_experiments/utils/stamped_nominal.py | source | tracked | 131 | 55 | 4 | 49 | 23 | 2 | 1 | 4 | 0 |
| test/test_cbf_row_l1_slack.py | test | tracked | 129 | 86 | 2 | 20 | 21 | 0 | 8 | 0 | 0 |
| test/test_vobs_in_hdot.py | test | tracked | 127 | 91 | 5 | 4 | 27 | 0 | 11 | 0 | 0 |
| test/test_link_distance_track_fields.py | test | tracked | 125 | 69 | 3 | 22 | 31 | 0 | 10 | 0 | 0 |
| scripts/approach_envelope.py | script | tracked | 124 | 93 | 2 | 15 | 14 | 0 | 3 | 0 | 0 |
| scripts/plot_rl_timing.py | script | tracked | 123 | 83 | 2 | 12 | 26 | 0 | 4 | 0 | 0 |
| test/test_range_noise_calibration.py | test | tracked | 123 | 74 | 2 | 15 | 32 | 1 | 11 | 1 | 0 |
| test/test_compare_range_noise.py | test | tracked | 121 | 68 | 2 | 30 | 21 | 1 | 6 | 0 | 0 |
| test/test_iso_pfl_ceiling.py | test | tracked | 119 | 55 | 3 | 30 | 31 | 0 | 10 | 0 | 2 |
| test/test_torque_stack_external_plant_off_identical.py | test | tracked | 117 | 66 | 3 | 21 | 27 | 0 | 10 | 0 | 0 |
| franka_experiments/utils/sc_tick_refresh.py | source | tracked | 116 | 67 | 5 | 25 | 19 | 2 | 1 | 5 | 0 |
| franka_experiments/utils/cbf_qp.py | source | tracked | 114 | 80 | 15 | 1 | 18 | 1 | 0 | 2 | 0 |
| test/test_obstacle_scene_guard.py | test | tracked | 111 | 58 | 0 | 27 | 26 | 0 | 10 | 0 | 0 |
| test/smoke_cbf_construct.py | test | tracked | 110 | 96 | 5 | 1 | 8 | 6 | 1 | 20 | 0 |
| test/test_control_point_derivatives.py | test | tracked | 109 | 92 | 0 | 1 | 16 | 0 | 7 | 0 | 0 |
| test/_zone_fade_node_probe.py | test | tracked | 108 | 86 | 1 | 7 | 14 | 1 | 1 | 4 | 0 |
| test/launch/test_torque_fake.launch.py | test | tracked | 108 | 61 | 1 | 30 | 16 | 0 | 1 | 0 | 0 |
| test/test_ballistic_prediction.py | test | tracked | 108 | 78 | 1 | 6 | 23 | 0 | 9 | 0 | 0 |
| franka_experiments/nodes/image_rectifier_node.py | source | tracked | 107 | 74 | 5 | 11 | 17 | 1 | 1 | 3 | 0 |
| test/test_brake_slew_limited.py | test | tracked | 100 | 55 | 0 | 26 | 19 | 0 | 7 | 0 | 0 |
| test/launch/test_velocity_fake.launch.py | test | tracked | 99 | 58 | 2 | 24 | 15 | 0 | 1 | 0 | 0 |
| test/test_cp_label_agreement.py | test | tracked | 99 | 51 | 0 | 27 | 21 | 1 | 6 | 1 | 0 |
| test/test_phase_governor_staging.py | test | tracked | 97 | 38 | 2 | 36 | 21 | 0 | 6 | 0 | 0 |
| franka_experiments/utils/simulation_imports.py | source | tracked | 96 | 66 | 2 | 12 | 16 | 0 | 1 | 0 | 0 |
| test/test_stage5_velocity_horizon.py | test | tracked | 89 | 64 | 1 | 7 | 17 | 0 | 7 | 0 | 0 |
| franka_experiments/utils/math_utils.py | source | tracked | 87 | 42 | 2 | 21 | 22 | 0 | 7 | 0 | 0 |
| test/test_cbf_fast_track.py | test | tracked | 81 | 40 | 4 | 15 | 22 | 0 | 8 | 0 | 0 |
| test/test_cbf_velocity_standoff.py | test | tracked | 81 | 53 | 4 | 3 | 21 | 0 | 9 | 0 | 0 |
| scripts/gen_zero_gain_controllers_yaml.py | script | tracked | 79 | 37 | 1 | 29 | 12 | 0 | 1 | 0 | 0 |
| test/launch/test_rl_fake.launch.py | test | tracked | 78 | 34 | 1 | 29 | 14 | 0 | 1 | 0 | 0 |
| test/test_safety_failure_policy.py | test | tracked | 78 | 65 | 0 | 1 | 12 | 1 | 4 | 2 | 0 |
| test/test_stage5x_stamped_check.py | test | tracked | 74 | 45 | 1 | 5 | 23 | 2 | 6 | 4 | 0 |
| scripts/check_control_derivatives.py | script | tracked | 73 | 58 | 1 | 5 | 9 | 0 | 1 | 0 | 1 |
| scripts/throw_actuation.py | script | tracked | 71 | 62 | 4 | 4 | 1 | 0 | 0 | 0 | 1 |
| test/test_track_eviction.py | test | tracked | 70 | 43 | 2 | 9 | 16 | 0 | 6 | 0 | 0 |
| setup.py | packaging | tracked | 69 | 56 | 11 | 0 | 2 | 0 | 0 | 0 | 0 |
| test/test_accel_box_decoupling.py | test | tracked | 67 | 43 | 1 | 7 | 16 | 0 | 6 | 0 | 0 |
| franka_experiments/utils/cbf_diagnostics.py | source | tracked | 65 | 33 | 12 | 14 | 6 | 0 | 1 | 0 | 0 |
| test/test_experiment_logger_truth_off_identical.py | test | tracked | 64 | 40 | 3 | 7 | 14 | 0 | 5 | 0 | 0 |
| test/test_go_around.py | test | tracked | 64 | 46 | 0 | 2 | 16 | 0 | 7 | 0 | 0 |
| test/test_stage5_nominal_pairing.py | test | tracked | 63 | 43 | 0 | 5 | 15 | 1 | 5 | 1 | 0 |
| test/test_shipped_smoothness_config.py | test | tracked | 54 | 30 | 4 | 5 | 15 | 0 | 6 | 0 | 0 |
| franka_experiments/utils/compute_opts.py | source | tracked | 47 | 15 | 0 | 26 | 6 | 0 | 1 | 0 | 0 |
| franka_experiments/utils/cbf_utils.py | source | tracked | 46 | 21 | 4 | 11 | 10 | 0 | 1 | 0 | 0 |
| scripts/throw_clearance.py | script | tracked | 46 | 41 | 0 | 4 | 1 | 0 | 1 | 0 | 0 |
| scripts/throw_lead.py | script | tracked | 46 | 32 | 1 | 5 | 8 | 0 | 1 | 0 | 0 |
| franka_experiments/utils/node_utils.py | source | tracked | 42 | 14 | 8 | 7 | 13 | 0 | 0 | 0 | 0 |
| test/test_retreat_excess_speed.py | test | tracked | 42 | 26 | 1 | 4 | 11 | 0 | 4 | 0 | 0 |
| test/test_cbf_link_speed_relative.py | test | tracked | 39 | 22 | 1 | 5 | 11 | 0 | 4 | 0 | 0 |
| scripts/pass_plot.py | script | tracked | 38 | 32 | 1 | 3 | 2 | 0 | 0 | 0 | 0 |
| franka_experiments/utils/run_metadata.py | source | tracked | 36 | 29 | 0 | 1 | 6 | 0 | 1 | 0 | 1 |
| test/test_run_metadata.py | test | tracked | 30 | 25 | 0 | 1 | 4 | 0 | 1 | 0 | 0 |
| test/test_directional_fade.py | test | tracked | 28 | 18 | 0 | 0 | 10 | 0 | 4 | 0 | 0 |
| franka_experiments/utils/constants.py | source | tracked | 18 | 11 | 0 | 1 | 6 | 0 | 0 | 0 | 0 |
| franka_experiments/utils/camera_yaml.py | source | tracked | 17 | 3 | 3 | 7 | 4 | 0 | 0 | 0 | 0 |
| franka_experiments/utils/cbf_kinematics.py | source | tracked | 9 | 1 | 1 | 4 | 3 | 0 | 0 | 0 | 0 |
| franka_experiments/utils/__init__.py | source | tracked | 6 | 0 | 0 | 5 | 1 | 0 | 0 | 0 | 0 |
| franka_experiments/__init__.py | source | tracked | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 0 |
| franka_experiments/nodes/__init__.py | source | tracked | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 0 |

### B. Top 40 functions/methods by length (package source only)
| symbol | file:line | len | cc |
|---|---|---:|---:|
| ConstraintBuilder.build | utils/cbf_state_rows.py:2584 | 1500 | 215 |
| PentagonQddotCommander.__init__ | nodes/pentagon_qddot_commander.py:86 | 649 | 22 |
| CBFSafetyFilter._qp_tick | nodes/cbf_safety_filter.py:1326 | 616 | 132 |
| CBFSafetyFilter.__init__ | nodes/cbf_safety_filter.py:155 | 609 | 61 |
| RealTimeDistance.__init__ | nodes/real_time_distance.py:96 | 433 | 30 |
| PentagonQddotCommander._tick | nodes/pentagon_qddot_commander.py:840 | 369 | 50 |
| DistanceEngine.compute | utils/distance_engine.py:315 | 338 | 33 |
| format_cbf_diag | utils/logging_utils.py:211 | 302 | 24 |
| HandEyeCalibrationNode._auto_timer_cb | nodes/handeye_calibration_node.py:975 | 293 | 40 |
| RLPolicyCommander.__init__ | nodes/rl_policy_commander.py:108 | 279 | 32 |
| RealTimeDistance._process_depth_impl | nodes/real_time_distance.py:757 | 253 | 41 |
| HandEyeCalibrationNode._solve_and_save | nodes/handeye_calibration_node.py:1735 | 226 | 24 |
| ExperimentLogger.__init__ | nodes/experiment_logger.py:108 | 214 | 12 |
| HandEyeCalibrationNode.__init__ | nodes/handeye_calibration_node.py:341 | 213 | 11 |
| build_cp_messages | utils/perception_msgs.py:93 | 205 | 26 |
| PentagonTorqueCommander._timer_cb | nodes/pentagon_torque_commander.py:289 | 200 | 23 |
| HandEyeCalibrationNode._init_velocity_auto_motion | nodes/handeye_calibration_node.py:774 | 196 | 11 |
| ConstraintBuilder.__init__ | utils/cbf_state_rows.py:2362 | 189 | 7 |
| PentagonTorqueCommander.__init__ | nodes/pentagon_torque_commander.py:60 | 185 | 12 |
| CapsuleOverlayNode._image_cb | nodes/capsule_overlay_node.py:253 | 178 | 29 |
| EERandomWaypointsVelocityCommander._timer_cb | nodes/ee_random_waypoints_velocity_commander.py:304 | 174 | 25 |
| tangential_bias | utils/cbf_qp_assembly.py:340 | 161 | 16 |
| EECircleVelocityCommander._timer_cb | nodes/ee_circle_velocity_commander.py:302 | 160 | 23 |
| EERandomWaypointsVelocityCommander.__init__ | nodes/ee_random_waypoints_velocity_commander.py:75 | 157 | 10 |
| MaskBuilder.rebuild | utils/mask_builder.py:139 | 157 | 16 |
| CBFSafetyFilter._solve | nodes/cbf_safety_filter.py:2128 | 155 | 22 |
| CbfVelocityFilter._control_loop | nodes/cbf_velocity_filter.py:457 | 153 | 23 |
| selfcheck_run | utils/ros.py:93 | 153 | 37 |
| EECircleVelocityCommander.__init__ | nodes/ee_circle_velocity_commander.py:102 | 152 | 11 |
| HandEyeEyeInHandNode._tick | nodes/handeye_eye_in_hand_node.py:470 | 150 | 34 |
| RowSlackQP.solve | utils/cbf_qp_rows.py:315 | 150 | 47 |
| CbfVelocityFilter.__init__ | nodes/cbf_velocity_filter.py:61 | 148 | 11 |
| EEPentagonVelocityCommander.__init__ | nodes/ee_pentagon_velocity_commander.py:70 | 146 | 10 |
| RLPolicyCommander._tick | nodes/rl_policy_commander.py:491 | 140 | 22 |
| PentagonTrajectory.__init__ | utils/trajectory.py:74 | 140 | 19 |
| DistanceEngine.__init__ | utils/distance_engine.py:176 | 138 | 5 |
| ConstraintBuilder._obstacle_speed | utils/cbf_state_rows.py:4481 | 137 | 13 |
| CBFSafetyFilter._publish_status | nodes/cbf_safety_filter.py:2825 | 136 | 23 |
| cluster_obstacles | utils/obstacle_clusters.py:242 | 135 | 14 |
| hard_accel_box | utils/cbf_hard_limits.py:129 | 131 | 8 |

### B. Top 40 functions/methods by cyclomatic complexity (package source only)
| symbol | file:line | len | cc |
|---|---|---:|---:|
| ConstraintBuilder.build | utils/cbf_state_rows.py:2584 | 1500 | 215 |
| CBFSafetyFilter._qp_tick | nodes/cbf_safety_filter.py:1326 | 616 | 132 |
| CBFSafetyFilter.__init__ | nodes/cbf_safety_filter.py:155 | 609 | 61 |
| PentagonQddotCommander._tick | nodes/pentagon_qddot_commander.py:840 | 369 | 50 |
| RowSlackQP.solve | utils/cbf_qp_rows.py:315 | 150 | 47 |
| RealTimeDistance._process_depth_impl | nodes/real_time_distance.py:757 | 253 | 41 |
| HandEyeCalibrationNode._auto_timer_cb | nodes/handeye_calibration_node.py:975 | 293 | 40 |
| selfcheck_run | utils/ros.py:93 | 153 | 37 |
| HandEyeEyeInHandNode._tick | nodes/handeye_eye_in_hand_node.py:470 | 150 | 34 |
| DistanceEngine.compute | utils/distance_engine.py:315 | 338 | 33 |
| RLPolicyCommander.__init__ | nodes/rl_policy_commander.py:108 | 279 | 32 |
| RealTimeDistance.__init__ | nodes/real_time_distance.py:96 | 433 | 30 |
| CapsuleOverlayNode._image_cb | nodes/capsule_overlay_node.py:253 | 178 | 29 |
| add_predicted_hits | utils/ballistic_prediction.py:122 | 81 | 29 |
| ShadowRowBuilder.build | utils/cbf_state_rows.py:1481 | 107 | 28 |
| tppc_step_v2 | utils/tppc.py:437 | 81 | 27 |
| draw_overlay | utils/visualization.py:49 | 80 | 27 |
| go_around_step | utils/go_around.py:86 | 75 | 26 |
| build_cp_messages | utils/perception_msgs.py:93 | 205 | 26 |
| EERandomWaypointsVelocityCommander._timer_cb | nodes/ee_random_waypoints_velocity_commander.py:304 | 174 | 25 |
| ISOEvidenceLogger._tick | nodes/iso_evidence_logger.py:373 | 83 | 25 |
| HandEyeCalibrationNode._solve_and_save | nodes/handeye_calibration_node.py:1735 | 226 | 24 |
| format_cbf_diag | utils/logging_utils.py:211 | 302 | 24 |
| CBFSafetyFilter._publish_status | nodes/cbf_safety_filter.py:2825 | 136 | 23 |
| CbfVelocityFilter._control_loop | nodes/cbf_velocity_filter.py:457 | 153 | 23 |
| EECircleVelocityCommander._timer_cb | nodes/ee_circle_velocity_commander.py:302 | 160 | 23 |
| PentagonTorqueCommander._timer_cb | nodes/pentagon_torque_commander.py:289 | 200 | 23 |
| CBFSafetyFilter._solve | nodes/cbf_safety_filter.py:2128 | 155 | 22 |
| PentagonQddotCommander.__init__ | nodes/pentagon_qddot_commander.py:86 | 649 | 22 |
| RLPolicyCommander._tick | nodes/rl_policy_commander.py:491 | 140 | 22 |
| ISOSafetyMonitor._tick | nodes/iso_safety_monitor.py:215 | 59 | 21 |
| ISOEvidenceLogger._evaluate | nodes/iso_evidence_logger.py:457 | 85 | 19 |
| DistanceEngine._lpf_pass | utils/distance_engine.py:806 | 107 | 19 |
| tppc_step | utils/tppc.py:133 | 53 | 19 |
| PentagonTrajectory.__init__ | utils/trajectory.py:74 | 140 | 19 |
| EEPentagonVelocityCommander._timer_cb | nodes/ee_pentagon_velocity_commander.py:232 | 118 | 18 |
| lateral_direction | utils/evasion_direction.py:117 | 74 | 18 |
| CBFSafetyFilter._solve_rows | nodes/cbf_safety_filter.py:2474 | 71 | 17 |
| ExperimentLogger.sample | nodes/experiment_logger.py:736 | 112 | 17 |
| build_capsule_pairs | utils/self_collision.py:136 | 40 | 17 |

### B. Top 25 classes by length (package source only)
| class | file:line | len | methods |
|---|---|---:|---:|
| CBFSafetyFilter | nodes/cbf_safety_filter.py:149 | 2815 | 41 |
| ConstraintBuilder | utils/cbf_state_rows.py:2346 | 2277 | 13 |
| HandEyeCalibrationNode | nodes/handeye_calibration_node.py:333 | 2216 | 30 |
| PentagonQddotCommander | nodes/pentagon_qddot_commander.py:84 | 1671 | 20 |
| RealTimeDistance | nodes/real_time_distance.py:94 | 1149 | 19 |
| ExperimentLogger | nodes/experiment_logger.py:107 | 1001 | 35 |
| HandEyeEyeInHandNode | nodes/handeye_eye_in_hand_node.py:122 | 833 | 31 |
| DistanceEngine | utils/distance_engine.py:173 | 825 | 15 |
| CapsuleOverlayNode | nodes/capsule_overlay_node.py:75 | 699 | 13 |
| RLPolicyCommander | nodes/rl_policy_commander.py:106 | 640 | 13 |
| CbfVelocityFilter | nodes/cbf_velocity_filter.py:60 | 550 | 9 |
| ISOEvidenceLogger | nodes/iso_evidence_logger.py:136 | 453 | 17 |
| PentagonTorqueCommander | nodes/pentagon_torque_commander.py:57 | 432 | 4 |
| EERandomWaypointsVelocityCommander | nodes/ee_random_waypoints_velocity_commander.py:72 | 425 | 7 |
| OSCBFFilterNode | nodes/cbf_OSCBF_filter.py:539 | 415 | 13 |
| TrackManager | utils/obstacle_tracker.py:682 | 367 | 11 |
| EECircleVelocityCommander | nodes/ee_circle_velocity_commander.py:96 | 366 | 4 |
| SelfCollisionRowBuilder | utils/cbf_state_rows.py:1042 | 350 | 12 |
| TrajectoryOverlayNode | nodes/trajectory_overlay_node.py:107 | 330 | 15 |
| DistanceVisualization | nodes/distance_visualization_node.py:71 | 317 | 9 |
| IMMTrack | utils/obstacle_tracker.py:325 | 310 | 16 |
| EEPentagonVelocityCommander | nodes/ee_pentagon_velocity_commander.py:67 | 283 | 3 |
| QddotToTorqueNode | nodes/qddot_to_torque.py:89 | 274 | 6 |
| ISOSafetyMonitor | nodes/iso_safety_monitor.py:124 | 273 | 9 |
| PentagonTrajectory | utils/trajectory.py:47 | 273 | 3 |

### B. Complexity distribution (package source, 1051 functions/methods)
| cc band | count |  | length band | count |
|---|---:|---|---|---:|
| 0-5 | 783 | | 0-20 | 632 |
| 6-10 | 160 | | 21-50 | 252 |
| 11-20 | 77 | | 51-100 | 103 |
| 21-40 | 25 | | 101-200 | 49 |
| >40 | 6 | | >200 | 15 |

### B. Complexity distribution (scripts, 240 functions/methods)
| cc band | count |  | length band | count |
|---|---:|---|---|---:|
| 0-5 | 158 | | 0-20 | 142 |
| 6-10 | 40 | | 21-50 | 64 |
| 11-20 | 28 | | 51-100 | 20 |
| 21-40 | 11 | | 101-200 | 13 |
| >40 | 3 | | >200 | 1 |

### B. Complexity distribution (tests, 1973 functions/methods)
| cc band | count |  | length band | count |
|---|---:|---|---|---:|
| 0-5 | 1712 | | 0-20 | 1850 |
| 6-10 | 236 | | 21-50 | 115 |
| 11-20 | 25 | | 51-100 | 7 |
| 21-40 | 0 | | 101-200 | 1 |
| >40 | 0 | | >200 | 0 |

### B. Intra-package import graph (module -> imported franka_experiments modules)
| module | fan-out | fan-in | imports |
|---|---:|---:|---|
| franka_experiments | 0 | 0 |  |
| franka_experiments.nodes | 0 | 0 |  |
| franka_experiments.nodes.capsule_overlay_node | 5 | 0 | camera_yaml, constants, kinematics, logging_utils, simulation_imports |
| franka_experiments.nodes.cbf_OSCBF_filter | 4 | 0 | cbf_kinematics, constants, kinematics, logging_utils |
| franka_experiments.nodes.cbf_safety_filter | 20 | 17 | cbf_diagnostics, cbf_hard_limits, cbf_qp_assembly, cbf_qp_rows, cbf_state_rows, cbf_zones, compute_opts, config, go_around, kinematics, livelock, logging_utils, perception_msgs, qddot_to_torque, rate_scaling, sc_tick_refresh, stamped_nominal, state_governor, tppc, wei_circulation |
| franka_experiments.nodes.cbf_velocity_filter | 2 | 0 | cbf_utils, ros_setup |
| franka_experiments.nodes.distance_visualization_node | 4 | 0 | distance_utils, mask_builder, tf_manager, visualization |
| franka_experiments.nodes.ee_circle_velocity_commander | 5 | 0 | constants, kinematics, logging_utils, math_utils, ros |
| franka_experiments.nodes.ee_pentagon_velocity_commander | 6 | 0 | constants, kinematics, logging_utils, math_utils, ros, trajectory |
| franka_experiments.nodes.ee_random_waypoints_velocity_commander | 6 | 0 | constants, kinematics, logging_utils, math_utils, ros, trajectory |
| franka_experiments.nodes.experiment_logger | 7 | 4 | cbf_utils, config, kinematics, math_utils, node_runtime, params, perception_msgs |
| franka_experiments.nodes.frame_grabber | 1 | 0 | ros |
| franka_experiments.nodes.handeye_calibration_node | 6 | 0 | constants, kinematics, logging_utils, math_utils, ros, trajectory |
| franka_experiments.nodes.handeye_eye_in_hand_node | 6 | 0 | constants, handeye_solver, kinematics, logging_utils, math_utils, node_runtime |
| franka_experiments.nodes.image_rectifier_node | 0 | 0 |  |
| franka_experiments.nodes.iso_evidence_logger | 6 | 0 | cbf_state_rows, config, iso_ssm, kinematics, params, perception_msgs |
| franka_experiments.nodes.iso_safety_monitor | 5 | 1 | cbf_state_rows, config, iso_ssm, kinematics, perception_msgs |
| franka_experiments.nodes.pentagon_qddot_commander | 10 | 1 | cbf_utils, config, constants, kinematics, logging_utils, node_runtime, singularity_recovery, stamped_nominal, timing_law, trajectory |
| franka_experiments.nodes.pentagon_torque_commander | 6 | 0 | constants, kinematics, logging_utils, math_utils, ros, trajectory |
| franka_experiments.nodes.qddot_to_torque | 6 | 3 | cbf_utils, config, constants, kinematics, node_runtime, params |
| franka_experiments.nodes.real_time_distance | 14 | 4 | ballistic_prediction, calibration_check, distance_engine, distance_utils, logging_utils, mask_builder, obstacle_sim, obstacle_track_pipeline, params, perception_msgs, rate_scaling, self_detection, tf_manager, visualization |
| franka_experiments.nodes.rl_policy_commander | 6 | 1 | cbf_utils, constants, kinematics, logging_utils, rl_policy, ros |
| franka_experiments.nodes.tag_overlay_node | 0 | 0 |  |
| franka_experiments.nodes.trajectory_overlay_node | 6 | 0 | cbf_utils, config, node_runtime, params, trajectory_overlay, trajectory_trace |
| franka_experiments.nodes.trajectory_visualization_node | 4 | 0 | cbf_utils, node_runtime, params, trajectory_trace |
| franka_experiments.utils | 0 | 0 |  |
| franka_experiments.utils.avoidance | 0 | 1 |  |
| franka_experiments.utils.avoidance_math | 1 | 1 | math_utils |
| franka_experiments.utils.ballistic_prediction | 1 | 2 | distance_engine |
| franka_experiments.utils.calibration_check | 0 | 3 |  |
| franka_experiments.utils.camera_yaml | 1 | 1 | config |
| franka_experiments.utils.cbf_constraints | 1 | 0 | cbf_kinematics |
| franka_experiments.utils.cbf_diagnostics | 0 | 4 |  |
| franka_experiments.utils.cbf_evasion | 0 | 2 |  |
| franka_experiments.utils.cbf_hard_limits | 0 | 18 |  |
| franka_experiments.utils.cbf_kinematics | 1 | 2 | kinematics |
| franka_experiments.utils.cbf_qp | 0 | 0 |  |
| franka_experiments.utils.cbf_qp_assembly | 1 | 24 | cbf_state_rows |
| franka_experiments.utils.cbf_qp_rows | 0 | 3 |  |
| franka_experiments.utils.cbf_singularity | 0 | 2 |  |
| franka_experiments.utils.cbf_state_rows | 10 | 51 | cbf_evasion, cbf_singularity, cbf_zones, compute_opts, evasion_direction, iso_ssm, kinematics, rate_scaling, self_collision, self_shadow |
| franka_experiments.utils.cbf_utils | 2 | 8 | config, math_utils |
| franka_experiments.utils.cbf_zones | 0 | 6 |  |
| franka_experiments.utils.compute_opts | 0 | 3 |  |
| franka_experiments.utils.config | 1 | 27 | params |
| franka_experiments.utils.constants | 0 | 16 |  |
| franka_experiments.utils.distance_engine | 3 | 17 | obstacle_clusters, rate_scaling, self_shadow |
| franka_experiments.utils.distance_utils | 2 | 11 | config, perception_msgs |
| franka_experiments.utils.evasion_direction | 1 | 4 | cbf_state_rows |
| franka_experiments.utils.go_around | 0 | 3 |  |
| franka_experiments.utils.handeye_solver | 0 | 2 |  |
| franka_experiments.utils.iso_ssm | 0 | 7 |  |
| franka_experiments.utils.kinematics | 5 | 36 | config, constants, math_utils, node_runtime, params |
| franka_experiments.utils.launch_support | 1 | 3 | config |
| franka_experiments.utils.livelock | 0 | 3 |  |
| franka_experiments.utils.logging_utils | 2 | 16 | cbf_state_rows, cbf_zones |
| franka_experiments.utils.mask_builder | 0 | 7 |  |
| franka_experiments.utils.math_utils | 0 | 12 |  |
| franka_experiments.utils.node_runtime | 2 | 8 | config, constants |
| franka_experiments.utils.node_utils | 2 | 0 | logging_utils, perception_msgs |
| franka_experiments.utils.obstacle_clusters | 0 | 5 |  |
| franka_experiments.utils.obstacle_sim | 0 | 4 |  |
| franka_experiments.utils.obstacle_track_pipeline | 2 | 8 | obstacle_clusters, obstacle_tracker |
| franka_experiments.utils.obstacle_tracker | 0 | 9 |  |
| franka_experiments.utils.params | 0 | 10 |  |
| franka_experiments.utils.perception_msgs | 2 | 16 | distance_engine, obstacle_track_pipeline |
| franka_experiments.utils.rate_scaling | 0 | 6 |  |
| franka_experiments.utils.rl_policy | 1 | 3 | constants |
| franka_experiments.utils.ros | 8 | 12 | config, constants, kinematics, launch_support, logging_utils, math_utils, node_runtime, trajectory |
| franka_experiments.utils.ros_setup | 1 | 1 | avoidance_math |
| franka_experiments.utils.rtd_debug | 0 | 0 |  |
| franka_experiments.utils.run_metadata | 0 | 1 |  |
| franka_experiments.utils.sc_tick_refresh | 1 | 3 | kinematics |
| franka_experiments.utils.self_collision | 0 | 6 |  |
| franka_experiments.utils.self_detection | 0 | 4 |  |
| franka_experiments.utils.self_shadow | 1 | 5 | obstacle_clusters |
| franka_experiments.utils.simulation_imports | 0 | 1 |  |
| franka_experiments.utils.singularity_recovery | 0 | 2 |  |
| franka_experiments.utils.stamped_nominal | 0 | 4 |  |
| franka_experiments.utils.state_governor | 2 | 5 | cbf_hard_limits, cbf_zones |
| franka_experiments.utils.static_scene | 0 | 2 |  |
| franka_experiments.utils.surface_velocity | 0 | 1 |  |
| franka_experiments.utils.tf_manager | 1 | 8 | distance_utils |
| franka_experiments.utils.timing_law | 0 | 2 |  |
| franka_experiments.utils.tppc | 2 | 2 | cbf_qp_assembly, go_around |
| franka_experiments.utils.trajectory | 1 | 7 | math_utils |
| franka_experiments.utils.trajectory_overlay | 0 | 2 |  |
| franka_experiments.utils.trajectory_trace | 0 | 3 |  |
| franka_experiments.utils.visualization | 0 | 2 |  |
| franka_experiments.utils.wei_circulation | 2 | 3 | cbf_qp_assembly, cbf_state_rows |

### B. Import cycles (strongly connected components > 1)
- franka_experiments.utils.cbf_state_rows, franka_experiments.utils.evasion_direction

### B. External imports (top-level package -> number of importing package modules)
| package | #modules (src) | #all files |
|---|---:|---:|
| numpy | 75 | 220 |
| __future__ | 79 | 104 |
| os | 21 | 91 |
| pytest | 0 | 74 |
| typing | 61 | 62 |
| sys | 4 | 59 |
| rclpy | 29 | 54 |
| yaml | 12 | 50 |
| time | 26 | 36 |
| types | 3 | 35 |
| math | 18 | 31 |
| sensor_msgs | 19 | 29 |
| pinocchio | 18 | 29 |
| scipy | 10 | 27 |
| std_msgs | 17 | 25 |
| _cbf_builder_harness | 0 | 25 |
| argparse | 0 | 23 |
| franka_msgs | 12 | 22 |
| ament_index_python | 13 | 19 |
| json | 3 | 18 |
| cv2 | 11 | 16 |
| dataclasses | 13 | 15 |
| geometry_msgs | 9 | 15 |
| cv_bridge | 7 | 14 |
| threading | 12 | 14 |
| pathlib | 7 | 14 |
| launch | 1 | 13 |
| glob | 3 | 12 |
| csv | 4 | 11 |
| importlib | 0 | 11 |
| subprocess | 5 | 11 |
| collections | 4 | 10 |
| tempfile | 4 | 10 |
| launch_ros | 0 | 10 |
| rosidl_runtime_py | 0 | 9 |
| datetime | 6 | 9 |
| PIL | 0 | 8 |
| rosbag2_py | 0 | 7 |
| osqp | 3 | 7 |
| tf2_ros | 5 | 7 |
| trimesh | 2 | 7 |
| builtin_interfaces | 0 | 7 |
| re | 0 | 6 |
| matplotlib | 1 | 6 |
| ball_throw_eval | 0 | 6 |
| cairo | 0 | 5 |
| qpsolvers | 3 | 5 |
| visualization_msgs | 3 | 4 |
| compare_vobs | 0 | 4 |
| sqlite3 | 0 | 4 |
| xml | 1 | 3 |
| queue | 3 | 3 |
| apriltag_msgs | 3 | 3 |
| range_noise_calibration | 0 | 3 |
| _launch_snapshot | 0 | 3 |
| copy | 1 | 2 |
| onnxruntime | 1 | 2 |
| traceback | 1 | 2 |
| hashlib | 1 | 2 |
| bisect | 2 | 2 |
| inspect | 0 | 2 |
| ast | 0 | 2 |
| zipfile | 0 | 1 |
| shutil | 0 | 1 |
| gc | 1 | 1 |
| std_srvs | 1 | 1 |
| zlib | 1 | 1 |
| statistics | 1 | 1 |
| py_compile | 1 | 1 |
| rcl_interfaces | 1 | 1 |
| moveit_msgs | 1 | 1 |
| io | 1 | 1 |
| tracemalloc | 1 | 1 |
| faulthandler | 1 | 1 |
| utils | 1 | 1 |
| pandas | 0 | 1 |
| cbf_scenarios | 0 | 1 |
| struct | 0 | 1 |
| realsense2_camera_msgs | 0 | 1 |
| smoothness_report | 0 | 1 |
| psutil | 0 | 1 |
| ball_closed_loop | 0 | 1 |
| setuptools | 0 | 1 |
| functools | 0 | 1 |
| compare_range_noise | 0 | 1 |
| test_iso_status_contract | 0 | 1 |

### B. ROS API call counts per file
| file | ActionClient | ActionServer | c_client | c_guard_condition | c_publisher | c_service | c_subscription | c_timer | c_wall_timer | declare_parameter | declare_parameters | get_parameter | get_parameter_or |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| franka_experiments/nodes/capsule_overlay_node.py | 0 | 0 | 0 | 0 | 1 | 0 | 2 | 0 | 0 | 3 | 0 | 3 | 0 |
| franka_experiments/nodes/cbf_OSCBF_filter.py | 0 | 0 | 0 | 0 | 1 | 0 | 3 | 1 | 0 | 0 | 0 | 1 | 0 |
| franka_experiments/nodes/cbf_safety_filter.py | 0 | 0 | 0 | 0 | 6 | 0 | 6 | 3 | 0 | 1 | 0 | 0 | 0 |
| franka_experiments/nodes/cbf_velocity_filter.py | 0 | 0 | 0 | 0 | 1 | 0 | 3 | 1 | 0 | 1 | 0 | 1 | 0 |
| franka_experiments/nodes/distance_visualization_node.py | 0 | 0 | 0 | 0 | 1 | 0 | 3 | 0 | 0 | 3 | 0 | 3 | 0 |
| franka_experiments/nodes/ee_circle_velocity_commander.py | 0 | 0 | 0 | 0 | 1 | 0 | 0 | 1 | 0 | 17 | 0 | 15 | 0 |
| franka_experiments/nodes/ee_pentagon_velocity_commander.py | 0 | 0 | 0 | 0 | 1 | 0 | 0 | 1 | 0 | 17 | 0 | 15 | 0 |
| franka_experiments/nodes/ee_random_waypoints_velocity_commander.py | 0 | 0 | 0 | 0 | 1 | 0 | 0 | 1 | 0 | 17 | 0 | 15 | 0 |
| franka_experiments/nodes/experiment_logger.py | 0 | 0 | 0 | 0 | 0 | 0 | 9 | 1 | 0 | 17 | 0 | 22 | 0 |
| franka_experiments/nodes/frame_grabber.py | 0 | 0 | 0 | 0 | 0 | 0 | 2 | 1 | 0 | 6 | 0 | 6 | 0 |
| franka_experiments/nodes/handeye_calibration_node.py | 0 | 0 | 0 | 0 | 1 | 0 | 1 | 1 | 0 | 52 | 0 | 52 | 0 |
| franka_experiments/nodes/handeye_eye_in_hand_node.py | 0 | 0 | 0 | 0 | 1 | 0 | 1 | 1 | 0 | 0 | 0 | 1 | 0 |
| franka_experiments/nodes/image_rectifier_node.py | 0 | 0 | 0 | 0 | 2 | 0 | 2 | 0 | 0 | 0 | 0 | 0 | 0 |
| franka_experiments/nodes/iso_evidence_logger.py | 0 | 0 | 0 | 0 | 0 | 0 | 3 | 1 | 0 | 0 | 0 | 0 | 0 |
| franka_experiments/nodes/iso_safety_monitor.py | 0 | 0 | 0 | 0 | 1 | 1 | 3 | 1 | 0 | 1 | 0 | 0 | 0 |
| franka_experiments/nodes/pentagon_qddot_commander.py | 0 | 0 | 0 | 0 | 6 | 0 | 4 | 1 | 0 | 76 | 0 | 68 | 0 |
| franka_experiments/nodes/pentagon_torque_commander.py | 0 | 0 | 0 | 0 | 1 | 0 | 1 | 1 | 0 | 18 | 0 | 18 | 0 |
| franka_experiments/nodes/qddot_to_torque.py | 0 | 0 | 0 | 0 | 2 | 0 | 2 | 0 | 0 | 1 | 0 | 1 | 0 |
| franka_experiments/nodes/real_time_distance.py | 0 | 0 | 0 | 0 | 4 | 0 | 2 | 1 | 0 | 2 | 0 | 0 | 0 |
| franka_experiments/nodes/rl_policy_commander.py | 0 | 0 | 0 | 0 | 2 | 0 | 4 | 1 | 0 | 25 | 0 | 3 | 0 |
| franka_experiments/nodes/tag_overlay_node.py | 0 | 0 | 0 | 0 | 1 | 0 | 3 | 0 | 0 | 6 | 0 | 1 | 0 |
| franka_experiments/nodes/trajectory_overlay_node.py | 0 | 0 | 0 | 0 | 1 | 0 | 4 | 1 | 0 | 0 | 0 | 0 | 0 |
| franka_experiments/nodes/trajectory_visualization_node.py | 0 | 0 | 0 | 0 | 1 | 0 | 2 | 1 | 0 | 0 | 0 | 0 | 0 |
| franka_experiments/utils/kinematics.py | 0 | 0 | 0 | 0 | 0 | 0 | 2 | 1 | 0 | 0 | 0 | 0 | 0 |
| franka_experiments/utils/node_runtime.py | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 2 | 0 |
| franka_experiments/utils/params.py | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 5 | 0 | 5 | 0 |
| franka_experiments/utils/ros_setup.py | 0 | 0 | 1 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 0 |
| scripts/cbf_phase4_check.py | 0 | 0 | 0 | 0 | 0 | 0 | 2 | 0 | 0 | 0 | 0 | 0 | 0 |
| scripts/iso_constants_measure.py | 0 | 0 | 0 | 0 | 1 | 0 | 4 | 0 | 0 | 0 | 0 | 0 | 0 |
| scripts/iso_preflight_check.py | 0 | 0 | 0 | 0 | 0 | 0 | 1 | 0 | 0 | 0 | 0 | 0 | 0 |
| scripts/latency_budget.py | 0 | 0 | 0 | 0 | 3 | 0 | 5 | 2 | 0 | 0 | 0 | 0 | 0 |
| scripts/pipeline_rate_monitor.py | 0 | 0 | 0 | 0 | 0 | 0 | 1 | 0 | 0 | 0 | 0 | 0 | 0 |
| scripts/range_noise_calibration.py | 0 | 0 | 0 | 0 | 0 | 0 | 2 | 0 | 0 | 0 | 0 | 0 | 0 |
| scripts/watch_obstacle_tracks.py | 0 | 0 | 0 | 0 | 0 | 0 | 1 | 1 | 0 | 4 | 0 | 4 | 0 |
| test/_zone_fade_node_probe.py | 0 | 0 | 0 | 0 | 3 | 0 | 1 | 3 | 0 | 0 | 0 | 0 | 0 |
| test/smoke_cbf_safety_filter.py | 0 | 0 | 0 | 0 | 3 | 0 | 1 | 3 | 0 | 0 | 0 | 0 | 0 |
| test/smoke_rl_policy_commander.py | 0 | 0 | 0 | 0 | 2 | 0 | 2 | 2 | 0 | 0 | 0 | 1 | 0 |
| test/test_run_metadata.py | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 2 | 0 | 0 | 0 |

### B. Commented-out code (heuristic: comment lines that parse as Python statements)
| file | count | lines (first 15) |
|---|---:|---|
| franka_experiments/nodes/pentagon_torque_commander.py | 1 | 418 |
| franka_experiments/utils/trajectory.py | 1 | 430 |
| scripts/compare_vobs.py | 1 | 475 |

