# TPPC v3: real-robot experimental protocol (Franka Research 3)

Status: **proposal, not executed.** No hardware run was made and no hardware setting was changed in this campaign.
The robot owner approves every phase separately, and the lab's safety officer approves the plan before phase 1.

**Evidence labels:**
- **V**: verified in code or configuration at the analysed revision;
- **R**: recorded in a simulation run;
- **I**: inferred;
- **U**: unverified and must be checked on the rig.

Findings cited as F-8-… are in `docs/framework_study/PROGRESS.md` §4.

## 0. Deployment decision in one paragraph

**The framework is not ready for obstacle experiments on hardware in its simulated research configuration.** Phases
0–1 (dry runs, shadow mode, no obstacle in the workspace) can start once the configuration in §3 is reproduced and
verified. Phases 2 onward are blocked until each blocker of §7 is closed or explicitly accepted by the robot owner.
The most important blockers are:
- (B1) single-camera perception is optimistic on the camera-hidden side of an obstacle. Three of the four simulated
  violations, including one contact, happened with a perceived clearance above d_safe:
  - obstacle self-occlusion, 4.8–9 cm (F-8-235, F-8-241);
  - the self-filter blind shell in front of a link, up to 0.3 m (F-8-240);
  - the engine lacks Flacco's occluded-space rule (F-8-238);
- (B2) the hardware launch cannot enable the task preview, so TPPC would be inert (F-8-239);
- (B3) the Link Speed Cap must stay **on** on hardware, and v3 has never been simulated with the cap on;
- (B4) the safety results rest on one seed per scenario.

## 1. Simulation versus hardware: what differs

| item | simulation (research architecture) | FR3 hardware (shipped defaults) | consequence | label |
|---|---|---|---|---|
| QP rate | pinned 100 Hz (`conditions.yaml` `qp_rate_hz: 100.0`); cells valid only at ≥ 97 Hz | yaml `qp_rate_hz: 300.0` | pin 100 Hz on hardware: every per-tick constant (slew, jerk bound) is defined at 100 Hz | V |
| QP feasibility of the rate | 99.6–99.7 Hz on an idle host (cells AS1–PM1) | Python node; under host load it misses ticks (F-8-52); 300 Hz is not feasible in Python (F-8-105) | measure the rate on the robot PC before phase 2 (acceptance: §5) | V/R |
| depth camera | simulated D455 at 90 Hz (`fr3_cbf_lab_diag.sdf` `update_rate 90`), ideal depth unless `cam_noise` | D455 `848x480x90` (`launch_defaults.yaml`) | same rate; real depth noise, holes and flying pixels are absent in simulation | V/I |
| perception latency | capture age at the filter p50 112 / p95 154 ms in an earlier study (F-8-9); 30–80 ms in V302r1 (`analysis/probe/`) | filter latency model `latency_t_blind: 0.085` s ("measured p95 at 30 fps"); not re-measured at 90 fps | measure the capture → filter age on the rig (U) | V/R/U |
| camera calibration | `camera_extrinsics_diag.yaml` (sim) | `franka_experiments/config/camera_extrinsics.yaml`: the sim file's comment states the camera "has clearly been moved since that file was written" | **recalibrate before phase 1** and verify against a touched point (§3.3) | V |
| field of view and occlusion | one camera; obstacle self-occlusion hides the back side (F-8-235) | same single camera | perceived gap optimistic by up to ≈ 5 cm when the arm approaches from the hidden side | R/D |
| occluded-point handling | none (F-8-238) | none | the same as above | V |
| self-filter blind shell | obstacle pixels within 0.16 m in front of the modelled arm are deleted (F-8-21) | same code | an obstacle closer than 16 cm to the arm surface, inside its silhouette, is invisible | V |
| torque execution | Gazebo effort plugin; executed vs requested acceleration RMS 0.39–0.47 rad/s² (M1) | firmware gravity compensation; `RtTorqueController` has no torque clamp (F-4-7); timing gaps produced joint-6 torque trips in GUI runs (F-8-68) | measure the acceleration tracking error in phase 0 | V/R/U |
| hardware limits | joint limits from the URDF; no firmware reflexes | libfranka / firmware reflexes (collision, joint velocity, torque) | a reflex stops the robot; it counts as an abort (§6) | V/I |
| Link Speed Cap | **off** (research architecture D-8-6) | **on** (`link_speed_rows_enabled: true`) | **stays on for hardware**: removing it in simulation is a research choice, not a safety result | V |
| Retreat Cap, State Governor, go-around | off | on in the yaml (`retreat_cap_enabled`, `state_governor_enabled`, `enable_go_around`, F-8-142) | must be set explicitly (§3); otherwise the hardware run is not the validated configuration | V |
| QP failure | fallback brake q̈ = clip(−3 q̇, state box ∩ slew box); 0 fallbacks in every cell | the same code | verify on hardware with an injected failure in phase 0 (dry, no motion near people) | V/U |
| emergency stop | none needed | external enabling device / emergency stop (hardware) | mandatory at every phase; the operator's hand is on it | — |
| ground truth | `ground_truth_node` (Gazebo poses) | **none** | the metrics of §4 need an independent measurement | V |

## 2. Experimental configurations

Three arms, identical to the simulation study except for the hardware rule on the Link Speed Cap:

| arm | TPPC | activation | everything else |
|---|---|---|---|
| A-HW | off (`tppc_enabled: false`; shadow logging `tppc_study_shadow: true`) | — | as below |
| R-HW | v3 (`tppc_formulation: row`) | `tppc_activation: reactive` | as below |
| P-HW | v3 (`tppc_formulation: row`) | `tppc_activation: predictive` | as below |

**Common to all three arms:**
- d_safe 0.10 m;
- HOCBF families, gains and prices as in the research architecture;
- `hocbf_geometric_term: measured`; obstacle-acceleration term off;
- Retreat Cap, State Governor, go-around, lateral evasion, outrun, livelock escape, PIECE and zone fade off;
- `qp_rate_hz: 100`;
- **Link Speed Cap ON, the shipped hardware rule (B3).**

**Before any hardware obstacle run (essential remaining work, simulation only):** run A and P with the Link Speed
Cap on, on S1 and M1, seed 0: 4 cells. Confirm that v3 still passes the static obstacle and that the cap does not
cancel the circulation. This configuration has no simulation evidence; the earlier cap-on runs used v0 (E0).

## 3. Readiness checklist (all must be ticked before phase 2)

### 3.1 Configuration parity

- [ ] Launch through `torque_control_stack.launch.py` with `cbf_param_overrides` carrying every filter key of §2.
  Record the full set in the run manifest.
- [ ] **The task preview is published** (B2). This needs either a launch argument for the commander's
  `publish_task_preview` or a wrapper launch that sets it. **Code change: needs approval.** Acceptance: topic
  `/NS_1/task_preview` at the commander rate, age < 0.2 s (`tppc_preview_max_age_s`).
- [ ] `ros2 param dump` of `cbf_safety_filter` and the commander on the rig, diffed against a simulation cell's
  `launch_params` (e.g. `PS1`). Every difference must be listed and justified (expected: only the Link Speed Cap and
  hardware-only keys).
- [ ] The filter's start-up log line reports TPPC formulation `row` and the intended activation (R-HW / P-HW).

### 3.2 Timing

- [ ] QP rate ≥ 97 Hz over 60 s of motion without obstacles, with the camera and perception running, on the robot
  PC under the experiment's load. Report the p99 tick gap.
- [ ] Depth capture → filter age p95 measured; compare with `latency_t_blind` (0.085 s). If larger, report it.
  Changing the margin is a separate decision.
- [ ] Executed vs requested joint acceleration RMS on the pentagon task, without obstacles. Simulation reference:
  0.39–0.47 rad/s².

### 3.3 Perception

- [ ] Camera extrinsics recalibrated. Check: touch a marker with the TCP in hand-guiding mode and compare the TCP
  position with the marker position perceived in depth. Error < 1 cm.
- [ ] Static obstacle **ground truth**: place the obstacle, touch three surface points with the TCP (hand guiding,
  robot in gravity compensation) and fit the shape. This gives the truth gap for every logged q offline.
- [ ] **Occlusion test (B1):** robot static; the obstacle placed so that the closest robot point lies on the side
  hidden from the camera. Compare the perceived and truth gaps. The simulation predicts up to ≈ 5 cm of optimism.
- [ ] Self-filter blind shell (F-8-21): move the obstacle slowly toward the arm, robot static, and record at what
  true distance it disappears from perception.

### 3.4 Safety functions

- [ ] Emergency stop and enabling device tested at the start of each session.
- [ ] Workspace limits configured in the robot's safety settings (Desk), independent of this software.
- [ ] Fallback brake verified: a forced QP failure (e.g. a test flag in a dry run, if one exists; otherwise
  skip and report) produces the brake. **No code change without approval.**
- [ ] A reduced-speed mode for the first runs, by scaling the pentagon reference speed. Report the factor.
  It must be the same in all three arms.

## 4. Metrics and data collection

**Record a rosbag per run** with:
- joint states, `/NS_1/qddot_nom`, `/NS_1/qddot_safe`, `/NS_1/cbf_status`;
- the task preview, the distance messages, the depth image (decimated) and TF;
- the filter's study log `tppc_study_log` (per-tick QP, w, c, r, s_c);
- the run manifest with all parameters and the git revision.

**Per run, the same definitions as the simulation report:**

| group | metrics | hardware source of truth |
|---|---|---|
| safety | min gap, time below d_safe, max and integrated violation, contacts | static: touch-fitted obstacle plus forward kinematics (offline); dynamic: an external tracker if available, otherwise perceived distance only, **reported as perceived** |
| task | contour RMS / max, temporal RMS, % within 5 cm, progress, coverage, rejoin time | forward kinematics plus the nominal path |
| passage | side-neutral classes (`passage.py`): passage, passage with large deviation, yield, blocked, unsafe | as above |
| circulation | engaged fraction, v_t vs v_c, s_c, w timing (`activation_analysis.py`) | study log |
| QP | rate, solve time, fallbacks, rows | `cbf_status` |
| command | jerk, executed vs requested acceleration, torque | joint states, torque |

## 5. Progressive protocol

Every phase runs A-HW, R-HW and P-HW in that order and starts at reduced speed. Each arm gets three repetitions,
because the hardware is not bit-deterministic; one seed is not enough.

| phase | obstacle | purpose | acceptance to advance |
|---|---|---|---|
| 0 | none | configuration parity, timing, fallback, acceleration tracking (§3.1, §3.2, §3.4) | all of §3.1–§3.2 ticked; 0 reflexes; 0 fallbacks |
| 1 | none (shadow: TPPC computed, not applied; `tppc_study_shadow`) plus perception checks (§3.3) | the engagement signal on real perception without acting on it | preview age < 0.2 s for ≥ 99 % of ticks; phantom-CP rate (perceived gap < 0.15 m with no obstacle present) reported, and < 1 % of ticks |
| 2 | static, **beside** the path (≥ 0.25 m clear of the nominal path) | the filter does not disturb the task; false engagements | contour RMS within 1 cm of phase 0; no gap below d_safe (truth) |
| 3 | static, **on** the path (box or ball, pose touch-measured) | the main static result: A vs R vs P | **all** repetitions: truth min gap ≥ d_safe, 0 contacts, 0 reflexes; then compare passage and task metrics |
| 4 | dynamic, slow (≤ 0.2 m/s), **mechanically guided**, not hand-held (e.g. a pendulum or rail with a soft ball) | dynamic obstacle with a repeatable trajectory | as phase 3, with the truth from the external tracker if available; otherwise stay at phase 4 with perceived-only safety and a doubled d_safe during exploration (owner's decision) |
| 5 | dynamic, the simulated speed (≈ 0.38 m/s peak) | the M1 counterpart | as phase 4 |

Human-held or human-body obstacles are **out of scope** for this protocol. They need a separate risk assessment
(ISO/TS 15066 is not implemented in this framework).

## 6. Abort criteria (operator presses stop; the run is kept and marked aborted)

- Any truth or perceived gap below d_safe − 0.02 m for longer than 0.1 s, or any contact.
- Any firmware reflex (collision, joint velocity, torque) or controller error.
- QP rate below 90 Hz for longer than 0.5 s, or any QP fallback lasting longer than 0.2 s.
- Task preview missing (age > 0.2 s) for longer than 0.5 s while TPPC is enabled.
- End-effector more than 0.35 m from the nominal path. In simulation the deepest base-side pass was 0.23 m on S1.
- Unexpected motion: the operator's judgement always overrides every criterion.

## 7. Remaining deployment blockers

| id | blocker | evidence | what closes it |
|---|---|---|---|
| B1 | perception optimistic on the camera-hidden side: obstacle self-occlusion (PM1 4.8 cm, PX1 box 8.4–9.4 cm) and the self-filter blind shell (RM1: contact, perceived 0.16–0.30 m at −0.04 m truth) | F-8-235, F-8-238, F-8-240, F-8-241 (R/V) | a perception correction (Flacco's occluded-point rule, F-8-238) or a second camera, then the §3.3 occlusion test. Alternatively the owner accepts a larger d_safe for hardware: a deviation from the research configuration, to be reported. |
| B2 | task preview cannot be enabled on the hardware launch | F-8-239 (V) | a launch argument or wrapper (approved code change), then §3.1 |
| B3 | v3 never simulated with the Link Speed Cap on | — | 4 simulation cells (§2) |
| B4 | one seed per scenario; M1's violation is unexplained in its trajectory difference (F-8-235) | campaign report §7 | repetitions on hardware (§5); further seeds in simulation if the owner asks |
| B5 | the circulation row trades obstacle slack through other control points (F-8-237) | R | accepted as a known limitation (soft rows) or addressed by a proposed correction (report §9); no hardware-specific action |
| B6 | the new scenarios: X1 (box) violated d_safe with both v3 activations (R 4.6 mm with accurate perception, F-8-242; P 41.9 mm through occlusion, F-8-241). M2 (fast ball) was safe for all three | `TPPC_FINAL_RESEARCH_REPORT.md` §10–11 (R) | B1 closed and the twelve cells re-run. RX1's soft-row give-way stays a known limitation of soft rows (B5) |

*Final for this campaign (2026-12-19).*
