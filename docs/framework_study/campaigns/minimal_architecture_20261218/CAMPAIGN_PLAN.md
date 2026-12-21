# Minimal-architecture campaign: progressive constraint removal (2026-12-18)

Simulation only. One seed (0). Two scenarios. Written before any result of this campaign was seen. Changes made after
results exist go to §9, with their time and reason.

## 1. Starting point: REF (D-8-4; C-116, C-117)

REF is the harness arm `REF` of R10, the same as A0 of the hard-constraint campaign (C-118, C-119):
- TPPC v0;
- measured geometric HOCBF term, `retreat_cap_enabled=false`, no State Governor;
- every HOCBF family **soft**, with the shipped slack weights;
- hard QP box = acceleration box ∩ velocity bounds (flat cap 0.7·q̇_max ∩ 0.7·FR3 firmware envelope) ∩ position
  braking curve, with the shipped repairs (guard, `clip_to_limits`), then the slew box with yield.

Runtime check (R), from E002's live parameter probe:
- `link_speed_rows_enabled`, `joint_limit_rows_enabled`, `singularity_rows_enabled`, `slew_box_enabled` = true;
- `tppc_enabled` = true, `state_governor_enabled` = false, `retreat_cap_enabled` = false;
- d_safe 0.1, `velocity_box_margin` 0.7, `hocbf_geometric_term` measured, `max_qddot_delta` 0.5, `qp_rate_hz` 100.

E001's probe came back empty (it listed nodes before the filter appeared). Its launch arguments are identical to
E002's, and its log carries the same TPPC v0 and geometric-term start-up lines.

## 2. Implementation (experimental, isolated, default = shipped)

Uncommitted, on `experiment/obstacle-aware-reference`. Pre-campaign copies are in `pre_campaign_src/`.
- `nodes/cbf_safety_filter.py`: STEP 4 moved, unchanged, into `_step4_box`, which adds two switches:
  - `minimal_campaign_qp_slew` (default true). False: the QP box is not intersected with the slew box. Only the QP
    box is affected: the brake fallback keeps its slew smoothing (`brake_slew_limited`), `slew_box_enabled` stays
    true, and TPPC is untouched.
  - `minimal_campaign_firmware_envelope` (default true). False: the QP box is rebuilt by the shipped
    `position_velocity_accel_box` with `firmware_envelope=False`. Unchanged: the flat cap 0.7·q̇_max (absolute
    joint velocity limit), the acceleration box, the position braking curve, the guard and `clip_to_limits`. The
    fallback's box is snapshotted before the rebuild, so it keeps the shipped box.
  - Start-up warning when either switch is off. Either switch is refused with `hard_campaign_enabled` or
    `velocity_box_mode` ≠ nominal.
- `config/fr3_control.yaml`, `utils/config.py`: the two keys, defaults true.
- Existing switches, unchanged:
  - `link_speed_rows_enabled=false` removes every `G_SPD` row (obstacle and self-collision terms of the same rows;
    C-114);
  - `joint_limit_rows_enabled=false` removes every `G_QLIM` row (`cbf_state_rows`, joint-limit block).
- Slack columns of removed families stay allocated (QP dimension unchanged on purpose). A column with no row has
  cost ρ·s² and bound s ≥ 0, so its optimum is 0. This is checked at runtime from the per-tick slack log.
- Tests: `test/test_minimal_campaign_box.py` (3 tests).
  - The default `_step4_box` equals the previous inline STEP 4 on 400 random states.
  - `qp_slew` off removes only the slew.
  - The envelope switch removes only the envelope; the flat cap and the braking curve stay, and the fallback keeps
    the envelope.
  - With `test_hard_campaign_box.py`: 9 passed.
  - 45 neighbouring test files: 682 passed, 19 failed. The 19 are in `test_cbf_static_scene.py` and
    `test_cbf_surface_velocity.py` and fail identically on the pre-campaign code: pre-existing, unrelated.
- Downstream protections unchanged: `qddot_to_torque`, the `rt_torque_controller` clamps and fade, and the
  firmware-reflex model.

## 3. Configurations (cumulative)

| config | Slew Rate (QP box) | Link Speed Cap | Velocity Envelope (FR3, position-dependent) | Joint Limits HOCBF |
|---|---|---|---|---|
| E0 = REF | on | on | on | on |
| E1 | off | on | on | on |
| E2 | off | off | on | on |
| E3 | off | off | off | on |
| E4 | off | off | off | off |

Every configuration keeps:
- obstacle, self-collision and singularity HOCBF (soft, REF weights);
- acceleration box;
- flat velocity cap 0.7·q̇_max;
- position braking curve;
- TPPC v0, perception, nominal controller, rates, d_safe 0.10 m;
- fallback (shipped);
- downstream protections.

**E0 reuse.** E0 is not re-simulated. Its rows point at the hard-constraint campaign's E001 (S1) and E002 (M1),
which use the same REF parameters, scenario, seed, duration, harness and rates. Their build differs only by the two
default-true switches here. `_step4_box` with its defaults is pinned to the previous STEP 4 by test, so the REF code
path is the same. Their existing Gazebo renders are reused for the videos.

## 4. Scenarios

| key | scenario | description | T |
|---|---|---|---|
| S1 | `pentagon_on_path` | static ball on the circle (−y point): the path is blocked once per lap | 30 s |
| M1 | `pentagon_lateral_osc` | ball sweeps ±0.6 m along y in the path plane at z 0.62, crossing the circle; peak 0.38 m/s | 30 s |

Seed 0, condition `full`, scene `diag`, RTF 0.3, QP 100 Hz: the harness of the previous campaign, unchanged.

## 5. Metrics

`scripts/hc_metrics.py`, unchanged from the previous campaign (plan §5 there). Ground truth is used for evaluation
only.
- **Tracking:**
  - `cont_rms`: RMS geometric distance to the circle;
  - `on_frac`: share of time within 5 cm;
  - `prog_ratio`: on-path forward progress, counting only samples off the interior, so cutting through the circle
    earns nothing;
  - `coverage`, laps, `rejoin_mean`;
  - `track_rms`: time-dependent error, reported.
- **Safety:** `min_gap`, `t_below`, `max_depth_viol`, `viol_int`, `contacts`, `sc_min`, `qlim_margin`, joint-velocity
  ratio and reflex verdict, `sigma_min`.
- **Circumvention:** obstructing encounters classed as unsafe, stop, retreat, shortcut, circumvention, partial or
  censored, with per-encounter `tan_share`, `enc_prog`, `max_depth`, `skipped_deg`, `rejoin_s`; `unnec_retreat_*`.
  - The classifier and its thresholds are unchanged, for continuity.
  - Because a large inward dip must not pass as circumvention, every circumvention is also reported with its
    `max_depth`. One with `max_depth` > 0.10 m (deeper than d_safe toward the base) is labelled **duck-and-pass**,
    not **clean circumvention**.
  - Each class seen in this campaign is checked on video frames before the selection is written.
- **Diagnostics:**
  - QP full-solve / fallback fractions;
  - per-family row counts and slack maxima (per-tick CSV);
  - joint acceleration and jerk;
  - requested vs executed acceleration, torque saturation;
  - rows, solve time, QP rate;
  - the executed per-tick slew step |Δq̈| against `max_qddot_delta` (shows the slew is really gone in E1–E4).

## 6. Selection rule (fixed before results)

1. **Safety gate**, per scenario (as in the previous campaign):
   - `min_gap` ≥ 0.10 m;
   - 0 contacts;
   - `sc_min` ≥ 0.018 m;
   - `sigma_min` ≥ 0.048;
   - `qlim_margin` ≥ −0.002 rad;
   - no reflex trip;
   - the run completed at the QP rate.
2. **Acceptable** configuration:
   - passes the gate in S1 and M1;
   - mean tracking score T and mean circumvention score C (defined in the previous plan §6) each no lower than E0's
     minus 0.04 (≈ REF's three-seed spread of the composite, 0.037);
   - no visual sign of the failure modes the metrics could miss (stopping, retreat to the base, cutting through);
   - commands physically reasonable: executed acceleration within the downstream clamps, no reflex.
3. **Recommended:** the acceptable configuration with the most removals (E4 > E3 > … > E1). A configuration is
   never chosen only for having fewer constraints, and secondary costs (jerk, solve time) do not exclude it while
   rule 2 holds.
4. If E0 itself fails the gate, the comparison is reported against E0. A configuration that fixes E0's failure
   while passing rule 2 is noted.
5. **Targeted extra experiment, only if needed:**
   - when: E4 is not acceptable but an intermediate configuration is, or a removal causes a specific failure;
   - what: one configuration restoring the single constraint implicated by the failure, in the failing scenario
     only;
   - then the remaining rules above apply to it as well.
   - No factorial.

The report states seed 0 only, no robustness claim, no formal guarantee.

## 7. Execution and resumption

- `scripts/campaign_runner.py`: `init` builds the 10-row matrix and imports E0; `run` executes the pending rows in
  order, saving each result, the manifest, the matrix and `CHECKPOINT.json` after every experiment.
- Resume: the command in `CHECKPOINT.json` (`resume_command`). A `done` row is never rerun.
- Evidence: `~/franka_baseline_evidence/cbf_reactivity/minimal_arch_20261218/`.
- Container root: `/home/user/minimal_arch_20261218`.

## 8. Videos (after all runs)

The rendering pipeline is the previous campaign's: Gazebo state-log playback, fixed camera, nominal path drawn,
clock-pair synchronisation, annotation strip. Videos:
1. E0 | E4 in S1;
2. E0 | E4 in M1;
3. E0 | recommended configuration, if that is not E4;
4. a five-panel E0–E4 comparison per scenario.

Each comes as a full-length video plus a slow-motion clip around the most relevant encounter. The two main
videos are opened in VLC at the end.

## 9. Changes to this plan after it was written

1. **(2026-12-18 16:12, after the first pass.)** P03, P04 and P05 (E1 S1, E1 M1, E2 S1) ran at 46 / 44 / 41 Hz.
   The other cells ran at 98–100 Hz. The OSQP iteration counts were identical to the other cells (p50 25), while
   the wall solve time was 2.5× higher (p50 6 ms vs 2.5–3.2 ms) and the achieved RTF lower (0.292–0.296 vs
   0.298–0.300). The host journal shows display/power-management events and a kernel `pm_runtime_work` CPU-hog
   warning in that window (15:48–15:57), and the power profile is `balanced`. These are harness-invalid runs, not a
   property of the configuration: they are rerun under attempt suffix r1. The attempt-0 cells and metrics are kept
   (`metrics/invalid/`), and the gate item `qp_rate` is unchanged.
2. **(2026-12-18 16:25, after all ten valid cells; rule 5 invoked as written.)** E1 is the only removal that passes
   the gate, and its mean T and C fall below E0 − 0.04. E2, E3 and E4 fail d_safe (E4 S1 with a contact).
   - The first failure appears when the Link Speed Cap is removed (E2 S1).
   - Every violation is on link 5, 6 or 7, where perception over-estimated the clearance (perceived min 0.12–0.16 m
     at the truth minimum). This is the F-8-193 class, and C-114 found the same when the cap was removed from REF.
   - Targeted extra experiment **X1 = E4 with the Link Speed Cap restored**: slew, firmware envelope and Joint
     Limits HOCBF removed, in S1 and M1, as rows P11 and P12.
   - No other extra experiment.

