# TPPC reference configuration (from 2026-12-16, decision D-8-4, checkpoint C-116)

## 000. Final research method: TPPC v3 (2026-12-19, decision D-8-7, campaign `tppc_final_20261219`)

- **The method:** TPPC v3 is the final research reference. Recipe: the architecture of §00 with
  `tppc_enabled=true` and `tppc_formulation=row`.
- **The activation switch** (opt-in, this campaign): `tppc_activation` = `predictive` (default, the v3 as run
  everywhere before) | `reactive`.
  - `reactive` engages from the current perceived gap d̂ − d_safe instead of the preview's predicted minimum.
  - Everything else is identical, including the tangent.
  - It is implemented only for the in-QP formulations (`row`, `objective`, `row_task`). The filter refuses it for
    v0/v1/v2.
- **The campaign's verdict:**
  - recommend freezing v3 with predictive activation;
  - the pre-registered rules support neither "v3 better than HOCBF-only" nor "predictive better than reactive";
  - not ready for hardware (perception blockers, F-8-240 / F-8-241).
- **Read:** `campaigns/tppc_final_20261219/TPPC_FINAL_EXECUTIVE_SUMMARY.md`.
- **Unchanged:** all shipped and hardware defaults.

## 00. Experimental research architecture `REF_TPPC_NO_LINK_SPEED` (2026-12-18, decision D-8-6)

The user decided, for the TPPC formulation research, to disable the Link Speed Cap: **D-8-5 (§0 below) with exactly
one change**, `link_speed_rows_enabled=false`. Defined and verified in `campaigns/tppc_unified_20261218/`
(CAMPAIGN_PLAN.md §2; per-cell verification in `analysis/verify_cells.json`).

- **Reason:**
  - mathematical simplicity;
  - studying TPPC without a heuristic, direction-blind speed restriction that caps tangential motion.
- **Not a safety claim.** On `pentagon_lateral_osc` seed 0 the no-cap REF went 2.9 mm below d_safe for 0.22 s
  (link_speed_ablation_20261218, L02). That coincided with a 2.3 cm perception optimism; the cap would not have
  emitted a row at that instant. The ablation's pre-set decision rule was "retain temporarily"; the user chose
  otherwise for the research architecture.
- **Recipe** (harness, filter parameters through `R5_FILTER_PARAMS`):
  - filter parameters: `hocbf_geometric_term=measured;retreat_cap_enabled=false;link_speed_rows_enabled=false`;
  - `stage5_set`: `cbf_timing_diag=true;compute_opts=all;cbf_tangential_gain=0.0;tppc_enabled=<per arm>;publish_task_preview=true`;
  - legacy sets off; `state_governor:=false`.
- **TPPC formulation per arm:** `tppc_formulation` = `bias` (v0, default) | `row` (v3) | `objective` (v4) |
  `row_task` (v5). v1 and v2 are selected through `tppc_qp_row` / `tppc_policy`.
- **Unchanged:** the Link Speed Cap implementation, the previous REF (D-8-5, §0) and every shipped / hardware
  default (`link_speed_rows_enabled: true` and `tppc_formulation: 'bias'` in the yaml).

## 0. Frozen (2026-12-18, decision D-8-5)

The user froze this configuration as the definitive reference architecture for the TPPC research, after the
hard-constraint ablation (`campaigns/hard_constraint_ablation_20261216/`) and the progressive constraint removal
(`campaigns/minimal_architecture_20261218/`, where it is E0). **No further constraint removal is investigated.**
Subsequent work changes TPPC only, starting from the TPPC ON vs OFF baseline in
`campaigns/tppc_on_off_20261218/`.

| Constraint family | Form |
|---|---|
| Obstacle avoidance HOCBF | soft (ρ 1000) |
| Self-collision HOCBF | soft (ρ 20000) |
| Joint-limit HOCBF | soft (ρ 200) |
| Singularity HOCBF | soft (ρ 2000) |
| Link Speed Cap | soft (ρ 500) |
| Acceleration bounds | hard |
| Velocity envelope (with the flat cap 0.7·q̇_max) | hard |
| Position braking | hard |
| Slew rate (yields to the state box) | hard |
| Slack bounds | hard |

**Mechanisms:**
- geometric second-order term `measured`;
- obstacle-acceleration term off;
- State Governor, Retreat Cap, PIECE, zone fade, go-around, lateral evasion, outrun and livelock escape off;
- TPPC v0 on;
- d_safe 0.10 m; QP 100 Hz.

Freezing documents and preserves this experimental configuration. The global and hardware defaults listed below
are **unchanged**.


**Every subsequent TPPC experiment starts from this configuration.** It is R10's **REF_NO_GOV** (cell **G01**),
adopted by the user on 2026-12-16 from the State Governor ablation (`R10_HOCBF_SECOND_ORDER_TERMS.md` §11, F-8-195,
F-8-196). It **supersedes** the D-8-3 reference (B_NO_CAP, cell N01, State Governor on), which is kept as harness
arm `REF_C113` for comparisons (§6 below). Changes for a study are made relative to REF, one at a time.

**Research intent (user, D-8-4):**
- TPPC is the **only** mechanism that shapes the nominal command before the QP;
- the QP is responsible for safety and physical feasibility.

The complete inventory of what runs is in `TPPC_REF_ARCHITECTURE_AUDIT.md`.

It is an **experimental** configuration (simulation, Gazebo). The global and hardware defaults in
`franka_experiments/config/fr3_control.yaml` are **unchanged** (V, 2026-12-16):
- `state_governor_enabled: true`
- `tppc_enabled: false`
- `retreat_cap_enabled: true`
- `enable_go_around: true`
- `hocbf_geometric_term: 'off'`
- `hocbf_obstacle_accel: 'off'`
- `self_collision_pieces: 'off'`

The configuration is applied per run, as below.

## 1. Specification

| Item | Value | Note |
|---|---|---|
| TPPC | **v0**: `tppc_enabled=true`, commander `publish_task_preview=true`; `tppc_qp_row` and `tppc_policy` at their defaults (v1 row off, v2 rollout off) | `stage5_set` |
| Legacy tangential bias | `cbf_tangential_gain=0.0` | `stage5_set` |
| Legacy avoidance mechanisms | `enable_go_around=false`, `lateral_evasion=false`, `livelock_escape=false`, `outrun_evasion=false` | `set:=` (go-around must be off with TPPC) |
| HOCBF geometric term (R10) | `hocbf_geometric_term=measured` (window 0.30 s, default) | filter parameter override |
| HOCBF obstacle-acceleration term (R10) | **off** (`hocbf_obstacle_accel` default) | – |
| Self-collision pieces (PIECE) | **off** (`self_collision_pieces` default) | – |
| **Retreat Cap** | **`retreat_cap_enabled=false`** | filter parameter override |
| **State Governor** | **`state_governor_enabled=false`**: all three terms (velocity, singularity, self-collision) off; no shadow governor (`state_governor_diag=false`). Implementation kept | launch argument `state_governor:=false` (`gz_cbf_stack.launch.py`) |
| Link Speed Cap | **on** (yaml default `link_speed_rows_enabled: true`) | – |
| Everything else | as resolved in `TPPC_REF_ARCHITECTURE_AUDIT.md` §0 (yaml + condition `full` + harness): d_safe 0.10 m, `self_collision_row_margin` 0.02 m, k0 = 25, k1 = 10.5, family slacks and their weights, link-speed rows, joint position/velocity/acceleration boxes, singularity rows, zone ladder, tracker velocity in ḣ, 100 Hz QP | unchanged |
| Run harness extras (as in every R5–R10 cell) | `stage5_set` also `cbf_timing_diag=true;compute_opts=all`; `phase_governor=false`, `governor_feedforward=original`, `zone_task_fade_enabled=false`, `state_governor_diag=false`, `episode_start=legacy`; condition `full`, scene `diag`, perception on | `compute_opts` changes computation, not the mathematics (by design, `utils/compute_opts.py`) |

Recorded instance: cell **G01** (`G01_moving_s0_REFNG`, `pentagon_lateral_osc`, seed 0, 2026-12-16), same build
as N01: 2026-12-15, HEAD `6f0b2b4` + working tree, R10 patch SHA-256 `2bce9d1e…9a48`.

## 2. How to run it

- **Harness (the way every TPPC cell has been run):**
  `~/franka_baseline_evidence/cbf_reactivity/r10_hocbf_terms_20261215/scripts/r5_cell.py`, arm **`REF`**.
  - `REF` is asserted identical to `REFNG`, the arm of G01.
  - A batch line reads `"<ID> moving <seed> REF"` (`r5_batch.sh`; set `REC=1` to record for rendering).
- **Governor:** this is a launch argument (`state_governor:=false`), so a plain `ros2 launch` reproduces it.
- **The two R10 / ablation keys are not launch arguments.**
  - `hocbf_geometric_term` and `retreat_cap_enabled` are not in `gz_cbf_stack.launch.py::_STAGE5_KEYS`.
  - The harness applies them as global `SetParameter` overrides through
    `R5_FILTER_PARAMS="hocbf_geometric_term=measured;retreat_cap_enabled=false"` and `scripts/r5_wrap.launch.py`,
    which includes the unmodified `gz_cbf_stack.launch.py`.
  - A plain `ros2 launch` without the wrapper therefore runs **with** the Retreat Cap and **without** the geometric
    term. Adding the keys to the whitelist would be a launch change; it was not made.
- **Ablation arms:**
  - `REF_C113` (= `TGN`): governor on, the previous reference;
  - `TG`: governor on, Retreat Cap on (= R10 B);
  - `REFNS`: REF_C113 without the Link Speed Cap, unsafe in S01.

## 3. Verification of D-8-4 (2026-12-16, lightweight; no simulation)

- **Harness = G01 (V):** arm `REF` regenerates exactly the arguments recorded in G01's `cell_result.json`:
  - `sets`: identical;
  - `filter_params`: identical;
  - every stage-5 key present in `stage5_set`;
  - `state_governor=false` among the extra launch arguments;
  - perception on.

  `r5_cell.py` asserts `ARMS['REF'] == ARMS['REFNG']` and `ARMS['REF_C113'] == ARMS['TGN']`.
- **Effective parameters = G01 runtime (R):** the effective parameter set rebuilt from yaml + condition + harness
  (`scripts/effective_params.py`) matches all 49 filter parameters read back live from G01, with 0 mismatches.
- **Governor really off (R):**
  - live `state_governor_enabled = False`;
  - no `gov=` field on any of G01's 596 diagnostic lines (REF_C113: 600/600);
  - no `GOVERNOR hold` log;
  - zone `task=` = 1.00 on every line.
- **TPPC the only pre-QP shaping (V + R):** audit §2.
- **Retreat Cap still off and decoupled:** as verified for D-8-3 (§5 below); G01 shows `retreat=+0.000/0.000` on
  every line.

## 4. Motivation (R10 §11, user decision; one run, seed 0)

- **Simpler architecture:** TPPC shapes the nominal; the QP owns safety and feasibility. The governor was a second
  pre-QP task modifier.
- **No safety threshold crossed in G01:**
  - obstacle clearance minimum 0.167 m, none below d_safe;
  - self-collision minimum 55 mm (REF_C113: 31 mm);
  - σ_min ≥ 0.055 (floor 0.05);
  - no joint-position violation;
  - reflex PASS, worst 0.73 of the firmware velocity envelope.
- **Task metrics improved, but within run-to-run variability:**
  - arc on path 1.67 vs 1.34 laps;
  - rejoin 3.0 vs 4.9 s;
  - jerk p99 113 vs 126.
- **The cost, recorded:**
  - joint-limit slack up to 0.43 (∫ 0.021, REF_C113 0.003);
  - singularity slack 0.047 at 13.6–14.3 s;
  - the governor's own velocity margin negative for 0.98 s.

  The soft state rows now carry what the governor used to prevent (F-8-195). The governor's dominant term was
  joint-4 envelope proximity (F-8-196).

## 5. Limits (pending validation)

- One run, one seed, one scenario. No causal claim on the task metrics.
- **The joint-limit and singularity rows are soft** (audit §5, §10): the QP limits these states but does not
  guarantee them. A scenario that pushes joint 4 and σ_min harder than `pentagon_lateral_osc` has not been run.
- Not yet tested: fast approach, more seeds, the static and combined scenarios, hardware (never).
- No replacement mechanism was introduced (user instruction). The candidate replacement, a hard viability-based
  joint-envelope / σ_min constraint, is a separate step needing approval.
- Carried over: the concave-geometry caveat of the R10 geometric term (F-8-185); the perception limitations F-8-193.

## 6. History

### D-8-3 (C-113), superseded by D-8-4

The reference was R10 **B_NO_CAP** (cell N01): identical to the present REF except **State Governor on**. Harness arm
`REF_C113` (= `TGN`). Its motivation and verification follow, kept verbatim.

- **Verification (2026-12-16):**
  - Runtime, N01 (R): `retreat_cap_enabled = False`; 600/600 CBFDIAG lines read `retreat=+0.000/0.000`;
    `slack_cap` = 0 on 2999/2999 ticks.
  - The only emitter is `ConstraintBuilder` (`if self._P.retreat_cap_enabled:`). `scripts/ref_cap_off_check.py`:
    2 cap rows on vs 0 off; the other rows bit-identical.
  - The cap slack column is all zero in G and decoupled. q̈* is identical for ρ_cap = 1, 1e-3, 1e4 and with the
    column removed, and s_cap* = 0.
  - Padding rows use the SSB slack column, with an infinite bound.
- **Motivation (R10 §8):**
  - the cap was rarely near its limit (≤ 5 % of lines);
  - its one material slack coincided with obstacle slack;
  - about 40 % fewer QP rows (mean 55.6 → 33.3);
  - no safety violation (min 0.174 m).
