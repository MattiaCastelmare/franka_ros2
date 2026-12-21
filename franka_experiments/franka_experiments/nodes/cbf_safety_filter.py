#!/usr/bin/env python3
"""CBF safety filter — acceleration-level, three rates, one process.

    I/O callbacks (event-driven)     perception group        control group
    ────────────────────────────     ────────────────        ─────────────
    /joint_states  ─┐                50 Hz: Pinocchio        100 Hz: OSQP
    /qddot_nom     ─┼► snapshots ──► FK + point Jacobians ─► solve + publish
    /per_link_dist ─┘  (atomic       ConstraintBuilder       /qddot_safe
                        swap)        (atomic swap)

Per QP tick:

    min ½‖q̈ − q̈_nom‖² + ½ Σ_g ρ_g s_g²
    s.t.  q̈_min ≤ q̈ ≤ q̈_max                     (state box, hard)
          aᵢᵀq̈ + mᵢ·s_g ≥ bᵢ   ∀ row i           (CBF rows, relaxable)

This module is the ORCHESTRATOR and nothing else. It owns the ROS wiring, the
three clocks, the staleness policy and the OSQP instance. It owns no formula:

* what a row IS            → utils.cbf_state_rows (all six families + builder)
* the rows' right-hand side→ utils.cbf_qp_assembly.build_row_rhs
* the hard state box       → utils.cbf_hard_limits
* the singularity barrier  → utils.cbf_singularity
* every parameter          → config/fr3_control.yaml, via utils.config
* the CBFDIAG line         → utils.logging_utils.format_cbf_diag

Staleness policy, all of it in one place (``_qp_tick``):

    joint state older than joint_state_timeout   → brake on last known q̇
    joint state FROZEN (identical, re-stamped)   → brake, CBF rows dropped
    distances older than distance_timeout        → brake, CBF rows dropped
    q̈_nom older than nom_timeout                 → brake
    QP not solved                                → brake, reset the warm start

Every one of those degrades toward braking, never toward passthrough, and
raises ``fault_braking`` on /cbf_status.
"""

import gc
import os
import threading
import time
from types import SimpleNamespace

import numpy as np
import osqp
import pinocchio as pin
import rclpy
import scipy.sparse as sparse
from franka_msgs.msg import MultiLinkDistance
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import MultiThreadedExecutor, SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_check_compatible
from rclpy.qos_event import SubscriptionEventCallbacks
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray

from franka_experiments.utils.cbf_hard_limits import (
    FR3_VEL_Q_REF_LOWER,
    FR3_VEL_Q_REF_UPPER,
    CAMPAIGN_BOX_TERMS,
    apply_slew_limit,
    declared_hard_box,
    position_velocity_accel_box,
    strict_slew_intersection,
)
from franka_experiments.utils.cbf_diagnostics import (
    FAMILIES,
    FAMILIES_ALL,
    STATUS_FIELDS,
    STATUS_SCHEMA_VERSION,
    family_violations,
)
from franka_experiments.utils.cbf_zones import ladder_from_params, ZONE_NAMES
from franka_experiments.utils.stamped_nominal import NominalAgeStats, nominal_age_gate
from franka_experiments.utils.cbf_qp_rows import RowSlackQP, decompose_rows
from franka_experiments.utils.go_around import GoAroundState, go_around_step
from franka_experiments.utils import tppc as tppc_mod  # R6, opt-in
from franka_experiments.utils import tppc_qp  # TPPC v3/v4/v5 (unified campaign, opt-in)
from franka_experiments.utils.cbf_qp_assembly import (
    LEVEL_NAMES,
    OSQP_LEVEL_BOX,
    OSQP_LEVEL_BRAKE,
    OSQP_LEVEL_FULL,
    accept_iterate,
    box_only_solve,
    braking_command,
    build_osqp_A,
    build_osqp_bounds,
    build_row_rhs,
    build_qp_objective,
    pad_rows_to_block,
    tangential_bias,
    tangential_bias_vec,
)
from franka_experiments.utils.state_governor import directional_fade, governor_from_params
from franka_experiments.utils.livelock import LivelockDetector, ProgressWindow
from franka_experiments.utils.cbf_state_rows import (
    FR3_JOINT_KEYS,
    FR3_JOINTS,
    G_CAP,
    G_OBS,
    G_QLIM,
    G_SC,
    G_SING,
    G_SPD,
    G_SSB,
    NV,
    NX,
    N_SLACK,
    ConstraintBuilder,
    JointSnap,
    NomSnap,
    Obstacle,
    ObstacleSnap,
    Shadow,
    build_optional_row_builders,
    row_slack_slots,
)
from franka_experiments.utils.compute_opts import parse_compute_opts
from franka_experiments.utils import wei_circulation as wei
from franka_experiments.utils.sc_tick_refresh import (
    JointStateHistory,
    ScTickRefresher,
    predict_state,
)
from franka_experiments.utils.config import (
    load_cbf_config,
    load_franka_joint_limits,
)
from franka_experiments.utils.kinematics import (
    CBFKinematics,
    build_urdf_no_hand,
    configure_control_points_from_node,
)
from franka_experiments.utils.logging_utils import (
    format_cbf_diag,
    format_velocity_summary,
)
from franka_experiments.utils.perception_msgs import labelled_links
from franka_experiments.utils.rate_scaling import FrameRateEstimator


#: Slack price of the task-space speed family once the SSM rows drive it
#: (roadmap Step 5, **[E]**). Above ``rho_slack`` (1000.0) on purpose: below it
#: the obstacle rows could relax the separation-distance cap by paying for it.
#: Not a YAML parameter — it is a fixed relation to ``rho_slack``, and exposing
#: it would invite tuning the one number that has to stay on the correct side.
_ISO_RHO_SLACK_SPEED = 2000.0


class CBFSafetyFilter(Node):

    # ═════════════════════════════════════════════════════════════════════
    #  Construction
    # ═════════════════════════════════════════════════════════════════════

    def __init__(self):
        super().__init__('cbf_safety_filter')

        # ── 1. Configuration ────────────────────────────────────────────
        # Every knob comes from config/fr3_control.yaml and from nowhere else;
        # utils.config.CBF_PARAM_SPEC carries only the type and the validation
        # range. A missing key is a startup failure naming the key.
        topics, P = load_cbf_config(self)
        self.P = P
        # ── 1a. ISO 10218 layer ─────────────────────────────────────────
        # Entirely inert with iso_enabled: false, which is the shipped default.
        # Everything it does — the d_safe floor, the S_h parameterisation, the
        # PFL ceiling, the SSM rows' slack price — is applied HERE, on P, before
        # anything reads it, so there is exactly one place to look for "what did
        # the flag change".
        self._iso_configure(P)

        # ── 2. State limits: franka_description, then the firmware ──────
        # NOT from the joint_limits: block at the bottom of fr3_control.yaml —
        # that one is read by four other nodes and the two can drift.
        jl = load_franka_joint_limits(FR3_JOINT_KEYS)
        # Acceleration authority, capped at what the arm can actually produce.
        # decel_max is the braking number and the only q̈ scale joint_limits.yaml
        # carries; symmetrically it claims 17 rad/s² on joints 5 and 7 against a
        # rated 10 (libfranka kMaxJointAcceleration). See qddot_max_abs in
        # fr3_control.yaml for the measurement that made this necessary.
        qdd_cap = np.minimum(jl['decel_max'], P.qddot_max_abs)
        # The braking curve toward the joint limits keeps deceleration_limit
        # whatever the box is: it is the number the firmware's own velocity
        # envelope is built from, so the position side cannot change.
        self._brake_acc = qdd_cap.copy()
        # qddot_accel_limits (fr3_control.yaml) widens the box the QP may
        # COMMAND — what an evasive manoeuvre can use — independently of it.
        # deceleration_limit is not an acceleration limit: on joint2 it is
        # 2.585 rad/s^2 against libfranka's rated 10, and on the 2026-09-30
        # ball throws the command sat at this box from the first tick the
        # filter acted. Empty = the old box, bit-identical.
        acc = getattr(P, 'qddot_accel_limits', None)
        if acc:
            acc = np.asarray(acc, dtype=np.float64).reshape(-1)
            if acc.shape != qdd_cap.shape or not np.all(acc > 0.0):
                raise ValueError(f'qddot_accel_limits must be {qdd_cap.size} positive '
                                 f'values, got {acc.tolist()}')
            qdd_cap = np.minimum(acc, P.qddot_max_abs)
            # A box NARROWER than the braking authority must narrow the curve too: the curve assumes the
            # joint can decelerate at brake_eta * brake_acc, and a box that cannot deliver that (wrists at
            # 6 rad/s^2 with a curve sized for 10 x 0.6 = 6) leaves no margin at all for stopping at a
            # limit. Widening the box leaves the curve where it was (this min is then the old value).
            self._brake_acc = np.minimum(self._brake_acc, qdd_cap)
        self._lb, self._ub = -qdd_cap, qdd_cap
        self._qdot_max = jl['qdot_max']

        # EFFECTIVE position limits, not the mechanical ones. The firmware's
        # velocity envelope reaches zero at a reference position that lies
        # INSIDE the mechanical stop — 4.5205 rad on joint6 against a 4.6216
        # limit, −3.0481 on joint4 against −3.0770 — so the last 0.03…0.10 rad
        # of every joint admit no motion at all: enter them moving and the
        # answer is `joint_velocity_violation`, not a soft landing.
        #
        # Anchoring the joint-limit ROWS at the mechanical limit therefore put
        # the barrier behind the wall. Run 20260915_080040 is the demonstration:
        # joint6 aborted at 4.4644 rad and +0.489 rad/s, where the firmware
        # admitted +0.435 — and the row, measuring h against 4.6216, saw 0.157
        # rad of headroom and never fired. Rows and box now share the same wall
        # as the hard envelope in cbf_hard_limits, and it is the real one.
        self._q_min = np.maximum(jl['q_min'], FR3_VEL_Q_REF_LOWER)
        self._q_max = np.minimum(jl['q_max'], FR3_VEL_Q_REF_UPPER)

        # ── 3. Kinematics and the row builders ──────────────────────────
        kin = CBFKinematics(pin.buildModelFromUrdf(build_urdf_no_hand()))
        configure_control_points_from_node(kin, self)
        opt = build_optional_row_builders(P, kin, self.get_logger())

        # The one object that turns a (joint state, obstacle) pair into rows.
        # Stateful — barrier smoothing, per-track velocity filters, frame
        # counters — and driven at the constraint rate, never on the QP tick.
        # ── Perception rate, measured ────────────────────────────────────
        # The conditioning of v_obs is written in DURATIONS (see
        # cbf_state_rows), and the two evidence gates that must stay counts of
        # measurements are derived from the rate the distance stream actually
        # arrives at. `obstacle_input_rate_hz` sizes them until the measurement
        # settles; a stream that is not running at it costs a log line and a
        # re-derivation instead of a silently shorter evidence window.
        self._in_rate = FrameRateEstimator(
            nominal_hz=float(getattr(P, 'obstacle_input_rate_hz', 30.0)))
        self._prev_dist_stamp = None
        #: Whether the first settled measurement has been reported. Without it
        #: a stream that matches the nominal rate logs NOTHING — the estimator
        #: is deliberately quiet unless something moves — and "the gates are
        #: sized for the rate that is actually arriving" would be a claim with
        #: no evidence anywhere in the run.
        self._in_rate_logged = False
        self._rows = ConstraintBuilder(
            P, kin, q_min=self._q_min, q_max=self._q_max,
            acc_lb=self._lb, acc_ub=self._ub, logger=self.get_logger(),
            brake_acc=self._brake_acc,
            qdot_max=self._qdot_max,
            control_point_jacobian=kin.control_point_jacobian, **opt)

        # ── 3a. Stage 5 extension (opt-in): self-collision state timing ──
        # sc_rows_refresh 'tick' re-evaluates the snapshot's self-collision
        # pairs at every QP tick (utils/sc_tick_refresh.py); 'snapshot'
        # (default) leaves them as the cbf_update_rate_hz rebuild made them.
        self._sc_tick = None
        self._js_hist = None
        self._js_hdr_stamp = float('nan')
        self._diag_sc_age = float('nan')
        if P.sc_rows_refresh == 'tick':
            if P.sc_state_delay_s > 0.0 and P.sc_predict_s > 0.0:
                raise ValueError('sc_state_delay_s and sc_predict_s are exclusive')
            if opt.get('sc_rows') is None:
                self.get_logger().error(
                    'sc_rows_refresh: tick, but there are no self-collision rows '
                    '(self_collision_rows_enabled false?) -> nothing to refresh')
            else:
                self._sc_tick = ScTickRefresher(opt['sc_rows'], opt['sc_kin'].model,
                                                opt['sc_qi'], opt['sc_vi'], nv=NV)
                if P.sc_state_delay_s > 0.0:
                    self._js_hist = JointStateHistory()
                self.get_logger().warn(
                    f'EXPERIMENT sc_rows_refresh=tick, delay {P.sc_state_delay_s:g} s, '
                    f'predict {P.sc_predict_s:g} s, cdot {opt["sc_rows"].cdot_mode}')
        elif P.sc_state_delay_s > 0.0 or P.sc_predict_s > 0.0:
            raise ValueError('sc_state_delay_s / sc_predict_s need sc_rows_refresh: tick')
        if opt.get('sc_rows') is not None and opt['sc_rows'].cdot_mode != 'coded':
            self.get_logger().warn(
                f'EXPERIMENT self_collision_cdot={opt["sc_rows"].cdot_mode} (F-8-96)')
        if opt.get('sc_rows') is not None and getattr(opt['sc_rows'], '_pieces', 'off') != 'off':
            self.get_logger().warn(
                f'EXPERIMENT self_collision_pieces={opt["sc_rows"]._pieces} '
                '(endpoint-piece rows, Stage 5 extension)')
        self._sc_builder = opt.get('sc_rows')

        # ── 4. QP, preallocated once ────────────────────────────────────
        # Slack penalty is QUADRATIC (½ρs²) and one slack per FAMILY. Quadratic
        # is C¹ at s=0 and prices small violations softly; per-family because a
        # single shared slack let a joint-limit row in RADIANS relax every
        # self-collision row in METRES by the same amount, until the firmware
        # fired its own reflex.
        #
        # ISO layer (roadmap Step 5): with the SSM rows on, the speed family's
        # slack is priced ABOVE the obstacle family's (2000 vs rho_slack=1000)
        # so the barrier can no longer buy its way past the separation-distance
        # cap with slack. Still a PRICE, not a hard row: a hard speed row plus
        # the state box can be infeasible exactly when the arm is already over
        # the cap. What makes the bound enforced rather than preferred is
        # iso_safety_monitor, one channel over. [E]
        rho_spd = P.rho_slack_link_speed
        if P.iso_enabled and P.iso_ssm_speed_rows:
            rho_spd = max(rho_spd, _ISO_RHO_SLACK_SPEED)
            self.get_logger().info(
                f'ISO SSM speed rows ON: rho_slack_link_speed '
                f'{P.rho_slack_link_speed:.0f} -> {rho_spd:.0f} '
                f'(above rho_slack={P.rho_slack:.0f})')
        # Per-row l1 obstacle slack (obstacle_slack_mode: row_l1): n_slot extra
        # columns after the six family slacks, each priced LINEARLY by
        # rho_slack_l1 (through q, set once here and never overwritten: the tick
        # only writes q[:NV]) plus a tiny quadratic eps for OSQP conditioning.
        # An l1 penalty is exact: above the row's dual multiplier the slack is
        # zero whenever the row is feasible. n_slot = 0 in 'family' mode, and
        # every array below is then exactly the historical one.
        self._n_slot = row_slack_slots(P)
        self._n_slack = N_SLACK + self._n_slot
        self._nx = NX + self._n_slot
        rho_family = {G_OBS:  P.rho_slack,
             G_SC:   P.rho_slack_self_collision,
             G_QLIM: P.rho_slack_joint_limit,
             G_SING: P.rho_slack_singularity,
             G_CAP:  P.rho_slack_retreat,
             G_SPD:  rho_spd,
             # Self-Shadow Barrier. Below rho_slack on purpose: when a shadow
             # row and an obstacle row disagree, the row backed by a
             # measurement the pipeline BELIEVED must win. See fr3_control.yaml.
             G_SSB:  P.rho_slack_ssb}
        self._P_csc, self._qvec = build_qp_objective(
            NV, N_SLACK, rho_family,
            n_slot=self._n_slot, rho_l1=P.rho_slack_l1,
            eps=P.obstacle_row_slack_eps)
        # ── Stage 5 P2/P3 (experiment/cbf-reactivity, opt-in) ────────────
        # cbf_slack_mode != family routes STEP 5 through utils/cbf_qp_rows.py
        # (per-row slack, optional normalisation, lexicographic barrier
        # priority, soft slew, torque-rate rows) built from the SAME G, h_qp.
        # 'family' + cbf_row_normalize only rescales the rows handed to the
        # historical solve. Everything at its default = the historical QP.
        # compute_opts (2026-12-01, utils/compute_opts.py): opt-in computational optimisations;
        # the empty default runs every historical path unchanged.
        self._copts = parse_compute_opts(P.compute_opts)
        self._last_slow_log = -1e9
        if self._copts:
            self.get_logger().info(f'EXPERIMENT compute_opts={",".join(sorted(self._copts))}')
        self._qp2 = None
        self._norm_family = False
        self._mass_fn = None
        if P.cbf_slack_mode != 'family':
            if self._n_slot:
                raise ValueError('cbf_slack_mode != family cannot be combined with '
                                 'obstacle_slack_mode: row_l1 (two per-row slack layouts)')
            self._qp2 = RowSlackQP(
                NV, [float(rho_family[g]) for g in range(N_SLACK)],
                mode=P.cbf_slack_mode, normalize=P.cbf_row_normalize,
                floor=P.cbf_row_norm_floor, l1=P.cbf_row_slack_l1, delta=P.cbf_lex_delta,
                slew_soft=P.slew_priority == 'soft', rho_slew=P.slew_soft_rho,
                tau_rows=P.torque_rate_rows, max_iter=P.osqp_max_iter,
                accept_inaccurate=P.accept_inaccurate_qp,
                certificate_skip='o2' in self._copts,
                capacity_policy='bucket' if 'o3' in self._copts else 'grow',
                skip_unchanged='o8' in self._copts)
            if P.torque_rate_rows:
                # Stage 5 extension: in Gazebo with ff_armature_comp the torque
                # node's M carries the plant's rotor disks; the torque-rate rows
                # must bound the torque step THAT model commands. The parameter
                # is only ever set by the Gazebo launch (zeros = as before).
                ff_arm = [float(v) for v in self.declare_parameter(
                    'ff_armature', [0.0] * NV).value]
                self._mass_fn = _arm_mass_matrix_fn(
                    ff_arm if any(v != 0.0 for v in ff_arm) else None)
            self.get_logger().info(
                f'Stage 5 QP: slack {P.cbf_slack_mode}, normalise {P.cbf_row_normalize} '
                f'(floor {P.cbf_row_norm_floor:g}), slew {P.slew_priority}'
                f'{f" (rho {P.slew_soft_rho:g})" if P.slew_priority == "soft" else ""}, '
                f'torque-rate rows {P.torque_rate_rows}'
                f'{f" ({P.torque_rate_max * P.torque_rate_fraction:g} N*m/s)" if P.torque_rate_rows else ""}')
        else:
            if P.slew_priority != 'hard' or P.torque_rate_rows:
                raise ValueError('slew_priority: soft and torque_rate_rows need cbf_slack_mode '
                                 'row_quadratic, row_l1 or lexicographic')
            self._norm_family = bool(P.cbf_row_normalize)
        if self._n_slot:
            self.get_logger().info(
                f'obstacle slack: row_l1, {self._n_slot} slots, '
                f'rho_l1={P.rho_slack_l1:g} eps={P.obstacle_row_slack_eps:g} '
                f'(family obstacle slack kept only for overflow rows)')
        self._box_lb = np.concatenate([self._lb, np.zeros(self._n_slack)])
        self._box_ub = np.concatenate([self._ub, np.full(self._n_slack, 1e6)])
        # The state box as STEP 4 computes it, BEFORE apply_slew_limit tightens
        # it in place. This is the box the brake fallback clips into: the slew
        # bound is a tracking comfort limit and must never be the reason the arm
        # cannot stop. Seeded with the static limits so the very first tick, and
        # any early-return path, already has a usable box.
        self._state_lb = self._lb.copy()
        self._state_ub = self._ub.copy()
        # Hard-obstacle diagnostic. Only the OBSTACLE family's cap moves;
        # every physical and actuator constraint keeps its slack, so when
        # this makes the QP infeasible the failure is attributable to the
        # obstacle rows and is surfaced by the fallback ladder (qp_fails,
        # fb=[full, box, brake]) instead of being absorbed somewhere else.
        # Only [:NV] is mutated per tick, so this bound stands for the run.
        self._box_ub[NV + G_SSB] = float(P.ssb_slack_max)
        if P.ssb_rows_enabled and P.ssb_slack_max <= 0.0:
            self.get_logger().warn(
                'ssb_slack_max = 0: the self-shadow rows are HARD. A shadow '
                'the three perception filters let through can now make the QP '
                'infeasible, and the fallback ladder (fb=[full, box, brake]) '
                'is what will report it')
        self._box_ub[NV + G_OBS] = float(P.obstacle_slack_max)
        if P.obstacle_slack_max <= 0.0:
            self.get_logger().warn(
                'obstacle_slack_max=0: obstacle CBF rows are HARD. The QP can\n'
                'be infeasible; watch qp_fails and the fallback counters.')
        self._osqp_prob = None
        self._prev_nc = -1
        self._qp_fail_count = 0
        self._fallback_count = [0, 0, 0]      # ticks answered at each rung
        self._last_level = OSQP_LEVEL_FULL
        # Phase-3c livelock detector. Owns WHEN and HOW MUCH; the builder puts
        # WHICH WAY into the snapshot (livelock_dir).
        self._livelock = LivelockDetector(
            stall_s=P.livelock_stall_s, ramp_s=P.livelock_ramp_s,
            max_s=P.livelock_max_s, cooldown_s=P.livelock_cooldown_s)
        self._lock_mag = 0.0
        self._lock_was = False
        self._lock_bias = np.zeros(NV)   # EMA state, like the other two biases
        self._progress = ProgressWindow(P.livelock_progress_window_s)
        self._dt_qp = 1.0 / P.qp_rate_hz
        # The per-QP-tick EMAs below (and iso_brake_frac_ticks, in
        # _brake_authority_fault) were tuned at 100 Hz and
        # their YAML values stay defined THERE: a = 0.9 means a 100 ms constant
        # whatever qp_rate_hz is. Re-expressed per actual tick (a**k, n/k with
        # k = dt_qp / 10 ms) so raising the QP rate does not silently shorten
        # every filter by the same factor.
        k_tick = self._dt_qp / 0.01
        self._a_tan = float(P.cbf_tangential_filter_alpha) ** k_tick
        self._a_outrun = float(P.outrun_evasion_filter_alpha) ** k_tick
        self._a_hdot = float(P.cbf_hdot_filter_alpha) ** k_tick
        # Zone ladder for the TASK SWITCH only. The constraint builder owns a
        # second instance for the row gains: two rates, two pieces of state,
        # one factory (utils.cbf_zones.ladder_from_params) so they cannot drift
        # apart in configuration. None when the flag is off.
        self._zones = ladder_from_params(P, self.get_logger())
        if self._zones is not None:
            self.get_logger().info(
                f'zone ladder (x d_safe={P.d_safe} m): {self._zones.describe()} '
                f'task_fade={bool(P.zone_task_fade_enabled)}')
        self._zone_held = False     # edge detector for the hold-zone log line
        self._diag_w_task = 1.0     # last task weight, for CBFDIAG
        # State governor: the SECOND task switch, keyed on the arm's own state
        # (velocity envelope, sigma_min, self-collision gap) rather than on the
        # obstacle gap. Composes multiplicatively with the ladder's weight —
        # they attenuate the same thing for independent reasons, so the tighter
        # of the two must win and a product of two [0, 1] scalars gives that
        # without either needing to know about the other.
        self._gov = governor_from_params(P, self.get_logger())
        self._gov_held = False      # edge detector for the suspension log line
        self._diag_gov = None       # last GovernorState, for CBFDIAG
        # SHP-2 diagnostics (state_governor_diag, default false): a SHADOW
        # governor when the real one is off, computed and published, never
        # applied. Both None on the shipped path.
        self._gov_shadow = (governor_from_params(P, self.get_logger(), shadow=True)
                            if (P.state_governor_diag and self._gov is None) else None)
        self._gov_diag_pub = None   # created with the other publishers
        self._gd = None             # this tick's diagnostic row, or None
        # SHP-2 config C (state_governor_mode_fix): family ('sing' / 'sc') of the directional
        # event the weight is still ramping back from, or None. Unused when the fix is off.
        self._gov_dir_family = None

        # ── 5. Shared state (lock-free: one immutable snapshot per producer,
        #       published by a single atomic attribute assignment) ────────
        self._js = self._nom = self._obs = self._con = None
        self._js_frozen_since = None
        self._qdot_cbf = np.zeros(NV)
        self._qddot_prev = np.zeros(NV)
        self._nom_prev = np.zeros(NV)   # last tick's (biased) nominal, for the livelock test
        self._tan_bias = np.zeros(NV)   # EMA state for tangential_bias, below
        self._around = GoAroundState(bias=np.zeros(NV))  # side, weight, bias
        self._tppc = tppc_mod.TPPCState(bias=np.zeros(NV))   # R6 TPPC (opt-in)
        self._tppc_prev = None                                # (receipt time, parsed preview)
        self._tppc_v2 = tppc_mod.TPPCV2State()                # R6 v2 rollout selector (opt-in)
        self._esc_bias = np.zeros(NV)   # EMA state for the lateral-evasion bias
        self._outrun_bias = np.zeros(NV)  # EMA state for the Phase-2 escape bias

        # ── 6. Diagnostics ──────────────────────────────────────────────
        self._diag_slack = np.zeros(N_SLACK)
        # The FULL slack vector of the emitted iterate, [family | row_l1]. The
        # per-family summary above cannot stand in for it: the l1 rows carry
        # their own columns in G, so the relaxed residual needs every slack the
        # decision vector holds, not the 6-wide family digest.
        self._diag_slack_full = np.zeros(self._n_slack)
        # OPEN_ISSUES S4: the 12 per-family residual columns of /cbf_status.
        # NaN is "not measured", which is what a tick that never reached the
        # solve reports -- so they are reset to NaN every tick and written only
        # where a real G, rhs and command exist.
        self._diag_viol_raw = np.full(len(FAMILIES_ALL), float("nan"))
        self._diag_viol_relaxed = np.full(len(FAMILIES_ALL), float("nan"))
        self._diag_vel_ratio = np.zeros(NV)
        self._diag_vel_bite = np.zeros(NV, dtype=bool)
        self._diag_slew_step = np.zeros(NV)
        self._diag_slew_bite = np.zeros(NV, dtype=bool)
        # DISJOINT, which is a different thing from the bite above: the bite is
        # "the emitted command sits on the slew edge", a normal and frequent
        # state. This is "the slew box and the hard state box do not intersect
        # at all", i.e. the tick where slew_yields_to_state_box decides which
        # box is handed to the solver. Counted cumulatively so the batch scorer
        # can read the A/B off the log line, and published per tick on
        # /cbf_status (slew_conflict_joints).
        self._diag_slew_conflict = np.zeros(NV, dtype=bool)
        self._slew_conflict_ticks = 0
        self._slew_conflict_joint_ticks = 0
        self._diag_qddot_real = np.zeros(NV)
        self._diag_qdot_prev = self._diag_t_prev = None
        self._diag_cap_age = 0.0
        self._diag_caps = (0.0, 0.0, 0.0, 0.0)
        self._cap_warned = False
        self._last_diag_t = 0.0
        self._last_tick_t = None
        # Sim-time stamp of the previous _qp_tick, for the slew-box rate
        # compensation. Separate from _last_tick_t, which is perf_counter
        # and measures EXECUTOR health; the jerk bound is physical, so it
        # has to be measured on the same clock the plant advances on.
        self._last_tick_sim = None
        self._diag_slew_delta_eff = P.max_qddot_delta
        self._tick_count = 0
        self._priority_set = False
        self._gap_warn_thr_ms = P.tick_gap_warn_factor * 1000.0 * self._dt_qp

        # ── 7. ROS wiring ───────────────────────────────────────────────
        # ── Callback groups: QP loop must never wait on perception ──────────
        grp_io   = MutuallyExclusiveCallbackGroup()
        grp_perc = MutuallyExclusiveCallbackGroup()
        grp_ctrl = MutuallyExclusiveCallbackGroup()

        # depth=1: always consume the latest sample, never drain a backlog
        # joint_states_fast, NOT joint_states: the latter comes from a 30 Hz
        # Python republisher that re-stamps its CACHED values, so a stall in it
        # is invisible to every staleness check here (see the topics block in
        # fr3_control.yaml). Falls back to the old key if the config predates it.
        js_topic = topics.get('joint_states_fast',
                              topics['joint_states_topic'])
        self.create_subscription(
            JointState, js_topic, self._on_joint_state,
            QoSProfile(depth=1), callback_group=grp_io)
        # Stage 5 P1: nominal_source 'stamped' takes the commander's
        # Float64StampedArray copy INSTEAD of the legacy topic (one source, never
        # two), with the same QoS and callback group, so the executor structure
        # is unchanged. 'unstamped' (default) is the historical subscription.
        self._nom_stamped = P.nominal_source == 'stamped'
        self._nom_pub_stamp = (None, None)   # ((NomSnap, pub), previous pair); Stage 5 P1
        self._nom_stats = NominalAgeStats(nominal_period=float(P.nominal_period_s))
        self._nom_diag_pub = None
        # Stage 5 P1 (root cause, C-085): the late-nominal mode is a stall of the
        # RELIABLE commander→filter delivery (DDS received − source 230–290 ms
        # wall, executor wait p50 1.5 ms; the bag recorder got the same writer on
        # time). 'best_effort' (opt-in) makes this reader drop instead of waiting
        # for in-order delivery; 'reliable' (default) = the historical QoS.
        nom_qos = QoSProfile(depth=1)
        if P.nominal_qos_reliability == 'best_effort':
            nom_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        if self._nom_stamped:
            from franka_msgs.msg import Float64StampedArray
            # F-8-109: an incompatible publisher is reported at match time
            # (incompatible-QoS event), a missing one by _check_stamped_nominal.
            self._nom_stamped_topic = topics.get('qddot_nom_stamped',
                                                 '/NS_1/qddot_nom_stamped')
            self._nom_stamped_qos = nom_qos
            self.create_subscription(
                Float64StampedArray, self._nom_stamped_topic,
                self._on_qddot_nom_stamped, nom_qos, callback_group=grp_io,
                event_callbacks=SubscriptionEventCallbacks(
                    incompatible_qos=self._on_nom_incompatible_qos))
            self._nom_check_ok = False
            self._nom_check_timer = None
            if P.nominal_stamped_check_s > 0.0:
                self._nom_check_timer = self.create_timer(
                    float(P.nominal_stamped_check_s), self._check_stamped_nominal,
                    callback_group=grp_io)
            self._nom_diag_pub = self.create_publisher(
                Float64MultiArray,
                topics.get('cbf_nominal_diag', '/NS_1/cbf_nominal_diag'), 10)
            self._nom_diag_msg = Float64MultiArray()
            self.get_logger().info(
                f'nominal: STAMPED (P1), max age {P.nom_max_age_s:g} s, future tol '
                f'{P.nom_future_tol_s:g} s, receipt timeout {P.nom_timeout:g} s')
        else:
            self.create_subscription(
                Float64MultiArray, topics['qddot_nom'], self._on_qddot_nom,
                nom_qos, callback_group=grp_io)
        self.create_subscription(
            MultiLinkDistance, topics['per_link_distances'], self._on_distances,
            QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT),
            callback_group=grp_io)

        self._pub = self.create_publisher(
            Float64MultiArray, topics['qddot_safe'], 10)

        # CBF activity status for downstream consumers.
        # data = [n_active_constraints, slack, fault_braking, n_active_cps,
        #         d_obstacle_min].
        # data[4] is the closest OBSTACLE surface gap [m], +inf when nothing is
        # in range. It is NOT min(h_bar) + d_safe: h_bar mixes obstacle rows
        # with joint-limit rows measured in radians. pentagon_qddot_commander
        # reads it to scale its phase rate — slow the trajectory down only when
        # something is genuinely close, never on tracking error (an error-driven
        # governor deadlocks: CBF blocks -> error grows -> phase freezes ->
        # reference parked on the blocked pose -> CBF keeps blocking).
        # data[3] (n_active_cps) counts the rows whose barrier is actually
        # VIOLATED (h̄ < 0, i.e. the CP is inside d_safe), which is the honest
        # "how many control points triggered this cycle" figure. data[0] is the
        # larger count of rows PRESENT in the QP — every CP inside
        # cbf_obstacle_horizon, most of them non-binding. Both consumers
        # (frame_grabber, rl_policy_commander) index positionally behind a
        # len() guard, so appending a 4th element is backward compatible.
        # Today the only subscriber is frame_grabber.py, which uses it to gate
        # frame saving (save while CBF active or fault-braking). NOTE: no
        # consumer currently freezes virtual time on this signal — a "freeze
        # virtual time while CBF active" motion generator is planned (roadmap)
        # but not yet implemented; do not read this comment as if it happens.
        # fault_braking=1 marks a SAFETY-CHAIN fault that forced braking with no
        # geometric CBF rows (distance stale, or QP failure) — distinct from
        # n_active_constraints=0 during normal "no obstacle nearby" operation.
        self._status_pub = self.create_publisher(
            Float64MultiArray, topics.get('cbf_status', '/NS_1/cbf_status'), 10)
        self._timing_pub = None
        if P.cbf_timing_diag:
            self._timing_pub = self.create_publisher(
                Float64MultiArray,
                topics.get('cbf_timing_diag', '/NS_1/cbf_timing_diag'), 10)
            self._timing_msg = Float64MultiArray()
            self._diag_tick_con = None
            self._diag_tick_pub = None
            self._diag_tick_now = float('nan')
        if P.state_governor_diag:
            self._gov_diag_pub = self.create_publisher(
                Float64MultiArray,
                topics.get('state_governor_diag', '/NS_1/state_governor_diag'), 10)
        # ── R4 (experiment/cbf-reactivity, opt-in): Wei et al. circulation inequality ──
        # 'off' (default) leaves STEP 5 exactly as it was: _solve is called and nothing below runs.
        self._wei_mode = wei.MODES.index(P.wei_circulation)
        if self._wei_mode:
            if P.cbf_slack_mode != 'family' or self._n_slot or P.cbf_row_normalize:
                raise ValueError('wei_circulation needs the default formulation: cbf_slack_mode '
                                 'family, obstacle_slack_mode family, cbf_row_normalize false')
            self._wei_prob, self._wei_key = None, None
            self._wei_counts = [0] * len(wei.STATUS_NAMES)
            self._wei_pub = self.create_publisher(
                Float64MultiArray,
                topics.get('cbf_circulation_diag', '/NS_1/cbf_circulation_diag'), 10)
            self._wei_msg = Float64MultiArray()
            if self._wei_mode == 2:
                self._wei_P_soft, _ = wei.soft_objective(self._P_csc, self._qvec,
                                                         P.wei_circ_rho)
            self.get_logger().warn(
                f'EXPERIMENT wei_circulation={P.wei_circulation}: L={P.wei_circ_length_scale:g} m, '
                f'eta={P.wei_circ_eta:g}, d1..d5={P.wei_circ_d1:g},{P.wei_circ_d2:g},'
                f'{P.wei_circ_d3:g},{P.wei_circ_d4:g},{P.wei_circ_d5:g}'
                + (f', rho_c={P.wei_circ_rho:g}' if self._wei_mode == 2 else ''))
        # ── R10 (opt-in): lower bounds of the omitted h_ddot terms (utils/hocbf_terms.py) ──
        if getattr(P, 'hocbf_geometric_term', 'off') != 'off' and P.enable_curvature_term:
            raise ValueError('hocbf_geometric_term and enable_curvature_term are mutually exclusive')
        if getattr(P, 'hocbf_obstacle_accel', 'off') != 'off' and not P.hocbf_obstacle_accel_max > 0.0:
            raise ValueError('hocbf_obstacle_accel needs a declared hocbf_obstacle_accel_max > 0')
        if getattr(P, 'hocbf_geometric_term', 'off') != 'off' or getattr(P, 'hocbf_obstacle_accel', 'off') != 'off':
            self.get_logger().warn(
                f'EXPERIMENT R10 hocbf terms: geometric={P.hocbf_geometric_term} '
                f'(window {P.hocbf_geometric_window_s:g} s), obstacle_accel={P.hocbf_obstacle_accel} '
                f'(a_max {P.hocbf_obstacle_accel_max:g}, sigma {P.hocbf_obstacle_accel_sigma:g} m/s^2)')
        # ── R6 (experiment/cbf-reactivity, opt-in): TPPC v0 (utils/tppc.py) ──
        # Off (default): no subscription, STEP 3b' unchanged.
        # TPPC on/off campaign (EXPERIMENTAL, 2026-12-18): tppc_study_shadow computes the v0 bias with TPPC
        # disabled and never applies it (B arm's counterfactual); default false = no subscription, as before.
        _ts_shadow = bool(getattr(P, 'tppc_study_shadow', False))
        if _ts_shadow and (P.tppc_enabled or getattr(P, 'tppc_qp_row', 'off') != 'off'
                           or getattr(P, 'tppc_policy', 'geometric') != 'geometric'):
            raise ValueError('tppc_study_shadow needs tppc_enabled false, tppc_qp_row off, tppc_policy geometric')
        if P.tppc_enabled or _ts_shadow:
            if P.enable_go_around:
                raise ValueError('tppc_enabled and enable_go_around are mutually exclusive')
            self.create_subscription(Float64MultiArray, P.tppc_preview_topic, self._on_task_preview,
                                     QoSProfile(depth=1), callback_group=grp_io)
            self.get_logger().warn(
                ('EXPERIMENT tppc v0 SHADOW (computed, NEVER applied): ' if _ts_shadow else 'EXPERIMENT tppc v0: ')
                + f'preview {P.tppc_preview_topic}, r_o={P.tppc_obstacle_radius:g} m, '
                f'engage={P.tppc_engage_margin:g} m, cut={P.tppc_cut_margin:g} m, '
                f'commit={P.tppc_commit_margin:g} m, k={P.tppc_gain:g}, v={P.tppc_speed:g} m/s')
        # R6 v1 (opt-in, tppc_qp_row: soft): soft circulation row in a SECOND, lexicographic QP (R4 machinery).
        # 'off' (default): STEP 5 unchanged, nothing below runs.
        self._tppc_row = getattr(P, 'tppc_qp_row', 'off') == 'soft'
        self._tppc_rollout = getattr(P, 'tppc_policy', 'geometric') == 'rollout'
        if self._tppc_rollout:
            if not (P.tppc_enabled and self._tppc_row):
                raise ValueError('tppc_policy=rollout (v2) needs tppc_enabled and tppc_qp_row=soft')
            self.get_logger().warn(
                f'EXPERIMENT tppc v2: rollout policy selection {tppc_mod.POLICIES}, every '
                f'{P.tppc_v2_period_s:g} s, H={P.tppc_v2_horizon_s:g} s / {P.tppc_v2_steps} steps, '
                f'hysteresis={P.tppc_v2_hysteresis:g}, dwell={P.tppc_v2_dwell_s:g} s')
        self._tppc_rowinfo = None
        if self._tppc_row:
            if not P.tppc_enabled:
                raise ValueError('tppc_qp_row=soft needs tppc_enabled')
            if self._wei_mode:
                raise ValueError('tppc_qp_row and wei_circulation are mutually exclusive')
            if P.cbf_slack_mode != 'family' or self._n_slot or P.cbf_row_normalize:
                raise ValueError('tppc_qp_row needs the default formulation: cbf_slack_mode '
                                 'family, obstacle_slack_mode family, cbf_row_normalize false')
            self._wei_prob, self._wei_key = None, None          # the R4 second OSQP instance
            self._tppc_P_soft, _ = wei.soft_objective(self._P_csc, self._qvec, P.tppc_row_rho)
            self._tppc_stats = dict(counts=[0] * len(tppc_mod.ROW_STATUS), needed=0, sc_sum=0.0,
                                    sc_max=0.0, dat_sum=0.0, dan_min=float('inf'), kap_abs_sum=0.0,
                                    tprog_sum=0.0, tprog_neg=0, tprog_n=0, tx_neg=0, active=0)
            self.get_logger().warn(
                f'EXPERIMENT tppc v1: soft circulation row, rho={P.tppc_row_rho:g}, '
                f'slack_tol={P.tppc_row_slack_tol:g}, normal guard on')
        self._circ_init(P)
        self._hard_campaign_init(P)
        self._tppc_study_init(P)
        self._status_msg = Float64MultiArray()
        # The eleven historical fields, then the rest of the schema at "not
        # measured". _publish_status builds the row POSITIONALLY, and this is
        # the one place that pins its width to cbf_diagnostics.STATUS_FIELDS.
        self._status_msg.data = [0.0, 0.0, 0.0, 0.0, float('inf'),
                                 0.0, float('inf'), 0.0, 0.0,
                                 0.0, 0.0] + [float('nan')] * (
                                     len(STATUS_FIELDS) - 11)
        self.get_logger().info(
            f'/cbf_status schema v{STATUS_SCHEMA_VERSION}, '
            f'{len(STATUS_FIELDS)} fields (utils/cbf_diagnostics.STATUS_FIELDS)')

        # ── ISO layer: the independent monitor's verdict ─────────────────
        # The filter SHAPES; iso_safety_monitor ENFORCES. When it latches, the
        # filter stops filtering and brakes — the rows are not consulted at all,
        # because the situation the monitor found is precisely one the rows were
        # already failing to prevent.
        #
        # Subscribed unconditionally (the topic simply never arrives when the
        # monitor is off) so the wiring does not depend on a flag read at
        # construction. _iso_stop_active() is where the flag is honoured.
        # Empty-frame run (roadmap Step 7). A distance frame with no valid entry
        # is normal when nothing is nearby and a FAULT when something was close
        # a moment ago: the difference is what the last non-empty frame said.
        # Braking-authority fault (roadmap Step 8): consecutive ticks on which
        # the REALIZED acceleration delivered less than iso_brake_frac_min of
        # the commanded one, while an obstacle row was active.
        self._brake_frac_run = 0
        self._brake_frac_warned = False
        self._diag_brake_frac = 1.0
        self._empty_since = None    # monotonic start of the current empty run
        self._empty_close = False   # was the last non-empty frame inside the zone
        self._empty_faulted = False # edge detector for the log line
        self._iso = None            # last [latched, reason, S_p, v_cap, v_cls]
        self._iso_stamp = 0.0
        self._iso_start = self._now()
        self._iso_was_latched = False
        self.create_subscription(
            Float64MultiArray, topics.get('iso_safety', '/NS_1/iso_safety'),
            self._on_iso_safety, QoSProfile(depth=1), callback_group=grp_io)

        # ── 8. Start ────────────────────────────────────────────────────
        # Warm-up FIRST: the one-shot lazy costs (Pinocchio's first FK, OSQP's
        # first factorization, numpy's first BLAS call) stalled the first real
        # tick by 400-800 ms. Pay them here, with the robot stationary.
        self._warmup()
        if P.diag_disable_gc:
            # Diagnostic only — used to test whether _qp_tick gaps coincide with
            # GC pauses. Memory can grow unbounded if cyclic garbage collects.
            gc.disable()
            self.get_logger().warn('diag_disable_gc=TRUE → gc.disable(). '
                                   'TEMPORARY diagnostic mode, not for normal use.')
        self.create_timer(1.0 / P.cbf_update_rate_hz, self._update_constraints,
                          callback_group=grp_perc)
        self.create_timer(1.0 / P.qp_rate_hz,
                          self._qp_tick_timed if P.cbf_timing_diag else self._qp_tick,
                          callback_group=grp_ctrl)
        self.get_logger().info(
            f'CBF filter  QP={P.qp_rate_hz:.0f} Hz  rows={P.cbf_update_rate_hz:.0f} Hz  '
            f'solver={P.qp_solver}\n'
            f'  config: {P.config_path}\n'
            f'  d_safe={P.d_safe} m  horizon={P.cbf_obstacle_horizon} m  '
            f'k0={P.k0_cbf} k1={P.k1_cbf} rho={P.rho_slack}\n'
            f'  limits from franka_description: q margin={P.position_margin_rad} rad, '
            f'brake_eta={P.position_brake_eta}, qdot at {P.velocity_box_margin:.0%}, '
            f'qddot +-{np.round(self._ub, 2).tolist()} rad/s^2')

    # ═════════════════════════════════════════════════════════════════════
    #  ISO 10218-1/-2:2025 layer — configuration-time, before anything reads P
    # ═════════════════════════════════════════════════════════════════════

    def _iso_configure(self, P) -> None:
        """Apply and CHECK the ISO layer. No-op when ``iso_enabled`` is false.

        Three things happen here, in this order, and all three RAISE rather than
        clamp. A safety envelope that quietly moves when it cannot be met is
        worse than no envelope: it reads like a guarantee and is not one.

        1. **The d_safe floor** (roadmap Step 4). ISO 10218-2:2025 Annex L makes
           ``S_p`` the sum of three motion terms plus ``C + Z_d + Z_r``. The
           motion terms are velocity-dependent and are enforced elsewhere (the
           velocity standoff carries ``S_h``, the SSM speed cap carries
           ``S_r + S_s``); ``C + Z_d + Z_r`` is the IRREDUCIBLE part, the
           distance that is required even from a standstill, and that is what
           ``d_safe`` has to be. Splitting the terms across those mechanisms
           rather than putting all of ``S_p`` into one is **[E]**, a design
           choice; the requirement ``S >= S_p`` itself is **[R]**.

           With the conformant ``iso_c_intrusion = 0.85`` (ISO 13855:2024 body
           detection, which is what an unrated depth pipeline with no
           demonstrated detection capability gets) the floor is 0.92 m and this
           check WILL fail on this cell. That is the correct outcome, not a bug.
           There is no bypass flag and there will not be one. The three
           admissible resolutions are in the message.

        2. **S_h** (Step 4). ``velocity_standoff_time_s`` becomes
           ``T_r + v_h/a_s``: the existing speed-proportional standoff then
           moves the barrier out by ``v_app * (T_r + T_s)``, which IS ``S_h``.
           **[S]** structure, **[E]** parameterisation.

        3. **The PFL ceiling** (Step 9). ``link_speed_max`` must not exceed
           ``iso_v_pfl``, and ``retreat_cap_max_speed`` must stay strictly below
           ``link_speed_max``.
        """
        if not P.iso_enabled:
            return

        # ── 1. d_safe >= C + Z_d + Z_r ──────────────────────────────────
        d_floor = P.iso_c_intrusion + P.iso_z_depth + P.iso_z_robot
        if P.d_safe < d_floor:
            msg = (
                f'ISO 10218-2:2025 Annex L: d_safe={P.d_safe:.3f} m is below the '
                f'irreducible part of the protective separation distance, '
                f'C + Z_d + Z_r = {P.iso_c_intrusion:.3f} + {P.iso_z_depth:.3f} '
                f'+ {P.iso_z_robot:.3f} = {d_floor:.3f} m.\n'
                f'  This is not a tuning problem. The three admissible '
                f'resolutions, in order:\n'
                f'  (a) demonstrate a detection capability d <= 40 mm for the '
                f'depth pipeline (scripts/iso_constants_measure.py detection) '
                f'and set iso_c_intrusion = 8*(d-14) mm;\n'
                f'  (b) raise d_safe to {d_floor:.3f} m — note this exceeds the '
                f'FR3 reach at the conformant C = 0.85 m, i.e. conformant SSM is '
                f'not achievable in this workspace;\n'
                f'  (c) record a research deviation in franka_experiments/'
                f'SAFETY.md and run with iso_enabled: false, making no ISO '
                f'claim.\n'
                f'  There is no bypass flag. See {P.config_path}')
            self.get_logger().error(msg)
            raise ValueError(msg)

        # ── 2. S_h through the existing velocity standoff ───────────────
        # T_s = v_h/a_s here rather than v_r/a_s: the standoff is evaluated once
        # per rebuild against the OBSTACLE's closing speed, and bounding the
        # robot's own stopping time by the human approach speed is the roadmap's
        # [E] parameterisation, not a term of the standard.
        t_stand = P.iso_t_reaction + P.iso_v_human / max(P.iso_a_stop, 1e-9)
        t_max = 5.0                       # CBF_PARAM_SPEC velocity_standoff_time_s
        m_max = 2.0                       # CBF_PARAM_SPEC velocity_standoff_max
        s_h_max = P.iso_v_human * t_stand
        if t_stand > t_max or s_h_max > m_max:
            self.get_logger().warn(
                f'ISO S_h clamped: T_r + v_h/a_s = {t_stand:.2f} s and '
                f'v_h*(T_r+T_s) = {s_h_max:.2f} m exceed the declared ranges '
                f'({t_max} s / {m_max} m). The standoff will carry LESS than '
                f'S_h — record the shortfall in SAFETY.md.')
        P.enable_velocity_standoff = True
        P.velocity_standoff_time_s = min(t_stand, t_max)
        P.velocity_standoff_max = min(s_h_max, m_max)

        # ── 3. PFL / reduced-speed ceilings (Step 9) ────────────────────
        if P.link_speed_max > P.iso_v_pfl:
            msg = (
                f'ISO 10218-2:2025 Annex M: link_speed_max='
                f'{P.link_speed_max:.3f} m/s exceeds iso_v_pfl='
                f'{P.iso_v_pfl:.3f} m/s, the power-and-force-limited speed. The '
                f'ceiling is not clamped silently — relaunch with '
                f'link_speed_max:={P.iso_v_pfl:.2f} '
                f'retreat_cap_max_speed:={0.9 * P.iso_v_pfl:.2f}, or lower both '
                f'in {P.config_path}. Keep retreat_cap_max_speed strictly below '
                f'link_speed_max.')
            self.get_logger().error(msg)
            raise ValueError(msg)
        if P.retreat_cap_max_speed >= P.link_speed_max:
            msg = (
                f'retreat_cap_max_speed={P.retreat_cap_max_speed:.3f} must stay '
                f'strictly below link_speed_max={P.link_speed_max:.3f}: the '
                f'retreat cap is the inner bound, the speed row the outer one, '
                f'and inverting them makes the outer row unreachable.')
            self.get_logger().error(msg)
            raise ValueError(msg)

        # ── 4. Report what the flag actually changed ────────────────────
        self.get_logger().warn(
            f'ISO 10218 layer ACTIVE (mode={P.iso_mode}) — this is an '
            f'ISO-ALIGNED research configuration, NOT a certified safety '
            f'function. See franka_experiments/SAFETY.md.\n'
            f'  d_safe={P.d_safe:.3f} m >= C+Z_d+Z_r={d_floor:.3f} m '
            f'(C={P.iso_c_intrusion:.3f} Z_d={P.iso_z_depth:.3f} '
            f'Z_r={P.iso_z_robot:.3f})\n'
            f'  S_h via velocity standoff: time_s={P.velocity_standoff_time_s:.3f} s '
            f'max={P.velocity_standoff_max:.3f} m '
            f'(T_r={P.iso_t_reaction:.3f} s, v_h={P.iso_v_human:.2f} m/s, '
            f'a_s={P.iso_a_stop:.2f} m/s^2)\n'
            f'  S_r+S_s via SSM speed rows: '
            f'{"ON" if P.iso_ssm_speed_rows else "off"}\n'
            f'  independent monitor: '
            f'{"ON" if P.iso_monitor_enabled else "off"}  '
            f'link_speed_max={P.link_speed_max:.3f} <= v_PFL={P.iso_v_pfl:.3f} m/s')

    def _warmup(self) -> None:
        """Run every per-tick code path once with dummy data, results discarded.

        Measured in the logs: the first real _qp_tick / _update_constraints after
        startup stalled ~400-800 ms (the tick=442 solve=391 ms event, then an
        830 ms gap), all during pentagon's WARMUP phase with the robot stationary.
        Cause is one-shot lazy cost paid on first use: first Pinocchio FK/Jacobian
        on a never-resolved frame, first _frame_id() cache miss, first OSQP setup
        + lazy library init, cold memory pages. Doing it here moves that cost into
        node construction — where the robot is not moving and a delay has no
        safety/motion consequence — instead of onto the first live control tick.

        Nothing is published (no _pub / _status_pub); the node's real-tick OSQP
        state (_osqp_prob / _prev_nc) is left untouched by using throwaway OSQP
        instances. Any sub-step that fails only logs a warning and is skipped, so
        warm-up can never block node startup.
        """
        t0      = time.perf_counter()
        q0      = np.zeros(NV)
        qdot0   = np.zeros(NV)
        p_dummy = np.array([0.3, 0.0, 0.5])      # plausible workspace point

        # (a) Pinocchio FK + Jacobian internal structures. with_jdot=True so the
        #     Jacobian-time-variation pass (used per real tick now) is also warmed.
        try:
            self._rows._kin.update(q0, qdot0, with_jdot=True)
        except Exception as exc:
            self.get_logger().warn(f'warmup: kin.update failed: {exc}')

        # (c) Populate _fid_cache for every link that can appear as
        #     robot_link_name in MultiLinkDistance (fr3_link0..link8), and
        # (b) warm the point-Jacobian path on the first link that resolves.
        first_fid = None
        for link in (f'fr3_link{i}' for i in range(9)):
            try:
                fid = self._rows._frame_id(link)
                if fid is not None and first_fid is None:
                    first_fid = fid
            except Exception as exc:
                self.get_logger().warn(f"warmup: _frame_id('{link}') failed: {exc}")
        if first_fid is not None:
            try:
                self._rows._kin.point_jacobian(first_fid, p_dummy)   # warms J and J̇ paths
            except Exception as exc:
                self.get_logger().warn(f'warmup: point_jacobian failed: {exc}')
        else:
            self.get_logger().warn('warmup: no robot link resolved — Jacobian path not warmed')

        # (d) Exercise the native-OSQP paths used in _qp_tick for both n_c=0 and
        #     n_c=1 (setup + update(Ax) + solve), on throwaway problems. Also pays
        #     osqp's lazy library-init cost here rather than on the first tick.
        try:
            l0, u0 = build_osqp_bounds(None, None, self._box_lb, self._box_ub)
            prob0 = osqp.OSQP()
            prob0.setup(P=self._P_csc, q=self._qvec, A=build_osqp_A(None, NV, self._n_slack),
                        l=l0, u=u0, warm_start=True,
                        max_iter=self.P.osqp_max_iter, verbose=False)
            prob0.solve()

            G1 = np.zeros((1, self._nx)); G1[0, NV + G_OBS] = -1.0   # dummy row
            h1 = np.array([1.0])
            l1, u1 = build_osqp_bounds(G1, h1, self._box_lb, self._box_ub)
            prob1 = osqp.OSQP()
            prob1.setup(P=self._P_csc, q=self._qvec, A=build_osqp_A(G1, NV, self._n_slack),
                        l=l1, u=u1, warm_start=True,
                        max_iter=self.P.osqp_max_iter, verbose=False)
            prob1.update(q=self._qvec, l=l1, u=u1, Ax=build_osqp_A(G1, NV, self._n_slack).data)
            prob1.solve()
        except Exception as exc:
            self.get_logger().warn(f'warmup: OSQP path failed: {exc}')

        dt_ms = (time.perf_counter() - t0) * 1e3
        self.get_logger().info(
            f'warmup complete in {dt_ms:.1f} ms — one-shot lazy costs paid in '
            f'__init__ (robot stationary), not on the first control tick')

    def _on_joint_state(self, msg: JointState) -> None:
        n2p = dict(zip(msg.name, msg.position))
        n2v = dict(zip(msg.name, msg.velocity))
        try:
            q    = np.array([n2p[n] for n in FR3_JOINTS])
            qdot = np.array([n2v[n] for n in FR3_JOINTS])
        except KeyError:
            return
        prev = self._js
        if (prev is not None
                and np.array_equal(q, prev.q)
                and np.array_equal(qdot, prev.qdot)):
            # Identical to the previous message. Remember when the run STARTED
            # (the previous message's stamp), so the QP thread can age it.
            if self._js_frozen_since is None:
                self._js_frozen_since = prev.stamp
        else:
            self._js_frozen_since = None
        self._js = JointSnap(q, qdot, self._now())
        # Stage 5 extension: sensor stamp (transport diagnostic) and the
        # controlled-delay history (sc_state_delay_s > 0 only).
        self._js_hdr_stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if self._js_hist is not None:
            self._js_hist.push(self._js.stamp, q, qdot)

        # ── DIAGNOSTIC ONLY — realized q̈ estimate (see __init__; NOT control) ─
        # Finite difference of MEASURED q̇ → q̈_real, EMA-smoothed. Δt uses the
        # ROS header stamp (sensor/controller time), NOT receipt wall-time:
        # callback-scheduling jitter would corrupt the derivative (a late
        # callback inflates Δt and deflates the estimate). Guarded to a sane
        # joint_states interval so a dropped/duplicated stamp can't blow it up.
        t_hdr = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if self._diag_qdot_prev is not None and self._diag_t_prev is not None:
            dt = t_hdr - self._diag_t_prev
            if 1e-4 < dt < 0.1:
                raw = (qdot - self._diag_qdot_prev) / dt
                a   = self.P.diag_qddot_alpha
                self._diag_qddot_real = a * self._diag_qddot_real + (1.0 - a) * raw
        self._diag_qdot_prev = qdot
        self._diag_t_prev    = t_hdr

    def _on_task_preview(self, msg: Float64MultiArray) -> None:
        """R6 TPPC: the commander's reference preview (subscribed only with tppc_enabled)."""
        prev = tppc_mod.parse_preview(msg.data)
        if prev is not None:
            self._tppc_prev = (time.monotonic(), prev)   # one atomic assignment

    def _on_qddot_nom(self, msg: Float64MultiArray) -> None:
        data = np.asarray(msg.data, dtype=np.float64)
        if data.shape == (NV,):
            self._nom = NomSnap(data, self._now())

    def _on_qddot_nom_stamped(self, msg) -> None:
        """Stage 5 P1: the stamped nominal. NomSnap keeps the RECEIPT stamp (so
        nom_timeout means what it always meant); the publication stamp is kept
        beside it for the age gate in STEP 2, as the newest two (NomSnap, stamp)
        pairs, swapped in with one assignment BEFORE _nom. The QP tick (another
        thread under the multi-threaded executor) reads _nom first and then the
        pairs, so the NomSnap it holds is one of the two unless two callbacks
        ran inside that window; then the gate says 'none' and the tick brakes
        (conservative, never a wrong stamp)."""
        data = np.asarray(msg.data, dtype=np.float64)
        if data.shape != (NV,):
            return
        pub = float(msg.header.stamp.sec) + 1e-9 * float(msg.header.stamp.nanosec)
        self._nom_stats.on_sample(pub)
        snap = NomSnap(data, self._now())
        self._nom_pub_stamp = ((snap, pub), self._nom_pub_stamp[0])
        self._nom = snap

    def _stamped_nominal_gate(self, now: float, nom) -> bool:
        """Stage 5 P1 STEP 2 gate on the publication age; publishes the diagnostic.

        The publication stamp is the one paired with the very NomSnap this tick
        read (newest two pairs searched); without one the nominal has no
        stamp of its own and is treated as 'none' (rejected).
        """
        P = self.P
        pub = None
        if nom is not None:
            for pair in self._nom_pub_stamp:
                if pair is not None and pair[0] is nom:
                    pub = pair[1]
                    break
        fresh, why, age = nominal_age_gate(
            now, pub, None if nom is None else nom.stamp, max_age=float(P.nom_max_age_s),
            nom_timeout=float(P.nom_timeout), future_tol=float(P.nom_future_tol_s))
        st = self._nom_stats
        st.on_tick(fresh, why)
        if not fresh:
            self.get_logger().warn(
                f'stamped qddot_nom rejected ({why}, age {age * 1e3:.1f} ms) → braking',
                throttle_duration_sec=2.0)
        if self._nom_diag_pub is not None:
            c = st.counts
            self._nom_diag_msg.data = [
                float(now), float(age), float(now - nom.stamp) if nom is not None else float('inf'),
                float(st.interval), 1.0 if fresh else 0.0, float(c['stale']), float(c['future']),
                float(c['receipt_timeout']), float(c['none']), float(st.n_ticks),
                float(st.n_taken), float(st.n_skipped)]
            self._nom_diag_pub.publish(self._nom_diag_msg)
        return fresh

    def _track_input_rate(self, t_cap: float) -> None:
        """Measure the distance stream and re-derive the evidence gates.

        Fed with the CAPTURE stamp, not the receipt time: what the gates count
        is perception measurements, and their spacing is a property of the
        camera profile rather than of this node's scheduling.

        Cheap in the steady state — the estimator answers False until the rate
        moves materially, and it is cooled down on top of that — so this is one
        subtraction per distance message.
        """
        prev = self._prev_dist_stamp
        self._prev_dist_stamp = t_cap
        moved = prev is not None and self._in_rate.add(t_cap - prev)
        if not self._in_rate_logged and self._in_rate.measured_hz is not None:
            self._in_rate_logged = True
            self.get_logger().info(
                f'distance stream at {self._in_rate.measured_hz:.1f} Hz '
                f'(obstacle_input_rate_hz says '
                f'{self._in_rate.nominal_hz:.0f}); v_obs evidence gates: '
                f'{self._rows._min_frames_eff} measurements for the tracked '
                f'velocity, {self._rows._ff_min_frames_eff} for the '
                f'feedforward')
        if not moved:
            return
        hz = self._in_rate.hz
        if self._rows.set_input_rate(hz):
            self.get_logger().warn(
                f'distance stream measured at {hz:.1f} Hz, not the '
                f'{self._in_rate.nominal_hz:.0f} Hz in obstacle_input_rate_hz. '
                f'Evidence gates re-derived to keep their configured SPANS: '
                f'v_obs needs {self._rows._min_frames_eff} measurements, '
                f'feedforward {self._rows._ff_min_frames_eff}',
                throttle_duration_sec=10.0)
        else:
            self.get_logger().info(
                f'distance stream measured at {hz:.1f} Hz '
                f'(obstacle_input_rate_hz says '
                f'{self._in_rate.nominal_hz:.0f}); the evidence gates land on '
                f'the same counts',
                throttle_duration_sec=10.0)

    def _on_distances(self, msg: MultiLinkDistance) -> None:
        P = self.P
        # The four track fields are read UNCONDITIONALLY, even in 'residual'
        # mode. They are cheap (one Vector3 and one 9-vector already in the
        # message) and reading them here rather than behind the mode switch
        # means the diagnostic line can report what the tracker is saying while
        # the barrier is still driven by the residual — which is exactly how the
        # two get compared on hardware before the source is flipped.
        # A publisher that knows nothing about tracking sends zeros, and zeros
        # are the documented "no track" state that contributes nothing.
        #
        # The control-point label comes from perception_msgs.labelled_links,
        # the ONE definition of the convention — the publisher annotates
        # skip_keys through the same function. It is positional over every
        # entry, invalid ones included, and the label is carried on
        # Obstacle.cp_label rather than rebuilt inside the ConstraintBuilder,
        # which is what used to make it depend on which rows survived the
        # builder's filters. See that function for what went wrong.
        parsed = []
        shadows = []
        for cp_label, ld in labelled_links(msg):
            # ── Self-Shadow Barrier ────────────────────────────────────────
            # BEFORE the `ld.valid` gate, deliberately. `valid` is a statement
            # about the OBSTACLE measurement, and the frame SSB exists for is
            # exactly the one where there is no obstacle measurement: a hand
            # entirely inside the dilated silhouette produces no obstacle pixel
            # at all, so every entry of that frame is `valid = False` while the
            # shadow is the only thing the barrier has. Gating the shadow on
            # the obstacle's validity would discard it precisely then.
            #
            # `getattr` because an installed franka_msgs may predate the
            # fields; the default is False, which contributes no row.
            if getattr(ld, 'shadow_valid', False):
                shadows.append(Shadow(
                    cp_label=cp_label,
                    link=ld.robot_link_name,
                    d=float(ld.shadow_distance),
                    pr=np.array([ld.closest_point_robot.x,
                                 ld.closest_point_robot.y,
                                 ld.closest_point_robot.z]),
                    ph=np.array([ld.shadow_point.x, ld.shadow_point.y,
                                 ld.shadow_point.z]),
                    front_m=float(getattr(ld, 'shadow_front_m', 0.0))))
            if not ld.valid:
                continue
            parsed.append(Obstacle(
                link=ld.robot_link_name,
                d=float(ld.distance),
                pr=np.array([ld.closest_point_robot.x,
                             ld.closest_point_robot.y,
                             ld.closest_point_robot.z]),
                ph=np.array([ld.closest_point_human.x,
                             ld.closest_point_human.y,
                             ld.closest_point_human.z]),
                conf=float(ld.confidence),
                v_vec=np.array([ld.obstacle_velocity.x,
                                ld.obstacle_velocity.y,
                                ld.obstacle_velocity.z]),
                frames_seen=int(ld.frames_seen),
                vel_cov=np.asarray(ld.velocity_covariance,
                                   dtype=np.float64).reshape(3, 3),
                track_id=int(ld.track_id),
                cp_label=cp_label,
                **self._latency_fields(ld),
                **self._range_field(ld),
            ))
        items = tuple(parsed)
        now = self._now()
        # Capture time, with a plausibility guard: an unset header stamp reads
        # as 0.0 and would make Δt ≈ 1.8e9 s, silently zeroing every velocity
        # estimate; a clock skew the other way would make Δt negative. Accept it
        # only when it sits in a sane window behind `now`, else fall back to the
        # receipt time (which reproduces the pre-fix behaviour exactly).
        t_cap = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        age = now - t_cap
        if not (-P.distance_capture_skew_tol < age < P.distance_capture_age_max):
            if t_cap != 0.0 or self._cap_warned is False:
                self.get_logger().warn(
                    f'per_link_distances header stamp implausible '
                    f'(age={age:.3f} s) → falling back to receipt time; '
                    f'v_obs keeps the pre-fix jitter',
                    throttle_duration_sec=5.0)
                self._cap_warned = True
            t_cap = now
        self._diag_cap_age = age
        self._obs = ObstacleSnap(items, now, t_cap, shadows=tuple(shadows))
        self._track_input_rate(t_cap)

        # ── Empty-frame run (roadmap Step 7) ────────────────────────────
        # Perception keeps publishing (the heartbeat is deliberate — it is how a
        # consumer tells "nothing near" from "perception dead"), so an empty
        # frame does NOT age `obs` and does NOT trip the staleness check. That
        # is correct when nothing is nearby and wrong when something was: the
        # arm then runs with zero obstacle rows against an obstacle that was
        # inside the active zone one frame ago, and nothing anywhere says so.
        #
        # The memory is what makes this cheap: remember whether the last
        # NON-EMPTY frame was close, and fault only on a run of empty frames
        # that follows one. An empty run after a far-away frame is just an empty
        # scene and costs nothing.
        if items:
            self._empty_since = None
            self._empty_faulted = False
            d_min = min((ob.d for ob in items), default=float('inf'))
            self._empty_close = d_min < P.zone_r_active * P.d_safe
        elif self._empty_since is None:
            self._empty_since = now

    @staticmethod
    def _latency_fields(ld) -> dict:
        """The three latency-compensation fields of a LinkDistance, or an empty
        dict when the message package predates them (the Obstacle defaults are
        then None and the term evaluates to its velocity-only floor)."""
        if not hasattr(ld, 'obstacle_acceleration'):
            return {}
        return dict(
            a_vec=np.array([ld.obstacle_acceleration.x,
                            ld.obstacle_acceleration.y,
                            ld.obstacle_acceleration.z]),
            pos_cov=np.asarray(ld.position_covariance, dtype=np.float64).reshape(3, 3),
            pv_cov=np.asarray(ld.position_velocity_covariance,
                              dtype=np.float64).reshape(3, 3))

    @staticmethod
    def _range_field(ld) -> dict:
        """``{'range_m': ...}`` from a LinkDistance, or an empty dict when the
        message package predates the field (Obstacle.range_m then stays
        None and enable_sensor_range_uncertainty's term evaluates to 0.0) or
        when this entry did not carry a raw range (the 0.0 wire sentinel —
        see LinkDistance.range_m)."""
        if not hasattr(ld, 'range_m') or ld.range_m <= 0.0:
            return {}
        return dict(range_m=float(ld.range_m))

    # ═════════════════════════════════════════════════════════════════════
    #  Perception rate (50 Hz) — geometry only; Pinocchio lives here
    # ═════════════════════════════════════════════════════════════════════

    def _update_constraints(self) -> None:
        js, obs = self._js, self._obs
        if js is not None and obs is not None:
            self._con = self._rows.build(js, obs, self._now())

    def _elevate_thread_priority(self) -> None:
        """Put *only* the calling (QP) thread on SCHED_FIFO, if asked to.

        DEFAULT OFF since 2026-11-07 (``qp_thread_fifo_prio: 0``), because on a
        GIL'd interpreter this elevation is a PRIORITY INVERSION and it cost
        rate rather than buying it. The FIFO thread cannot run without the GIL,
        and the threads that must hand the GIL over -- grp_io, which delivers
        joint states, and grp_perc, which rebuilds the rows -- are SCHED_OTHER,
        so the kernel keeps preferring a thread that is blocked on a lock the
        threads it outranks are holding. Measured in this container (July 2026):
        ~46 Hz with the elevation against ~70 Hz with `ulimit -r 0`, with
        `_qp_tick gap` warnings up to 900 ms. Every run of the 11-06 campaign
        logged "elevated to SCHED_FIFO prio 50" and achieved ~90 Hz against the
        100 Hz it asked for; OPEN_ISSUES S6 measures 30-56 Hz against 300 Hz
        requested and had already ruled out the solver (0.25 ms), the clock,
        input starvation, core count and the GUI. A blocked-not-saturated
        filter at 49 % CPU is what a priority inversion looks like.

        Raising the WHOLE process is the coherent alternative (`chrt -f 50` in
        the launch wrapper, or an `rtprio` rlimit plus a single-threaded design)
        because then no thread of it outranks another. That is a launch-side
        change, not this node's to make.

        Set ``qp_thread_fifo_prio`` to a positive priority to restore the old
        behaviour for an A/B.

        On Linux, scheduling policy/priority are per-thread and sched_setscheduler
        targets a kernel TID; passing threading.get_native_id() (this thread's
        TID) elevates ONLY this thread — the grp_io / grp_perc executor threads
        keep default scheduling. Must be called from inside the QP callback, not
        __init__: the executor spawns the per-group thread only after spin().

        Priority 50 (mid SCHED_FIFO range) deliberately leaves headroom above it
        for the real 1 kHz robot controller, which must outrank this Python node.
        Degrades gracefully: if the process may not raise its RT priority the
        node keeps running at default scheduling (logs a warning, no crash).

        Privilege comes from an RTPRIO rlimit, NOT a capability: this is the same
        real-time setup libfranka already requires. With the user in a `realtime`
        group and /etc/security/limits.conf granting
            @realtime  -  rtprio  99
            @realtime  -  memlock unlimited
        an unprivileged process may call sched_setscheduler(SCHED_FIFO, prio) for
        any prio ≤ the soft RTPRIO limit — no CAP_SYS_NICE, no root. Prefer this
        over `setcap cap_sys_nice+ep` on the interpreter: file caps mark python3
        as AT_SECURE, which strips LD_LIBRARY_PATH/PYTHONPATH and breaks ROS 2's
        env-based library/package discovery. Verify the limit with `ulimit -r`
        (already confirmed 99 on this machine). Do NOT request root here.
        """
        prio = int(getattr(self.P, 'qp_thread_fifo_prio', 0))
        if prio <= 0:
            self.get_logger().info(
                '_qp_tick thread left at default scheduling '
                '(qp_thread_fifo_prio=0): a single SCHED_FIFO thread in a GIL\'d '
                'process inverts against the io/perception threads that feed it '
                '— see OPEN_ISSUES S6. Elevate the whole process instead.')
            return
        try:
            tid = threading.get_native_id()          # this QP thread's kernel TID
            os.sched_setscheduler(tid, os.SCHED_FIFO, os.sched_param(prio))
            self.get_logger().info(
                f'_qp_tick thread (tid={tid}) elevated to SCHED_FIFO prio {prio}')
        except PermissionError:
            self.get_logger().warn(
                'Cannot set SCHED_FIFO (RTPRIO rlimit too low) — _qp_tick runs '
                'at default scheduling. Add the user to the `realtime` group and '
                'set `rtprio 99` in /etc/security/limits.conf (same setup as '
                'libfranka); check with `ulimit -r`.')
        except Exception as exc:
            self.get_logger().warn(f'_elevate_thread_priority failed: {exc}')

    # ═════════════════════════════════════════════════════════════════════
    #  Control rate (100 Hz) — read snapshots, solve, publish
    # ═════════════════════════════════════════════════════════════════════

    def _qp_tick(self) -> None:
        P = self.P
        if not self._priority_set:                      # one-shot, needs the
            self._priority_set = True                   # executor's own thread
            self._elevate_thread_priority()
        self._watch_tick_gap()
        # NaN = "not measured" for every path that returns before the solve
        # (ISO stop, no joint state, stale geometry). Reset HERE and not beside
        # the computation, or an early return republishes the previous tick's
        # residuals as if they described this command.
        self._diag_viol_raw[:] = float('nan')
        self._diag_viol_relaxed[:] = float('nan')

        js = self._js
        if js is None:
            return
        now = self._now()
        delta_eff = self._slew_delta(now)

        # ── STEP 0: the ISO layer's stop, above every other branch ──────
        # Ahead of the staleness policy on purpose: when the independent monitor
        # says the separation-distance bound was crossed, there is nothing for
        # the rows to contribute — they are the mechanism that just failed to
        # keep the arm on the right side of it. So the rows are skipped entirely
        # and the arm brakes on q̇ with the stop profile's own time constant,
        # through the SAME box_only_solve the QP fallback ladder uses, so the
        # state box still clips it to ±decel_max.
        #
        # NOT zeros. q̈ = 0 reads as "hold this velocity" all the way down the
        # chain, and with gravity added by the firmware a zero TORQUE is
        # coasting: the arm would sail through the stop it was just told to make.
        # This is the same lesson the joint-state-stale branch below records,
        # and it has been measured twice on this hardware.
        if self._iso_stop_active(now):
            if not self._iso_was_latched:
                self._iso_was_latched = True
                self.get_logger().error(
                    'ISO SSM stop active → braking on q̈ = −q̇/iso_stop_tau '
                    f'(tau={P.iso_stop_tau:.3f} s), CBF rows skipped. '
                    'NON-SAFETY-RATED: this is not a protective stop.')
            qddot_stop = np.clip(-js.qdot / P.iso_stop_tau, self._lb, self._ub)
            self._qvec[:NV] = -qddot_stop
            self._box_lb[:NV], self._box_ub[:NV] = self._lb, self._ub
            x = box_only_solve(self._P_csc, self._qvec, self._box_lb,
                               self._box_ub, max_iter=P.osqp_max_iter)
            if x is None:
                x = np.concatenate([qddot_stop, np.zeros(self._n_slack)])
            self._fallback_count[OSQP_LEVEL_BRAKE] += 1
            self._last_level = OSQP_LEVEL_BRAKE
            self._publish(x[:NV])
            self._publish_status(0, 0.0, fault=1.0, n_act=0)
            return
        if self._iso_was_latched:
            self._iso_was_latched = False
            self.get_logger().warn('ISO SSM stop cleared → filtering resumed')

        # ── STEP 1: is the state usable at all? ─────────────────────────
        # Both failures degrade to braking on the last known q̇. Zeros would
        # NOT: q̈ = 0 reads as "hold this velocity" all the way down the chain,
        # so the arm coasts through the outage — measured, twice, ending in a
        # joint_velocity_violation reflex.
        if now - js.stamp > P.joint_state_timeout:
            self.get_logger().error('joint state stale → braking on last known q̇',
                                    throttle_duration_sec=0.5)
            self._publish(np.clip(-P.k_brake * js.qdot, self._lb, self._ub))
            self._publish_status(0, 0.0, fault=1.0, n_act=0)
            return
        qdot = js.qdot
        js_frozen = self._joint_state_frozen(now, qdot)

        # ── STEP 2: the nominal command we are filtering ────────────────
        nom = self._nom
        fresh_nom = nom is not None and now - nom.stamp < P.nom_timeout
        if self._nom_stamped:
            fresh_nom = self._stamped_nominal_gate(now, nom)
        if not fresh_nom:
            self.get_logger().warn('qddot_nom stale → braking',
                                   throttle_duration_sec=2.0)
        qddot_nom = nom.qddot if fresh_nom else -P.k_brake * qdot
        # The task's OWN command, before any bias this filter adds — the
        # livelock test needs to know what the commander wanted, not what the
        # filter has already talked itself into.
        nom_raw = np.array(qddot_nom, copy=True)
        if js_frozen:
            qddot_nom = -P.k_brake * qdot           # overrides even a fresh one

        # ── STEP 3: the CBF rows, and their right-hand side ─────────────
        # The rows themselves were built at 50 Hz; only their RHS is refreshed
        # here, with this tick's q̇.
        con, obs = self._con, self._obs
        G = h_qp = None
        n_c = n_active = 0
        fault = 0.0
        # Checked BEFORE the row branch, not after: with joint-limit rows on, a
        # run of empty distance frames still produces a non-empty, perfectly
        # fresh snapshot — of joint-limit rows only. That snapshot would take
        # the first branch and the filter would sail past the fault with no
        # obstacle row in the QP, which is the exact state this detects.
        empty_fault = self._empty_frame_fault(now)
        if js_frozen:
            fault = 1.0                             # blind: no rows, brake
        elif empty_fault:
            # Same degradation as a stale frame, for the same reason: the
            # barrier has no obstacle geometry and must not pass the nominal
            # through.
            qddot_nom = -P.k_brake * qdot
            fault = 1.0
        elif con is not None and now - con.t_dist < P.distance_timeout:
            if self._sc_tick is not None:
                con = self._sc_refresh(con, js, now)
            else:
                self._diag_sc_age = now - float(getattr(con, 'state_stamp', float('nan')))
            if self._timing_pub is not None:
                self._diag_tick_con = con
            n_c, G = con.A.shape[0], con.G
            n_active = int(np.count_nonzero(con.h_bar < 0.0))
            self._smooth_qdot(qdot)
            # k0/k1 stay the scalars here; the snapshot's per-row gains take
            # over inside build_row_rhs when the zone ladder put them there.
            h_qp, self._diag_caps = build_row_rhs(
                con, qdot, self._qdot_cbf, k0=P.k0_cbf, k1=P.k1_cbf,
                retreat_horizon=P.retreat_cap_horizon_s,
                speed_horizon=P.link_speed_horizon_s)
        elif obs is not None and now - obs.stamp > P.distance_timeout:
            # Perception was received once and has since gone stale — a failure
            # of the channel that feeds the barrier must degrade toward MORE
            # conservative, never toward silent passthrough. (Obstacles merely
            # out of range keep obs fresh, so they do not land here.)
            qddot_nom = -P.k_brake * qdot
            fault = 1.0
            self.get_logger().warn('distance stale → braking fallback (CBF inactive)',
                                   throttle_duration_sec=2.0)

        # ── STEP 3a: the zone ladder's task switch ──────────────────────
        # Below zone_r_priority*d_safe the trajectory starts giving way, and
        # below zone_r_hold*d_safe it gives way entirely: the nominal is faded into a
        # braking command so the arm sheds its speed and holds station instead
        # of pursuing a path that leads into something.
        #
        # Faded into BRAKING, not into zero. A zero nominal makes the QP
        # minimise ‖q̈‖², whose unconstrained solution is q̈ = 0 — "hold this
        # velocity", i.e. the arm coasts into the obstacle at whatever speed it
        # already had. That is the exact failure the joint-state-stale branch
        # above documents, and it is why "stop" here is a command and not an
        # absence of one.
        #
        # This is NOT a freeze. The CBF rows are untouched and keep their full
        # authority, so an obstacle that goes on closing is still pushed away
        # from; only the TASK is switched off. That distinction is load-bearing
        # for a 5 cm boundary read by a depth sensor whose calibration residual
        # measured 4.2 cm with 4.2 cm of spread: a latch there would fire on
        # noise, and a frozen arm is the wrong answer to a limb still moving.
        #
        # Placed BEFORE the three evasion biases on purpose. Those biases are
        # avoidance, not task, and attenuating them in the zone where avoidance
        # matters most would be precisely backwards.
        w_task = 1.0
        # zone_task_fade_enabled (SHP-1 switch, default false since 2026-11-24): false skips
        # this blend only; the row gains and slack multipliers come from the
        # constraint builder's own ladder and are untouched.
        if self._zones is not None and P.zone_task_fade_enabled:
            # Global gap, not per row: there is one trajectory to switch off.
            # inf on every braking path — n_c is 0 there while `con` still
            # holds the last snapshot, and the nominal is ALREADY the braking
            # command, so a second opinion off stale geometry would only fight
            # it. The ramp still advances, so the task fades back in normally
            # once rows return.
            d_zone = (float(con.d_obs_min) if (n_c > 0 and con is not None)
                      else float('inf'))
            w_task = self._zones.task_weight(d_zone, self._dt_qp)
            if w_task < 1.0:
                qddot_nom = (w_task * qddot_nom
                             + (1.0 - w_task) * (-P.k_brake * qdot))
                if w_task <= 0.0 and not self._zone_held:
                    self.get_logger().warn(
                        f'ZONE hold: obstacle at {d_zone:.3f} m < '
                        f'{self._zones.bounds[0]:.3f} m → trajectory suspended, barrier '
                        f'rows keep full authority (resumes over '
                        f'{P.zone_resume_s:.1f} s once it clears)')
                    self._zone_held = True
            if w_task >= 1.0 and self._zone_held:
                self.get_logger().info('ZONE hold released → trajectory resumed')
                self._zone_held = False

        # ── STEP 3a+: the state governor's task switch ──────────────────
        # Same lever as 3a, different reason. The ladder asks "is something
        # coming at me"; this asks "can I still do what I am being told". A
        # joint about to cross its firmware velocity envelope, a collapsing
        # sigma_min, a closing self-collision gap: each makes the nominal
        # infeasible on its own, with no obstacle involved, and the answer to an
        # infeasible demand is to stop making it — not to push harder against
        # the constraint that is refusing it.
        #
        # Multiplied into w_task rather than min()'d with it: the two switches
        # are independent and a product is the only combination where each
        # keeps its full effect regardless of the other's state.
        #
        # Placed with 3a and BEFORE the evasion biases, for the reason 3a gives:
        # those are avoidance, not task, and attenuating avoidance is backwards.
        # Note what this does NOT do: it does not touch the rows, the slack
        # prices, or /cbf_status. See utils/state_governor.py.
        self._gd = None
        gov_src = self._gov if self._gov is not None else self._gov_shadow
        if gov_src is not None:
            # sigma and d_sc come from the 50 Hz rebuild; the velocity margin is
            # computed here from THIS tick's state. Gated on n_c > 0, the same
            # test the ladder uses for d_zone and for the same reason: on every
            # braking path `con` still holds the last snapshot, and governing off
            # geometry the QP itself has already refused to use would only add a
            # second opinion formed on stale data. The velocity term is ungated —
            # it reads js, which STEP 1 has already established is fresh.
            #
            # Note the fade is arithmetically inert on those paths anyway: the
            # nominal IS -k_brake*qdot there, and fading a braking command into a
            # braking command is the identity. The gate is about the ramp state
            # and the diagnostic, not about the command.
            snap = con if n_c > 0 and con is not None else None
            applied = self._gov is not None
            sigma_in = (getattr(self._rows, 'diag_sigma', None)
                        if snap is not None else None)
            d_sc_in = (snap.d_sc_min if snap is not None else None)
            gov = gov_src.weight(
                q=js.q, qdot=qdot,
                sigma=sigma_in,
                d_sc=d_sc_in,
                dt=self._dt_qp)
            if applied:
                self._diag_gov = gov
            nom_before = qddot_nom
            nom_gov = qddot_nom
            mode, rows_dir = 0, None
            fix = P.state_governor_mode_fix
            if gov.w < 1.0:
                fam = None
                if P.state_governor_directional and snap is not None:
                    if gov.binding in ('sing', 'sc'):
                        fam = gov.binding
                    elif fix and gov.binding == '-' and self._gov_dir_family is not None:
                        fam = self._gov_dir_family      # config C, D1: ramp of a directional event
                if fam is not None:
                    grp = G_SING if fam == 'sing' else G_SC
                    idx = np.flatnonzero(snap.group == grp)
                    if idx.size:
                        rows_dir = snap.A[idx]
                if fix and rows_dir is None and fam is not None and gov.binding == '-':
                    # config C, D1: ramping back from a directional event whose rows are gone
                    # (margin clear): the task was never faded as a whole, so nothing to restore.
                    mode = 3
                elif rows_dir is not None:
                    # Directional fade: only the part of the nominal that drives the binding margin DOWN
                    # (a . q_ddot < 0 on that family's rows) is removed, and only the part of the velocity
                    # heading that way is braked. The rest of the task keeps running, so a pose the task
                    # itself would leave (joint 6 folded against link 5, sigma_min low) is left instead of
                    # held by the very fade that is meant to protect it.
                    nom_gov = directional_fade(qddot_nom, qdot, rows_dir, 1.0 - gov.w, P.k_brake)
                    mode = 2
                    if fix and gov.weights[0] < 1.0:
                        # config C, D2: the velocity term keeps its own scalar fade
                        w_v = gov.weights[0]
                        nom_gov = w_v * nom_gov + (1.0 - w_v) * (-P.k_brake * qdot)
                else:
                    nom_gov = (gov.w * qddot_nom
                               + (1.0 - gov.w) * (-P.k_brake * qdot))
                    mode = 1
            if gov.w >= 1.0:
                self._gov_dir_family = None
            elif mode == 2 and gov.binding in ('sing', 'sc'):
                self._gov_dir_family = gov.binding
            elif mode == 1 and gov.binding == 'vel':
                self._gov_dir_family = None
            if applied and gov.w < 1.0:
                qddot_nom = nom_gov
                if mode == 1:
                    w_task *= gov.w
                if gov.w <= 0.0 and not self._gov_held:
                    self.get_logger().warn(
                        f'GOVERNOR hold: {gov.binding} margin exhausted '
                        f'(vel={gov.margins[0]:+.3f} rad/s, '
                        f'sigma={gov.margins[1]:+.3f}, '
                        f'd_sc={gov.margins[2]:+.3f} m) → trajectory suspended, '
                        f'rows keep full authority '
                        f'(resumes over {P.governor_resume_s:.1f} s)')
                    self._gov_held = True
            if applied and gov.w >= 1.0 and self._gov_held:
                self.get_logger().info('GOVERNOR hold released → trajectory resumed')
                self._gov_held = False
            if self._gov_diag_pub is not None:
                try:
                    self._gd = self._gov_diag_row(
                        now, applied, gov, mode, snap, rows_dir, sigma_in, d_sc_in,
                        js.q, qdot, nom_before, nom_gov, n_c)
                except Exception as exc:    # noqa: BLE001 — diagnostics never stop the loop
                    self.get_logger().warn(f'state_governor_diag failed: {exc}',
                                           throttle_duration_sec=5.0)
        self._diag_w_task = w_task

        # ── STEP 3b: steer around, not just away from, a close obstacle ─
        # Bias only, on the QP's TARGET — every G/h row above is untouched, so
        # this cannot loosen the safety guarantee, only shift which feasible
        # q̈ the solver prefers. See cbf_qp_assembly.tangential_bias.
        #
        # Two smoothing layers, deliberately at two different rates:
        # tangential_bias() itself already blends its two direction sources
        # continuously (no per-tick hard switch); THIS EMA additionally
        # smooths the resulting vector ACROSS ticks, because even a smoothly
        # blended bias still rotates with âᵢ as the arm moves and with which
        # rows are engaged — unfiltered, that showed up on hardware as visible
        # oscillation.
        #
        # Gated on n_c > 0, which is set ONLY on the branch that actually built
        # rows from a fresh snapshot. That gate is load-bearing: on every
        # braking path above (state frozen, perception stale) n_c stays 0 while
        # `con` still holds the LAST snapshot, so an ungated call would steer
        # sideways off stale geometry at exactly the moment the filter has
        # decided it is blind. Braking stays pure. The EMA still runs on those
        # ticks, so the bias FADES OUT instead of freezing at whatever it was
        # when the feed died.
        a_tan = self._a_tan
        if n_c > 0:
            tan_diag: dict = {}
            raw_bias = (tangential_bias_vec if 'o7' in self._copts else tangential_bias)(
                qddot_nom, self._qdot_cbf, con, gain=P.cbf_tangential_gain,
                engage_margin=P.cbf_tangential_engage_margin,
                max_bias=P.cbf_tangential_max_bias, diag=tan_diag)
            self._tan_bias *= a_tan
            self._tan_bias += (1.0 - a_tan) * raw_bias
            qddot_nom = qddot_nom + self._tan_bias
            # Report what was ADDED (post-EMA), not what the function returned:
            # with alpha 0.9 the two differ by ~100 ms of history, and the arm
            # is moved by the former. build() zeroed these at the top of this
            # tick, so nothing here can be stale.
            self._rows.diag_tan     = float(np.linalg.norm(self._tan_bias))
            self._rows.diag_tan_raw = float(tan_diag.get('raw', 0.0))
            self._rows.diag_tan_n   = int(tan_diag.get('n', 0))
            self._rows.diag_tan_row = str(tan_diag.get('row', '-'))
            self._rows.diag_tan_mix = float(tan_diag.get('mix', 0.0))
        else:
            self._tan_bias *= a_tan

        # ── STEP 3b': go AROUND the closest obstacle (utils.go_around) ────
        # Side chosen once and held, two-sided low-gain speed loop, weight and
        # bias rate limited (jerk bound), and the task's push INTO the obstacle
        # removed while engaged. Blind / nothing nearby (n_c == 0 or no
        # geometry): Jp=None, so everything fades out at the rate limits.
        if P.enable_go_around:
            geom_ok = n_c > 0 and con is not None and con.around_geom is not None
            h_a, Jp_a, n_a, _lbl = (con.around_geom if geom_ok
                                    else (float('inf'), None, None, '-'))
            ga_diag: dict = {}
            ga_bias, ga_cut = go_around_step(
                self._around, qddot_nom, self._qdot_cbf, Jp_a, n_a, h_a, self._dt_qp,
                engage_margin=P.go_around_engage_margin, speed=P.go_around_speed,
                gain=P.go_around_gain, max_accel=P.go_around_max_accel,
                max_bias=P.go_around_max_bias, horizon_s=P.go_around_horizon_s,
                damping=P.go_around_damping, turn_tau=P.go_around_turn_tau,
                release_factor=P.go_around_release_factor,
                max_jerk=P.go_around_max_jerk, push_cut=P.go_around_push_cut,
                diag=ga_diag)
            qddot_nom = qddot_nom + ga_bias + ga_cut
            self._rows.diag_ga = float(np.linalg.norm(ga_bias))
            self._rows.diag_ga_w = float(ga_diag.get('w', 0.0))
            self._rows.diag_ga_vt = float(ga_diag.get('vt', 0.0))
            self._rows.diag_ga_head = int(ga_diag.get('head_on', 0))

        # ── STEP 3b'' (R6, opt-in): Task-Preserving Predictive Circulation v0 ──
        # Same contract as the go-around above (QP target only, rate-limited,
        # fades out when blind or when the task preview is stale).
        ts_pre = qddot_nom
        ts_log = getattr(self, '_ts_log', False)          # tests' stubs predate the campaign
        ts_shadow = getattr(self, '_ts_shadow', False)
        ts_bias = None
        if P.tppc_enabled or ts_shadow:
            geom = (con.tppc_geom if (n_c > 0 and con is not None) else None)
            prev = None
            if self._tppc_prev is not None and (time.monotonic() - self._tppc_prev[0]
                                                <= P.tppc_preview_max_age_s):
                prev = self._tppc_prev[1]
            tp_diag: dict = {}
            if self._tppc_rollout:
                v2 = self._tppc_v2
                qddot_nom = qddot_nom + tppc_mod.tppc_step_v2(
                    self._tppc, v2, qddot_nom, js.q, self._qdot_cbf, geom, prev, self._dt_qp, now,
                    lo=self._lb, hi=self._ub, qd_max=self._qdot_max, q_lo=self._q_min, q_hi=self._q_max,
                    period=P.tppc_v2_period_s, horizon=P.tppc_v2_horizon_s, steps=P.tppc_v2_steps,
                    hysteresis=P.tppc_v2_hysteresis, dwell=P.tppc_v2_dwell_s,
                    d_safe=P.d_safe, r_o=P.tppc_obstacle_radius, h_e=P.tppc_engage_margin,
                    h_cut=P.tppc_cut_margin, h_commit=P.tppc_commit_margin, k_c=P.tppc_gain,
                    v_c=P.tppc_speed, a_max=P.tppc_max_accel, max_bias=P.tppc_max_bias,
                    max_jerk=P.tppc_max_jerk, damping=P.tppc_damping, turn_tau=P.tppc_turn_tau,
                    diag=tp_diag)
                self._rows.diag_tppc_v2 = (
                    f'{tppc_mod.POLICIES[v2.k] if v2.k >= 0 else "-"}/'
                    + (','.join(f'{c:+.2f}' for c in v2.costs) if v2.costs is not None else '-'))
                self.get_logger().info(
                    f'TPPCV2 runs={v2.runs} ms_mean={v2.ms_sum / max(v2.runs, 1):.2f} '
                    f'ms_max={v2.ms_max:.2f} switches={v2.switches} '
                    f'picks={dict(zip(tppc_mod.POLICIES, v2.picks or [0] * 4))}',
                    throttle_duration_sec=2.0)
            elif getattr(self, '_circ_mode', None) is not None:
                # TPPC v3/v4/v5 (unified campaign): v0's engagement and (v3/v4) tangent, NO bias on q̈_nom;
                # circulation enters the QP in _solve (row / objective). qddot_nom is left untouched here.
                self._circ_tick = self._circ_step(geom, prev, con, js.q, tp_diag)
            else:
                ts_bias = tppc_mod.tppc_step(
                    self._tppc, qddot_nom, self._qdot_cbf, geom, prev, self._dt_qp,
                    d_safe=P.d_safe, r_o=P.tppc_obstacle_radius, h_e=P.tppc_engage_margin,
                    h_cut=P.tppc_cut_margin, h_commit=P.tppc_commit_margin, k_c=P.tppc_gain,
                    v_c=P.tppc_speed, a_max=P.tppc_max_accel, max_bias=P.tppc_max_bias,
                    max_jerk=P.tppc_max_jerk, damping=P.tppc_damping, turn_tau=P.tppc_turn_tau,
                    diag=tp_diag)
                if P.tppc_enabled:              # shadow (tppc_study_shadow): computed, never added
                    qddot_nom = qddot_nom + ts_bias
            if ts_log:
                self._ts_tick = dict(pre=np.array(ts_pre, dtype=np.float64), geom=geom, prev=prev,
                                     tdiag=dict(tp_diag), t_hat=(None if self._tppc.t is None
                                                                 else self._tppc.t.copy()),
                                     jd=(con.tppc_jd if con is not None else None),
                                     circ=(None if getattr(self, '_circ_mode', None) is None
                                           else self._circ_tick))
        if ts_log and not (P.tppc_enabled or ts_shadow):
            self._ts_tick = dict(pre=np.array(ts_pre, dtype=np.float64), geom=None, prev=None, tdiag={},
                                 t_hat=None, jd=None)
        if ts_log:
            self._ts_tick['bias'] = None if ts_bias is None else np.array(ts_bias, dtype=np.float64)
        if P.tppc_enabled:
            self._rows.diag_tppc_on = True
            self._rows.diag_tppc_w = float(tp_diag.get('w', 0.0))
            self._rows.diag_tppc_hhat = float(tp_diag.get('h_hat', float('inf')))
            self._rows.diag_tppc_vt = float(tp_diag.get('vt', 0.0))
            self._rows.diag_tppc_src = str(tp_diag.get('src', '-'))
            if self._tppc_row:
                self._tppc_rowinfo = tppc_mod.circulation_row(
                    self._tppc, geom, (con.tppc_jd if con is not None else None), self._qdot_cbf,
                    k_c=P.tppc_gain, v_c=P.tppc_speed, a_max=P.tppc_max_accel)
                if self._tppc_rowinfo is not None:
                    self._tppc_rowinfo['tprog'] = tppc_mod.task_progress_cos(self._tppc.t, prev)

        # ── STEP 3c: get OUT OF THE WAY when backing off cannot work ────
        # The tangential bias above uses the directions the barrier leaves
        # free, from the arm's own intent. This one answers a different
        # question: the acceleration box says the robot CANNOT null this
        # closing rate before the gap reaches zero, so backing off along n̂ is
        # not a solution however hard it is pushed — and the tracked obstacle
        # VELOCITY says which way to step aside instead. See utils.cbf_evasion.
        #
        # Also a bias on q̈_nom, so every row above stays exactly as binding as
        # it was and the QP cannot be made infeasible by it.
        #
        # Same n_c > 0 gate and same EMA structure as the tangential bias, for
        # the same two reasons: never steer off stale geometry on a braking
        # path, and fade out rather than freeze when the feed dies. Its own
        # accumulator, because the two engage on different triggers and must be
        # able to decay independently.
        if n_c > 0 and con is not None and con.esc_bias is not None:
            self._esc_bias *= a_tan
            self._esc_bias += (1.0 - a_tan) * con.esc_bias
            qddot_nom = qddot_nom + self._esc_bias
        else:
            self._esc_bias *= a_tan

        # ── STEP 3d: step aside when the obstacle cannot be OUTRUN ──────
        # The closed-form retreat authority (velocity box along n̂) says the
        # point cannot separate as fast as the obstacle closes, so the bias
        # rotates the target toward the fastest direction ⟂ v_obs. Its own,
        # FASTER EMA: the situation it answers is over in a few hundred ms,
        # and the 100 ms constant of the tangential filter would spend most
        # of that ramping up. Same gate, same fade-out as the two above.
        a_o = self._a_outrun
        if n_c > 0 and con is not None and con.outrun_bias is not None:
            self._outrun_bias *= a_o
            self._outrun_bias += (1.0 - a_o) * con.outrun_bias
            qddot_nom = qddot_nom + self._outrun_bias
        else:
            self._outrun_bias *= a_o

        # ── STEP 3e: livelock escape ────────────────────────────────────
        # The detector is fed from the PREVIOUS tick's outcome (how much the
        # QP bent the nominal) and this tick's joint speed; the direction is
        # the snapshot's nullspace-projected lateral. Bias on the objective.
        if P.enable_livelock_escape:
            # "Blocked" means the task WANTS to move and the QP is taking that
            # away. Both halves are needed: an arm parked at its goal beside a
            # violated barrier also has a large ‖q̈_safe − q̈_nom‖ (the barrier
            # is pushing it off the goal), and nudging THAT sideways is
            # unexplained motion, not an escape — measured in the noisy-static
            # scenario, where it fired with the arm holding still on target.
            blocked = (n_c > 0 and con is not None and con.livelock_dir is not None
                       and float(np.linalg.norm(nom_raw)) > P.livelock_nominal_min
                       and float(np.linalg.norm(self._qddot_prev - self._nom_prev))
                       > P.livelock_dnorm_thr)
            moving = self._progress.push(now, js.q) > P.livelock_progress_thr
            self._lock_mag = self._livelock.update(now, blocked=blocked, moving=moving)
            if self._livelock.escaping and not self._lock_was:
                self.get_logger().warn(
                    f'LIVELOCK: QP bending the nominal for {P.livelock_stall_s:.1f} s '
                    f'with the arm still → tangential escape #{self._livelock.n_escapes} '
                    f'(gain {P.livelock_gain:.2f} rad/s², max {P.livelock_max_s:.1f} s)')
            elif self._lock_was and not self._livelock.escaping:
                self.get_logger().info(
                    f'LIVELOCK: escape ended ({self._livelock.last_reason})')
            self._lock_was = self._livelock.escaping
            # EMA'd across ticks exactly like the tangential and evasion
            # biases. Without it this was the one bias added raw: the escape
            # direction is rebuilt at 50 Hz and can rotate when the closest
            # row changes, so a raw add put a step of the full gain into
            # q̈_nom — the arm jerks sideways instead of leaning into it.
            raw_lock = np.zeros(NV)
            if self._lock_mag > 0.0 and con is not None and con.livelock_dir is not None:
                raw_lock = P.livelock_gain * self._lock_mag * con.livelock_dir
            self._lock_bias *= a_tan
            self._lock_bias += (1.0 - a_tan) * raw_lock
            # Added only with rows in hand, the same gate the other two biases
            # use: on a braking path (state frozen, perception stale) n_c is 0
            # while `con` still holds the last snapshot, and steering off that
            # geometry is the one thing braking must not do. The EMA keeps
            # running, so the bias FADES OUT instead of freezing.
            if n_c > 0:
                qddot_nom = qddot_nom + self._lock_bias
        else:
            self._lock_bias *= self._a_tan
        self._nom_prev = qddot_nom

        # ── STEP 4: the hard state box ──────────────────────────────────
        # Underneath every row, and NOT relaxable: one integration step must not
        # push |q̇| past the limit, and the position braking curve must keep the
        # joint able to stop. Then the slew box, so the arm can track what comes
        # out. Both mutate _box_lb/_box_ub in place, before the bounds are read.
        self._qvec[:NV] = -qddot_nom
        # Stage 5 P4 (velocity_box_mode: horizon, opt-in): the box is built for
        # the velocity at which THIS command takes effect (q̇ + q̈_prev·τ, τ =
        # joint-state age + velocity_box_latency_s), its caps evaluated over a
        # hold of velocity_box_horizon_s, and the below-cap approach horizon at
        # least that long. 'nominal' (default) passes the historical arguments.
        if P.velocity_box_mode == 'horizon':
            tau = max(now - float(js.stamp), 0.0) + float(P.velocity_box_latency_s)
            p4 = dict(cap_lookahead_s=float(P.velocity_box_horizon_s),
                      qdot_offset=self._qddot_prev * tau)
            relax = max(float(P.state_box_relax_s or 0.0), float(P.velocity_box_horizon_s))
        else:
            p4, relax = {}, P.state_box_relax_s
        self._step4_box(js.q, qdot, delta_eff, relax, p4)
        # Hard-constraint ablation campaign (EXPERIMENTAL, default off): diagnostics, and with
        # hard_campaign_enabled the QP box becomes the declared, unrepaired one. _state_lb/_state_ub (the
        # fallback's box) were snapshotted above from the shipped box and are not touched.
        if self._hc_on or self._hc_diag:
            self._hard_campaign_box(js, qdot, delta_eff, relax)
        if float(np.max(self._diag_vel_ratio)) > P.diag_vel_ratio_thr:
            self.get_logger().info(
                f'VELHI t={now:.3f} n_c={n_c} '
                + format_velocity_summary(qdot, self._diag_vel_ratio,
                                          self._diag_vel_bite))

        o9 = 'o9' in self._copts
        if self._gd is not None and not o9:
            try:
                self._publish_gov_diag(self._gd, qddot_nom, G, h_qp, n_c)
            except Exception as exc:        # noqa: BLE001 — diagnostics never stop the loop
                self.get_logger().warn(f'state_governor_diag publish failed: {exc}',
                                       throttle_duration_sec=5.0)

        # ── STEP 5: solve ───────────────────────────────────────────────
        if self._wei_mode:
            qddot_safe, slack, solve_ms, res, level = self._solve_wei(G, h_qp, n_c, qdot, con, now)
        elif self._tppc_row:
            qddot_safe, slack, solve_ms, res, level = self._solve_tppc(G, h_qp, n_c, qdot)
        else:
            qddot_safe, slack, solve_ms, res, level = self._solve(G, h_qp, n_c, qdot)
        self._diag_solve_ms = solve_ms
        if level != OSQP_LEVEL_FULL:
            fault = 1.0                     # the barrier was off for this tick
        if o9:
            # compute_opts o9: the command leaves first; every diagnostic below reads the same
            # values it read before (none of them depends on the publication).
            if P.slew_box_enabled:
                np.subtract(qddot_safe, self._qddot_prev, out=self._diag_slew_step)
                np.greater(np.abs(self._diag_slew_step), delta_eff - 1e-6,
                           out=self._diag_slew_bite)
            self._publish(qddot_safe)
            if self._gd is not None:
                try:
                    self._publish_gov_diag(self._gd, qddot_nom, G, h_qp, n_c)
                except Exception as exc:        # noqa: BLE001
                    self.get_logger().warn(f'state_governor_diag publish failed: {exc}',
                                           throttle_duration_sec=5.0)

        # ── OPEN_ISSUES S4: the per-family residuals of the EMITTED command ──
        # Not of the solver's iterate: qddot_safe is what leaves this node, and
        # the question these columns answer is "was the row the command was
        # sent against actually satisfied". On the UNPADDED G, so the zero rows
        # pad_rows_to_block appends cannot dilute a family's maximum, and with
        # con.group, whose length is the real n_c. ~0.02 ms at 70 rows: one
        # matvec, which is why this can live on the tick at all.
        if G is not None and h_qp is not None and con is not None and n_c:
            try:
                raw, relaxed = family_violations(
                    G, h_qp, qddot_safe, self._diag_slack_full, con.group)
                self._diag_viol_raw[:] = raw
                self._diag_viol_relaxed[:] = relaxed
            except Exception as exc:        # noqa: BLE001 — a diagnostic must
                self.get_logger().warn(     # never take the control loop down
                    f'family_violations failed: {type(exc).__name__}: {exc}',
                    throttle_duration_sec=5.0)

        # ── STEP 6: publish, then report ────────────────────────────────
        if P.slew_box_enabled and not o9:
            np.subtract(qddot_safe, self._qddot_prev, out=self._diag_slew_step)
            np.greater(np.abs(self._diag_slew_step), delta_eff - 1e-6,
                       out=self._diag_slew_bite)
        if self._brake_authority_fault(qddot_safe, n_active):
            fault = 1.0
        if not o9:
            self._publish(qddot_safe)
        self._publish_status(n_c, slack, fault, n_active,
                             con.d_obs_min if con is not None else float('inf'),
                             qdot=qdot, con=con)
        self._report(now, con, h_qp, n_c, n_active, qdot, qddot_safe,
                     qddot_nom, slack, solve_ms, res)
        if self._hc_diag:
            self._hard_campaign_row(now, level, n_c, con, qddot_nom, qddot_safe)
        if getattr(self, '_ts_log', False):
            self._tppc_study_row(now, level, n_c, con, G, h_qp, qddot_safe, res, js.q, qdot)

    # ── Hard-constraint ablation campaign (EXPERIMENTAL, simulation only, 2026-12-16) ──
    # docs/framework_study/campaigns/hard_constraint_ablation_20261216/CAMPAIGN_PLAN.md. Every default is
    # the shipped behaviour: with hard_campaign_enabled false and hard_campaign_diag_csv '' none of the
    # three methods below changes a number the node computes.

    #: Family token -> decision-vector slack column (cbf_state_rows.G_*).
    HC_FAMILIES = {'obs': G_OBS, 'sc': G_SC, 'qlim': G_QLIM, 'sing': G_SING, 'spd': G_SPD}
    #: Per-tick CSV columns (hard_campaign_diag_csv). status: OSQP status_val; -100 = declared box empty
    #: (mathematical infeasibility detected before the solve, solver not called); -200 = solver exception.
    HC_CSV_FIELDS = (
        ('t', 'level', 'status', 'iters', 'n_c')
        + tuple(f'n_{f}' for f in HC_FAMILIES)
        + ('state_empty', 'slew_empty', 'ref_box_conflict', 'ref_slew_conflict', 'solve_ms')
        + tuple(f'slack_{f}' for f in HC_FAMILIES)
        + tuple(f'viol_{f}' for f in HC_FAMILIES)
        + ('dq_ref_norm', 'qdd_safe_norm', 'box_lb_bind', 'box_ub_bind'))

    def _hard_campaign_init(self, P) -> None:
        def toks(s, allowed, what):
            out = {t.strip() for t in str(s or '').split(',') if t.strip()} - {'none'}
            bad = out - set(allowed)
            if bad:
                raise ValueError(f'{what}: unknown token(s) {sorted(bad)}; allowed {sorted(allowed)}')
            return out
        self._hc_on = bool(getattr(P, 'hard_campaign_enabled', False))
        self._hc_hard = toks(getattr(P, 'hard_campaign_hard_families', ''), self.HC_FAMILIES,
                             'hard_campaign_hard_families')
        self._hc_terms = toks(getattr(P, 'hard_campaign_box_terms', ','.join(CAMPAIGN_BOX_TERMS)),
                              CAMPAIGN_BOX_TERMS, 'hard_campaign_box_terms')
        path = str(getattr(P, 'hard_campaign_diag_csv', 'off') or 'off')
        self._hc_diag = path not in ('off', 'none')
        self._hc_status, self._hc_iters = 1, 0
        self._hc_state_empty = self._hc_slew_empty = 0
        self._hc_ref_box_conflict = 0
        self._hc_buf, self._hc_fh = [], None
        if self._hc_on:
            if (P.velocity_box_mode != 'nominal' or self._wei_mode or self._tppc_row
                    or self._qp2 is not None or self._n_slot or P.cbf_row_normalize):
                raise ValueError('hard_campaign_enabled needs velocity_box_mode nominal, no Wei / TPPC row, '
                                 'cbf_slack_mode family, obstacle_slack_mode family, no row normalisation')
            for f in self._hc_hard:          # hard = the family's slack fixed at exactly 0 (bound [0, 0])
                self._box_ub[NV + self.HC_FAMILIES[f]] = 0.0
            self.get_logger().warn(
                f'EXPERIMENT hard_campaign: hard families {sorted(self._hc_hard)} (slack ub = 0), '
                f'declared box terms {sorted(self._hc_terms)}, no box repair, no slew yield; '
                f'fallback unchanged (brake into the shipped repaired box). slack ub = '
                f'{[float(v) for v in self._box_ub[NV:]]}')
        if self._hc_diag:
            os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
            self._hc_fh = open(path, 'w', buffering=1 << 16)
            self._hc_fh.write(','.join(self.HC_CSV_FIELDS) + '\n')
            self.get_logger().info(f'hard_campaign diag csv: {path}')
        # Minimal-architecture campaign (EXPERIMENTAL, simulation only, 2026-12-18; defaults = shipped).
        self._mc_qp_slew = bool(getattr(P, 'minimal_campaign_qp_slew', True))
        self._mc_fw_env = bool(getattr(P, 'minimal_campaign_firmware_envelope', True))
        if not (self._mc_qp_slew and self._mc_fw_env):
            if self._hc_on or P.velocity_box_mode != 'nominal':
                raise ValueError('minimal_campaign_* needs hard_campaign_enabled false and velocity_box_mode nominal')
            self.get_logger().warn(
                'EXPERIMENT minimal_campaign: QP box '
                + ('WITHOUT the slew limit' if not self._mc_qp_slew else 'with the slew limit') + ', '
                + ('WITHOUT the FR3 firmware velocity envelope' if not self._mc_fw_env
                   else 'with the firmware envelope')
                + '; flat velocity cap, acceleration box, position braking, shipped repairs, the fallback box '
                  'and its slew smoothing, and TPPC unchanged')

    def _step4_box(self, q, qdot, delta_eff, relax, p4) -> None:
        """STEP 4: the hard state box, the fallback's snapshot of it, then the slew limit. In place.

        Moved out of the tick unchanged (2026-12-18) so it can be tested; with the minimal_campaign_* defaults
        it computes exactly what the inline code did. minimal_campaign_firmware_envelope false rebuilds the QP
        box without the FR3 firmware envelope AFTER the fallback's snapshot (the fallback keeps the shipped
        box); minimal_campaign_qp_slew false skips the slew limit of the QP box only (the fallback's
        brake_slew_limited, TPPC and the slew diagnostics of the emitted command are unchanged).
        """
        P = self.P
        kw = dict(acc_lb=self._lb, acc_ub=self._ub,
                  qdot_max=self._qdot_max, v_margin=P.velocity_box_margin,
                  q_min=self._q_min, q_max=self._q_max,
                  q_margin=P.position_margin_rad, brake_eta=P.position_brake_eta,
                  dt=self._dt_qp, relax_dt=relax,
                  clip_to_limits=P.accel_box_clip_to_limits, brake_acc=self._brake_acc, **p4)
        self._diag_vel_ratio, self._diag_vel_bite = position_velocity_accel_box(
            q, qdot, out_lb=self._box_lb[:NV], out_ub=self._box_ub[:NV], **kw)
        # Snapshot the state box BEFORE the slew limit tightens it in place:
        # this is what the brake fallback in _solve clips into.
        np.copyto(self._state_lb, self._box_lb[:NV])
        np.copyto(self._state_ub, self._box_ub[:NV])
        if not self._mc_fw_env:
            position_velocity_accel_box(q, qdot, out_lb=self._box_lb[:NV], out_ub=self._box_ub[:NV],
                                        firmware_envelope=False, **kw)
        if P.slew_box_enabled and self._mc_qp_slew:
            # Measured BEFORE the call, because the call resolves the conflict
            # one way or the other and the resolved box no longer shows it.
            np.logical_or(self._box_lb[:NV] > self._qddot_prev + delta_eff,
                          self._box_ub[:NV] < self._qddot_prev - delta_eff,
                          out=self._diag_slew_conflict)
            n_conf = int(np.count_nonzero(self._diag_slew_conflict))
            if n_conf:
                self._slew_conflict_ticks += 1
                self._slew_conflict_joint_ticks += n_conf
            self._box_lb[:NV], self._box_ub[:NV] = apply_slew_limit(
                self._box_lb[:NV], self._box_ub[:NV],
                self._qddot_prev, delta_eff,
                yield_to_state_box=P.slew_yields_to_state_box)
        else:
            self._diag_slew_conflict[:] = False

    def _hard_campaign_box(self, js, qdot, delta_eff, relax) -> None:
        """STEP 4 addendum. Diagnostics always (when on); the QP box only with hard_campaign_enabled."""
        P = self.P
        kw = dict(acc_lb=self._lb, acc_ub=self._ub, qdot_max=self._qdot_max,
                  v_margin=P.velocity_box_margin, q_min=self._q_min, q_max=self._q_max,
                  q_margin=P.position_margin_rad, brake_eta=P.position_brake_eta,
                  brake_acc=self._brake_acc, dt=self._dt_qp, relax_dt=relax)
        # The shipped box's own conflicts (all terms, before its guard / clip): what REF silently repairs.
        lb_all, ub_all = declared_hard_box(js.q, qdot, **kw)
        self._hc_ref_box_conflict = int(np.count_nonzero(lb_all > ub_all + 1e-9))
        if not self._hc_on:
            return
        t = self._hc_terms
        lb, ub = declared_hard_box(js.q, qdot, use_accel='accel' in t, use_velocity='velocity' in t,
                                   use_position='position' in t, **kw)
        snap = lambda lo, hi: np.where((lo > hi) & (lo <= hi + 1e-9), lo, hi)   # round-off only  # noqa: E731
        ub = snap(lb, ub)
        self._hc_state_empty = int(np.count_nonzero(lb > ub))
        if 'slew' in t:
            lb, ub = strict_slew_intersection(lb, ub, self._qddot_prev, delta_eff)
            ub = snap(lb, ub)
        self._hc_slew_empty = int(np.count_nonzero(lb > ub)) - self._hc_state_empty
        self._box_lb[:NV] = lb
        self._box_ub[:NV] = ub

    # ── TPPC on/off campaign (EXPERIMENTAL, simulation only, 2026-12-18; defaults = shipped) ──
    # docs/framework_study/campaigns/tppc_on_off_20261218/CAMPAIGN_PLAN.md. tppc_study_log: path of a per-QP-tick
    # pickle stream ('off' = off) with the TPPC inputs and outputs and the exact QP of the tick (G, h, box, q,
    # solution, duals), for the offline decomposition and paired solves. Diagnostics only: it reads, never writes,
    # a control quantity. tppc_study_shadow: see __init__ (the B arm's counterfactual bias, never applied).
    # ── TPPC v3 / v4 / v5 (unified campaign, EXPERIMENTAL, 2026-12-18, default off) ──
    # docs/framework_study/campaigns/tppc_unified_20261218/CAMPAIGN_PLAN.md; utils/tppc_qp.py. tppc_formulation
    # 'bias' (default) leaves every line of the node as it was (v0, or v1 / v2 with their own keys).
    def _circ_init(self, P) -> None:
        mode = str(getattr(P, 'tppc_formulation', 'bias') or 'bias')
        if mode not in tppc_qp.FORMULATIONS:
            raise ValueError(f'tppc_formulation must be one of {tppc_qp.FORMULATIONS}')
        self._circ_mode, self._circ_tick, self._circ_last = None, None, None
        act = str(getattr(P, 'tppc_activation', 'predictive') or 'predictive')
        if act not in tppc_qp.ACTIVATIONS:
            raise ValueError(f'tppc_activation must be one of {tppc_qp.ACTIVATIONS}')
        if mode == 'bias':
            if act != 'predictive':
                raise ValueError('tppc_activation=reactive is implemented for tppc_formulation row/objective/row_task '
                                 'only (v0/v1/v2 keep their own predictive engagement)')
            return
        if not P.tppc_enabled:
            raise ValueError('tppc_formulation != bias needs tppc_enabled (the engagement and tangent are v0\'s)')
        if (self._tppc_row or self._tppc_rollout or self._wei_mode or self._qp2 is not None or self._n_slot
                or P.cbf_slack_mode != 'family' or P.cbf_row_normalize
                or bool(getattr(P, 'tppc_study_shadow', False)) or P.enable_go_around):
            raise ValueError('tppc_formulation row/objective/row_task needs the plain family QP: tppc_qp_row off, '
                             'tppc_policy geometric, no Wei, no row slack, no normalisation, no shadow, no go-around')
        self._circ_mode = mode
        # final campaign (2026-12-19): which barrier drives w. 'predictive' (default) = v0's ĥ exactly.
        self._circ_act = str(getattr(P, 'tppc_activation', 'predictive') or 'predictive')
        rho = float(P.tppc_circ_rho)
        if mode in ('row', 'row_task'):
            self._circ_P, _ = tppc_qp.objective_row(self._P_csc, self._qvec, rho)
        else:
            self._circ_P = tppc_qp.dense_triu_template(np.asarray(self._P_csc.diagonal(), dtype=np.float64), NV)
        self._circ_stats = dict(ticks=0, active=0, binding=0, sc_sum=0.0, sc_max=0.0, fallback=0)
        self._circ_v5 = None
        if mode == 'row_task':
            self._circ_v5 = tppc_qp.V5State()
            self._circ_kin = CBFKinematics(pin.buildModelFromUrdf(build_urdf_no_hand()))
            self._circ_fid = int(self._circ_kin.model.getFrameId('fr3_link8'))
        self.get_logger().warn(
            f'EXPERIMENT tppc {tppc_qp.VERSION[mode]} ({mode}): circulation inside the single QP, NO bias on '
            f'the nominal; rho_c = lambda_c = {rho:g}; engagement/tangent = v0; activation = {self._circ_act} '
            + ('(tangent: task-aware v5 selector)' if mode == 'row_task' else ''))

    def _circ_step(self, geom, prev, con, q, tp_diag):
        """v3/v4/v5 tick: v0's engagement (w) and tangent (v5: task-aware), then the circulation terms. Returns
        the dict _solve reads (None = no circulation this tick). Touches no control quantity."""
        P = self.P
        st = self._tppc
        hd = {}
        ok, h_hat, _k, r_goal, n, v_o = tppc_qp.engage(st, geom, prev, self._dt_qp, d_safe=P.d_safe,
                                                       r_o=P.tppc_obstacle_radius, h_e=P.tppc_engage_margin,
                                                       activation=self._circ_act, diag=hd)
        tp_diag.update(w=0.0, h_hat=h_hat, vt=0.0, src='-', **hd)
        if not (st.w > 0.0 and ok):
            return None
        h_bar, Jp = geom[0], geom[1]
        qd = self._qdot_cbf
        sel = None
        if self._circ_mode == 'row_task':
            kin = self._circ_kin
            kin.update(np.asarray(q, dtype=np.float64), qd, with_jdot=False)
            Jee = kin.point_jacobian_pos(self._circ_fid, np.asarray(prev['p_ee'], dtype=np.float64))
            tp, src = tppc_qp.select_task_tangent(
                self._circ_v5, st, geom, prev, r_goal, Jee, qd, self._dt_qp, d_safe=P.d_safe,
                r_o=P.tppc_obstacle_radius, h_e=P.tppc_engage_margin, h_commit=P.tppc_commit_margin,
                v_c=P.tppc_speed, turn_tau=P.tppc_turn_tau)
            sel = self._circ_v5.last
        else:
            tp, src = tppc_mod.select_tangent(st, n, r_goal, v_o, Jp, Jp @ qd, h_bar, P.tppc_commit_margin,
                                              self._dt_qp, P.tppc_turn_tau)
        if tp is None:
            return None
        ct = tppc_qp.circulation_terms(tp, Jp, qd, v_o, (con.tppc_jd if con is not None else None),
                                       k_c=P.tppc_gain, v_c=P.tppc_speed, a_max=P.tppc_max_accel)
        if ct['c_norm'] < 1e-6:
            return None
        tp_diag.update(w=st.w, vt=ct['vt'], src=src)
        ct.update(w=float(st.w), t=np.array(tp, dtype=np.float64), src=src, h_hat=float(h_hat),
                  n=np.array(n, dtype=np.float64), v_o=np.array(v_o, dtype=np.float64), sel=sel)
        return ct

    def _circ_qp(self, G, h_qp, n_slack):
        """The tick's QP data with the circulation term (after padding). Returns
        (G, h, P, q, box_lb, box_ub, n_slack_cols, Px or None)."""
        info = self._circ_tick
        rho = float(self.P.tppc_circ_rho)
        if self._circ_mode in ('row', 'row_task'):
            a, b = (None, None) if info is None else tppc_qp.row_coeffs(info['c'], info['r'], info['w'])
            G2, h2 = tppc_qp.augment_row(G, h_qp, NV + n_slack, NV, a, b)
            self._circ_last = dict(mode=self._circ_mode, active=info is not None,
                                   sw=0.0 if info is None else float(np.sqrt(info['w'])), rho=rho)
            return (G2, h2, self._circ_P, np.append(self._qvec, 0.0), np.append(self._box_lb, 0.0),
                    np.append(self._box_ub, np.inf), n_slack + 1, None)
        lam_w = 0.0 if info is None else rho * float(info['w'])
        c = np.zeros(NV) if info is None else info['c']
        r = 0.0 if info is None else info['r']
        Px = tppc_qp.objective_hessian_data(self._circ_P, NV, c, lam_w)
        Pm = self._circ_P.copy()
        Pm.data = Px.copy()
        self._circ_last = dict(mode=self._circ_mode, active=info is not None, lam_w=lam_w, rho=rho)
        return (G, h_qp, Pm, tppc_qp.objective_linear(self._qvec, NV, c, r, lam_w), self._box_lb, self._box_ub,
                n_slack, Px)

    def _circ_done(self, x, level, has_col, n_slack):
        """Bookkeeping after the solve: s_c (v3/v5) or the objective residual (v4) of the EMITTED command."""
        S, info, last = self._circ_stats, self._circ_tick, self._circ_last or {}
        S['ticks'] += 1
        sc, resid = float('nan'), float('nan')
        if info is not None:
            S['active'] += 1
            resid = float(info['c'] @ np.asarray(x[:NV])) - float(info['r'])   # e = cᵀq̈ − r (a_t,achieved − a_des)
            if level != OSQP_LEVEL_FULL:
                S['fallback'] += 1
            elif has_col and len(x) > NV + n_slack:
                sc = float(x[NV + n_slack])
                S['binding'] += int(sc > 1e-4)
                S['sc_sum'] += sc
                S['sc_max'] = max(S['sc_max'], sc)
        last.update(s_c=sc, resid=resid, level=int(level))
        self._circ_last = last
        if S['ticks'] % 200 == 0:
            self.get_logger().info(
                f'TPPCCIRC {tppc_qp.VERSION[self._circ_mode]} ticks={S["ticks"]} active={S["active"]} '
                f'binding={S["binding"]} sc_mean={S["sc_sum"] / max(S["binding"], 1):.3f} '
                f'sc_max={S["sc_max"]:.3f} fallback_active={S["fallback"]}'
                + ('' if self._circ_v5 is None else
                   f' v5_switches={self._circ_v5.switches} picks='
                   f'{dict(zip(tppc_qp.V5_CANDIDATES, self._circ_v5.picks))}'))

    def _tppc_study_init(self, P) -> None:
        import pickle
        self._ts_pickle = pickle
        self._ts_shadow = bool(getattr(P, 'tppc_study_shadow', False))
        path = str(getattr(P, 'tppc_study_log', 'off') or 'off')
        self._ts_log = path not in ('off', 'none')
        self._ts_tick, self._ts_fh, self._ts_n = None, None, 0
        if self._ts_log:
            if self._qp2 is not None or self._wei_mode or self._tppc_row or self._n_slot:
                raise ValueError('tppc_study_log needs the plain QP path (no row QP, Wei, TPPC row, row slack)')
            os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
            self._ts_fh = open(path, 'wb', buffering=1 << 20)
            pickle.dump(dict(kind='header', P_diag=np.asarray(self._P_csc.diagonal(), dtype=np.float64),
                             nv=NV, tppc_enabled=bool(P.tppc_enabled), shadow=self._ts_shadow,
                             qp_row_block=int(P.qp_row_block), osqp_max_iter=int(P.osqp_max_iter),
                             d_safe=float(P.d_safe), tppc_engage_margin=float(P.tppc_engage_margin)),
                        self._ts_fh, protocol=4)
            self.get_logger().warn(f'EXPERIMENT tppc_study log: {path} (shadow={self._ts_shadow})')

    def _tppc_study_row(self, now, level, n_c, con, G, h_qp, qddot_safe, res, q, qdot) -> None:
        if self._ts_fh is None or self._ts_tick is None:
            return
        rec = self._ts_tick
        self._ts_tick = None
        rec.update(kind='tick', t=float(now), level=int(level), n_c=int(n_c), q=np.array(q, dtype=np.float64),
                   qdot=np.array(qdot, dtype=np.float64), qvec=self._qvec.copy(),
                   box_lb=self._box_lb.copy(), box_ub=self._box_ub.copy(),
                   state_lb=self._state_lb.copy(), state_ub=self._state_ub.copy(),
                   qdd_safe=np.array(qddot_safe, dtype=np.float64),
                   G=None if (G is None or not n_c) else np.array(G[:n_c], dtype=np.float64),
                   h=None if (h_qp is None or not n_c) else np.array(h_qp[:n_c], dtype=np.float64),
                   group=None if (con is None or not n_c) else np.array(con.group[:n_c]),
                   x=None if res is None or res.x is None else np.array(res.x, dtype=np.float64),
                   y=None if res is None or res.y is None else np.array(res.y, dtype=np.float64),
                   status=None if res is None else int(res.info.status_val),
                   slew_conflict=int(np.count_nonzero(self._diag_slew_conflict)),
                   circ_sol=(None if getattr(self, '_circ_mode', None) is None
                             else dict(self._circ_last or {})))
        try:
            self._ts_pickle.dump(rec, self._ts_fh, protocol=4)
        except Exception as exc:                # noqa: BLE001 — a diagnostic never stops the loop
            self.get_logger().warn(f'tppc_study log failed: {exc}', throttle_duration_sec=5.0)
        self._ts_n += 1
        if self._ts_n % 100 == 0:
            self._ts_fh.flush()


    def _hard_campaign_row(self, now, level, n_c, con, qddot_nom, qddot_safe) -> None:
        if self._hc_fh is None:
            return
        slack = getattr(self, '_diag_slack', None)
        groups = con.group[:n_c] if (con is not None and n_c) else np.zeros(0, dtype=int)
        lb, ub = self._box_lb[:NV], self._box_ub[:NV]
        row = [now, level, self._hc_status, self._hc_iters, n_c]
        row += [int(np.count_nonzero(groups == g)) for g in self.HC_FAMILIES.values()]
        row += [self._hc_state_empty, self._hc_slew_empty, self._hc_ref_box_conflict,
                int(np.count_nonzero(self._diag_slew_conflict)), self._diag_solve_ms]
        row += [float(slack[g]) if slack is not None else float('nan') for g in self.HC_FAMILIES.values()]
        row += [float(self._diag_viol_raw[g]) for g in self.HC_FAMILIES.values()]
        row += [float(np.linalg.norm(qddot_safe - qddot_nom)), float(np.linalg.norm(qddot_safe)),
                int(np.count_nonzero(np.isfinite(lb) & (qddot_safe <= lb + 1e-6))),
                int(np.count_nonzero(np.isfinite(ub) & (qddot_safe >= ub - 1e-6)))]
        self._hc_buf.append(','.join(f'{v:.6g}' if isinstance(v, float) else str(v) for v in row))
        if len(self._hc_buf) >= 50:
            self._hc_fh.write('\n'.join(self._hc_buf) + '\n')
            self._hc_fh.flush()
            self._hc_buf.clear()

    # ── QP tick helpers ──────────────────────────────────────────────────

    #: Layout of state_governor_diag (SHP-2 study). One row per QP tick on which
    #: the governor (or its shadow) ran. Index: name.
    GOV_DIAG_FIELDS = (
        ('t', 'applied', 'w', 'target', 'w_v', 'w_s', 'w_c', 'raw_w_v', 'raw_w_s', 'raw_w_c',
         'm_v', 'm_s', 'm_c', 'binding', 'mode', 'n_dir_rows', 'sigma_in', 'd_sc_in',
         'snap_valid', 'vel_joint', 'vel_joint_qdot', 'dir_min_aqd', 'dir_min_anom', 'w_task',
         'viol_rows_without', 'viol_box_without', 'viol_rows_with', 'viol_box_with', 'n_c')
        + tuple(f'nom_before_{k}' for k in range(7))
        + tuple(f'nom_gov_{k}' for k in range(7))
        + tuple(f'qp_target_{k}' for k in range(7)))

    def _gov_diag_row(self, now, applied, gov, mode, snap, rows_dir, sigma_in, d_sc_in,
                      q, qdot, nom_before, nom_gov, n_c):
        """First part of the diagnostic row, at STEP 3a+ (see GOV_DIAG_FIELDS).

        binding: -1 none, 0 vel, 1 sing, 2 sc. mode: 0 no fade, 1 scalar, 2 directional, 3 config-C
        ramp with no rows left (no fade) (in a shadow
        row: the mode the governor WOULD apply). dir_min_*: over the binding family's rows of the
        snapshot (sing / sc only), min of a.q̇/|a| and a.q̈_nom/|a| — < 0 heads the margin down.
        """
        b = {'vel': 0, 'sing': 1, 'sc': 2}.get(gov.binding, -1)
        vm = (self._gov or self._gov_shadow).velocity_margins(q, qdot)
        jv = int(np.argmin(vm))
        aqd = anom = float('nan')
        rows = None
        if snap is not None and gov.binding in ('sing', 'sc'):
            idx = np.flatnonzero(snap.group == (G_SING if gov.binding == 'sing' else G_SC))
            rows = snap.A[idx] if idx.size else None
        if rows is not None:
            nr = np.linalg.norm(rows, axis=1)
            ok = nr > 1e-9
            if ok.any():
                aqd = float(np.min(rows[ok] @ qdot / nr[ok]))
                anom = float(np.min(rows[ok] @ nom_before / nr[ok]))
        nan = float('nan')
        return dict(
            head=[now, 1.0 if applied else 0.0, gov.w, gov.target, *gov.weights,
                  *gov.raw_weights, *gov.margins, b, mode,
                  0 if rows_dir is None else len(rows_dir),
                  nan if sigma_in is None else float(sigma_in),
                  nan if d_sc_in is None else float(d_sc_in),
                  1.0 if snap is not None else 0.0, jv, float(qdot[jv]), aqd, anom],
            applied=applied, delta=np.asarray(nom_gov, float) - np.asarray(nom_before, float),
            nom_before=np.array(nom_before, float), nom_gov=np.array(nom_gov, float), n_c=n_c)

    def _publish_gov_diag(self, gd, target, G, h_qp, n_c):
        """Finish and publish the row: COUNTERFACTUAL feasibility of the QP target with and without
        the governor's change, against this tick's rows at zero slack and the hard + slew box.

        Approximate by construction: the evasion biases added after STEP 3a+ are evaluated once, on
        the nominal actually used, and the governor's change is added or removed around them.
        """
        target = np.asarray(target, float)
        if gd['applied']:
            x_with, x_without = target, target - gd['delta']
        else:
            x_with, x_without = target + gd['delta'], target

        def viol(x):
            vr = 0.0
            if G is not None and h_qp is not None and n_c:
                vr = max(0.0, float(np.max(G[:n_c, :NV] @ x - h_qp[:n_c])))
            vb = max(0.0, float(np.max(self._box_lb[:NV] - x)),
                     float(np.max(x - self._box_ub[:NV])))
            return vr, vb

        vr0, vb0 = viol(x_without)
        vr1, vb1 = viol(x_with)
        msg = Float64MultiArray()
        msg.data = [float(v) for v in (
            gd['head'] + [self._diag_w_task, vr0, vb0, vr1, vb1, float(n_c)]
            + list(gd['nom_before']) + list(gd['nom_gov']) + list(target))]
        self._gov_diag_pub.publish(msg)

    def _slew_delta(self, now: float) -> float:
        """Per-tick acceleration step that holds the JERK bound constant.

        ``max_qddot_delta`` bounds the change in q̈ per tick, so the jerk it
        imposes is ``max_qddot_delta * achieved_rate`` — not ``qp_rate_hz``.
        Whenever the executor misses ticks the bound silently tightens: at
        300 Hz requested and 36 Hz achieved the designed 150 rad/s³ became
        18 rad/s³, and nothing reported it (OPEN_ISSUES.md S6).

        Scaling the step by the MEASURED interval keeps the physical bound at
        ``max_qddot_delta * qp_rate_hz`` at any achieved rate. A tick that
        arrived late really did have longer to change the acceleration, so the
        larger step is the physically correct one, not a relaxation.

        The ratio is capped by ``slew_dt_ratio_max`` so a single long stall (GC
        pause, scheduler gap, a paused simulator) cannot authorise an unbounded
        step; below that rate the bound simply stays tight, as before. The
        first tick, and any non-positive interval (a sim clock that jumps
        backwards on reset), fall back to the nominal value.
        """
        P = self.P
        prev, self._last_tick_sim = self._last_tick_sim, now
        # Reported on /cbf_status (tick_gap_ros_s) whatever the compensation
        # setting: the achieved rate is a pass/fail input for the batch runs,
        # and it has to be readable off a bag rather than inferred from it.
        self._diag_tick_gap_ros = (now - prev if prev is not None and now > prev
                                   else float('nan'))
        if not P.slew_rate_compensation:
            self._diag_slew_delta_eff = P.max_qddot_delta
            return P.max_qddot_delta
        if prev is None or now <= prev:
            self._diag_slew_delta_eff = P.max_qddot_delta
            return P.max_qddot_delta
        ratio = min((now - prev) / self._dt_qp, P.slew_dt_ratio_max)
        self._diag_slew_delta_eff = P.max_qddot_delta * ratio
        return self._diag_slew_delta_eff

    def _watch_tick_gap(self) -> None:
        """Warn when the executor did not come back on time."""
        t = time.perf_counter()
        if self._last_tick_t is not None:
            gap_ms = (t - self._last_tick_t) * 1e3
            if gap_ms > self._gap_warn_thr_ms:
                self.get_logger().warn(f'_qp_tick gap: {gap_ms:.1f} ms')
        self._last_tick_t = t

    def _joint_state_frozen(self, now: float, qdot) -> bool:
        """A re-stamped but UNCHANGED state, which the timeout cannot see.

        Strictly worse than a dead topic: the velocity box reads a q̇ that never
        grows, so it never tightens, while the real joint accelerates. This is
        what a 30 Hz republisher does when it stalls — it keeps emitting its
        cached values with fresh header stamps.
        """
        P = self.P
        if (self._js_frozen_since is None
                or (now - self._js_frozen_since) <= P.joint_state_freeze_timeout
                or float(np.max(np.abs(qdot))) <= P.joint_state_freeze_min_speed):
            return False
        self.get_logger().error(
            f'joint state FROZEN for {now - self._js_frozen_since:.3f} s '
            f'(identical q/q̇, fresh stamps) while |q̇|max='
            f'{float(np.max(np.abs(qdot))):.2f} rad/s → braking, CBF rows '
            f'dropped. The publisher is re-stamping cached values.',
            throttle_duration_sec=0.5)
        return True

    def _smooth_qdot(self, qdot) -> None:
        """EMA on the q̇ used by the k1 anticipation term and by
        ``tangential_bias``'s qdot-fallback direction — nothing else.

        ḣ is a DERIVATIVE of a measured signal and k1 multiplies it straight
        into the bound: unfiltered it was 159 % of h_qp's whole swing on
        hardware and the command flipped sign nine times in 28 intervals.
        ``tangential_bias`` NORMALISES q̇'s orthogonal component to get a
        direction, which amplifies raw-signal noise even more than a linear
        term does — the same failure mode, one derivative worse — so it reuses
        this filtered copy rather than opening a second one. The barrier
        value, the row direction, the accel box, the braking fallback and
        every diagnostic keep the raw q̇.
        """
        a = self._a_hdot
        if a > 0.0:
            self._qdot_cbf *= a
            self._qdot_cbf += (1.0 - a) * qdot
        else:
            np.copyto(self._qdot_cbf, qdot)

    def _brake_box(self):
        """The box the level-2 brake is clipped into: the state box, optionally
        intersected with the slew box.

        ``getattr`` throughout: the lightweight node stubs in
        test/test_safety_failure_policy.py carry neither a previous command nor
        a slew step, and "no previous command" means there is nothing to be
        continuous WITH — the plain state box is the right answer there.
        """
        lo, hi = self._state_lb, self._state_ub
        prev = getattr(self, '_qddot_prev', None)
        delta = getattr(self, '_diag_slew_delta_eff', None)
        if (getattr(self.P, 'brake_slew_limited', False)
                and getattr(self.P, 'slew_box_enabled', False)
                and prev is not None and delta is not None):
            # yield_to_state_box=True unconditionally: the brake must never be
            # the command that leaves the state box, whatever the QP box does.
            lo, hi = apply_slew_limit(lo, hi, prev, float(delta),
                                      yield_to_state_box=True)
        return lo, hi

    def _solve(self, G, h_qp, n_c, qdot):
        """Push the moving parts into OSQP and solve. Returns (q̈, slack, ms, res).

        ``setup()`` only when the row count changes the sparsity pattern;
        otherwise ``update()`` the vectors that move. NEVER returns ``None``:
        a failed solve BRAKES (``qp_failure_policy``, below) and reports which
        rung answered — the warm-start iterate is discarded so a bad solve
        cannot seed the next.

        ON FAILURE THE ANSWER IS A BRAKE, not the nominal. The old level-1 rung
        (``box_only_solve``) re-solved the SAME objective over the hard box with
        the barrier rows removed, i.e. it emitted clip(q̈_nom, box) at the exact
        tick the safety QP failed — the obstacle that made the QP infeasible is
        still there, and the command that gets sent is the one the task asked
        for. Braking on q̇ is the only answer that does not depend on the
        geometry that just failed to produce a solution. ``qp_failure_policy:
        box_only`` restores the old ladder for A/B measurement only.

        The brake is clipped into ``_state_lb/_state_ub`` — the acceleration +
        velocity + position braking box BEFORE the slew limit (STEP 4) — and not
        into the slew-tightened ``_box_lb/_box_ub``: a slew bound centred on a
        large previous acceleration can exclude every braking value, and the
        jerk bound must never be what stops the arm from stopping.

        ``brake_slew_limited`` then puts the jerk bound back WHERE IT FITS. The
        brake is a closed form, so with the bound off it ignores
        ``max_qddot_delta`` completely — and when the QP fails on only SOME
        ticks the command chatters between a slewed QP solution and an unslewed
        brake, tick after tick. Measured in the first recording of this change
        (sim_runs/task1_safe_fallback_20261104): the solver starved to 100
        iterations failed on 32 % of ticks, interleaved, and the arm thrashed.
        So the braking box is intersected with the slew box through the SAME
        ``apply_slew_limit`` the QP box uses, with the same yield rule: where
        the two are disjoint the state box wins and the brake jumps. Safety is
        unchanged — the state box still bounds the result either way — and only
        the path between the current acceleration and the braking value is
        smoothed.

        Solver exceptions from ``update()``/``setup()``/``solve()`` are failures
        like any other: OSQP raises on a pattern mismatch or a non-finite entry,
        and an exception escaping here would kill the timer callback and leave
        the arm running on the last published command forever.

        The row count is QUANTISED to ``qp_row_block`` first (see
        ``pad_rows_to_block``): the real n_c changes almost every rebuild, and
        re-``setup()``ing on each change was a per-tick allocate-and-factorize
        spike in a 100 Hz Python node. The caller's ``n_c`` is still the real
        one — padding is invisible to every diagnostic.
        """
        if getattr(self, '_qp2', None) is not None:
            return self._solve_rows(G, h_qp, n_c, qdot)
        if getattr(self, '_norm_family', False) and G is not None and n_c:
            # Stage 5 P2, family layout: divide each row's q̈ part and RHS by
            # max(‖a_i‖, floor). The feasible set of the HARD rows is unchanged;
            # the family slack is then priced per unit of q̈-space distance. The
            # caller's G and h_qp (diagnostics) are not touched.
            nrm = np.linalg.norm(G[:, :NV], axis=1)
            sc = 1.0 / np.maximum(nrm, self.P.cbf_row_norm_floor)
            G = G.copy(); G[:, :NV] *= sc[:, None]
            h_qp = h_qp * sc
        G, h_qp = pad_rows_to_block(G, h_qp, self.P.qp_row_block)
        # Slack layout (family / row_l1). getattr: lightweight test stubs of this
        # node predate the attributes and mean the historical layout.
        n_slack = getattr(self, '_n_slack', N_SLACK)
        n_slot = getattr(self, '_n_slot', 0)
        # TPPC v3/v4/v5 (unified campaign, opt-in): circulation inside THIS solve. Off: every name below is the
        # historical one (P_qp is self._P_csc, q_qp is self._qvec, the box is the node's box, n_sl = n_slack).
        P_qp, q_qp, box_lb, box_ub, n_sl, Px = self._P_csc, self._qvec, self._box_lb, self._box_ub, n_slack, None
        circ = getattr(self, '_circ_mode', None)
        if circ is not None:
            G, h_qp, P_qp, q_qp, box_lb, box_ub, n_sl, Px = self._circ_qp(G, h_qp, n_slack)
        n_rows = 0 if G is None else G.shape[0]
        l, u = build_osqp_bounds(G, h_qp, box_lb, box_ub)
        self._diag_slack[:] = 0.0
        res, x, why = None, None, ''
        t0 = time.perf_counter()
        hc_solved = False
        try:
            # Hard-constraint campaign (EXPERIMENTAL): an empty declared box is a mathematical infeasibility,
            # reported as such (status -100) without calling the solver; the fallback below answers it.
            if getattr(self, '_hc_on', False) and np.any(self._box_lb[:NV] > self._box_ub[:NV]):
                self._hc_status, self._hc_iters = -100, 0
                raise _HardBoxEmpty('declared hard box empty (mathematical infeasibility)')
            if n_rows != self._prev_nc or self._osqp_prob is None:
                self._prev_nc = n_rows
                self._osqp_prob = osqp.OSQP()
                # row_l1: the linear slack prices sit in q and OSQP's dual
                # tolerance scales with ||q||, so eps_rel is tightened there only
                # (fr3_control.yaml, obstacle_row_osqp_eps_rel). 'family' keeps
                # OSQP's defaults, i.e. the historical setup call exactly.
                tol = ({'eps_rel': float(self.P.obstacle_row_osqp_eps_rel)}
                       if n_slot else {})
                self._osqp_prob.setup(
                    P=P_qp, q=q_qp, A=build_osqp_A(G, NV, n_sl),
                    l=l, u=u, warm_start=True,
                    max_iter=self.P.osqp_max_iter, verbose=False, **tol)
            elif n_rows > 0:
                self._osqp_prob.update(q=q_qp, l=l, u=u,
                                       Ax=build_osqp_A(G, NV, n_sl).data,
                                       **({} if Px is None else {'Px': Px}))
            else:
                self._osqp_prob.update(q=q_qp, l=l, u=u, **({} if Px is None else {'Px': Px}))

            res = self._osqp_prob.solve()
            self._hc_status, self._hc_iters = int(res.info.status_val), int(res.info.iter)
            hc_solved = True      # (accept_iterate raises TypeError on an infeasible x of None: keep the status)
            x = accept_iterate(
                res.x, res.info.status_val, box_lb, box_ub, NV,
                solved=osqp.constant('OSQP_SOLVED'),
                inaccurate=(osqp.constant('OSQP_SOLVED_INACCURATE')
                            if self.P.accept_inaccurate_qp else -999))
            if x is None:
                why = str(res.info.status)
        except Exception as exc:                       # noqa: BLE001 — see docstring
            why = f'{type(exc).__name__}: {exc}'
            if not isinstance(exc, _HardBoxEmpty) and not hc_solved:
                self._hc_status, self._hc_iters = -200, 0
        solve_ms = (time.perf_counter() - t0) * 1e3

        # ── On failure: BRAKE. Never the nominal (see the docstring) ────
        level = OSQP_LEVEL_FULL
        if x is None:
            self._qp_fail_count += 1
            # getattr: lightweight test stubs of this node predate the knob,
            # and the safe policy is the one they are entitled to.
            if getattr(self.P, 'qp_failure_policy', 'brake') == 'box_only':
                # LEGACY, A/B only: same objective over the box alone, i.e. the
                # nominal clipped. A fresh instance so the failed warm start is
                # not reused.
                x = box_only_solve(self._P_csc, self._qvec, self._box_lb,
                                   self._box_ub, max_iter=self.P.osqp_max_iter)
                level = OSQP_LEVEL_BOX
            if x is None:
                # Unbound: test/test_safety_failure_policy.py drives _solve with a
                # SimpleNamespace stub, which has no methods of its own.
                lo, hi = CBFSafetyFilter._brake_box(self)
                x = np.concatenate([braking_command(qdot, lo, hi,
                                                    k_brake=self.P.k_brake),
                                    np.zeros(n_slack)])
                level = OSQP_LEVEL_BRAKE
            self.get_logger().error(
                f'QP not solved ({why}) → fallback level {level} '
                f'({LEVEL_NAMES[level]}) [qp_fail_count={self._qp_fail_count} '
                f'levels={self._fallback_count}]',
                throttle_duration_sec=0.5)
            self._osqp_prob, self._prev_nc = None, -1
        self._fallback_count[level] += 1
        self._last_level = level
        if circ is not None:
            # s_c is the circulation row's own slack, never a family slack: report it separately and hand the
            # family layout (q̈, family slacks) to everything below, exactly as without the formulation.
            self._circ_done(x, level, n_sl != n_slack, n_slack)
            x = x[:NV + n_slack]
        # The FULL slack of the emitted iterate, for the relaxed residuals
        # (OPEN_ISSUES S4). On a fallback rung the slack columns of G were not
        # part of the answer, so the honest value is zero: the brake relaxes
        # nothing, and reporting the failed iterate's slack would credit the
        # command with a relaxation it never got.
        tail = x[NV:]
        # getattr: test/test_safety_failure_policy.py drives this method with a
        # SimpleNamespace stub that predates the buffer.
        full = getattr(self, '_diag_slack_full', None)
        if full is None or full.shape[0] != tail.shape[0]:
            full = np.zeros(tail.shape[0])
            self._diag_slack_full = full
        if level == OSQP_LEVEL_FULL:
            np.copyto(full, tail)
        else:
            full[:] = 0.0
        if n_c > 0 and level == OSQP_LEVEL_FULL:
            np.copyto(self._diag_slack, x[NV:NX])
            if n_slot:
                # Report the obstacle family as its worst row, so /cbf_status,
                # CBFDIAG and the batch scorer read the same column in both modes.
                self._diag_slack[G_OBS] = max(self._diag_slack[G_OBS],
                                              float(np.max(x[NX:])))
        return x[:NV], float(self._diag_slack.max()), solve_ms, res, level

    def _solve_wei(self, G, h_qp, n_c, qdot, con, now):
        """R4: STEP 5 with Wei's circulation row (utils/wei_circulation.py). Same contract as _solve.

        'hard': the baseline problem plus the hard row cᵀq̈ >= d in one solve; if that solve fails, the
        UNCHANGED baseline _solve answers (status hard_infeasible — never counted as a hard success).
        'soft': the baseline _solve first; then the circulation row with its own slack s_c and every
        family slack capped at the baseline's; accepted only if solved and the caps hold.
        No obstacle row, or ||c|| < min_norm: the baseline _solve, status inactive / degenerate.
        """
        P = self.P
        nan = float('nan')
        info = (wei.circulation_row(con.A, con.h_bar, con.group, n_c, qdot, P)
                if (n_c and G is not None and con is not None)
                else dict(n_obs=0, phi=nan, h_min=nan, d=nan, c=None, a_phi=None, c_norm=0.0,
                          a_norm=0.0, orth=nan, w_max=nan, i_max=-1, status=wei.ST_INACTIVE))
        s_base = ctq_base = None
        s_c, circ_ms, iters = nan, 0.0, 0
        if info['status'] != wei.ST_SOLVED:
            out = self._solve(G, h_qp, n_c, qdot)
        elif self._wei_mode == 1:
            Ax, l, u, nr = wei.hard_problem(G, h_qp, info['c'], info['d'], self._box_lb,
                                            self._box_ub, n_slack=N_SLACK,
                                            block=self.P.qp_row_block)
            x, res, circ_ms = self._wei_osqp(('hard', nr), self._P_csc, self._qvec, Ax, l, u,
                                             self._box_lb, self._box_ub)
            if x is None:
                info['status'] = wei.ST_HARD_INFEASIBLE
                out = self._solve(G, h_qp, n_c, qdot)
                out = (out[0], out[1], out[2] + circ_ms, out[3], out[4])
            else:
                iters = int(res.info.iter)
                out = self._wei_accept(x, N_SLACK, res, circ_ms)
        else:
            out = self._solve(G, h_qp, n_c, qdot)
            s_base = np.array(self._diag_slack_full[:N_SLACK], dtype=np.float64)
            ctq_base = float(info['c'] @ out[0])
            if out[4] != OSQP_LEVEL_FULL:
                info['status'] = wei.ST_BASE_FAILED
            else:
                Ax, l, u, nr = wei.soft_problem(G, h_qp, info['c'], info['d'], self._box_lb,
                                                self._box_ub, s_base, n_slack=N_SLACK,
                                                block=self.P.qp_row_block,
                                                tol=P.wei_circ_slack_tol)
                qx = np.append(self._qvec, 0.0)
                x, res, circ_ms = self._wei_osqp(('soft', nr), self._wei_P_soft, qx, Ax, l, u,
                                                 l[-(NV + N_SLACK + 1):], u[-(NV + N_SLACK + 1):])
                if x is None:
                    info['status'] = wei.ST_SOFT_FAILED
                elif not wei.priority_ok(x[NV:NX], s_base, tol=P.wei_circ_slack_tol,
                                         solver_tol=wei.SOLVER_TOL):
                    info['status'] = wei.ST_SOFT_PRIORITY
                else:
                    iters = int(res.info.iter)
                    s_c = float(x[-1])
                    base_ms = out[2]
                    out = self._wei_accept(x[:-1], N_SLACK, res, base_ms + circ_ms, count=False)
                if info['status'] != wei.ST_SOLVED:
                    out = (out[0], out[1], out[2] + circ_ms, out[3], out[4])
        self._wei_counts[info['status']] += 1
        q_out = out[0]
        try:
            self._wei_msg.data = wei.diag_row(
                now, self._wei_mode, info, float(np.linalg.norm(qdot)),
                float(info['c'] @ q_out) if info['c'] is not None else nan, s_c,
                ctq_base if ctq_base is not None else nan, s_base,
                np.array(self._diag_slack_full[:N_SLACK]), circ_ms, iters)
            self._wei_pub.publish(self._wei_msg)
        except Exception as exc:                     # noqa: BLE001 — a diagnostic must not stop the loop
            self.get_logger().warn(f'cbf_circulation_diag publish failed: {exc}',
                                   throttle_duration_sec=5.0)
        if info['status'] in (wei.ST_HARD_INFEASIBLE, wei.ST_SOFT_FAILED, wei.ST_SOFT_PRIORITY):
            self.get_logger().warn(
                f'wei circulation: {wei.STATUS_NAMES[info["status"]]} (d={info["d"]:.3g}, '
                f'phi={info["phi"]:.4g}) -> baseline command '
                f'[counts {dict(zip(wei.STATUS_NAMES, self._wei_counts))}]',
                throttle_duration_sec=2.0)
        return out

    def _solve_tppc(self, G, h_qp, n_c, qdot):
        """R6 TPPC v1: STEP 5 with the soft circulation row (utils/tppc.py). Same contract as _solve.

        Lexicographic, as R4 'soft': the UNCHANGED baseline _solve first; then one more solve with every
        baseline row and box, every family slack capped at the baseline's (+ tppc_row_slack_tol), the row
        cᵀq̈ + s_c ≥ d (s_c ≥ 0, price ρ) and the normal guard a_nᵀq̈ ≥ a_nᵀq̈_base. Accepted only if solved
        and the caps and the guard hold (solver tolerance); otherwise the baseline command stands.
        """
        P = self.P
        info = self._tppc_rowinfo if (n_c and G is not None) else None
        out = self._solve(G, h_qp, n_c, qdot)
        st, sc, dat, dan = tppc_mod.RS_INACTIVE, float('nan'), float('nan'), float('nan')
        if info is not None:
            q_base = out[0]
            ctq_base = float(info['c'] @ q_base)
            an_base = float(info['a_n'] @ q_base)
            s_base = np.array(self._diag_slack_full[:N_SLACK], dtype=np.float64)
            if out[4] != OSQP_LEVEL_FULL:
                st = tppc_mod.RS_BASE_FAILED
            else:
                Ax, l, u, nr = tppc_mod.soft_guarded_problem(
                    G, h_qp, info['c'], info['d'], info['a_n'], an_base, self._box_lb, self._box_ub,
                    s_base, n_slack=N_SLACK, block=P.qp_row_block, tol=P.tppc_row_slack_tol)
                qx = np.append(self._qvec, 0.0)
                x, res, circ_ms = self._wei_osqp(('tppc', nr), self._tppc_P_soft, qx, Ax, l, u,
                                                 l[-(NV + N_SLACK + 1):], u[-(NV + N_SLACK + 1):])
                if x is None:
                    st = tppc_mod.RS_FAILED
                elif (not wei.priority_ok(x[NV:NX], s_base, tol=P.tppc_row_slack_tol,
                                          solver_tol=wei.SOLVER_TOL)
                      or float(info['a_n'] @ x[:NV]) < an_base - wei.SOLVER_TOL):
                    st = tppc_mod.RS_PRIORITY
                else:
                    sc = float(x[-1])
                    st = (tppc_mod.RS_SATISFIED if tppc_mod.row_satisfied(sc, info['d'], ctq_base)
                          else tppc_mod.RS_RELAXED)
                    dat = float(info['c'] @ x[:NV]) - ctq_base
                    dan = float(info['a_n'] @ x[:NV]) - an_base
                    out = self._wei_accept(x[:-1], N_SLACK, res, out[2] + circ_ms, count=False)
                if st in (tppc_mod.RS_FAILED, tppc_mod.RS_PRIORITY):
                    out = (out[0], out[1], out[2] + circ_ms, out[3], out[4])
            S = self._tppc_stats
            S['active'] += 1
            S['needed'] += int(ctq_base < info['d'] - tppc_mod.S_C_SATISFIED)
            S['kap_abs_sum'] += abs(info['kappa'])
            S['tx_neg'] += int(info['t'][0] < -0.5)
            if np.isfinite(info['tprog']):
                S['tprog_n'] += 1
                S['tprog_sum'] += info['tprog']
                S['tprog_neg'] += int(info['tprog'] < 0.0)
            if st in (tppc_mod.RS_SATISFIED, tppc_mod.RS_RELAXED):
                S['sc_sum'] += sc
                S['sc_max'] = max(S['sc_max'], sc)
                S['dat_sum'] += dat
                S['dan_min'] = min(S['dan_min'], dan)
        self._tppc_stats['counts'][st] += 1
        self._rows.diag_tppc_v1 = (
            f'{tppc_mod.ROW_STATUS[st]}/{sc:.3f}/'
            + (f"{info['kappa']:+.2f}/{info['tprog']:+.2f}/{info['t'][0]:+.2f}/{info['d']:+.2f}"
               if info is not None else 'nan/nan/nan/nan') + f'/{dat:+.2f}')
        S = self._tppc_stats
        na = max(S['active'], 1)
        ns = max(S['counts'][tppc_mod.RS_SATISFIED] + S['counts'][tppc_mod.RS_RELAXED], 1)
        self.get_logger().info(
            f'TPPCV1 counts={dict(zip(tppc_mod.ROW_STATUS, S["counts"]))} needed={S["needed"]} '
            f'sc_mean={S["sc_sum"] / ns:.4f} sc_max={S["sc_max"]:.4f} dat_mean={S["dat_sum"] / ns:.3f} '
            f'dan_min={S["dan_min"]:.4f} kap_abs_mean={S["kap_abs_sum"] / na:.3f} '
            f'tprog_mean={S["tprog_sum"] / max(S["tprog_n"], 1):+.3f} tprog_neg={S["tprog_neg"]}/'
            f'{S["tprog_n"]} tx_toward_base={S["tx_neg"]}/{S["active"]}',
            throttle_duration_sec=2.0)
        return out

    def _wei_osqp(self, key, P_csc, q, Ax, l, u, box_lb, box_ub):
        """One solve on the circulation instance: (x or None, res, ms). Same settings as _solve
        (warm start, max_iter, OSQP default tolerances); re-setup only when the pattern key changes."""
        res, x = None, None
        t0 = time.perf_counter()
        try:
            if key != self._wei_key or self._wei_prob is None:
                self._wei_key = key
                self._wei_prob = osqp.OSQP()
                self._wei_prob.setup(P=P_csc, q=q, A=Ax, l=l, u=u, warm_start=True,
                                     max_iter=self.P.osqp_max_iter, verbose=False)
            else:
                self._wei_prob.update(q=q, l=l, u=u, Ax=Ax.data)
            res = self._wei_prob.solve()
            x = accept_iterate(
                res.x, res.info.status_val, box_lb, box_ub, NV,
                solved=osqp.constant('OSQP_SOLVED'),
                inaccurate=(osqp.constant('OSQP_SOLVED_INACCURATE')
                            if self.P.accept_inaccurate_qp else -999))
        except Exception as exc:                     # noqa: BLE001 — same policy as _solve
            self.get_logger().warn(f'wei circulation solve raised {type(exc).__name__}: {exc}',
                                   throttle_duration_sec=2.0)
            x = None
        if x is None:
            self._wei_prob, self._wei_key = None, None
        return x, res, (time.perf_counter() - t0) * 1e3

    def _wei_accept(self, x, n_slack, res, ms, count=True):
        """_solve's bookkeeping for an accepted circulation iterate (level FULL)."""
        if count:
            self._fallback_count[OSQP_LEVEL_FULL] += 1
        self._last_level = OSQP_LEVEL_FULL
        tail = np.asarray(x[NV:NV + n_slack], dtype=np.float64)
        full = getattr(self, '_diag_slack_full', None)
        if full is None or full.shape[0] != tail.shape[0]:
            self._diag_slack_full = np.zeros(tail.shape[0])
        np.copyto(self._diag_slack_full, tail)
        np.copyto(self._diag_slack, x[NV:NX])
        return (np.array(x[:NV]), float(self._diag_slack.max()), ms, res, OSQP_LEVEL_FULL)

    def _solve_rows(self, G, h_qp, n_c, qdot):
        """Stage 5 P2/P3 STEP 5 (cbf_slack_mode != family). Same contract as _solve.

        The rows are the node's own (G, h_qp), decomposed back into
        aᵢᵀq̈ + mᵢ s ≥ bᵢ. The hard q̈ box is the STATE box when the slew is soft
        (the slew becomes soft rows inside the QP), else the node's state ∩ slew
        box exactly as STEP 4 built it. A failed solve brakes into the state
        box exactly as the historical path does. Diagnostics: the family slack
        reported is the largest per-row relief (bᵢ − aᵢᵀq̈ allowed) of that
        family, in the row's own units, so /cbf_status keeps its meaning; the
        relaxed residuals derived from it are therefore an upper bound on the
        relief any single row received.
        """
        P = self.P
        qp2 = self._qp2
        if G is not None and n_c:
            A, b, m, grp = decompose_rows(G[:n_c], h_qp[:n_c], NV, N_SLACK)
        else:
            A = b = m = grp = None
            n_c = 0
        if qp2.soft:
            lb, ub = self._state_lb, self._state_ub
        else:
            lb, ub = self._box_lb[:NV], self._box_ub[:NV]
        slew = float(self._diag_slew_delta_eff) if P.slew_box_enabled else float('inf')
        M = None
        tau_lim = 0.0
        if self._mass_fn is not None and self._js is not None:
            M = self._mass_fn(self._js.q)
            tau_lim = P.torque_rate_max * P.torque_rate_fraction * self._dt_qp
        self._diag_slack[:] = 0.0
        why, res = '', None
        try:
            res = qp2.solve(A, b, m, grp, -self._qvec[:NV], lb, ub, prev=self._qddot_prev,
                            slew_delta=slew, M=M, tau_lim=tau_lim)
            x = res.x
            why = res.status
        except Exception as exc:                       # noqa: BLE001 — see _solve
            x, why = None, f'{type(exc).__name__}: {exc}'
            qp2.reset()
        solve_ms = res.ms if res is not None else 0.0
        self._qp2_last = res
        level = OSQP_LEVEL_FULL
        if x is not None and why.startswith('B_fallback'):
            self._qp2_b_fallback = getattr(self, '_qp2_b_fallback', 0) + 1
            self.get_logger().warn(
                f'lexicographic stage B not solved ({why}): stage A/S iterate used '
                f'[count={self._qp2_b_fallback}]', throttle_duration_sec=0.5)
        if x is None:
            self._qp_fail_count += 1
            lo, hi = CBFSafetyFilter._brake_box(self)
            x = braking_command(qdot, lo, hi, k_brake=P.k_brake)
            level = OSQP_LEVEL_BRAKE
            self.get_logger().error(
                f'QP not solved ({why}) → fallback level {level} ({LEVEL_NAMES[level]}) '
                f'[qp_fail_count={self._qp_fail_count} levels={self._fallback_count}]',
                throttle_duration_sec=0.5)
        self._fallback_count[level] += 1
        self._last_level = level
        full = self._diag_slack_full
        full[:] = 0.0
        if n_c and level == OSQP_LEVEL_FULL:
            for g in range(N_SLACK):
                k = grp == g
                if np.any(k):
                    # relief in the row's units over m: the family-column value that would give
                    # the same relief, so family_violations' relaxed residual stays comparable
                    self._diag_slack[g] = float(np.max(res.s_row[k] / np.where(m[k] > 0, m[k], 1.0)))
            full[:N_SLACK] = self._diag_slack
        info = SimpleNamespace(iter=res.n_solves if res is not None else 0, status=why)
        return x, float(self._diag_slack.max()), solve_ms, SimpleNamespace(info=info), level

    def _report(self, now, con, h_qp, n_c, n_active, qdot, qddot_safe,
                qddot_nom, slack, solve_ms, res) -> None:
        """Solve-time line every 100 ticks, CBFDIAG line on its own throttle."""
        self._tick_count += 1
        slow = solve_ms > 5.0
        if slow and 'o9' in self._copts:
            # compute_opts o9: at most one slow-solve line per second (node clock); the count
            # every 100 ticks is unchanged
            slow = (now - self._last_slow_log) >= 1.0
            if slow:
                self._last_slow_log = now
        if self._tick_count % 100 == 0 or slow:
            # res is None when the solver itself raised (see _solve): there is
            # no iterate to describe, and this line must not be what takes the
            # node down on top of it.
            tail = (f'iter={res.info.iter} status={res.info.status} '
                    f'h_norm={float(np.linalg.norm(h_qp)):.2f}'
                    if n_c > 0 and res is not None else 'iter=- status=- h_norm=-')
            self.get_logger().info(
                f'tick={self._tick_count} n_c={n_c} solve={solve_ms:.2f}ms '
                f'qddot_nom_norm={float(np.linalg.norm(qddot_nom)):.2f} '
                f'qp_fails={self._qp_fail_count} fb={self._fallback_count} '
                f'slewconf=[{self._slew_conflict_ticks}, '
                f'{self._slew_conflict_joint_ticks}] '
                f'lock={self._lock_mag:.2f} ' + tail)
        if n_c > 0 and (now - self._last_diag_t) >= self.P.diag_period_s:
            self._last_diag_t = now
            self.get_logger().info(format_cbf_diag(
                now=now, con=con, rows=self._rows, caps=self._diag_caps,
                h_qp=h_qp, qdot=qdot, qdot_cbf=self._qdot_cbf,
                qddot_safe=qddot_safe, qddot_nom=qddot_nom,
                qddot_real=self._diag_qddot_real, slack=self._diag_slack,
                n_active_cps=n_active, vel_ratio=self._diag_vel_ratio,
                vel_bite=self._diag_vel_bite, slew_bite=self._diag_slew_bite,
                cap_age=self._diag_cap_age, w_task=self._diag_w_task,
                gov=self._diag_gov,
                iso_v_closing=float(self._status_msg.data[7])
                if len(self._status_msg.data) > 7 else 0.0,
                iso_stop=float(self._status_msg.data[8])
                if len(self._status_msg.data) > 8 else 0.0))

    # ═════════════════════════════════════════════════════════════════════
    #  Output
    # ═════════════════════════════════════════════════════════════════════

    def _brake_authority_fault(self, qddot_cmd, n_active: int) -> bool:
        """Is the arm actually DOING what the barrier told it to? [E]

        ``S_p`` assumes ``a_s`` is delivered. The q̈ → τ chain here is pure
        feed-forward (``M q̈ + C q̇``, no PD, no friction model), so "commanded"
        and "realized" are two different numbers and the gap between them is
        already visible on hardware as ``qdd_cmd_rad`` vs ``qdd_real_rad`` in the
        CBFDIAG line. If the realized acceleration is consistently a fraction of
        the commanded one while a barrier row is pushing, then every stopping
        distance computed from ``a_s`` is optimistic by exactly that fraction.

        ``frac = (q̈_real · q̈_cmd) / ‖q̈_cmd‖²`` — the PROJECTION, not the norm
        ratio: what matters is how much of the commanded direction is being
        delivered, and a large realized acceleration in some other direction is
        not braking authority.

        DIAGNOSTIC ONLY, and deliberately so until the fault rate is known on
        hardware: it raises ``fault_braking`` on cbf_status and logs, and does
        not stop. A stop on an unvalidated threshold in the q̈ → τ chain would
        fire on model error, not on danger.
        """
        P = self.P
        if not P.iso_enabled or n_active <= 0:
            self._brake_frac_run = 0
            return False
        n2 = float(qddot_cmd @ qddot_cmd)
        if n2 <= 0.25:                      # ‖q̈_cmd‖ <= 0.5 rad/s²: nothing asked
            self._brake_frac_run = 0
            return False
        frac = float(self._diag_qddot_real @ qddot_cmd) / n2
        self._diag_brake_frac = frac
        if frac >= P.iso_brake_frac_min:
            self._brake_frac_run = 0
            self._brake_frac_warned = False
            return False
        self._brake_frac_run += 1
        # iso_brake_frac_ticks is defined at 100 Hz, like the EMAs in __init__.
        if self._brake_frac_run < max(1, round(P.iso_brake_frac_ticks * P.qp_rate_hz / 100.0)):
            return False
        if not self._brake_frac_warned:
            self._brake_frac_warned = True
            self.get_logger().error(
                f'BRAKING AUTHORITY: realized/commanded acceleration = '
                f'{frac:.2f} < {P.iso_brake_frac_min:.2f} for '
                f'{self._brake_frac_run} ticks with {n_active} obstacle row(s) '
                f'violated. Every stopping distance derived from '
                f'iso_a_stop={P.iso_a_stop:.2f} m/s^2 is optimistic by about '
                f'this factor.\n'
                f'  q̈_cmd  = {np.round(qddot_cmd, 2).tolist()}\n'
                f'  q̈_real = {np.round(self._diag_qddot_real, 2).tolist()}\n'
                f'  Diagnostic only — no stop. Re-measure a_s with '
                f'scripts/iso_constants_measure.py stop.')
        return True

    def _empty_frame_fault(self, now: float) -> bool:
        """A run of empty distance frames that began while something was close.

        Returns True once the run exceeds ``iso_empty_frame_max_s``. Gated on
        ``iso_enabled``: the fault is an ISO-layer addition, and with the flag
        off an empty frame behaves exactly as it did before (no rows, no fault).
        """
        P = self.P
        if not P.iso_enabled or not self._empty_close or self._empty_since is None:
            return False
        run = now - self._empty_since
        if run <= P.iso_empty_frame_max_s:
            return False
        if not self._empty_faulted:
            self._empty_faulted = True
            self.get_logger().error(
                f'EMPTY distance frames for {run:.3f} s > '
                f'{P.iso_empty_frame_max_s:.3f} s, and the last frame that was '
                f'not empty had an obstacle inside '
                f'{P.zone_r_active * P.d_safe:.3f} m → braking, CBF rows '
                f'dropped. Perception is alive (it is still heartbeating) but '
                f'it has stopped SEEING something it was seeing.')
        return True

    def _on_iso_safety(self, msg: Float64MultiArray) -> None:
        if len(msg.data) >= 5:
            self._iso = [float(v) for v in msg.data]
            self._iso_stamp = self._now()

    def _iso_stop_active(self, now: float) -> bool:
        """Is the ISO layer demanding a stop right now?

        Two ways to answer yes, and the second is the one worth reading twice:

        * the monitor has LATCHED — the separation-distance bound was crossed;
        * the monitor's topic is STALE (or has never arrived). With
          ``iso_monitor_enabled`` the monitor is part of the safety chain, and a
          missing channel in a safety chain is a fault, not a quiet absence. The
          age is measured from node construction when nothing has ever arrived,
          so a monitor that never starts trips this within one
          ``distance_timeout`` rather than never.

        ``scripts/iso_preflight_check.py`` is what turns that into a startup
        failure instead of a braking robot; this is the runtime backstop.
        """
        P = self.P
        if not (P.iso_enabled and P.iso_monitor_enabled):
            return False
        if self._iso is not None and self._iso[0] >= 1.0:
            return True
        age = now - (self._iso_stamp if self._iso is not None else self._iso_start)
        if age > P.distance_timeout:
            self.get_logger().error(
                f'iso_safety stale ({age:.2f} s > {P.distance_timeout:.2f} s) '
                f'with iso_monitor_enabled → braking. The monitor is part of '
                f'the chain; a missing channel is a fault.',
                throttle_duration_sec=2.0)
            return True
        return False

    # ── Stage 5 extension: self-collision state timing (opt-in) ───────────

    def _sc_refresh(self, con, js, now):
        """The snapshot with its self-collision rows re-evaluated at the state
        sc_rows_refresh/sc_state_delay_s/sc_predict_s select; sets the age
        diagnostic (negative = a predicted state ahead of now)."""
        P = self.P
        q, qdot, t_state = js.q, js.qdot, js.stamp
        if self._js_hist is not None:
            old = self._js_hist.at_or_before(js.stamp - P.sc_state_delay_s)
            if old is None:                  # history too short: keep the snapshot
                self._diag_sc_age = now - float(getattr(con, 'state_stamp', float('nan')))
                return con
            t_state, q, qdot = old
        elif P.sc_predict_s > 0.0:
            tau = (now - js.stamp) + P.sc_predict_s
            q, qdot = predict_state(js.q, js.qdot, self._qddot_prev, tau)
            t_state = now + P.sc_predict_s
        self._diag_sc_age = now - t_state
        return self._sc_tick.refresh(con, q, qdot)

    def _qp_tick_timed(self) -> None:
        """_qp_tick plus one /NS_1/cbf_timing_diag row (cbf_timing_diag: true)."""
        t0w, t0 = time.time(), time.perf_counter()
        self._diag_tick_con = None
        self._diag_tick_pub = None
        self._diag_tick_now = self._now()
        self._qp_tick()
        self._publish_timing_diag(t0w, (time.perf_counter() - t0) * 1e3)

    def _publish_timing_diag(self, t_wall: float, exec_ms: float) -> None:
        """Layout (all ages in node-clock seconds, i.e. SIM seconds in Gazebo):
        [0] tick start (node clock)  [1] tick start (wall, time.time)
        [2] joint-state age at the tick (now − receipt)
        [3] joint-state transport (receipt − header stamp)
        [4] snapshot age (now − built_stamp)  [5] snapshot state age (now − state_stamp)
        [6] age of the state the self-collision rows used (negative = predicted)
        [7] last solve [ms wall]  [8] tick execution [ms wall]
        [9] sc refresh [ms wall] (NaN without refresh)  [10] self-collision rows
        [11] fallback level  [12] published (1/0)  [13..19] the published q̈_safe
        (NaN when nothing was published), [20] cdot correction min (last build)"""
        nan = float('nan')
        now = self._diag_tick_now
        js, con = self._js, self._diag_tick_con
        pub = self._diag_tick_pub
        n_sc = nan
        if con is not None:
            n_sc = float(np.count_nonzero(con.group == G_SC))
        self._timing_msg.data = [
            now, t_wall,
            now - js.stamp if js is not None else nan,
            (js.stamp - self._js_hdr_stamp) if js is not None else nan,
            now - float(getattr(con, 'built_stamp', nan)) if con is not None else nan,
            now - float(getattr(con, 'state_stamp', nan)) if con is not None else nan,
            float(self._diag_sc_age) if con is not None else nan,
            float(getattr(self, '_diag_solve_ms', nan)),
            exec_ms,
            float(self._sc_tick.last_wall_ms) if (self._sc_tick is not None
                                                 and con is not None) else nan,
            n_sc,
            float(getattr(self, '_last_level', nan)),
            1.0 if pub is not None else 0.0,
            *([float(v) for v in pub] if pub is not None else [nan] * NV),
            float(getattr(self._sc_builder, 'last_cdot_corr_min', nan))
            if self._sc_builder is not None else nan,
        ]
        self._timing_pub.publish(self._timing_msg)

    # ── F-8-109: is anything publishing the stamped nominal we subscribed to? ──

    def _on_nom_incompatible_qos(self, info) -> None:
        self.get_logger().error(
            f'nominal_source=stamped: a publisher of {self._nom_stamped_topic} offers '
            f'QoS incompatible with this reader (last policy kind '
            f'{getattr(info, "last_policy_kind", "?")}, total {info.total_count}); '
            'its samples are never delivered and every tick brakes')

    def _check_stamped_nominal(self) -> None:
        """ERROR (repeated every nominal_stamped_check_s until fixed; the timer is
        periodic and cancelled once satisfied) when the stamped nominal has no
        publisher, a publisher of another type, or only QoS-incompatible ones."""
        topic = self._nom_stamped_topic
        infos = self.get_publishers_info_by_topic(topic)
        problems = []
        ok = 0
        for inf in infos:
            if inf.topic_type != 'franka_msgs/msg/Float64StampedArray':
                problems.append(f'{inf.node_name}: type {inf.topic_type}')
                continue
            comp = qos_check_compatible(inf.qos_profile, self._nom_stamped_qos)
            if comp[0].name == 'ERROR':
                problems.append(f'{inf.node_name}: incompatible QoS ({comp[1]})')
            else:
                ok += 1
        if ok:
            if not self._nom_check_ok:
                self.get_logger().info(
                    f'nominal_source=stamped: {ok} compatible publisher(s) on {topic}'
                    + (f'; ignored: {problems}' if problems else ''))
            self._nom_check_ok = True
            if self._nom_check_timer is not None:
                self._nom_check_timer.cancel()
            return
        self._nom_check_ok = False
        self.get_logger().error(
            f'nominal_source=stamped but no compatible publisher on {topic} '
            f'({"none" if not infos else "; ".join(problems)}): every QP tick brakes '
            '(-k_brake*qdot). Set publish_stamped_nominal: true on the commander, or '
            'nominal_source: unstamped (F-8-109).')

    def _publish(self, qddot_safe) -> None:
        """Send q̈_safe, and remember it: the NEXT tick's slew box is centred on
        what actually went out, not on whatever the QP happened to compute."""
        self._qddot_prev[:] = qddot_safe
        msg = Float64MultiArray()
        msg.data = qddot_safe.tolist()
        self._pub.publish(msg)
        if self._timing_pub is not None:
            self._diag_tick_pub = msg.data

    def _publish_status(self, n_c, slack, fault, n_act, d_obs=float('inf'),
                        qdot=None, con=None) -> None:
        """/cbf_status = [n_rows, slack, fault, n_violated, d_min, + ISO tail].

        ``fault_braking`` marks a SAFETY-CHAIN fault (state stale or frozen,
        perception stale, QP failed) — distinct from n_c = 0 during normal
        "nothing nearby" operation. ``d_obs`` is the closest obstacle gap, which
        the commander's phase governor reads: slowing on genuine proximity is
        safe, slowing on tracking error deadlocks (error grows → phase freezes →
        reference parked on the blocked pose → the CBF keeps blocking).

        ISO tail (roadmap Step 10), APPENDED so every existing consumer keeps
        working — both of them (frame_grabber, rl_policy_commander) index
        positionally behind a ``len()`` guard::

            data[5] S_p_min        [m] separation distance the worst CP needs
            data[6] v_cap_min      [m/s] tightest SSM speed cap
            data[7] v_closing_max  [m/s] fastest closing speed of any CP
            data[8] iso_stop_latched
            data[9]  v_obs_cond     [m/s] largest CONDITIONED closing speed any
                                    row used (post median / deadband / clamp) —
                                    the retreat cap's and the evasion's input
            data[10] v_obs_hdot     [m/s] the signed n̂ᵀv_track of largest
                                    magnitude that entered ḣ (enable_vobs_in_hdot)

        data[11..] is the rest of ``cbf_diagnostics.STATUS_FIELDS`` (schema
        version 2): the fallback rung, slew conflicts, solve and tick timing,
        the three geometry ages, per-family slack, and the build wall time. The
        field ORDER is the schema's, and that module is the single definition of
        it — every consumer reads the row by zipping against ``STATUS_FIELDS``.
        Appending stays safe for the positional consumers (frame_grabber,
        rl_policy_commander, experiment_logger, pentagon_qddot_commander): all
        of them index behind a ``len() >= k`` guard.

        The MONITOR's numbers win when its message is fresh: it is the channel
        that decides, and publishing the filter's own opinion next to a monitor
        that disagrees would make the log unreadable at exactly the moment it
        matters. With no monitor running, the fields fall back to what the row
        builder computed this rebuild, and ``v_closing_max`` is measured here
        from the obstacle rows directly.
        """
        iso = self._iso
        fresh = (iso is not None
                 and (self._now() - self._iso_stamp) < self.P.distance_timeout)
        if fresh:
            s_p, v_cap, v_cls, latched = iso[2], iso[3], iso[4], iso[0]
        else:
            rows = self._rows
            s_p = float(getattr(rows, 'diag_ssm_sp', 0.0))
            v_cap = float(getattr(rows, 'diag_ssm_cap', float('inf')))
            v_cls = 0.0
            if con is not None and qdot is not None and con.A.shape[0]:
                sep = con.A @ qdot          # + = separating, so closing is -sep
                obs_rows = con.group == G_OBS
                if obs_rows.any():
                    v_cls = max(float(-np.min(sep[obs_rows])), 0.0)
            latched = 0.0
        # ── data[9..10]: what the barrier was actually FED ──────────────
        # The tracker's raw velocity is on the wire (LinkDistance.obstacle_
        # velocity) and is easy to log, but between it and the barrier sits a
        # 5-frame median, a deadband and a clamp. Logging only the raw input
        # and reasoning about the output is how a filter's own artefacts get
        # attributed to the thing it filters: measured on a hardware run, the
        # raw tracker peaked at 3.84 m/s while 24 of its 34 excursions lasted a
        # single perception frame — exactly what a 5-frame median removes by
        # construction. These two are the CONDITIONED values, so the question
        # "does the artefact reach the barrier" is answerable from a bag.
        #
        # Both are per-REBUILD (50 Hz) maxima, not per-QP-tick: they are the
        # builder's own diagnostics, and they hold whatever the last rebuild
        # saw until the next one replaces them.
        rows = self._rows
        # ── data[11..]: the SCHEMA tail (utils/cbf_diagnostics.STATUS_FIELDS) ──
        # Every field here answers a question that was previously answerable
        # only from a log line, i.e. not at all off a bag: which rung answered
        # this tick, how long the solve took, how late the tick was, and — the
        # three ages — how old the geometry the command was computed from
        # actually is. The last point is the one that needed a contract: the
        # node holds a 50 Hz constraint snapshot while newer distance frames
        # keep arriving, so `_obs` is NOT the frame the rows came from.
        # `con.capture_stamp` is, and the two ages differ by exactly the
        # staleness that OPEN_ISSUES F5 is about.
        #
        # NaN is "not measured" throughout (see the module docstring), which is
        # what the early-return paths in _qp_tick report: they publish a status
        # row without ever reaching the solve.
        nan = float('nan')
        now = self._now()
        obs, js = getattr(self, '_obs', None), getattr(self, '_js', None)
        sl = getattr(self, '_diag_slack', None)
        conf = getattr(self, '_diag_slew_conflict', None)
        # getattr: the lightweight node stubs in the status-contract tests
        # predate these buffers, and "not measured" is the honest answer for a
        # caller that never ran a tick.
        nanf = np.full(len(FAMILIES_ALL), nan)
        v_raw = getattr(self, '_diag_viol_raw', nanf)
        v_rel = getattr(self, '_diag_viol_relaxed', nanf)
        n_hist = len(FAMILIES)          # the six whose columns are interleaved
        n_tail = len(FAMILIES_ALL) - n_hist
        self._status_msg.data = [
            float(n_c), slack, fault, float(n_act), d_obs,
            float(s_p), float(v_cap), float(v_cls), float(latched),
            float(getattr(rows, 'diag_v_obs', 0.0)),
            float(getattr(rows, 'diag_vobs_hdot', 0.0)),
            float(getattr(self, '_last_level', OSQP_LEVEL_FULL)),
            float(np.count_nonzero(conf)) if conf is not None else nan,
            float(getattr(self, '_diag_solve_ms', nan)),
            float(getattr(self, '_diag_tick_gap_ros', nan)),
            now - float(js.stamp) if js is not None else nan,
            now - float(getattr(con, 'capture_stamp', nan)) if con is not None else nan,
            now - float(obs.stamp) if obs is not None else nan,
            now - float(getattr(con, 'built_stamp', nan)) if con is not None else nan,
            # Per-family slack of the emitted command, then its UNRELAXED and
            # SLACK-RELAXED positive residuals (OPEN_ISSUES S4, closed
            # 2026-11-07). Each family keeps its own units -- an obstacle row is
            # [m/s^2], a joint-limit row is not -- so these must not be compared
            # across families; see the cbf_diagnostics module docstring.
            # violation_without_slack_* > 0 is the one that matters: it says the
            # emitted command does not satisfy that family's row even before the
            # slack it was allowed to buy.
            *(float(sl[g]) if sl is not None and g < len(sl) else nan
              for g in range(n_hist)),
            *(float(v) for v in v_raw[:n_hist]),
            *(float(v) for v in v_rel[:n_hist]),
            float(getattr(con, 'build_wall_ms', nan)) if con is not None else nan,
            # ── schema v3 tail: the families added after v2 ────────────────
            # Appended, one column each, so no v2 index moves. The slice is
            # driven by FAMILIES_ALL rather than by a literal 6, so adding a
            # family to the QP extends this automatically instead of silently
            # reporting the wrong column.
            *(float(sl[n_hist + k]) if sl is not None and n_hist + k < len(sl)
              else nan for k in range(n_tail)),
            *(float(v) for v in v_raw[n_hist:]),
            *(float(v) for v in v_rel[n_hist:]),
        ]
        self._status_pub.publish(self._status_msg)

    def _now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9


EXECUTOR_MODES = ('multi', 'single')   # == CBF_PARAM_SPEC['executor_mode'] choices
MULTI_EXECUTOR_THREADS = 3


def _arm_mass_matrix_fn(armature=None):
    """Stage 5 P3: q (7,) -> M(q) (7, 7) of the arm WITH the hand, i.e. the model
    qddot_to_torque turns q̈_safe into torque with (generate_urdf_from_xacro), so
    the torque-rate rows bound the torque step that node will actually command.
    *armature*: that node's sim-only ff_armature (rotor disks), or None."""
    from franka_experiments.utils.kinematics import (
        generate_urdf_from_xacro, load_pinocchio_model, resolve_arm_joint_ids)
    model, data = load_pinocchio_model(generate_urdf_from_xacro())
    jids = resolve_arm_joint_ids(model)
    if armature is not None:
        from franka_experiments.nodes.qddot_to_torque import add_rotor_armature
        add_rotor_armature(model, jids, armature)
        data = model.createData()
    qi = [model.joints[j].idx_q for j in jids]
    vi = np.array([model.joints[j].idx_v for j in jids])
    q_full = pin.neutral(model)

    def mass(q7):
        q_full[qi] = q7
        M = pin.crba(model, data, q_full)
        M = np.triu(M) + np.triu(M, 1).T
        return M[np.ix_(vi, vi)]
    return mass


def make_executor(mode: str, qp_thread_fifo_prio: int = 0):
    """The rclpy executor that spins the filter, from ``P.executor_mode`` (R1).

    ``'multi'`` is the historical executor: ``MultiThreadedExecutor`` with three
    pooled workers, sized for the three callback groups (I/O, constraint
    builder, QP loop). It was meant to keep the QP tick from waiting on
    perception, but every callback holds
    the GIL, so the workers take turns and a tick that falls due while a
    rebuild runs waits for it anyway (QP_PERFORMANCE_ROOT_CAUSE.md, F-8-14).
    ``'single'`` runs the same callbacks on one thread, one at a time, in the
    order the executor finds them ready: a tick then waits for at most the
    remainder of one callback, with no GIL hand-offs. The callbacks, the QP and
    every parameter are identical in both modes; only their scheduling differs.

    Args:
        mode: ``'multi'`` or ``'single'``.
        qp_thread_fifo_prio: ``P.qp_thread_fifo_prio``. A positive value puts
            the thread running ``_qp_tick`` on SCHED_FIFO; in ``'single'`` that
            thread runs EVERY callback, so the whole node would become FIFO.
            That combination is untested and is refused.

    Raises:
        ValueError: an unknown mode, or ``'single'`` with a positive FIFO
            priority. ``declare_from_spec`` already rejects an unknown mode at
            construction; this check keeps the function safe on its own.
    """
    if mode == 'multi':
        return MultiThreadedExecutor(num_threads=MULTI_EXECUTOR_THREADS)
    if mode == 'single':
        if qp_thread_fifo_prio > 0:
            raise ValueError(
                f'executor_mode "single" with qp_thread_fifo_prio='
                f'{qp_thread_fifo_prio}: refused. The single executor thread '
                f'runs every callback, so this would put the whole node on '
                f'SCHED_FIFO (untested). Set qp_thread_fifo_prio: 0 or use '
                f'executor_mode "multi".')
        return SingleThreadedExecutor()
    raise ValueError(f'executor_mode {mode!r}: expected one of '
                     f'{list(EXECUTOR_MODES)}')


class _HardBoxEmpty(Exception):
    """Hard-constraint campaign: the declared box is empty, so the QP is infeasible before any row."""


def main(args=None):
    rclpy.init(args=args)
    node = CBFSafetyFilter()
    try:
        executor = make_executor(node.P.executor_mode,
                                 node.P.qp_thread_fifo_prio)
    except ValueError as exc:
        node.get_logger().error(str(exc))
        node.destroy_node()
        rclpy.shutdown()
        raise
    node.get_logger().info(
        f'executor_mode={node.P.executor_mode} ({type(executor).__name__})')
    executor.add_node(node)
    try:
        executor.spin()
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
