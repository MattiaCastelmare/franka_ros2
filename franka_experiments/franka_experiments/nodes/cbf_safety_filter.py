#!/usr/bin/env python3
"""CBF safety filter — acceleration-level, three rates, one process.

    I/O callbacks (event-driven)     perception group        control group
    ────────────────────────────     ────────────────        ─────────────
    /joint_states  ─┐                50 Hz: Pinocchio        300 Hz: OSQP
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

import numpy as np
import osqp
import pinocchio as pin
import rclpy
import scipy.sparse as sparse
from franka_msgs.msg import MultiLinkDistance
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray

from franka_experiments.utils.cbf_hard_limits import (
    FR3_VEL_Q_REF_LOWER,
    FR3_VEL_Q_REF_UPPER,
    apply_slew_limit,
    position_velocity_accel_box,
)
from franka_experiments.utils.cbf_zones import ladder_from_params, ZONE_NAMES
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
    pad_rows_to_block,
    tangential_bias,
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
    G_PRED,
    G_WS,
    G_SING,
    G_SPD,
    HARD_GROUPS,
    NV,
    NX,
    N_SLACK,
    ConstraintBuilder,
    JointSnap,
    NomSnap,
    Obstacle,
    ObstacleSnap,
    build_optional_row_builders,
)
from franka_experiments.utils.config import (
    load_cbf_config,
    load_franka_joint_limits,
)
from franka_experiments.utils.kinematics import (
    CBFKinematics,
    build_urdf_no_hand,
)
from franka_experiments.utils.logging_utils import (
    format_cbf_diag,
    format_velocity_summary,
)
from franka_experiments.utils.perception_msgs import labelled_links
from franka_experiments.utils.rate_scaling import FrameRateEstimator
from franka_experiments.utils.node_runtime import spin_quietly, teardown
from franka_experiments.utils import shield_rows as shield_rows_msg


#: Slack price of the task-space speed family when the SSM rows drive it [E]: above rho_slack (1000), so the obstacle
#: rows cannot buy their way past the separation-distance cap. A fixed relation, not a parameter.
_ISO_RHO_SLACK_SPEED = 2000.0


class CBFSafetyFilter(Node):

    # ═════════════════════════════════════════════════════════════════════
    #  Construction
    # ═════════════════════════════════════════════════════════════════════

    def __init__(self, **node_kwargs):
        # node_kwargs (context, parameter_overrides): the shield of scripts/mpc_human_replay.py
        super().__init__('cbf_safety_filter', **node_kwargs)

        # ── 1. Configuration ────────────────────────────────────────────
        # Every knob comes from config/fr3_control.yaml and from nowhere else;
        # utils.config.CBF_PARAM_SPEC carries only the type and the validation
        # range. A missing key is a startup failure naming the key.
        topics, P = load_cbf_config(self)
        self.P = P
        # ISO 10218 layer: inert with iso_enabled false. Everything it changes (d_safe floor, S_h, PFL ceiling, SSM
        # slack price) is applied here, on P, before anything reads it.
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
        opt = build_optional_row_builders(P, kin, self.get_logger())

        # The one object that turns a (joint state, obstacle) pair into rows: stateful, driven at the constraint rate.
        # Perception rate, measured: the v_obs conditioning is written in durations, and the two evidence gates that
        # stay counts of measurements are derived from the rate the stream actually arrives at (obstacle_input_rate_hz
        # until the measurement settles; a different rate costs a log line and a re-derivation).
        self._in_rate = FrameRateEstimator(
            nominal_hz=float(getattr(P, 'obstacle_input_rate_hz', 30.0)))
        self._prev_dist_stamp = None
        #: Whether the first settled measurement has been reported (else a nominal-rate stream logs nothing).
        self._in_rate_logged = False
        self._rows = ConstraintBuilder(
            P, kin, q_min=self._q_min, q_max=self._q_max,
            acc_lb=self._lb, acc_ub=self._ub, logger=self.get_logger(),
            brake_acc=self._brake_acc,
            qdot_max=self._qdot_max, **opt)

        # 4. QP, preallocated once. Slack penalty QUADRATIC (½ρs², C¹ at s=0) and one slack per FAMILY (a shared slack
        # let a joint-limit row in radians relax every self-collision row in metres). With the ISO SSM rows on, the
        # speed family is priced above the obstacle family so the barrier cannot buy its way past the cap; still a
        # price, not a hard row (infeasible exactly when the arm is over the cap): iso_safety_monitor enforces. [E]
        rho_spd = P.rho_slack_link_speed
        if P.iso_enabled and P.iso_ssm_speed_rows:
            rho_spd = max(rho_spd, _ISO_RHO_SLACK_SPEED)
            self.get_logger().info(
                f'ISO SSM speed rows ON: rho_slack_link_speed '
                f'{P.rho_slack_link_speed:.0f} -> {rho_spd:.0f} '
                f'(above rho_slack={P.rho_slack:.0f})')
        P_mat = np.eye(NX)
        for g, rho in ((G_OBS,  P.rho_slack),
                       (G_SC,   P.rho_slack_self_collision),
                       (G_QLIM, P.rho_slack_joint_limit),
                       (G_SING, P.rho_slack_singularity),
                       (G_CAP,  P.rho_slack_retreat),
                       (G_SPD,  rho_spd),
                       (G_PRED, P.rho_slack_prediction),
                       (G_WS,   P.rho_slack_workspace)):
            P_mat[NV + g, NV + g] = rho
        self._P_csc = sparse.csc_matrix(P_mat)
        self._qvec = np.zeros(NX)
        self._box_lb = np.concatenate([self._lb, np.zeros(N_SLACK)])
        self._box_ub = np.concatenate([self._ub, np.full(N_SLACK, 1e6)])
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
        # Per-tick EMAs (and iso_brake_frac_ticks) are defined at 100 Hz in the YAML; re-expressed per actual tick
        # (a**k, n/k with k = dt_qp / 10 ms) so a faster QP does not shorten every filter.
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
                f'zone ladder (x d_safe={P.d_safe} m): {self._zones.describe()}')
        self._zone_held = False     # edge detector for the hold-zone log line
        self._diag_w_task = 1.0     # last task weight, for CBFDIAG
        # State governor: the SECOND task switch, on the arm's own state (velocity envelope, sigma_min, self-collision
        # gap) rather than the obstacle gap; multiplied with the ladder's weight (the tighter wins).
        self._gov = governor_from_params(P, self.get_logger())
        self._gov_held = False      # edge detector for the suspension log line
        self._diag_gov = None       # last GovernorState, for CBFDIAG

        # ── 5. Shared state (lock-free: one immutable snapshot per producer,
        #       published by a single atomic attribute assignment) ────────
        self._js = self._nom = self._obs = self._con = None
        self._js_frozen_since = None
        self._qdot_cbf = np.zeros(NV)
        self._qddot_prev = np.zeros(NV)
        self._nom_prev = np.zeros(NV)   # last tick's (biased) nominal, for the livelock test
        self._tan_bias = np.zeros(NV)   # EMA state for tangential_bias, below
        self._esc_bias = np.zeros(NV)   # EMA state for the lateral-evasion bias
        self._outrun_bias = np.zeros(NV)  # EMA state for the Phase-2 escape bias

        # ── 6. Diagnostics ──────────────────────────────────────────────
        self._diag_slack = np.zeros(N_SLACK)
        self._diag_vel_ratio = np.zeros(NV)
        self._diag_vel_bite = np.zeros(NV, dtype=bool)
        self._diag_slew_step = np.zeros(NV)
        self._diag_slew_bite = np.zeros(NV, dtype=bool)
        self._diag_qddot_real = np.zeros(NV)
        self._diag_qdot_prev = self._diag_t_prev = None
        self._diag_cap_age = 0.0
        self._diag_caps = (0.0, 0.0, 0.0, 0.0)
        self._cap_warned = False
        self._last_diag_t = 0.0
        self._last_tick_t = None
        self._tick_count = 0
        self._priority_set = False
        self._gap_warn_thr_ms = P.tick_gap_warn_factor * 1000.0 * self._dt_qp

        # ── 7. ROS wiring ───────────────────────────────────────────────
        # ── Callback groups: QP loop must never wait on perception ──────────
        grp_io   = MutuallyExclusiveCallbackGroup()
        grp_perc = MutuallyExclusiveCallbackGroup()
        grp_ctrl = MutuallyExclusiveCallbackGroup()

        # depth=1: always the latest sample. joint_states_fast (the controller's republished state with q̇), falling back
        # to joint_states_topic.
        js_topic = topics.get('joint_states_fast',
                              topics['joint_states_topic'])
        self.create_subscription(
            JointState, js_topic, self._on_joint_state,
            QoSProfile(depth=1), callback_group=grp_io)
        self.create_subscription(
            Float64MultiArray, topics['qddot_nom'], self._on_qddot_nom,
            QoSProfile(depth=1), callback_group=grp_io)
        # Source 0 is per_link_distances; extra sources (e.g. human_distance) are
        # merged into the same snapshot, each with its own labels and capture time.
        self.declare_parameter('extra_distance_topics', [''])
        extra = [t for t in self.get_parameter('extra_distance_topics').value if t]
        self._dist_topics = [topics['per_link_distances']] + extra
        self._obs_src = {}
        for src, topic in enumerate(self._dist_topics):
            self.create_subscription(
                MultiLinkDistance, topic,
                lambda msg, src=src: self._on_distances(msg, src),
                QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT),
                callback_group=grp_io)
        if extra:
            self.get_logger().info(f'distance sources: {self._dist_topics}')

        self._pub = self.create_publisher(
            Float64MultiArray, topics['qddot_safe'], 10)

        # Shield-aware MPC (2/12/2026, utils/shield_rows.py): this filter's rows, once per geometry rebuild, for
        # the MPC in front of it to hold its first input to. Off by default (easy_torque turns it on behind
        # an MPC that reads them).
        self._shield_pub = None
        self._shield_con = None          # the snapshot last published (one message per rebuild)
        self._shield_id = 0
        if getattr(P, 'publish_shield_rows', False):
            self._shield_pub = self.create_publisher(
                Float64MultiArray, topics.get('shield_rows', shield_rows_msg.DEFAULT_TOPIC), 10)
            self._shield_msg = Float64MultiArray()

        # /NS_1/cbf_status, see the contract in fr3_control.yaml (diag_period_s). data[4] = closest OBSTACLE surface gap
        # [m] (+inf when nothing is in range): the commander's phase governor slows the reference on it, never on
        # tracking error (an error-driven governor deadlocks with the CBF). data[3] counts rows actually VIOLATED,
        # data[0] rows present. fault_braking = a safety-chain fault forced braking without rows (stale distances,
        # QP failure), distinct from "no obstacle near". Consumers index positionally: append only.
        self._status_pub = self.create_publisher(
            Float64MultiArray, topics.get('cbf_status', '/NS_1/cbf_status'), 10)
        self._status_msg = Float64MultiArray()
        self._status_msg.data = [0.0, 0.0, 0.0, 0.0, float('inf'),
                                 0.0, float('inf'), 0.0, 0.0,
                                 0.0, 0.0]

        # ISO layer: the filter SHAPES, iso_safety_monitor ENFORCES; when it latches the filter brakes without
        # consulting the rows. Subscribed unconditionally (no traffic when the monitor is off).
        # Empty-frame run: a frame with no valid entry is normal when nothing is near and a FAULT when something was
        # close a moment ago. Braking-authority fault: consecutive ticks on which the realised acceleration delivered
        # less than iso_brake_frac_min of the commanded one with an obstacle row active.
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
        self.create_timer(1.0 / P.qp_rate_hz, self._qp_tick,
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
        """Apply and CHECK the ISO layer (no-op when ``iso_enabled`` is false). All three steps RAISE rather than clamp:
        an envelope that quietly moves when it cannot be met reads like a guarantee and is not one.

        1. d_safe floor: ISO 10218-2:2025 Annex L, S_p = motion terms + C + Z_d + Z_r. The motion terms are enforced
           elsewhere (the velocity standoff carries S_h, the SSM speed cap S_r + S_s) [E]; C + Z_d + Z_r, required
           even from standstill, is what d_safe must cover [R]. With the conformant C = 0.85 m the floor is 0.92 m and
           this check fails on this cell: correct, and there is no bypass.
        2. S_h: ``velocity_standoff_time_s`` becomes ``T_r + v_h/a_s`` ([S] structure, [E] parameterisation).
        3. PFL ceiling: ``link_speed_max <= iso_v_pfl`` and ``retreat_cap_max_speed < link_speed_max``.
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

        # 2. S_h through the velocity standoff: T_s = v_h/a_s (bounding the robot's stopping time by the human approach
        # speed is the roadmap's [E] parameterisation, not a term of the standard).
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
        """Run every per-tick code path once with dummy data, results discarded: the first real tick after startup
        stalled 400-800 ms on one-shot lazy costs (first Pinocchio FK on a frame, frame-id cache, OSQP setup and library
        init, cold pages). Paid here, with the robot still. Nothing is published and the real OSQP state is untouched
        (throwaway instances); a failing step only logs a warning.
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
            prob0.setup(P=self._P_csc, q=self._qvec, A=build_osqp_A(None, NV, N_SLACK),
                        l=l0, u=u0, warm_start=True,
                        max_iter=self.P.osqp_max_iter, verbose=False)
            prob0.solve()

            G1 = np.zeros((1, NX)); G1[0, NV + G_OBS] = -1.0   # dummy row
            h1 = np.array([1.0])
            l1, u1 = build_osqp_bounds(G1, h1, self._box_lb, self._box_ub)
            prob1 = osqp.OSQP()
            prob1.setup(P=self._P_csc, q=self._qvec, A=build_osqp_A(G1, NV, N_SLACK),
                        l=l1, u=u1, warm_start=True,
                        max_iter=self.P.osqp_max_iter, verbose=False)
            prob1.update(q=self._qvec, l=l1, u=u1, Ax=build_osqp_A(G1, NV, N_SLACK).data)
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

        # DIAGNOSTIC ONLY: realised q̈ = EMA'd finite difference of the measured q̇, on the header stamp (receipt jitter
        # would corrupt the derivative), guarded to a sane interval.
        t_hdr = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if self._diag_qdot_prev is not None and self._diag_t_prev is not None:
            dt = t_hdr - self._diag_t_prev
            if 1e-4 < dt < 0.1:
                raw = (qdot - self._diag_qdot_prev) / dt
                a   = self.P.diag_qddot_alpha
                self._diag_qddot_real = a * self._diag_qddot_real + (1.0 - a) * raw
        self._diag_qdot_prev = qdot
        self._diag_t_prev    = t_hdr

    def _on_qddot_nom(self, msg: Float64MultiArray) -> None:
        data = np.asarray(msg.data, dtype=np.float64)
        if data.shape == (NV,):
            self._nom = NomSnap(data, self._now())

    def _track_input_rate(self, t_cap: float) -> None:
        """Measure the distance stream (on the CAPTURE stamp: the gates count perception measurements) and re-derive
        the evidence gates when the rate moves materially. One subtraction per message in the steady state.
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

    def _on_distances(self, msg: MultiLinkDistance, src: int = 0) -> None:
        P = self.P
        # The track fields are read in every mode (cheap; the diagnostics then show what the tracker says even while the
        # residual drives the barrier); zeros = "no track". The control-point label comes from
        # perception_msgs.labelled_links, the one definition of the convention (positional over every entry, invalid
        # ones included), carried on Obstacle.cp_label.
        parsed = []
        for cp_label, ld in labelled_links(msg):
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
                cp_label=cp_label if src == 0 else f'{src}:{cp_label}',
                src=src,
                **self._latency_fields(ld),
                **self._range_field(ld),
            ))
        items = tuple(parsed)
        now = self._now()
        # Capture time with a plausibility guard (an unset stamp reads 0.0, a skew makes Δt negative): outside a sane
        # window behind `now`, fall back to the receipt time.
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
        self._obs_src[src] = ObstacleSnap(items, now, t_cap)
        # Rate and capture age of one stream only: the lowest source publishing
        if src == min(self._obs_src):
            self._diag_cap_age = age
            self._track_input_rate(t_cap)
        if len(self._obs_src) > 1:
            snaps = self._obs_src.values()
            items = tuple(ob._replace(t_cap=s.t_cap) for s in snaps for ob in s.items)
            # The oldest source sets the staleness: any dead source is a fault
            self._obs = ObstacleSnap(items, min(s.stamp for s in snaps),
                                     min(s.t_cap for s in snaps))
        else:
            self._obs = self._obs_src[src]

        # Empty-frame run: the heartbeat keeps `obs` fresh, so an empty frame passes the staleness check. Right when
        # nothing is near, wrong when something was close a frame ago (no rows against an obstacle just inside the
        # active zone). Remember whether the last NON-EMPTY frame was close; fault only on an empty run after one.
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
        """``{'range_m': ...}`` from a LinkDistance, or {} without the field or with the 0.0 "no range" sentinel."""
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
        """Put *only* the calling (QP) thread on SCHED_FIFO 50.

        sched_setscheduler on threading.get_native_id() elevates only this thread (call it from the QP callback: the
        executor creates the per-group threads after spin()). 50 leaves headroom for the real-time robot controller.
        Privilege comes from the RTPRIO rlimit (`realtime` group, limits.conf rtprio 99), not from file capabilities on
        python3 (AT_SECURE would strip the ROS environment). Without permission it logs a warning and runs on.
        """
        try:
            tid = threading.get_native_id()          # this QP thread's kernel TID
            os.sched_setscheduler(tid, os.SCHED_FIFO, os.sched_param(50))
            self.get_logger().info(
                f'_qp_tick thread (tid={tid}) elevated to SCHED_FIFO prio 50')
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

        js = self._js
        if js is None:
            return
        now = self._now()

        # STEP 0: the ISO layer's stop, above every other branch (the rows are the mechanism that just failed): brake on
        # q̇ with the stop profile's time constant, through box_only_solve so the state box still clips it. NOT zeros:
        # q̈ = 0 reads as "hold this velocity" down the chain, and the arm would coast through the stop.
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
                x = np.concatenate([qddot_stop, np.zeros(N_SLACK)])
            self._fallback_count[OSQP_LEVEL_BRAKE] += 1
            self._last_level = OSQP_LEVEL_BRAKE
            self._publish(x[:NV])
            self._publish_status(0, 0.0, fault=1.0, n_act=0)
            return
        if self._iso_was_latched:
            self._iso_was_latched = False
            self.get_logger().warn('ISO SSM stop cleared → filtering resumed')

        # STEP 1: is the state usable? Both failures brake on the last known q̇ (zeros = coasting through the outage).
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
        # Checked BEFORE the row branch: with joint-limit rows on, an empty-frame run still gives a fresh snapshot (of
        # joint-limit rows only), which would sail past the fault.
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
            n_c, G = con.A.shape[0], con.G
            # A soft prediction row below zero is a forecast, not a violation
            n_active = int(np.count_nonzero((con.h_bar < 0.0) & (con.group != G_PRED)))
            self._smooth_qdot(qdot)
            # k0/k1 stay the scalars here; the snapshot's per-row gains take
            # over inside build_row_rhs when the zone ladder put them there.
            h_qp, self._diag_caps = build_row_rhs(
                con, qdot, self._qdot_cbf, k0=P.k0_cbf, k1=P.k1_cbf,
                retreat_horizon=P.retreat_cap_horizon_s,
                speed_horizon=P.link_speed_horizon_s)
            if self._shield_pub is not None and con is not self._shield_con:
                self._publish_shield_rows(con, h_qp, qdot)
        elif obs is not None and now - obs.stamp > P.distance_timeout:
            # Perception was received once and has since gone stale — a failure
            # of the channel that feeds the barrier must degrade toward MORE
            # conservative, never toward silent passthrough. (Obstacles merely
            # out of range keep obs fresh, so they do not land here.)
            qddot_nom = -P.k_brake * qdot
            fault = 1.0
            self.get_logger().warn('distance stale → braking fallback (CBF inactive)',
                                   throttle_duration_sec=2.0)

        # STEP 3a: the zone ladder's task switch. Below zone_r_priority*d_safe the task gives way, below zone_r_hold it is
        # faded into BRAKING (not zero: a zero nominal makes the QP hold the velocity and coast into the obstacle). Not a
        # freeze: the rows keep full authority. Before the evasion biases, which are avoidance, not task.
        w_task = 1.0
        if self._zones is not None:
            # Global gap (one trajectory to switch off); inf on every braking path (n_c = 0 while `con` holds the last
            # snapshot, and the nominal is already braking). The ramp still advances.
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

        # STEP 3a+: the state governor's task switch: "can I still do what I am told" (velocity envelope, sigma_min,
        # self-collision gap) instead of "is something coming". Multiplied into w_task (independent switches). Before the
        # evasion biases; rows, slack prices and /cbf_status untouched (utils/state_governor.py).
        if self._gov is not None:
            # sigma and d_sc from the 50 Hz rebuild, gated on n_c > 0 like the ladder (no opinion off a stale snapshot);
            # the velocity margin is this tick's (js is fresh after STEP 1).
            snap = con if n_c > 0 and con is not None else None
            # Off the task's branch of a one-sided singularity wall (cbf_singularity shoulder_side / wrist_side)
            # there is no singularity row to push sigma back up, and the way back to the task crosses low sigma:
            # a sigma fade there held the arm for good (real run cbf/20261209_093623: joint_5 at -12 deg after a
            # dodge, gov=0.00/sing for 30 s with the posture recall asking to come back). No sigma term there
            sing_off = bool(getattr(self._rows, 'sing_off_branch', False))
            gov = self._gov.weight(
                q=js.q, qdot=qdot,
                sigma=(getattr(self._rows, 'diag_sigma', None)
                       if snap is not None and not sing_off else None),
                d_sc=(snap.d_sc_min if snap is not None else None),
                dt=self._dt_qp)
            self._diag_gov = gov
            if gov.w < 1.0:
                rows_dir = None
                if (P.state_governor_directional and snap is not None
                        and gov.binding in ('sing', 'sc')):
                    grp = G_SING if gov.binding == 'sing' else G_SC
                    idx = np.flatnonzero(snap.group == grp)
                    if idx.size:
                        rows_dir = snap.A[idx]
                if rows_dir is not None:
                    # Directional fade: remove only the part of the nominal that drives the binding margin DOWN (and brake
                    # only the velocity heading that way), so a pose the task would leave is left, not held.
                    qddot_nom = directional_fade(qddot_nom, qdot, rows_dir, 1.0 - gov.w, P.k_brake)
                else:
                    qddot_nom = (gov.w * qddot_nom
                                 + (1.0 - gov.w) * (-P.k_brake * qdot))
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
            if gov.w >= 1.0 and self._gov_held:
                self.get_logger().info('GOVERNOR hold released → trajectory resumed')
                self._gov_held = False
        self._diag_w_task = w_task

        # STEP 3b: steer around, not just away: a bias on the QP TARGET only (rows untouched; cbf_qp_assembly.
        # tangential_bias). The EMA across ticks smooths its rotation with the rows (unfiltered it oscillated on
        # hardware). Gated on n_c > 0, set only with rows from a fresh snapshot: never steer off stale geometry on a
        # braking path. The EMA keeps running, so the bias fades out when the feed dies.
        a_tan = self._a_tan
        if n_c > 0:
            raw_bias = tangential_bias(
                qddot_nom, self._qdot_cbf, con, gain=P.cbf_tangential_gain,
                engage_margin=P.cbf_tangential_engage_margin,
                max_bias=P.cbf_tangential_max_bias)
            self._tan_bias *= a_tan
            self._tan_bias += (1.0 - a_tan) * raw_bias
            qddot_nom = qddot_nom + self._tan_bias
        else:
            self._tan_bias *= a_tan

        # STEP 3c: step aside when braking cannot null the closing rate before contact (utils.cbf_evasion), toward the
        # side the tracked velocity indicates. A bias on q̈_nom; same gate and EMA structure as 3b, own accumulator.
        if n_c > 0 and con is not None and con.esc_bias is not None:
            self._esc_bias *= a_tan
            self._esc_bias += (1.0 - a_tan) * con.esc_bias
            qddot_nom = qddot_nom + self._esc_bias
        else:
            self._esc_bias *= a_tan

        # STEP 3d: step aside when the obstacle cannot be OUTRUN (velocity box along n̂): bias toward the fastest
        # direction ⟂ v_obs, with its own FASTER EMA (the event lasts a few hundred ms). Same gate and fade-out.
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
            # "Blocked" = the task WANTS to move and the QP takes it away: both halves are needed (an arm parked on its
            # goal beside a violated barrier also has a large ‖q̈_safe − q̈_nom‖).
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
            # EMA'd like the other biases: the direction is rebuilt at 50 Hz and can rotate, and a raw add stepped q̈_nom.
            raw_lock = np.zeros(NV)
            if self._lock_mag > 0.0 and con is not None and con.livelock_dir is not None:
                raw_lock = P.livelock_gain * self._lock_mag * con.livelock_dir
            self._lock_bias *= a_tan
            self._lock_bias += (1.0 - a_tan) * raw_lock
            # Added only with rows in hand (same gate as the other biases); the EMA keeps running.
            if n_c > 0:
                qddot_nom = qddot_nom + self._lock_bias
        else:
            self._lock_bias *= self._a_tan
        self._nom_prev = qddot_nom

        # STEP 4: the hard state box, under every row and NOT relaxable (|q̇| within the limit after one step, the
        # braking curve toward the position limits), then the slew box; both mutate _box_lb/_box_ub in place.
        self._qvec[:NV] = -qddot_nom
        self._diag_vel_ratio, self._diag_vel_bite = position_velocity_accel_box(
            js.q, qdot, acc_lb=self._lb, acc_ub=self._ub,
            qdot_max=self._qdot_max, v_margin=P.velocity_box_margin,
            q_min=self._q_min, q_max=self._q_max,
            q_margin=P.position_margin_rad, brake_eta=P.position_brake_eta,
            dt=self._dt_qp, relax_dt=P.state_box_relax_s,
            out_lb=self._box_lb[:NV], out_ub=self._box_ub[:NV],
            clip_to_limits=P.accel_box_clip_to_limits, brake_acc=self._brake_acc)
        if P.slew_box_enabled:
            self._box_lb[:NV], self._box_ub[:NV] = apply_slew_limit(
                self._box_lb[:NV], self._box_ub[:NV],
                self._qddot_prev, P.max_qddot_delta)
        if float(np.max(self._diag_vel_ratio)) > P.diag_vel_ratio_thr:
            self.get_logger().info(
                f'VELHI t={now:.3f} n_c={n_c} '
                + format_velocity_summary(qdot, self._diag_vel_ratio,
                                          self._diag_vel_bite))

        # ── STEP 5: solve ───────────────────────────────────────────────
        qddot_safe, slack, solve_ms, res, level = self._solve(G, h_qp, n_c, qdot)
        if level != OSQP_LEVEL_FULL:
            fault = 1.0                     # the barrier was off for this tick

        # ── STEP 6: publish, then report ────────────────────────────────
        if P.slew_box_enabled:
            np.subtract(qddot_safe, self._qddot_prev, out=self._diag_slew_step)
            np.greater(np.abs(self._diag_slew_step), P.max_qddot_delta - 1e-6,
                       out=self._diag_slew_bite)
        if self._brake_authority_fault(qddot_safe, n_active):
            fault = 1.0
        self._publish(qddot_safe)
        self._publish_status(n_c, slack, fault, n_active,
                             con.d_obs_min if con is not None else float('inf'),
                             qdot=qdot, con=con,
                             qp=self._qp_status(con, G, h_qp, n_c, qdot, qddot_safe, nom_raw,
                                                level, solve_ms))
        self._report(now, con, h_qp, n_c, n_active, qdot, qddot_safe,
                     qddot_nom, slack, solve_ms, res)

    # ── QP tick helpers ──────────────────────────────────────────────────

    def _watch_tick_gap(self) -> None:
        """Warn when the executor did not come back on time."""
        t = time.perf_counter()
        if self._last_tick_t is not None:
            gap_ms = (t - self._last_tick_t) * 1e3
            if gap_ms > self._gap_warn_thr_ms:
                self.get_logger().warn(f'_qp_tick gap: {gap_ms:.1f} ms')
        self._last_tick_t = t

    def _joint_state_frozen(self, now: float, qdot) -> bool:
        """A re-stamped but UNCHANGED state, which the timeout cannot see (a stalled republisher): the velocity box then
        reads a q̇ that never grows while the real joint accelerates.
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
        """EMA on the q̇ used by the k1 anticipation term and by ``tangential_bias``'s q̇-fallback direction, nothing
        else: k1 multiplies a derivative straight into the bound (159 % of h_qp's swing unfiltered), and the
        normalisation in tangential_bias amplifies noise further. Barrier, rows, box, fallbacks and diagnostics keep the
        raw q̇.
        """
        a = self._a_hdot
        if a > 0.0:
            self._qdot_cbf *= a
            self._qdot_cbf += (1.0 - a) * qdot
        else:
            np.copyto(self._qdot_cbf, qdot)

    def _solve(self, G, h_qp, n_c, qdot):
        """Push the moving parts into OSQP and solve. Returns (q̈, slack, ms, res, level).

        ``setup()`` only when the (padded, ``qp_row_block``) row count changes, ``update()`` otherwise. Never returns
        ``None``: a failed solve walks the fallback ladder of ``cbf_qp_assembly`` (box only, then closed-form braking)
        and the warm start is discarded.
        """
        G, h_qp = pad_rows_to_block(G, h_qp, self.P.qp_row_block)
        n_rows = 0 if G is None else G.shape[0]
        l, u = build_osqp_bounds(G, h_qp, self._box_lb, self._box_ub)
        if n_rows != self._prev_nc or self._osqp_prob is None:
            self._prev_nc = n_rows
            self._osqp_prob = osqp.OSQP()
            self._osqp_prob.setup(
                P=self._P_csc, q=self._qvec, A=build_osqp_A(G, NV, N_SLACK),
                l=l, u=u, warm_start=True,
                max_iter=self.P.osqp_max_iter, verbose=False)
        elif n_rows > 0:
            self._osqp_prob.update(q=self._qvec, l=l, u=u,
                                   Ax=build_osqp_A(G, NV, N_SLACK).data)
        else:
            self._osqp_prob.update(q=self._qvec, l=l, u=u)

        t0 = time.perf_counter()
        res = self._osqp_prob.solve()
        solve_ms = (time.perf_counter() - t0) * 1e3

        self._diag_slack[:] = 0.0
        # ── The fallback ladder (cbf_qp_assembly): never "no solution" ──
        x = accept_iterate(
            res.x, res.info.status_val, self._box_lb, self._box_ub, NV,
            solved=osqp.constant('OSQP_SOLVED'),
            inaccurate=(osqp.constant('OSQP_SOLVED_INACCURATE')
                        if self.P.accept_inaccurate_qp else -999))
        level = OSQP_LEVEL_FULL
        if x is None:
            self._qp_fail_count += 1
            # Level 1: same objective, box only. A projection onto a box; a
            # fresh instance so the failed warm start is not reused.
            x = box_only_solve(self._P_csc, self._qvec, self._box_lb, self._box_ub,
                               max_iter=self.P.osqp_max_iter)
            level = OSQP_LEVEL_BOX
            if x is None:
                # Level 2: closed-form braking inside the tightened box.
                x = np.concatenate([braking_command(qdot, self._box_lb[:NV],
                                                    self._box_ub[:NV],
                                                    k_brake=self.P.k_brake),
                                    np.zeros(N_SLACK)])
                level = OSQP_LEVEL_BRAKE
            self.get_logger().error(
                f'QP not solved ({res.info.status}) → fallback level {level} '
                f'({LEVEL_NAMES[level]}) [qp_fail_count={self._qp_fail_count} '
                f'levels={self._fallback_count}]',
                throttle_duration_sec=0.5)
            self._osqp_prob, self._prev_nc = None, -1
        self._fallback_count[level] += 1
        self._last_level = level
        if n_c > 0 and level == OSQP_LEVEL_FULL:
            np.copyto(self._diag_slack, x[NV:])
        # The status slack reports violations: the prediction family's is a price
        return x[:NV], float(self._diag_slack[list(HARD_GROUPS)].max()), solve_ms, res, level

    def _report(self, now, con, h_qp, n_c, n_active, qdot, qddot_safe,
                qddot_nom, slack, solve_ms, res) -> None:
        """Solve-time line every 100 ticks, CBFDIAG line on its own throttle."""
        self._tick_count += 1
        if self._tick_count % 100 == 0 or solve_ms > 5.0:
            tail = (f'iter={res.info.iter} status={res.info.status} '
                    f'h_norm={float(np.linalg.norm(h_qp)):.2f}'
                    if n_c > 0 else 'iter=- status=- h_norm=-')
            self.get_logger().info(
                f'tick={self._tick_count} n_c={n_c} solve={solve_ms:.2f}ms '
                f'qddot_nom_norm={float(np.linalg.norm(qddot_nom)):.2f} '
                f'qp_fails={self._qp_fail_count} fb={self._fallback_count} '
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
        """Is the arm DOING what the barrier told it to? [E]

        S_p assumes a_s is delivered, but q̈ → τ is feed-forward here. ``frac = (q̈_real · q̈_cmd) / ‖q̈_cmd‖²`` (the
        projection on the commanded direction) consistently below iso_brake_frac_min while a row pushes means every
        stopping distance is optimistic. DIAGNOSTIC ONLY: raises fault_braking and logs, does not stop.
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
        """A run of empty distance frames that began while something was close: True past ``iso_empty_frame_max_s``.
        ISO layer only (flag off: an empty frame gives no rows and no fault, as before).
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
        """Is the ISO layer demanding a stop: the monitor LATCHED, or (with ``iso_monitor_enabled``) its topic is
        STALE or never arrived (a missing channel in a safety chain is a fault; age from node construction).
        ``scripts/iso_preflight_check.py`` turns that into a startup failure; this is the runtime backstop.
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

    def _publish(self, qddot_safe) -> None:
        """Send q̈_safe, and remember it: the NEXT tick's slew box is centred on
        what actually went out, not on whatever the QP happened to compute."""
        self._qddot_prev[:] = qddot_safe
        msg = Float64MultiArray()
        msg.data = qddot_safe.tolist()
        self._pub.publish(msg)

    def _publish_shield_rows(self, con, h_qp, qdot) -> None:
        """The rows of this snapshot as h(q̇) = h_base + γ·aᵀq̇ (utils/shield_rows.py), without the soft
        prediction rows; published once per rebuild, on its first QP tick."""
        P = self.P
        self._shield_con = con
        self._shield_id += 1
        A, h_base, gain, group, source = shield_rows_msg.rows_from_snapshot(
            con, h_qp, qdot, self._qdot_cbf, k1=P.k1_cbf, retreat_horizon=P.retreat_cap_horizon_s,
            speed_horizon=P.link_speed_horizon_s, exclude_groups=(G_PRED,))
        rho = np.asarray(self._P_csc.diagonal()[NV:NV + N_SLACK], dtype=np.float64)
        slew = P.max_qddot_delta * P.qp_rate_hz if P.slew_box_enabled else 0.0
        self._shield_msg.data = shield_rows_msg.encode(self._shield_id, con.t_dist, A, h_base, gain, group,
                                                       source, rho, slew)
        self._shield_pub.publish(self._shield_msg)

    @staticmethod
    def _qp_status(con, G, h_qp, n_c, qdot, qddot_safe, nom_raw, level, solve_ms) -> list:
        """The /cbf_status tail: what the barrier saw and did this tick.

            h_min        [m]   smallest obstacle barrier h̄ (inf: no obstacle row)
            hdot_h_min   [m/s] its ḣ = aᵀq̇ − v_obs (+ separating)
            n_binding    rows at their bound in the solution (aᵀq̈ + rhs ≤ 1e-4, before the slack)
            n_speed      task-space speed rows in the QP (obstacle points + the whole arm)
            qp_level     the solve's level (cbf_qp_assembly OSQP_LEVEL_*)
            solve_ms     [ms]
            shield       [rad/s²] ‖q̈_safe − q̈_nom‖, the nominal as received (before the biases)
        """
        h_min = hdot = float('inf')
        n_bind = n_spd = 0
        if con is not None and n_c and G is not None and h_qp is not None:
            obs_rows = np.flatnonzero(con.group == G_OBS)
            if obs_rows.size:
                i = obs_rows[np.argmin(con.h_bar[obs_rows])]
                h_min = float(con.h_bar[i])
                hdot = float(con.A[i] @ qdot - con.v_obs[i])
            nv = qddot_safe.shape[0]
            margin = np.asarray(h_qp[:n_c]) - np.asarray(G[:n_c, :nv]) @ qddot_safe
            n_bind = int(np.count_nonzero(margin <= 1e-4))
            n_spd = int(np.count_nonzero(con.group == G_SPD))
        return [h_min, hdot, float(n_bind), float(n_spd), float(level), float(solve_ms),
                float(np.linalg.norm(qddot_safe - nom_raw))]

    def _publish_status(self, n_c, slack, fault, n_act, d_obs=float('inf'),
                        qdot=None, con=None, qp=None) -> None:
        """/cbf_status = [n_rows, slack, fault, n_violated, d_min, ISO tail, v_obs_cond, v_obs_hdot, + the tail of
        _qp_status] (contract in fr3_control.yaml). ``fault_braking`` marks a safety-chain fault, distinct from
        "nothing nearby". The monitor's ISO numbers win when its message is fresh; without a monitor the builder's own,
        and v_closing_max measured from the obstacle rows.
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
        # data[9..10]: what the barrier was actually FED, after median, deadband and clamp (the raw tracker velocity on
        # the wire is not: most of its excursions last one frame and never reach the barrier). Per-rebuild maxima.
        rows = self._rows
        # data[11..17]: _qp_status (NaN on the braking paths, where no QP was solved)
        tail = list(qp) if qp is not None else [float('nan')] * 7
        self._status_msg.data = [float(n_c), slack, fault, float(n_act), d_obs,
                                 float(s_p), float(v_cap), float(v_cls),
                                 float(latched),
                                 float(getattr(rows, 'diag_v_obs', 0.0)),
                                 float(getattr(rows, 'diag_vobs_hdot', 0.0))] + tail
        self._status_pub.publish(self._status_msg)

    def _now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9


def main(args=None):
    rclpy.init(args=args)
    node = CBFSafetyFilter()
    # One thread per callback group: I/O, constraint builder, QP loop. The QP
    # thread must never wait on perception.
    executor = MultiThreadedExecutor(num_threads=3)
    executor.add_node(node)
    try:
        spin_quietly(node, executor)
    finally:
        teardown(node)


if __name__ == '__main__':
    main()
