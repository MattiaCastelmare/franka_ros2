#!/usr/bin/env python3
"""Cyclic Cartesian pick-and-place task for the Franka FR3 (Acceleration-Space Pipeline).

The node executes the trapezoidal pick-and-place sequence in the ``fr3_link0`` frame:
    home -> pick -> drop_down -> pick -> transfer -> place -> drop_down -> place -> home -> wait

Features:
- Fixed vertical end-effector orientation (pointing downwards parallel to base -Z).
- Operational Space Control (OSC) accelerations (6D Cartesian tracking + null-space posture).
- Robust reference integration, velocity/position synchronization, and two-level anti-windup.
- Clean null-space posture targeting a nominal neutral configuration to prevent joint fighting and base drift.
- Posture recall (utils/osc.py PostureRecall, from kuka-thales): when the error stays large (the CBF
  dodged and the local 6D tracking is stuck) a joint-space pull to the IK posture of the
  reference takes over until the arm is back near it.

DOF budget: the 6D task (3 position + 3 orientation) uses 6 of the 7 joints;
the single redundant DOF (elbow self-motion) is left to the null-space posture.

The published q̈ is only half of the loop. It must also reach the 1 kHz joint
PD of rt_torque_controller (its ``accel_topic``): the open-loop feedforward
τ = M·q̈ + C·q̇ alone is too weak on the low-inertia wrist joints to beat their
static friction, and the EE orientation drifts. easy_torque.launch.py wires it.

Stopping: rt_torque_controller INTEGRATES q̈ into its velocity reference, so
q̈ = 0 holds the current joint velocity instead of stopping. Every stop path
(warm-up, stale joint state, shutdown) publishes a braking q̈ = -k_b·q̇.

Task clock: the reference is evaluated at a virtual time s (utils.pick_place_task)
that slows down when the end-effector falls behind it, e.g. while a safety
filter pushes the arm away, so phases are delayed instead of skipped.
With ``resume_at_checkpoint`` a stall also lets the task skip ahead: the reference
restarts from the end-effector and merges back onto the task path at its closest
point before the next checkpoint (pick, place, home), so the arm neither goes back
to where it was interrupted nor cuts across the task.

Task preview: every tick the node also publishes the reference over the next
second (MultiDOFJointTrajectory, the task clock rate held constant), for a
predictive controller. With ``reference_only`` the node is just the task: it
publishes phase, clock, reference and preview but no q̈, and mpc_commander
tracks the preview. The clock still runs on this node's own Cartesian error,
so the task waits while the MPC dodges.
"""

from __future__ import annotations

import os
import math
import threading
import time
from typing import List, Optional
import numpy as np
import pinocchio as pin

from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, Float64MultiArray, String, UInt32
from trajectory_msgs.msg import MultiDOFJointTrajectory

from franka_experiments.utils.constants import FR3_JOINT_NAMES, NUM_JOINTS, AUTO_SENTINEL
from franka_experiments.utils.node_runtime import (
    get_namespace_from_config,
    run_node_main,
)
from franka_experiments.utils.distance_utils import load_robot_config
from franka_experiments.utils.human_utils import fill_ee_trajectory_msg, make_ee_trajectory_msg
from franka_experiments.utils.osc import OscLaw, ReferenceIntegrator
from franka_experiments.utils.kinematics import (
    classical_jdot,
    generate_urdf_from_xacro,
    load_pinocchio_model,
    resolve_frame_id,
    resolve_arm_joint_ids,
)
from sensor_msgs.msg import JointState as SensorJointState
from franka_experiments.utils.math_utils import cosine_ramp
from franka_experiments.utils.logging_utils import ThrottledLogger, vec_to_str
from franka_experiments.utils.pick_place_task import PhaseStats, PickPlaceTrajectory, TaskClock
from franka_experiments.utils.osc import PostureRecall, RecallParams, solve_ik
from franka_experiments.utils.config import load_franka_joint_limits
from franka_experiments.utils.cbf_hard_limits import FR3_VEL_Q_REF_LOWER, FR3_VEL_Q_REF_UPPER


class PickPlaceQddotCommander(Node):

    def __init__(self, **node_kwargs):
        # node_kwargs (context, parameter_overrides): the task node of scripts/mpc_human_replay.py
        super().__init__('pick_place_qddot_commander', **node_kwargs)

        self.done = False
        self._stopping = False
        self._stop_end = 0.0
        self._running = False

        # ── Load config files ────────────────────────────────────────────
        config_control = os.path.join(
            get_package_share_directory("franka_experiments"),
            "config",
            "fr3_control.yaml",
        )
        config_pick = os.path.join(
            get_package_share_directory("franka_experiments"),
            "config",
            "pick_place.yaml",
        )

        # ── Load robot config (topics + per-joint limits) ────────────────
        _cfg    = load_robot_config(config_control)
        _topics = _cfg['topics']
        _limits = _cfg['joint_limits']
        _jnames = [f'joint{i}' for i in range(1, 8)]

        # ── Parameters ────────
        _pp = load_robot_config(config_pick)
        for section in _pp.values():
            for name, value in section.items():
                self.declare_parameter(name, value)

        def _f(name: str) -> float:
            return float(self.get_parameter(name).value)

        qddot_topic    = self.get_parameter('qddot_safe_topic').value
        if qddot_topic == AUTO_SENTINEL:
            qddot_topic = _topics.get('qddot_nom', '/NS_1/qddot_nom')
        q_des_topic    = self.get_parameter('q_des_topic').value
        js_topic_param = self.get_parameter('joint_state_topic').value
        ee_frame_name  = self.get_parameter('ee_frame').value
        self.rate_hz   = _f('rate_hz')
        self.warmup_s  = _f('warmup_s')
        self.ramp_s    = _f('ramp_s')

        self.preview_points = int(self.get_parameter('preview_points').value)
        self.preview_step_s = _f('preview_step_s')
        self.reference_only = bool(self.get_parameter('reference_only').value)
        self.resume_at_checkpoint = bool(self.get_parameter('resume_at_checkpoint').value)
        self.home_checkpoint      = bool(self.get_parameter('home_checkpoint').value)
        self.recovery_speed       = _f('recovery_speed')
        self.recovery_min_time    = _f('recovery_min_time')
        self.descent_from_top     = bool(self.get_parameter('descent_from_top').value)

        self.lateral_offset = _f('lateral_offset')
        self.down_offset    = _f('down_offset')
        self.drop_offset    = _f('drop_offset')
        self.z_offset       = _f('z_offset')
        self.max_start_gap  = _f('max_start_gap')
        # Taught path instead of the pick & place (utils/taught_path.py)
        self.waypoints_file   = str(self.get_parameter('waypoints_file').value or '')
        self.taught_loop      = str(self.get_parameter('taught_loop').value)
        self.taught_speed     = _f('taught_peak_speed')
        self.taught_min_move  = _f('taught_min_move_time')
        self.taught_wait      = _f('taught_wait_s')
        self.taught_flyby     = _f('taught_flyby')
        self.taught_min_z     = _f('taught_min_z')
        self.taught_max_yaw   = _f('taught_max_yaw_deg')
        self.taught_max_gap   = _f('taught_max_start_gap')
        self.taught_max_tilt  = _f('taught_max_tilt_deg')

        self.move_time     = _f('move_time')
        self.drop_time     = _f('drop_time')
        self.transfer_time = _f('transfer_time')
        self.return_time   = _f('return_time')
        self.wait_pick     = _f('wait_pick')
        self.wait_drop     = _f('wait_drop')
        self.wait_transfer = _f('wait_transfer')
        self.wait_home     = _f('wait_home')

        self.kp        = _f('kp_cart')
        self.kd        = _f('kd_cart')
        self.kp_rot    = _f('kp_rot')
        self.kd_rot    = _f('kd_rot')

        self.k_sync_pos       = _f('k_sync_pos')
        self.k_sync_vel       = _f('k_sync_vel')
        self.soft_reset_thr   = _f('soft_reset_thr')
        self.hard_reset_thr   = _f('hard_reset_thr')
        self.soft_reset_alpha = _f('soft_reset_alpha')
        self.k_null           = _f('k_null')
        self.d_null           = _f('d_null')
        self._lambda_sq_min   = _f('lambda_sq_min')
        self._lambda_sq_max   = _f('lambda_sq_max')
        self._manip_thr       = _f('manip_thr')
        self.cart_err_max     = _f('cart_err_max')
        self.rot_err_max      = _f('rot_err_max')

        self.q_des_max_error  = _f('q_des_max_error')
        self.dq_des_max       = _f('dq_des_max')
        self._dt              = 1.0 / self.rate_hz
        self.brake_gain       = _f('brake_gain')
        self.js_timeout_s     = _f('joint_state_timeout_s')

        # Posture recall (utils/osc.py), only when this node commands (not reference_only)
        self._recall = PostureRecall(RecallParams(
            enabled=bool(self.get_parameter('recall_enabled').value) and not self.reference_only,
            e_on=_f('recall_e_on'), rot_on=math.radians(_f('recall_rot_on_deg')),
            t_on=_f('recall_t_on'), e_off=_f('recall_e_off'),
            rot_off=math.radians(_f('recall_rot_off_deg')), d_clear=_f('recall_d_clear'),
            blend_s=_f('recall_blend_s'), k_p=_f('recall_k_p'), k_v=_f('recall_k_v'),
            v_max=_f('recall_v_max'), refresh_m=_f('recall_refresh_m')))
        self._recall_q_ref = np.zeros(NUM_JOINTS)
        self._recall_p_ref = np.full(3, np.inf)
        self._recall_n = 0
        self._recall_t0 = 0.0
        self._d_min = float('inf')
        self._d_min_time = None
        # The IK posture stays inside the CBF's own ranges (franka_description inside the firmware's velocity
        # envelope), recall_ik_margin in
        jl = load_franka_joint_limits(_jnames)
        m = _f('recall_ik_margin')
        self._ik_lo = np.maximum(jl['q_min'], FR3_VEL_Q_REF_LOWER) + m
        self._ik_hi = np.minimum(jl['q_max'], FR3_VEL_Q_REF_UPPER) - m

        self.clock = TaskClock(
            e_ok=_f('clock_e_ok'),
            e_stop=_f('clock_e_stop'),
            s_ddot_max=_f('clock_s_ddot_max'),
            enabled=bool(self.get_parameter('clock_enabled').value),
        )

        # Neutral reference posture for the null space
        self._q_home_cfg = np.array(self.get_parameter('q_home').value, dtype=np.float64)
        if self._q_home_cfg.shape != (NUM_JOINTS,):
            self.get_logger().error(f'q_home must have {NUM_JOINTS} entries')
            raise SystemExit(1)

        self.qddot_max = np.array([_limits[j][3] for j in _jnames], dtype=np.float64)

        # ── Pinocchio ────────────────────────────────────────────────────
        self.get_logger().info('Generating URDF …')
        try:
            urdf_xml = generate_urdf_from_xacro()
        except Exception as exc:
            self.get_logger().error(f'URDF generation failed: {exc}')
            raise SystemExit(1) from exc

        self.pin_model, self.pin_data = load_pinocchio_model(urdf_xml)
        try:
            self.ee_frame_id = resolve_frame_id(self.pin_model, ee_frame_name)
        except RuntimeError as exc:
            self.get_logger().error(str(exc)); raise SystemExit(1) from exc

        try:
            self._pin_joint_ids = resolve_arm_joint_ids(self.pin_model)
        except RuntimeError as exc:
            self.get_logger().error(str(exc)); raise SystemExit(1) from exc

        self._arm_v_ids = [self.pin_model.joints[p].idx_v for p in self._pin_joint_ids]

        self.trajectory: Optional[PickPlaceTrajectory] = None

        # ── Pre-allocated buffers ─────────────────────────────────────────
        nv = self.pin_model.nv
        self._q_neutral      = pin.neutral(self.pin_model)
        self._q_full         = pin.neutral(self.pin_model)
        self._qdot_full      = np.zeros(nv)
        self._J6n            = np.zeros((6, nv))
        self._dJ6n           = np.zeros((6, nv))
        self._J_arm          = np.zeros((6, NUM_JOINTS))
        self._dJ_arm         = np.zeros((6, NUM_JOINTS))
        self._p_ee           = np.zeros(3)
        
        # Fixed orientation: the EE's at q_home (the constant diag(1, -1, -1) at the FR3's q_home: EE
        # pointing down), derived from q_home so the two stay consistent. _R_home is taken at joint_1 = 0, so
        # that R_turn (and the pick/place axis) is the absolute turn of the base (kuka-thales: the iisy bench
        # works at joint_1 = -pi/2; the taught path turns joint_1 toward its points)
        q_ref = self._q_home_cfg.copy()
        q_ref[0] = 0.0
        self._R_home         = self._ee_rotation(q_ref)
        self._R_des          = self._ee_rotation(self._q_home_cfg)

        # The OSC law and the joint reference it integrates (utils/osc.py)
        self.osc = OscLaw(NUM_JOINTS, self.kp, self.kd, self.kp_rot, self.kd_rot, self.k_null, self.d_null,
                          self._lambda_sq_min, self._lambda_sq_max, self._manip_thr)
        self.ref = ReferenceIntegrator(NUM_JOINTS, self.k_sync_vel, self.k_sync_pos, self.dq_des_max,
                                       self.q_des_max_error)
        self._e6             = np.zeros(6)
        self._tmp3           = np.zeros(3)
        self._tmp7           = np.zeros(NUM_JOINTS)
        self._q_home         = np.zeros(NUM_JOINTS)

        self._prev_tick_time = None
        self._last_phase     = None
        self._last_cycle     = -1
        self._ee_err         = 0.0               # previous tick's Cartesian error (drives the clock)
        self._brake_out      = np.zeros(NUM_JOINTS)
        self._qdot_drift     = np.zeros(NUM_JOINTS)  # ∫ published q̈ dt since the last joint state
        self._seen_js_ns     = -1

        # Diagnostics (log only): per-phase / per-cycle stats and edge-triggered events
        self._ph_stats       = PhaseStats()
        self._cyc_stats      = PhaseStats()
        self._phase_nominal: dict = {}
        self._in_hard_reset  = False
        self._clock_stalled  = False
        self._clock_stall_t  = 0.0
        self._near_sing      = False
        self._js_stale       = False
        self._js_stale_t     = 0.0

        # Messages
        self._sp_msg         = SensorJointState()
        self._sp_msg.name    = list(FR3_JOINT_NAMES)
        self._sp_msg.position = [0.0] * NUM_JOINTS
        self._sp_msg.velocity = [0.0] * NUM_JOINTS
        self._sp_msg.effort   = [0.0] * NUM_JOINTS

        self._out_msg        = Float64MultiArray()
        self._out_msg.data   = [0.0] * NUM_JOINTS

        # ── Joint state subscriber ────────────────────────────────────────
        self._js_lock  = threading.Lock()
        self._js_a     = {'q': np.zeros(NUM_JOINTS), 'qdot': np.zeros(NUM_JOINTS),
                          'q_full': pin.neutral(self.pin_model), 'valid': False}
        self._js_b     = {'q': np.zeros(NUM_JOINTS), 'qdot': np.zeros(NUM_JOINTS),
                          'q_full': pin.neutral(self.pin_model), 'valid': False}
        self._js_write = self._js_a
        self._js_read  = self._js_b
        self._js_stamp = self.get_clock().now()
        self._js_imap: Optional[List[int]] = None
        self._js_names: List[str] = []

        js_topic = js_topic_param
        if js_topic == AUTO_SENTINEL:
            # joint_states_fast = the joint_state_broadcaster's own 1 kHz output
            js_topic = _topics.get('joint_states_fast')
            if not js_topic:
                ns = get_namespace_from_config()
                js_topic = f'/{ns}/joint_states' if ns else '/joint_states'

        # BEST_EFFORT, depth 1: with shared memory off (fastdds_no_shm.xml)
        # every 1 kHz sample travels the UDP loopback, the same kernel path as
        # the FCI loop. Best-effort drops the reliable ACK/NACK/heartbeat
        # traffic, and only the latest state is ever read anyway.
        js_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT,
                            history=HistoryPolicy.KEEP_LAST)
        self._js_sub = self.create_subscription(JointState, js_topic, self._js_cb, js_qos)
        if self._recall.p.enabled and self._recall.p.d_clear > 0.0:
            # /cbf_status = [n_rows, slack, fault, n_violated, d_min, ...]: the recall's obstacle gate
            self._cbf_sub = self.create_subscription(
                Float64MultiArray, str(self.get_parameter('recall_cbf_status_topic').value),
                self._cbf_status_cb, 10)
        self.pub     = self.create_publisher(Float64MultiArray, qddot_topic, 10)
        self._sp_pub = self.create_publisher(SensorJointState,  q_des_topic,  10)

        # Task state for logging / visualization. Phase and cycle are published on change,
        # latched so a late subscriber still gets the current value.
        latched_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                                 durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self._phase_pub = self.create_publisher(String, self.get_parameter('task_phase_topic').value, latched_qos)
        self._cycle_pub = self.create_publisher(UInt32, self.get_parameter('task_cycle_topic').value, latched_qos)
        self._ref_pub   = self.create_publisher(PoseStamped, self.get_parameter('task_reference_topic').value, 10)
        self._clock_pub = self.create_publisher(Float64MultiArray, self.get_parameter('task_clock_topic').value, 10)
        self._ref_msg   = PoseStamped()
        self._ref_msg.header.frame_id = 'fr3_link0'
        q_ref = pin.Quaternion(self._R_des)
        self._ref_msg.pose.orientation.x = float(q_ref.x)
        self._ref_msg.pose.orientation.y = float(q_ref.y)
        self._ref_msg.pose.orientation.z = float(q_ref.z)
        self._ref_msg.pose.orientation.w = float(q_ref.w)
        self._clock_msg = Float64MultiArray()
        self._clock_msg.data = [0.0, 0.0, 0.0]
        # Operator pause: the task clock to 0 (the reference stops; the CBF / OSC hold the arm there)
        self._paused = False
        self.create_subscription(Bool, str(self.get_parameter('pause_topic').value),
                                 self._pause_cb, latched_qos)
        self._traj_pub = None
        if self.preview_points > 0:
            self._traj_pub = self.create_publisher(
                MultiDOFJointTrajectory, self.get_parameter('task_trajectory_topic').value, 1)
            self._traj_msg = make_ee_trajectory_msg(
                ee_frame_name, self.preview_points, self.preview_step_s,
                orientation=(q_ref.x, q_ref.y, q_ref.z, q_ref.w))
        self.timer   = self.create_timer(self._dt, self._tick)
        self.t0      = self.get_clock().now()
        self._tlog   = ThrottledLogger(self.get_logger())

        self.get_logger().info(
            f'pick_place_qddot_commander started\n'
            f'  topic    : {qddot_topic}\n'
            f'  js_topic : {js_topic}\n'
            f'  R_des    : EE z along base -z (6D task, 1 redundant DOF)\n'
            f'  rate     : {self.rate_hz} Hz\n'
            f'  offsets  : lateral={self.lateral_offset}, down={self.down_offset}, drop={self.drop_offset}, '
            f'z={self.z_offset}\n'
            f'  preview  : {self.preview_points} x {self.preview_step_s} s'
            f'{" (reference only: no q̈ published)" if self.reference_only else ""}')

    def _js_cb(self, msg: JointState) -> None:
        # Re-map whenever the name list changes
        if self._js_imap is None or self._js_names != msg.name:
            try:
                self._js_imap = [msg.name.index(jn) for jn in FR3_JOINT_NAMES]
            except ValueError:
                self._js_imap = None
                return
            self._js_names = list(msg.name)
        if len(msg.position) <= max(self._js_imap):
            return
        buf = self._js_write
        for k, i in enumerate(self._js_imap):
            buf['q'][k]    = msg.position[i]
            buf['qdot'][k] = msg.velocity[i] if len(msg.velocity) > i else 0.0
        q_full = buf['q_full']
        np.copyto(q_full, self._q_neutral)
        for k, pid in enumerate(self._pin_joint_ids):
            q_full[self.pin_model.joints[pid].idx_q] = buf['q'][k]
        buf['valid'] = True
        with self._js_lock:
            self._js_write, self._js_read = self._js_read, self._js_write
        self._js_stamp = self.get_clock().now()

    def _pause_cb(self, msg: Bool) -> None:
        if bool(msg.data) != self._paused:
            self._paused = bool(msg.data)
            self.get_logger().warn('PAUSE: task clock to 0, the reference stops where it is'
                                   if self._paused else 'RESUME: task clock running again')

    def _cbf_status_cb(self, msg: Float64MultiArray) -> None:
        if len(msg.data) > 4:
            self._d_min = float(msg.data[4])
            self._d_min_time = self.get_clock().now()

    def _recall_d_min(self, now_stamp) -> float:
        """The CBF's nearest obstacle; no status for 0.5 s = nothing known near (inf)."""
        if self._d_min_time is None or (now_stamp - self._d_min_time).nanoseconds > 5e8:
            return float('inf')
        return self._d_min if math.isfinite(self._d_min) else float('inf')

    def _recall_solve(self, js: dict, p_des: np.ndarray, seed: np.ndarray) -> None:
        """IK posture of (p_des, R_des) from seed into _recall_q_ref (own pinocchio data)."""
        if not hasattr(self, '_ik_data'):
            self._ik_data = self.pin_model.createData()
            self._ik_idx = [self.pin_model.joints[pid].idx_q for pid in self._pin_joint_ids]
        q, ep, er = solve_ik(self.pin_model, self._ik_data, self.ee_frame_id, self._ik_idx,
                             js['q_full'], seed, p_des, self._R_des, self._ik_lo, self._ik_hi)
        if ep > 0.01 or er > 0.05:
            # Not exactly reachable inside the ranges: the closest posture found (clipped inside
            # them), the OSC closes the rest once the recall releases
            self.get_logger().warn(
                f'posture recall: IK residual {ep * 1e3:.0f} mm / {math.degrees(er):.1f} deg '
                f'inside the CBF ranges, pulling to the closest posture')
        np.copyto(self._recall_q_ref, q)
        np.copyto(self._recall_p_ref, p_des)

    def request_stop(self, dur: float = 0.5):
        if self._stopping:
            return
        self._stopping = True
        self._stop_end = time.monotonic() + dur
        self.get_logger().info(f'Stopping: braking for {dur} s')

    def _publish_qddot(self, qddot: np.ndarray, dt: float) -> None:
        if self.reference_only:
            return  # another node commands the arm
        for i in range(NUM_JOINTS):
            self._out_msg.data[i] = float(qddot[i])
        self.pub.publish(self._out_msg)
        # rt_torque_controller integrates every published q̈ into its velocity reference
        self._qdot_drift += qddot * dt

    def _publish_brake(self, js: dict, dt: float) -> None:
        """Publish q̈ = -k_b·q̇, uniformly scaled into the q̈ limits.

        q̈ = 0 would NOT stop the arm: rt_torque_controller integrates q̈ into its
        velocity reference, so zero keeps the current velocity. q̇ is the last
        measured velocity plus every q̈ published since that measurement, i.e.
        the velocity the controller is actually tracking: with a stale joint state
        it decays exponentially instead of cruising or reversing.
        """
        np.add(js['qdot'], self._qdot_drift, out=self._brake_out)
        self._brake_out *= -self.brake_gain
        peak = float(np.max(np.abs(self._brake_out) / self.qddot_max))
        if peak > 1.0:
            self._brake_out /= peak
        self._publish_qddot(self._brake_out, dt)

    def _tick(self):
        now_stamp = self.get_clock().now()
        t = (now_stamp - self.t0).nanoseconds * 1e-9

        if self._prev_tick_time is not None:
            actual_dt = float((now_stamp - self._prev_tick_time).nanoseconds * 1e-9)
            actual_dt = float(np.clip(actual_dt, self._dt * 0.5, self._dt * 2.0))
        else:
            actual_dt = self._dt
        self._prev_tick_time = now_stamp

        with self._js_lock:
            js = self._js_read
        js_age = (now_stamp - self._js_stamp).nanoseconds * 1e-9
        js_fresh = js['valid'] and js_age <= self.js_timeout_s
        if self._js_stamp.nanoseconds != self._seen_js_ns:
            # A new measurement already contains every q̈ published before it
            self._seen_js_ns = self._js_stamp.nanoseconds
            self._qdot_drift[:] = 0.0

        if self._stopping:
            self._publish_brake(js, actual_dt)
            if time.monotonic() >= self._stop_end:
                self.timer.cancel()
                self.done = True
            return

        # Warm-up phase
        if not self._running:
            self._publish_brake(js, actual_dt)
            if t >= self.warmup_s and js_fresh:
                self._start_trajectory(js)
            if self._tlog.due(t):
                self._tlog.info(f'[WARMUP {t:.1f}/{self.warmup_s}s]')
            return

        if not js_fresh:
            self._publish_brake(js, actual_dt)
            self._ph_stats.stale_n += 1
            self._cyc_stats.stale_n += 1
            if not self._js_stale:
                self._js_stale = True
                self._js_stale_t = t
                self.get_logger().warn(
                    f'JS stale {js_age:.3f}s (> {self.js_timeout_s:.3f}s) in {self._last_phase}: braking')
            elif self._tlog.due(t):
                self.get_logger().warn(f'JS stale {js_age:.3f}s: braking')
            return
        if self._js_stale:
            self._js_stale = False
            self.get_logger().info(f'JS fresh again after {t - self._js_stale_t:.2f}s outage')

        np.copyto(self._q_full, js['q_full'])
        self._qdot_full[:] = 0.0
        for k, vid in enumerate(self._arm_v_ids):
            self._qdot_full[vid] = js['qdot'][k]
        qdot = js['qdot']

        # Only kinematics is needed: J, dJ and frame placements (no dynamics terms)
        pin.computeJointJacobiansTimeVariation(self.pin_model, self.pin_data, self._q_full, self._qdot_full)
        pin.updateFramePlacements(self.pin_model, self.pin_data)

        self._J6n[:] = pin.getFrameJacobian(
            self.pin_model, self.pin_data, self.ee_frame_id,
            pin.ReferenceFrame.LOCAL_WORLD_ALIGNED)
        # classical_jdot: pinocchio's LOCAL_WORLD_ALIGNED J̇ misses ω × v_tcp in the linear rows
        self._dJ6n[:] = classical_jdot(self._J6n, pin.getFrameJacobianTimeVariation(
            self.pin_model, self.pin_data, self.ee_frame_id,
            pin.ReferenceFrame.LOCAL_WORLD_ALIGNED), self._qdot_full)
        for i, vid in enumerate(self._arm_v_ids):
            self._J_arm[:, i]  = self._J6n[:, vid]
            self._dJ_arm[:, i] = self._dJ6n[:, vid]

        oMee  = self.pin_data.oMf[self.ee_frame_id]
        np.copyto(self._p_ee, oMee.translation)
        R_cur = np.asarray(oMee.rotation)

        # ── Fixed Vertical Orientation ──
        e_rot = self.osc.rotation_error(self._R_des, R_cur)

        # Task trajectory evaluation at virtual time s. The clock is driven by the previous
        # tick's Cartesian error: it slows the reference while the arm is held back.
        task_t = (now_stamp - self._task_start).nanoseconds * 1e-9
        envelope = cosine_ramp(task_t, self.ramp_s)
        if task_t <= self.ramp_s:
            # Startup ramp: hold the home reference, the clock does not run yet
            s, s_dot, s_ddot = 0.0, 0.0, 0.0
        else:
            s, s_dot, s_ddot = self.clock.step(actual_dt, self._ee_err,
                                               rate_cap=0.0 if self._paused else 1.0)

        p_des, v_des, a_des, phase, cycle = self.trajectory.reference(s, s_dot, s_ddot)
        R_s = getattr(self.trajectory, 'orientation', lambda _s: None)(s)
        if R_s is not None:
            # taught path: the least-tilt orientation along the loop (fixed for the pick & place)
            self._set_reference_orientation(R_s)
        if task_t <= self.ramp_s:
            phase = "STARTUP_RAMP"

        if phase != self._last_phase:
            if self._last_phase is not None:
                line, warn = self._ph_stats.phase_line(self._last_phase, task_t,
                                                       self._phase_nominal.get(self._last_phase, 0.0))
                # separate calls: rclpy refuses one call site logging at two severities (ValueError, the node dies)
                if warn:
                    self.get_logger().warn(line)
                else:
                    self.get_logger().info(line)
            self._ph_stats.reset(task_t)
            if cycle != self._last_cycle:
                if self._last_cycle >= 0:
                    self.get_logger().info(self._cyc_stats.cycle_line(self._last_cycle, task_t,
                                                                      self.trajectory.cycle_time))
                self._cyc_stats.reset(task_t)
            self.get_logger().info(
                f'Cycle {cycle + 1} | phase: {phase} '
                f'(nominal {self._phase_nominal.get(phase, 0.0):.2f}s, s={s:.2f})')
            self._last_phase = phase
            self._phase_pub.publish(String(data=phase))
        if cycle != self._last_cycle:
            self._last_cycle = cycle
            self._cycle_pub.publish(UInt32(data=int(cycle)))

        # 6D Error
        np.subtract(p_des, self._p_ee, out=self._tmp3)
        ee_err = float(np.linalg.norm(self._tmp3))
        self._ee_err = ee_err
        if self.cart_err_max > 0.0 and ee_err > self.cart_err_max:
            self._tmp3 *= (self.cart_err_max / ee_err)
        self._e6[:3] = self._tmp3
        self._e6[3:] = e_rot
        # Same clamp on the orientation error: unclamped, kp_rot·e_R outgrows the (clamped)
        # position pull as soon as an evasion tilts the tool, and the CBF, which bends the
        # nominal as little as it can, keeps the tool orientation and dodges by translating
        rot_err = float(np.linalg.norm(e_rot))
        if self.rot_err_max > 0.0 and rot_err > self.rot_err_max:
            self._e6[3:] *= (self.rot_err_max / rot_err)

        # OSC: ẍ = a_d + Kp·e + Kd·ė through the adaptive DLS pseudo-inverse, posture in the null space
        q_ddot = self.osc.acceleration(self._J_arm, self._dJ_arm, js['q'], qdot, self._e6, v_des, a_des, self._q_home)
        w = self.osc.w
        if w < self._manip_thr and not self._near_sing:
            self._near_sing = True
            self.get_logger().warn(
                f'Near singularity in {phase}: w={w:.4f} < {self._manip_thr:.4f}, '
                f'DLS lambda²={self.osc.lambda_sq:.2e}')
        elif w > 1.1 * self._manip_thr and self._near_sing:
            self._near_sing = False
            self.get_logger().info(f'Singularity cleared in {phase}: w={w:.4f}')

        # Posture recall: the error stayed large -> joint-space pull to the IK posture of p_des
        if self._recall.p.enabled:
            w_rec, ev = self._recall.update(actual_dt, ee_err, rot_err, self._recall_d_min(now_stamp))
            if ev == 'engage':
                self._recall_n += 1
                self._recall_t0 = task_t
                self._recall_solve(js, p_des, self._q_home)
                self.get_logger().warn(
                    f'posture recall #{self._recall_n} in {phase}: e_pos={ee_err * 1e3:.0f} mm, '
                    f'e_rot={math.degrees(rot_err):.0f} deg, q=[{vec_to_str(np.degrees(js["q"]), ".0f")}] '
                    f'-> q_ref=[{vec_to_str(np.degrees(self._recall_q_ref), ".0f")}] deg')
            elif ev == 'release':
                self.get_logger().info(
                    f'posture recall #{self._recall_n} released after {task_t - self._recall_t0:.1f} s '
                    f'in {phase}: e_pos={ee_err * 1e3:.0f} mm, e_rot={math.degrees(rot_err):.1f} deg')
            if self._recall.active and np.linalg.norm(p_des - self._recall_p_ref) > self._recall.p.refresh_m:
                self._recall_solve(js, p_des, self._recall_q_ref)
            if w_rec > 0.0:
                q_rec = self._recall.qddot(js['q'], qdot, self._recall_q_ref)
                q_ddot *= (1.0 - w_rec)
                q_ddot += w_rec * q_rec
        # Uniform scaling instead of a per-joint clip: clipping one joint changes the DIRECTION of q̈
        np.abs(q_ddot, out=self._tmp7)
        np.divide(self.qddot_max, np.maximum(self._tmp7, 1e-12), out=self._tmp7)
        scale = float(self._tmp7.min())
        if scale < 1.0:
            q_ddot *= scale

        # Apply envelope ramp
        q_ddot *= envelope

        # ── Bounded reference integration (Pentagon pattern) ──────────────
        self.ref.step(q_ddot, js['q'], qdot, actual_dt)

        # ── Two-level anti-windup on Cartesian error (Pentagon pattern) ───
        if ee_err > self.hard_reset_thr:
            self.ref.reset(js['q'], qdot)
            self._ph_stats.hard_n += 1
            self._cyc_stats.hard_n += 1
            if not self._in_hard_reset:
                self._in_hard_reset = True
                self.get_logger().warn(
                    f'HARD RESET in {phase}: e_pos={ee_err * 1e3:.1f}mm > {self.hard_reset_thr * 1e3:.1f}mm, '
                    f'p_ee=[{vec_to_str(self._p_ee, ".3f")}] p_des=[{vec_to_str(p_des, ".3f")}]')
        elif ee_err > self.soft_reset_thr:
            self.ref.blend(js['q'], qdot, self.soft_reset_alpha)
            self._ph_stats.soft_n += 1
            self._cyc_stats.soft_n += 1
        if self._in_hard_reset and ee_err <= self.soft_reset_thr:
            self._in_hard_reset = False
            self.get_logger().info(f'Tracking recovered in {phase}: e_pos={ee_err * 1e3:.1f}mm')

        # Task clock stall (reference waiting for the robot), with hysteresis
        if task_t > self.ramp_s:
            if s_dot < 0.1 and not self._clock_stalled:
                self._clock_stalled = True
                self._clock_stall_t = task_t
                self.get_logger().warn(
                    f'Task clock stalled in {phase}: s_dot={s_dot:.2f}, e_pos={ee_err * 1e3:.1f}mm')
                if self.resume_at_checkpoint:
                    # From the next tick the reference starts at the EE and merges back onto the
                    # task path at its closest point, before the checkpoint
                    rec = self.trajectory.start_recovery(s, self._p_ee)
                    self.get_logger().info(
                        f'{rec.name} from [{vec_to_str(self._p_ee, ".3f")}]: rejoins the task '
                        f'{np.linalg.norm(rec.offset) * 1e2:.1f} cm away in {rec.duration:.2f}s nominal')
            elif s_dot > 0.9 and self._clock_stalled:
                self._clock_stalled = False
                self.get_logger().info(
                    f'Task clock resumed in {phase} after {task_t - self._clock_stall_t:.2f}s')

        rot_deg = math.degrees(float(np.linalg.norm(e_rot)))
        self._ph_stats.update(ee_err, rot_deg, s_dot, w, scale)
        self._cyc_stats.update(ee_err, rot_deg, s_dot, w, scale)

        # Publish qddot output for the safety filter
        self._publish_qddot(q_ddot, actual_dt)

        # Publish JointState setpoint (not in reference_only: nobody integrates this q̈)
        self._sp_msg.header.stamp = self.get_clock().now().to_msg()
        if not self.reference_only:
            for i in range(NUM_JOINTS):
                self._sp_msg.position[i] = float(self.ref.q_d[i])
                self._sp_msg.velocity[i] = float(self.ref.dq_d[i])
                self._sp_msg.effort[i]   = float(q_ddot[i])
            self._sp_pub.publish(self._sp_msg)

        # Publish the task reference and the clock state [s, s_dot, ee_err]
        self._ref_msg.header.stamp = self._sp_msg.header.stamp
        self._ref_msg.pose.position.x = float(p_des[0])
        self._ref_msg.pose.position.y = float(p_des[1])
        self._ref_msg.pose.position.z = float(p_des[2])
        self._ref_pub.publish(self._ref_msg)
        self._clock_msg.data[0] = float(s)
        self._clock_msg.data[1] = float(s_dot)
        self._clock_msg.data[2] = ee_err
        self._clock_pub.publish(self._clock_msg)
        if self._traj_pub is not None:
            # Task preview stamped at its first point: the reference every preview_step_s from now
            p, v, a = self.trajectory.preview(s, s_dot, self.preview_step_s, self.preview_points)
            fill_ee_trajectory_msg(self._traj_msg, self._sp_msg.header.stamp, p, v, a)
            if R_s is not None:
                # the orientation of every preview point (the MPC slerps between them)
                for j, point in enumerate(self._traj_msg.points[:self.preview_points]):
                    qj = pin.Quaternion(self.trajectory.orientation(
                        s + j * self.preview_step_s * s_dot))
                    r = point.transforms[0].rotation
                    r.x, r.y, r.z, r.w = float(qj.x), float(qj.y), float(qj.z), float(qj.w)
            self._traj_pub.publish(self._traj_msg)

    def _ee_rotation(self, q_arm: np.ndarray) -> np.ndarray:
        """Orientation of ee_frame at the arm configuration q_arm."""
        q = pin.neutral(self.pin_model)
        for k, pid in enumerate(self._pin_joint_ids):
            q[self.pin_model.joints[pid].idx_q] = q_arm[k]
        pin.framesForwardKinematics(self.pin_model, self.pin_data, q)
        return self.pin_data.oMf[self.ee_frame_id].rotation.copy()

    def _set_reference_orientation(self, R: np.ndarray) -> None:
        """R_des, and the orientation of the reference and preview messages."""
        np.copyto(self._R_des, R)
        q_ref = pin.Quaternion(R)
        quat = (float(q_ref.x), float(q_ref.y), float(q_ref.z), float(q_ref.w))
        o = self._ref_msg.pose.orientation
        o.x, o.y, o.z, o.w = quat
        if self._traj_pub is not None:
            for point in self._traj_msg.points:
                r = point.transforms[0].rotation
                r.x, r.y, r.z, r.w = quat

    def _start_trajectory(self, js: dict) -> None:
        if self.waypoints_file:
            self._start_taught(js)
            return
        # q_home of pick_place.yaml (on the iisy the task followed the measured joint_1: its bench works at
        # joint_1 = -pi/2). R_turn: the turn of the base about z relative to joint_1 = 0 (identity at q_home)
        q_home = self._q_home_cfg.copy()
        R_des = self._ee_rotation(q_home)
        R_turn = R_des @ self._R_home.T
        self._set_reference_orientation(R_des)

        np.copyto(self._q_full, js['q_full'])
        pin.forwardKinematics(self.pin_model, self.pin_data, self._q_full)
        pin.updateFramePlacements(self.pin_model, self.pin_data)
        start = np.asarray(self.pin_data.oMf[self.ee_frame_id].translation).copy()
        # home = TCP at q_home, NOT the measured TCP (kuka-thales 9/11/2026): the task must not drift
        # with wherever the previous run left the arm (see PickPlaceTrajectory)
        q_h = pin.neutral(self.pin_model)
        for k, pid in enumerate(self._pin_joint_ids):
            q_h[self.pin_model.joints[pid].idx_q] = self._q_home_cfg[k]
        pin.framesForwardKinematics(self.pin_model, self.pin_data, q_h)
        home = np.asarray(self.pin_data.oMf[self.ee_frame_id].translation).copy()
        gap = float(np.linalg.norm(home + [0.0, 0.0, self.z_offset] - start))
        if gap > self.max_start_gap:
            # keep braking (= holding) and do not start: a long RISE_TO_HOME is not a task move
            self.get_logger().error(
                f'TCP {gap:.2f} m from the task home (q_home + z_offset), more than '
                f'max_start_gap = {self.max_start_gap:.2f} m: bring the arm to q_home '
                f'(franka_example_controllers move_to_start) and restart', throttle_duration_sec=5.0)
            return
        self.get_logger().info(
            f'task home = TCP at q_home + z {self.z_offset:.2f} m; start {gap * 100:.1f} cm '
            f'from it (RISE_TO_HOME in {self.move_time:.1f} s)')

        self.trajectory = PickPlaceTrajectory(
            home=home,
            start=start,
            lateral_offset=self.lateral_offset,
            down_offset=self.down_offset,
            drop_offset=self.drop_offset,
            move_time=self.move_time,
            drop_time=self.drop_time,
            transfer_time=self.transfer_time,
            return_time=self.return_time,
            wait_pick=self.wait_pick,
            wait_drop=self.wait_drop,
            wait_transfer=self.wait_transfer,
            wait_home=self.wait_home,
            lateral_axis=R_turn[:, 1],
            z_offset=self.z_offset,
            rise_time=self.move_time,
            home_checkpoint=self.home_checkpoint,
            recovery_speed=self.recovery_speed,
            recovery_min_time=self.recovery_min_time,
            descent_from_top=self.descent_from_top,
        )

        self.ref.reset(js['q'], js['qdot'])

        np.copyto(self._q_home, q_home)
        self._recall.reset()

        self._phase_nominal = {p.name: p.duration for p in self.trajectory.phases}
        if self.trajectory.prefix is not None:
            self._phase_nominal[self.trajectory.prefix.name] = self.trajectory.prefix.duration
        self._phase_nominal['STARTUP_RAMP'] = self.ramp_s
        if self.trajectory.prefix is not None:
            self._phase_nominal[self.trajectory.prefix.name] = self.trajectory.prefix.duration

        self.clock.reset()
        self._ee_err = 0.0
        self._task_start = self.get_clock().now()
        self._running = True
        self.get_logger().info(
            f'Pick & Place trajectory started at home: {vec_to_str(self.trajectory.home)} '
            f'(cycle {self.trajectory.cycle_time:.2f}s nominal'
            f'{f", after RISE_TO_HOME +{self.z_offset:.2f} m" if self.trajectory.prefix else ""})')

    def _start_taught(self, js: dict) -> None:
        """task:=taught: the marked points from waypoints_file, from the one closest to the TCP.
        The tool orientation is q_home's with joint_1 turned toward the points' mean direction;
        a path that cannot run keeps the arm braking (held), as a start too far from home."""
        from franka_experiments.utils import taught_path
        try:
            points, _ = taught_path.load(self.waypoints_file)
        except Exception as exc:  # noqa: BLE001
            self.get_logger().error(f'taught path {self.waypoints_file}: {exc}',
                                    throttle_duration_sec=5.0)
            return
        problem = taught_path.check_path(points, self.taught_min_z, self.taught_max_yaw)
        if problem:
            self.get_logger().error(f'taught path {self.waypoints_file}: {problem}; arm held',
                                    throttle_duration_sec=5.0)
            return
        np.copyto(self._q_full, js['q_full'])
        pin.forwardKinematics(self.pin_model, self.pin_data, self._q_full)
        pin.updateFramePlacements(self.pin_model, self.pin_data)
        start = np.asarray(self.pin_data.oMf[self.ee_frame_id].translation).copy()
        ordered, first = taught_path.closest_first(points, start)
        gap = float(np.linalg.norm(ordered[0] - start))
        if gap > self.taught_max_gap:
            self.get_logger().error(
                f'TCP {gap:.2f} m from the closest taught point (P{first + 1}), more than '
                f'taught_max_start_gap = {self.taught_max_gap:.2f} m: arm held',
                throttle_duration_sec=5.0)
            return
        # joint_1 of q_home turned by the angle between the TCP at q_home and the points
        q_home = self._q_home_cfg.copy()
        q_h = pin.neutral(self.pin_model)
        for k, pid in enumerate(self._pin_joint_ids):
            q_h[self.pin_model.joints[pid].idx_q] = q_home[k]
        pin.framesForwardKinematics(self.pin_model, self.pin_data, q_h)
        home_cfg = np.asarray(self.pin_data.oMf[self.ee_frame_id].translation).copy()
        q_home, turn = taught_path.turned_q_home(q_home, home_cfg, points)
        R_task = self._ee_rotation(q_home)
        trajectory = taught_path.TaughtTrajectory(
            ordered, start, peak_speed=self.taught_speed, min_move_time=self.taught_min_move,
            wait_s=self.taught_wait, loop=self.taught_loop, recovery_speed=self.recovery_speed,
            recovery_min_time=self.recovery_min_time, first_index=first, flyby=self.taught_flyby)
        # The tool down (R_task), tilted only where the joint ranges (the CBF's, recall_ik_margin
        # in) need it, at most taught_max_tilt_deg: the circle's least-tilt profile over one loop.
        # Out of reach or more tilt: the MPC / OSC would stop short at a joint bound: held
        q_idx = [self.pin_model.joints[j].idx_q for j in self._pin_joint_ids]
        lo = self._ik_lo if self._ik_lo is not None else np.full(NUM_JOINTS, -np.pi)
        hi = self._ik_hi if self._ik_hi is not None else np.full(NUM_JOINTS, np.pi)
        t0 = time.monotonic()
        ok, info = trajectory.set_min_tilt(self.pin_model, self.ee_frame_id, q_idx, q_home, R_task,
                                           lo, hi, self.taught_max_tilt)
        tilt_msg = (f'tool tilt max {info["max_tilt_deg"]:.0f} deg (cap {self.taught_max_tilt:.0f}), '
                    f'mean {info["mean_tilt_deg"]:.0f} deg, {info["n"]} samples in '
                    f'{time.monotonic() - t0:.1f} s')
        if not ok:
            far = f', TCP up to {info["max_pos_err"] * 1000:.0f} mm off' if not info['ok'] else ''
            self.get_logger().error(
                f'taught path {self.waypoints_file}: out of reach inside the joint ranges with the '
                f'tool tilt allowed ({tilt_msg}{far}); arm held', throttle_duration_sec=5.0)
            return
        self.get_logger().info(f'taught path orientation: {tilt_msg}')
        self._set_reference_orientation(trajectory.orientation(0.0))

        self.trajectory = trajectory

        self.ref.reset(js['q'], js['qdot'])
        np.copyto(self._q_home, q_home)
        self._recall.reset()
        self._phase_nominal = {p.name: p.duration for p in self.trajectory.phases}
        if self.trajectory.prefix is not None:
            self._phase_nominal[self.trajectory.prefix.name] = self.trajectory.prefix.duration
        self._phase_nominal['STARTUP_RAMP'] = self.ramp_s
        self.clock.reset()
        self._ee_err = 0.0
        self._task_start = self.get_clock().now()
        self._running = True
        self.get_logger().info(
            f'Taught path started ({len(points)} points, {self.taught_loop}, from P{first + 1}, '
            f'{gap * 100:.1f} cm away): '
            + ' '.join(f'P{k + 1}={vec_to_str(p)}' for k, p in enumerate(points))
            + f'; joint_1 of q_home {math.degrees(turn):+.0f} deg; '
            f'cycle {self.trajectory.cycle_time:.2f}s nominal')


def main(args=None):
    run_node_main(PickPlaceQddotCommander, args=args)

if __name__ == '__main__':
    main()