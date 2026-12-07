#!/usr/bin/env python3
"""MPC commander: tracks a task preview with the condensed QP of utils/mpc_problem.py.

Every dt (config/mpc.yaml) control_loop:
  1. reads q, q̇ of the 7 arm joints (1 kHz joint states) and the q̈ in force on them;
  2. samples the task preview (/task/trajectory) at t0 + k·dt, k = 1..N, where t0 = now +
     input_delay_s is when u_0 reaches the controller (this loop's own time);
  3. predicts the state at t0 and linearises around the shifted previous plan q̄_k;
  4. adds the task terms, 5. the human rows and the table rows to the QP;
  6. solves; on failure runs the previous plan for max_failures cycles, then brakes;
  7. publishes u_0 on /NS_1/qddot_nom (or the brake), 8. the plan and its next state;
  and reports one MpcDiagnostics per solve, one summary line per log_period_s.

The node does not know the task: pick_place_qddot_commander with reference_only: true
publishes the preview (easy_torque.launch.py commander:=mpc). With control_mode:=cbf the
CBF filters /NS_1/qddot_nom downstream (shielded MPC), and its output /NS_1/qddot_safe is
read back as the q̈ in force.

q̈ = 0 is NOT a stop: rt_torque_controller integrates q̈, so every stop path brakes.
"""
import os
import dataclasses
from functools import partial

import numpy as np
import pinocchio as pin
from ament_index_python.packages import get_package_share_directory
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from scipy.spatial.transform import Rotation, Slerp
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray
from trajectory_msgs.msg import MultiDOFJointTrajectory

from franka_msgs.msg import HumanArmState, MpcDiagnostics
from franka_experiments.utils.arm_forecast import ArmForecaster, ArmForecastModel, ConformalMargin, sigma_along_horizon
from franka_experiments.utils.capsule_geometry import CAPSULE_KEYPOINTS, HumanArmGeometry, points_to_capsules
from franka_experiments.utils.constants import AUTO_SENTINEL, FR3_JOINT_NAMES, NUM_JOINTS
from franka_experiments.utils.distance_utils import load_robot_config
from franka_experiments.utils.human_utils import (
    define_control_points, ee_trajectory_arrays, extract_human_covariances, extract_human_keypoints,
    fill_ee_trajectory_msg, format_topic, make_ee_trajectory_msg, mpc_diagnostics_msg, braking_qddot
)
from franka_experiments.utils.kinematics import (
    CBFKinematics, generate_urdf_from_xacro, load_pinocchio_model, resolve_arm_joint_ids,
    resolve_frame_id, so3_log,
)
from franka_experiments.utils.logging_utils import ThrottledLogger, format_mpc_summary
from franka_experiments.utils.mpc_problem import MPCProblem, MPCSettings
from franka_experiments.utils.node_runtime import get_namespace_from_config, run_node_main

MAX_IMAGE_LATENCY_S = 0.5   # an arm state stamped further back is a replayed bag: use its receipt time


class MPCCommander(Node):
    def __init__(self, **node_kwargs):
        # node_kwargs: e.g. parameter_overrides, for scripts/mpc_human_replay.py
        super().__init__('mpc_commander', **node_kwargs)
        self.done = False
        config_dir = os.path.join(get_package_share_directory('franka_experiments'), 'config')

        # ── Parameters: every key of config/mpc.yaml ─────────────────────────
        for section in load_robot_config(os.path.join(config_dir, 'mpc.yaml')).values():
            for name, value in section.items():
                self.declare_parameter(name, value)
        param = lambda name: self.get_parameter(name).value
        self.settings = MPCSettings(**{field.name: param(field.name)
                                       for field in dataclasses.fields(MPCSettings)})
        self.dt = self.settings.dt
        self.input_delay_s = float(param('input_delay_s'))
        if not 0.0 <= self.input_delay_s < self.dt:
            raise ValueError('input_delay_s must be in [0, dt)')
        self.brake_gain = float(param('brake_gain'))
        self.joint_state_timeout_s = float(param('joint_state_timeout_s'))
        self.task_timeout_s = float(param('task_timeout_s'))
        self.max_failures = int(param('max_failures'))
        self.ee_frame = str(param('ee_frame'))
        self.q_home = np.asarray(param('q_home'), dtype=float)
        self.human_enabled = bool(param('human_enabled'))
        self.human_mode = str(param('human_mode'))
        if self.human_mode not in ('prediction', 'static', 'learned'):
            raise ValueError("human_mode must be 'prediction', 'static' or 'learned'")
        self.margin_mode = str(param('margin_mode'))
        if self.margin_mode not in ('sigma', 'conformal'):
            raise ValueError("margin_mode must be 'sigma' or 'conformal'")
        self.t_blind = float(param('t_blind'))
        self.k_sigma = float(param('k_sigma'))
        self.margin_max = float(param('margin_max'))
        self.max_state_age_s = float(param('max_state_age_s'))
        self.d_activate = float(param('d_activate'))

        # ── Joint limits (fr3_control.yaml, as the commander) and the QP ─────
        control_cfg = load_robot_config(os.path.join(config_dir, 'fr3_control.yaml'))
        control_topics = control_cfg['topics']
        limits = np.array([control_cfg['joint_limits'][f'joint{i}'] for i in range(1, NUM_JOINTS + 1)])
        self.qddot_max = np.minimum(limits[:, 3], float(param('qddot_cap')))
        self.problem = MPCProblem(self.settings, q_min=limits[:, 0], q_max=limits[:, 1],
                                  qdot_max=limits[:, 2], qddot_max=self.qddot_max)

        # ── Robot model: TCP, arm joints, control points (as human_distance and the CBF) ──
        self.model, _ = load_pinocchio_model(generate_urdf_from_xacro())
        self.kin = CBFKinematics(self.model)
        self.ee_frame_id = resolve_frame_id(self.model, self.ee_frame)
        arm_joints = [self.model.joints[j] for j in resolve_arm_joint_ids(self.model)]
        self.arm_q_idx = [joint.idx_q for joint in arm_joints]
        self.arm_v_idx = [joint.idx_v for joint in arm_joints]
        self.q_full = pin.neutral(self.model)   # fingers stay at their neutral position
        robot_cfg = load_robot_config(os.path.join(config_dir, 'fr3_complete.yaml'))
        self.robot_cfg, self.distance_cfg = robot_cfg['robot'], robot_cfg['distance']
        self.link_frame_ids = {frame.name: self.model.getFrameId(frame.name)
                               for frame in self.model.frames if frame.name.startswith('fr3_link')}
        # Same arm capsules as human_distance
        human_geometry = HumanArmGeometry(upper_arm_radius=0.075, forearm_radius=0.065, hand_radius=0.075)
        self.capsule_radii = np.array(human_geometry.radii) + human_geometry.safety_margin

        # ── State ────────────────────────────────────────────────────────────
        self.latest_joint_state = None          # (msg, receipt time)
        self.latest_task_trajectory = None      # (msg, receipt time)
        self.latest_qddot_safe = None           # (msg, receipt time): the shield's output, if any
        self.latest_task_clock = None           # (msg, receipt time): [s, s_dot, ...] of the task
        self.position_scale = np.ones(self.problem.n_steps)   # w_position per step / w_position
        self.last_qdot = np.zeros(NUM_JOINTS)   # for braking without a fresh joint state
        self.U = np.zeros(self.problem.nu)      # current plan
        self.u_prev = np.zeros(NUM_JOINTS)      # last published q̈: the q̈ in force without a shield
        self.failures = 0
        self.stop_end = None                    # request_stop: brake until this time
        self.diag_window, self.fallbacks = [], 0
        self.summary_log = ThrottledLogger(self.get_logger(), period_s=float(param('log_period_s')))

        # ── Subscriptions ────────────────────────────────────────────────────
        human_cfg = load_robot_config(os.path.join(config_dir, 'human_params.yaml'))['human_tracker']
        pose_side = str(human_cfg['pose_side']).lower()
        self.active_sides = ['left', 'right'] if pose_side == 'both' else [pose_side]
        model = (ArmForecastModel(os.path.join(config_dir, str(param('forecast_model'))))
                 if self.human_mode == 'learned' else None)
        self.forecasters = {
            side: ArmForecaster(self.human_mode, float(param('prediction_cap_s')), float(param('velocity_deadband')),
                                self.problem.n_branches, model,
                                ConformalMargin(float(param('conformal_alpha')), float(param('conformal_gamma')),
                                                int(param('conformal_window')), int(param('conformal_min_scores')),
                                                self.d_activate, self.capsule_radii)
                                if self.margin_mode == 'conformal' else None, mirror=side == 'left')
            for side in self.active_sides}

        js_topic = param('joint_state_topic')
        if js_topic == AUTO_SENTINEL:
            # joint_states_fast = the joint_state_broadcaster's own 1 kHz output
            js_topic = control_topics.get('joint_states_fast')
            if not js_topic:
                ns = get_namespace_from_config()
                js_topic = f'/{ns}/joint_states' if ns else '/joint_states'
        js_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT,
                            history=HistoryPolicy.KEEP_LAST)
        self.joint_states_sub = self.create_subscription(JointState, js_topic, self.joint_state_cb, js_qos)

        latest_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE)
        self.latest_arm_states = {side: None for side in self.active_sides}   # (msg, receipt time)
        self.arm_state_subs = {}
        for side in self.active_sides:
            prefix = f'{side}_' if pose_side == 'both' else ''
            self.arm_state_subs[side] = self.create_subscription(
                HumanArmState, format_topic(str(human_cfg['state_topic']), prefix),
                partial(self.arm_state_cb, side=side), latest_qos)
        # Task reference over the horizon: the MPC does not know which task it tracks
        self.task_trajectory_sub = self.create_subscription(
            MultiDOFJointTrajectory, param('task_trajectory_topic'), self.task_trajectory_cb, latest_qos)
        if param('task_clock_topic'):
            self.task_clock_sub = self.create_subscription(
                Float64MultiArray, param('task_clock_topic'), self.task_clock_cb, latest_qos)
        # With a CBF downstream its output, not our u, is the q̈ the arm gets ('' = always ours)
        self.qddot_safe_topic = param('qddot_safe_topic')
        if self.qddot_safe_topic == AUTO_SENTINEL:
            self.qddot_safe_topic = control_topics.get('qddot_safe', '')
        if self.qddot_safe_topic:
            self.qddot_safe_sub = self.create_subscription(
                Float64MultiArray, self.qddot_safe_topic, self.qddot_safe_cb, js_qos)

        # ── Publishers ───────────────────────────────────────────────────────
        qddot_topic = param('qddot_nom_topic')
        if qddot_topic == AUTO_SENTINEL:
            qddot_topic = control_topics.get('qddot_nom', '/NS_1/qddot_nom')
        self.pub = self.create_publisher(Float64MultiArray, qddot_topic, 10)
        self.sp_pub = self.create_publisher(JointState, param('q_des_topic'), 10)
        self.plan_pub = self.create_publisher(MultiDOFJointTrajectory, param('plan_topic'), 1)
        self.diag_pub = self.create_publisher(MpcDiagnostics, param('diagnostics_topic'), 10)
        self.qddot_msg = Float64MultiArray(data=[0.0] * NUM_JOINTS)
        self.sp_msg = JointState(name=list(FR3_JOINT_NAMES))
        self.plan_msg = make_ee_trajectory_msg(self.ee_frame, self.problem.n_steps, self.dt)

        self.timer = self.create_timer(self.dt, self.control_loop)
        self.get_logger().info(
            f'MPC ready: N={self.problem.n_steps} x dt={self.dt:.3f} s, solver {self.settings.solver}, '
            f'human {f"{self.human_mode}, margin {self.margin_mode}" if self.human_enabled else "off"}, '
            f'joint states {js_topic}, q̈ -> {qddot_topic}')


    # ── Callbacks ──
    def joint_state_cb(self, msg: JointState):
        self.latest_joint_state = (msg, self.get_clock().now())

    def arm_state_cb(self, msg: HumanArmState, side: str):
        self.latest_arm_states[side] = (msg, self.get_clock().now())
        # Every state, not only the one a cycle reads: the conformal margin scores them all
        self.forecasters[side].update(Time.from_msg(msg.header.stamp).nanoseconds * 1e-9,
                                      *extract_human_keypoints(msg), np.array(msg.measured, dtype=bool))

    def task_trajectory_cb(self, msg: MultiDOFJointTrajectory):
        self.latest_task_trajectory = (msg, self.get_clock().now())

    def task_clock_cb(self, msg: Float64MultiArray):
        self.latest_task_clock = (msg, self.get_clock().now())

    def qddot_safe_cb(self, msg: Float64MultiArray):
        self.latest_qddot_safe = (msg, self.get_clock().now())

    def request_stop(self):
        """Ctrl-C: brake for 0.5 s, then let run_node_main exit."""
        if self.stop_end is None:
            self.stop_end = self.get_clock().now() + Duration(seconds=0.5)


    # ── Helpers of the control loop ──
    def kinematics(self, q):
        """At the arm configuration q: (p_tcp, R_tcp, J_tcp 6x7, control points).

        J_tcp is LOCAL_WORLD_ALIGNED (rows v then ω, in base axes), as the commander's.
        Each control point has 'position', 'radius', 'name' and its 3x7 'jacobian'.
        """
        data = self.kin.data
        self.q_full[self.arm_q_idx] = q
        self.kin.update(self.q_full, np.zeros(self.model.nv), with_jdot=False)
        tcp = data.oMf[self.ee_frame_id]
        J_tcp = pin.getFrameJacobian(self.model, data, self.ee_frame_id,
                                     pin.ReferenceFrame.LOCAL_WORLD_ALIGNED)[:, self.arm_v_idx]
        transforms = {name: (data.oMf[fid].rotation.copy(), data.oMf[fid].translation.copy())
                      for name, fid in self.link_frame_ids.items()}
        control_points = define_control_points(transforms, self.robot_cfg, self.distance_cfg)
        for cp in control_points:
            frame_id = self.link_frame_ids[cp['source_capsule']]
            cp['jacobian'] = self.kin.point_jacobian_pos(frame_id, cp['position'])[:, self.arm_v_idx]
        return tcp.translation.copy(), tcp.rotation.copy(), J_tcp, control_points

    def tcp_position(self, q):
        """TCP position only (forward kinematics, no Jacobians)."""
        self.q_full[self.arm_q_idx] = q
        pin.framesForwardKinematics(self.model, self.kin.data, self.q_full)
        return self.kin.data.oMf[self.ee_frame_id].translation.copy()

    def sample_task_reference(self, msg, t_query):
        """The task preview at the absolute times t_query: (p (n, 3), R (n, 3, 3)).

        Linear interpolation of the positions, slerp of the orientations; before the
        first and after the last preview point the ends are held.
        """
        times, positions, quats = ee_trajectory_arrays(msg)
        times = times + Time.from_msg(msg.header.stamp).nanoseconds * 1e-9
        t = np.clip(t_query, times[0], times[-1])
        p = np.column_stack([np.interp(t, times, positions[:, axis]) for axis in range(3)])
        if len(times) < 2:
            return p, np.repeat(Rotation.from_quat(quats[:1]).as_matrix(), len(t), axis=0)
        return p, Slerp(times, Rotation.from_quat(quats))(t).as_matrix()

    def human_arms(self, now):
        """The tracked arms usable this cycle, each a dict of:

        forecaster (its ArmForecaster), valid (4,), P_pp, P_pv, P_vv (4, 3, 3) Kalman
        covariance blocks, and latency [s]: how old the image is, where the forecast starts.
        A side not refreshed for max_state_age_s, or without valid keypoints, is left out.
        """
        arms = []
        for side in self.active_sides:
            if self.latest_arm_states[side] is None:
                continue
            msg, received = self.latest_arm_states[side]
            if (now - received).nanoseconds * 1e-9 > self.max_state_age_s or not any(msg.keypoint_valid):
                continue
            P_pp, P_vv, P_pv, _ = extract_human_covariances(msg)
            latency = (now - Time.from_msg(msg.header.stamp)).nanoseconds * 1e-9
            if not 0.0 <= latency <= MAX_IMAGE_LATENCY_S:
                latency = (now - received).nanoseconds * 1e-9 + self.t_blind
            arms.append({'forecaster': self.forecasters[side], 'valid': np.array(msg.keypoint_valid, dtype=bool),
                         'P_pp': P_pp, 'P_pv': P_pv, 'P_vv': P_vv, 'latency': latency})
        return arms


    # ── Control loop ──
    def control_loop(self):
        now = self.get_clock().now()
        now_s = now.nanoseconds * 1e-9
        problem, cfg, N = self.problem, self.settings, self.problem.n_steps
        u = None          # q̈ to publish this cycle; None = brake
        planned = False   # True when u comes from a plan (then the plan is published too)

        # ── 1. Arm state: q, q̇ of the 7 arm joints by name (the message has the fingers too),
        # how old it is, and the q̈ in force on them: the shield's last output while fresh (a CBF
        # downstream), else our last u
        q = qd = None
        state_age = 0.0
        if self.latest_joint_state is not None:
            msg, received = self.latest_joint_state
            index = {name: i for i, name in enumerate(msg.name)}
            state_age = (now - received).nanoseconds * 1e-9
            if (state_age <= self.joint_state_timeout_s
                    and all(name in index for name in FR3_JOINT_NAMES)
                    and len(msg.velocity) == len(msg.position)):
                idx = [index[name] for name in FR3_JOINT_NAMES]
                q, qd = np.array(msg.position)[idx], np.array(msg.velocity)[idx]
                self.last_qdot = qd
        u_in_force = self.u_prev
        if self.latest_qddot_safe is not None:
            msg, received = self.latest_qddot_safe
            if (now - received).nanoseconds * 1e-9 <= self.dt and len(msg.data) == NUM_JOINTS:
                u_in_force = np.array(msg.data)

        # ── 2. Task reference at t0 + k·dt, k = 0..N (none yet, stale, or another frame: None).
        # t0 = now + input_delay_s: when u_0 reaches the controller, so where the plan starts.
        # Steps 1..N are tracked, step 0 only gives the speed of step 1
        t0 = now_s + self.input_delay_s
        reference = None
        if self.latest_task_trajectory is not None:
            msg, received = self.latest_task_trajectory
            if (now - received).nanoseconds * 1e-9 <= self.task_timeout_s:
                if msg.joint_names[:1] != [self.ee_frame]:
                    self.get_logger().warn(f'The task preview moves {msg.joint_names}, not {self.ee_frame}',
                                           throttle_duration_sec=5.0)
                else:
                    reference = self.sample_task_reference(msg, t0 + self.dt * np.arange(0, N + 1))

        if self.stop_end is not None:
            self.done = now >= self.stop_end
        elif q is None:
            self.get_logger().warn('Joint state missing or stale: braking', throttle_duration_sec=2.0)
        elif reference is None:
            self.get_logger().info('Waiting for the task preview: holding (braking)', throttle_duration_sec=5.0)
        else:
            # ── 3. The state at t0, τ after the measured one, with the q̈ in force until then:
            #   q0 = q + τ·q̇ + ½τ²·u_in_force,   q̇0 = q̇ + τ·u_in_force
            # Real-time iteration: linearise around the previous plan, one step on.
            # lin[k-1] = (p_tcp, R_tcp, J_tcp 6×7, control points) at q̄_k
            tau = state_age + self.input_delay_s
            q0, qd0 = q + tau * qd + 0.5 * tau ** 2 * u_in_force, qd + tau * u_in_force
            U_bar = problem.shift_plan(self.U)
            q_bar, _ = problem.rollout(q0, qd0, problem.branch_sequence(U_bar, problem.most_probable_branch))
            lin = [self.kinematics(q_k) for q_k in q_bar]
            # The arms and their forecast along the horizon. τ counts from the image: its latency,
            # input_delay_s and k·dt. arm['keypoints'] (M, N, 4, 3) per mode, arm['margins'] (N,) per step.
            # The branches follow the modes of the arm closest to the robot (the leader) at step 1.
            arms = self.human_arms(now) if self.human_enabled else []
            points = np.array([[cp['position'] for cp in lin_k[3]] for lin_k in lin])   # (N, P, 3)
            point_radii = np.array([cp['radius'] for cp in lin[0][3]])
            leader, leader_distance = None, np.inf
            for arm in arms:
                taus = arm['latency'] + self.input_delay_s + self.dt * np.arange(1, N + 1)
                arm['keypoints'] = arm['forecaster'].forecast(taus)
                sigmas = sigma_along_horizon(arm['P_pp'], arm['P_pv'], arm['P_vv'], arm['valid'], taus)
                arm['margins'] = arm['forecaster'].add_to_calibration(taus, arm['keypoints'], points, point_radii, sigmas)
                arm['capsules'] = [c for c, (a, b) in enumerate(CAPSULE_KEYPOINTS) if arm['valid'][a] and arm['valid'][b]]
                arm['starts'] = [CAPSULE_KEYPOINTS[c][0] for c in arm['capsules']]
                arm['ends'] = [CAPSULE_KEYPOINTS[c][1] for c in arm['capsules']]
                keypoints = arm['keypoints'][0, 0]    # the most probable mode at step 1
                if arm['capsules']:
                    distance = points_to_capsules(points[0], point_radii, keypoints[arm['starts']], keypoints[arm['ends']],
                                                  self.capsule_radii[arm['capsules']])[0].min()
                    if distance < leader_distance:
                        leader, leader_distance = arm, distance
            problem.begin_cycle(q0, qd0, u_in_force, None if leader is None else leader['forecaster'].probabilities)

            # ── 4. Task terms ‖C q_k − r‖²_W, Gauss-Newton around q̄_k (add_tracking_term):
            #   TCP position     C = J̄_v,  r = p_ref − p̄ + J̄_v q̄_k
            #   TCP orientation  e_R = log(R_ref R̄ᵀ)^∨ = −R_ref so3_log(R_refᵀ R̄),  C = −J̄_ω,  r = −e_R − J̄_ω q̄_k
            #                    (|e_R| capped at rot_err_max)
            #   posture          C = I, r = q_home (the null space)
            # Position weight per step, high where the task stops and transit_scale of it where it moves:
            #   w_k = w_position·(s + (1 − s)·exp(−(v_k / stop_speed)²)),  v_k = |p_ref,k − p_ref,k−1| / (dt·s_dot)
            # v_k is the task's own speed: the preview slows with the clock (s_dot) and stands still when
            # it stalls, so below s_dot 0.1 the last weights are held
            p_all, R_all = reference
            p_ref, R_ref = p_all[1:], R_all[1:]
            s_dot = 1.0
            if self.latest_task_clock is not None:
                clock_msg, received = self.latest_task_clock
                if (now - received).nanoseconds * 1e-9 <= self.task_timeout_s and len(clock_msg.data) > 1:
                    s_dot = float(clock_msg.data[1])
            if s_dot >= 0.1:
                v = np.linalg.norm(np.diff(p_all, axis=0), axis=1) / (self.dt * s_dot)
                self.position_scale = cfg.transit_scale + (1.0 - cfg.transit_scale) * np.exp(-(v / cfg.stop_speed) ** 2)
            W_posture = cfg.w_posture * np.eye(NUM_JOINTS)
            for k in range(1, N + 1):
                W_task = np.diag([cfg.w_position * self.position_scale[k - 1]] * 3 + [cfg.w_orientation] * 3)
                p, R, J, _ = lin[k - 1]
                q_lin = q_bar[k - 1]
                e_R = -R_ref[k - 1] @ so3_log(R_ref[k - 1].T @ R)
                # Capped as the PD commander's rot_err_max: a tilt is pulled back as if at most that
                angle = float(np.linalg.norm(e_R))
                if cfg.rot_err_max > 0.0 and angle > cfg.rot_err_max:
                    e_R *= cfg.rot_err_max / angle
                C = np.vstack((J[:3], -J[3:]))
                r = np.hstack((p_ref[k - 1] - p + J[:3] @ q_lin, -e_R - J[3:] @ q_lin))
                problem.add_tracking_term(k, C, r, W_task)
                problem.add_tracking_term(k, np.eye(NUM_JOINTS), self.q_home, W_posture)

            # ── 5. Human rows: at each step of each branch, the K control-point / capsule pairs closest
            # to the arms where the forecast puts them (set_human_rows):
            #   d̄ + a·(q_k − q̄_k) ≥ d_safe + δ + m,   a = n̂ᵀ J_c(q̄_k)
            # Branch i answers for mode i of the leader and for all the modes of any other arm. The margin
            # m widens with the forecast uncertainty at τ:
            #   conformal  m = min(q̂·σ_arm(τ), margin_max), q̂ calibrated on the error of these distances (utils/arm_forecast.py)
            #   sigma      m = min(k_sigma·σ, margin_max),  σ² = n̂ᵀ(Σ_pp + τ(Σ_pv + Σ_pvᵀ) + τ²Σ_vv)n̂
            # with Σ = (1−α)²Σ_a + α²Σ_b between the capsule's two keypoints (as human_distance),
            # also while the conformal margin is not calibrated yet (NaN).
            for branch in range(problem.n_branches):
                for k in range(1, N + 1):
                    # (arm, mode, capsule) and the axis ends of each capsule of this branch at step k
                    owners, starts, ends = [], [], []
                    for arm in arms:
                        for mode in ((branch,) if arm is leader else range(arm['keypoints'].shape[0])):
                            keypoints = arm['keypoints'][mode, k - 1]
                            owners += [(arm, mode, c) for c in arm['capsules']]
                            starts.append(keypoints[arm['starts']])
                            ends.append(keypoints[arm['ends']])
                    if not owners:
                        continue
                    radii = self.capsule_radii[[c for _, _, c in owners]]
                    distances, gaps, alphas = points_to_capsules(points[k - 1], point_radii, np.concatenate(starts),
                                                                 np.concatenate(ends), radii)
                    closest = distances.argmin(axis=1)
                    d_cp = distances[np.arange(len(closest)), closest]
                    rows = []   # (d̄, a, m) of the closest pairs
                    for p in np.argsort(d_cp):
                        gap = gaps[p, closest[p]]
                        if d_cp[p] >= self.d_activate or len(rows) == problem.n_pairs:
                            break
                        if np.linalg.norm(gap) < 1e-9:
                            continue   # on the capsule axis: no normal (the CBF below still acts)
                        n_hat = gap / np.linalg.norm(gap)
                        arm, mode, c = owners[closest[p]]
                        margin = arm['margins'][k - 1]
                        if np.isnan(margin):
                            i, j = CAPSULE_KEYPOINTS[c]
                            alpha = alphas[p, closest[p]]
                            blend = lambda P: (1.0 - alpha) ** 2 * P[i] + alpha ** 2 * P[j]
                            P_pv = blend(arm['P_pv'])
                            tau = arm['latency'] + self.input_delay_s + k * self.dt
                            sigma2 = n_hat @ (blend(arm['P_pp']) + tau * (P_pv + P_pv.T) + tau ** 2 * blend(arm['P_vv'])) @ n_hat
                            margin = self.k_sigma * np.sqrt(max(sigma2, 0.0))
                        rows.append((d_cp[p], n_hat @ lin[k - 1][3][p]['jacobian'], min(margin, self.margin_max)))
                    if rows:
                        problem.set_human_rows(k, [row[1] for row in rows], [row[0] for row in rows],
                                               [row[2] for row in rows], q_bar[k - 1], branch)

            # ── 5b. Table rows: at each node, the table_points control points lowest at q̄_k
            #   z̄_c + J_z,c·(q_k − q̄_k) ≥ table_height + table_margin + r_c   (set_table_rows)
            if cfg.table_points > 0:
                heights = points[:, :, 2] - point_radii          # (N, P): bottom of each point
                for k, branch in problem.nodes:
                    lowest = np.argsort(heights[k - 1])[:cfg.table_points]
                    cps = lin[k - 1][3]
                    problem.set_table_rows(k, [cps[p]['jacobian'][2] for p in lowest], points[k - 1, lowest, 2],
                                           point_radii[lowest], q_bar[k - 1], branch)

            # ── 6. Solve. A failed solve keeps running the previous plan, then brakes
            U = problem.solve(U_bar)
            fallback = U is None
            self.failures = 0 if U is not None else self.failures + 1
            self.U = U if U is not None else U_bar
            self.diag_pub.publish(mpc_diagnostics_msg(problem.diag, now.to_msg(), fallback, self.input_delay_s))
            self.diag_window.append(problem.diag)
            self.fallbacks += int(fallback)
            if self.summary_log.due(now_s):
                line = format_mpc_summary(self.diag_window, self.fallbacks)
                if self.margin_mode == 'conformal':
                    line += ''.join(f' | {side}: {f.conformal_summary()}' for side, f in self.forecasters.items())
                (self.summary_log.warn if self.fallbacks else self.summary_log.info)(line)
                self.diag_window, self.fallbacks = [], 0
            if self.failures <= self.max_failures:
                u, planned = problem.first_input(self.U), True
            else:
                self.get_logger().warn(f'{self.failures} failed solves in a row: braking',
                                       throttle_duration_sec=2.0)

        # ── 7. Command: the plan's first input, or the brake (q̈ = −k_b·q̇ on the last q̇)
        if u is None:
            u = braking_qddot(self.last_qdot, self.brake_gain, self.qddot_max)
            self.U[:] = 0.0   # the next plan starts from scratch
        self.qddot_msg.data = u.tolist()
        self.pub.publish(self.qddot_msg)
        self.u_prev = u

        # ── 8. The plan from t0: its TCP path (RViz, logs) and its next state on q_des_state
        if planned:
            q_plan, qd_plan = problem.rollout(q0, qd0, problem.branch_sequence(self.U, problem.most_probable_branch))
            stamp = now.to_msg()
            fill_ee_trajectory_msg(self.plan_msg, stamp, np.array([self.tcp_position(q_k) for q_k in q_plan]))
            self.plan_pub.publish(self.plan_msg)
            self.sp_msg.header.stamp = stamp
            self.sp_msg.position, self.sp_msg.velocity = q_plan[0].tolist(), qd_plan[0].tolist()
            self.sp_msg.effort = u.tolist()
            self.sp_pub.publish(self.sp_msg)


def main(args=None):
    run_node_main(MPCCommander, args)

if __name__ == '__main__':
    main()