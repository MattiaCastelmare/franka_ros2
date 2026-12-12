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

The robot model is utils/mpc_model.py, the rows and terms of the QP utils/mpc_rows.py, the QP
utils/mpc_problem.py, the build process utils/mpc_build_process.py.

Ported from kuka-thales on 7/12/2026 (build process, fast re-solve, branch weights, shield rows,
fresh arm rows, depth and sphere rows, self-collision and workspace rows, rejoin speed, slew rate). Left
on the KUKA: the return to the task's IK branch (utils/branch_return.py, made for the 6-DoF iisy's
wrist flip), the task joint limits (utils/task_limits.py, the iisy's HRC ranges), the Cartesian speed
rows and the singularity rows (utils/mpc_model.py). Every ported feature is off in mpc.yaml unless it
was already on here; config/mpc_kuka.yaml (mpc_profile:=kuka) turns on the KUKA's tested settings.
"""
import copy
import dataclasses
import multiprocessing
import os
import time
from functools import partial

import numpy as np
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseArray
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray
from trajectory_msgs.msg import MultiDOFJointTrajectory

from franka_msgs.msg import HumanArmState, MpcDiagnostics, MultiLinkDistance
from franka_experiments.utils import shield_rows as shield_util
from franka_experiments.utils.arm_forecast import ArmForecaster, ArmForecastModel, ConformalMargin
from franka_experiments.utils.branch_weights import BranchWeights, BranchWeightsParams
from franka_experiments.utils.capsule_geometry import HumanArmGeometry
from franka_experiments.utils.config import parse_cpus
from franka_experiments.utils.constants import AUTO_SENTINEL, FR3_JOINT_NAMES, NUM_JOINTS
from franka_experiments.utils.distance_utils import load_robot_config
from franka_experiments.utils.human_utils import (
    braking_qddot, fill_ee_trajectory_msg, format_topic, make_ee_trajectory_msg, mpc_diagnostics_msg)
from franka_experiments.utils.logging_utils import ThrottledLogger, format_mpc_summary
from franka_experiments.utils.mpc_build_process import apply_cpu_policy, build_worker_main
from franka_experiments.utils.mpc_model import MpcRobot
from franka_experiments.utils.mpc_problem import MPCProblem, MPCSettings
from franka_experiments.utils.mpc_rows import (
    MpcHumans, MpcObstacles, MpcStats, add_robot_rows, add_task_terms, position_scale,
    sample_task_reference, tcp_targets)
from franka_experiments.utils.node_runtime import get_namespace_from_config, run_node_main


class MPCCommander(Node):
    def __init__(self, **node_kwargs):
        # node_kwargs: e.g. parameter_overrides, for scripts/mpc_human_replay.py
        super().__init__('mpc_commander', **node_kwargs)
        self.done = False
        config_dir = os.path.join(get_package_share_directory('franka_experiments'), 'config')

        # ── Parameters: every key of config/mpc.yaml ─────────────────────────
        self.param_names = []       # every key of mpc.yaml (the build process gets the same values)
        for section in load_robot_config(os.path.join(config_dir, 'mpc.yaml')).values():
            for name, value in section.items():
                self.declare_parameter(name, value)
                self.param_names.append(name)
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
        # The obstacles of the distance rows other than the arms (utils/mpc_rows.py): known and moving spheres,
        # the depth obstacles of real_time_distance ('' topics = off)
        self.obstacles = MpcObstacles(self.settings, param)
        self.sphere_topic = str(param('sphere_topic'))
        self.depth_topic = str(param('depth_topic'))

        # ── Joint limits (fr3_control.yaml, as the commander) and the QP ─────
        control_cfg = load_robot_config(os.path.join(config_dir, 'fr3_control.yaml'))
        control_topics = control_cfg['topics']
        limits = np.array([control_cfg['joint_limits'][f'joint{i}'] for i in range(1, NUM_JOINTS + 1)])
        self.qddot_max = np.minimum(limits[:, 3], float(param('qddot_cap')))
        self.problem = MPCProblem(self.settings, q_min=limits[:, 0], q_max=limits[:, 1],
                                  qdot_max=limits[:, 2], qddot_max=self.qddot_max)

        # ── Robot model (utils/mpc_model.py): TCP, arm joints, control points (as human_distance and the CBF) ──
        self.robot = MpcRobot(self.settings, self.ee_frame,
                              load_robot_config(os.path.join(config_dir, 'fr3_complete.yaml')), control_cfg, param)
        # Same arm capsules as human_distance
        human_geometry = HumanArmGeometry(upper_arm_radius=0.075, forearm_radius=0.065, hand_radius=0.075)
        self.capsule_radii = np.array(human_geometry.radii) + human_geometry.safety_margin

        # ── State ────────────────────────────────────────────────────────────
        self.latest_joint_state = None          # (msg, receipt time)
        self.latest_q = None                    # (q, q̇) of that message
        self._js_index, self._js_len = None, 0  # arm joints' indices in the joint state message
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
        self.stats = MpcStats()                 # the windows of the summary line
        self.summary_log = ThrottledLogger(self.get_logger(), period_s=float(param('log_period_s')))

        # ── Subscriptions ────────────────────────────────────────────────────
        human_cfg = load_robot_config(os.path.join(config_dir, 'human_params.yaml'))['human_tracker']
        pose_side = str(human_cfg['pose_side']).lower()
        self.active_sides = ['left', 'right'] if pose_side == 'both' else [pose_side]
        model = (ArmForecastModel(os.path.join(config_dir, str(param('forecast_model'))))
                 if self.human_mode == 'learned' else None)
        forecasters = {
            side: ArmForecaster(self.human_mode, float(param('prediction_cap_s')), float(param('velocity_deadband')),
                                self.problem.n_branches, model,
                                ConformalMargin(float(param('conformal_alpha')), float(param('conformal_gamma')),
                                                int(param('conformal_window')), int(param('conformal_min_scores')),
                                                float(param('d_activate')), self.capsule_radii)
                                if self.margin_mode == 'conformal' else None, mirror=side == 'left',
                                stable_order=bool(param('forecast_stable_order')))
            for side in self.active_sides}
        # Branch weights (utils/branch_weights.py, 5/12/2026): one filter per arm, used for the leader's modes
        bw_params = BranchWeightsParams(**{
            f.name: type(f.default)(param(f'bw_{f.name}')) for f in dataclasses.fields(BranchWeightsParams)})
        branch_weights = ({side: BranchWeights(bw_params, self.problem.n_branches) for side in self.active_sides}
                          if bw_params.enabled and self.problem.n_branches > 1 and model is not None else None)
        # The tracked arms, their forecast and the human rows (utils/mpc_rows.py)
        self.humans = MpcHumans(self.active_sides, forecasters, branch_weights, param, self.capsule_radii, self.dt,
                                self.input_delay_s, robot_points=self.robot.control_points_at)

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
        if self.sphere_topic:
            self.sphere_sub = self.create_subscription(
                Float64MultiArray, self.sphere_topic, self.sphere_cb,
                QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE))
        if self.depth_topic:
            self.depth_sub = self.create_subscription(
                MultiLinkDistance, self.depth_topic, self.depth_cb,
                QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST))

        latest_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE)
        self.arm_state_subs = {}
        for side in self.active_sides:
            prefix = f'{side}_' if pose_side == 'both' else ''
            self.arm_state_subs[side] = self.create_subscription(
                HumanArmState, format_topic(str(human_cfg['state_topic']), prefix),
                partial(self.arm_state_cb, side=side), latest_qos)
        # The rest of the person (6/12/2026): only a model trained with the body reads it
        if model is not None and model.body:
            self.body_sub = self.create_subscription(
                PoseArray, str(human_cfg.get('body_topic', '/human/body_keypoints')), self.body_cb,
                QoSProfile(depth=5, reliability=ReliabilityPolicy.RELIABLE))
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
        # Shield-aware MPC (2/12/2026, utils/shield_rows.py): the rows of the CBF behind us, held on u_0
        self.shield_max_age_s = float(param('shield_max_age_s'))
        self.latest_shield = None               # (ShieldRows, receipt time)
        if self.settings.shield_rows > 0:
            self.shield_sub = self.create_subscription(
                Float64MultiArray, param('shield_topic'), self.shield_cb, latest_qos)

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

        # Build rate (20/11/2026): the QP is built every 1/build_rate_hz on the same dt grid (0 = every dt, as
        # before). Faster builds take the newest arm state, depth and sphere sooner: with the 60 fps camera the
        # tracker publishes at ~50 Hz, a 20 Hz build waited 0-50 ms (25 on average) for it
        self.build_rate_hz = float(param('build_rate_hz')) or 1.0 / self.dt
        if self.build_rate_hz < 1.0 / self.dt - 1e-9:
            raise ValueError(f'build_rate_hz must be at least 1/dt = {1.0 / self.dt:.0f} Hz (0 = 1/dt)')
        self.build_period = 1.0 / self.build_rate_hz
        # Build process (20/11/2026): the build runs in a child process (its own interpreter and GIL), this node
        # keeps the ROS I/O, the fast re-solve and every publication. A build of ~9 ms in the same thread left the
        # fast ticks a 10-15 ms hole every build (twin: 150 instead of 250 ticks/s at 50 Hz builds); the threaded
        # version lost to the GIL and rclpy's multi-threaded executor (builds stretched to 28 ms)
        self.build_process = bool(param('build_process'))
        self.fast_takes_command = False   # set in the build process: a solved build hands over without publishing
        self.t_build_start = None
        self.worker = None
        if self.build_process:
            self.timer = self.create_timer(self.build_period, self.dispatch_build)
        else:
            self.timer = self.create_timer(self.build_period, self.control_loop)
        # Fast re-solve (17/11/2026), as the CBF's QP tick between its 50 Hz geometry rebuilds: control_loop builds
        # the QP every dt (kinematics, rows, costs: ~7 ms); between two builds fast_loop re-solves THAT QP at
        # fast_rate_hz from the state of now and the resampled reference (MPCProblem.refresh: g, l, u moved with
        # the state, H and A kept), and publishes its u_0. 0 = off: one solve per build, as before
        self.fast_rate_hz = float(param('fast_rate_hz'))
        # From reading the state to u_0 reaching the bridge in a fast tick (its ~3 ms of work + the bridge's 4 ms
        # tick on average): input_delay_s is the build's (~8 ms of work before it publishes)
        self.fast_input_delay_s = float(param('fast_input_delay_s'))
        self.t_plan = None          # [s] t0 of the plan in force: Ū is shifted by the time between plan starts
        if self.fast_rate_hz and self.fast_rate_hz <= self.build_rate_hz:
            raise ValueError(f'fast_rate_hz must be above the build rate {self.build_rate_hz:.0f} Hz (0 = off)')
        if self.build_process and self.fast_rate_hz <= 0.0:
            raise ValueError('build_process needs the fast re-solve (fast_rate_hz > 0): it publishes the commands')
        self.fast_ready = False     # the QP of the last build may be re-solved
        self.t_build = None         # when that build ran
        # The fast ticks re-solve a build up to the build watchdog's time plus one period (9/12/2026). It was 2·dt:
        # at contact on the robot (3 branches, 25 Hz) a build took 50-78 ms there and back, the next one was sent
        # only then, so the one in force passed 100 ms before its successor arrived and the ticks stopped, the last
        # q̈ held meanwhile (MPC run 12:58: down to 49 ticks/s, gaps up to 81 ms, 'MPC command too slow'). A build
        # lost for good is the watchdog's (dispatch_build brakes after max(3·period, 2·dt))
        self.fast_max_build_age_s = max(3.0 * self.build_period, 2.0 * self.dt) + self.build_period
        self.t0_build = None        # its t0 (the time of its node 0)
        self.t_solve = None         # when the plan in force was solved (fast or build): Ū is shifted from there
        self.t_fast = None          # the last fast tick, for its period
        self.fast_problem = None    # the fast ticks' copy of the last solved build's QP
        if self.fast_rate_hz > 0.0:
            self.fast_timer = self.create_timer(1.0 / self.fast_rate_hz, self.fast_loop)
        if self.build_process:
            self._start_worker()
        # CPU policy (20/11/2026 on the KUKA): pinning, nice and SCHED_FIFO of this node and its build process. On the
        # FR3 PC keep them off the core isolated for libfranka's FCI thread. easy_torque mpc_cpus:=... ('' = OS choice)
        self.cpus = parse_cpus(param('cpus'))
        self.nice = int(param('nice'))
        # SCHED_FIFO for this process only (the fast loop and the ROS I/O, ~70 % of a core): the build process stays
        # SCHED_OTHER, busy most of the time it would take its core from everything else
        apply_cpu_policy(self.cpus, self.nice, self.get_logger(), 'mpc_commander', int(param('rt_priority')))
        self.get_logger().info(
            f'MPC ready: N={self.problem.n_steps} x dt={self.dt:.3f} s, build {self.build_rate_hz:.0f} Hz'
            f'{" (process)" if self.build_process else ""}, fast {self.fast_rate_hz:.0f} Hz, solver daqp, '
            f'human {f"{self.human_mode}, margin {self.margin_mode}" if self.human_enabled else "off"}, '
            f'joint states {js_topic}, q̈ -> {qddot_topic}')


    # ── Callbacks ──
    def joint_state_cb(self, msg: JointState):
        # q, q̇ of the arm joints by name (the FR3 publishes measured velocities)
        if self._js_index is None or len(msg.name) != self._js_len:
            index = {name: i for i, name in enumerate(msg.name)}
            if not all(name in index for name in FR3_JOINT_NAMES) or len(msg.velocity) != len(msg.name):
                return
            self._js_index, self._js_len = [index[name] for name in FR3_JOINT_NAMES], len(msg.name)
        idx = self._js_index
        now = self.get_clock().now()
        self.latest_q = (np.array([msg.position[i] for i in idx]), np.array([msg.velocity[i] for i in idx]))
        self.latest_joint_state = (msg, now)
        self.humans.robot_state(now.nanoseconds * 1e-9, self.latest_q[0])

    def arm_state_cb(self, msg: HumanArmState, side: str, robot=None):
        now = self.get_clock().now()
        robot = self.humans.arm_state(msg, side, now, robot)
        if self.worker is not None:
            # every state, in order, to the build process's forecaster (as here, the conformal margin scores them
            # all), with the robot at its capture: the joint states are here
            self._send_worker(('arm', side, msg, now.nanoseconds, robot))

    def body_cb(self, msg: PoseArray):
        if self.worker is not None:
            self._send_worker(('body', msg))
        self.humans.body(msg)

    def sphere_cb(self, msg):
        self.obstacles.sphere_state(msg.data, self.get_clock().now())

    def depth_cb(self, msg):
        self.obstacles.latest_depth = (msg, self.get_clock().now())

    def task_trajectory_cb(self, msg: MultiDOFJointTrajectory):
        self.latest_task_trajectory = (msg, self.get_clock().now())

    def task_clock_cb(self, msg: Float64MultiArray):
        self.latest_task_clock = (msg, self.get_clock().now())

    def qddot_safe_cb(self, msg: Float64MultiArray):
        self.latest_qddot_safe = (msg, self.get_clock().now())

    def shield_cb(self, msg: Float64MultiArray):
        rows = shield_util.decode(msg.data)
        if rows is not None:
            self.latest_shield = (rows, self.get_clock().now())

    def apply_shield(self, problem, now, qd0, u_ref, force=False):
        """The CBF's latest rows on u_0 of problem (the tightest shield_rows of them at u_ref), or none when they are
        older than shield_max_age_s. Between builds only a NEW row set is installed (its bounds then follow q̇_0 in
        refresh); force: always (a build, after begin_cycle cleared them)."""
        if self.settings.shield_rows <= 0:
            return
        rows = None
        if self.latest_shield is not None and (now - self.latest_shield[1]).nanoseconds * 1e-9 <= self.shield_max_age_s:
            rows = self.latest_shield[0]
        key = None if rows is None else rows.snap_id
        if not force and getattr(problem, 'shield_key', None) == key:
            return
        if rows is None or rows.n == 0:
            problem.set_shield_rows(np.zeros((0, NUM_JOINTS)), [], [], [])
        else:
            problem.set_shield_rows(*shield_util.tightest(rows, problem.n_shield, qd0, u_ref))
        problem.shield_key = key

    def shield_slew_box(self, problem, now, period):
        """u_0 inside the CBF's own slew box (utils/shield_rows.py, THE SLEW BOX): around its last output, as far as it
        can move by the time it acts on u_0 (the output's age + one period of ours). None without fresh rows or output."""
        problem.u0_box = None
        if self.settings.shield_rows <= 0 or self.latest_shield is None or self.latest_qddot_safe is None:
            return
        rows, received = self.latest_shield
        if rows.slew_rate <= 0.0 or (now - received).nanoseconds * 1e-9 > self.shield_max_age_s:
            return
        msg, got = self.latest_qddot_safe
        age = (now - got).nanoseconds * 1e-9
        if age > self.dt or len(msg.data) != NUM_JOINTS:
            return
        u_safe = np.asarray(msg.data, dtype=float)
        step = rows.slew_rate * (max(age, 0.0) + period)
        problem.u0_box = (u_safe - step, u_safe + step)

    def request_stop(self):
        """Ctrl-C: brake for 0.5 s, then let run_node_main exit."""
        if self.stop_end is None:
            self.stop_end = self.get_clock().now() + Duration(seconds=0.5)


    def fast_loop(self):
        """One fast re-solve (fast_rate_hz) of the last build's QP: the state predicted to t0 = now + input_delay_s
        as in control_loop, the preview resampled at t0 + k·dt, MPCProblem.refresh, Ū = the plan in force shifted
        by the time since it was solved, and u_0 published. Nothing is done (the command in force stays, the build
        loop brakes or falls back) without a solved build of less than fast_max_build_age_s ago, a fresh joint state and preview,
        or when the solve fails."""
        if self.worker is not None:
            self._poll_worker()
        if not self.fast_ready or self.fast_problem is None or self.stop_end is not None:
            return
        started = time.perf_counter()
        now = self.get_clock().now()
        now_s = now.nanoseconds * 1e-9
        if (now - self.t_build).nanoseconds * 1e-9 > self.fast_max_build_age_s:
            self.fast_ready = False
            return
        msg, received = self.latest_joint_state
        state_age = (now - received).nanoseconds * 1e-9
        if state_age > self.joint_state_timeout_s or self.latest_task_trajectory is None:
            return
        task_msg, task_received = self.latest_task_trajectory
        if (now - task_received).nanoseconds * 1e-9 > self.task_timeout_s:
            return
        q, qd = self.latest_q
        u_in_force = self.u_prev
        if self.latest_qddot_safe is not None:
            safe_msg, safe_received = self.latest_qddot_safe
            if (now - safe_received).nanoseconds * 1e-9 <= self.dt and len(safe_msg.data) == NUM_JOINTS:
                u_in_force = np.array(safe_msg.data)
        tau = state_age + self.fast_input_delay_s
        q0, qd0 = q + tau * qd + 0.5 * tau ** 2 * u_in_force, qd + tau * u_in_force
        t0 = now_s + self.fast_input_delay_s
        problem = self.fast_problem
        p_all, _ = sample_task_reference(task_msg, t0 + self.dt * np.arange(0, problem.n_steps + 1))
        self.apply_shield(problem, now, qd0, self.u_prev)
        self.shield_slew_box(problem, now, 1.0 / self.fast_rate_hz)
        # The jerk and slew terms continue our own last command (see control_loop, step 3)
        if self.humans.fresh_arm_rows:
            self.humans.fresh_arm_offsets(problem, now)
        problem.refresh(q0, qd0, self.u_prev, tcp_targets(self.robot, p_all, q0, self.settings.rejoin_speed, self.dt, fast=True),
                        tick=1.0 / self.fast_rate_hz,
                        t_shift=t0 - self.t0_build)
        U_shifted = problem.shift_plan(self.U, (t0 - self.t_plan) / self.dt)
        U = problem.solve(U_shifted)
        if U is None:
            # Not solved (over fast_time_limit_ms, 9/12/2026): the plan in force at this tick, not silence
            self.stats.fast_failures += 1
            u = problem.first_input(U_shifted)
            self.qddot_msg.data = u.tolist()
            self.pub.publish(self.qddot_msg)
            self.u_prev = u
            return
        if self.settings.shield_rows > 0:
            self.stats.shield.append((problem.shield_in_use, problem.shield_violation(U)))
        self.U, self.t_solve, self.t_plan = U, now, t0
        u = problem.first_input(U)
        self.qddot_msg.data = u.tolist()
        self.pub.publish(self.qddot_msg)
        self.u_prev = u
        period = (now - self.t_fast).nanoseconds * 1e-6 if self.t_fast is not None else float('nan')
        self.t_fast = now
        self.stats.fast.append((problem.diag.solve_time_ms, period, 1e3 * (time.perf_counter() - started)))

    def control_loop(self):
        now = self.get_clock().now()
        now_s = now.nanoseconds * 1e-9
        problem, cfg, N = self.problem, self.settings, self.problem.n_steps
        u = None          # q̈ to publish this cycle; None = brake
        planned = False   # True when u comes from a plan (then the plan is published too)
        build_started = time.perf_counter()
        build_period = ((now - self.t_build_start).nanoseconds * 1e-6 if self.t_build_start is not None
                        else float('nan'))
        self.t_build_start = now
        # fast_ready: set by a solved build, cleared when it brakes (below)

        # ── 1. Arm state: q, q̇ of the arm joints by name,
        # how old it is, and the q̈ in force on them: the shield's last output while fresh (a CBF
        # downstream), else our last u
        q = qd = None
        state_age = 0.0
        if self.latest_joint_state is not None:
            msg, received = self.latest_joint_state
            index = {name: i for i, name in enumerate(msg.name)}
            state_age = (now - received).nanoseconds * 1e-9
            if state_age <= self.joint_state_timeout_s and all(name in index for name in FR3_JOINT_NAMES):
                q, qd = self.latest_q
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
                    reference = sample_task_reference(msg, t0 + self.dt * np.arange(0, N + 1))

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
            # lin[k-1] = (p_tcp, R_tcp, J_tcp 6×6, control points, speed Jacobians) at q̄_k
            tau = state_age + self.input_delay_s
            q0, qd0 = q + tau * qd + 0.5 * tau ** 2 * u_in_force, qd + tau * u_in_force
            # The plan in force may be a fast re-solve of less than a step ago: shift it by the time since
            # The plan in force (the last build's or a fast tick's) shifted to t0
            steps = (t0 - self.t_plan) / self.dt if self.t_plan is not None else 1.0
            U_bar = problem.shift_plan(self.U, steps)
            q_bar, qd_bar = problem.rollout(q0, qd0, problem.branch_sequence(U_bar, problem.most_probable_branch))
            lin = [self.robot.kinematics(q_k) for q_k in q_bar]
            # The arms and their forecast along the horizon. τ counts from the image: its latency,
            # input_delay_s and k·dt. arm['keypoints'] (M, N, 4, 3) per mode, arm['margins'] (N,) per step.
            # The branches follow the modes of the arm closest to the robot (the leader) at step 1.
            arms = self.humans.human_arms(now) if self.human_enabled else []
            points = np.array([[cp['position'] for cp in lin_k[3]] for lin_k in lin])   # (N, P, 3)
            point_radii = np.array([cp['radius'] for cp in lin[0][3]])
            leader = self.humans.forecast(arms, points, point_radii, N)
            # The jerk and slew terms start from the q̈ in force, the shield's; with the fast re-solve from our own
            # last command instead: the shield's output is our command plus its correction, and anchored to it every
            # 4 ms with the tick's jerk weight the MPC kept each small correction as its own, so they added up
            # (sim mpc_cbf/s17d_cbf_fast: 4.3 mm off the task at rest, 0.9 at 20 Hz). The state prediction above
            # keeps the shield's q̈: it is what acts
            u_anchor = self.u_prev if self.fast_rate_hz > 0.0 else u_in_force
            weights = self.humans.mode_weights(problem, leader, points, point_radii, now)
            problem.begin_cycle(q0, qd0, u_anchor, weights,
                                tick=1.0 / self.fast_rate_hz if self.fast_rate_hz > 0.0 else None)

            # ── 4. Task terms (utils/mpc_rows.add_task_terms): TCP position and orientation, posture
            p_all, R_all = reference
            s_dot = 1.0
            if self.latest_task_clock is not None:
                clock_msg, received = self.latest_task_clock
                if (now - received).nanoseconds * 1e-9 <= self.task_timeout_s and len(clock_msg.data) > 1:
                    s_dot = float(clock_msg.data[1])
            scale = position_scale(cfg, p_all, s_dot, self.dt)
            if scale is not None:
                self.position_scale = scale
            # Posture: ‖q_k − q_home‖² (the FR3's null space)
            W_posture = cfg.w_posture * np.eye(NUM_JOINTS)
            task_scale, joint_targets = 1.0, np.repeat(self.q_home[None, :], N, axis=0)
            # Rejoin at a bounded speed (rejoin_speed): the lag e_0 = p_ref,0 − p(q_0) behind the timed
            # reference may shrink by at most rejoin_speed·k·dt by step k, so the target is
            #   p_ref,k − e_0·max(0, 1 − rejoin_speed·k·dt/|e_0|)
            # A lag of a few mm (normal tracking) is gone by step 1; after a dodge, 0.4-0.6 m behind, the
            # arm closes it at rejoin_speed on top of the task's own motion instead of at the joints' cap
            targets = tcp_targets(self.robot, p_all, q0, cfg.rejoin_speed, self.dt)
            add_task_terms(problem, cfg, lin, q_bar, R_all[1:], targets, self.position_scale, task_scale, joint_targets,
                           W_posture)

            # ── 5. Distance rows (utils/mpc_rows.py): the spheres and the depth obstacles (branch-independent,
            # within d_activate, no margin), then the arms' at each step of each branch, closest first
            depth = (self.obstacles.depth_spheres(self.obstacles.depth_points(now), lin[0][3], point_radii)
                     if self.depth_topic else None)
            sphere_age = self.obstacles.sphere_age(now)
            sphere_rows = {k: self.obstacles.sphere_rows(lin[k - 1][3], points[k - 1], point_radii,
                                                         t0 - now_s + k * self.dt, depth, sphere_age)
                           for k in range(1, N + 1)}
            self.humans.add_rows(problem, lin, points, point_radii, q_bar, arms, leader, sphere_rows, t0)
            # ── 5b-5g. The robot's own rows: table, workspace box, self-collision (no speed or singularity rows
            # on the FR3: utils/mpc_model.py)
            add_robot_rows(problem, cfg, lin, points, point_radii, q_bar, qd_bar)

            # ── 5f. The shield's rows on u_0 (shield_rows > 0, utils/shield_rows.py)
            self.apply_shield(problem, now, qd0, u_anchor, force=True)
            self.shield_slew_box(problem, now, 1.0 / self.fast_rate_hz if self.fast_rate_hz > 0.0 else self.dt)

            # ── 6. Solve. A failed solve keeps running the previous plan, then brakes
            # After a failed build the next one gets more time (9/12/2026): braking, the scene barely changes and the
            # same QP came back each time just over build_time_limit_ms (MPC robot run 13:34: 576 iterations, 26 ms
            # against 25, 33 builds in a row, 2.3 s braked with the hand in the arm). 1, 2, 3 × the limit (75 ms at
            # 25 ms: with the build's ~30 ms of the rest, under the 120 ms watchdog at 25 Hz)
            problem.build_time_scale = 1.0 + min(self.failures, 2)
            U = problem.solve(U_bar)
            fallback = U is None
            self.failures = 0 if U is not None else self.failures + 1
            self.t_build = now
            if U is not None:
                self.t_solve, self.t_plan, self.fast_ready = now, t0, self.fast_rate_hz > 0.0
                self.t0_build = t0      # the nodes of this QP's rows: a fast tick's are t0_fast − t0_build later
                # the fast ticks re-solve a copy: the next build reuses `problem` (and may run elsewhere meanwhile)
                # (in the build process the pickling to the node is the copy already)
                self.fast_problem = (None if self.fast_rate_hz <= 0.0 else problem if self.fast_takes_command
                                     else copy.deepcopy(problem))
            else:
                # A failed build (9/12/2026: over build_time_limit_ms with the person on the robot) leaves the fast
                # ticks re-solving the last solved QP from the new state, up to max_failures builds; it used to stop
                # them, and the previous plan then went out once per build (jerks at the build rate)
                self.fast_ready = self.fast_ready and self.failures <= self.max_failures
            # with the fast ticks on, self.U is theirs (planned from self.t_plan): kept; else the shifted plan
            self.U = U if U is not None else (self.U if self.fast_ready else U_bar)
            self.diag_pub.publish(mpc_diagnostics_msg(problem.diag, now.to_msg(), fallback, self.input_delay_s))
            self.diag_window.append(problem.diag)
            self.fallbacks += int(fallback)
            if self.summary_log.due(now_s):
                line = format_mpc_summary(self.diag_window, self.fallbacks)
                if self.margin_mode == 'conformal':
                    line += ''.join(f' | {side}: {f.conformal_summary()}' for side, f in self.humans.forecasters.items())
                line += self.stats.build_line(self.robot.sing_window, self.humans.branch_weights)
                if self.fast_rate_hz > 0.0 and not self.fast_takes_command:
                    line += self.stats.fast_line()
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
            self.fast_ready = False
        # In the build process a solved build does not publish: its u_0 was planned from the state at its start,
        # older than what the fast ticks published meanwhile; the next tick (≤ 1/fast_rate_hz) re-solves it from now
        if not (self.fast_takes_command and planned and self.fast_ready):
            self.qddot_msg.data = u.tolist()
            self.pub.publish(self.qddot_msg)
            self.u_prev = u
        self.stats.build.append((1e3 * (time.perf_counter() - build_started), build_period))

        # ── 8. The plan from t0: its TCP path (RViz, logs) and its next state on q_des_state
        if planned:
            q_plan, qd_plan = problem.rollout(q0, qd0, problem.branch_sequence(self.U, problem.most_probable_branch))
            stamp = now.to_msg()
            fill_ee_trajectory_msg(self.plan_msg, stamp, np.array([self.robot.tcp_position(q_k) for q_k in q_plan]))
            self.plan_pub.publish(self.plan_msg)
            self.sp_msg.header.stamp = stamp
            self.sp_msg.position, self.sp_msg.velocity = q_plan[0].tolist(), qd_plan[0].tolist()
            self.sp_msg.effort = u.tolist()
            self.sp_pub.publish(self.sp_msg)


    # ── Build process (build_process: true) ──
    def _start_worker(self):
        """Spawn the build process with this node's parameters (build_process off there, the same fast rate:
        it makes the copies of the QP the fast ticks need)."""
        overrides = {name: self.get_parameter(name).value for name in self.param_names}
        overrides['build_process'] = False
        overrides['rt_priority'] = 0      # the build process stays SCHED_OTHER (pinned to the same CPUs)
        ctx = multiprocessing.get_context('spawn')
        self.worker_conn, child = ctx.Pipe()
        self.worker = ctx.Process(target=build_worker_main, args=(child, overrides), daemon=True,
                                  name='mpc_build')
        self.worker.start()
        child.close()
        self.worker_busy = False
        self.worker_ready = False
        self.t_sent = None
        self.worker_lost = False
        self.proc_window = []       # (round trip ms, build ms) of the builds received since the last summary
        self.proc_log_period_s = float(self.get_parameter('log_period_s').value)
        self.t_proc_log = None

    def _send_worker(self, item):
        try:
            self.worker_conn.send(item)
        except (BrokenPipeError, OSError, EOFError):
            self.worker_lost = True

    def _poll_worker(self):
        """Install every result the build process has sent (non-blocking)."""
        try:
            while self.worker_conn.poll():
                item = self.worker_conn.recv()
                if item[0] == 'ready':
                    self.worker_ready = True
                elif item[0] == 'result':
                    self._install_build(item[1])
                    # a build that came back late (past its period) starts the next one now, not at the next timer
                    if (self.t_sent is not None and (self.get_clock().now() - self.t_sent).nanoseconds * 1e-9
                            >= self.build_period):
                        self.dispatch_build(poll=False)
        except (EOFError, OSError):
            self.worker_lost = True

    def _install_build(self, res):
        """A build of the child: its plan becomes the plan in force, its QP the fast ticks' (as control_loop's end)."""
        self.worker_busy = False
        now = self.get_clock().now()
        if self.t_sent is not None:
            self.proc_window.append(((now - self.t_sent).nanoseconds * 1e-6, res['build_ms']))
        self.failures = res['failures']
        self.t_build = Time(nanoseconds=res['t_build_ns'], clock_type=now.clock_type)
        if res['problem'] is not None or not res['fast_ready']:
            self.U = res['U']        # a failed build with the fast ticks on: their plan (self.U, self.t_plan) stays
        if res['problem'] is not None:
            # the build's arrays on this process's static members (MPCProblem.transfer_state / from_transfer)
            self.fast_problem = self.problem.from_transfer(res['problem'])
            self.t_plan, self.t0_build = res['t_plan'], res['t0_build']
            self.t_solve = Time(nanoseconds=res['t_solve_ns'], clock_type=now.clock_type)
        self.fast_ready = res['fast_ready']
        for u in res['published']:          # a brake (or a build that could not hand over): published as it was
            self.qddot_msg.data = list(u)
            self.pub.publish(self.qddot_msg)
            self.u_prev = np.array(u)
        for msg in res['diag']:
            self.diag_pub.publish(msg)
        for msg in res['plan']:
            self.plan_pub.publish(msg)
        for msg in res['sp']:
            self.sp_pub.publish(msg)
        if res['done']:
            self.done = True

    def _brake_now(self, why):
        """No usable build: the brake on the last measured q̇, and no fast tick until a new build."""
        self.fast_ready = False
        qd = self.latest_q[1] if self.latest_q is not None else self.last_qdot
        u = braking_qddot(qd, self.brake_gain, self.qddot_max)
        self.qddot_msg.data = u.tolist()
        self.pub.publish(self.qddot_msg)
        self.u_prev = u
        self.get_logger().error(f'MPC build process: {why}: braking', throttle_duration_sec=1.0)

    def dispatch_build(self, poll=True):
        """Every 1/build_rate_hz: collect the child's result, send it the inputs of the next build. A child that
        died or has not answered for 3 builds' time (at least 2·dt) is a lost planner: brake."""
        if poll:
            self._poll_worker()
        now = self.get_clock().now()
        if self.stop_end is not None and now >= self.stop_end:
            self.done = True
        if self.worker_lost or not self.worker.is_alive():
            self._brake_now('the process is gone')
            if self.stop_end is not None:
                self.done = True
            return
        if self.worker_busy:
            if (now - self.t_sent).nanoseconds * 1e-9 > max(3.0 * self.build_period, 2.0 * self.dt):
                self._brake_now('no answer for {:.0f} ms'.format((now - self.t_sent).nanoseconds * 1e-6))
            return
        if not self.worker_ready:
            return
        stamp = lambda pair: None if pair is None else (pair[0], pair[1].nanoseconds)
        self._send_worker(('build', {
            'now_ns': now.nanoseconds,
            'joint_state': stamp(self.latest_joint_state), 'latest_q': self.latest_q, 'last_qdot': self.last_qdot,
            'task': stamp(self.latest_task_trajectory), 'task_clock': stamp(self.latest_task_clock),
            'qddot_safe': stamp(self.latest_qddot_safe), 'depth': stamp(self.obstacles.latest_depth),
            'spheres': self.obstacles.spheres,
            'sphere_received_ns': None if self.obstacles.sphere_received is None else self.obstacles.sphere_received.nanoseconds,
            'stop_end_ns': None if self.stop_end is None else self.stop_end.nanoseconds,
            'U': self.U, 't_plan': self.t_plan, 'u_prev': self.u_prev, 'q_home': self.q_home,
            'shield': stamp(self.latest_shield),
        }))
        self.worker_busy, self.t_sent = True, now
        if self.t_proc_log is None or (now - self.t_proc_log).nanoseconds * 1e-9 >= self.proc_log_period_s:
            self.t_proc_log = now
            if self.proc_window:
                w = np.array(self.proc_window)
                self.get_logger().info(
                    f'MPC build process: {len(w)} builds, round trip {np.median(w[:, 0]):.1f} ms median '
                    f'{w[:, 0].max():.1f} max, build {np.median(w[:, 1]):.1f} ms median{self.stats.fast_line()}')
                self.proc_window = []

    def destroy_node(self):
        worker = getattr(self, 'worker', None)
        if worker is not None:
            try:
                self._send_worker(('stop',))
                worker.join(timeout=1.0)
            except BaseException:      # a second Ctrl-C during the join: the child goes anyway
                pass
            finally:
                if worker.is_alive():
                    worker.terminate()
        super().destroy_node()


def main(args=None):
    run_node_main(MPCCommander, args)

if __name__ == '__main__':
    main()
