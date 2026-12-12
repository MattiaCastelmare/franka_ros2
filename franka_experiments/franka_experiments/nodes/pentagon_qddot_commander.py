#!/usr/bin/env python3
"""Pentagon / circle / Lissajous task (easy_torque task:=circular).

Back from kuka-thales (its port of branch humble-mattia 2636e31, kept line by line where the robot does not matter),
with what it added there and is not about the iisy:
  * every stop (warm-up, stale joint state, ISO stop, shutdown) brakes with q̈ = -brake_gain·q̇ (q̈ = 0 holds the
    velocity: the arm coasts);
  * reference_only (commander:=mpc): publishes the task like pick_place_qddot_commander (/task/phase, /task/cycle,
    /task/reference, /task/clock, preview /task/trajectory) and commands nothing;
  * rot_err_max clamps the orientation error; orientation_mode min_tilt: the least tool tilt that keeps every joint
    orientation_margin_deg inside the CBF's ranges (utils/orientation_profile.py), smoothed; z_offset.

Unified phase variable: a single dimensionless phase s drives one continuous path,

    s, s_dot, s_ddot = timing.step(dt)       # TimingLaw (C² soft start)
    p_d = path.position(s)                    # GeometricPath
    v_d = P'(s)·s_dot,  a_d = P''(s)·s_dot² + P'(s)·s_ddot

a CompositePath: a straight lead-in from the EE position at start-up (s ∈ [0, S_a)), then the cyclic curve, one loop
per Δs = 1. The controller is task-space PD + adaptive damped-LS pseudo-inverse with a null-space posture task; the
q̈ → q̇_d → q_d reference is a bounded integrator coupled to the measured state (k_sync_pos / k_sync_vel, limits
q_des_max_error / dq_des_max) with a two-level anti-windup on the Cartesian error. q̈ is clamped to ±qddot_max.
"""

from __future__ import annotations

import csv
import math
import threading
import time
from datetime import datetime
from pathlib import Path
from typing import List, Optional

import numpy as np
import pinocchio as pin
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from geometry_msgs.msg import PointStamped, PoseStamped
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, Float64MultiArray, String, UInt32
from trajectory_msgs.msg import MultiDOFJointTrajectory

from franka_experiments.utils.constants import FR3_JOINT_NAMES, NUM_JOINTS, AUTO_SENTINEL
from franka_experiments.utils.config import load_package_yaml, resolve_log_dir
from franka_experiments.utils.node_runtime import (
    get_namespace_from_config,
    run_node_main,
)
from franka_experiments.utils.cbf_utils import load_robot_config
from franka_experiments.utils.config import load_franka_joint_limits
from franka_experiments.utils.cbf_hard_limits import FR3_VEL_Q_REF_LOWER, FR3_VEL_Q_REF_UPPER
from franka_experiments.utils.human_utils import fill_ee_trajectory_msg, make_ee_trajectory_msg
from franka_experiments.utils.kinematics import (
    classical_jdot,
    generate_urdf_from_xacro,
    load_pinocchio_model,
    resolve_frame_id,
    resolve_arm_joint_ids,
    transform_ee_to_frame,
    so3_log,
)
from sensor_msgs.msg import JointState as SensorJointState
from franka_experiments.utils.trajectory import (
    PentagonTrajectory, PentagonPath, CircularPath, LissajousPath,
    LinearSegmentPath, CompositePath,
)
from franka_experiments.utils.timing_law import (
    LinearTimingLaw, ExponentialTimingLaw, TrapezoidalTimingLaw,
)
from franka_experiments.utils.logging_utils import ThrottledLogger, vec_to_str
from franka_experiments.utils.singularity_recovery import SingularityRecovery
from franka_experiments.utils.orientation_profile import min_tilt_profile


class PentagonQddotCommander(Node):

    def __init__(self):
        super().__init__('pentagon_qddot_commander')

        self.done       = False
        self._stopping  = False
        self._stop_end  = 0.0
        self._running   = False    # False = warm-up (zeros); True = phase-driven

        # ── Load robot config (topics + per-joint limits) ────────────────
        _cfg    = load_robot_config('control')
        _topics = _cfg['topics']
        _params = _cfg.get('params', {})
        _limits = _cfg['joint_limits']
        _jnames = [f'joint{i}' for i in range(1, 8)]

        # Parameters. qddot_safe_topic defaults to topics['qddot_nom'] (the CBF filters it into qddot_safe).
        self.declare_parameter('qddot_safe_topic',  _topics.get('qddot_nom', '/NS_1/qddot_nom'))
        self.declare_parameter('q_des_topic',       '/NS_1/q_des_state')
        # EE trace for the visualisers: p_d and p_ee from the same tick and FK, so the overlay is a tracking error, not a
        # latency artefact. p_d is the PATH point P(s), not FK(q_d): the anti-windup resets q_d onto the measured state,
        # so a line from q_d would hide the deviation exactly when it is worst.
        self.declare_parameter('ee_desired_topic',  '/NS_1/ee_desired')
        self.declare_parameter('ee_actual_topic',   '/NS_1/ee_actual')
        # Frame p_d / p_ee are expressed in. With plane != 'front' (the default)
        # that is the Pinocchio root, which the FR3 URDF puts at 'base' —
        # coincident with fr3_link0 through an identity fixed joint. With
        # plane == 'front' it is plane_frame, whose default is fr3_link0 too.
        self.declare_parameter('ee_track_frame',    'fr3_link0')
        # TODO[LEGACY]: reset_thr_m is declared and read into self.reset_thr, which is then referenced nowhere; superseded by the two-level soft_reset_thr/hard_reset_thr | confidence: high | superseded-by: soft_reset_thr + hard_reset_thr | flagged: 2026-09-01
        self.declare_parameter('reset_thr_m',       0.10)
        self.declare_parameter('joint_state_topic', AUTO_SENTINEL)
        self.declare_parameter('ee_frame',          'fr3_hand_tcp')
        self.declare_parameter('rate_hz',           100.0)
        self.declare_parameter('warmup_s',            3.0)
        # Phase timing: approach_time = duration of the straight lead-in (the timing law's soft-start window).
        # timing_law: 'linear' (constant rate + C² soft start, recommended), 'trapezoidal', 'exponential' (one-shot).
        self.declare_parameter('approach_time',       2.5)
        self.declare_parameter('timing_law',          'linear')
        # Geometry defaults come from config/fr3_control.yaml (params:
        # path_center_xyz / path_radius / path_type). They used to be injected by
        # torque_control_stack.launch.py; launch files now carry wiring only.
        self.declare_parameter('center_xyz',
                               [float(v) for v in
                                _params.get('path_center_xyz', [0.4, 0.0, 0.4])])
        self.declare_parameter('radius',
                               float(_params.get('path_radius', 0.30)))
        # Path shape:  'circle' (default, C∞ analytic — smooth, no accel jumps)
        # | 'lissajous' (C∞ analytic) | 'pentagon' (C¹ corner-blended: feedforward
        # acceleration STEPS at every line↔blend junction → jerky; legacy only).
        self.declare_parameter('path_type',
                               str(_params.get('path_type', 'circle')))
        self.declare_parameter('plane',               'yz')
        self.declare_parameter('plane_frame',         'fr3_link0')
        self.declare_parameter('cycle_time',
                               float(_params.get('path_cycle_time', 10.0)))
        self.declare_parameter('smoothness',          0.20)
        # Lissajous amplitudes [m] (used only when path_type='lissajous')
        self.declare_parameter('lissajous_a',         0.12)
        self.declare_parameter('lissajous_b',         0.08)
        # kp/kd: task-space Cartesian gains [N/m, N·s/m].
        # Conservative for torque control — overshoot propagates via M·q̈.
        # kd ≈ 2√kp for near-critical damping.
        self.declare_parameter('kp_cart',
                               float(_params.get('path_kp_cart', 20.0)))
        self.declare_parameter('kd_cart',
                               float(_params.get('path_kd_cart', 9.0)))
        # Orientation PD gains (ζ = kd / (2√kp)).
        self.declare_parameter('kp_rot',               5.0)
        self.declare_parameter('kd_rot',               6.0)
        # High-rate CSV logging: output directory (resolve_log_dir: the package source, else $HOME) and measured-effort
        # source topic.
        self.declare_parameter('log_dir', resolve_log_dir())
        self.declare_parameter('joint_effort_topic', '/NS_1/joint_states')
        self.declare_parameter('csv_log',            True)    # high-rate CSV (human_logging records the run too)

        # ── Robustness / stability parameters (control-theoretic review) ──
        # Bounded reference integrator: couple q_d/dq_d to the measured state
        # so the double integration cannot drift without bound.
        self.declare_parameter('k_sync_pos',       2.0)
        self.declare_parameter('k_sync_vel',       5.0)
        # Two-level anti-windup on Cartesian error: soft → blend, hard → snap.
        self.declare_parameter('soft_reset_thr',   0.02)
        self.declare_parameter('hard_reset_thr',   0.05)
        # [m] obstacle gap below which a large Cartesian error is EXPECTED (the anti-windup blends instead of snapping).
        # Must stay >= the CBF's outermost engagement (zone_r_notice * d_safe in fr3_control.yaml).
        self.declare_parameter('avoid_near_m',     0.30)
        self.declare_parameter('soft_reset_alpha', 0.95)
        # Null-space secondary task: posture regulation toward the start pose.
        self.declare_parameter('k_null',           5.0)
        self.declare_parameter('d_null',           2.0)
        # Damped least-squares regularisation (continuous, with a real floor).
        self.declare_parameter('lambda_sq_min',    1e-4)
        self.declare_parameter('lambda_sq_max',    5e-2)
        self.declare_parameter('manip_thr',        0.05)
        # Reference sanity limits: keep integrated references physical.
        # Obstacle-driven phase governor: scales the phase rate by the nearest obstacle distance (cbf_status data[4]),
        # never by tracking error (an error-driven governor deadlocks: CBF blocks -> error grows -> phase freezes ->
        # reference parked on the blocked pose). Distance releases itself as the CBF pushes the arm clear. Full speed
        # above governor_r_full * d_safe, down to governor_sigma_min at governor_r_stop * d_safe; the radii live in
        # fr3_control.yaml (these are fallbacks).
        self.declare_parameter('governor_enabled',   True)
        self.declare_parameter('governor_r_full',
                               float(_params.get('governor_r_full', 0.25)))
        self.declare_parameter('governor_r_stop',
                               float(_params.get('governor_r_stop', 0.10)))
        self.declare_parameter('governor_sigma_min', 0.05)  # never exactly 0
        self.declare_parameter('governor_timeout',   0.5)   # [s] stale -> sigma=1
        self.declare_parameter('cbf_status_topic',   _topics.get('cbf_status', '/NS_1/cbf_status'))
        # ISO layer: while iso_safety_monitor has a stop latched, publish q̈_nom = 0 and HOLD THE PHASE (a reference
        # that keeps running returns the arm to a path point it never reached). Zero is fine here: the filter brakes on
        # the same signal and overrides this command.
        self.declare_parameter('iso_safety_topic',   '/NS_1/iso_safety')
        # std_msgs/Bool, latched (the voice's "stop"): true = the phase rate ramps to 0 over pause_ramp_s (the
        # reference stops where it is, the PD holds the arm there), false = it ramps back (on the KUKA the velocity
        # bridge did this for every task; on the FR3 the task nodes do: pick_place has it too)
        self.declare_parameter('pause_topic',        '/robot_pause')
        self.declare_parameter('pause_ramp_s',       0.5)

        # [m] cap on the Cartesian error fed to the PD (direction preserved): the return pull is constant-strength
        # however far the CBF pushed the arm, instead of a command that saturates the joints. 0 disables.
        self.declare_parameter('cart_err_max',     0.08)
        # [rad] clamp on the orientation error, as pick_place_qddot_commander (0 = none)
        self.declare_parameter('rot_err_max',      0.0)
        # Stops brake (q̈ = -brake_gain·q̇) and the task can run as reference only
        self.declare_parameter('brake_gain',            3.0)   # [1/s]
        self.declare_parameter('joint_state_timeout_s', 0.1)   # [s] older -> brake
        self.declare_parameter('reference_only',        False)
        self.declare_parameter('task_phase_topic',      '/task/phase')
        self.declare_parameter('task_cycle_topic',      '/task/cycle')
        self.declare_parameter('task_reference_topic',  '/task/reference')
        self.declare_parameter('task_clock_topic',      '/task/clock')
        self.declare_parameter('task_trajectory_topic', '/task/trajectory')
        self.declare_parameter('preview_points',        20)
        self.declare_parameter('preview_step_s',        0.05)
        # Tool orientation along the loop. fixed = the start one (TCP down) all along;
        # min_tilt = the least rotation from it that keeps every joint orientation_margin_deg inside the
        # CBF's ranges (utils/orientation_profile.py), computed at start from orientation_q_ref
        self.declare_parameter('orientation_mode',       'fixed')
        self.declare_parameter('orientation_margin_deg', 5.0)
        # min_tilt: Gaussian smoothing of the profile [samples of orientation_samples], 0 = off
        # (utils/orientation_profile.smooth_rotvecs)
        self.declare_parameter('orientation_smooth', 0.0)
        self.declare_parameter('orientation_samples',    48)
        self.declare_parameter('orientation_q_ref',      [0.0, -0.7854, 0.0, -2.3562, 0.0, 1.5708, 0.7854])
        # [m] the whole path this much higher than center_xyz (launch task_z_offset)
        self.declare_parameter('z_offset',               0.0)

        self.declare_parameter('q_des_max_error',  0.5)   # rad, |q_d − q|
        self.declare_parameter('dq_des_max',       2.0)   # rad/s
        # Low-pass on the *measured* joint velocity, logging only (real signal,
        # lightly smoothed):  dq_filt += alpha·(dq_meas − dq_filt).
        self.declare_parameter('dq_filter_alpha',  0.2)

        # Sequential joint isolation test (diagnostic): the Cartesian task is bypassed and each joint in turn runs a
        # raised-cosine bump for isolation_seg_s while the others hold home,
        #   q = q_home + 0.5·A·(1 − cos ωτ),  q̇ = 0.5·A·ω·sin ωτ,  q̈ = 0.5·A·ω²·cos ωτ,  ω = 2π·isolation_freq_hz,
        # plus a joint PD (isolation_kp / isolation_kd) against static friction. Checks the joint mapping in the CSV.
        self.declare_parameter('isolation_test',    False)
        self.declare_parameter('isolation_amp',     0.4)   # rad, bump amplitude
        self.declare_parameter('isolation_seg_s',   2.0)   # s dedicated to each joint
        self.declare_parameter('isolation_freq_hz', 1.0)   # Hz (1.0 → 2 cycles/window)
        self.declare_parameter('isolation_kp',      40.0)  # joint-space P gain
        self.declare_parameter('isolation_kd',      12.0)  # joint-space D gain

        # Singularity recovery: stuck in a singularity (σ_min(J) < sigma_thr with a task error > err_thr not improving
        # by progress_eps for stall_s) → joint-space quintic back to q_home, hold settle_s, then the task restarts
        # (utils/singularity_recovery.py). The Cartesian loop cannot leave a singularity.
        self.declare_parameter('singularity_recovery_enabled', True)
        self.declare_parameter('recovery_sigma_thr',  0.07)  # σ_min of the 6x7 J
        self.declare_parameter('recovery_progress_eps', 0.05)  # [m] "improving"
        self.declare_parameter('recovery_err_thr',    0.02)  # [m]   real task error
        self.declare_parameter('recovery_stall_s',    3.0)   # [s]   stuck this long
        self.declare_parameter('recovery_vmax',       0.5)   # [rad/s] return peak
        self.declare_parameter('recovery_amax',       2.0)   # [rad/s²] return peak
        self.declare_parameter('recovery_min_s',      1.0)   # [s] shortest return
        self.declare_parameter('recovery_settle_s',   0.5)   # [s] hold at home
        self.declare_parameter('recovery_cooldown_s', 5.0)   # [s] detector off after
        self.declare_parameter('recovery_kp',         40.0)  # joint-space P
        self.declare_parameter('recovery_kd',         12.0)  # joint-space D

        qddot_topic    = self.get_parameter('qddot_safe_topic').value
        q_des_topic    = self.get_parameter('q_des_topic').value
        ee_des_topic   = str(self.get_parameter('ee_desired_topic').value)
        ee_act_topic   = str(self.get_parameter('ee_actual_topic').value)
        ee_frame       = str(self.get_parameter('ee_track_frame').value)
        self.reset_thr = float(self.get_parameter('reset_thr_m').value)
        js_topic_param = self.get_parameter('joint_state_topic').value
        ee_frame_name  = self.get_parameter('ee_frame').value
        self.rate_hz   = float(self.get_parameter('rate_hz').value)
        self.warmup_s  = float(self.get_parameter('warmup_s').value)
        self.approach_time = float(self.get_parameter('approach_time').value)
        self.timing_law_name = str(self.get_parameter('timing_law').value).lower()
        center_xyz     = list(self.get_parameter('center_xyz').value)
        radius         = float(self.get_parameter('radius').value)
        path_type      = str(self.get_parameter('path_type').value).lower()
        plane          = self.get_parameter('plane').value
        plane_frame    = self.get_parameter('plane_frame').value
        self.cycle_time = float(self.get_parameter('cycle_time').value)
        smoothness     = float(self.get_parameter('smoothness').value)
        lissajous_a    = float(self.get_parameter('lissajous_a').value)
        lissajous_b    = float(self.get_parameter('lissajous_b').value)
        self.kp        = float(self.get_parameter('kp_cart').value)
        self.kd        = float(self.get_parameter('kd_cart').value)
        self.kp_rot    = float(self.get_parameter('kp_rot').value)
        self.kd_rot    = float(self.get_parameter('kd_rot').value)
        self._log_dir  = str(self.get_parameter('log_dir').value)
        effort_topic   = str(self.get_parameter('joint_effort_topic').value)
        self.k_sync_pos       = float(self.get_parameter('k_sync_pos').value)
        self.k_sync_vel       = float(self.get_parameter('k_sync_vel').value)
        self.soft_reset_thr   = float(self.get_parameter('soft_reset_thr').value)
        self.hard_reset_thr   = float(self.get_parameter('hard_reset_thr').value)
        self.avoid_near_m     = float(self.get_parameter('avoid_near_m').value)
        self.soft_reset_alpha = float(self.get_parameter('soft_reset_alpha').value)
        self.k_null           = float(self.get_parameter('k_null').value)
        self.d_null           = float(self.get_parameter('d_null').value)
        self._lambda_sq_min   = float(self.get_parameter('lambda_sq_min').value)
        self._lambda_sq_max   = float(self.get_parameter('lambda_sq_max').value)
        self._manip_thr       = float(self.get_parameter('manip_thr').value)
        self.gov_on      = bool(self.get_parameter('governor_enabled').value)
        d_safe = float(_params['d_safe'])
        self.gov_d_full  = float(self.get_parameter('governor_r_full').value) * d_safe
        self.gov_d_stop  = float(self.get_parameter('governor_r_stop').value) * d_safe
        self.get_logger().info(
            f'governor: full speed above {self.gov_d_full:.3f} m, floor below '
            f'{self.gov_d_stop:.3f} m (x d_safe={d_safe} m)'
            f'{"" if self.gov_on else " -- DISABLED (governor_enabled false)"}')
        self.gov_s_min   = float(self.get_parameter('governor_sigma_min').value)
        self.gov_timeout = float(self.get_parameter('governor_timeout').value)
        self.cart_err_max = float(self.get_parameter('cart_err_max').value)
        self.rot_err_max  = float(self.get_parameter('rot_err_max').value)
        self.brake_gain   = float(self.get_parameter('brake_gain').value)
        self.js_timeout_s = float(self.get_parameter('joint_state_timeout_s').value)
        self.reference_only = bool(self.get_parameter('reference_only').value)
        self.preview_points = int(self.get_parameter('preview_points').value)
        self.preview_step_s = float(self.get_parameter('preview_step_s').value)
        # (d_obs_min, monotonic stamp) from cbf_status; +inf = nothing in range.
        self._cbf_dmin   = float('inf')
        self._cbf_stamp  = 0.0
        self._gov_sigma  = 1.0
        self._gov_slow_since = None
        # ISO monitor latch, and the edge detector for its two log lines.
        self._iso_stop   = False
        self._paused = False
        self._pause_scale = 1.0
        self._iso_was    = False
        self._diag_cart_err  = 0.0

        self.q_des_max_error  = float(self.get_parameter('q_des_max_error').value)
        self.dq_des_max       = float(self.get_parameter('dq_des_max').value)
        self._dq_filter_alpha = float(self.get_parameter('dq_filter_alpha').value)
        self.isolation_test   = bool(self.get_parameter('isolation_test').value)
        self.iso_amp          = float(self.get_parameter('isolation_amp').value)
        self.iso_seg_s        = float(self.get_parameter('isolation_seg_s').value)
        self.iso_freq_hz      = float(self.get_parameter('isolation_freq_hz').value)
        self.iso_kp           = float(self.get_parameter('isolation_kp').value)
        self.iso_kd           = float(self.get_parameter('isolation_kd').value)
        # reference_only: the MPC owns the arm, a joint-space return cannot be commanded from here
        self._rec_on = (bool(self.get_parameter('singularity_recovery_enabled').value)
                        and not self.reference_only)
        self._rec_kp = float(self.get_parameter('recovery_kp').value)
        self._rec_kd = float(self.get_parameter('recovery_kd').value)
        _g = lambda n: float(self.get_parameter(n).value)
        self._recovery = SingularityRecovery(
            sigma_thr=_g('recovery_sigma_thr'), progress_eps=_g('recovery_progress_eps'),
            err_thr=_g('recovery_err_thr'), stall_s=_g('recovery_stall_s'),
            vmax=_g('recovery_vmax'), amax=_g('recovery_amax'),
            t_min=_g('recovery_min_s'), settle_s=_g('recovery_settle_s'),
            cooldown_s=_g('recovery_cooldown_s'))
        self._dt       = 1.0 / self.rate_hz

        # Per-joint q̈ clamps from fr3_control.yaml joint_limits column [3].
        # Matches franka_description deceleration_limit: [6.0, 2.585, 3.5, 4.0, 17.0, 5.5, 17.0]
        self.qddot_max = np.array([_limits[j][3] for j in _jnames], dtype=np.float64)

        # ── Pinocchio ────────────────────────────────────────────────────
        self.get_logger().info('Generating URDF …')
        try:
            urdf_xml = generate_urdf_from_xacro()
        except Exception as exc:
            self.get_logger().error(f'URDF generation failed: {exc}')
            raise SystemExit(1) from exc

        self.pin_model, self.pin_data = load_pinocchio_model(urdf_xml)
        # Separate Data for the independent open-loop nominal channel so its
        # kinematics never clobber the measured-state pin_data (also used by
        # _compute_tau_des for M and nle).
        self.pin_data_nom = self.pin_model.createData()

        try:
            self.ee_frame_id = resolve_frame_id(self.pin_model, ee_frame_name)
        except RuntimeError as exc:
            self.get_logger().error(str(exc)); raise SystemExit(1) from exc

        self._use_plane_frame = (plane == 'front')
        self._plane_frame_id  = -1
        if self._use_plane_frame:
            try:
                self._plane_frame_id = resolve_frame_id(self.pin_model, plane_frame)
            except RuntimeError as exc:
                self.get_logger().error(str(exc)); raise SystemExit(1) from exc

        try:
            self._pin_joint_ids = resolve_arm_joint_ids(self.pin_model)
        except RuntimeError as exc:
            self.get_logger().error(str(exc)); raise SystemExit(1) from exc

        self._arm_v_ids = [self.pin_model.joints[p].idx_v for p in self._pin_joint_ids]

        # Geometric path selected by path_type: 'circle' and 'lissajous' have analytic derivatives (a_d never jumps);
        # 'pentagon' is corner-blended C¹ only (a_d steps at the junctions: jerky, legacy). The lead-in and the
        # composite path are built in _start_trajectory() once the EE position is known.
        center_arr = np.array(center_xyz, dtype=np.float64)
        center_arr[2] += float(self.get_parameter('z_offset').value)
        self._phase_name = 'CIRCLE' if path_type not in ('pentagon', 'lissajous') else path_type.upper()
        self.traj = None
        if path_type == 'pentagon':
            self.traj = PentagonTrajectory(
                center=center_arr, radius=radius,
                plane=plane, cycle_time=self.cycle_time, smoothness=smoothness,
            )
            self._cycle_path = PentagonPath(self.traj)
            self.get_logger().warn(
                "path_type='pentagon' is only C¹ (corner-blended): the "
                'feedforward acceleration steps at each corner → jerky motion. '
                "Use 'circle' or 'lissajous' for smooth tracking.")
        elif path_type == 'lissajous':
            self._cycle_path = LissajousPath(
                center=center_arr, A=lissajous_a, B=lissajous_b, plane=plane,
            )
        else:
            if path_type != 'circle':
                self.get_logger().warn(
                    f'Unknown path_type "{path_type}" → using circle')
            self._cycle_path = CircularPath(
                center=center_arr, radius=radius, plane=plane,
            )
        # Start point = curve entry P(0) (continuous approach→curve seam).
        self._start_xyz = self._cycle_path.position(0.0).copy()
        self.get_logger().info(
            f'{path_type}: centre [{vec_to_str(center_arr, ".3f")}] radius {radius:.3f} m, '
            f'plane {plane}, {self.cycle_time:.1f} s per loop')
        self._orient_profile = None
        self._R_start = np.eye(3)
        if str(self.get_parameter('orientation_mode').value).lower() == 'min_tilt':
            self._build_orientation_profile()

        # Phase variable + path/timing, assembled in _start_trajectory()
        self._path: Optional[CompositePath] = None
        self._timing = None
        self._approach_span = 0.0

        # ── Pre-allocated buffers ─────────────────────────────────────────
        nv = self.pin_model.nv
        self._q_neutral      = pin.neutral(self.pin_model)
        self._q_full         = pin.neutral(self.pin_model)
        self._qdot_full      = np.zeros(nv)
        self._J6n            = np.zeros((6, nv))
        self._dJ6n           = np.zeros((6, nv))
        self._J_arm          = np.zeros((6, NUM_JOINTS))
        self._dJ_arm         = np.zeros((6, NUM_JOINTS))
        self._J_rot_tmp      = np.zeros((3, NUM_JOINTS))
        self._p_ee           = np.zeros(3)
        self._R_des          = np.eye(3)
        self._R_err          = np.zeros((3, 3))
        self._e_rot          = np.zeros(3)
        self._e6             = np.zeros(6)
        self._edot6          = np.zeros(6)
        self._xddot6         = np.zeros(6)
        self._tmp3           = np.zeros(3)
        self._tmp6           = np.zeros(6)
        self._JJT            = np.zeros((6, 6))
        self._JJT_reg        = np.zeros((6, 6))
        self._J_pinv         = np.zeros((NUM_JOINTS, 6))
        self._q_ddot         = np.zeros(NUM_JOINTS)
        # Adaptive damped-LS state (limits come from the ROS params above).
        self._lambda_sq      = self._lambda_sq_min
        self._orient_ok      = False

        # ── Null-space posture control (Change 3) ─────────────────────────
        self._I7             = np.eye(NUM_JOINTS)   # (the name of the FR3's 7 joints)
        self._N              = np.zeros((NUM_JOINTS, NUM_JOINTS))   # I − J⁺J
        self._JpinvJ         = np.zeros((NUM_JOINTS, NUM_JOINTS))
        self._qddot_task     = np.zeros(NUM_JOINTS)   # task-space solution
        self._qddot_null     = np.zeros(NUM_JOINTS)   # raw secondary objective
        self._null_proj      = np.zeros(NUM_JOINTS)   # N·qddot_null (added term)
        self._q_home         = np.zeros(NUM_JOINTS)   # captured at start-up
        self._tmp7           = np.zeros(NUM_JOINTS)

        # ── Bounded-integrator / reference-limit scratch (Changes 1 & 6) ──
        self._sync_vel       = np.zeros(NUM_JOINTS)
        self._sync_pos       = np.zeros(NUM_JOINTS)
        self._q_lo           = np.zeros(NUM_JOINTS)
        self._q_hi           = np.zeros(NUM_JOINTS)

        # ── Saturation monitor + extended diagnostics (Changes 5 & 8) ─────
        self._sat_ratio            = np.zeros(NUM_JOINTS)
        self._diag_max_sat         = 0.0
        self._diag_num_sat         = 0
        self._diag_qddot_norm      = 0.0
        self._diag_qddot_task_norm = 0.0
        self._diag_qddot_null_norm = 0.0
        self._diag_sync_pos_norm   = 0.0
        self._diag_sync_vel_norm   = 0.0

        # Actual-dt tracking — compensates Python timer jitter in integration
        self._prev_tick_time = None

        # Isolation-test run clock (set on the first running tick) + done latch
        self._iso_t0   = None
        self._iso_done = False
        # Isolation scratch: PD-augmented command + joint-space tracking errors
        self._qddot_cmd = np.zeros(NUM_JOINTS)
        self._iso_e_q   = np.zeros(NUM_JOINTS)
        self._iso_e_dq  = np.zeros(NUM_JOINTS)

        # Joint-space integration buffers for q_d, dq_d
        self._q_d            = np.zeros(NUM_JOINTS)
        self._dq_d           = np.zeros(NUM_JOINTS)

        # Open-loop NOMINAL channel: the same task law on its own state and pin_data, a pure double integral that never
        # reads the robot: the trajectory the arm WOULD follow without CBF deviations. Seeded in _start_trajectory.
        self._q_nom          = np.zeros(NUM_JOINTS)
        self._dq_nom         = np.zeros(NUM_JOINTS)
        self._qddot_nom      = np.zeros(NUM_JOINTS)
        self._q_nom_full     = pin.neutral(self.pin_model)
        self._qdot_nom_full  = np.zeros(nv)
        self._J6n_nom        = np.zeros((6, nv))
        self._dJ6n_nom       = np.zeros((6, nv))
        self._Jn_arm         = np.zeros((6, NUM_JOINTS))
        self._dJn_arm        = np.zeros((6, NUM_JOINTS))
        self._Jn_rot_tmp     = np.zeros((3, NUM_JOINTS))
        self._p_ee_nom       = np.zeros(3)
        self._R_des_nom      = np.eye(3)
        self._R_err_nom      = np.zeros((3, 3))
        self._e_rot_nom      = np.zeros(3)
        self._en6            = np.zeros(6)
        self._edotn6         = np.zeros(6)
        self._xddotn6        = np.zeros(6)
        self._tmp3n          = np.zeros(3)
        self._tmp6n          = np.zeros(6)
        self._tmp7n          = np.zeros(NUM_JOINTS)
        self._JJTn           = np.zeros((6, 6))
        self._JJTn_reg       = np.zeros((6, 6))
        self._Jn_pinv        = np.zeros((NUM_JOINTS, 6))
        self._qddot_task_nom = np.zeros(NUM_JOINTS)
        self._qddot_null_nom = np.zeros(NUM_JOINTS)
        self._null_proj_nom  = np.zeros(NUM_JOINTS)
        self._Nn             = np.zeros((NUM_JOINTS, NUM_JOINTS))
        self._JpinvJn        = np.zeros((NUM_JOINTS, NUM_JOINTS))
        self._lambda_sq_nom  = self._lambda_sq_min
        self._orient_nom_ok  = False

        # Low-pass-filtered measured velocity (real signal, logging only)
        self._dq_filt        = np.zeros(NUM_JOINTS)

        # ── Logging buffers (pre-allocated → no per-tick allocation) ──────
        # tau_des = M(q)·q̈_des + nle(q, q̇).  computeAllTerms() already fills
        # pin_data.M (upper triangle only) and pin_data.nle each tick, so we
        # only need scratch space for the matrix-vector product.
        self._qddot_full_des = np.zeros(nv)          # full-model q̈ (arm rows set)
        self._tau_full       = np.zeros(nv)          # full-model torque scratch
        self._tau_des        = np.zeros(NUM_JOINTS)  # desired torque (arm joints)
        self._tau_meas       = np.zeros(NUM_JOINTS)  # measured torque (from effort)
        # CRBA stores only the upper triangle of M; cache the lower-triangle
        # indices once so we can mirror it to a full symmetric matrix in-place.
        self._M_tril         = np.tril_indices(nv, -1)
        self._eff_imap: Optional[List[int]] = None   # effort name→index map

        # Pre-built JointState setpoint message (avoids allocation per tick)
        self._sp_msg         = SensorJointState()
        self._sp_msg.name    = list(FR3_JOINT_NAMES)
        self._sp_msg.position = [0.0] * NUM_JOINTS
        self._sp_msg.velocity = [0.0] * NUM_JOINTS
        self._sp_msg.effort   = [0.0] * NUM_JOINTS

        # Output
        self._out_msg        = Float64MultiArray()
        self._out_msg.data   = [0.0] * NUM_JOINTS
        self._zero_msg       = Float64MultiArray()
        self._zero_msg.data  = [0.0] * NUM_JOINTS
        # braking q̈ = -brake_gain·(q̇ + ∫q̈ published since the last joint state)
        self._brake_out      = np.zeros(NUM_JOINTS)
        self._qdot_drift     = np.zeros(NUM_JOINTS)
        self._seen_js_ns     = -1
        self._last_phase     = None
        self._last_cycle     = -1

        # ── Joint state double buffer ─────────────────────────────────────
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

        # AUTO -> joint_states_fast, like cbf_safety_filter and qddot_to_torque (a slow republisher made the Cartesian PD
        # differentiate a staircase). depth=1: the callback only caches the latest sample.
        js_topic = js_topic_param
        if js_topic == AUTO_SENTINEL:
            js_topic = _topics.get('joint_states_fast')
            if not js_topic:
                ns = get_namespace_from_config()
                js_topic = f'/{ns}/joint_states' if ns else '/joint_states'

        js_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT,
                            history=HistoryPolicy.KEEP_LAST)
        self._js_sub = self.create_subscription(JointState, js_topic, self._js_cb, js_qos)
        self._cbf_sub = self.create_subscription(
            Float64MultiArray,
            str(self.get_parameter('cbf_status_topic').value),
            self._cbf_status_cb, 10)
        self._iso_sub = self.create_subscription(
            Float64MultiArray,
            str(self.get_parameter('iso_safety_topic').value),
            self._iso_safety_cb, 10)

        # Measured-effort subscription (configurable; used only for logging)
        self._eff_sub = self.create_subscription(
            JointState, effort_topic, self._effort_cb, 10)

        # ── Publisher / timer ─────────────────────────────────────────────
        self.pub      = self.create_publisher(Float64MultiArray, qddot_topic, 10)
        self._sp_pub  = self.create_publisher(SensorJointState,  q_des_topic,  10)
        # Depth 1 and preallocated messages: these are a DIAGNOSTIC stream on a
        # 100 Hz control tick. A viewer that falls behind must see the newest
        # point, never a backlog, and the tick must not pay for its slowness.
        self._eed_pub = self.create_publisher(PointStamped, ee_des_topic, 1)
        self._eea_pub = self.create_publisher(PointStamped, ee_act_topic, 1)
        self._eed_msg = PointStamped()
        self._eea_msg = PointStamped()
        self._eed_msg.header.frame_id = ee_frame
        self._eea_msg.header.frame_id = ee_frame
        if self._use_plane_frame and plane_frame != ee_frame:
            self.get_logger().warn(
                f'ee_track_frame={ee_frame!r} but the commander computes in '
                f'plane_frame={plane_frame!r} — the EE trace will be drawn in '
                f'the wrong frame. Set ee_track_frame to {plane_frame!r}.')
        # The task, as pick_place_qddot_commander publishes it (mpc_commander, human_logging)
        latched_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                                 durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(Bool, str(self.get_parameter('pause_topic').value), self._pause_cb, latched_qos)
        self._phase_pub = self.create_publisher(
            String, str(self.get_parameter('task_phase_topic').value), latched_qos)
        self._cycle_pub = self.create_publisher(
            UInt32, str(self.get_parameter('task_cycle_topic').value), latched_qos)
        self._ref_pub   = self.create_publisher(
            PoseStamped, str(self.get_parameter('task_reference_topic').value), 10)
        self._clock_pub = self.create_publisher(
            Float64MultiArray, str(self.get_parameter('task_clock_topic').value), 10)
        self._ref_msg   = PoseStamped()
        self._ref_msg.header.frame_id = 'fr3_link0'
        self._clock_msg = Float64MultiArray()
        self._clock_msg.data = [0.0, 0.0, 0.0]
        self._traj_pub = None
        if self.preview_points > 0:
            self._traj_pub = self.create_publisher(
                MultiDOFJointTrajectory, str(self.get_parameter('task_trajectory_topic').value), 1)
            self._traj_msg = make_ee_trajectory_msg(
                ee_frame_name, self.preview_points, self.preview_step_s)
        self._prev_p = np.zeros((max(self.preview_points, 1), 3))
        self._prev_v = np.zeros((max(self.preview_points, 1), 3))
        self._prev_a = np.zeros((max(self.preview_points, 1), 3))

        self.timer    = self.create_timer(self._dt, self._tick)
        self.t0    = self.get_clock().now()
        self._tlog = ThrottledLogger(self.get_logger())

        # High-rate CSV logger (opened once; closed on node destruction)
        self._log_file = None
        self._csv_writer = None
        if bool(self.get_parameter('csv_log').value):
            self._init_logger(effort_topic)

        self.get_logger().info(
            f'pentagon_qddot_commander (task:=circular, path {path_type})\n'
            f'  topic    : {qddot_topic}{"  (reference only: not published)" if self.reference_only else ""}\n'
            f'  js_topic : {js_topic}\n'
            f'  center   : {center_xyz}  r={radius} m  plane={plane}\n'
            f'  start_xyz: {self._start_xyz.tolist()}\n'
            f'  cycle_t  : {self.cycle_time} s  Kp={self.kp} Kd={self.kd}\n'
            f'  timing   : {self.timing_law_name}  approach_time={self.approach_time} s\n'
            f'  qddot_max: {self.qddot_max.tolist()} rad/s²  (per-joint)')

    # ── Joint state callback ──────────────────────────────────────────────

    def _js_cb(self, msg: JointState) -> None:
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

    # ── Measured effort callback (logging only) ───────────────────────────

    def _effort_cb(self, msg: JointState) -> None:
        """Cache measured joint torques (msg.effort) for the next log row."""
        if self._eff_imap is None:
            try:
                self._eff_imap = [msg.name.index(jn) for jn in FR3_JOINT_NAMES]
            except ValueError:
                return
        if len(msg.effort) <= max(self._eff_imap):
            return
        for k, i in enumerate(self._eff_imap):
            self._tau_meas[k] = msg.effort[i]

    # ── Stop ─────────────────────────────────────────────────────────────

    def request_stop(self, dur: float = 0.5):
        if self._stopping:
            return
        self._stopping = True
        self._stop_end = time.monotonic() + dur
        self.get_logger().info(f'Stopping: braking for {dur} s')

    def _publish_qddot(self, qddot, dt: float) -> None:
        """Publish q̈ unless reference_only, and keep track of what the controller integrates."""
        if self.reference_only:
            return
        for i in range(NUM_JOINTS):
            self._out_msg.data[i] = float(qddot[i])
        self.pub.publish(self._out_msg)
        self._qdot_drift += np.asarray(qddot) * dt

    def _publish_brake(self, js: dict, dt: float) -> None:
        """q̈ = -brake_gain·q̇, uniformly scaled into the q̈ limits (as pick_place). q̈ = 0 holds the velocity (the arm
        coasts); q̇ = the last measured velocity plus every q̈ published since.
        """
        np.add(js['qdot'], self._qdot_drift, out=self._brake_out)
        self._brake_out *= -self.brake_gain
        peak = float(np.max(np.abs(self._brake_out) / self.qddot_max))
        if peak > 1.0:
            self._brake_out /= peak
        self._publish_qddot(self._brake_out, dt)

    def _publish_task(self, s: float, s_dot: float, p_d, ee_err: float) -> None:
        """Phase / cycle (on change), reference, clock [s, rate, e] and preview."""
        approach = s < self._approach_span
        phase = 'APPROACH' if approach else self._phase_name
        cycle = 0 if approach else int(math.floor(s - self._approach_span))
        if phase != self._last_phase:
            self._last_phase = phase
            self._phase_pub.publish(String(data=phase))
        if cycle != self._last_cycle:
            self._last_cycle = cycle
            self._cycle_pub.publish(UInt32(data=max(cycle, 0)))
        stamp = self.get_clock().now().to_msg()
        self._ref_msg.header.stamp = stamp
        self._ref_msg.pose.position.x = float(p_d[0])
        self._ref_msg.pose.position.y = float(p_d[1])
        self._ref_msg.pose.position.z = float(p_d[2])
        if self._orient_profile is not None:
            qr = pin.Quaternion(self._R_des)
            o = self._ref_msg.pose.orientation
            o.x, o.y, o.z, o.w = float(qr.x), float(qr.y), float(qr.z), float(qr.w)
        self._ref_pub.publish(self._ref_msg)
        # data[1]: the rate relative to the nominal one (1 = 1/cycle_time), as pick_place's s_dot
        self._clock_msg.data[0] = float(s)
        self._clock_msg.data[1] = float(s_dot * self.cycle_time)
        self._clock_msg.data[2] = float(ee_err)
        self._clock_pub.publish(self._clock_msg)
        if self._traj_pub is not None:
            # The path every preview_step_s from now at the current phase rate (s_ddot = 0)
            for j in range(self.preview_points):
                s_j = s + j * self.preview_step_s * s_dot
                self._prev_p[j] = self._path.position(s_j)
                self._prev_v[j] = self._path.velocity(s_j, s_dot)
                self._prev_a[j] = self._path.acceleration(s_j, s_dot, 0.0)
            fill_ee_trajectory_msg(self._traj_msg, stamp, self._prev_p, self._prev_v, self._prev_a)
            if self._orient_profile is not None:
                # min_tilt: the orientation of every preview point (the MPC slerps between them)
                for j, point in enumerate(self._traj_msg.points[:self.preview_points]):
                    s_j = s + j * self.preview_step_s * s_dot
                    qj = pin.Quaternion(self._orientation_reference(s_j, s_dot, 0.0)[0])
                    r = point.transforms[0].rotation
                    r.x, r.y, r.z, r.w = float(qj.x), float(qj.y), float(qj.z), float(qj.w)
            self._traj_pub.publish(self._traj_msg)

    def _set_reference_orientation(self, R) -> None:
        """The held orientation in the reference and in every preview point."""
        q_ref = pin.Quaternion(np.asarray(R))
        quat = (float(q_ref.x), float(q_ref.y), float(q_ref.z), float(q_ref.w))
        o = self._ref_msg.pose.orientation
        o.x, o.y, o.z, o.w = quat
        if self._traj_pub is not None:
            for point in self._traj_msg.points:
                r = point.transforms[0].rotation
                r.x, r.y, r.z, r.w = quat

    # ── Main tick ────────────────────────────────────────────────────────

    def _cbf_status_cb(self, msg) -> None:
        """cbf_status -> nearest obstacle distance for the phase governor: data[4], the closest OBSTACLE surface gap [m]
        (+inf when nothing is in range). Fewer elements = no information: the governor stays open.
        """
        if len(msg.data) >= 5:
            self._cbf_dmin  = float(msg.data[4])
            self._cbf_stamp = time.monotonic()

    def _iso_safety_cb(self, msg) -> None:
        """iso_safety data[0], the SSM monitor's stop latch. Absent topic = False (the commander does not fail closed;
        cbf_safety_filter, which owns the command, does).
        """
        if len(msg.data) >= 1:
            self._iso_stop = float(msg.data[0]) >= 1.0

    def _governor_sigma(self, now_mono: float) -> float:
        """Phase-rate scale in [sigma_min, 1]: 1 above ``governor_r_full * d_safe``, down to ``governor_sigma_min`` at
        ``governor_r_stop * d_safe``. Driven by DISTANCE, never by tracking error (an error-driven governor has a stable
        fixed point at zero motion). The floor is non-zero so a fixed obstacle on the path is walked past, not
        deadlocked against. *now_mono* is a time.monotonic() reading (the clock _cbf_status_cb stamps with).
        """
        if not self.gov_on:
            return 1.0
        if self._cbf_stamp == 0.0 or (now_mono - self._cbf_stamp) > self.gov_timeout:
            return 1.0
        d = self._cbf_dmin
        if not math.isfinite(d) or d >= self.gov_d_full:
            return 1.0
        if d <= self.gov_d_stop:
            return self.gov_s_min
        f = (d - self.gov_d_stop) / max(self.gov_d_full - self.gov_d_stop, 1e-9)
        return self.gov_s_min + (1.0 - self.gov_s_min) * f

    def _tick(self):
        now_stamp = self.get_clock().now()
        with self._js_lock:
            js_now = self._js_read
        if self._js_stamp.nanoseconds != self._seen_js_ns:
            # A new measurement already contains every q̈ published before it
            self._seen_js_ns = self._js_stamp.nanoseconds
            self._qdot_drift[:] = 0.0
        if self._stopping:
            self._publish_brake(js_now, self._dt)
            if time.monotonic() >= self._stop_end:
                self.timer.cancel()
                self.done = True
            return

        t = (now_stamp - self.t0).nanoseconds * 1e-9

        # Measure actual elapsed time to compensate Python timer jitter.
        # Clamped to [0.5×dt, 2×dt] to avoid integration explosions on startup
        # or after a long pause.
        if self._prev_tick_time is not None:
            actual_dt = float((now_stamp - self._prev_tick_time).nanoseconds * 1e-9)
            actual_dt = float(np.clip(actual_dt, self._dt * 0.5, self._dt * 2.0))
        else:
            actual_dt = self._dt
        self._prev_tick_time = now_stamp

        # Warm-up: publish zeros until a valid joint state arrives, then build
        # the phase-driven path/timing rooted at the current EE position.
        if not self._running:
            self._publish_brake(js_now, actual_dt)
            if t >= self.warmup_s:
                with self._js_lock:
                    js = self._js_read
                if js['valid']:
                    self._start_trajectory(js)
            if self._tlog.due(t):
                self._tlog.info(f'[WARMUP {t:.1f}/{self.warmup_s}s]')
            return

        # Read joint state
        with self._js_lock:
            js = self._js_read
        if not js['valid']:
            self._publish_brake(js, actual_dt)
            return
        age = (self.get_clock().now() - self._js_stamp).nanoseconds * 1e-9
        if age > self.js_timeout_s:
            self._publish_brake(js, actual_dt)
            if self._tlog.due(t):
                self.get_logger().warn(f'JS stale {age:.3f}s')
            return

        # Pinocchio kinematics
        np.copyto(self._q_full, js['q_full'])
        self._qdot_full[:] = 0.0
        for k, vid in enumerate(self._arm_v_ids):
            self._qdot_full[vid] = js['qdot'][k]
        qdot = js['qdot']

        # First-order low-pass of the measured velocity (real signal, logged
        # alongside the raw dq).  alpha∈(0,1]; smaller = smoother / more lag.
        self._dq_filt += self._dq_filter_alpha * (qdot - self._dq_filt)

        pin.computeAllTerms(self.pin_model, self.pin_data,
                            self._q_full, self._qdot_full)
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
        R_cur = np.asarray(oMee.rotation)

        if self._use_plane_frame:
            p_raw, _ = transform_ee_to_frame(
                self.pin_model, self.pin_data, self._plane_frame_id, oMee,
                self._J6n[:, self._arm_v_ids])
            np.copyto(self._p_ee, p_raw)
            R_ref = np.asarray(self.pin_data.oMf[self._plane_frame_id].rotation)
            np.dot(R_ref.T, self._J_arm[:3, :], out=self._J_rot_tmp)
            self._J_arm[:3, :] = self._J_rot_tmp
            np.dot(R_ref.T, self._dJ_arm[:3, :], out=self._J_rot_tmp)
            self._dJ_arm[:3, :] = self._J_rot_tmp
        else:
            np.copyto(self._p_ee, oMee.translation)

        # Orientation: capture once, hold throughout
        if not self._orient_ok:
            np.copyto(self._R_des, R_cur)
            self._orient_ok = True
        # Orientation error = so3_log(R_des @ R_cur.T), in WORLD (as J_arm[3:] in LOCAL_WORLD_ALIGNED) with the
        # sign "des − cur" (as the position error p_d − p_ee), computed as −R_des @ so3_log(R_des.T @ R_cur).
        # so3_log does not degenerate for large misalignments; ½·vee(R_err−R_errᵀ) has a non-monotonic
        # sin(angle) norm that inverts the PD gradient beyond 90°.
        np.dot(self._R_des.T, R_cur, out=self._R_err)
        np.dot(self._R_des, so3_log(self._R_err), out=self._e_rot)
        np.negative(self._e_rot, out=self._e_rot)
        # Clamp, as pick_place (rot_err_max): a tilt is pulled back as if at most that
        rot = float(np.linalg.norm(self._e_rot))
        if self.rot_err_max > 0.0 and rot > self.rot_err_max:
            self._e_rot *= self.rot_err_max / rot

        # Joint isolation test (diagnostic): bypass the Cartesian task; the CSV still gets the measured q/dq and tau_des.
        if self.isolation_test:
            self._tick_isolation(t, js, qdot)
            return

        # Timing law + path. The phase governor advances the phase by a SCALED dt, so the reference slows near an
        # obstacle instead of running away from an arm the CBF holds back (scaling dt keeps the soft start consistent).
        self._gov_sigma = self._governor_sigma(time.monotonic())
        # Operator pause: the phase rate ramps to 0 / back to 1 over pause_ramp_s, on top of the governor
        ramp = actual_dt / max(float(self.get_parameter('pause_ramp_s').value), 1e-3)
        self._pause_scale = float(np.clip(self._pause_scale + (-ramp if self._paused else ramp), 0.0, 1.0))
        self._gov_sigma *= self._pause_scale
        if self._rec_on and not self._iso_stop and self._tick_recovery(t, js, qdot):
            return
        if self._iso_stop:
            # Hard zero, below the governor floor: after an ISO stop creeping is exactly what must not happen.
            self._gov_sigma = 0.0
            if not self._iso_was:
                self._iso_was = True
                self.get_logger().error(
                    'ISO SSM stop latched → q̈_nom = 0, phase HELD. Clear it '
                    'with /NS_1/safety_reset once the condition is gone; the '
                    'reference resumes through the soft-reset blend, so it '
                    'does not step.')
            self._publish_brake(js, actual_dt)
            return
        if self._iso_was:
            self._iso_was = False
            self.get_logger().warn(
                'ISO SSM stop cleared → phase resumed (the soft-reset blend '
                'pulls the reference back toward the measured state over '
                f'alpha={self.soft_reset_alpha}, so the command does not step)')
        if self._gov_sigma < 0.999:
            if self._gov_slow_since is None:
                self._gov_slow_since = t
            elif (t - self._gov_slow_since) > 3.0 and self._tlog.due(t):
                self.get_logger().warn(
                    f'phase governor throttling for {t - self._gov_slow_since:.1f} s '
                    f'(sigma={self._gov_sigma:.2f}, obstacle at '
                    f'{self._cbf_dmin:.3f} m) — path may be blocked')
        else:
            self._gov_slow_since = None
        s, s_dot, s_ddot = self._timing.step(actual_dt * self._gov_sigma)
        p_d = self._path.position(s)
        v_d = self._path.velocity(s, s_dot)
        a_d = self._path.acceleration(s, s_dot, s_ddot)
        w_d = a_w = None
        if self._orient_profile is not None:
            # min_tilt: the orientation reference moves with the phase (error recomputed on it)
            R_d, w_d, a_w = self._orientation_reference(s, s_dot, s_ddot)
            np.copyto(self._R_des, R_d)
            np.dot(self._R_des.T, oMee.rotation, out=self._R_err)
            np.dot(self._R_des, so3_log(self._R_err), out=self._e_rot)
            np.negative(self._e_rot, out=self._e_rot)
            rot = float(np.linalg.norm(self._e_rot))
            if self.rot_err_max > 0.0 and rot > self.rot_err_max:
                self._e_rot *= self.rot_err_max / rot

        # 6D error
        np.subtract(p_d, self._p_ee, out=self._tmp3)
        # Direction-preserving saturation of e: the return pull is at most Kp * cart_err_max whatever the deviation.
        self._diag_cart_err = float(np.linalg.norm(self._tmp3))
        if self.cart_err_max > 0.0 and self._diag_cart_err > self.cart_err_max:
            self._tmp3 *= (self.cart_err_max / self._diag_cart_err)
        self._e6[:3] = self._tmp3
        self._e6[3:] = self._e_rot

        # 6D velocity error: [v_d - J_lin·qdot ; -J_ang·qdot]
        np.dot(self._J_arm, qdot, out=self._edot6)
        np.subtract(v_d, self._edot6[:3], out=self._edot6[:3])
        np.negative(self._edot6[3:], out=self._edot6[3:])
        if w_d is not None:
            self._edot6[3:] += w_d

        # Task-space acceleration: xddot6 = a_d + Kp*e + Kd*edot
        self._xddot6[:3] = a_d
        np.multiply(self.kp,     self._e6[:3],    out=self._tmp3)
        self._xddot6[:3] += self._tmp3
        np.multiply(self.kd,     self._edot6[:3], out=self._tmp3)
        self._xddot6[:3] += self._tmp3
        np.multiply(self.kp_rot, self._e6[3:],    out=self._xddot6[3:])
        np.multiply(self.kd_rot, self._edot6[3:], out=self._tmp3)
        self._xddot6[3:] += self._tmp3
        if a_w is not None:
            self._xddot6[3:] += a_w

        # Adaptive damped LS with a continuous, non-zero floor (Change 4).
        #   λ² = λ_min + (λ_max − λ_min)·f(w),  f(w)=(1−w/w₀)² for w<w₀ else 0
        # Continuous at w=w₀ (f→0) and never below λ_min, so the pseudo-inverse
        # is always regularised — no near-undamped 1e-6 regime.
        np.dot(self._J_arm, self._J_arm.T, out=self._JJT)
        w = math.sqrt(max(0.0, float(np.linalg.det(self._JJT))))
        if w < self._manip_thr:
            f_w = (1.0 - w / self._manip_thr) ** 2
        else:
            f_w = 0.0
        self._lambda_sq = (self._lambda_sq_min
                           + (self._lambda_sq_max - self._lambda_sq_min) * f_w)
        np.copyto(self._JJT_reg, self._JJT)
        for i in range(6):
            self._JJT_reg[i, i] += self._lambda_sq

        # J⁺ = Jᵀ(JJᵀ+λ²I)⁻¹.  Avoid an explicit inverse (Change 7): A is SPD,
        # so solve A·X = J for X = A⁻¹J, then J⁺ = (A⁻¹J)ᵀ (A⁻¹ symmetric).
        self._J_pinv[:] = np.linalg.solve(self._JJT_reg, self._J_arm).T

        # Task-space solution: qddot_task = J⁺(ẍ_d − J̇·q̇)   (7,)
        np.dot(self._dJ_arm, qdot, out=self._tmp6)
        np.subtract(self._xddot6, self._tmp6, out=self._xddot6)
        np.dot(self._J_pinv, self._xddot6, out=self._qddot_task)

        # Null-space posture control (Change 3): N = I − J⁺J  (7×7).
        #   qddot_null = −k_null·(q − q_home) − d_null·q̇
        # Projected by N so it leaves the task acceleration untouched while
        # damping redundant internal motion (reduces wrist loading / drift).
        np.dot(self._J_pinv, self._J_arm, out=self._JpinvJ)     # (n×6)(6×n)=n×n
        np.subtract(self._I7, self._JpinvJ, out=self._N)
        np.subtract(js['q'], self._q_home, out=self._qddot_null)
        self._qddot_null *= -self.k_null
        np.multiply(self.d_null, qdot, out=self._tmp7)
        self._qddot_null -= self._tmp7
        np.dot(self._N, self._qddot_null, out=self._null_proj)

        # Total command: task + projected null-space term
        np.add(self._qddot_task, self._null_proj, out=self._q_ddot)
        self._diag_qddot_task_norm = float(np.linalg.norm(self._qddot_task))
        self._diag_qddot_null_norm = float(np.linalg.norm(self._null_proj))

        # Saturation monitor (Change 5): per-joint ratio BEFORE clipping.
        np.abs(self._q_ddot, out=self._sat_ratio)
        self._sat_ratio /= self.qddot_max
        self._diag_max_sat = float(self._sat_ratio.max())
        self._diag_num_sat = int(np.count_nonzero(self._sat_ratio > 0.95))

        # Safety clamp
        np.clip(self._q_ddot, -self.qddot_max, self.qddot_max, out=self._q_ddot)
        self._diag_qddot_norm = float(np.linalg.norm(self._q_ddot))

        # Bounded reference integration: couple the reference to the measured state so it stays physical:
        #   dq_d += qddot·dt + k_sync_vel·(q̇ − dq_d)·dt
        #   q_d  += dq_d·dt  + k_sync_pos·(q  − q_d )·dt
        self._dq_d += self._q_ddot * actual_dt
        np.subtract(qdot, self._dq_d, out=self._sync_vel)
        self._sync_vel *= (self.k_sync_vel * actual_dt)
        self._dq_d += self._sync_vel
        # Reference velocity clamp (Change 6)
        np.clip(self._dq_d, -self.dq_des_max, self.dq_des_max, out=self._dq_d)

        self._q_d += self._dq_d * actual_dt
        np.subtract(js['q'], self._q_d, out=self._sync_pos)
        self._sync_pos *= (self.k_sync_pos * actual_dt)
        self._q_d += self._sync_pos
        # Reference position clamp around the measured config (Change 6)
        np.subtract(js['q'], self.q_des_max_error, out=self._q_lo)
        np.add(js['q'],      self.q_des_max_error, out=self._q_hi)
        np.clip(self._q_d, self._q_lo, self._q_hi, out=self._q_d)

        self._diag_sync_vel_norm = float(np.linalg.norm(self._sync_vel))
        self._diag_sync_pos_norm = float(np.linalg.norm(self._sync_pos))

        # Two-level anti-windup on the Cartesian error (hard_reset_thr > soft_reset_thr: snap on large error, blend on
        # small), on the TRUE (uncapped) error: it keeps the internal reference physical.
        ee_err = self._diag_cart_err
        # Near an obstacle a large error is EXPECTED: blend instead of snapping (a snap every tick threw away the path
        # progress and made the commander fight itself; q_d / dq_d are bounded by the clamps above anyway).
        # reference_only (commander:=mpc): no anti-windup (q_d / dq_d command nothing, and without a CBF no distance
        # reaches this node, so every MPC dodge read as a windup).
        near = (math.isfinite(self._cbf_dmin)
                and self._cbf_dmin < self.avoid_near_m)
        if self.reference_only:
            pass
        elif ee_err > self.hard_reset_thr and not near:
            np.copyto(self._q_d,  js['q'])          # full synchronisation
            np.copyto(self._dq_d, qdot)
            if self._tlog.due(t):
                self.get_logger().warn(
                    f'HARD reset: EE error {ee_err:.3f} m > '
                    f'{self.hard_reset_thr} m with no obstacle nearby')
        elif ee_err > self.soft_reset_thr:
            a = self.soft_reset_alpha               # blend toward measured state
            self._q_d  *= a; self._q_d  += (1.0 - a) * js['q']
            self._dq_d *= a; self._dq_d += (1.0 - a) * qdot
            if self._tlog.due(t):
                if near and ee_err > self.hard_reset_thr:
                    self.get_logger().info(
                        f'reference blending: EE error {ee_err:.3f} m while '
                        f'avoiding an obstacle at {self._cbf_dmin:.3f} m '
                        f'(expected — the CBF is steering; α={a}, the reference '
                        f'is pulled toward the measured state, not discarded)')
                else:
                    self.get_logger().info(
                        f'soft reset: EE error {ee_err:.3f} m > '
                        f'{self.soft_reset_thr} m (blend α={a})')

        # ── Publish Float64MultiArray (legacy / CBF filter path) ─────────────
        self._publish_qddot(self._q_ddot, actual_dt)

        # ── Publish JointState setpoint (new C++ interface) ──────────────────
        if not self.reference_only:
            self._sp_msg.header.stamp = self.get_clock().now().to_msg()
            for i in range(NUM_JOINTS):
                self._sp_msg.position[i] = float(self._q_d[i])
                self._sp_msg.velocity[i] = float(self._dq_d[i])
                self._sp_msg.effort[i]   = float(self._q_ddot[i])
            self._sp_pub.publish(self._sp_msg)

        # ── The task for mpc_commander / human_logging ───────────────────────
        self._publish_task(s, s_dot, p_d, ee_err)

        # ── Publish the EE trace (desired vs measured) ───────────────────────
        self._publish_ee_trace(p_d)

        # ── Independent open-loop nominal integration (ideal; ignores robot) ──
        self._step_nominal(p_d, v_d, a_d, actual_dt)

        # ── High-rate CSV log (one row per tick; no-op if logger disabled) ───
        if self._csv_writer is not None:
            self._compute_tau_des()                 # fills self._tau_des
            self._log_data(t, js['q'], qdot, p_d, v_d, a_d,
                           s, s_dot, s_ddot, w, ee_err)

        if self._tlog.due(t):
            en = float(np.linalg.norm(self._e6[:3]))
            qn = float(np.linalg.norm(self._q_ddot))
            seg = 'APPROACH' if s < self._approach_span else 'TRACK'
            self._tlog.info(
                f'[{seg} s={s:.3f} t={t:.1f}s] '
                f'p=[{vec_to_str(self._p_ee)}] p_d=[{vec_to_str(p_d)}] '
                f'|e|={en:.4f} m  |qddot|={qn:.3f} rad/s²\n'
                f'        |null|={self._diag_qddot_null_norm:.3f} '
                f'max_sat={self._diag_max_sat:.2f} nsat={self._diag_num_sat} '
                f'sync_p={self._diag_sync_pos_norm:.4f} '
                f'sync_v={self._diag_sync_vel_norm:.4f} λ²={self._lambda_sq:.2e}')

    # ── Singularity recovery ────────────────────────────────────────────────

    def _tick_recovery(self, t: float, js: dict, qdot: np.ndarray) -> bool:
        """Run the stuck detector; while it owns the arm publish the joint-space return to ``_q_home`` and return True.
        σ_min of the plain task Jacobian, the true Cartesian error of the previous tick; command
        q̈ = q̈_ff + Kp·(q_d − q) + Kd·(q̇_d − q̇), clamped to ±qddot_max.
        """
        rec = self._recovery
        sigma_min = float(np.linalg.svd(self._J_arm, compute_uv=False)[-1])
        ref = rec.update(t, js['q'], qdot, self._q_home, sigma_min,
                         self._diag_cart_err)
        ev = rec.pop_event()
        if ev == 'started':
            self.get_logger().warn(
                f'SINGULARITY RECOVERY #{rec.n_recoveries}: σ_min={sigma_min:.3f}, '
                f'error {self._diag_cart_err:.3f} m not improving → joint-space '
                f'return to q_home in {rec.duration:.1f} s')
        elif ev == 'arrived':
            self.get_logger().info('SINGULARITY RECOVERY: at q_home, settling')
        elif ev == 'resumed':
            self.get_logger().info(
                'SINGULARITY RECOVERY: done — restarting the task from home')
            self._start_trajectory(js, capture_home=False)
            return False
        if ref is None:
            return False

        q_d, dq_d, ddq_d = ref
        np.copyto(self._q_d, q_d)
        np.copyto(self._dq_d, dq_d)
        np.copyto(self._qddot_cmd, ddq_d)
        self._qddot_cmd += self._rec_kp * (q_d - js['q'])
        self._qddot_cmd += self._rec_kd * (dq_d - qdot)
        np.clip(self._qddot_cmd, -self.qddot_max, self.qddot_max,
                out=self._qddot_cmd)
        np.copyto(self._q_ddot, self._qddot_cmd)
        # Keep the open-loop nominal channel on the same reference so the
        # nominal-vs-real log does not read the recovery as a CBF deviation.
        np.copyto(self._q_nom, q_d)
        np.copyto(self._dq_nom, dq_d)

        self._publish_qddot(self._q_ddot, self._dt)
        self._sp_msg.header.stamp = self.get_clock().now().to_msg()
        for i in range(NUM_JOINTS):
            self._sp_msg.position[i] = float(q_d[i])
            self._sp_msg.velocity[i] = float(dq_d[i])
            self._sp_msg.effort[i]   = float(self._q_ddot[i])
        self._sp_pub.publish(self._sp_msg)

        # Cartesian columns are meaningless here (see _tick_isolation).
        self._e6[:] = 0.0
        if self._csv_writer is not None:
            zero3 = (0.0, 0.0, 0.0)
            self._compute_tau_des()
            self._log_data(t, js['q'], qdot, self._p_ee, zero3, zero3,
                           0.0, 0.0, 0.0, 0.0, 0.0)
        if self._tlog.due(t):
            self._tlog.info(
                f'[RECOVERY {rec.state} t={t:.1f}s] σ_min={sigma_min:.3f} '
                f'|q−q_home|={float(np.linalg.norm(js["q"] - self._q_home)):.3f} rad')
        return True

    # ── Sequential Joint Isolation Test (TEMPORARY diagnostic) ──────────────

    def _tick_isolation(self, t: float, js: dict, qdot: np.ndarray) -> None:
        """Drive one joint at a time with a raised-cosine bump (segment ⌊(t − t0) / iso_seg_s⌋ = active joint):

            q = q_home + 0.5·A·(1 − cos ωτ),  q̇ = 0.5·A·ω·sin ωτ,  q̈ = 0.5·A·ω²·cos ωτ,  ω = 2π·iso_freq_hz

        (q̇ = 0 at every window edge). The other joints hold q_home. Reference and nominal channel carry the profile
        exactly; the command adds a joint PD, q̈_cmd = q̈_ff + Kp·(q_d − q) + Kd·(dq_d − dq). The logged q/dq are the
        measured ones.
        """
        if self._iso_t0 is None:
            self._iso_t0 = t
        tau = t - self._iso_t0
        seg = int(tau // self.iso_seg_s)

        # Default for ALL joints: hold the captured home posture, zero motion.
        np.copyto(self._q_d, self._q_home)
        self._dq_d[:]      = 0.0
        self._qddot_nom[:] = 0.0            # feedforward q̈ profile (= q̈_des)

        if 0 <= seg < NUM_JOINTS:
            local_t = tau - seg * self.iso_seg_s
            w = 2.0 * math.pi * self.iso_freq_hz
            A = self.iso_amp
            c = math.cos(w * local_t)
            s = math.sin(w * local_t)
            # Only the active joint index `seg` is perturbed (raised-cosine bump).
            self._q_d[seg]      = self._q_home[seg] + 0.5 * A * (1.0 - c)
            self._dq_d[seg]     = 0.5 * A * w * s
            self._qddot_nom[seg] = 0.5 * A * w * w * c
            active = seg + 1                       # human-readable joint number
        else:
            active, local_t = -1, 0.0              # sequence finished
            if not self._iso_done:
                self._iso_done = True
                self.get_logger().info(
                    'Isolation sequence complete (joints 1-7 probed) — stopping.')
                self.request_stop()

        # Nominal (ideal) channel mirrors the profile EXACTLY — pure feedforward,
        # no PD term, no measured-state coupling (q̈_nom already set above).
        np.copyto(self._q_nom,  self._q_d)
        np.copyto(self._dq_nom, self._dq_d)

        # Published command = feedforward q̈ + joint-space PD (beats wrist
        # friction):  q̈_cmd = q̈_ff + Kp·(q_d − q_meas) + Kd·(dq_d − dq_meas).
        np.subtract(self._q_d,  js['q'], out=self._iso_e_q)
        np.subtract(self._dq_d, qdot,    out=self._iso_e_dq)
        np.copyto(self._qddot_cmd, self._qddot_nom)
        self._qddot_cmd += self.iso_kp * self._iso_e_q
        self._qddot_cmd += self.iso_kd * self._iso_e_dq
        # Same per-joint q̈ safety clamp as the normal command path.
        np.clip(self._qddot_cmd, -self.qddot_max, self.qddot_max,
                out=self._qddot_cmd)
        # q_ddot is the buffer the publish/log/tau_des path reads.
        np.copyto(self._q_ddot, self._qddot_cmd)

        # ── Publish: Float64MultiArray (qddot) + JointState setpoint ─────────
        self._publish_qddot(self._q_ddot, self._dt)

        self._sp_msg.header.stamp = self.get_clock().now().to_msg()
        for i in range(NUM_JOINTS):
            self._sp_msg.position[i] = float(self._q_d[i])
            self._sp_msg.velocity[i] = float(self._dq_d[i])
            self._sp_msg.effort[i]   = float(self._q_ddot[i])
        self._sp_pub.publish(self._sp_msg)

        # ── CSV log: real q/dq are genuine encoder feedback (js), not ∫ ──────
        # Cartesian columns are not meaningful here; report desired EE = measured
        # EE so the error columns read ~0 and never mask the joint comparison.
        self._e6[:] = 0.0
        zero3 = (0.0, 0.0, 0.0)
        if self._csv_writer is not None:
            self._compute_tau_des()                # fills self._tau_des
            self._log_data(t, js['q'], qdot, self._p_ee, zero3, zero3,
                           tau, 0.0, 0.0, 0.0, 0.0)

        if self._tlog.due(t):
            if active > 0:
                j = active - 1
                self._tlog.info(
                    f'[ISOLATION joint{active} t={t:.1f}s τ={local_t:.2f}s] '
                    f'q_des={self._q_d[j]:+.4f} q_meas={js["q"][j]:+.4f} '
                    f'dq_des={self._dq_d[j]:+.4f} dq_meas={qdot[j]:+.4f}')
            else:
                self._tlog.info(f'[ISOLATION complete t={t:.1f}s — holding home]')

    # ── Trajectory start-up (replaces the APPROACH/TRACK state machine) ─────

    def _current_ee_position(self, js: dict) -> np.ndarray:
        """FK of the measured joint state → EE position in the control frame."""
        np.copyto(self._q_full, js['q_full'])
        pin.forwardKinematics(self.pin_model, self.pin_data, self._q_full)
        pin.updateFramePlacements(self.pin_model, self.pin_data)
        oMee = self.pin_data.oMf[self.ee_frame_id]
        if self._use_plane_frame:
            p_raw, _ = transform_ee_to_frame(
                self.pin_model, self.pin_data, self._plane_frame_id, oMee,
                np.zeros((6, NUM_JOINTS)))
            return np.asarray(p_raw).copy()
        return np.asarray(oMee.translation).copy()

    def _build_timing_law(self):
        """Construct the selected timing law.  Steady phase rate = 1/cycle_time
        so a completed soft-start reproduces the original constant-speed pentagon."""
        rate = 1.0 / self.cycle_time
        name = self.timing_law_name
        if name == 'exponential':
            self.get_logger().warn(
                'timing_law=exponential is a one-shot ease (settles at the '
                'pentagon start and does NOT cycle continuously). '
                'Use linear/trapezoidal for cyclic tracking.')
            k = 1.0 / max(1e-3, self.approach_time)
            return ExponentialTimingLaw(k=k, s_target=self._approach_span)
        if name == 'trapezoidal':
            accel = rate / max(1e-3, self.approach_time)   # reach cruise in ~approach_time
            return TrapezoidalTimingLaw(rate=rate, accel=accel)
        if name != 'linear':
            self.get_logger().warn(f'Unknown timing_law "{name}" → using linear')
        return LinearTimingLaw(rate=rate, soft_start_s=self.approach_time)

    def _step_nominal(self, p_d, v_d, a_d, dt) -> None:
        """Integrate the open-loop *nominal* trajectory: the task law on its own state and pin_data, a pure double
        integral (no sync, clamp or reset), with the same per-joint q̈ saturation as the command.
        """
        model, data = self.pin_model, self.pin_data_nom

        # Full-model configuration / velocity from the nominal arm state.
        np.copyto(self._q_nom_full, self._q_neutral)
        self._qdot_nom_full[:] = 0.0
        for k, pid in enumerate(self._pin_joint_ids):
            self._q_nom_full[model.joints[pid].idx_q] = self._q_nom[k]
        for k, vid in enumerate(self._arm_v_ids):
            self._qdot_nom_full[vid] = self._dq_nom[k]

        pin.computeAllTerms(model, data, self._q_nom_full, self._qdot_nom_full)
        pin.updateFramePlacements(model, data)

        self._J6n_nom[:] = pin.getFrameJacobian(
            model, data, self.ee_frame_id, pin.ReferenceFrame.LOCAL_WORLD_ALIGNED)
        self._dJ6n_nom[:] = classical_jdot(self._J6n_nom, pin.getFrameJacobianTimeVariation(
            model, data, self.ee_frame_id, pin.ReferenceFrame.LOCAL_WORLD_ALIGNED), self._qdot_nom_full)
        for i, vid in enumerate(self._arm_v_ids):
            self._Jn_arm[:, i]  = self._J6n_nom[:, vid]
            self._dJn_arm[:, i] = self._dJ6n_nom[:, vid]

        oMee  = data.oMf[self.ee_frame_id]
        R_cur = np.asarray(oMee.rotation)

        if self._use_plane_frame:
            p_raw, _ = transform_ee_to_frame(
                model, data, self._plane_frame_id, oMee,
                self._J6n_nom[:, self._arm_v_ids])
            np.copyto(self._p_ee_nom, p_raw)
            R_ref = np.asarray(data.oMf[self._plane_frame_id].rotation)
            np.dot(R_ref.T, self._Jn_arm[:3, :], out=self._Jn_rot_tmp)
            self._Jn_arm[:3, :] = self._Jn_rot_tmp
            np.dot(R_ref.T, self._dJn_arm[:3, :], out=self._Jn_rot_tmp)
            self._dJn_arm[:3, :] = self._Jn_rot_tmp
        else:
            np.copyto(self._p_ee_nom, oMee.translation)

        # Orientation: capture the nominal hold target once, then hold (min_tilt: the moving reference)
        if self._orient_profile is not None:
            np.copyto(self._R_des_nom, self._R_des)
        elif not self._orient_nom_ok:
            np.copyto(self._R_des_nom, R_cur)
            self._orient_nom_ok = True
        # Same orientation error as the measured channel (so3_log(R_des @ R_cur.T), world, sign des−cur). See _tick.
        np.dot(self._R_des_nom.T, R_cur, out=self._R_err_nom)
        np.dot(self._R_des_nom, so3_log(self._R_err_nom), out=self._e_rot_nom)
        np.negative(self._e_rot_nom, out=self._e_rot_nom)

        # 6D pose error (against the SAME desired path as the measured channel)
        np.subtract(p_d, self._p_ee_nom, out=self._tmp3n)
        self._en6[:3] = self._tmp3n
        self._en6[3:] = self._e_rot_nom

        # 6D velocity error: [v_d − J_lin·dq_nom ; −J_ang·dq_nom]
        np.dot(self._Jn_arm, self._dq_nom, out=self._edotn6)
        np.subtract(v_d, self._edotn6[:3], out=self._edotn6[:3])
        np.negative(self._edotn6[3:], out=self._edotn6[3:])

        # Task-space acceleration: ẍ = a_d + Kp·e + Kd·edot
        self._xddotn6[:3] = a_d
        np.multiply(self.kp,     self._en6[:3],    out=self._tmp3n)
        self._xddotn6[:3] += self._tmp3n
        np.multiply(self.kd,     self._edotn6[:3], out=self._tmp3n)
        self._xddotn6[:3] += self._tmp3n
        np.multiply(self.kp_rot, self._en6[3:],    out=self._xddotn6[3:])
        np.multiply(self.kd_rot, self._edotn6[3:], out=self._tmp3n)
        self._xddotn6[3:] += self._tmp3n

        # Adaptive damped least-squares pseudo-inverse (same law as measured).
        np.dot(self._Jn_arm, self._Jn_arm.T, out=self._JJTn)
        w = math.sqrt(max(0.0, float(np.linalg.det(self._JJTn))))
        if w < self._manip_thr:
            f_w = (1.0 - w / self._manip_thr) ** 2
        else:
            f_w = 0.0
        self._lambda_sq_nom = (self._lambda_sq_min
                               + (self._lambda_sq_max - self._lambda_sq_min) * f_w)
        np.copyto(self._JJTn_reg, self._JJTn)
        for i in range(6):
            self._JJTn_reg[i, i] += self._lambda_sq_nom
        self._Jn_pinv[:] = np.linalg.solve(self._JJTn_reg, self._Jn_arm).T

        # qddot_task = J⁺(ẍ_d − J̇·q̇)
        np.dot(self._dJn_arm, self._dq_nom, out=self._tmp6n)
        np.subtract(self._xddotn6, self._tmp6n, out=self._xddotn6)
        np.dot(self._Jn_pinv, self._xddotn6, out=self._qddot_task_nom)

        # Null-space posture control toward the same home posture.
        np.dot(self._Jn_pinv, self._Jn_arm, out=self._JpinvJn)
        np.subtract(self._I7, self._JpinvJn, out=self._Nn)
        np.subtract(self._q_nom, self._q_home, out=self._qddot_null_nom)
        self._qddot_null_nom *= -self.k_null
        np.multiply(self.d_null, self._dq_nom, out=self._tmp7n)
        self._qddot_null_nom -= self._tmp7n
        np.dot(self._Nn, self._qddot_null_nom, out=self._null_proj_nom)

        np.add(self._qddot_task_nom, self._null_proj_nom, out=self._qddot_nom)
        np.clip(self._qddot_nom, -self.qddot_max, self.qddot_max, out=self._qddot_nom)

        # Pure open-loop double integration (NO measured-state coupling).
        self._dq_nom += self._qddot_nom * dt
        self._q_nom  += self._dq_nom * dt

    def _build_orientation_profile(self) -> None:
        """orientation_mode min_tilt: the least-tilt orientation along one loop (or refuse to start)."""
        q_ref = np.array(self.get_parameter('orientation_q_ref').value, dtype=np.float64)
        n = int(self.get_parameter('orientation_samples').value)
        margin = math.radians(float(self.get_parameter('orientation_margin_deg').value))
        # The CBF's effective ranges: franka_description's limits inside the firmware's velocity envelope
        jl = load_franka_joint_limits([f'joint{i}' for i in range(1, 8)])
        lo = np.maximum(jl['q_min'], FR3_VEL_Q_REF_LOWER)
        hi = np.minimum(jl['q_max'], FR3_VEL_Q_REF_UPPER)
        q_idx = [self.pin_model.joints[pid].idx_q for pid in self._pin_joint_ids]
        qf = pin.neutral(self.pin_model)
        qf[q_idx] = q_ref
        data = self.pin_model.createData()
        pin.framesForwardKinematics(self.pin_model, data, qf)
        R0 = data.oMf[self.ee_frame_id].rotation.copy()
        t0 = time.monotonic()
        prof, info = min_tilt_profile(self.pin_model, self.ee_frame_id, q_idx, q_ref, R0,
                                      self._cycle_path.position, lo + margin, hi - margin, n=n,
                                      smooth=float(self.get_parameter('orientation_smooth').value))
        msg = (f'orientation min_tilt: {n} samples in {time.monotonic() - t0:.1f} s, tool tilt max '
               f'{info["max_tilt_deg"]:.0f} deg, mean {info["mean_tilt_deg"]:.0f} deg, joints >= '
               f'{math.degrees(margin):.0f} deg inside the CBF ranges')
        if not info['ok']:
            self.get_logger().error(
                f'{msg}: the path is NOT reachable (TCP up to {info["max_pos_err"] * 100:.1f} cm off): '
                f'smaller radius / lower centre (circle_radius, circle_center, task_z_offset)')
            raise SystemExit(1)
        self.get_logger().info(msg)
        self._orient_profile = prof

    def _orientation_reference(self, s: float, s_dot: float, s_ddot: float):
        """min_tilt: (R, ω, α) of the reference at phase s (approach: slerp from the start one)."""
        prof = self._orient_profile
        if s >= self._approach_span:
            return prof.reference(s - self._approach_span, s_dot, s_ddot)
        # approach: smoothstep slerp start -> R(0), zero rate at both ends
        u = s / max(self._approach_span, 1e-9)
        k = u * u * (3.0 - 2.0 * u)
        dk = 6.0 * u * (1.0 - u) / max(self._approach_span, 1e-9)
        R1 = prof.rotation(0.0)
        w = pin.log3(R1 @ self._R_start.T)
        R = pin.exp3(k * w) @ self._R_start
        return R, w * dk * s_dot, np.zeros(3)

    def _pause_cb(self, msg) -> None:
        if bool(msg.data) != self._paused:
            self._paused = bool(msg.data)
            self.get_logger().info('PAUSE: phase rate to 0 (the reference holds)' if self._paused
                                   else 'RESUME: phase rate back to 1')

    def _start_trajectory(self, js: dict, capture_home: bool = True) -> None:
        """Build the path + timing law rooted at the current EE position: a straight lead-in over the phase span
        ``S_a = approach_time / cycle_time``, then the cyclic curve.
        """
        p0 = self._current_ee_position(js)

        # Target the actual curve entry P(0) so the approach→curve seam is
        # continuous in position.
        entry = self._cycle_path.position(0.0).copy()

        # Approach span in phase units (constant phase rate ⇒ S_a·cycle_time wall-s)
        self._approach_span = max(0.0, self.approach_time) / self.cycle_time

        if self._approach_span > 0.0:
            approach = LinearSegmentPath(p0, entry, span=self._approach_span)
            self._path = CompositePath([
                (approach, self._approach_span),
                (self._cycle_path, math.inf),
            ])
        else:
            self._path = CompositePath([(self._cycle_path, math.inf)])

        self._timing = self._build_timing_law()
        self._timing.reset(0.0)

        # Seed joint-space integration from the current measured state
        np.copyto(self._q_d,  js['q'])
        np.copyto(self._dq_d, js['qdot'])

        # Seed the independent open-loop nominal channel from the SAME start
        # state so the ideal and real trajectories coincide at t0 and diverge
        # only once the CBF deviates the real robot.
        np.copyto(self._q_nom,  js['q'])
        np.copyto(self._dq_nom, js['qdot'])
        self._orient_nom_ok = False

        # Seed the velocity low-pass filter at the measured velocity
        np.copyto(self._dq_filt, js['qdot'])

        # Capture the start configuration as the null-space home posture. NOT on
        # a restart after a singularity recovery: home must stay the original.
        if capture_home:
            np.copyto(self._q_home, js['q'])

        # The orientation held is the one at start (captured on the first tick, as the
        # original); the task messages carry the same one
        self._set_reference_orientation(self.pin_data.oMf[self.ee_frame_id].rotation)
        if self._orient_profile is not None:
            # min_tilt: the profile stays on R0 (orientation_q_ref) and the approach slerps from the measured orientation
            # to R(0). Rebasing the profile on the start orientation tilted the whole loop after a tilted start (stop,
            # hand guiding, dodge) and folded the arm out of reach of the circle.
            np.copyto(self._R_start, self.pin_data.oMf[self.ee_frame_id].rotation)
        self._running = True
        self.get_logger().info(
            f'Trajectory start: approach {vec_to_str(p0)} → '
            f'{vec_to_str(entry)}  (S_a={self._approach_span:.3f}, '
            f'timing={self.timing_law_name})')

    # ── High-rate CSV logging ──────────────────────────────────────────────

    def _init_logger(self, effort_topic: str) -> None:
        """Open a timestamped CSV once and write the header; on failure log a warning and keep running without it."""
        # Disabled by default until the file is successfully opened.
        self._log_file = None
        self._csv_writer = None

        # Column layout — keep in sync with _log_data().
        header = ['time']
        header += [f'q{i}'          for i in range(1, NUM_JOINTS + 1)]   # real positions
        header += [f'dq{i}'         for i in range(1, NUM_JOINTS + 1)]   # real velocities
        header += [f'qddot_des_{i}' for i in range(1, NUM_JOINTS + 1)]   # commanded accel
        header += [f'q_des_{i}'     for i in range(1, NUM_JOINTS + 1)]   # integrated q_d
        header += [f'dq_des_{i}'    for i in range(1, NUM_JOINTS + 1)]   # integrated dq_d
        header += ['ee_x', 'ee_y', 'ee_z']                  # real EE position
        header += ['ee_x_des', 'ee_y_des', 'ee_z_des']      # desired EE position
        header += ['vx_des', 'vy_des', 'vz_des']            # desired Cart. velocity
        header += ['ax_des', 'ay_des', 'az_des']            # desired Cart. accel
        header += ['ex', 'ey', 'ez']                        # Cartesian error
        header += ['ee_error_norm']                         # ‖error‖
        header += ['s', 's_dot', 's_ddot']                  # phase variable
        header += ['manipulability', 'lambda_sq']           # conditioning
        header += [f'tau_des_{i}'   for i in range(1, NUM_JOINTS + 1)]   # desired torque
        header += [f'tau_meas_{i}'  for i in range(1, NUM_JOINTS + 1)]   # measured torque
        # Extended diagnostics (Change 8)
        header += ['qddot_norm', 'qddot_task_norm', 'qddot_null_norm']
        header += [f'sat_joint_{i}' for i in range(1, NUM_JOINTS + 1)]   # |qddot|/qddot_max
        header += ['max_sat_ratio', 'num_saturated_joints']
        header += ['sync_pos_norm', 'sync_vel_norm']
        # Independent open-loop NOMINAL (ideal) channel + filtered real velocity.
        # q_nom/dq_nom/qddot_nom ignore the robot (no CBF deviation); dq_filt is
        # the measured velocity after the first-order low-pass.
        header += [f'q_nom_{i}'     for i in range(1, NUM_JOINTS + 1)]   # ideal positions
        header += [f'dq_nom_{i}'    for i in range(1, NUM_JOINTS + 1)]   # ideal velocities
        header += [f'qddot_nom_{i}' for i in range(1, NUM_JOINTS + 1)]   # ideal accelerations
        header += [f'dq_filt_{i}'   for i in range(1, NUM_JOINTS + 1)]   # real velocity, low-pass

        # Pre-allocated row buffer (filled in place every tick → no allocation).
        self._log_row = [0.0] * len(header)

        try:
            log_dir = Path(self._log_dir)
            log_dir.mkdir(parents=True, exist_ok=True)
            stamp = datetime.now().strftime('%Y%m%d_%H%M%S')
            path = log_dir / f'pentagon_run_{stamp}.csv'
            # 1 MiB buffer keeps disk I/O off the control path; newline=''
            # is required for the csv module on all platforms.
            self._log_file = open(path, 'w', newline='', buffering=1 << 20)
            self._csv_writer = csv.writer(self._log_file)
            self._csv_writer.writerow(header)
            self.get_logger().info(
                f'Logging to {path}  (effort topic: {effort_topic})')
        except Exception as exc:  # noqa: BLE001
            self._log_file = None
            self._csv_writer = None
            self.get_logger().warn(
                f'Could not open log file in {self._log_dir}: {exc} — '
                f'continuing without logging.')

    def _compute_tau_des(self) -> None:
        """tau_des = M(q)·q̈_des + nle(q, q̇) into self._tau_des (M from this tick's computeAllTerms; CRBA fills only the
        upper triangle, mirrored first).
        """
        M = self.pin_data.M
        M[self._M_tril] = M.T[self._M_tril]            # symmetrise in place
        self._qddot_full_des[:] = 0.0
        for k, vid in enumerate(self._arm_v_ids):
            self._qddot_full_des[vid] = self._q_ddot[k]
        np.dot(M, self._qddot_full_des, out=self._tau_full)
        self._tau_full += self.pin_data.nle
        for k, vid in enumerate(self._arm_v_ids):
            self._tau_des[k] = self._tau_full[vid]

    def _publish_ee_trace(self, p_d) -> None:
        """Desired and measured EE position, one PointStamped each, with the SAME stamp (simultaneous by construction)."""
        stamp = self.get_clock().now().to_msg()
        self._eed_msg.header.stamp = stamp
        self._eed_msg.point.x = float(p_d[0])
        self._eed_msg.point.y = float(p_d[1])
        self._eed_msg.point.z = float(p_d[2])
        self._eed_pub.publish(self._eed_msg)

        self._eea_msg.header.stamp = stamp
        self._eea_msg.point.x = float(self._p_ee[0])
        self._eea_msg.point.y = float(self._p_ee[1])
        self._eea_msg.point.z = float(self._p_ee[2])
        self._eea_pub.publish(self._eea_msg)

    def _log_data(self, t, q, dq, p_d, v_d, a_d,
                  s, s_dot, s_ddot, w, ee_err) -> None:
        """Fill the pre-allocated row buffer and write it to the CSV file."""
        row = self._log_row
        o = 0
        row[o] = float(t);                                       o += 1
        for i in range(NUM_JOINTS): row[o + i] = float(q[i]);            # real q
        o += NUM_JOINTS
        for i in range(NUM_JOINTS): row[o + i] = float(dq[i]);           # real dq
        o += NUM_JOINTS
        for i in range(NUM_JOINTS): row[o + i] = float(self._q_ddot[i])  # q̈_des
        o += NUM_JOINTS
        for i in range(NUM_JOINTS): row[o + i] = float(self._q_d[i])     # q_des
        o += NUM_JOINTS
        for i in range(NUM_JOINTS): row[o + i] = float(self._dq_d[i])    # dq_des
        o += NUM_JOINTS
        row[o] = float(self._p_ee[0]); row[o+1] = float(self._p_ee[1]); row[o+2] = float(self._p_ee[2]); o += 3
        row[o] = float(p_d[0]);        row[o+1] = float(p_d[1]);        row[o+2] = float(p_d[2]);        o += 3
        row[o] = float(v_d[0]);        row[o+1] = float(v_d[1]);        row[o+2] = float(v_d[2]);        o += 3
        row[o] = float(a_d[0]);        row[o+1] = float(a_d[1]);        row[o+2] = float(a_d[2]);        o += 3
        row[o] = float(self._e6[0]);   row[o+1] = float(self._e6[1]);   row[o+2] = float(self._e6[2]);   o += 3
        row[o] = float(ee_err);                                  o += 1
        row[o] = float(s); row[o+1] = float(s_dot); row[o+2] = float(s_ddot); o += 3
        row[o] = float(w); row[o+1] = float(self._lambda_sq);    o += 2
        for i in range(NUM_JOINTS): row[o + i] = float(self._tau_des[i])  # tau_des
        o += NUM_JOINTS
        for i in range(NUM_JOINTS): row[o + i] = float(self._tau_meas[i]) # tau_meas
        o += NUM_JOINTS
        # Extended diagnostics (Change 8)
        row[o] = self._diag_qddot_norm;      o += 1
        row[o] = self._diag_qddot_task_norm; o += 1
        row[o] = self._diag_qddot_null_norm; o += 1
        for i in range(NUM_JOINTS): row[o + i] = float(self._sat_ratio[i])  # sat ratio
        o += NUM_JOINTS
        row[o] = self._diag_max_sat;          o += 1
        row[o] = float(self._diag_num_sat);   o += 1
        row[o] = self._diag_sync_pos_norm;    o += 1
        row[o] = self._diag_sync_vel_norm;    o += 1
        # Independent nominal (ideal) channel + filtered real velocity
        for i in range(NUM_JOINTS): row[o + i] = float(self._q_nom[i])     # q_nom
        o += NUM_JOINTS
        for i in range(NUM_JOINTS): row[o + i] = float(self._dq_nom[i])    # dq_nom
        o += NUM_JOINTS
        for i in range(NUM_JOINTS): row[o + i] = float(self._qddot_nom[i]) # qddot_nom
        o += NUM_JOINTS
        for i in range(NUM_JOINTS): row[o + i] = float(self._dq_filt[i])   # dq_filt
        o += NUM_JOINTS

        self._csv_writer.writerow(row)

    def _close_logger(self) -> None:
        """Flush and close the CSV file (idempotent)."""
        if self._log_file is not None:
            try:
                self._log_file.flush()
                self._log_file.close()
                self.get_logger().info('Log file closed.')
            except Exception:  # noqa: BLE001
                pass
            self._log_file = None
            self._csv_writer = None

    def destroy_node(self):
        """Ensure the log file is closed on node destruction."""
        self._close_logger()
        return super().destroy_node()


def main(args=None):
    run_node_main(PentagonQddotCommander, args=args)

if __name__ == '__main__':
    main()
