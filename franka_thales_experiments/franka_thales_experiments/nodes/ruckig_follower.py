"""ruckig_follower (FR3): TCP target -> IK -> Ruckig -> joint acceleration for the torque controller, at `rate` Hz (1 kHz).

The KUKA's ruckig_follower (kuka_thales_experiments) for the Franka FR3 (1/12/2026). Each cycle: the IK of /handover/tcp_target
from the present reference (damped least squares, joint limits minus a margin; the FR3 has 7 joints, the 1D null space moves the
elbow towards a rest posture away from the limits: null_space_gain); the joint reference moved towards it within velocity /
acceleration / jerk limits (Ruckig, Berscheid & Kroeger 2021; tracker velocity = feedforward + proportional).

Output (the FR3 difference): the KUKA takes a joint VELOCITY; the FR3's rt_torque_controller takes a joint ACCELERATION and
integrates it at 1 kHz (franka_rt_controllers/src/rt_torque_controller.cpp: qdot_des += qddot dt, q_des += qdot_des dt,
tau = M qddot + c + Kp (q_des - q) + Kd (qdot_des - qdot)). Sent at the controller's own 1 kHz (the old commander sent it at
100 Hz: a step of acceleration every 10 ms), as
    qddot = a_ref + kd_ref (v_ref - qdot) + kp_ref (q_ref - q)
on command_topic (/NS_1/qddot_nom: Mattia's CBF filter, then /NS_1/qddot_safe to the controller; the twin reads qddot_nom).
/joint_states republished on state_topic with the reference velocity. Without a target for target_timeout_s the reference
stops. Limits: the FR3's (franka_description / libfranka) x limit_scale."""

import time as _time

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped, TwistStamped
from rclpy.node import Node
from ruckig import ControlInterface, InputParameter, OutputParameter, Result, Ruckig, RuckigError, Synchronization
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray

from franka_thales_experiments.utils.robot_description import base_frame, joint_names, tcp_frame, urdf_xml
from franka_thales_experiments.utils.ros_utils import run_node
from franka_thales_experiments.utils.urdf_chain import KinematicChain, so3_log
from franka_thales_experiments.utils.params import yaml_params
from franka_thales_experiments.utils.one_euro import OneEuroPoint3D

JOINTS = joint_names()          # fr3_joint1 ... fr3_joint7 (config/fr3_complete.yaml)
N = len(JOINTS)
# FR3 limits (franka_description joint limits / libfranka robot specs): velocity, acceleration [rad/s, rad/s^2]
V_MAX = np.array([2.62, 2.62, 2.62, 2.62, 5.26, 4.18, 5.26])
A_MAX = np.array([10.0, 10.0, 10.0, 10.0, 10.0, 10.0, 10.0])


def ik_step(J, err, w, q, lo, hi, damping=1e-3):
    """One damped least-squares step, position first (w: task weights). A joint at its limit that would go further is taken out of
    the problem and the others are solved again: simply clipping it left a position error the others never took up."""
    Jw, ew = J * w[:, None], err * w
    free = np.ones(J.shape[1], bool)
    for _ in range(3):
        Ja = Jw * free
        dq = Ja.T @ np.linalg.solve(Ja @ Ja.T + damping * np.eye(Ja.shape[0]), ew)
        stuck = free & (((q >= hi - 1e-6) & (dq > 0.0)) | ((q <= lo + 1e-6) & (dq < 0.0)))
        if not stuck.any():
            break
        free &= ~stuck
    return np.clip(q + dq, lo, hi)


def tilt_task(F, J, err, w):
    """The task with joint 7 locked (22/12/2026): the position and the tilt of the tool's axis (5 rows), not the turn about it; joint 7 out."""
    A = F[:3, :2].T
    J5 = np.vstack([J[:3], A @ J[3:]])
    J5[:, 6] = 0.0
    return J5, np.r_[err[:3], A @ err[3:]], np.r_[w[:3], w[3:5]]


class RuckigFollower(Node):
    def __init__(self):
        super().__init__('ruckig_follower')
        par = yaml_params(self, 'ruckig_follower')
        self.rate = float(par('rate'))
        scale = float(par('limit_scale'))
        self.v_max = np.minimum(V_MAX * scale, float(par('max_joint_velocity')))
        self.cart_vmax = float(par('cart_speed_max_m_s'))   # 19/11: HRC velocity limit of the controller ~0.5 m/s (stops at 0.45-0.52)
        # points of the tool checked against cart_speed_max (TCP frame): the FR3 fingertips (+-4 cm open) and the D405
        self.cart_points = list(np.array(par('cart_points'), float).reshape(-1, 3))   # flat x y z triplets (ROS: no nested lists)
        self.cart_scaled = 0
        a_joint = float(par('max_joint_acceleration'))
        self.a_max = np.minimum(A_MAX * scale, a_joint)
        # The wrist joints 5-7 may accelerate more; default as the others.
        self.a_max[4:] = np.minimum(A_MAX[4:] * scale, float(par('max_wrist_acceleration', a_joint)))
        self.j_max = self.a_max * float(par('jerk_factor'))
        self.k_pos = float(par('k_pos'))
        self.target_timeout = float(par('target_timeout_s'))
        # The IK starts from the previous goal at every target (100 Hz): ik_iterations (20) are enough.
        self.ik_iters = int(par('ik_iterations'))
        self.ik_sleep = float(par('ik_sleep_s'))  # 16/11: was 0.0002 (see ik)
        self.ik_dq_stop = float(par('ik_dq_stop_rad'))  # 16/11: stop when the position is reached and the joints move less than this
        self.max_lag = float(par('max_lag_rad'))
        # The target's own velocity (mapped to the joints) is given as Ruckig's target velocity: a zero target velocity stopped
        # at each target and stayed 3-5 cm behind a moving hand.
        self.v_feedforward = float(par('velocity_feedforward'))
        self.euro = OneEuroPoint3D(float(par('euro_min_cutoff_hz')), float(par('euro_beta')),
                            float(par('euro_d_cutoff_hz')))
        self.v_target = np.zeros(3)
        self.w_target = np.zeros(3)
        self.tracker = str(par('tracker'))
        # Keep k_track low (6/s with half the jerk limit-cycles): the feedforward does the work.
        self.k_track = float(par('k_track'))
        self.direct_jerk = float(par('direct_jerk_factor'))  # 14/11: tracker 'direct' with a jerk limit of a_max * this (0 = none, 13/11)
        self.sync_acc = bool(par('sync_acceleration'))
        self.keep_direction = bool(par('keep_direction'))
        self.max_tcp, self.J_goal = float(par('max_tcp_speed_m_s')), None
        self.a_track = 0.5 * self.a_max  # sqrt law: never a correction it could not brake within the acceleration limit
        self.v_tau = float(par('target_velocity_tau_s'))
        self.w_ff = float(par('angular_feedforward'))  # 14/11: the turn of the target fed forward (1 as before; 0: the wrist turns by the correction only)
        self.p_prev = None
        self.chain = KinematicChain.from_urdf(urdf_xml(), base_frame(), tcp_frame())
        # IK through pinocchio (FK + Jacobian ~2 us instead of 180 us); ik_backend chain = the Python chain.
        self._pin = None
        if str(par('ik_backend')) == 'pinocchio':
            try:
                import pinocchio as pin
                m = pin.buildModelFromXML(urdf_xml())
                self._pin = (pin, m, m.createData(), m.getFrameId(tcp_frame()),
                             [m.joints[m.getJointId(n)].idx_q for n in JOINTS], pin.neutral(m))
            except Exception as e:  # noqa: BLE001
                self.get_logger().warn(f'pinocchio not available ({e}): the Python chain for the IK')
        self.get_logger().info('IK kinematics: ' + ('pinocchio' if self._pin else 'Python chain'))
        idx = {n: i for i, n in enumerate(self.chain.joint_names)}
        self.cols = [idx[j] for j in JOINTS]
        # Joint margin: Ruckig runs past its goal when the goal carries a velocity (joint 5 stopped the KUKA at 1.89 rad).
        margin = float(par('limit_margin_rad'))
        self.lo = np.array([self.chain.lower[idx[j]] for j in JOINTS]) + margin
        self.hi = np.array([self.chain.upper[idx[j]] for j in JOINTS]) - margin
        # FR3: extra per-joint margins [rad] on top of limit_margin_rad (joint 4 runs close to its upper limit -0.117 rad and
        # joint 7 had the firmware reflexes in the twin replays of 1/12: their envelope brakes early)
        extra = np.array(par('joint_extra_margin_rad'), float)
        self.lo, self.hi = self.lo + extra, self.hi - extra
        # 22/12/2026 (lab, the D405 taped to the flange: turning, the wrist pulled its cable with 7.8 Nm): joint 7 kept at this angle [rad] and
        # the turn about the tool's axis left out of the task; over 9 = off
        self.lock7 = float(par('lock_joint7_rad'))
        if abs(self.lock7) < 9.0:
            self.lo[6] = self.hi[6] = self.lock7
        # 22/12/2026 (lab, the user: "a very wide and quick motion for some grasps, the base joints turning a lot"; 11 real grasps: joint 1
        # turned 60-100 deg for 10 cm of the gripper; the elbow, joint 4, had reached its limit and the last degrees of tilt were taken by
        # swinging the base): posture_penalty > 0: the IK weighs the joints' distance from the rest posture (joint 1's turned towards the
        # target) against the tool's tilt: a few degrees of tilt are given up, the point is not (posture_ik). 0 = the IK as before
        self.pp_mu, self.pp_tilt = float(par('posture_penalty')), float(par('posture_tilt_weight'))
        self.pp_D = np.array(par('posture_joint_weights'), float)
        self.pp_damp, self.pp_iters = float(par('posture_damping')), int(par('posture_iterations'))
        if bool(par('joint4_low_margin_free')):   # joint_extra_margin_rad is for joint 4's upper limit: folded, only limit_margin_rad
            self.lo[3] -= extra[3]
        # null space (7 joints, 6D task): the elbow pulled towards the rest posture, never against the task
        self.q_rest = np.array(par('null_space_posture'), float)
        self.k_null = float(par('null_space_gain'))
        # 8/12/2026 (the user: the FR3 must move like the KUKA, or more naturally, using its 7th degree of freedom): more terms in
        # the null space of the 6D task (Siciliano 1990, Khatib 1987: q' = J+ x' + (I - J+ J) g), every one 0 = off:
        #  null_limit_gain      joints pushed away from their limits within null_limit_band_rad (the firmware's envelope shrinks
        #                       there: the FR3 reflexes of the twin, joints 2, 4, 6 near a limit)
        #  null_wrist_gain      joint 7 kept where it is (the 7th degree of freedom spent on the elbow, not on wrist turns)
        #  null_person_gain     links 3-7 pushed away from the person's hand skeleton (main camera tracker) within null_person_m:
        #                       a repulsive velocity at each link mapped by its Jacobian transpose (Khatib 1986; distances to the
        #                       person as Flacco et al., ICRA 2012), so the elbow and the forearm keep clear of the hand
        #  null_iterations      null-space steps per solution
        #  firmware_envelope_margin  each joint's speed also inside this fraction of the FR3 firmware's position-dependent
        #                       velocity envelope (rt_torque_controller.cpp constants), 0 = off
        self.ns_lim, self.ns_band = float(par('null_limit_gain', 0.0)), float(par('null_limit_band_rad', 0.3))
        self.ns_wrist = float(par('null_wrist_gain', 0.0))
        self.ns_person, self.ns_person_m = float(par('null_person_gain', 0.0)), float(par('null_person_m', 0.25))
        self.ns_iters = int(par('null_iterations', 1))
        self.ik_restore = int(par('ik_position_restore'))   # 21/12: see restore_position (0 = off)
        self.env_margin = float(par('firmware_envelope_margin', 0.0))
        self._skel = None
        if self.ns_person > 0.0:
            from franka_thales_msgs.msg import HandTrackingRaw
            self.create_subscription(HandTrackingRaw, '/handover/hand_tracking_raw', self.on_skel, 5)
        # the acceleration command (torque controller): PD on the reference
        self.kp_ref, self.kd_ref = float(par('kp_ref')), float(par('kd_ref'))
        # 22/12/2026 (lab: the shoulder shook at 24-36 Hz, 0.2 rad/s, at the starts and stops of the follow; none with the trajectory controller at
        # the same speed: this feedback, on top of the torque controller's own, fed the arm's elastic mode): the feedback part of the
        # acceleration through two first-order low-passes at this frequency [Hz]; 0 = off
        self.fb_hz, self._fb1, self._fb2 = float(par('fb_lowpass_hz')), np.zeros(N), np.zeros(N)
        self.qd_meas = np.zeros(N)
        self.max_goal_jump = float(par('max_goal_jump_rad'))
        self.jump_n = 0
        self.v_floor = float(par('limit_velocity_floor'))
        self.ik_w = np.r_[1.0, 1.0, 1.0, np.full(3, float(par('ik_orientation_weight')))]

        self.otg = Ruckig(N, 1.0 / self.rate)
        self.inp, self.out = InputParameter(N), OutputParameter(N)
        self.inp.max_velocity, self.inp.max_acceleration, self.inp.max_jerk = (
            self.v_max.tolist(), self.a_max.tolist(), self.j_max.tolist())
        self.otg_v = Ruckig(N, 1.0 / self.rate)
        self.inp_v, self.out_v = InputParameter(N), OutputParameter(N)
        self.inp_v.control_interface = ControlInterface.Velocity
        self.inp_v.synchronization = Synchronization.No
        self.inp_v.max_velocity, self.inp_v.max_acceleration, self.inp_v.max_jerk = (
            self.v_max.tolist(), self.a_max.tolist(), (self.a_max * float(par('track_jerk_factor'))).tolist())
        # Joint acceleration limit scheduled on the target speed (as One Euro schedules its cut-off): max_joint_acceleration
        # when slow, accel_adaptive_max when fast; down again over accel_adapt_down_s. Jerk limits follow. 0 = fixed.
        self.track_jerk = float(self.get_parameter('track_jerk_factor').value)
        self.jerk_factor = float(self.get_parameter('jerk_factor').value)
        self.a_lo = self.a_max.copy()
        a_hi = float(par('accel_adaptive_max'))
        self.a_hi = None
        if a_hi > 0.0:
            self.a_hi = np.minimum(A_MAX * scale, a_hi)
            self.a_hi[4:] = np.minimum(A_MAX[4:] * scale, max(a_hi, float(self.get_parameter('max_wrist_acceleration').value)))
            self.a_hi = np.maximum(self.a_hi, self.a_lo)
        self.adapt_v = (float(par('accel_adapt_v_lo_m_s')), float(par('accel_adapt_v_hi_m_s')))
        self.adapt_down = float(par('accel_adapt_down_s'))
        self.adapt_w = 0.0
        # Anchor hold (hold_enter_m > 0): target slow and the reference within hold_enter_m for hold_time_s -> the reference
        # stops there until the target leaves by hold_exit_m or speeds up. 0 = off.
        self.hold_enter = float(par('hold_enter_m'))
        # Soft hold (hold_soft_m > 0, the lab default 8 mm): a dead zone on the target: the anchor stays while the target is
        # within hold_soft_m (a still hand's noise is not followed), is dragged along at once when it leaves, and relaxes
        # towards the target in hold_soft_tau_s. 0 = off.
        self.hold_soft = float(par('hold_soft_m'))
        self.hold_soft_tau = float(par('hold_soft_tau_s'))
        self._soft_anchor, self._soft_t = None, None
        self.hold_exit = float(par('hold_exit_m'))
        self.hold_v = float(par('hold_speed_m_s'))
        self.hold_v_exit = float(par('hold_exit_speed_m_s'))
        # A turn of the target beyond hold_exit_deg, or faster than hold_exit_w_deg_s, leaves the hold (a pure rotation, e.g.
        # the head shake, never left a position-only hold); none is entered while turning.
        self.hold_exit_rot = np.radians(float(par('hold_exit_deg')))
        self.hold_w_exit = np.radians(float(par('hold_exit_w_deg_s')))
        self.hold_time = float(par('hold_time_s'))
        self.hold_p, self.hold_t = None, 0.0
        self.holds = 0
        # hold_anchor: once the target has been slow for hold_time_s its IK goal becomes the arrival point, reached in one
        # jerk-limited motion; same exit.
        self.hold_anchor = bool(par('hold_anchor'))
        self.hold_q = None
        # Optional PI with anti-windup (Astrom & Hagglund 2006): ki_track on the IK goal - reference, ki_pos on reference -
        # measured; integrates only with a fresh target, unsaturated command and the error inside integral_zone_rad; leaks
        # with integral_leak_s, capped at integral_max_rad_s. 0 = off.
        self.ki_track = float(par('ki_track'))
        self.ki_pos = float(par('ki_pos'))
        self.i_zone = float(par('integral_zone_rad'))
        self.i_max = float(par('integral_max_rad_s'))
        self.i_leak = float(par('integral_leak_s'))
        self.I_track, self.I_pos = np.zeros(N), np.zeros(N)
        self._fresh = False
        self.q_meas = self.ref = None
        self.q_t = 0.0
        self.target, self.target_t, self.q_goal = None, None, None
        self.goal_gen = 0
        self.ik_fail = 0

        self.cmd = self.create_publisher(Float64MultiArray, par('command_topic'), 1)
        self.state = self.create_publisher(JointState, par('state_topic'), 1)
        self.create_subscription(JointState, par('joint_states_topic'), self.on_js, 1)
        self.create_subscription(PoseStamped, par('target_topic'), self.on_target, 1)
        # 14/11: use_target_twist: the target's exact velocity from handover_manager (/handover/tcp_target_twist, same stamp as the pose)
        self.use_twist = bool(par('use_target_twist'))
        self.twist = None
        if self.use_twist:
            self.create_subscription(TwistStamped, par('twist_topic'), self.on_twist, 5)
        self.dq_goal, self._ik_done = np.zeros(N), None
        self._ik_ms = []
        import threading
        import os as _os
        # 10/12/2026 twin lockstep (grasp_sim/lockstep_site/lockstep.py): the IK in the step, not in its thread; the joints' age in
        # simulated time (the wall time between two ticks is the other processes' work, not a stopped driver)
        self.lockstep = _os.environ.get('GRASP_SIM_LOCKSTEP', '0') == '1'
        if not self.lockstep:
            threading.Thread(target=self.ik_worker, daemon=True).start()
        self.create_timer(1.0 / self.rate, self.step)
        self.create_timer(2.0, self.log)
        self.get_logger().info(f'ruckig_follower ready: v_max {np.round(self.v_max, 2).tolist()}, '
                               f'a_max {np.round(self.a_max, 2).tolist()}')

    # -- inputs
    def on_js(self, msg):
        pos = dict(zip(msg.name, msg.position))
        if not all(j in pos for j in JOINTS):
            return
        self.q_meas = np.array([pos[j] for j in JOINTS])
        if len(msg.velocity) == len(msg.name):
            vel = dict(zip(msg.name, msg.velocity))
            self.qd_meas = np.array([vel[j] for j in JOINTS])
        self.q_t = self.get_clock().now().nanoseconds * 1e-9 if getattr(self, 'lockstep', False) else _time.monotonic()
        if self.ref is None:  # start: reference = the arm, at rest
            self.ref = [self.q_meas.copy(), np.zeros(N), np.zeros(N)]
        v = self.ref[1] if self.ref is not None else np.zeros(N)
        self.state.publish(JointState(header=msg.header, name=JOINTS, position=self.q_meas.tolist(), velocity=list(v)))

    def on_twist(self, msg):
        t = msg.twist
        self.twist = (msg.header.stamp.sec + 1e-9 * msg.header.stamp.nanosec, np.array([t.linear.x, t.linear.y, t.linear.z]),
                      np.array([t.angular.x, t.angular.y, t.angular.z]))

    def on_target(self, msg):
        p, q = msg.pose.position, msg.pose.orientation
        T = np.eye(4)
        T[:3, :3] = Rotation.from_quat([q.x, q.y, q.z, q.w]).as_matrix()
        T[:3, 3] = [p.x, p.y, p.z]
        if np.isfinite(T).all():
            now = self.get_clock().now()
            dt = 0.0 if self.target_t is None else (now - self.target_t).nanoseconds * 1e-9
            # One Euro on the target position, its filtered velocity as the feedforward (the palm jitters 6-8 mm).
            if self.tracker in ('velocity', 'direct'):  # this target is smooth already: its velocity with no lag
                # the sender's stamps: its timer is steadier than the arrival times, which would put their jitter into the velocity
                t_msg = msg.header.stamp.sec + 1e-9 * msg.header.stamp.nanosec
                p_new = T[:3, 3].copy()
                if self.p_prev is not None and 0.0 < t_msg - self.p_prev[0] < 0.2:
                    h = t_msg - self.p_prev[0]
                    a = 1.0 - np.exp(-h / self.v_tau)
                    self.v_target = self.v_target + a * ((p_new - self.p_prev[1]) / h - self.v_target)
                    # the wrist too: with the turn only in the correction the TCP left the target by 4 cm at each turn (real-time replay)
                    self.w_target = self.w_target + a * (so3_log(T[:3, :3] @ self.p_prev[2].T) / h - self.w_target)
                self.p_prev = (t_msg, p_new, T[:3, :3].copy())
                if self.use_twist and self.twist is not None and abs(self.twist[0] - t_msg) < 0.002:
                    self.v_target, self.w_target = self.twist[1].copy(), self.twist[2].copy()  # exact, no lag
            else:
                T[:3, 3], self.v_target = self.euro(T[:3, 3], dt)
            if self.hold_soft > 0.0:
                p_t = T[:3, 3].copy()
                if self._soft_anchor is None:
                    self._soft_anchor = p_t
                else:
                    d = p_t - self._soft_anchor
                    n = float(np.linalg.norm(d))
                    if n > self.hold_soft:
                        self._soft_anchor = p_t - d * (self.hold_soft / n)      # dragged along: the target stays on the zone's edge
                    elif self._soft_t is not None:
                        self.v_target = np.zeros(3)   # inside the zone: no velocity fed forward (it is the hand's noise)
                        h = max(0.0, (now - self._soft_t).nanoseconds * 1e-9)
                        self._soft_anchor = self._soft_anchor + d * (1.0 - np.exp(-h / max(self.hold_soft_tau, 1e-3)))
                self._soft_t = now
                T[:3, 3] = self._soft_anchor
            self.target, self.target_t = T, now

    # -- IK from the reference
    def _q_chain(self, q):
        out = np.zeros(self.chain.n_joints)
        out[self.cols] = q
        return out

    def fk_jac(self, q, jac=True):
        """TCP pose (4x4) and its 6xN geometric Jacobian (linear first, base frame) at the N joints q."""
        if self._pin is not None:
            pin, m, d, fid, idx, q_full = self._pin
            x = q_full.copy(); x[idx] = q
            pin.framesForwardKinematics(m, d, x)
            F = d.oMf[fid].homogeneous
            return F, (pin.computeFrameJacobian(m, d, x, fid, pin.LOCAL_WORLD_ALIGNED)[:, idx] if jac else None)
        qc = self._q_chain(q)
        return self.chain.forward(qc), (self.chain.jacobian(qc)[:, self.cols] if jac else None)

    def ik(self, T, q0):
        if getattr(self, 'pp_mu', 0.0) > 0.0:
            return self.posture_ik(T, q0)
        q = q0.copy()
        for _ in range(self.ik_iters):
            # The IK runs in its own thread: sleep(0) gives the GIL away (~0.1 ms an iteration); a real sleep slept ~1.3 ms
            # under load and renewed the goal at 10 Hz.
            _time.sleep(self.ik_sleep)
            F, J = self.fk_jac(q)
            err = np.r_[T[:3, 3] - F[:3, 3], so3_log(T[:3, :3] @ F[:3, :3].T)]
            w = self.ik_w
            if abs(getattr(self, 'lock7', 99.0)) < 9.0:
                J, err, w = tilt_task(F, J, np.r_[err[:3], np.cross(F[:3, 2], T[:3, 2])], self.ik_w)
            if np.linalg.norm(err[:3]) < 1e-3 and np.linalg.norm(err[3:]) < 5e-3:
                break
            # The position comes first, the tool tilts as much as it has to (a rigid vertical tool stopped the arm at joint limits).
            q_new = ik_step(J, err, w, q, self.lo, self.hi)
            # Done when the position is reached and the joints no longer move (the best tilt the limits allow).
            if np.linalg.norm(err[:3]) < 2e-3 and float(np.max(np.abs(q_new - q))) < self.ik_dq_stop:
                q = q_new
                break
            q = q_new
        if self.k_null > 0.0 or self.ns_lim > 0.0 or self.ns_wrist > 0.0 or self.ns_person > 0.0:
            # null-space steps: (I - J+ J) g, the task unchanged to first order; g = the rest posture (as before) + the 8/12 terms
            for _ in range(max(1, self.ns_iters)):
                F, J = self.fk_jac(q)
                if abs(getattr(self, 'lock7', 99.0)) < 9.0:
                    J = tilt_task(F, J, np.zeros(6), self.ik_w)[0]
                Jp = J.T @ np.linalg.solve(J @ J.T + 1e-4 * np.eye(len(J)), np.eye(len(J)))
                q = np.clip(q + (np.eye(N) - Jp @ J) @ self.null_gradient(q, q0), self.lo, self.hi)
        if getattr(self, 'ik_restore', 0) > 0:
            q = self.restore_position(T, q)
        # Compare the previous goal with the actual candidate, including the
        # last IK iteration and any null-space or joint-limit correction.
        final, _ = self.fk_jac(q, jac=False)
        return q, float(np.linalg.norm(T[:3, 3] - final[:3, 3]))

    def posture_ik(self, T, q0):
        """The IK with the penalty on wide joint motions (posture_penalty). The point is a constraint; with the motion that leaves it where it is,
        least squares of the tilt and of joints 1, 3, 5's distance from the rest posture (weights 0 for the joints that fold and stretch the
        arm: pulled to the folded rest they jumped 40 deg a cycle with the arm stretched), damped; joints at a limit taken out."""
        if getattr(self, '_rest_az', None) is None:
            p0 = self.fk_jac(self.q_rest, jac=False)[0][:3, 3]
            self._rest_az = float(np.arctan2(p0[1], p0[0]))
        lock = abs(getattr(self, 'lock7', 99.0)) < 9.0
        ref = self.q_rest.copy()
        turn = float(np.arctan2(T[1, 3], T[0, 3])) - self._rest_az
        ref[0] += float(np.arctan2(np.sin(turn), np.cos(turn)))
        q, D = q0.copy(), self.pp_mu * self.pp_D
        for _ in range(self.pp_iters):
            _time.sleep(self.ik_sleep)
            F, J = self.fk_jac(q)
            ep = T[:3, 3] - F[:3, 3]
            if lock:
                J, err, _w = tilt_task(F, J, np.r_[ep, np.cross(F[:3, 2], T[:3, 2])], self.ik_w)
            else:
                err = np.r_[ep, so3_log(T[:3, :3] @ F[:3, :3].T)]
            ep, et = np.clip(err[:3], -0.05, 0.05), np.clip(err[3:], -0.1, 0.1)
            free = np.ones(N, bool)
            free[6] = not lock
            for _k in range(3):
                Jp, Jt = J[:3] * free, J[3:] * free
                pinv = Jp.T @ np.linalg.inv(Jp @ Jp.T + 1e-5 * np.eye(3))
                d0 = pinv @ ep
                Z = (np.eye(N) - pinv @ Jp) * free[:, None]                  # motions that keep the point
                A = np.vstack([self.pp_tilt * Jt @ Z, D[:, None] * Z, self.pp_damp * np.eye(N)])
                b = np.r_[self.pp_tilt * (et - Jt @ d0), D * (ref - q - d0), np.zeros(N)]
                d = d0 + Z @ np.linalg.solve(A.T @ A, A.T @ b)
                out = ((q + d < self.lo) & (d < 0.0) | (q + d > self.hi) & (d > 0.0)) & free
                if not out.any():
                    break
                free &= ~out
            q = np.clip(q + d * min(1.0, 0.08 / max(float(np.abs(d).max()), 1e-9)), self.lo, self.hi)   # one direction, only shorter
        final, _ = self.fk_jac(q, jac=False)
        return q, float(np.linalg.norm(T[:3, 3] - final[:3, 3]))

    def restore_position(self, T, q):
        """21/12/2026: the point last, the tilt gives way. Position and tilt are traded in one weighted step and the null-space step comes
        after it: with a near-vertical tool 60-70 cm out the solution stayed 11 mm from the point (p90 21), 22 mm at 70-76 cm, below the
        2 cm of a 'miss'; the descents ended 1-2 cm aside, a finger on the edge of the 6 cm objects. Here steps of the position alone
        (minimum joint change, joints at a limit taken out) after everything else."""
        for _ in range(self.ik_restore):
            F, J = self.fk_jac(q)
            e = T[:3, 3] - F[:3, 3]
            if float(np.linalg.norm(e)) < 5e-4:
                break
            q = ik_step(J[:3], e, np.ones(3), q, self.lo, self.hi, 1e-5)
        return q

    def null_gradient(self, q, q0):
        g = self.k_null * (self.q_rest - q)
        if self.ns_lim > 0.0:
            b = max(self.ns_band, 1e-3)
            g = g + self.ns_lim * (np.clip((b - (q - self.lo)) / b, 0.0, 1.0) - np.clip((b - (self.hi - q)) / b, 0.0, 1.0))
        if self.ns_wrist > 0.0:
            g[6] += self.ns_wrist * (q0[6] - q[6])
        sk = self._skel
        if self.ns_person > 0.0 and sk is not None and self._pin is not None and self.get_clock().now().nanoseconds * 1e-9 - sk[0] < 0.5:
            pin, m, d, fid, idx, q_full = self._pin
            x = q_full.copy(); x[idx] = q
            pin.framesForwardKinematics(m, d, x)
            for nm in ('fr3_link3', 'fr3_link4', 'fr3_link5', 'fr3_link6', 'fr3_link7'):
                if not m.existFrame(nm):
                    continue
                f_ = m.getFrameId(nm)
                pl = d.oMf[f_].translation
                dv = pl - sk[1]
                dist = np.linalg.norm(dv, axis=1)
                k = int(np.argmin(dist))
                if dist[k] < self.ns_person_m:
                    n_ = dv[k] / max(dist[k], 1e-6)
                    Jl = pin.computeFrameJacobian(m, d, x, f_, pin.LOCAL_WORLD_ALIGNED)[:3, idx]
                    g = g + self.ns_person * (self.ns_person_m - dist[k]) / self.ns_person_m * (Jl.T @ n_)
        return g

    _BONES21 = ((0, 1), (1, 2), (2, 3), (3, 4), (0, 5), (5, 6), (6, 7), (7, 8), (5, 9), (9, 10), (10, 11), (11, 12), (9, 13),
                (13, 14), (14, 15), (15, 16), (13, 17), (0, 17), (17, 18), (18, 19), (19, 20))

    def on_skel(self, msg):
        if len(msg.hand_points) != 21:
            return
        K = np.array([[p.x, p.y, p.z] for p in msg.hand_points], float)
        if not np.all(np.isfinite(K)):
            return
        S = [K] + [K[a] + np.linspace(0, 1, 6)[1:-1, None] * (K[b] - K[a]) for a, b in self._BONES21]
        self._skel = (self.get_clock().now().nanoseconds * 1e-9, np.vstack(S))

    # IK in its own thread (in the 250 Hz loop it made it miss its period).
    def ik_worker(self):
        import time as _t
        while rclpy.ok():
            if not self.ik_once():
                _t.sleep(0.003)

    def ik_once(self):
        """One IK of the newest target (14/11: apart from the thread loop, so that sim_mujoco/twin/follower_bench.py can call it in step)."""
        import time as _t
        T, t_T = self.target, self.target_t
        if T is None or self.ref is None or t_T is self._ik_done:
            return False
        self._ik_done = t_T
        gen = self.goal_gen  # 11/11: a goal solved before a reset (arm moved meanwhile) is thrown away
        seed = self.q_goal if self.q_goal is not None else self.ref[0]
        _t0 = _t.monotonic()
        q_goal, err = self.ik(T, seed)
        self._ik_ms.append(1000.0 * (_t.monotonic() - _t0))  # 14/11: how long the IK takes (the goal is that old when it is used)
        # A goal nearer the target than the present one is taken even if not converged (closest reachable).
        prev = np.inf if self.q_goal is None else float(np.linalg.norm(
            self.fk_jac(self.q_goal, jac=False)[0][:3, 3] - T[:3, 3]))
        # another configuration, not a move: keep the old goal for a moment (a goal of None would stop the arm)
        if self.q_goal is not None and float(np.max(np.abs(q_goal - self.q_goal))) > self.max_goal_jump and self.jump_n < 25:
            self.jump_n += 1
            self.ik_fail += 1
            self.ik_jumps = getattr(self, 'ik_jumps', 0) + 1   # 12/12 diag: misses by configuration jump
            return True
        self.jump_n = 0
        if gen != self.goal_gen:
            return True
        if err < 0.02 or err < prev:
            dq = np.zeros(N)
            if self.v_feedforward > 0.0:
                J = self.fk_jac(q_goal)[1]
                self.J_goal = J
                Jw = J * self.ik_w[:, None]
                dq = np.linalg.solve(Jw.T @ Jw + 1e-3 * np.eye(N), Jw.T @ (self.ik_w * np.r_[self.v_feedforward * self.v_target, self.w_ff * self.w_target if self.tracker in ('velocity', 'direct') else np.zeros(3)]))
                if self.keep_direction:  # all joints scaled together (each clipped on its own bent the path)
                    dq = dq / max(1.0, float(np.max(np.abs(dq) / (0.7 * self.v_max))))
                else:
                    dq = np.clip(dq, -0.7 * self.v_max, 0.7 * self.v_max)
            self.q_goal, self.dq_goal = q_goal, dq
        if err >= 0.02:
            self.ik_fail += 1
            self.ik_err_max = max(getattr(self, 'ik_err_max', 0.0), float(err))   # 12/12 diag: how far the IK stays
        return True

    def _integrate(self, I, e, ki, saturated):
        """Anti-windup integral (see __init__): leak, conditional integration inside the zone, action capped."""
        dt = 1.0 / self.rate
        I = I * np.exp(-dt / self.i_leak) if self.i_leak > 0.0 else I
        if not saturated:
            I = I + np.where(np.abs(e) < self.i_zone, e, 0.0) * dt
        cap = self.i_max / max(ki, 1e-9)
        return np.clip(I, -cap, cap)

    # -- control
    def next_reference(self, goal, dq_goal):
        """One Ruckig step. 6/11 lab: at rest, with differences of 1e-11 rad and 1e-9 rad/s, Ruckig raised 'error in
        step 2' and killed the node. Below numerical noise it is not called; if it still fails the target velocity is
        dropped, then the reference brakes within the acceleration limit: the loop must never stop."""
        q, v, a = self.ref
        # never arrive at a goal so fast that the limit cannot be held
        dq_goal = np.clip(dq_goal, -np.sqrt(2.0 * self.a_max * np.maximum(goal - self.lo, 0.0)),
                          np.sqrt(2.0 * self.a_max * np.maximum(self.hi - goal, 0.0)))
        if (np.max(np.abs(goal - q)) < 1e-6 and np.max(np.abs(v)) < 1e-5
                and np.max(np.abs(a)) < 1e-4 and np.max(np.abs(dq_goal)) < 1e-5):
            return [q, np.zeros(N), np.zeros(N)]
        # Velocity towards a limit capped by what can still be stopped before it (half the acceleration); never under v_floor
        # (Ruckig synchronises the joints: one joint near 0 made all the others crawl).
        v_hi = np.maximum(np.minimum(self.v_max, np.sqrt(self.a_max * np.maximum(self.hi - q, 0.0))), self.v_floor)
        v_lo = np.minimum(-np.minimum(self.v_max, np.sqrt(self.a_max * np.maximum(q - self.lo, 0.0))), -self.v_floor)
        if self.env_margin > 0.0:   # 8/12: inside the FR3 firmware's velocity envelope too (no joint_velocity_violation)
            from franka_experiments.utils.cbf_hard_limits import fr3_velocity_envelope
            up_e, lo_e = fr3_velocity_envelope(q, self.env_margin)
            v_hi = np.maximum(np.minimum(v_hi, up_e), 0.02)
            v_lo = np.minimum(np.maximum(v_lo, lo_e), -0.02)
        self.inp.max_velocity, self.inp.min_velocity = v_hi.tolist(), v_lo.tolist()
        dq_goal = np.clip(dq_goal, v_lo, v_hi)  # Ruckig refuses a target velocity over its limits
        if self.tracker in ('velocity', 'direct'):
            self.inp_v.max_velocity, self.inp_v.min_velocity = v_hi.tolist(), v_lo.tolist()
            self.inp_v.current_position, self.inp_v.current_velocity, self.inp_v.current_acceleration = (
                q.tolist(), v.tolist(), a.tolist())
            e = goal - q
            if self.keep_direction:
                # The correction and the limit velocity scaled as a whole (not per joint): the same Cartesian path, only slower.
                lin = self.k_track * e
                lim = np.sqrt(2.0 * self.a_track * np.abs(e))
                big = np.abs(lin) > 1e-9
                correction = lin * (min(1.0, float(np.min(lim[big] / np.abs(lin[big])))) if big.any() else 1.0)
            else:
                correction = np.sign(e) * np.minimum(self.k_track * np.abs(e), np.sqrt(2.0 * self.a_track * np.abs(e)))
            v_goal = dq_goal + correction
            if self.ki_track > 0.0:
                v_goal = v_goal + self.ki_track * self.I_track
            v_free = v_goal.copy()
            if self.max_tcp > 0.0 and self.J_goal is not None:
                # 7/11 demo: the target stops at 0.5 m/s, but catching up the TCP reached 0.75 m/s in the large motions, and it was frightening. All the joints scaled: the same path, slower
                s_tcp = float(np.linalg.norm(self.J_goal[:3] @ v_goal))
                if s_tcp > self.max_tcp:
                    v_goal = v_goal * (self.max_tcp / s_tcp)
            if self.keep_direction:
                room = np.where(v_goal > 0.0, v_hi, -v_lo)
                over = float(np.max(np.abs(v_goal) / np.maximum(room, 1e-6)))
                if over > 1.0:
                    v_goal = v_goal / over
            self.inp_v.target_velocity = np.clip(v_goal, v_lo, v_hi).tolist()
            self.inp_v.target_acceleration = [0.0] * N
            if self.ki_track > 0.0:
                sat = (not self._fresh) or bool(np.any(np.abs(np.array(self.inp_v.target_velocity) - v_free) > 1e-6))
                self.I_track = self._integrate(self.I_track, e, self.ki_track, sat) if self._fresh else np.zeros(N)
            if self.tracker == 'direct':
                # tracker direct: the velocity goal at once, only the acceleration limited (joints scaled together), no jerk limit.
                dt = 1.0 / self.rate
                vg = np.clip(v_goal, v_lo, v_hi)
                dv = vg - v
                k = min(1.0, float(np.min(self.a_max * dt / np.maximum(np.abs(dv), 1e-12))))
                if self.direct_jerk > 0.0:
                    # direct_jerk_factor > 0: the same with the jerk limited, never more acceleration than can be brought back to zero
                    # before the velocity goal (no overshoot).
                    J = self.a_max * self.direct_jerk
                    a_want = k * dv / dt
                    a_want = np.sign(a_want) * np.minimum(np.abs(a_want), np.sqrt(2.0 * J * np.abs(dv)))
                    a_new = a + np.clip(a_want - a, -J * dt, J * dt)
                    v_new = v + a_new * dt
                    return [q + 0.5 * (v + v_new) * dt, v_new, a_new]
                v_new = v + k * dv
                return [q + 0.5 * (v + v_new) * dt, v_new, (v_new - v) / dt]
            if self.sync_acc:
                # Every joint changes speed in the same time (one joint at its acceleration limit tilted the tool).
                need = np.abs(np.array(self.inp_v.target_velocity) - np.array(self.inp_v.current_velocity)) / self.a_max
                self.inp_v.max_acceleration = (self.a_max * np.clip(need / max(float(np.max(need)), 1e-6), 0.1, 1.0)).tolist()
            try:
                if self.otg_v.update(self.inp_v, self.out_v) in (Result.Working, Result.Finished):
                    return [np.array(self.out_v.new_position), np.array(self.out_v.new_velocity),
                            np.array(self.out_v.new_acceleration)]
            except RuckigError as e:
                self.get_logger().warn(f'Ruckig failed: {str(e).strip().splitlines()[0]}', throttle_duration_sec=1.0)
        for target_v in (dq_goal, np.zeros(N)):
            self.inp.target_velocity = target_v.tolist()
            try:
                if self.otg.update(self.inp, self.out) in (Result.Working, Result.Finished):
                    return [np.array(self.out.new_position), np.array(self.out.new_velocity),
                            np.array(self.out.new_acceleration)]
            except RuckigError as e:
                self.get_logger().warn(f'Ruckig failed: {str(e).strip().splitlines()[0]}', throttle_duration_sec=1.0)
        dt = 1.0 / self.rate
        v_next = v - np.clip(v, -self.a_max * dt, self.a_max * dt)
        return [q + v_next * dt, v_next, np.zeros(N)]

    def adapt_limits(self):
        """The scheduled acceleration (see __init__): w in [0, 1] from the target's speed, up at once, down over adapt_down."""
        fresh = self.target is not None and (self.get_clock().now() - self.target_t).nanoseconds * 1e-9 <= self.target_timeout
        sp = float(np.linalg.norm(self.v_target)) if fresh else 0.0
        w_new = float(np.clip((sp - self.adapt_v[0]) / max(self.adapt_v[1] - self.adapt_v[0], 1e-6), 0.0, 1.0))
        dt = 1.0 / self.rate
        self.adapt_w = w_new if w_new > self.adapt_w else self.adapt_w + (w_new - self.adapt_w) * (1.0 - np.exp(-dt / max(self.adapt_down, 1e-3)))
        self.a_max = self.a_lo + self.adapt_w * (self.a_hi - self.a_lo)
        self.a_track = 0.5 * self.a_max
        self.inp_v.max_acceleration, self.inp_v.max_jerk = self.a_max.tolist(), (self.a_max * self.track_jerk).tolist()
        self.inp.max_acceleration, self.inp.max_jerk = self.a_max.tolist(), (self.a_max * self.jerk_factor).tolist()

    def step(self):
        if self.q_meas is None or self.ref is None:
            return
        if self.a_hi is not None:
            self.adapt_limits()
        if self.lockstep:
            self.ik_once()
        if (self.get_clock().now().nanoseconds * 1e-9 if self.lockstep else _time.monotonic()) - self.q_t > 0.05:  # no joints from the driver (controller stopped): do not wind up
            self.ref, self.q_goal = [self.q_meas.copy(), np.zeros(N), np.zeros(N)], None
            self.I_track[:], self.I_pos[:] = 0.0, 0.0
            self.hold_p, self.hold_t, self.hold_q = None, 0.0, None
            self._fb1, self._fb2 = np.zeros(N), np.zeros(N)
            self.cmd.publish(Float64MultiArray(data=(-self.qd_meas / 0.2).tolist()))   # brake (no joints: no reference)
            return
        now = self.get_clock().now()
        fresh = self.target is not None and (now - self.target_t).nanoseconds * 1e-9 <= self.target_timeout
        self._fresh = fresh
        goal = self.q_goal if (fresh and self.q_goal is not None) else self.ref[0]
        self.inp.current_position, self.inp.current_velocity, self.inp.current_acceleration = (
            self.ref[0].tolist(), self.ref[1].tolist(), self.ref[2].tolist())
        self.inp.target_position = goal.tolist()
        dq_goal = self.dq_goal if (fresh and self.q_goal is not None) else np.zeros(N)
        if self.hold_enter > 0.0:
            if not (fresh and self.q_goal is not None):
                self.hold_p, self.hold_t, self.hold_q = None, 0.0, None
            else:
                p_t, sp = self.target[:3, 3], float(np.linalg.norm(self.v_target))
                wt = float(np.linalg.norm(self.w_target))
                if self.hold_p is None:
                    Fr = self.fk_jac(self.ref[0], jac=False)[0]
                    # Near in orientation too, else a hold entered with the wrist still turning never left.
                    near = (float(np.linalg.norm(Fr[:3, 3] - p_t)) < self.hold_enter
                            and float(np.linalg.norm(so3_log(self.target[:3, :3] @ Fr[:3, :3].T))) < self.hold_exit_rot)
                    self.hold_t = self.hold_t + 1.0 / self.rate if (sp < self.hold_v and wt < self.hold_w_exit and near) else 0.0
                    if self.hold_t >= self.hold_time:
                        self.hold_p, self.hold_R = p_t.copy(), self.target[:3, :3].copy()
                        self.hold_q = self.q_goal.copy() if (self.hold_anchor and self.q_goal is not None) else None
                        self.holds += 1
                elif (float(np.linalg.norm(p_t - self.hold_p)) > self.hold_exit or sp > self.hold_v_exit or wt > self.hold_w_exit
                      or float(np.linalg.norm(so3_log(self.target[:3, :3] @ self.hold_R.T))) > self.hold_exit_rot):
                    self.hold_p, self.hold_t, self.hold_q = None, 0.0, None
            if self.hold_p is not None and self.tracker in ('velocity', 'direct'):
                goal, dq_goal = (self.hold_q.copy() if self.hold_q is not None else self.ref[0].copy()), np.zeros(N)
                self.inp.target_position = goal.tolist()
        self.inp.target_velocity = dq_goal.tolist()
        self.inp.target_acceleration = [0.0] * N
        self.ref = self.next_reference(goal, dq_goal)
        lag = float(np.max(np.abs(self.ref[0] - self.q_meas)))
        # the arm's own speed (13/11 lab: pose_server moving the arm with the trajectory controller printed this ERROR every second)
        arm_v = 0.0
        if getattr(self, '_q_prev', None) is not None and self.q_t > self._q_prev[1]:
            arm_v = float(np.max(np.abs(self.q_meas - self._q_prev[0]))) / (self.q_t - self._q_prev[1])
        self._q_prev = (self.q_meas.copy(), self.q_t)
        if lag <= self.max_lag:
            self._resets = 0
        if lag > self.max_lag:  # the arm is not following the reference (stopped, blocked): restart from where it is
            # The same reset over and over with the arm still = the trajectory controller holding a pose: logged every 30 s.
            self._resets = getattr(self, '_resets', 0) + 1 if arm_v <= 0.05 else 0
            if arm_v > 0.05:  # moved by another controller (pose_server): not an error, the reference rides on the arm
                self.get_logger().info('the arm is moved by another controller: the reference follows it', throttle_duration_sec=10.0)
            elif self._resets > 3:
                self.get_logger().info(f'the arm is held at a pose by another controller ({1000 * lag:.0f} mrad from the follow target): waiting',
                                       throttle_duration_sec=30.0)
            else:
                self.get_logger().error(f'reference {1000 * lag:.0f} mrad from the arm: reset to the arm, stop',
                                        throttle_duration_sec=1.0)
            self.ref = [self.q_meas.copy(), np.zeros(N), np.zeros(N)]
            self.q_goal = None
            self.goal_gen += 1
            self.I_track[:], self.I_pos[:] = 0.0, 0.0
            self.hold_p, self.hold_t, self.hold_q = None, 0.0, None
        e_pos = self.ref[0] - self.q_meas
        v = self.ref[1] + self.k_pos * e_pos            # the velocity the arm should have now (checked against the Cartesian cap)
        if self.ki_pos > 0.0:
            v = v + self.ki_pos * self.I_pos
            self.I_pos = self._integrate(self.I_pos, e_pos, self.ki_pos, bool(np.any(np.abs(v) > self.v_max)))
        v = np.clip(v, -self.v_max, self.v_max)
        scale = 1.0
        # TCP, finger tips and D405 speeds from J q_dot; over cart_speed_max_m_s the whole command is scaled down, well under
        # the controller's HRC limit (its stops came at 0.45-0.52 m/s).
        if self.cart_vmax > 0.0:
            F, J = self.fk_jac(self.q_meas)
            tw = J @ v
            lin, ang = tw[:3], tw[3:]
            Rt = F[:3, :3]
            sp = [float(np.linalg.norm(lin))] + [float(np.linalg.norm(lin + np.cross(ang, Rt @ r))) for r in self.cart_points]
            top = max(sp)
            if top > self.cart_vmax:
                scale = self.cart_vmax / top
                self.cart_scaled += 1
        # FR3: the acceleration the torque controller integrates (see the module docstring); over the Cartesian cap the
        # reference velocity is scaled down and the acceleration brakes towards it
        fb = self.kd_ref * (scale * self.ref[1] - self.qd_meas) + self.kp_ref * e_pos
        if self.fb_hz > 0.0:
            a_fb = 1.0 - np.exp(-2.0 * np.pi * self.fb_hz / self.rate)
            self._fb1 = self._fb1 + a_fb * (fb - self._fb1)
            self._fb2 = self._fb2 + a_fb * (self._fb1 - self._fb2)
            fb = self._fb2
        acc = self.ref[2] + fb
        acc = np.clip(acc, -A_MAX, A_MAX)
        self.cmd.publish(Float64MultiArray(data=acc.tolist()))

    def log(self):
        if self.q_meas is not None and self.ref is not None:
            self.get_logger().info(f'tracking |ref - q| {1000 * np.max(np.abs(self.ref[0] - self.q_meas)):.1f} mrad, '
                                   f'|v_ref| {np.max(np.abs(self.ref[1])):.2f} rad/s, IK misses {self.ik_fail}' + (f', holds {self.holds}' if self.hold_enter > 0.0 else '')
                                   + (f', IK {np.median(self._ik_ms):.1f} ms (p90 {np.percentile(self._ik_ms, 90):.1f}, {len(self._ik_ms) / 2.0:.0f}/s)' if self._ik_ms else '')
                                   + (f', HRC speed cap {self.cart_scaled} cycles' if self.cart_scaled else '')
                                   + (f', IK jumps {getattr(self, "ik_jumps", 0)}, IK err max {100 * getattr(self, "ik_err_max", 0.0):.1f} cm' if self.ik_fail else ''), throttle_duration_sec=2.0)
            self.ik_fail = 0
            self.ik_jumps, self.ik_err_max = 0, 0.0
            self.cart_scaled = 0
            self._ik_ms = []


def main(args=None):
    run_node(RuckigFollower, args=args)


if __name__ == '__main__':
    main()
