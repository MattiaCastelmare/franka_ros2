#!/usr/bin/env python3
"""Grasp executor of grasp_method:=improved (robot_handover.launch.py, parameters in config/grasp_improved.yaml;
scripts/handover_grasp.py stays the base method): grasp executor with a predictable motion, waiting on a lost grasp.

The executor of handover_grasp.py with four changes, everything else inherited (commander, gripper, IK, phases):

  start     the observer's approach stays valid while the hand holds the object and has not retreated (not only
            APPROACH_HOLD_S): a person who brought the object and waits still is a person who offers it
  view      PREGRASP before a grasp: one pregrasp from the hand, chosen once (the reachable candidate nearest the
            arm's joints) and then only moved with the palm; the orientation turns with the progress of the motion,
            it does not switch between looking at the object and the pregrasp
  lock      the first grasp whose pregrasp and grasp are reachable with joints 1-6 within max_joint_change_rad of
            the present ones is locked: its orientation stays, its position moves with the object as the pose node
            sees it (micro-movements, _grasp_cb)
  wait      no grasp from the pose node for approach_lost_s, or the hand not trusted: the arm stops where it is and
            waits up to grasp_wait_s; grasps back: the motion goes on from there; else home. Home also on the
            observer's RETREATING
"""

import numpy as np
import pinocchio as pin
from scipy.spatial.transform import Rotation

from franka_experiments.utils.kinematics import compute_arm_jacobian, so3_log
from franka_experiments.utils.node_runtime import run_node_main
from franka_experiments.nodes.pentagon_qddot_commander import PentagonQddotCommander
from geometry_msgs.msg import PoseStamped, WrenchStamped
from sensor_msgs.msg import JointState
from franka_msgs.msg import HandObjectState, HandTrackingRaw
from std_msgs.msg import Float32MultiArray
from handover_grasp import GraspExecutor


STALL_PROGRESS_M = 0.005
PALM_APPROACH_TOL = 0.008


class WaitExecutor(GraspExecutor):

    def __init__(self):
        super().__init__()
        par = lambda n, v: self.declare_parameter(n, v).value
        self.max_dq = float(par('max_joint_change_rad', 0.8))   # joints 1-6, current -> pregrasp and grasp
        self.wait_s = float(par('grasp_wait_s', 1.5))
        # 12/11: the KUKA's offer rule (see desired_position, HOME): 0 = off
        self.offer_zone_m, self.offer_still_s = float(par('offer_zone_m', 0.0)), float(par('offer_still_s', 0.4))
        self.offer_still_m_s, self.offer_retract_m_s = float(par('offer_still_m_s', 0.15)), float(par('offer_retract_m_s', 0.20))
        self.overshoot_m = float(par('approach_overshoot_m', 0.0))  # APPROACH reference beyond the grasp
        # grasp check on the fingers (franka_gripper joint states on the robot): closed below empty_m = nothing
        # between the pads -> open, back to PREGRASP, retry with the newest grasp (not home)
        self.empty_m = float(par('empty_width_m', 0.004))
        self._fingers = None
        self.create_subscription(JointState, '/NS_1/joint_states', self._on_fingers, 10)
        # contact check in APPROACH (before the close): the external force on the robot (franka_robot_state_broadcaster,
        # O_F_ext_hat_K) above contact_force_n = the fingers or the hand hit the object or the table: stop, back to
        # PREGRASP, and the grasps within same_m / 30 deg of this one are skipped for ban_s
        self.contact_n = float(par('contact_force_n', 15.0))
        self.ban_s = float(par('contact_ban_s', 5.0))
        # admittance in APPROACH: the force perpendicular to the approach moves the goal with it, v = F / B (B in N s/m,
        # 0 = off), up to adm_max_m: the pads slide off an edge they touch instead of pushing on it
        self.adm_b = float(par('admittance_damping_ns_m', 0.0))
        self.adm_max = float(par('admittance_max_m', 0.02))
        self._adm = np.zeros(3)
        self._fvec = np.zeros(3)
        # the locked grasp follows the object's tremor (sim 30/10: 1.6 cm rms of a real waiting hand, 4/16 held): the APPROACH
        # goal and the reach test use the lock low-passed with this time constant [s] (0 = off): the slow motion is tracked, the
        # tremor is left to the grip's tolerance
        self.smooth_tau = float(par('lock_smooth_s', 0.0))
        self._ps = None
        # predictive APPROACH (constant-velocity prediction over the last 5 cm): the goal leads the grasp by lead_s x its velocity
        # (EMA ~0.15 s of the grasp messages = D405 flow / main camera palm motion), up to 3 cm; 0 = off
        self.lead_s = float(par('approach_lead_s', 0.0))
        # closing tolerance per direction of the grasp frame (z approach, y closing): along the closing axis the free space
        # between the open fingers (gripper_open_m) and the object (grasp width) minus close_margin_m on each side, at least
        # reach_tol_m; along the approach approach_tol_m (pads ~4 cm long); sideways reach_tol_m. 0 = the old spherical test
        self.width_tol = bool(par('width_tolerance', False))
        self.weak_ratio = float(par('weak_close_ratio', 0.0))  # 0: only an empty gripper is retried (see _weak_m)
        # 11/11: fingers closed on less than this share of the object piece the pose node saw between them (/handover/grasp_extent,
        # pose node publish_extent:=true) are a grasp on an edge: retried as an empty one. 0: off (the extent is only logged)
        self.weak_extent_ratio = float(par('weak_extent_ratio', 0.0))
        self._ext = None
        self.weak_max, self._weak_n = int(par('weak_max', 2)), 0
        self.create_subscription(Float32MultiArray, '/handover/grasp_extent', self._extent_cb, 10)
        self.open_m = float(par('gripper_open_m', 0.08))
        self.close_margin = float(par('close_margin_m', 0.005))
        self.approach_tol = float(par('approach_tol_m', 0.02))
        self._width = None
        # stalled approach (sim 31/10: the TCP stuck 3.6 cm from the reference for 10 s, the pads against the hand or the object): with
        # no progress for stall_s and the object already between the open fingers (sideways and closing within the width tolerance,
        # approach error < stall_approach_m), close there instead of pushing; 0 = off
        self.stall_s = float(par('stall_close_s', 0.0))
        self.stall_approach = float(par('stall_approach_m', 0.045))
        self._stall = None
        self._pv_last, self._pv = None, np.zeros(3)
        # grasps the arm cannot reach (IK / joint limit / manipulability / joint change) go to the pose node, which skips them for a
        # few seconds and publishes the next best: the pose node ranks by score and knows nothing of the arm (sim 30/10: the same
        # unreachable grasp republished 8 times, no lock for 10 s)
        self._reported = None
        self._rej_pub = self.create_publisher(PoseStamped, '/handover/grasp_rejected', 10)
        # diagnosis (10/11): the grasp the gripper is closing on, at the CLOSE: against the TCP = the execution error
        self._lock_pub = self.create_publisher(PoseStamped, '/handover/grasp_lock', 10)
        self._force, self._banned = 0.0, None
        self.create_subscription(WrenchStamped, '/franka_robot_state_broadcaster/external_wrench_in_base_frame',
                                 self._on_wrench, 10)
        self.same_m, self.same_cos = 0.03, np.cos(np.radians(30.0))
        self._offer = False          # approach seen, object still in the hand, no retreat since
        self._lock = None            # dict: p (grasp), R, palm (palm at the last update), t (last update)
        self._view = None            # dict: n (direction from the palm), d, R, p0, R0 (start of the motion)
        self._wait_t = None          # grasp or hand lost since
        self._last_msg = None        # (source_stamp, position) of the last grasp message
        self.lock_match_deg = float(par('lock_match_deg', 0.0))  # opt-in full-orientation validation
        # manipulability-aware IK and posture (Yang et al., ICRA 2022, MPC handovers: a grasp is worth the manipulability of its best
        # IK solution, the arm is driven in joint space): at the lock, ik_opt_iters steps up the manipulability gradient in the
        # null space of the TCP pose (the 7th joint), and with posture_guide the commander's null-space target (_q_home) is that
        # solution in PREGRASP / APPROACH instead of the start posture. sim 31/10: the arm sat 2-8 cm from reachable grasps
        # (IK ok, joints 30 deg from limits) at manipulability 0.026, where the commander's damping (manip_thr 0.05) grows
        self.ik_opt_iters = int(par('ik_opt_iters', 0))
        self.posture_guide = bool(par('posture_guide', False))
        # adaptive pregrasp: pregrasp_m back along the approach, or the first of these shorter distances that the arm reaches. sim
        # 31/10: 72 of 80 rejected grasps were rejected for the PREGRASP (r 0.24-0.36 m from the base, the arm folded: no IK, joint
        # limits, low manipulability), the grasp itself reachable; side approaches towards the hand put it next to the base
        self.pregrasp_short = [float(d) for d in par('pregrasp_short_m', [0.0]) if d > 0.0]
        self._q_home0 = None
        self._blend = None
        self._backing = False  # after an empty close: back up the approach before a new grasp
        # ablation: rules of 31/10 that can be switched off by name: palm_tol (close within 8 mm, no overshoot towards a palm), narrow
        self.off = set(filter(None, str(par('rules_off', '')).split(',')))
        # object size seen whole by the main camera (/handover/hand_object dimensions): on an upturned palm a grasp opening less
        # than the object's smaller horizontal size (the middle of the three, when it fits the gripper) is not locked. The pose
        # node filters its new grasps the same way, but its republished (moved) grasps came through (sim 31/10: a 1.6 cm pinch of
        # the 6 cm mouse locked)
        self._dims = None
        self.create_subscription(HandObjectState, '/handover/hand_object', self._on_hand_object, 10)
        self.ik_joint_weight = float(par('ik_joint_weight', 0.01))
        # 10/11 (full sim, 16 runs: half of the dropped bottle / box / cup hand-overs were closed on a grasp 3-8 cm / 20-50 deg
        # from the node's last one; the lock is the first reachable grasp, seen from the start pose, where the choice is worst):
        # - relock_s > 0: in PREGRASP, and in APPROACH farther than relock_min_m from the grasp, a different grasp published
        #   without interruption for relock_s (>= 3 messages, the pose node's hysteresis already holds its choice) replaces
        #   the lock if the arm reaches it; at most relock_max times per hand-over
        # - lock_refine: a new grasp within 3 cm / 30 deg (full orientation, either flip) of the lock also gives it its
        #   orientation (before: the position only), while farther than relock_min_m
        # - lock_view_m > 0: no first lock before the TCP is within lock_view_m of the view pose, or lock_view_s into PREGRASP
        self.relock_s = float(par('relock_s', 0.0))
        self.relock_max = int(par('relock_max', 2))
        self.relock_min_m = float(par('relock_min_m', 0.08))
        self.lock_refine = bool(par('lock_refine', False))
        self.lock_view_m = float(par('lock_view_m', 0.0))
        # 15/11 (paper protocol in our framework: one grasp of the net at the standoff, executed straight while the hand stays still with
        # its natural noise): once locked, the grasp moves with the tracked palm (the object is in that hand) instead of needing new
        # matching grasps from the node; lost only when the hand is lost. Off by default
        self.lock_follow_palm = bool(par('lock_follow_palm', False))
        # 15/11: lock only grasps whose IK keeps every joint at least this far from its limit [rad] (twin with the real bags' hands:
        # 11 of 26 trials ended in the FR3 envelope reflex with joint 2 at -1.5..-1.78 or joint 4 at -2.7..-3.0, the arm folded). 0 = off
        self.ik_limit_margin = float(par('ik_limit_margin_rad', 0.0))
        # 16/11 (why the nets miss 90 % in our framework: the arm following the hand ends near joint 2 / joint 4 limits -> FR3 envelope
        # reflex, 12-42 % of the trials with a moving hand): (1) the view pose is chosen also for the room of every joint from its limits:
        # cost = joint change + view_comfort_w x max(0, comfort_m - room) / comfort_m (room = smallest distance of a joint from its
        # limit in the IK solution); (2) while following the hand before the lock, a view target whose IK leaves less than
        # follow_min_room_rad is not followed further (the arm waits where it is comfortable, as the KUKA follower at its limits). 0 = off
        self.view_comfort_w = float(par('view_comfort_w', 0.0))
        self.comfort_m = float(par('comfort_room_rad', 0.4))
        self.follow_min_room = float(par('follow_min_room_rad', 0.0))
        self._follow_chk = (-1.0, True)
        self._palm_ref = None
        self.lock_view_s = float(par('lock_view_s', 2.0))
        self._alt, self._relocks = None, 0
        # - commit_n > 0 (as the KUKA's utils/grasp_commit.py, 8/11, that the user liked in the lab): the first lock is not the
        #   first reachable grasp but the medoid of commit_n grasps of different frames within commit_window_s that agree
        #   (3 cm relative to the palm, commit_deg, either flip); until then the arm goes on to the view pose without turning
        #   to a grasp. After commit_timeout_s in PREGRASP without agreement: the newest grasp, as before
        self.commit_n = int(par('commit_n', 0))
        self.commit_window_s = float(par('commit_window_s', 1.0))
        self.commit_deg = float(par('commit_deg', 20.0))
        self.commit_timeout_s = float(par('commit_timeout_s', 4.0))
        self.refine_alpha = float(par('lock_refine_alpha', 0.2))
        # - lock_min_score > 0: the first lock waits for a grasp the evaluator is sure of (GraspPose.score). Dumps of 10/11 rolled out
        #   in env2, 290 frames: the node's choice with score >= 0.9 (68 % of the frames) held 0.98, below 0.9 it held 0.49. The
        #   threshold holds for lock_score_hold_s from the start of PREGRASP, then falls linearly to lock_score_floor at
        #   lock_score_decay_s, then any grasp (no hand-over is refused for a low score). A relock needs a score higher than the
        #   lock's by relock_gain
        self.lock_min_score = float(par('lock_min_score', 0.0))
        self.lock_score_hold_s = float(par('lock_score_hold_s', 2.0))
        self.lock_score_decay_s = float(par('lock_score_decay_s', 4.5))
        self.lock_score_floor = float(par('lock_score_floor', 0.5))
        self.relock_gain = float(par('relock_gain', 0.15))
        # - lock_late_best_s > 0 (10/11 night): past lock_score_decay_s the lock no longer takes the first grasp that comes, but one
        #   whose score is within 10 % of the best of the last lock_late_best_s seconds (capped at lock_score_floor), for at most
        #   lock_late_wait_s more. The score of an unsure object jumps from frame to frame (0.73, 0.36, 0.13, 0.05 in 4 s on the
        #   sponge); 228 hand-overs of never-seen objects: locks below 0.3 held 3/18, 0.6-0.8 15/17.
        self.lock_late_best_s = float(par('lock_late_best_s', 0.0))
        # 7/12/2026 (H2R bench, relook=10: with the 30 frames of the approach the share of scenes whose best consensus stays < 0.5
        # fell from 11.2 to 7.7 %): relook_s > 0: at the view pose with no lock for relook_s and every grasp published there below
        # relook_score, the D405 goes once to the next reachable view direction (> 15 deg from the first) and looks again. 0 = off
        self.relook_s = float(par('relook_s', 0.0))
        self.relook_score = float(par('relook_score', 0.7))
        self._relook = None   # (time the view pose was reached, best score seen there, done)
        # 8/12 (twin T2: the relook fired at once, 'best score 0.00', before the first D405 grasp had come at the view pose): the
        # relook clock starts only after relook_min_grasps grasp messages at the view pose
        self.relook_min_grasps = int(par('relook_min_grasps', 3))
        # 8/12 (twin: FR3 reflexes with links 5-6 on the offered cup, 100-214 N): lock_obj_clear_m > 0: no lock whose pregrasp /
        # grasp IK puts links 3-6 within this distance of the object (a sphere at its centre, radius half its largest side). 0 = off
        self.lock_obj_clear_m = float(par('lock_obj_clear_m', 0.0))
        self._obj_c = None
        # 8/12 (the user: the arm guard must slow down / stop / back off the arm, not nudge the gripper): arm_guard_mode 2: the
        # clearance of links 3-8 from the hand skeleton (and of links 3-6 from the object sphere, before the lock and backing out)
        # scales the step: free beyond arm_guard_slow_m, stopped at arm_guard_m, below it 5 mm back per step. 1 = the 7/12 nudge
        self.arm_guard_mode = int(par('arm_guard_mode', 1))
        self.arm_guard_slow_m = float(par('arm_guard_slow_m', 0.06))
        # 7/12/2026 (HandoverSim, HS_ARM_GUARD=1 HS_ARM_SRC=skel: the contacts with the hand came from the ARM, link 5 and the wrist
        # camera, while the robot looked or backed out, 25 -> 6-11 of 144 scenes): arm_guard_m > 0: before every motion step in
        # PREGRASP / APPROACH / RETREAT / RETURN the control points along links 3-8 and the hand body (a radius each, not the fingers)
        # against the main camera's hand skeleton (/handover/hand_tracking_raw: 21 points + bones every ~1 cm, 12 mm thicker); within
        # arm_guard_m the step does not come closer: 1 cm away from the nearest hand point instead. 0 = off
        self.arm_guard_m = float(par('arm_guard_m', 0.0))
        self._skel, self._arm_guard_n = None, 0
        if self.arm_guard_m > 0.0:
            self.create_subscription(HandTrackingRaw, '/handover/hand_tracking_raw', self._on_skel, 10)
            self._guard_frames = [(n, r) for n, r in (('fr3_link3', 0.07), ('fr3_link4', 0.07), ('fr3_link5', 0.07), ('fr3_link6', 0.06),
                                                      ('fr3_link7', 0.06), ('fr3_link8', 0.05), ('fr3_hand', 0.05))
                                  if self.pin_model.existFrame(n)]
            self._guard_ids = [(self.pin_model.getFrameId(n), r) for n, r in self._guard_frames]
            self.get_logger().info(f'arm guard: {len(self._guard_ids)} control frames, {self.arm_guard_m * 100:.0f} cm from the hand '
                                   f'skeleton')
        self.lock_late_wait_s = float(par('lock_late_wait_s', 3.0))
        self._score_hist = []
        # - lock_snap_approach false: in APPROACH the lock no longer jumps to a new grasp within 3 cm / 30 deg (it still moves with
        #   the object). Full sim 10/11, the can lying on the palm: the node chose the middle (|z| < 2 cm in 97 % of the frames from
        #   0.22 m on), the gripper closed 5-6 cm away at its end, 2 cm lower: near the object the D405 sees a part of it (frames
        #   cut by the image border decide after cut_fallback_s), the grasps move to the visible part and the lock followed
        #   them 3 cm at a time. A snap also needs a score not lower than the lock's by more than snap_score_drop
        self.lock_snap_approach = bool(par('lock_snap_approach', True))
        self.snap_score_drop = float(par('snap_score_drop', 1.0))
        self._score, self._lock_score = 0.0, 0.0
        self._buf = []
        # towards a palm: close within palm_tol_m of the grasp depth (8 mm before: the mouse, 3.5 cm thick, was closed 0.5-1.3 cm
        # above the published grasp, the pads mostly over its top, 15 of 17 failures dropped), or after palm_dwell_s within the
        # old 8 mm without getting there (the hand's sway, the arm's lag); 0 = no dwell rule
        self.palm_tol = float(par('palm_tol_m', PALM_APPROACH_TOL))
        self.palm_dwell_s = float(par('palm_dwell_s', 0.0))
        self._dwell_t = None
        # every approach (full sim 10/11, 55 hand-overs: the TCP was 7-24 mm short of the locked grasp at the CLOSE, the close fired
        # at approach_tol_m 2 cm with the pads' centre 1.85 cm behind the TCP: the object at the fingertips): with a smaller
        # approach_tol_m, close_dwell_s closes anyway after this long within close_outer_m (the arm stuck short of it)
        self.close_dwell_s = float(par('close_dwell_s', 0.0))
        self.close_outer = float(par('close_outer_m', 0.02))
        # start as the KUKA follow node (look_d455_hits): the object seen in the hand in start_object_frames frames in a row
        self.start_frames = int(par('start_object_frames', 1))
        self._obj_run = 0
        # the tool turns with a critically damped third-order filter on the rotation error, the angular speed capped at
        # rot_rate (the KUKA follow node, rot_omega 3 rad/s): no step in the angular velocity; 0 = constant rate as before
        self.rot_omega = float(par('rot_omega', 0.0))
        self._w_t, self._al_t = np.zeros(3), np.zeros(3)
        # after a lock the goal goes from the view pose to the grasp's pregrasp over lock_blend_s (smoothstep): the look and the
        # way to the pregrasp are one motion (the user, 10/11); 0 = the goal jumps to the pregrasp
        self.lock_blend_s = float(par('lock_blend_s', 0.0))  # best IK solution: manipulability - this x joint change [rad]
        # the turn of the reference given to the controller as desired angular velocity (10/11: without it the arm was 11-17 deg
        # behind the reference at the close, 164 full-sim hand-overs); False = as before
        self.rot_ff = bool(par('rot_feedforward', False))
        # the lock's position no longer jumps to a new grasp within 3 cm on the way to the pregrasp either (10/11: replayed in the
        # training env, the first lock held 0.90, the lock as it was at the close 0.82, 497 hand-overs: the position of another
        # grasp under the rotation of the first); True = as before
        self.lock_snap_pregrasp = bool(par('lock_snap_pregrasp', True))
        # PREGRASP -> APPROACH and the close also wait for the arm (not only the reference) within this angle of the reference;
        # the close goes ahead anyway after rot_track_wait_s in APPROACH; 0 = off
        self.rot_track = np.radians(float(par('rot_track_deg', 0.0)))
        self.rot_track_wait_s = float(par('rot_track_wait_s', 2.5))

    def _object_cb(self, msg):
        super()._object_cb(msg)
        self._obj_run = self._obj_run + 1 if self._object else 0

    def _turn_towards(self, R_goal, dt):
        if self.rot_omega <= 0.0:
            R0 = self._R_des.copy()
            angle = super()._turn_towards(R_goal, dt)
            if self.rot_ff and dt > 0.0:
                self._w_des[:] = Rotation.from_matrix(self._R_des @ R0.T).as_rotvec() / dt
            return angle
        R_now = Rotation.from_matrix(self._R_des)
        e = (Rotation.from_matrix(R_goal) * R_now.inv()).as_rotvec()
        angle = float(np.linalg.norm(e))
        if dt > 0.0:
            w = self.rot_omega
            jr = w ** 3 * e - 3.0 * w * w * self._w_t - 3.0 * w * self._al_t
            self._al_t = self._al_t + jr * dt
            self._w_t = self._w_t + self._al_t * dt
            sw = float(np.linalg.norm(self._w_t))
            if sw > self.rot_rate:
                self._w_t *= self.rot_rate / sw
            self._R_des[:] = (Rotation.from_rotvec(self._w_t * dt) * R_now).as_matrix()
            self._R_des_nom[:] = self._R_des
            if self.rot_ff:
                self._w_des[:] = self._w_t
        return angle

    def _arm_turned(self):
        return self.rot_track <= 0.0 or float(np.linalg.norm(self._e_rot)) < self.rot_track

    def _on_hand_object(self, msg):
        d = np.array([msg.dimensions.x, msg.dimensions.y, msg.dimensions.z])
        self._dims = np.sort(d) if msg.object_present and np.all(np.isfinite(d)) and d.min() > 0.0 else None
        c = np.array([msg.object_centroid_3d.x, msg.object_centroid_3d.y, msg.object_centroid_3d.z])
        # 8/12: the object's centre (main camera) for lock_obj_clear_m and the arm guard's object term
        self._obj_c = (self._now(), c) if msg.object_present and np.all(np.isfinite(c)) and np.linalg.norm(c) > 0.05 else None

    def _too_narrow(self):
        """The grasp to lock opens less than 0.9 x the smaller horizontal size of an object resting on an upturned palm."""
        if self._dims is None or self._width is None or self._normal is None:
            return False
        if self._normal[2] / max(np.linalg.norm(self._normal), 1e-9) < np.cos(np.radians(35.0)):
            return False
        side = self._dims[1]
        return side <= self.open_m - 0.008 and self._width < 0.9 * side

    def _report_rejected(self, p, R):
        msg = PoseStamped()
        msg.header.stamp, msg.header.frame_id = self.get_clock().now().to_msg(), 'base'
        msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = map(float, p)
        qx, qy, qz, qw = Rotation.from_matrix(R).as_quat()
        msg.pose.orientation.x, msg.pose.orientation.y, msg.pose.orientation.z, msg.pose.orientation.w = map(float, (qx, qy, qz, qw))
        self._rej_pub.publish(msg)

    def _publish_lock(self, p, R):
        msg = PoseStamped()
        msg.header.stamp, msg.header.frame_id = self.get_clock().now().to_msg(), 'base'
        msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = map(float, p)
        qx, qy, qz, qw = Rotation.from_matrix(R).as_quat()
        msg.pose.orientation.x, msg.pose.orientation.y, msg.pose.orientation.z, msg.pose.orientation.w = map(float, (qx, qy, qz, qw))
        self._lock_pub.publish(msg)

    def _fresh_grasp(self, max_age=None):
        g = super()._fresh_grasp(max_age)
        if g is None and self._grasp is not None and max_age is None and self._ik_cache.get(self._grasp_source) \
                and self._reported != self._grasp_source:
            self._reported = self._grasp_source
            self._report_rejected(self._grasp[0], self._grasp[1])
        return g

    def _on_wrench(self, msg):
        f = msg.wrench.force
        self._fvec += 0.5 * (np.array([f.x, f.y, f.z]) - self._fvec)  # low pass, ~2 samples
        self._force = float(np.linalg.norm(self._fvec))

    def _on_fingers(self, msg):
        w = [p for n, p in zip(msg.name, msg.position) if 'finger' in n]
        if w:
            self._fingers = float(sum(w))

    def _start_trajectory(self, js, capture_home=True):
        """handover_qddot_commander overrides _start_trajectory(js) without capture_home, which the Pentagon
        singularity recovery passes (TypeError, commander dead, sim 29/10): same start, keyword accepted."""
        PentagonQddotCommander._start_trajectory(self, js, capture_home=capture_home)
        if capture_home or self._q_home0 is None:
            self._q_home0 = self._q_home.copy()  # the start posture, the null-space target outside PREGRASP / APPROACH
        self._hold_position = self._current_ee_position(js).copy()
        self._path = self._handover_path
        self._approach_span = 0.0
        self.get_logger().info(f'Handover control started. Hold={self._hold_position.tolist()}')

    # ------------------------------------------------------------ IK with the solution
    def _pose_error(self, q, p, R):
        m, d = self.pin_model, self._ik_data
        J = compute_arm_jacobian(m, d, q, self.ee_frame_id, self._pin_joint_ids)
        pin.updateFramePlacement(m, d, self.ee_frame_id)
        T = d.oMf[self.ee_frame_id]
        return J, np.r_[p - T.translation, so3_log(R @ T.rotation.T)]

    def _manip(self, q):
        J = compute_arm_jacobian(self.pin_model, self._ik_data, q, self.ee_frame_id, self._pin_joint_ids)
        return float(np.sqrt(max(np.linalg.det(J @ J.T), 0.0)))

    def ik_check(self, p, R):
        """The node's reachability test with ik_solve (ik_opt_iters > 0: several starts, best manipulability), else the node's."""
        if self.ik_opt_iters <= 0:
            return super().ik_check(p, R)
        why = self.ik_solve(p, R, optimize=True)[1]
        g = self._grasp[0] if self._grasp is not None else None
        if why is not None and g is not None and np.linalg.norm(p - g) > 1e-3:  # a pregrasp: a shorter one on the same line
            for d in self.pregrasp_short:
                if self.ik_solve(g - d * R[:, 2], R, optimize=True)[1] is None:
                    return None
        if why is not None:  # which target and where: the pregrasp lies pregrasp_m back along the approach
            what = 'grasp' if self._grasp is not None and np.linalg.norm(p - self._grasp[0]) < 1e-3 else 'pregrasp'
            why += f' ({what} at r {np.linalg.norm(p[:2]):.2f} m, z {p[2]:.2f} m, approach {np.round(R[:, 2], 1).tolist()})'
        return why

    def _ik_seeds(self, p):
        """Start postures: the present joints, the start posture, the start posture with joint 1 turned towards p (a DLS from
        the present joints alone stopped short of grasps that need a large wrist turn: 'out of reach', sim 31/10)."""
        qi = self._ik_q_ids
        seeds = [self._q_full.copy()]
        if self._q_home0 is not None or self._q_home is not None:
            h = self._q_full.copy()
            h[qi] = self._q_home0 if self._q_home0 is not None else self._q_home
            seeds.append(h)
            h2 = h.copy()
            h2[qi[0]] = np.arctan2(p[1], p[0])
            seeds.append(h2)
        return seeds

    def ik_solve(self, p, R, optimize=False):
        """DLS IK (as ik_check): (q, None) or (None, reason). optimize: from each of _ik_seeds, then up the manipulability
        gradient in the null space of the pose, ik_opt_iters steps of at most 0.05 rad, the pose re-solved after each; the
        solution with the highest manipulability. Else from the present joints only, as the node."""
        if not optimize:
            return self._ik_from(self._q_full.copy(), p, R, False)
        best, why0 = None, None
        for seed in self._ik_seeds(p):
            q, why = self._ik_from(seed, p, R, True)
            if q is None:
                why0 = why0 or why
                continue
            # manipulability, minus a cost on the joint change from now: a far branch of the arm (several rad) is a large
            # reconfiguration on the way there and back (sim 31/10)
            w = self._manip_of(q) - self.ik_joint_weight * float(np.abs(q - self._q_full[self._ik_q_ids]).sum())
            if best is None or w > best[0]:
                best = (w, q)
        return (best[1], None) if best is not None else (None, why0)

    def _ik_from(self, q, p, R, optimize):
        m, qi = self.pin_model, self._ik_q_ids
        lo, hi = m.lowerPositionLimit[qi], m.upperPositionLimit[qi]
        for _ in range(200 if optimize else 100):
            J, err = self._pose_error(q, p, R)
            if np.linalg.norm(err[:3]) < 0.005 and np.linalg.norm(err[3:]) < np.radians(3.0):
                break
            q[qi] = np.clip(q[qi] + J.T @ np.linalg.solve(J @ J.T + 1e-4 * np.eye(6), err), lo, hi)
        else:
            return None, 'out of reach'
        if optimize:
            for _ in range(self.ik_opt_iters):
                w0, grad = self._manip(q), np.zeros(len(qi))
                for j, k in enumerate(qi):
                    qq = q.copy()
                    qq[k] += 1e-3
                    grad[j] = (self._manip(qq) - w0) / 1e-3
                # stay off the limits: the gradient of -sum((q - mid) / range)^2, small
                grad += -0.02 * (q[qi] - 0.5 * (lo + hi)) / (hi - lo) ** 2
                J, _ = self._pose_error(q, p, R)
                N = np.eye(len(qi)) - J.T @ np.linalg.solve(J @ J.T + 1e-6 * np.eye(6), J)
                dq = N @ grad
                n = np.linalg.norm(dq)
                if n < 1e-6:
                    break
                q_new = q.copy()
                q_new[qi] = np.clip(q[qi] + dq * min(0.05 / n, 1.0), lo, hi)
                for _ in range(5):
                    J, err = self._pose_error(q_new, p, R)
                    q_new[qi] = np.clip(q_new[qi] + J.T @ np.linalg.solve(J @ J.T + 1e-4 * np.eye(6), err), lo, hi)
                J, err = self._pose_error(q_new, p, R)
                if np.linalg.norm(err[:3]) > 0.005 or np.linalg.norm(err[3:]) > np.radians(3.0) or self._manip(q_new) <= w0:
                    break
                q = q_new
            J, _ = self._pose_error(q, p, R)
        if np.any(q[qi] - lo < self.joint_margin) or np.any(hi - q[qi] < self.joint_margin):
            return None, 'at a joint limit'
        if np.sqrt(max(np.linalg.det(J @ J.T), 0.0)) < self.min_manipulability:
            return None, 'low manipulability'
        return q[qi], None

    def joint_room(self, q):
        """Smallest distance [rad] of the 7 arm joints of an IK solution from their limits."""
        m_, qi_ = self.pin_model, self._ik_q_ids
        qq = np.asarray(q, float)[qi_]
        return float(np.min(np.minimum(qq - m_.lowerPositionLimit[qi_], m_.upperPositionLimit[qi_] - qq)))

    def joint_change(self, q):
        return float(np.abs(q[:6] - self._q_full[self._ik_q_ids][:6]).max())

    # ------------------------------------------------------------ view pose (hand only)
    def _rotation_for(self, n):
        z = -n
        x = self._R_des[:, 0] - (self._R_des[:, 0] @ z) * z
        if np.linalg.norm(x) < 1e-3:
            x = self._R_des[:, 1] - (self._R_des[:, 1] @ z) * z
        x /= np.linalg.norm(x)
        return np.column_stack([x, np.cross(z, x), z])

    def _choose_view(self, exclude=None):
        """Candidate directions of the inherited view pose; the reachable one nearest the joints wins. exclude: a direction
        already used (relook): the candidates within 15 deg of it are skipped."""
        palm, up = self._hand_position.copy(), np.array([0.0, 0.0, 1.0])
        n = up if self._normal is None or self._now() - self._normal_t > 0.5 else self._normal.copy()
        side = self._p_ee - palm
        side[2] = 0.0
        side /= max(np.linalg.norm(side), 1e-9)
        if n @ side < 0.0:
            n -= (n @ side) * side
        h = n - (n @ up) * up
        if np.linalg.norm(h) < 1e-3:
            h = side
        if np.arccos(np.clip(n @ up / max(np.linalg.norm(n), 1e-9), -1.0, 1.0)) > self.view_tilt:
            n = np.cos(self.view_tilt) * up + np.sin(self.view_tilt) * h / np.linalg.norm(h)
        n /= np.linalg.norm(n)
        base = np.r_[-palm[:2], 0.0] / max(np.linalg.norm(palm[:2]), 1e-9)
        tilted = [np.cos(a) * up + np.sin(a) * base for a in np.radians(self.SIDE_TILTS_DEG)]
        best = None
        for d in (self.view_m, self.VIEW_NEAR_M):
            for c in (n, (n + up) / np.linalg.norm(n + up), up, *tilted):
                p = palm + d * c
                if p[2] < self.min_z_m or np.linalg.norm(p[:2]) > self.max_reach_m:
                    continue
                if exclude is not None and float(c @ exclude) > np.cos(np.radians(15.0)):
                    continue
                q, _ = self.ik_solve(p, self._rotation_for(c))
                if q is None:
                    continue
                cost = self.joint_change(q)
                if self.view_comfort_w > 0.0:
                    cost += self.view_comfort_w * max(0.0, self.comfort_m - self.joint_room(q)) / self.comfort_m
                if best is None or cost < best[0]:
                    best = (cost, c, d)
        if best is None:
            return None
        _, c, d = best
        return {'n': c, 'd': d, 'R': self._rotation_for(c), 'p0': self._p_ee.copy(), 'R0': self._R_des.copy()}

    # ------------------------------------------------------------ grasp lock
    def _try_lock(self, grasp):
        p, R, _ = grasp
        R = self._closest_flip(R)
        if 'narrow' not in self.off and self._too_narrow():
            self.get_logger().info(f'grasp not locked: opening {1000 * self._width:.0f} mm < the object side '
                                   f'{1000 * self._dims[1]:.0f} mm', throttle_duration_sec=2.0)
            self._report_rejected(p, R)
            return False
        if self._banned is not None and self._now() < self._banned[2]:
            if np.linalg.norm(p - self._banned[0]) < self.same_m and R[:, 2] @ self._banned[1] > self.same_cos:
                self.get_logger().info('grasp not locked: it made contact before', throttle_duration_sec=2.0)
                return False
        sol, d_pre = [], self.pregrasp_m
        for k, target in enumerate((p - self.pregrasp_m * R[:, 2], p)):
            q, why = self.ik_solve(target, R, optimize=self.ik_opt_iters > 0)
            if q is None and k == 0:
                for d in self.pregrasp_short:
                    q, why2 = self.ik_solve(p - d * R[:, 2], R, optimize=self.ik_opt_iters > 0)
                    if q is not None:
                        d_pre = d
                        break
            sol.append(q)
            if q is None:
                self.get_logger().info(f'grasp not locked: {why}', throttle_duration_sec=2.0)
                self._report_rejected(p, R)
                return False
            if self.joint_change(q) > self.max_dq:
                self.get_logger().info(f'grasp not locked: joint change {self.joint_change(q):.2f} rad',
                                       throttle_duration_sec=2.0)
                self._report_rejected(p, R)
                return False
            if self.lock_obj_clear_m > 0.0 and self._obj_c is not None and self._dims is not None \
                    and self._now() - self._obj_c[0] < 0.5:   # 8/12: links 3-6 clear of the object
                m_, d_ik = self.pin_model, self._ik_data
                q_f = self._q_full.copy()
                q_f[self._ik_q_ids] = q   # the IK gives the 7 arm joints, the model has the fingers too
                pin.framesForwardKinematics(m_, d_ik, q_f)
                r_o = 0.5 * float(np.max(self._dims))
                bad = None
                for nm_, r_ in (('fr3_link3', 0.07), ('fr3_link4', 0.07), ('fr3_link5', 0.07), ('fr3_link6', 0.06)):
                    if m_.existFrame(nm_):
                        gap = float(np.linalg.norm(d_ik.oMf[m_.getFrameId(nm_)].translation - self._obj_c[1])) - r_ - r_o
                        if gap < self.lock_obj_clear_m and (bad is None or gap < bad[1]):
                            bad = (nm_, gap)
                if bad is not None:
                    self.get_logger().info(f'grasp not locked: {bad[0]} {100 * bad[1]:.1f} cm from the object',
                                           throttle_duration_sec=2.0)
                    self._report_rejected(p, R)
                    return False
            if self.ik_limit_margin > 0.0:   # 15/11: no pregrasp / grasp with a joint near its limit (FR3 envelope reflexes)
                m_, qi_ = self.pin_model, self._ik_q_ids
                qq = q[qi_]
                room = np.minimum(qq - m_.lowerPositionLimit[qi_], m_.upperPositionLimit[qi_] - qq)
                if np.min(room) < self.ik_limit_margin:
                    j_ = int(np.argmin(room))
                    self.get_logger().info(f'grasp not locked: joint {j_ + 1} {np.degrees(room[j_]):.0f} deg from its limit',
                                           throttle_duration_sec=2.0)
                    self._report_rejected(p, R)
                    return False
        self._lock = {'p': p.copy(), 'R': R.copy(), 't': self._now(), 'w': self._width, 'qp': sol[0], 'q': sol[1], 'd': d_pre,
                      't0': self._now(), 'from': getattr(self, '_goal_last', None)}
        self._ps, self._pv_last, self._pv = None, None, np.zeros(3)
        self._publish_lock(p, R)  # diagnosis: the lock when it is taken (again at the CLOSE)
        self.get_logger().info(f'grasp locked (manipulability {self._manip_of(sol[1]):.3f}, approach '
                               f'{np.round(R[:, 2], 2).tolist()}, width {self._width}, pregrasp {d_pre:.2f} m)')
        self._guide_posture()
        return True

    def _manip_of(self, q_arm):
        q = self._q_full.copy()
        q[self._ik_q_ids] = q_arm
        return self._manip(q)

    def _stalled(self, pg, L):
        if self.stall_s <= 0.0 or L.get('w') is None:
            return False
        now, d = self._now(), float(np.linalg.norm(pg - self._p_ee))
        # progress = the closest distance so far getting 5 mm smaller; the hand's sway moves d up and down by a few mm, so the
        # last value would restart the timer at every swing (sim 31/10: the 3 mm rule never fired)
        if self._stall is None or d < self._stall[1] - STALL_PROGRESS_M:
            self._stall = (now, d)
            return False
        if now - self._stall[0] < self.stall_s:
            return False
        e = L['R'].T @ (self._p_ee - pg)
        tol_y = max(self.reach_tol_m, (self.open_m - L['w']) / 2.0 - self.close_margin)
        if abs(e[0]) < self.reach_tol_m and abs(e[1]) < tol_y and abs(e[2]) < self.stall_approach:
            self.get_logger().warn(f'approach stalled {100 * d:.1f} cm from the grasp, object between the fingers: close')
            return True
        return False

    def _reached(self, pg, L):
        e = L['R'].T @ (self._p_ee - pg)  # TCP error in the grasp frame: x sideways, y closing, z approach
        if not self.width_tol or L.get('w') is None:
            return np.linalg.norm(e) < self.reach_tol_m
        tol_y = max(self.reach_tol_m, (self.open_m - L['w']) / 2.0 - self.close_margin)
        # towards a palm (no overshoot there) the close waits for the pads within PALM_APPROACH_TOL of their depth: 2 cm early on a
        # 3.5 cm object resting on the palm closed on its top edge or on nothing (sim 31/10: the mouse enclosed at 53-76 mm, dropped 3/3)
        palm = self._toward_palm(L)
        tol_z = min(self.approach_tol, self.palm_tol) if palm else self.approach_tol
        side_ok = abs(e[0]) < self.reach_tol_m and abs(e[1]) < tol_y
        if side_ok and abs(e[2]) < tol_z:
            return True
        dwell = self.palm_dwell_s if palm else self.close_dwell_s
        outer = PALM_APPROACH_TOL if palm else self.close_outer
        if dwell > 0.0 and side_ok and abs(e[2]) < max(outer, tol_z):
            self._dwell_t = self._dwell_t or self._now()
            return self._now() - self._dwell_t > dwell
        self._dwell_t = None
        return False

    def _toward_palm(self, L):
        return ('palm_tol' not in self.off and self._normal is not None and self._normal_t is not None and self._now() - self._normal_t < 0.5
                and L['R'][:, 2] @ -self._normal > np.cos(np.radians(45.0)))

    def _grasp_cb(self, msg):
        """The locked grasp moves with the object as the pose node sees it: between two messages of the same HGGD
        grasp (source_stamp) the change is the object's motion (D405 flow, else the palm), applied to the lock
        whichever grasp is published; a new grasp within 3 cm / 30 deg of the lock puts it there. Every grasp message
        keeps the lock alive: with HGGD a new, different grasp every ~0.6 s left the same grasp unseen for 0.4 s
        and the lock lost (sim 28/10: 23-47 returns home per 12 hand-overs)."""
        super()._grasp_cb(msg)
        self._width = float(msg.width)
        self._score = float(msg.score)
        if self.lock_late_best_s > 0.0:
            now = self._now()
            self._score_hist = [b for b in self._score_hist if now - b[0] <= self.lock_late_best_s] + [(now, self._score)]
        p, R, _ = self._grasp
        L, source = self._lock, self._grasp_source
        if self.lock_follow_palm and L is not None and self._phase in ('PREGRASP', 'APPROACH'):
            self._last_msg = (source, p.copy())
            return
        if self.commit_n > 0 and self._hand_position is not None and (self._last_msg is None or self._last_msg[0] != source):
            now = self._now()
            self._buf = [b for b in self._buf if now - b[0] <= self.commit_window_s] + [
                (now, p - self._hand_position, R.copy(), self._width)]
        if L is not None and self._phase in ('PREGRASP', 'APPROACH'):
            if self.lock_match_deg > 0.0:
                # Only evidence about this grasp renews it. Account for parallel-jaw symmetry,
                # including roll, rather than comparing only the approach axes.
                flip = R @ np.diag([-1.0, -1.0, 1.0])
                matched = max((R, flip), key=lambda r: np.trace(r @ L['R'].T))
                angle = np.arccos(np.clip((np.trace(matched @ L['R'].T) - 1) / 2, -1, 1))
                close = np.linalg.norm(p - L['p']) < self.same_m and angle <= np.radians(self.lock_match_deg)
                if close:
                    L['p'], L['w'] = p.copy(), self._width
                    # Republished old estimates may move the target, but do not constitute new evidence.
                    if self._now() - source * 1e-9 <= self.approach_lost_s:
                        L['t'] = self._now()
                self._last_msg = (source, p.copy())
                return
            if self._last_msg is not None and self._last_msg[0] == source:
                L['p'] = L['p'] + (p - self._last_msg[1])
                if self._alt is not None:
                    self._alt['p'] = self._alt['p'] + (p - self._last_msg[1])
            elif (not (self.lock_snap_approach or self._phase != 'APPROACH') or self._score < self._lock_score - self.snap_score_drop
                  or not (self.lock_snap_pregrasp or self._phase != 'PREGRASP')):
                pass  # no snap: the lock stays (and stays alive)
            elif np.linalg.norm(p - L['p']) < self.same_m and self._closest_flip(R)[:, 2] @ L['R'][:, 2] > self.same_cos:
                L['p'], L['w'] = p.copy(), self._width
                if self.relock_s > 0.0 or self.lock_refine:
                    Rm, ang = self._match_flip(R, L['R'])
                    if ang <= np.radians(30.0):
                        self._alt = None
                        if (self.lock_refine and ang > np.radians(2.0)
                                and np.linalg.norm(L['p'] - self._p_ee) > self.relock_min_m
                                and self.ik_solve(p, Rm)[0] is not None):
                            L['R'] = self._slerp(L['R'], Rm, self.refine_alpha)
                    else:  # same place and approach, another roll: a different grasp
                        self._note_alt(p, R)
            elif self.relock_s > 0.0:
                self._note_alt(p, R)
            L['t'] = self._now()
        self._last_msg = (source, p.copy())

    @staticmethod
    def _match_flip(R, R0):
        """R or its 180 deg turn about the approach (the same parallel-jaw grasp), the nearer to R0, and its angle from R0."""
        m = max((R, R @ np.diag([-1.0, -1.0, 1.0])), key=lambda r: np.trace(r @ R0.T))
        return m, float(np.arccos(np.clip((np.trace(m @ R0.T) - 1.0) / 2.0, -1.0, 1.0)))

    def _note_alt(self, p, R):
        """A published grasp that is not the lock: the alternative, counted while the pose node keeps publishing it."""
        A, now = self._alt, self._now()
        if A is not None and np.linalg.norm(p - A['p']) < self.same_m and self._match_flip(R, A['R'])[1] <= np.radians(30.0):
            A.update(p=p.copy(), R=R.copy(), w=self._width, t=now, n=A['n'] + 1, s=min(A['s'], self._score))
        else:
            self._alt = {'p': p.copy(), 'R': R.copy(), 'w': self._width, 't0': now, 't': now, 'n': 1, 's': self._score}

    def _consensus(self):
        """(p, R, width) of the medoid of the >= commit_n recent grasps that agree with the newest, or None."""
        now = self._now()
        buf = [b for b in self._buf if now - b[0] <= self.commit_window_s]
        if not buf or now - buf[-1][0] > 0.3 or self._hand_position is None:
            return None
        ang = np.radians(self.commit_deg)
        agree = lambda a, b: np.linalg.norm(a[1] - b[1]) <= self.same_m and self._match_flip(a[2], b[2])[1] <= ang
        group = [b for b in buf if agree(b, buf[-1])]
        if len(group) < self.commit_n:
            return None
        med = min(group, key=lambda a: sum(self._match_flip(a[2], b[2])[1] + np.linalg.norm(a[1] - b[1]) / self.same_m * ang
                                           for b in group))
        return self._hand_position + med[1], med[2], med[3]

    def _score_needed(self, elapsed):
        if self.lock_min_score <= 0.0:
            return 0.0
        if elapsed >= self.lock_score_decay_s:
            if self.lock_late_best_s <= 0.0 or elapsed >= self.lock_score_decay_s + self.lock_late_wait_s:
                return 0.0
            now = self._now()
            best = max((b[1] for b in self._score_hist if now - b[0] <= self.lock_late_best_s), default=0.0)
            return min(self.lock_score_floor, 0.9 * best)
        if elapsed <= self.lock_score_hold_s:
            return self.lock_min_score
        u = (elapsed - self.lock_score_hold_s) / max(self.lock_score_decay_s - self.lock_score_hold_s, 1e-3)
        return self.lock_min_score + u * (self.lock_score_floor - self.lock_min_score)

    def _first_lock(self, grasp, elapsed):
        need = self._score_needed(elapsed)
        if self._score < need:
            self.get_logger().info(f'grasp not locked yet: score {self._score:.2f} < {need:.2f}', throttle_duration_sec=1.0)
            return False
        if self.commit_n <= 0 or elapsed > self.commit_timeout_s:
            if self._try_lock(grasp):
                self._lock_score = self._score
                self.get_logger().info(f'locked at score {self._score:.2f} (needed {need:.2f}), {elapsed:.1f} s into PREGRASP')
                return True
            return False
        c = self._consensus()
        if c is None:
            return False
        self._width = c[2] if c[2] is not None else self._width
        if not self._try_lock((c[0], c[1], None)):
            self._buf = []
            return False
        return True

    def _try_relock(self):
        A, L = self._alt, self._lock
        if (self.relock_s <= 0.0 or A is None or L is None or self._backing or self._relocks >= self.relock_max
                or self._now() - A['t0'] < self.relock_s or A['n'] < 3 or self._now() - A['t'] > 0.2):
            return
        if self._phase == 'APPROACH' and np.linalg.norm(L['p'] - self._p_ee) <= self.relock_min_m:
            return
        if A['s'] < self._lock_score + self.relock_gain:
            return
        self._alt = None
        self._width = A['w'] if A['w'] is not None else self._width
        if self._try_lock((A['p'], A['R'], None)):
            self._relocks += 1
            self._lock_score = A['s']
            self._lock['from'] = L['p'] - L.get('d', self.pregrasp_m) * L['R'][:, 2]  # the blend starts at the old pregrasp
            self.get_logger().info(f'relock {self._relocks}: the pose node moved to another grasp '
                                   f'({100 * np.linalg.norm(A["p"] - L["p"]):.1f} cm, '
                                   f'{np.degrees(self._match_flip(A["R"], L["R"])[1]):.0f} deg from the lock)')
            if self._phase == 'APPROACH':
                self._set_phase('PREGRASP')

    def _view_reached(self, elapsed):
        if self.lock_view_m <= 0.0 or self._view is None or elapsed > self.lock_view_s:
            return True
        return np.linalg.norm(self._hand_position + self._view['d'] * self._view['n'] - self._p_ee) < self.lock_view_m

    # ------------------------------------------------------------ target
    def _extent_cb(self, msg):
        """Extent of the grasp just published; kept on the lock when that grasp is the locked one (within 3 cm)."""
        if len(msg.data) != 4:
            return
        p, e = np.array(msg.data[:3], dtype=np.float64), float(msg.data[3])
        self._ext = (p, e, self._now())
        L = getattr(self, '_lock', None)
        if L is not None and np.linalg.norm(p - L['p']) < 0.03:
            L['e'] = e

    def _weak_m(self):
        """weak_close_ratio > 0: fingers closed below this are a grasp on an edge of the object, retried as an empty one while the
        giver still holds it. The object piece between the pads is the grasp opening - 5 cm (>= 3 cm when the opening is the
        full 8 cm): the fingers must close on at least weak_close_ratio of it."""
        if self.weak_extent_ratio > 0.0 and self._lock is not None and self._lock.get('e') is not None:
            return self.weak_extent_ratio * min(self._lock['e'], self.open_m)
        if self.weak_ratio <= 0.0 or self._lock is None or self._lock.get('w') is None:
            return 0.0
        w = float(self._lock['w'])
        return self.weak_ratio * (w - 0.05 if w < 0.079 else 0.03)

    def _set_phase(self, phase, reason=''):
        # an abort while the gripper is down at the object (APPROACH, CLOSE) backs up the approach first (RETREAT, then RETURN as
        # after a hand-over): straight home from there could sweep through the giver's hand (sim 31/10, 437 N)
        if phase == 'RETURN' and self._phase in ('APPROACH', 'CLOSE') and getattr(self, '_frozen', None) is not None:
            if reason:
                self.get_logger().warn(reason)
            phase, reason = 'RETREAT', ''
        self._adm = np.zeros(3)
        self._stall = None
        self._dwell_t = None
        if phase == 'HOME':
            self._weak_n = 0
        if phase == 'HOLD' and self._phase == 'CLOSE' and self._fingers is not None:
            # 10/11 night, for the weak-grasp check: what the fingers closed on, against the opening the grasp asked for (object
            # extent between the pads + 5 cm, 3-8 cm)
            w = self._lock['w'] if self._lock is not None and self._lock.get('w') is not None else float('nan')
            e = self._lock.get('e') if self._lock is not None else None
            self.get_logger().info(f'closed on {1000 * self._fingers:.1f} mm (grasp opening {1000 * w:.0f} mm)'
                                   + (f', extent {1000 * e:.0f} mm' if e is not None else ''))
        super()._set_phase(phase, reason)
        self._guide_posture()

    GUIDE_BLEND_S = 3.0

    def _guide_posture(self):
        """posture_guide: the commander's null-space target is the locked grasp's IK solution (pregrasp, then grasp) from PREGRASP
        to RETREAT, then blends back to the start posture over GUIDE_BLEND_S. sim 31/10 (UNSEEN4, MW1): set back to the start posture
        at once at the close, several rad away after a top-down grasp, the null-space term saturated, the tracking was lost (HARD
        reset) and the hand hit the table at the return (105-128 N)."""
        if not self.posture_guide or self._q_home0 is None:
            return  # before the start posture is captured (_start_trajectory) there is nothing to restore: no guide
        L = self._lock
        if self._phase in ('PREGRASP', 'APPROACH') and L is not None and L.get('q') is not None:
            self._q_home[:] = L['qp'] if self._phase == 'PREGRASP' else L['q']
            self._blend = None
        elif self._phase in ('RETURN', 'HOME') and self._blend is None and np.abs(self._q_home - self._q_home0).max() > 1e-6:
            self._blend = (self._now(), self._q_home.copy())
        # CLOSE, HOLD, OPEN, RETREAT: the target stays where it is

    def _guide_tick(self):
        if self._blend is None:
            return
        t0, q0 = self._blend
        s = min(1.0, (self._now() - t0) / self.GUIDE_BLEND_S)
        self._q_home[:] = q0 + s * (self._q_home0 - q0)
        if s >= 1.0:
            self._blend = None

    def _policy_target(self, now, dt, elapsed):
        """policy_mode: the GraspPose is the policy's next TCP pose (every 0.13 s); score 1 = its termination test passed."""
        fresh = self._grasp is not None and 0.0 <= (self.get_clock().now().nanoseconds - self._grasp[2]) * 1e-9 <= self.grasp_timeout_s
        recent = self._grasp is not None and 0.0 <= (self.get_clock().now().nanoseconds - self._grasp[2]) * 1e-9 <= self.lost_s
        if getattr(self, '_policy_phase_t', None) != self._phase_t:   # a new PREGRASP: the policy has not seen the object yet
            self._policy_phase_t, self._policy_seen = self._phase_t, False
        self._policy_seen = self._policy_seen or fresh
        if not self._policy_seen:
            # until the D405 frames the object (the wrist camera of HandoverSim sees it from the start pose): our hand-only view pose
            if elapsed > self.phase_timeout_s:
                self._armed, self._retry_at = True, now + self.retry_s
                self._set_phase('RETURN', f'policy: object never framed in {self.phase_timeout_s:.0f} s')
                return self._p_ee.copy()
            V = self._view
            if V is None or not self.hand_trusted():
                return self._p_ee.copy()
            target = self._hand_position + V['d'] * V['n']
            if target[2] < self.min_z_m or np.linalg.norm(target[:2]) > self.max_reach_m:
                return self._p_ee.copy()
            total = max(np.linalg.norm(target - V['p0']), 1e-3)
            s = float(np.clip(1.0 - np.linalg.norm(target - self._p_ee) / total, 0.0, 1.0))
            self._turn_towards(self._slerp(V['R0'], V['R'], min(1.0, s + 0.2)), dt)
            return self._step_to(target, self.max_step())
        if elapsed > self.policy_timeout_s or not self.hand_trusted() and not recent:
            self._armed, self._retry_at = True, now + self.retry_s
            self._set_phase('RETURN', f'policy: not closed in {self.policy_timeout_s:.0f} s' if elapsed > self.policy_timeout_s
                            else 'policy: hand and target lost')
            return self._p_ee.copy()
        if not recent:
            return self._p_ee.copy()
        p, R, _ = self._grasp
        ang = self._turn_towards(R, dt)
        self.get_logger().info(f'policy: target {np.linalg.norm(p - self._p_ee) * 1000:.0f} mm, {np.degrees(ang) if ang is not None else -1:.0f} deg away, '
                               f'age {(self.get_clock().now().nanoseconds - self._grasp[2]) * 1e-9:.2f} s, ee {np.round(self._p_ee, 3)}',
                               throttle_duration_sec=0.5)
        if fresh and self._grasp_score >= 0.5:
            self._frozen = (self._p_ee.copy(), self._R_des.copy())
            self.gripper.command(True)
            self._set_phase('CLOSE')
            return self._p_ee.copy()
        return self._step_to(p, self.max_step())

    def desired_position(self):
        self._w_des[:] = 0.0  # set again below by a turn of this cycle (rot_feedforward)
        self._guide_tick()
        if self._hold_position is None:
            return self._p_ee.copy()
        if self._R_home is None and self._orient_ok:
            self._R_home = self._R_des.copy()
        if (self._phase == 'CLOSE' and self._now() - self._phase_t >= self.gripper_s and self._fingers is not None
                and self._fingers < max(self.empty_m, self._weak_m() if self._weak_n < self.weak_max else 0.0)):
            if self._fingers >= self.empty_m:  # on an edge of the object: at most weak_max times per hand-over
                self._weak_n += 1
                self.get_logger().warn(f'grasp weak (fingers {1000 * self._fingers:.1f} mm < {1000 * self._weak_m():.1f} mm, '
                                       f'{self._weak_n} of {self.weak_max})')
            self.get_logger().warn(f'grasp empty (fingers {1000 * self._fingers:.1f} mm): open, back up the approach, retry')
            self.gripper.command(False)
            # back to this grasp's pregrasp straight up its approach, then a new grasp: from the bottom of the grasp straight to a
            # new pregrasp the wrist swept through the giver's hand (sim 31/10: link 7 on the hand at 437 N, singularity recovery,
            # the robot stuck for the rest of the run)
            self._backing, self._wait_t = True, None
            self._set_phase('PREGRASP')
            return self._p_ee.copy()
        if self._phase not in ('HOME', 'PREGRASP', 'APPROACH'):
            return super().desired_position()  # CLOSE, HOLD, OPEN, RETREAT, RETURN as before
        now = self._now()
        dt = min(0.05, max(0.0, now - self._last_t)) if self._last_t is not None else 0.0
        self._last_t = now
        elapsed = now - self._phase_t
        home = self._hold_position

        if self.approaching() and self._object:
            self._offer = True
        # 12/11/2026 (KUKA cell replay of a lab run: a hand already held out, swaying, never started the FR3): the KUKA's offer rule. A hand
        # with the object inside offer_zone_m of the base (horizontal) and still (< offer_still_m_s for offer_still_s) is offered, with or
        # without an approach seen; taken back faster than offer_retract_m_s outwards it is not. offer_zone_m 0: off (the observer only)
        zone_ok = False
        if self.offer_zone_m > 0.0 and self._object and self.hand_trusted():
            hp = self._hand_position.copy()
            self._zone_hist = [h for h in getattr(self, '_zone_hist', []) if now - h[0] <= self.offer_still_s] + [(now, hp)]
            H = np.array([h[1] for h in self._zone_hist])
            span = now - self._zone_hist[0][0]
            speed = float(np.linalg.norm(H[-1] - H[0])) / max(span, 1e-3)
            out = float((H[-1, :2] - H[0, :2]) @ (hp[:2] / max(np.linalg.norm(hp[:2]), 1e-6))) / max(span, 1e-3)
            zone_ok = (float(np.linalg.norm(hp[:2])) <= self.offer_zone_m and span >= 0.8 * self.offer_still_s
                       and speed <= self.offer_still_m_s and out < self.offer_retract_m_s)
            if zone_ok:
                self._offer = True
        if (self.retreating() and not zone_ok) or not self._object:
            self._offer = False

        if self._phase == 'HOME':
            if self._R_home is not None:
                self._turn_towards(self._R_home, dt)
            ready = {'armed (empty hand first)': self._armed, 'object in hand': self._object and self._obj_run >= self.start_frames,
                     'offered (approach, no retreat since)': self._offer, 'hand trusted': self.hand_trusted()}
            if all(ready.values()) and now >= self._retry_at:
                self._view = self._choose_view()
                ready['view pose reachable'] = self._view is not None
            if not all(ready.values()):
                missing = ', '.join(k for k, ok in ready.items() if not ok)
                self.get_logger().info(f'HOME, waiting for: {missing}', throttle_duration_sec=2.0)
            elif now >= self._retry_at:
                self._armed, self._lock, self._wait_t = False, None, None
                self._alt, self._relocks, self._buf = None, 0, []
                self.gripper.command(False)
                self._set_phase('PREGRASP')
            return self._step_to(home, self.max_step())

        if self._phase in ('PREGRASP', 'APPROACH'):
            if self.get_parameter('pause_on_retreat').value and self.retreating():
                self._retreat_t = self._retreat_t or now
                if now - self._retreat_t > self.get_parameter('retreat_abort_s').value:
                    self._armed, self._retry_at, self._retreat_t = True, now + self.retry_s, None
                    self._set_phase('RETURN', 'hand withdrawn: back home, retry')
                self._phase_t += dt
                return self._p_ee.copy()
            self._retreat_t = None
            if self.policy_mode:   # 15/11: closed-loop handover policy (GenH2R): follow its targets, close on its termination test
                return self._policy_target(now, dt, elapsed)
            if self.hand_trusted():
                grasp = self._grasp if self._grasp is not None and (
                    self.get_clock().now().nanoseconds - self._grasp[2]) * 1e-9 <= self.grasp_timeout_s else None
                if self._lock is None and grasp is not None and self._view_reached(elapsed) and self._fresh_grasp() is not None:
                    self._first_lock(grasp, elapsed)
                elif self._lock is not None and grasp is not None:
                    self._try_relock()
            if self.lock_follow_palm and self._lock is not None and self.hand_trusted():
                hp = self._hand_position.copy()
                if self._palm_ref is not None and np.linalg.norm(hp - self._palm_ref) < 0.05:
                    self._lock['p'] = self._lock['p'] + (hp - self._palm_ref)
                self._palm_ref = hp
                self._lock['t'] = now
            elif self._lock is None:
                self._palm_ref = None
            lost = not self.hand_trusted() or (self._lock is not None
                                               and now - self._lock['t'] > self.approach_lost_s)
            if lost:  # stop where it is and wait; the grasp back: on from here, else home
                self._wait_t = self._wait_t or now
                if now - self._wait_t > self.wait_s:
                    self._armed, self._retry_at, self._wait_t = True, now + self.retry_s, None
                    what = 'hand' if not self.hand_trusted() else 'grasp'
                    self._set_phase('RETURN', f'{what} lost for {self.wait_s:.1f} s: back home, retry')
                self._phase_t += dt
                return self._p_ee.copy()
            self._wait_t = None

        if self._phase == 'PREGRASP':
            if self._lock is None:
                if self._view is None:
                    return self._p_ee.copy()
                V = self._view
                target = self._hand_position + V['d'] * V['n']
                if target[2] < self.min_z_m or np.linalg.norm(target[:2]) > self.max_reach_m:
                    return self._p_ee.copy()
                if self.relook_s > 0.0:   # 7/12: look again from another direction when nothing good comes at the view pose
                    at_view = np.linalg.norm(target - self._p_ee) < 0.03
                    if self._relook is None or self._relook[3] is not V:
                        self._relook = [None, 0.0, False, V]
                    if at_view and self._relook[0] is None:
                        self._relook[0] = now
                    if self._relook[0] is not None:
                        g_ = self._grasp
                        if g_ is not None and (self.get_clock().now().nanoseconds - g_[2]) * 1e-9 <= self.grasp_timeout_s:
                            self._relook[1] = max(self._relook[1], float(self._score))
                            if len(self._relook) < 7:
                                self._relook += [0, None, None]
                            if g_[2] != self._relook[5]:
                                self._relook[4], self._relook[5] = self._relook[4] + 1, g_[2]
                                if self._relook[4] == self.relook_min_grasps:
                                    self._relook[6] = now   # the clock from the first grasps actually seen here
                        enough = len(self._relook) >= 7 and self._relook[6] is not None
                        # the clock: relook_s from the first grasps seen at the view pose, or 2.5 x relook_s with none at all
                        t_rl = (now - self._relook[6]) if enough else (now - self._relook[0]) / 2.5
                        if (not self._relook[2] and t_rl >= self.relook_s
                                and self._relook[1] < self.relook_score):
                            V2 = self._choose_view(exclude=V['n'])
                            self._relook[2] = True
                            if V2 is not None:
                                self.get_logger().info(f'relook: best score {self._relook[1]:.2f} < {self.relook_score:.2f} at the '
                                                       f'view pose for {self.relook_s:.1f} s: another view direction')
                                self._view = V2
                                self._relook = [None, 0.0, True, V2]
                                return self._p_ee.copy()
                total = max(np.linalg.norm(target - V['p0']), 1e-3)
                s = float(np.clip(1.0 - np.linalg.norm(target - self._p_ee) / total, 0.0, 1.0))
                self._turn_towards(self._slerp(V['R0'], V['R'], min(1.0, s + 0.2)), dt)
                if elapsed > self.phase_timeout_s:
                    self._armed, self._retry_at = True, now + self.retry_s
                    self._set_phase('RETURN', f'no grasp locked in {self.phase_timeout_s:.0f} s')
                if self.follow_min_room > 0.0:   # 16/11: do not follow the hand into a folded / stretched arm
                    if now - self._follow_chk[0] > 0.2:
                        qf, _ = self.ik_solve(target, V['R'])
                        self._follow_chk = (now, qf is not None and self.joint_room(qf) >= self.follow_min_room)
                    if not self._follow_chk[1]:
                        self.get_logger().info('view target not followed: a joint would come near its limit',
                                               throttle_duration_sec=2.0)
                        return self._step_to(self._goal_last if getattr(self, '_goal_last', None) is not None else self._p_ee,
                                             self.max_step())
                self._goal_last = target.copy()
                return self._step_to(target, self.max_step())
            L = self._lock
            target = L['p'] - L.get('d', self.pregrasp_m) * L['R'][:, 2]
            angle = self._turn_towards(L['R'], dt)
            if self.lock_blend_s > 0.0 and L.get('from') is not None and not self._backing:
                u = float(np.clip((now - L['t0']) / self.lock_blend_s, 0.0, 1.0))
                if u < 1.0:  # the goal slides from where it was (the view pose) to the pregrasp: no corner in the path
                    u = u * u * (3.0 - 2.0 * u)
                    return self._step_to((1.0 - u) * L['from'] + u * target, self.max_step())
            if self._backing:  # straight back up the approach of the empty grasp, then free for a new one
                if np.linalg.norm(target - self._p_ee) < self.reach_tol_m * 2:
                    self._backing, self._lock, self._alt = False, None, None
                return self._step_to(target, self.max_step())
            if np.linalg.norm(target - self._p_ee) < self.reach_tol_m * 2 and angle < self.rot_tol and self._arm_turned():
                self._frozen = (L['p'].copy(), L['R'].copy())
                self._set_phase('APPROACH')
            elif elapsed > self.phase_timeout_s:
                self._armed, self._retry_at = True, now + self.retry_s
                self._set_phase('RETURN', f'pregrasp not reached in {self.phase_timeout_s:.0f} s')
            return self._step_to(target, self.max_step())

        if self._phase == 'APPROACH':
            L = self._lock
            self._frozen = (L['p'].copy(), L['R'].copy())
            self._turn_towards(L['R'], dt)
            if self.contact_n > 0.0 and elapsed > 0.3 and self._force > self.contact_n:
                self.get_logger().warn(f'contact in APPROACH ({self._force:.0f} N): stop, pregrasp, other grasp')
                self._banned = (L['p'].copy(), L['R'][:, 2].copy(), self._now() + self.ban_s)
                self._lock, self._wait_t = None, None
                self._set_phase('PREGRASP')
                return self._p_ee.copy()
            pg = L['p']
            if self.smooth_tau > 0.0:
                self._ps = L['p'].copy() if self._ps is None else self._ps + (L['p'] - self._ps) * (1.0 - np.exp(-dt / self.smooth_tau))
                pg = self._ps
            if (self._reached(pg, L) and (self._arm_turned() or elapsed > self.rot_track_wait_s)) or self._stalled(pg, L):
                self._publish_lock(pg, L['R'])
                try:  # 10/11 diagnostic: where the close happens against the lock (reference vs lock, arm vs reference)
                    e = L['R'].T @ (self._p_ee - pg)
                    cmd = np.degrees(Rotation.from_matrix(self._R_des.T @ L['R']).magnitude())
                    trk = np.degrees(float(np.linalg.norm(self._e_rot)))
                    self.get_logger().info(f'close at x {1e3 * e[0]:.0f} y {1e3 * e[1]:.0f} z {1e3 * e[2]:.0f} mm of the lock, '
                                           f'rotation reference-lock {cmd:.1f} deg, arm-reference {trk:.1f} deg, '
                                           f'{elapsed:.1f} s in APPROACH')
                except Exception as ex:
                    self.get_logger().warn(f'close diagnostic: {ex}')
                self.gripper.command(True)
                self._set_phase('CLOSE')
            elif elapsed > self.phase_timeout_s:
                e = L['R'].T @ (self._p_ee - pg)  # residual in the grasp frame: x along the jaws' normal, y across the jaws, z approach
                m, qi = self.pin_model, self._ik_q_ids
                q = self._q_full[qi]
                margin = np.minimum(q - m.lowerPositionLimit[qi], m.upperPositionLimit[qi] - q)
                j = int(np.argmin(margin))
                self.get_logger().warn(f'not reached: TCP - grasp [mm] x {1e3 * e[0]:.0f} y {1e3 * e[1]:.0f} z {1e3 * e[2]:.0f}, '
                                       f'width {L.get("w")}, closest joint limit: joint {j + 1} at {np.degrees(margin[j]):.1f} deg, '
                                       f'IK now: {self.ik_check(pg, L["R"])}')
                self._set_phase('RETURN', f'grasp not reached in {self.phase_timeout_s:.0f} s')
            # commanded 1 cm beyond the grasp along the approach: the TCP lags 1-2 cm behind the reference (sim 29/10,
            # 'grasp not reached'); the close is still decided on the grasp itself (reach_tol_m)
            # no overshoot into a hand: approaching towards the palm (within 45 deg of -normal) the extra centimetre went into it
            # (sim 31/10: a finger on the palm at 138 N under the mouse)
            goal = pg + (0.0 if self._toward_palm(L) else self.overshoot_m) * L['R'][:, 2]
            if self.lead_s > 0.0:
                now = self._now()
                if self._pv_last is not None and now > self._pv_last[1]:
                    v = (pg - self._pv_last[0]) / (now - self._pv_last[1])
                    self._pv += (1.0 - np.exp(-(now - self._pv_last[1]) / 0.15)) * (v - self._pv)
                self._pv_last = (pg.copy(), now)
                lead = self.lead_s * self._pv
                n = np.linalg.norm(lead)
                goal = goal + (lead * 0.03 / n if n > 0.03 else lead)
            if self.adm_b > 0.0:
                z = L['R'][:, 2]
                lateral = self._fvec - (self._fvec @ z) * z
                self._adm += lateral / self.adm_b * dt
                n = np.linalg.norm(self._adm)
                if n > self.adm_max:
                    self._adm *= self.adm_max / n
                goal = goal + self._adm
            return self._step_to(goal, self._approach_step(goal))
        return self._p_ee.copy()  # RETURN set above: from the next cycle


    # ------------------------------------------------------------ arm guard (7/12)
    _BONES21 = ((0, 1), (1, 2), (2, 3), (3, 4), (0, 5), (5, 6), (6, 7), (7, 8), (5, 9), (9, 10), (10, 11), (11, 12), (9, 13),
                (13, 14), (14, 15), (15, 16), (13, 17), (0, 17), (17, 18), (18, 19), (19, 20))

    def _on_skel(self, msg):
        if len(msg.hand_points) != 21 or msg.header.frame_id not in ('base', 'fr3_link0', ''):
            return
        K = np.array([[p.x, p.y, p.z] for p in msg.hand_points], float)
        if not np.all(np.isfinite(K)):
            return
        S = [K]
        for a_, b_ in self._BONES21:
            n_ = max(1, int(np.linalg.norm(K[b_] - K[a_]) / 0.01))
            S.append(K[a_] + np.linspace(0.0, 1.0, n_ + 1)[1:-1, None] * (K[b_] - K[a_]))
        self._skel = (self._now(), np.vstack(S))

    def _arm_guard(self, target):
        if self.arm_guard_m <= 0.0 or self._phase not in ('PREGRASP', 'APPROACH', 'RETREAT', 'RETURN') or self._skel is None \
                or self._now() - self._skel[0] > 0.3 or not self._guard_ids:
            return target
        d_ = self.pin_data
        pin.updateFramePlacements(self.pin_model, d_)   # the joints of the last tick (forward kinematics done there)
        F = [(d_.oMf[i].translation.copy(), r) for i, r in self._guard_ids]
        P = [f for f, _ in F] + [0.5 * (F[k][0] + F[k + 1][0]) for k in range(len(F) - 1)]
        Rr = np.array([r for _, r in F] + [min(F[k][1], F[k + 1][1]) for k in range(len(F) - 1)])
        H = self._skel[1]
        D = np.linalg.norm(np.asarray(P)[:, None, :] - H[None], axis=2)
        j = np.argmin(D, axis=1)
        c = D[np.arange(len(P)), j] - Rr - 0.012
        k = int(np.argmin(c))
        if self.arm_guard_mode == 2:
            return self._arm_guard2(target, P, Rr, c, j, H)
        if c[k] >= self.arm_guard_m:
            return target
        h = H[j[k]]
        if np.linalg.norm(target - h) > np.linalg.norm(self._p_ee - h):   # the step goes away from the hand anyway
            return target
        self._arm_guard_n += 1
        self.get_logger().info(f'arm guard: {self._guard_frames[min(k, len(self._guard_frames) - 1)][0]} {100 * c[k]:.1f} cm from the '
                               f'hand ({self._arm_guard_n} steps)', throttle_duration_sec=1.0)
        away = self._p_ee - h
        return self._p_ee + 0.01 * away / max(np.linalg.norm(away), 1e-9)


def _arm_guard2(self, target, P, Rr, c, j, H):
    """8/12, arm_guard_mode 2 (HS_ARM_GUARD as reference): the arm's clearance from the hand skeleton (links 3-8) and, before the
    lock and while backing out, of links 3-6 from the object sphere. A step that brings the end effector nearer the closest
    obstacle is scaled by (clearance - arm_guard_m) / (arm_guard_slow_m - arm_guard_m): free beyond slow, stopped at arm_guard_m,
    below it 5 mm back, away from the obstacle, per step. Steps that go away are never held."""
    cs, hs = [float(np.min(c))], [H[j[int(np.argmin(c))]]]
    if (self._obj_c is not None and self._dims is not None and self._now() - self._obj_c[0] < 0.5
            and (self._phase in ('RETREAT', 'RETURN') or (self._phase == 'PREGRASP' and self._lock is None))):
        o = self._obj_c[1]
        n4 = min(4, len(P))   # links 3-6: the first four control frames
        co = np.linalg.norm(np.asarray(P[:n4]) - o, axis=1) - Rr[:n4] - 0.5 * float(np.max(self._dims))
        cs.append(float(np.min(co)))
        hs.append(o)
    i = int(np.argmin(cs))
    cl, h = cs[i], hs[i]
    if cl >= self.arm_guard_slow_m:
        return target
    if np.linalg.norm(target - h) >= np.linalg.norm(self._p_ee - h):   # going away (or sideways): never held
        return target
    self._arm_guard_n += 1
    if cl < self.arm_guard_m:
        away = self._p_ee - h
        self.get_logger().info(f'arm guard: {100 * cl:.1f} cm from the {"hand" if i == 0 else "object"}: backing off '
                               f'({self._arm_guard_n} steps)', throttle_duration_sec=1.0)
        return self._p_ee + 0.005 * away / max(np.linalg.norm(away), 1e-9)
    s = (cl - self.arm_guard_m) / max(self.arm_guard_slow_m - self.arm_guard_m, 1e-3)
    self.get_logger().info(f'arm guard: {100 * cl:.1f} cm from the {"hand" if i == 0 else "object"}: step x {s:.2f}',
                           throttle_duration_sec=1.0)
    return self._p_ee + s * (target - self._p_ee)


WaitExecutor._arm_guard2 = _arm_guard2
_unguarded = WaitExecutor.desired_position


def _guarded(self):
    return self._arm_guard(_unguarded(self))


WaitExecutor.desired_position = _guarded


def main(args=None):
    run_node_main(WaitExecutor, args=args)


if __name__ == '__main__':
    main()
