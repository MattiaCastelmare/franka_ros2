"""Franka Hand control and feedback for the FR3 handover manager.

Finger joint positions give the opening. The SetBool service acknowledges dispatch,
while fresh measurements after closing determine whether an object was retained.
"""
from collections import deque

import numpy as np
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, Float32MultiArray
from std_srvs.srv import SetBool
from geometry_msgs.msg import WrenchStamped


class FrankaHandMixin:

    def _init_franka_hand(self, par):
        self.hand_names = list(par('hand_finger_joints'))
        self.grip_wide = float(par('hand_grip_wide_m'))             # 11/12: > 0: stopped this much wider than the object there = on the person's hand
        self.hand_open_min = float(par('hand_open_min_width_m'))     # opening of a ready hand (fully open 0.08 m)
        self.hand_empty = float(par('hand_empty_width_m'))           # closed on nothing: narrower than this
        self.hand_settle_s = float(par('hand_settle_s'))
        self.hand_window = deque() if par('hand_window_settle') else None
        self.hand_abort_rise = float(par('hand_abort_rise_m', 0.0))
        self.hand_grip_s = float(par('hand_grip_s'))
        self.view_d455_obj = float(par('view_d455_obj_m'))   # 21/12: see targets.view_goal
        self.hand_window_tol = float(par('hand_window_tol_m'))   # 21/12: see grasp_cycle (GRIP)
        self.return_restart = bool(par('return_restart'))
        self.home_real_m, self.home_real_deg = float(par('home_real_m')), float(par('home_real_deg'))   # 10/12: HOME = the measured TCP home           # 10/12: false = back home before any new look (targets RETURN)
        self.hand_lift_after_s = float(par('hand_lift_after_s'))
        self.touch_high = float(par('hand_touch_high_m'))
        # 12/12 night (twin VT, the touch stop finally active: mouse and ball closed 0.9-1.2 cm short by a touch and dropped; a touch in
        # LIFT backed the held object off): hand_touch_close_m > 0 = close at a touch only this near the grasp point (else up and
        # again), 0 = hand_touch_high_m as before; hand_touch_in_lift false = no touch back-off while lifting
        self.touch_close = float(par('hand_touch_close_m'))
        # 13/12 soft contact in the descent (the KUKA's passive gripper pushed at most 10 N and slid onto the object): over
        # hand_soft_n the descent holds and the gripper moves sideways at hand_soft_v_m_s (at most hand_soft_max_m) so that the
        # finger that touches (from the moment of the force) goes off the object's edge; still touching after hand_soft_hold_s:
        # up and again. 0 = off
        self.soft_free = float(par('hand_soft_free_m'))   # 23/12: see grasp_cycle.slide_free
        self.soft_stop_n = float(par('hand_soft_stop_n'))   # 22/12: see grasp_goal
        self.soft_n, self.soft_v = float(par('hand_soft_n')), float(par('hand_soft_v_m_s'))
        self.grip_yield_v = float(par('grip_yield_v_m_s'))   # 22/12: see grasp_commit.grip_yield; 0 = off
        self.grip_yield_n, self.grip_yield_max = float(par('grip_yield_n')), float(par('grip_yield_max_m'))
        self.soft_first = bool(par('hand_soft_first'))   # 21/12: the touch abort waits while the soft slide runs (see grasp_cycle)
        self.early_yaw_turns = int(par('grasp_early_yaw_turns'))   # 21/12: see targets.early_yaw
        # 13/12: grasp_d455_track: in the blind end of the descent the target follows the object as the D455 sees it (grasp_cycle)
        self.d455_track, self.d455_track_max = bool(par('grasp_d455_track')), float(par('grasp_d455_track_max_m'))
        self.d455_track_h = float(par('grasp_d455_track_h_m'))
        # 13/12: the observer's states in the grasp (follow/perception.observer_state)
        self.abort_on_retreat, self.descend_on_hold = bool(par('grasp_abort_on_retreat')), bool(par('grasp_descend_on_hold'))
        self.soft_max, self.soft_hold_s = float(par('hand_soft_max_m')), float(par('hand_soft_hold_s'))
        self.soft_up = float(par('hand_soft_up_m_s'))   # 13/12: while touching, the gripper also backs up at this speed (at most 1 cm)
        self.touch_in_lift = bool(par('hand_touch_in_lift'))
        self.block_close, self.block_side = float(par('hand_block_close_m')), float(par('hand_block_side_m'))   # 12/12
        self.lateral_tol = float(par('hand_lateral_tol_m'))
        self.lateral_room = float(par('hand_lateral_room_m'))   # 23/12: grasp_cycle.lateral_error
        self.descend_refine = bool(par('grasp_descend_refine'))
        self.standoff_tol, self.standoff_deg = float(par('grasp_standoff_tol_m')), float(par('grasp_standoff_deg'))
        self.standoff_goal = bool(par('grasp_standoff_goal'))
        self.standoff_wait = float(par('grasp_standoff_wait_s'))
        self.standoff_keep = bool(par('grasp_standoff_keep'))
        self.retry_grace = float(par('grasp_retry_grace_s'))
        self.lock_remembers = bool(par('grasp_lock_remembers'))   # 23/12: see targets.camera_away
        self.heading_rare = bool(par('grasp_heading_rare'))   # 12/12: see targets.camera_away
        self.goal_band_xy, self.goal_band_z = float(par('follow_goal_band_xy_m')), float(par('follow_goal_band_z_m'))   # 12/12: handover_manager   # 12/12: see targets (FOLLOW, object gone)
        self.standoff_reach_m = float(par('grasp_standoff_reach_m'))   # 10/12 v32: 0 = off   # 10/12 v31: at most this long held at the standoff gate     # 10/12: with a fresh grasp the follow goes to its standoff pose   # 10/12: the real TCP at the standoff before the descent
        self.grip_pinch_n, self.grip_pinch_s = float(par('grip_pinch_n')), float(par('grip_pinch_s'))   # 10/12: a closing on the hand opens again
        self.fast_score, self.fast_hand_v, self.fast_align_deg = float(par('grasp_fast_score')), float(par('grasp_fast_hand_v')), float(par('grasp_fast_align_deg'))   # 10/12: the fast lane      # 10/12: the heading follows the newest D405 grasps on the way down          # 10/12: the last cm of the descent only with the TCP this close sideways
        self.d405_stay = float(par('grasp_d405_stay_m'))           # 10/12: the D405's object within this of the grasp: no 'hand moved' abort          # 10/12: a touch this far over the grasp point aborts instead of closing     # 10/12: closed on the object, the person's time to let go before the lift                 # 10/12: the closing's limit in GRIP (KUKA: grip_s)             # the fingers still for this long = settled
        self.hand_present_open_s = float(par('hand_present_open_s'))  # give: the hand at the object this long -> open
        self.hand_width, self.hand_width_t, self.hand_moving_t = None, -1e9, -1e9
        self.hand_closed_cmd, self.hand_cmd_t = False, -1e9
        self.hand_pending = None
        self.hand_cli = self.create_client(SetBool, str(par('hand_service')))
        self.create_subscription(JointState, str(par('hand_joint_states_topic')), self.on_hand_joints, qos_profile_sensor_data)
        self.create_timer(1.0 / 30.0, self.hand_step)
        self.hand_present_since = None
        self.gripper_active = bool(par('gripper_active'))
        self.hand_close_tol = float(par('hand_close_tol_m'))         # the real TCP this near the grasp point ...
        self.hand_close_dwell = float(par('hand_close_dwell_s'))     # ... for this long -> close
        self.hand_arrival_extra = float(par('hand_arrival_extra_s', 0.0))
        self.hand_close_timeout = float(par('hand_close_timeout_s'))  # close anyway this long after the target arrived
        # 10/12/2026 (the user: "the contacts with the hand moderate, as the KUKA's in the lab": KUKA push peak 4.9 N p50, 10.3 p95, 12.3 max,
        # its push stopped at push_force_limit_n 10 N): the FR3's own estimate of the external force (franka_robot_state_broadcaster,
        # O_F_ext_hat_K in the base frame) over hand_descend_force_n during the descent = touching: stop there and close
        self.f_ext, self.f_ext_t = None, -1e9
        self.descend_force = float(par('hand_descend_force_n'))
        # the external force, for the touch stop or the soft contact (13/12: subscribed also for the soft contact alone)
        if self.descend_force > 0.0 or self.soft_n > 0.0 or self.grip_pinch_n > 0.0:
            self.create_subscription(WrenchStamped, str(par('hand_wrench_topic')), self.on_hand_wrench, qos_profile_sensor_data)
        self.descend_time = float(par('hand_descend_time_s'))
        self.descend_slow, self.descend_slow_v = float(par('grasp_descend_slow_m')), float(par('grasp_descend_slow_v_m_s'))   # 23/12: see grasp_goal
        self.early_yaw_on = bool(par('grasp_early_yaw'))            # 10/12: the wrist turns towards the grasp while following (targets.early_yaw)
        self.early_yaw_tau = float(par('grasp_early_yaw_tau_s'))
        cxy = [float(v) for v in par('grasp_camera_xy')]          # 10/12: the D405 in the TCP frame (x y), for targets.camera_away; [] = off
        self.cam_xy = np.array(cxy) if len(cxy) == 2 else None
        self.cam_min = float(par('grasp_camera_min_m'))
        self.q7_max = float(par('grasp_q7_max_rad'))               # 10/12: the grasp heading keeping joint 7 within this (0 = off)            # 10/12: turned the long way only if the camera would be nearer than this   # 10/12: minimum-jerk descent of this duration (grasp_cycle); 0 = constant speed

    # -- reading
    def on_hand_joints(self, msg):
        pos = dict(zip(msg.name, msg.position))
        if not all(n in pos for n in self.hand_names):
            return
        w = float(sum(pos[n] for n in self.hand_names))
        if not np.isfinite(w):
            return
        now = self.now()
        # 10/12/2026 (FR3 twin, the cup: "closed on an object (45 mm)" then lifted, the fingers still closing, never on the wall): the
        # joint states come at up to 1 kHz, a closing finger moves ~0.1 mm per message, under 0.5 mm: the per-message change read
        # 'still' and the hand 'settled' 0.2 s after the command, mid-way. Moving = 0.5 mm from where it was last seen moving
        ref = getattr(self, 'hand_ref_w', None)
        if self.hand_width is None or ref is None or abs(w - ref) > 0.0005:
            self.hand_moving_t, self.hand_ref_w = now, w
        window = getattr(self, 'hand_window', None)
        if window is not None and self.hand_closed_cmd:
            if window and not 0.0 <= now - window[-1][0] <= self.hand_settle_s:
                window.clear()
            window.append((now, w))
            # Keep one sample at or just before the start of the settling interval.
            while len(window) > 1 and window[1][0] <= now - self.hand_settle_s:
                window.popleft()
        self.hand_width, self.hand_width_t = w, now

    def on_hand_wrench(self, msg):
        """The FR3's external force estimate (own name: GiveForceMixin.on_wrench would shadow it)."""
        f, t_ = msg.wrench.force, msg.wrench.torque
        self.tau_ext = np.array([t_.x, t_.y, t_.z], float)   # 13/12: the moment about the end effector (which finger touches)
        self.f_ext, self.f_ext_t = np.array([f.x, f.y, f.z], float), self.now()

    def touching(self, now):
        """10/12: the external force over hand_descend_force_n (fresh, < 0.1 s): the robot touches something."""
        return (self.descend_force > 0.0 and self.f_ext is not None and now - self.f_ext_t < 0.1
                and float(np.linalg.norm(self.f_ext)) > self.descend_force)

    def hand_settled(self, now):
        window = getattr(self, 'hand_window', None)
        if window is not None and self.hand_closed_cmd:
            if (not window or self.hand_pending is not None or not 0.0 <= now - window[-1][0] <= self.hand_settle_s
                    or window[0][0] > window[-1][0] - self.hand_settle_s):
                return False
            widths = [w for _, w in window]
            return max(widths) - min(widths) <= 0.0005
        return (self.hand_width is not None and 0.0 <= now - self.hand_width_t <= 0.5
                and now - self.hand_moving_t >= self.hand_settle_s and getattr(self, 'hand_pending', None) is None)

    def hand_holds(self, now):
        """True: closed on an object; False: closed on nothing or open; None: not known yet (moving, no joints)."""
        if self.hand_width is None or not 0.0 <= now - self.hand_width_t <= 0.5 or getattr(self, 'hand_pending', None) is not None:
            return None
        if not self.hand_closed_cmd:
            return False
        start = getattr(self, 'hand_close_start', None)
        if start is not None and self.hand_width >= start - 0.0005:
            return None  # The action was dispatched, but the fingers have not closed.
        if not self.hand_settled(now):
            return None
        return self.hand_width >= self.hand_empty

    # -- commanding
    def hand_cmd(self, close, why=''):
        if close == self.hand_closed_cmd and self.now() - self.hand_cmd_t < 1.0:
            return True
        if not self.hand_cli.service_is_ready():
            self.get_logger().warn('Franka Hand service not available', throttle_duration_sec=5.0)
            return False
        previous = self.hand_closed_cmd
        try:
            future = self.hand_cli.call_async(SetBool.Request(data=bool(close)))
        except RuntimeError as exc:
            self.get_logger().warn(f'Franka Hand dispatch failed: {exc}')
            return False
        if close:
            self.hand_close_start = self.hand_width
        if getattr(self, 'hand_window', None) is not None:
            self.hand_window.clear()
        self.hand_pending = future
        self.hand_closed_cmd, self.hand_cmd_t = bool(close), self.now()
        self.hand_moving_t = self.hand_cmd_t

        def dispatched(done):
            if self.hand_pending is not done:
                return
            self.hand_pending = None
            try:
                sent = done.result().success
            except Exception as exc:
                self.get_logger().warn(f'Franka Hand service error: {exc}')
                sent = False
            if not sent:
                self.hand_closed_cmd, self.hand_cmd_t = previous, -1e9
                self.get_logger().warn('Franka Hand command rejected')

        future.add_done_callback(dispatched)
        self.get_logger().info(f'Franka Hand: {"close" if close else "open"}' + (f' ({why})' if why else ''))
        return True

    def hand_step(self):
        now = self.now()
        if self.hand_width is None or not 0.0 <= now - self.hand_width_t <= 0.5:
            return
        open_ready = (not self.hand_closed_cmd) and self.hand_width >= self.hand_open_min and self.hand_settled(now)
        self.on_fingers(Bool(data=bool(open_ready)))
        held = self.hand_holds(now)
        if held is not None or open_ready:
            a, o = (1, 0) if open_ready else (0, 1 if held else 0)
            self.on_belief(Float32MultiArray(data=[float(a), float(o), float(a), float(o), float(a), float(a), -1.0]))
        # closed on nothing outside a grasp: open again (the KUKA's passive gripper needed a re-arm by hand)
        if self.hand_closed_cmd and held is False and self.phase not in ('DESCEND', 'GRIP'):
            self.hand_cmd(False, 'closed on nothing: ready again')
        # a give: the person's hand at the object, still, for hand_present_open_s -> open (the object is taken)
        # (10/12: not with the force release, follow/give_force.py: there the force decides)
        if self.phase == 'PRESENT' and self.hand_closed_cmd and not getattr(self, 'gf_on', False):
            near = (self.palm_raw is not None and getattr(self, 'p_t', None) is not None
                    and float(np.linalg.norm(self.palm_raw - self.p_t)) <= 0.12 and getattr(self, 'is_still', False))
            self.hand_present_since = (self.hand_present_since or now) if near else None
            if self.hand_present_since is not None and now - self.hand_present_since >= self.hand_present_open_s:
                self.hand_cmd(False, 'give: the hand holds the object')
        else:
            self.hand_present_since = None
