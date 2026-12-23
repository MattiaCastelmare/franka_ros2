"""The parameters and the start state of handover_manager (ParamsMixin, a base class of HandoverManager).

par(name) declares a ROS parameter with its value from config/params/handover_manager.yaml (override: -p name:=value).
"""
from ament_index_python.packages import get_package_share_directory
import os
import numpy as np
from scipy.spatial.transform import Rotation
import yaml
from franka_thales_experiments.follow.common import JOINTS
from franka_thales_experiments.utils.one_euro import OneEuroPoint3D
from franka_thales_experiments.utils.grasp_commit import GraspCommit
from franka_thales_experiments.utils.grip_offset import GripOffset
from franka_thales_experiments.utils.robot_description import tcp_frame, urdf_xml
from franka_thales_experiments.utils.urdf_chain import KinematicChain


class ParamsMixin:

    def _init_hand(self, par):
        """The palm: confidence, gate, One Euro filter, prediction, view offset between the cameras, "hand still" filter."""
        self.rate = float(par('rate'))
        # hand
        self.min_conf = float(par('min_confidence'))
        self.follow_min_conf = float(par('follow_min_confidence'))
        self.gate_m = float(par('palm_gate_m'))
        self.gate_speed = float(par('palm_gate_speed_m_s'))
        self.gate_hold_s = float(par('palm_gate_hold_s'))
        self.gate_since = None
        self.obj_after_s = float(par('object_palm_after_s'))
        self.obj_max_s = float(par('object_palm_max_s'))
        self.obj_offsets, self.palm_raw, self.tracked_t, self.object_palm_n = [], None, -1e9, 0
        self.hand_timeout = float(par('hand_timeout_s'))
        self.hand_off_s = float(par('hand_off_s'))           # hand missing / not forward this long: gone
        self.max_dist = float(par('offer_max_dist_m'))      # palm horizontal distance from the base
        self.min_z = float(par('offer_min_z_m'))
        # 13/11: palm_filter 'one_euro' (as before) or 'kalman' (follow/kalman.py: an estimator, not a low-pass; no lag on a steady motion)
        if str(par('palm_filter')) == 'kalman':
            from franka_thales_experiments.follow.kalman import CVKalman
            self.palm_filter = CVKalman(float(par('palm_kalman_sigma_a')), float(par('palm_kalman_sigma_m')))
        else:
            self.palm_filter = OneEuroPoint3D(float(par('palm_min_cutoff_hz')), float(par('palm_beta')), 1.0)
        self.predict_s = float(par('predict_s'))
        # predict_latency: the palm predicted forward by its own age (now - camera stamp) plus predict_s, gated by the speed
        # (no jitter amplified on a still hand). Kalman estimate + model prediction as in Xiao & Chen 2019.
        self.predict_latency = bool(par('predict_latency'))
        self.predict_max_age = float(par('predict_max_age_s'))
        self.predict_max_v = float(par('predict_max_speed_m_s'))
        # Prediction only when the hand really moves (velocity noise must not shake the goal).
        self.predict_gate = (float(par('predict_gate_low_m_s')), float(par('predict_gate_high_m_s')))
        self.deadband = float(par('palm_deadband_m'))
        self.palm_v_tracker = self.goal_palm = None
        # same IK as the follower: position first, and a goal is reachable if the tool stays within max_tilt of the wanted one
        self.ik_w = np.r_[1.0, 1.0, 1.0, np.full(3, float(par('ik_orientation_weight')))]
        self.max_tilt = np.radians(float(par('max_tilt_deg')))
        self.reach_clamp = bool(par('reach_clamp'))
        # what the D405 sees moves the view: a slow offset on top of the palm, so that it never jumps when detections come and go
        self.view_off, self.view_off_t, self.view_seen_t = np.zeros(2), None, -1e9
        self.view_tau = float(par('view_offset_tau_s'))
        # Object to palm is rigid while held: the offset is learnt in the first frames, then barely moves.
        self.view_tau_fast = float(par('view_offset_fast_tau_s'))
        self.view_fast_n = int(par('view_offset_fast_frames'))
        self.fade_start, self.fade_s = float(par('no_object_fade_start_s')), float(par('no_object_fade_s'))
        self.view_n, self.z_off = 0, 0.0
        self.freeze_offset = bool(par('freeze_view_offset_at_rest'))
        self.deadband_v2 = bool(par('deadband_v2'))         # 13/11: deadband on the palm alone, view offset smoothed apart
        self.view_band = float(par('view_band_m'))          # view offset changes under this are not applied
        self.view_rate = float(par('view_rate_m_s'))         # larger ones at most this fast
        self.still_band = float(par('still_band_m'))  # only with the hand still (still_filter): target speed then 2.3 -> 1.1 cm/s on the 6/11 bags
        self.move_speed, self.still_speed = float(par('move_speed_m_s')), float(par('still_speed_m_s'))
        self.hist, self.is_still, self.still_since, self.held_hand = [], False, None, None
        self.view_keep = float(par('view_offset_keep_s'))

    def _init_hold(self, par):
        """The hold score: is the object still in the hand (D405 status of each frame, rigid test, release rules)."""
        # Hold score from the D405 status of each frame (/handover/d405_hold: 1 held, 2 empty hand, 3 object alone, 0 nothing):
        # raised fast by 'held', lowered by the rest. Arm stopped <= 0.29 s after a release, 1 false return in 179 s held.
        self.hold_rates = {1: float(par('hold_up_per_s')), 2: -float(par('hold_down_empty_per_s')),
                           3: -float(par('hold_down_alone_per_s')), 0: -float(par('hold_down_nothing_per_s'))}
        # Score at zero for hold_zero_s: object gone.
        self.hold_zero_s = float(par('hold_zero_s'))
        self.grasp_hold_zero = float(par('grasp_hold_zero_s'))  # 12/11: grasping over a hand held out (see object_state)
        self.hold_grace = float(par('hold_out_of_view_grace_s'))   # held, then the hand left the image: it is following, not letting go
        self.hold_cool = float(par('hold_restart_cool_s'))         # after "object gone", no new start on a flicker
        self.restart_after_gone = float(par('restart_after_gone_s'))  # 12/11: no "object again" this soon after "object gone"
        self.hold_t, self.hold_h_t, self.hold_neg, self.hold_hits, self.gone_t = -1e9, -1e9, False, [], -1e9
        self.hold_score, self.hold_zero_t = 1.0, None
        self.hold_out_t, self.hold_streak = None, 0
        # Rigid test: held, object and palm move together; the palm rigid_m further from the object since the last good frame
        # = let go (stop <= 0.34 s after a release).
        self.rigid_m = float(par('rigid_m'))
        self.left_rate = float(par('hold_down_left_per_s'))
        self.left_zero_s = float(par('left_zero_s'))
        self.anchor, self.obj_seen, self.left_seen = None, None, False
        self.rigid_lat, self.rigid_frames, self.left_n = float(par('rigid_latency_s')), int(par('rigid_frames')), 0
        self.rigid_max = float(par('rigid_max_m'))
        self.rigid_same, self.rigid_near = float(par('rigid_same_m')), float(par('rigid_near_m'))
        self.fuse_growth = float(par('fuse_growth_m'))
        self.fuse_m, self.fuse_s, self.native_h_t = float(par('fuse_palm_m')), float(par('fuse_max_s')), -1e9
        self.together = bool(par('held_if_moving_together'))
        self.together_min = float(par('together_min_m'))
        self.together_tol = float(par('together_tol_m'))
        self.empty_moving_rate = float(par('hold_down_empty_moving_per_s'))
        # No 'held' while the hand starts fast (blur): never towards the person, sideways on for lateral_grace_s.
        self.lateral_grace = float(par('lateral_grace_s'))
        self.moving_speed = float(par('hand_moving_speed_m_s'))
        self.empty_run, self.latched = 0, False  # an empty hand that is not moving, some frames in a row: let go. Only a run of "held" undoes it
        self.empty_latch_n = int(par('empty_latch_frames'))
        self.v_lat = None
        self.omega_up = float(par('target_omega_up'))  # the hand coming up towards the gripper
        self.z_up_margin, self.raw_z = float(par('z_up_margin_m')), []
        self.keep_out = float(par('keep_out_m'))       # TCP at least this over the palm, from the raw palm, while following
        self.stop_decel = float(par('stop_decel_m_s2'))  # what the joints can do at 3 rad/s2: a sharper stop only makes the arm overshoot and come back
        self.v_cap = None
        self.seen_empty_s = float(par('seen_empty_s'))         # the hand in view with no object this long: left it
        self.empty_t, self.empty_clock = None, 0.0
        # camera_center: where between the TCP and the D405 axis the object is put (0.25: 1.6 cm off the palm, in the D405 view).
        self.cam_weight = float(par('camera_center'))       # the object between the TCP and the D405 axis: seen by the camera
        self.cam_w, self.cam_w_t = self.cam_weight, None          # it fades to 0 once a grasp is on: the pad goes over the grasp point before the descent
        self.cam_w_rate = float(par('camera_center_rate_per_s'))
        self.still_gap_tau = float(par('still_gap_tau_s'))
        self.offset_freeze_speed = float(par('offset_freeze_speed_m_s'))
        self.spike_m, self.spike_frames, self.spikes = float(par('palm_spike_m')), int(par('palm_spike_frames')), []
        self.jump_m, self.jump_frames, self.jump_tau, self.jump_n = float(par('palm_jump_m')), int(par('palm_jump_frames')), float(par('palm_jump_tau_s')), 0
        self.guard_release = bool(par('guard_release'))
        self.suspend_s, self.held_ev_t = float(par('hold_suspend_s')), -1e9
        self.was_still, self.still_gap, self.still_gap_t = False, np.zeros(3), None
        # Start only on real evidence: a persistent D455 object moving with the palm, or start_d405_frames D405 'held' in a row.
        self.start_d405_n = int(par('start_d405_frames'))
        self.legacy_start = bool(par('legacy_start'))  # before 7/11 night: any object message started it
        # LOOK: look_d455_hits D455 objects in look_window_s: the arm goes look_fraction of the way, only the D405 (or
        # d455_object) confirms, else home after confirm_timeout_s.
        self.look_n, self.look_s = int(par('look_d455_hits')), float(par('look_window_s'))
        self.look_fraction = float(par('look_fraction'))  # 16/11: 0.5 -> 0.3 (with follow_needs_d405 a look moves at most 30 % towards a hand; today's real offers: the D405 saw the hand within 24 % of the way in 13 of 18 starts)
        self.follow_needs_d405 = bool(par('follow_needs_d405'))  # 16/11: CONFIRM -> FOLLOW only on D405 "held" frames (see targets.py)
        self.d455_start_hits = int(par('d455_start_hits'))
        self.d455_start_frac, self.d455_start_conf = float(par('d455_start_frac')), float(par('d455_start_conf'))  # 16/11, release.d455_strong
        self.d455_frames = []
        self.look_consecutive = int(par('look_d455_consecutive'))   # 20/11: this many D455 frames in a row with the object: a LOOK (0 = off)
        self.look_retry_s = float(par('look_retry_s'))   # 22/11: 5 -> 1.5 s, and at once for a hand held out again (release.look_retry_ok)
        # 22/11: the D455 hand class "holding" (d455_object look_holding) in look_d455_consecutive frames in a row starts a LOOK too
        self.look_holding_on = bool(par('look_d455_holding'))
        self.d455_holding_run = (-1e9, 0)
        self.replay_d455_confirm = bool(par('replay_d455_confirm'))   # 20/11: bag replays only (see targets.py CONFIRM)           # ... not again this soon after a false alarm
        self.look_reach_s = float(par('look_reach_s'))  # 17/11: <= 0 = no reach-out needed for a look
        # The LOOK has its own, looser D455 thresholds (only the D405 turns it into FOLLOW); < 0 = as a D455 start.
        self.look_frac = float(par('look_d455_frac'))
        self.look_conf = float(par('look_d455_conf'))
        self.look_hits, self.look_start = [], False
        self.start_motion, self.start_move = bool(par('start_needs_motion')), float(par('start_move_m'))
        self.h_hist, self.hold_log = [], []
        self.offset_d405_obj = bool(par('offset_from_d405_object'))
        self.d455_t, self.d455_fresh = -1e9, float(par('d455_fresh_s'))
        # The D405 close-up wins at a start: d405_veto_frames 'empty hand' in d405_veto_window_s with the palm in its image and
        # no 'held' = false alarm; the D455 alone starts again only from a NEW run of positives (gap d455_new_run_s).
        self.d405_veto_n, self.d405_veto_win = int(par('d405_veto_frames')), float(par('d405_veto_window_s'))
        self.d405_veto_d455 = int(par('d405_veto_d455_hits'))  # 22/12: see release.d405_says_empty
        self.d455_new_gap = float(par('d455_new_run_s'))
        self.d405_raw, self.d455_run_t, self.d455_veto_t, self.d405_held_raw_t = [], -1e9, -1e9, -1e9
        self.d405_veto_follow_s = float(par('d405_veto_follow_s'))  # also in the first s of FOLLOW, while the D405 never saw it held (13/11: 1.5 -> 4 s, lab_voice_20261113_150833 FOLLOW at 36.5 s: the D405 said empty after 1.5 s)
        # d455_empty_release: the D455 seeing the hand empty means let go, whatever the D405 says next to the object.
        self.d455_empty, self.d455_empty_t = bool(par('d455_empty_release')), -1e9
        self.d455_block_s = float(par('d455_empty_block_s'))
        # An object just left on the table is 'object alone' until it moves, even if the D405 calls a frame 'held' next to it.
        self.left_obj, self.left_obj_t, self.recent_objs, self.left_d0, self.left_away = None, -1e9, [], 0.0, False
        # a "held" frame whose object is this far from the palm of the D455 is not about this hand (181532 at 203 s: hand 45 cm away, the D405 next to the object left)
        self.held_max = float(par('held_max_from_palm_m'))
        self.grasp_max_palm = float(par('grasp_max_from_palm_m'))
        # 25/11: the gesture's anti-collision on obstacle_distance (follow/gesture.obstacle_limit)
        self.gesture_obstacle_margin = float(par('gesture_obstacle_margin_m'))
        self.gesture_obstacle_stop = float(par('gesture_obstacle_stop_m'))
        self.gesture_safety_links = tuple(str(par('gesture_safety_links')).split(','))
        self.gesture_safety_on = bool(par('gesture_safety'))
        self.gesture_3d = bool(par('gesture_3d'))           # 25/11: the hand's 3D displacement (false: left / right and up / down only)
        self.gesture_fwd_m = float(par('gesture_forward_m'))   # forward / back range of the 3D gesture [m]   # 25/11: a grasp farther than this from the palm is on something else
        self.left_spot_m, self.left_spot_s = float(par('left_spot_m')), float(par('left_spot_s'))
        # anchor_tol_m / release_static_m: tried and left off (0): with the hand fast the D455 palm runs ahead of the D405 object,
        # and the D405 object jumps to other objects on the table.
        self.anchor_tol, self.static_m = float(par('anchor_tol_m')), float(par('release_static_m'))
        # The view offset starts from the last grip of the session (default 6 cm towards the base): the object is held in front.
        self.prior_radial = float(par('view_offset_prior_radial_m'))
        self.prior = None
        # Upwards never a dead band: the rise of the palm is predicted and the TCP keeps clear of the object top.
        self.free_inward = bool(par('free_inward'))
        self.up_no_band = bool(par('up_without_deadband'))
        self.predict_up_s = float(par('predict_up_s'))
        self.obj_clear = float(par('object_clearance_m'))
        # 16/11: the object's height over the palm, one number per hold (see handover_manager.py, the floor)
        self.obj_top_win, self.obj_top_q = float(par('object_top_window_s')), float(par('object_top_quantile'))
        self.obj_rel_max, self.obj_band = float(par('object_rel_max_m')), float(par('object_band_m'))
        self.obj_up, self.obj_down = float(par('object_up_m_s')), float(par('object_down_m_s'))
        self.obj_h, self.obj_top_hist = None, []
        # Floor from a line fitted on the last z_fit_s of raw palm heights (height and speed), never dropping faster than
        # floor_down_m_s: one continuous rise, no sawtooth.
        self.z_fit_s = float(par('z_fit_s'))  # the D455 palm itself rises in steps (12 -> 20 cm in 0.4 s, then still 0.5 s): 0.4 s followed them, 1 s halves it (offline, 181532 at 157 s)
        self.predict_up_v = float(par('predict_up_max_v'))
        self.floor_down = float(par('floor_down_m_s'))
        self.floor_release_v = float(par('floor_release_v_m_s'))  # a hand clearly going down: the floor goes with it (185340 at 76 s, held 7 cm/s against the hand's 26)
        # The hand no longer rising (1 s trend under floor_rise_v): the floor comes down faster.
        self.floor_rise_v = float(par('floor_rise_v_m_s'))
        self.floor_down_still = float(par('floor_down_still_m_s'))
        self.z_hist, self.z_floor = [], None
        # Window test no single frame resets: over leave_win_s the object stayed put, started near the palm and the palm went
        # leave_palm_m away from it = let go.
        self.leave_win = float(par('leave_win_s'))
        self.leave_still = float(par('leave_still_m'))
        self.leave_palm = float(par('leave_palm_m'))
        self.leave_near = float(par('leave_near_m'))
        self.leave_n = int(par('leave_frames'))
        self.leave_hist = []
        self.pair_age = float(par('pair_palm_max_age_s'))
        self.clear_spot_on_follow = bool(par('clear_left_spot_on_follow'))
        self.rigid_speed_s = float(par('rigid_speed_s'))
        self.hold_near = float(par('hold_near_obj_m'))
        self.above_m = float(par('held_object_above_palm_m'))
        self.on_palm_xy = float(par('on_palm_xy_m'))  # "object alone" on top of the palm is in that hand (9/11 lab, see on_hold)
        self.on_palm_dz = float(par('on_palm_dz_m'))
        # empty_on_palm: an "empty hand" with the object seen on the palm (on_palm_xy_m, 0..on_palm_dz_m above) is held (the hand
        # half out of the D405 image). follow_hold_zero_s: in FOLLOW the hold score must stay at zero this long for "object gone".
        self.empty_on_palm = bool(par('empty_on_palm'))
        self.follow_zero = float(par('follow_hold_zero_s'))
        # other_object_m: an object point this far from the last one on the palm, the palm nearly still, is another object and says
        # nothing. follow_nothing_neutral: in FOLLOW a D405 frame with nothing, after a recent "held", says nothing either.
        self.other_object_m = float(par('other_object_m'))
        self.other_object_s = float(par('other_object_s'))
        self.nothing_neutral = bool(par('follow_nothing_neutral'))
        self.last_onpalm = None
        # grip_offset_model: where the object is in the hand, learnt over the session's holds and refined by the D405 (Kalman).
        self.grip_model = bool(par('grip_offset_model'))
        # grasp_commit: a grasp chosen early from agreeing poses and kept; the gripper turns only towards it.
        self.gc_on = bool(par('grasp_commit'))
        self.grasp_source_votes = bool(par('grasp_source_votes', False))
        # 1/12 (141650): the descending pad put on the D405's grasps (utils/grasp_commit.d405_pad)
        self.pad_track = bool(par('grasp_pad_track'))
        self.covered_frac, self.occluded_from_s = float(par('grasp_covered_frac')), float(par('grasp_occluded_from_s'))  # 1/12, see covered_held
        self.pad_track_s = float(par('grasp_pad_track_s'))
        self.pad_track_max, self.pad_track_dz = float(par('grasp_pad_track_max_m')), float(par('grasp_pad_track_dz_m'))
        self.pad_track_n, self.pad_track_v = int(par('grasp_pad_track_min_n')), float(par('grasp_pad_track_speed_m_s'))
        self.pad_track_min_h = float(par('grasp_pad_track_min_h_m'))
        self.turn_stable = float(par('grasp_turn_stable_s'))  # 9/11 lab: 1.0 -> 0.5, the user: the choice is a bit slow
        self.descend_min_score = float(par('descend_min_hold_score'))
        self.grasp_z_gain = float(par('grasp_z_gain'))     # 19/11: see grasp_cycle.on_grasp (was 0.2, no band)
        self.grasp_z_band = float(par('grasp_z_band_m'))
        self.verdict_px = float(par('grasp_verdict_px'))   # 19/11: grasp_cycle.grasp_verdict
        self.verdict_wait = float(par('grasp_verdict_wait_s'))   # 19/11: no 'gripper open' cancel before the verdict (targets.goal)
        # fuse_cameras (BOTH_CAMS=1): the D455 and D405 objects within fuse_agree_m confirm each other; farther apart the D455 alone
        # starts nothing; in FOLLOW a D405 seeing nothing does not lower the hold while the D455 sees the object in the hand.
        self.fuse = bool(par('fuse_cameras'))
        self.fuse_agree = float(par('fuse_agree_m'))
        self.d455_obj = None
        self.turn_speed = float(par('grasp_turn_speed_m_s'))
        self.max_jerk = float(par('target_max_jerk_m_s3'))
        self.take_m = float(par('take_spot_m'))
        self.away_zero_k = float(par('away_zero_factor'))
        self.away_rate_k = float(par('away_rate_factor'))
        self.take_spot = None
        # A hand under low_hand_z_m is putting down or taking, not offering: the arm stays where it is.
        self.low_z = float(par('low_hand_z_m'))
        self.low_hyst = float(par('low_hand_hyst_m'))
        self.low_hold, self.low_goal = False, None
        self.low_sure_score = float(par('low_hand_sure_score'))
        self.low_sure_s = float(par('low_hand_sure_s'))
        self.max_acc = float(par('target_max_acc_m_s2'))
        self.pad_track_deg = float(par('grasp_agree_deg'))  # 1/12: the same agreement as the commit (declared once)
        self.gc = GraspCommit(n_commit=int(par('grasp_commit_n')), max_turns=int(par('grasp_max_turns')), agree_deg=self.pad_track_deg, keep_s=float(par('grasp_keep_s')),
                              n_switch=int(par('grasp_switch_n')), hold_s=float(par('grasp_switch_hold_s')),
                              switch_pad_m=float(par('grasp_switch_pad_m', 0.0)),
                              switch_pad_after=int(par('grasp_switch_pad_after', 0)),
                              abs_pad=bool(par('grasp_commit_abs_pad')), abs_pad_s=float(par('grasp_commit_abs_pad_s')))   # 12/12
        self.grip = GripOffset(prior=(self.prior_radial, 0.0), max_rate=float(par('grip_offset_max_rate_m_s')))  # prior: view_offset_prior_radial_m
        self.palm_gap_v = 0.0
        self.lost_grace = bool(par('palm_lost_grace'))  # tried 8/11 (test K): 191456 at 222 s unchanged, 172406 at 85.9 s (recorded D405) 1.64 -> 2.87 s: off
        # An 'empty hand' with the object within empty_near_obj_m of the palm says nothing either way (frequent while held).
        self.empty_near = float(par('empty_near_obj_m'))
        self.hold_dbg = str(par('hold_debug_path'))  # offline analysis only: one line per D405 status frame
        self.hold_dbg_f = open(self.hold_dbg, 'w') if self.hold_dbg else None
        self.d405_max_age = float(par('d405_hand_max_age_s'))
        self.d405_filter = OneEuroPoint3D(2.0, 5.0, 1.0)
        self.d405_hand, self.d405_t, self.cam = None, -1e9, None

    def _init_motion(self, par):
        """Object evidence, workspace, pregrasp geometry, grasp cycle, give, target speed and acceleration caps."""
        # object evidence
        self.ev_tau = float(par('evidence_tau_s'))
        self.ev_d455 = float(par('evidence_d455'))
        self.ev_d405 = float(par('evidence_d405'))
        self.ev_confirm = float(par('evidence_confirm'))
        self.d405_confirm_n = int(par('d405_confirm_frames'))
        self.confirm_timeout = float(par('confirm_timeout_s'))
        self.confirm_extend = float(par('confirm_extend_s'))   # 20/11: CONFIRM held this much longer while the D455 still sees the object
        self.confirm_extend_frac = float(par('confirm_extend_fraction'))   # 23/12: see targets.py CONFIRM
        self.object_lost_s = float(par('object_lost_s'))    # FOLLOW with no object seen this long: HOME, hand or not
        # geometry
        self.min_tcp_z = float(par('min_tcp_z_m'))
        self.grasp_under_min_z = bool(par('grasp_under_min_z'))   # 22/12: see grasp_floor (nodes/handover_manager.py)
        self.grip_hold_target = bool(par('grip_hold_target'))
        self.descend_sure_score, self.descend_sure_s = float(par('grasp_descend_sure_score')), float(par('grasp_descend_sure_s'))
        self.target_floor = float(par('target_floor_m'))   # 20/11: no target under this (base frame z: the cabinet top), any phase
        self.stop_follow_max = float(par('stop_follow_max_m'))   # 20/11: STOP follows an arm moved by another controller this far at most           # [m] base frame
        self.max_tcp_z = float(par('max_tcp_z_m'))
        # Gesture: how far from where the gesture mode started the gripper may go, at most.
        self.gesture_lat_m = float(par('gesture_lateral_m'))
        self.gesture_up_m = float(par('gesture_up_m'))
        self.gesture_down_m = float(par('gesture_down_m'))
        # A hand too fast stops the gesture; the gripper never under min_tcp_z.
        self.gesture_max_hand_v = float(par('gesture_max_hand_speed_m_s'))
        self.gesture_min_z = float(par('gesture_min_z_m', self.min_tcp_z))
        # the gesture target moves at most this fast: a jump of the hand (seen ~0.1 s late through the median) moves the gripper 2-3 cm at most
        self.gesture_max_target_v = float(par('gesture_max_target_speed_m_s'))
        # Per-axis dead band with hysteresis: tremor and depth noise never move the gripper.
        self.gesture_deadband_m = float(par('gesture_deadband_m'))
        self.gesture_axis_ratio = float(par('gesture_axis_ratio'))
        self.follow_soft_start_s = float(par('follow_soft_start_s'))   # 27/11: the FOLLOW's start eased in (targets.soft_start)
        # 27/11: the reference point in front of the person (the start hand of 13 lab gestures, from the shoulders' middle: 21 cm
        # forward, 12 cm to the hand's side, 6 cm up), reached by the hand within gesture_ref_radius_m to start
        self.gesture_ref = (float(par('gesture_ref_forward_m')), float(par('gesture_ref_side_m')), float(par('gesture_ref_up_m')))
        self.gesture_torso_axis = bool(par('gesture_torso_axis'))  # 1/12, see gesture.torso_axis
        self.gesture_pull_s = float(par('gesture_pull_s'))  # 1/12, see gesture (drift)
        self.gesture_keep_frame = bool(par('gesture_keep_frame'))  # 1/12, see gesture_reference
        self.decision_w75 = bool(par('decision_velocity_w75'))  # 1/12, see targets.decision_velocity
        # 1/12: 'held out' from the observer (perception.offered; the tracker's utils/interaction_observer.py)
        self.observer_on = bool(par('observer_in_play'))
        self.gesture_ref_radius_m = float(par('gesture_ref_radius_m'))
        self.gesture_ref_still_s = float(par('gesture_ref_still_s'))   # 22/12, see gesture_goal
        self.gesture_max_target_acc = float(par('gesture_max_target_acc_m_s2'))   # 22/12, see gesture_goal_3d
        # 27/11: inspect (follow/inspect.py): the gripper this far over the pointed spot, at least this far from the fingertip
        self.inspect_standoff, self.inspect_finger = float(par('inspect_standoff_m')), float(par('inspect_finger_m'))
        self.inspect_wait_s = float(par('inspect_wait_s'))   # no pointing seen this long after the command: home
        self.inspect_min_z = float(par('inspect_min_z_m'))
        self.inspect_obstacle_m = float(par('inspect_obstacle_margin_m'))   # 27/11: the scan 12 cm over the object (gesture: 12 cm)
        self.inspect_scan_deg, self.inspect_scan_turn_s = float(par('inspect_scan_deg')), float(par('inspect_scan_turn_s'))
        self.inspect_scan_r, self.inspect_scan_circle_s = float(par('inspect_scan_r_m')), float(par('inspect_scan_circle_s'))   # the gripper never under this in inspect (the obstacle limit still on)   # 27/11: an axis under this x the largest stays still (0 off)
        self.min_radius = float(par('min_tcp_radius_m'))
        self.wait_still_v = float(par('grasp_wait_still_m_s'))   # 22/12, see grasp_cycle.hand_moves_no_grasp
        self.wait_still_s = float(par('grasp_wait_still_s'))
        self.wait_drop_m = float(par('grasp_wait_drop_m'))
        self.wait_object_still_m = float(par('grasp_wait_object_still_m'))   # 23/12, see grasp_cycle.object_stayed
        self.grasp_deeper = float(par('grasp_deeper_m'))   # 22/12, see grasp_cycle.on_grasp
        self.grasp_relook_s = float(par('grasp_relook_s'))   # 22/12, see targets.follow_goal
        self.grasp_keep_heading = bool(par('grasp_keep_heading'))   # 22/12, see grasp_cycle.on_grasp
        self.follow_alone_kuka = bool(par('follow_alone_kuka'))   # 22/12, see handover_manager.follow_style
        self.view_m = float(par('view_m'))                 # TCP over the palm while no D405 grasp
        self.grasp_view_back = float(par('grasp_view_back_m'))
        self.grasp_search_limit = float(par('grasp_search_limit_s', 0.0))
        # 21/12/2026 (the FR3 without its hand, a dry run on the real robot): the descent stops this far before the grasp point, back
        # along the approach; the hand closes there (scripts/fake_franka_hand.py). 0 = off
        self.stop_short = float(par('grasp_stop_short_m'))
        self.pregrasp_m = float(par('pregrasp_m'))          # TCP back from the D405 grasp along its approach
        self.rise_m = float(par('approach_rise_m'))         # extra height while far from the goal (8/11: 0, the arc made the 'waves' of the user's notes; a direct path is the predictable one)
        self.look_tilt = np.radians(float(par('look_tilt_deg')))
        # 8/12/2026 (FR3 twin, KUKA-like pipeline: 9 of 9 CONFIRM looks ended 'false alarm: no object'): the CONFIRM goal is a
        # point between home and the view pose, and the look at the palm fades out on arrival (with_rise_and_look): the D405 then
        # looks straight down 30 cm beside the hand. confirm_look_deg > 0: in CONFIRM the D405 keeps pointing at the palm, at most this
        # far from straight down (the FR3's 7th joint keeps the arm's posture). 0 = off (the KUKA's behaviour)
        self.confirm_look = np.radians(float(par('confirm_look_deg')))
        # 9/12 (FR3 twin, its own cell: the offered object 0.50-0.60 m over the base, the D405 at home 0.49 m, below it): in CONFIRM
        # the camera at least confirm_above_m over the palm, so that it looks at the hand from above. 0 = off (the KUKA's geometry)
        self.confirm_above = float(par('confirm_above_m'))
        # 11/12 (the user: "it bumped the object at the start"): see targets.up_and_over
        self.over_object, self.over_radius = float(par('over_object_m')), float(par('over_radius_m'))
        self.over_lead = float(par('over_lead_s'))
        self.turn_clearance = bool(par('grasp_turn_clearance'))
        self.camera_3d = bool(par('grasp_camera_3d'))
        self.obj_box = None   # (time, centre, size of the object's box along the base axes) from the D455
        self.confirm_fraction = float(par('confirm_fraction'))
        self.confirm_far_fraction, self.confirm_far_hits = float(par('confirm_far_fraction')), int(par('confirm_far_hits'))  # 16/11, see targets.py  # CONFIRM goes this far towards the view pose
        self.grasp_max_age = float(par('grasp_max_age_s'))  # 9/11 lab: 0.4 -> 0.8, 'grasp old' held 16 of the waits (2-3 poses/s live)
        # A grasp pose stays good while the palm has not moved from where it was found and the object is surely held.
        self.grasp_still_age, self.grasp_still_m = float(par('grasp_max_age_still_s')), float(par('grasp_still_m'))
        self.grasp_palm = None
        self.align_m = float(par('align_m'))  # claws turned to the grasp heading within this of the pregrasp
        self.hold_s = float(par('hold_s'))
        # grasp cycle on the same smooth target (7/11): FOLLOW -> DESCEND -> PUSH -> GRIP -> LIFT -> RETURN. Off by default, behavior:=grasp in the launch
        self.grasp_on = bool(par('grasp_enabled'))
        # Give (robot to human): HOME -> OFFER (over the open hand) -> PRESENT (still, measuring the pull) -> RELEASED (the pull rose
        # over give_pull_n and fell back) -> up and RETURN; give_k N/m of compliance along the pull, at most give_yield_m.
        self.give_on = bool(par('give_enabled')) and not self.grasp_on
        self.give_after_grasp = bool(par('give_after_grasp'))  # 11/11: grasp -> give -> grasp (lab_grasp.sh, lab_voice.sh)
        self.just_grasped = self.gave = False
        # give_after_grasp: the gripper state decides between a grasp and a give; after the give, back to the task asked.
        self.holding, self.base_task = False, 'grasp'
        self.give_hits = []  # (t, object centroid or None): the D455 positives, for the empty-hand test of the give
        self.give_above = float(par('give_above_palm_m'))     # TCP over the palm: the object hangs ~5 cm under the TCP
        self.give_obj_clear = float(par('give_obj_clear_m'))   # 14/12: air under the object's bottom in a give (<0: off)
        self.give_pull = float(par('give_pull_n'))
        self.give_drop = float(par('give_release_drop_n'))
        # Give compliance off: the force read from the torques looped with the motion it caused.
        self.give_k, self.give_yield = float(par('give_k_n_m')), float(par('give_yield_m'))  # unused for now
        self.give_timeout = float(par('give_timeout_s'))
        self.give_wait, self.give_in_reach_t = float(par('give_wait_s')), None
        self.bel_verdict_s = float(par('belief_verdict_s'))   # 24/11: 5 -> 2.5 (the user: "at most 2-2.5 s")   # 20/11: no object in the gripper this long after the GRIP: missed
        self.give_move_m = float(par('give_move_m'))   # 20/11: in PRESENT, the hand moved this much and still give_move_s: over it again
        self.give_move_s = float(par('give_move_s'))
        self.offer_lost_s = float(par('offer_lost_s'))   # 20/11: 0.3 -> 0.6 (the user's note, 171304 at 428 s: confirm it over a few frames)     # 20/11: the hand not held out this long before FOLLOW / CONFIRM give up
        self.why_home_s = float(par('why_home_s'))          # 20/11: at HOME, the reason it does not start said after this long
        self.why_home_repeat_s = float(par('why_home_repeat_s'))
        self.why_home_cmd_s = float(par('why_home_cmd_s'))  # ... 'I can't see your hand' only this long after a command
        self.search_quiet_s = float(par('search_quiet_s'))     # 20/11: no grasp this long over the object: 'please move your hand a little'
        self.search_repeat_s = float(par('search_repeat_s'))   # ... at most this often
        self.bel_settle_s = float(par('belief_settle_s'))
        # 24/11 (100910): the gripper estimator cross-checked by the D405 depth in the gripper and the D455 (grasp_cycle.object_elsewhere)
        self.depth_sure_px = float(par('gripper_depth_sure_px'))   # 25/11: over this the depth says an object, whatever the nets (hand under it 2800-4000, object 5600-49000)
        self.empty_px = float(par('gripper_empty_px'))       # under this the gripper depth is an empty gripper (empty 1200-2058, object 3300+)
        self.elsewhere_d455_n = int(par('elsewhere_d455_frames'))  # D455 'held' frames in 1 s with the hand away = the object in the hand
        self.give_evidence_s = float(par('give_evidence_s'))
        # 24/11 (144251): the D405 object at the pads as a witness of the gripper's content (grasp_cycle.pad_object)
        self.pad_obj_m = float(par('pad_object_m'))     # D405 object within this of the pad (144251: 8-9.7 cm from the TCP, hanging)
        self.pad_obj_n = int(par('pad_object_frames'))    # ... in this many D405 frames of 1 s (at 30 Hz; nf scales it)
        self.pad_obj_s = float(par('pad_object_s'))      # ... for this long (144251 replay: +2.1 s after the GRIP, inside the 2.5 s verdict)     # a hand gone in PRESENT: the depth / D455 asked this long
        self.z_spike_m = float(par('palm_z_spike_m'))   # 24/11: a palm jumping up more than this counts only after z_spike_n samples
        self.z_spike_n = int(par('palm_z_spike_n'))     # 20/11: a hand gone in PRESENT: the estimator's answer waited this long
        self.bel_hold_s = float(par('belief_hold_s'))   # 24/11: 2 -> 0.8 (inside the 2.5 s of the verdict)         # 20/11: ... and held only when still in it this long after it was seen
        self.give_failed_t, self.late_fire_s, self.late_fire_n = -1e9, float(par('late_fire_s')), int(par('late_fire_frames'))  # 16/11
        self.give_min_z = float(par('give_min_z_m'))  # 16/11, see give_goal (OFFER)
        self.give_reach, self.give_far_wait = float(par('give_reach_m')), float(par('give_far_wait_s'))  # 16/11, see give_goal
        self.give_jump_m, self.give_jump_hold = float(par('give_jump_m')), float(par('give_jump_hold_s'))  # 16/11, see give_goal
        self.give_open_s, self.give_open_n = float(par('give_open_s')), int(par('give_open_frames'))  # 16/11, see targets.py (give)
        self.give_cmd_s, self.give_cmd_t = float(par('give_command_s')), -1e9  # 16/11, see give_goal
        self.give_busy_frac, self.give_busy_hold = float(par('give_busy_frac')), float(par('give_busy_hold_s'))  # 1/12, see hand_busy
        # give_check_object: at home the D405 must see the object hanging from the pad (give_check_frames within give_check_m
        # in 1 s), else no give.
        self.give_check = bool(par('give_check_object'))
        self.give_check_m, self.give_check_n = float(par('give_check_m')), int(par('give_check_frames'))
        self.give_check_s = float(par('give_check_timeout_s'))
        self.give_verified, self.give_check_t0, self.check_pub_t = False, None, -1e9
        # ... or the grasp node's depth test over give_check_px in give_check_frames frames of 1 s.
        self.give_check_px, self.grip_px = int(par('give_check_px')), []
        self.last_fired = False
        # After a GRIP the arm waits at home until the D405 sees the fingers armed again, or a new command says go.
        self.rearm_wait = False
        self.rearm_s, self.armed_since = float(par('rearm_seen_s')), None
        # After a false alarm no new start for false_alarm_hold_s, nor while the D405 still sees the hand empty.
        self.false_alarm_hold = float(par('false_alarm_hold_s'))
        # follow_needs_offer: a start needs the hand held out (offer_reach_m nearer the base within offer_reach_window_s); it
        # stays held out until it goes offer_retract_m back for offer_retract_s.
        self.offer_needed = bool(par('follow_needs_offer'))
        self.offer_reach, self.offer_win = float(par('offer_reach_m')), float(par('offer_reach_window_s'))
        # 12/11 bag: 0.12 m / 0.3 s ended every follow on the palm's noise; the hand at the body is ~0.8-0.9 m from the base, held out 0.45-0.65
        self.offer_back, self.offer_back_s = float(par('offer_retract_m')), float(par('offer_retract_s'))
        # Held-out zone 75 cm; a quick retract needs 0.30 m/s and offer_retract_min_m back (slow moves at 70-80 cm misread).
        self.offer_zone = float(par('offer_zone_m'))  # a hand this near to the base is held out, moving or not
        self.offer_back_v, self.offer_back_lead = float(par('offer_retract_speed_m_s')), float(par('offer_retract_lead_s'))
        self.offer_back_min = float(par('offer_retract_min_m'))
        self.offer_back_frames = int(par('offer_retract_frames'))   # 22/11: the quick retract seen in this many palm updates in a row
        self.r_hist, self.offer_on, self.offer_r, self.retract_t = [], False, None, None
        self.cmd_t = -1e9  # 12/11 lab: a thumb up / fist raises the hand towards the robot: no 'out of reach' head shake for 3 s after a command
        self.give_leave, self.give_palm0 = float(par('give_leave_m')), None
        self.give_goal_p, self.give_peak, self.give_pull_t, self.give_still_t = None, 0.0, None, None
        self.grasp_settle_s = float(par('grasp_settle_s'))    # hand still and arm over it this long before going down
        # 9/12/2026 (bench of the lab PC, the evaluator chosen: gq5d5, gq5_cw 3, ONE new offer when the first offer's score is under
        # 0.35, the robot then always goes down: 7.8 % new offers, 86.8 % held, 3.1 % hand contacts on the 6 sets). reoffer_below > 0:
        # ready to go down but the best published grasp score of the last reoffer_score_s under it -> 'offer it another way', back
        # home; the next offer is taken whatever its score (for reoffer_window_s, or until a descent starts). 0 = off (as before).
        self.reoffer_below = float(par('reoffer_below', 0.0))
        self.reoffer_window_s = float(par('reoffer_window_s', 60.0))
        self.reoffer_score_s = float(par('reoffer_score_s', 0.5))
        self.reoffer_t, self.grasp_scores = None, []
        self.grasp_xy = float(par('grasp_align_m'))
        self.grasp_align_deg = float(par('grasp_align_deg'))  # 9/11 lab: 8 -> 12, 'turning to its heading' held 16 of the waits
        # 1/12 (5e: 'turning to its heading' 66 % of the waits before a descent): the descent may start with the wrist this far
        # from the grasp and finish turning on the way down, stopping descend_wait_m over the contact until within grasp_align_deg
        self.descend_align_deg = float(par('grasp_descend_align_deg'))
        self.descend_wait_m = float(par('grasp_descend_wait_m'))
        self.descend_v = float(par('descend_speed_m_s'))     # gripper study (hardware/gripper/README.md): 50 mm/s
        # push_m past the pad contact: the final plunger fires at 16.7 / 27.8 mm (p50 / p95) in simulation; the force limit ends
        # it earlier if needed.
        self.push_m = float(par('push_m'))
        # Pad force from the joint torques; the plunger fires at 4.5 / 7.0 N (p50 / p95): push_force_limit_n ends a push only
        # pressing on the hand.
        self.force_limit = float(par('push_force_limit_n'))
        self.tau, self.tau0, self.push_force, self.peak_force = None, None, 0.0, 0.0
        self.fingers = []
        self.push_v = float(par('push_speed_m_s'))
        self.grip_s = float(par('grip_s'))
        self.grip_fired_s = float(par('grip_fired_s'))   # 19/11 review: fired -> LIFT at once (grip_s only when not seen firing)
        self.push_give = float(par('push_give_m'))       # 19/11 review: the hand giving way under the push: abort
        # Give goal with the elbow bent: the iisy shoulder 0.30 m over the base, shoulder-wrist at most 0.70 m.
        self.give_shoulder_z = float(par('give_shoulder_z_m'))
        self.give_wrist = float(par('give_wrist_above_tcp_m'))
        self.give_arm_max = float(par('give_arm_max_m'))
        self.lift_m = float(par('lift_m'))
        # 22/12: see grasp_cycle.lift_dir; both 0 = straight up
        self.lift_back, self.lift_palm = float(par('lift_back_frac')), float(par('lift_palm_frac'))
        self.lift_min_up = float(par('lift_min_up'))
        self.lift_palm_min = float(par('lift_palm_min_m'))   # 23/12: lift_palm_frac only with the palm this far to the side
        self.abort_wait = float(par('grasp_abort_wait_s'))   # 24/11: an abort in the PUSH waits this long, still, for the gripper's firing
        self.abort_move = float(par('grasp_abort_move_m'))   # hand moved this far during the way down: back up
        self.descend_palm_deadband = float(par('grasp_descend_palm_deadband_m'))   # 11/12: see grasp_cycle.grasp_goal; 0 = off
        self.heading_sticky_s = float(par('grasp_heading_sticky_s'))   # 11/12: see targets.camera_away; 0 = off
        self.abort_speed = float(par('grasp_abort_speed_m_s'))
        self.abort_speed_hold = float(par('grasp_abort_speed_hold_s'))   # 10/12: the speed over abort_speed this long (0 = at once, as before)
        self.cooldown_s = float(par('after_grasp_cooldown_s'))
        self.settle_since, self.descend, self.lift_goal, self.done_t = None, None, None, -1e9
        # smoothing of the published target
        self.omega = float(par('target_omega'))             # [rad/s] critically damped position filter (3 poles)
        # target_filter: 'third_order' or 'none' (the goal itself, speed capped).
        tf = str(par('target_filter'))
        self.target_direct = tf in ('none', 'pd_ff', 'minjerk')
        # 'pd_ff': a = w^2 (goal - p) + 2 w (v_palm - v) with the palm's W75 velocity fed forward: no lag on a steady motion,
        # each 33 ms palm step spread over ~1/w, acceleration capped.
        self.target_pd = tf == 'pd_ff'
        self.pd_w, self.pd_amax = float(par('target_pd_omega')), float(par('target_pd_acc_max_m_s2'))
        self.pd_jmax = float(par('target_pd_jerk_max_m_s3'))  # 14/11: 0 = no jerk cap (the lab FAST of 13/11)
        # target_filter 'minjerk': the minimum-jerk feedback law (Hoff & Arbib 1993) towards the moving goal, horizon
        # target_mj_horizon_s, the palm velocity fed forward; capped by target_pd_acc_max_m_s2 / target_pd_jerk_max_m_s3.
        self.target_mj = tf == 'minjerk'
        self.mj_T = float(par('target_mj_horizon_s'))
        # follow_z_band_m: the followed height held within the band (targets.z_hold). Off by default.
        self.z_band = float(par('follow_z_band_m'))
        self.z_hold_s = float(par('follow_z_hold_s'))
        self.z_tau = float(par('follow_z_tau_s'))
        self.z_off_always = bool(par('grasp_z_offset_in_follow'))   # 24/11: true = the grasps' height in a plain follow too (as before)
        # 25/11: the D455 image's right in the base frame (gesture.person_left: the person faces the D455)
        try:
            import os
            import yaml
            from ament_index_python.packages import get_package_share_directory
            from scipy.spatial.transform import Rotation
            ext = yaml.safe_load(open(os.path.join(get_package_share_directory('franka_thales_experiments'), 'config', 'camera_extrinsics.yaml')))
            self.cam_right = Rotation.from_quat([ext['rotation'][k] for k in 'xyzw']).as_matrix()[:, 0]
        except Exception:  # noqa: BLE001
            self.cam_right = None
        self.follow_simple = bool(par('follow_simple'))
        # 16/11: One Euro on the followed point (follow_simple), off unless follow_euro_min_cutoff_hz > 0 (see targets.view_goal)
        mc = float(par('follow_euro_min_cutoff_hz'))
        self.follow_euro = OneEuroPoint3D(mc, float(par('follow_euro_beta')), float(par('follow_euro_d_cutoff_hz'))) if mc > 0.0 else None
        self._euro_t = None
        # 16/11: the feed-forward of pd_ff from the followed point (ff_from_followed_point, see targets.view_goal) instead of the tracker's palm
        self.ff_from_point = bool(par('ff_from_followed_point'))
        self.ff_point_tau = float(par('ff_point_tau_s'))
        self.ff_from_goal = bool(par('ff_from_goal'))  # 16/11: the pd_ff feed-forward from the final goal's velocity (handover_manager)
        self.goal_v, self._goal_prev = np.zeros(3), None
        self.follow_point_v, self._fp_prev = np.zeros(3), None
        # 16/11: follow the object the D405 sees, not the palm centre (object_offset_tau_s 0 = off; see perception.on_d405_object)
        self.obj_off_tau, self.obj_off_max = float(par('object_offset_tau_s')), float(par('object_offset_max_m'))
        self.obj_off, self.obj_off_t = np.zeros(2), None  # 13/11: goal = tracked palm (now) + z standoff, see targets.view_goal
        # follow_band_m: the follow point holds until the palm leaves this band, then follows at once, and holds again where the
        # palm stays within it for follow_settle_s (no 1 cm corrections); a palm rising more than 5 mm always moves it.
        self.follow_band = float(par('follow_band_m'))
        self.follow_settle_s = float(par('follow_settle_s'))
        # Out of the band only after follow_release_frames frames in a row (single-frame palm jumps).
        self.follow_release_n = int(par('follow_release_frames'))
        self.follow_band_rise = float(par('follow_band_rise_m'))
        self.band_out_n, self.band_frame_t = 0, None
        self.v_lp_tau = float(par('palm_velocity_lp_s'))  # the W75 velocity low-passed (prediction and feed-forward): its noise
        self.palm_v_lp, self.v_lp_t = None, None
        self.band_hold, self.band_moving, self.band_hist = None, True, []
        # 12/11: the goal velocity fed forward into that filter (1 = all of it, 0 = off as before), low-passed with goal_ff_tau_s, capped
        self.goal_ff = float(par('goal_velocity_ff'))  # MuJoCo follow test, realistic palm noise: 0.7 and 0.2 s = 390 ms delay at the lab's nervousness
        self.goal_ff_tau, self.goal_ff_vmax = float(par('goal_ff_tau_s')), float(par('goal_ff_max_m_s'))
        self.prev_goal, self.v_goal_f = None, np.zeros(3)
        self.approach_omega = float(par('approach_omega'))     # 12/11: the filter in the first approach_s of an approach (0: off)
        self.approach_s, self.approach_blend = float(par('approach_s')), float(par('approach_blend_s'))
        self.approach_t = -1e9
        # approach_pd: from home, the pd_ff filter uses approach_omega for approach_s (then back over approach_blend_s);
        # approach_v_max_m_s caps the speed in that window: one bell of speed from home to the hand.
        self.approach_pd = bool(par('approach_pd'))
        self.approach_vmax = float(par('approach_v_max_m_s'))
        self.approach_lead = float(par('approach_lead_s'))  # 12/11: in the approach, aim this far ahead along the hand's motion
        self.rot_rate = np.radians(float(par('rot_rate_deg_s')))
        self.rot_omega = float(par('rot_omega'))
        self.far = 0.0
        # Target speed cap 0.40 m/s; the follower caps every point at cart_speed_max_m_s on top (KUKA HRC limit ~0.45).
        self.v_max = float(par('max_target_speed_m_s'))
        # shaking the head ("no") for an offer just out of reach
        self.shake_deg = float(par('shake_deg'))   # 24/11 evening (the user: "+-60 from home, the no in 3 s at most"): 4 steps through 0
        self.shake_band = float(par('shake_band_m'))
        self.shake_rate = np.radians(float(par('shake_rate_deg_s')))   # 20/11: 220 -> 120, the steps wait for the wrist; 24/11: 180 (3 s)
        self.shake_still_s = float(par('shake_still_s'))  # 12/11: the hand still out of reach this long before the head shake

    def _init_robot(self, par):
        """The kinematic chains (TCP and D405) and the joint limits."""
        self.chain = KinematicChain.from_urdf(urdf_xml(), 'base', tcp_frame())
        ext = os.environ.get('FR3_D405_EXTRINSICS') or get_package_share_directory('franka_thales_experiments') + '/config/d405_extrinsics.yaml'   # 11/12: the twin's mount
        with open(ext, encoding='utf-8') as f:
            e = yaml.safe_load(f)
        qe, te = e['rotation'], e['translation']
        self.T_link_cam = np.eye(4)
        self.T_link_cam[:3, :3] = Rotation.from_quat([qe['x'], qe['y'], qe['z'], qe['w']]).as_matrix()
        self.T_link_cam[:3, 3] = [te['x'], te['y'], te['z']]
        self.cam_chain = KinematicChain.from_urdf(urdf_xml(), 'base', e['parent_frame'])
        self.cam_cols = [{n: i for i, n in enumerate(self.cam_chain.joint_names)}[j] for j in JOINTS]
        idx = {n: i for i, n in enumerate(self.chain.joint_names)}
        self.cols = [idx[j] for j in JOINTS]
        self.lo = np.array([self.chain.lower[idx[j]] for j in JOINTS]) + 0.20
        self.hi = np.array([self.chain.upper[idx[j]] for j in JOINTS]) - 0.20
        # FR3 (1/12): no KUKA wrist caps (its joints 4-6 contorted the tool); the follower's extra margins on joints 4 and 7 instead
        extra = np.array(par('joint_extra_margin_rad'), float)
        self.lo, self.hi = self.lo + extra, self.hi - extra

    def _init_state(self, par):
        """The state that the callbacks and step() share."""
        self.q = None
        self.home = None              # (p, R) of the TCP at start
        # home_joints: the home pose; empty = where the arm is at start.
        home_joints = [float(x) for x in par('home_joints')]
        self.home_joints = home_joints if len(home_joints) == len(JOINTS) else []
        self.p_t = self.v_t = None    # published target position and its velocity
        self.R_t = None
        self.palm = self.palm_v = None
        self.hand_t = -1e9
        self.hand_ok_since = None
        self.hand_bad_since = None
        self.present = False
        self.evidence, self.ev_t = 0.0, None
        self.d405_hits = []
        self.last_object_t = -1e9
        self.grasp = None             # (p, R, t)
        self.phase, self.phase_t, self.reason = 'HOME', 0.0, ''
        self.hold_goal = None
        self.shake_step = 0
        self.shake_t = -1e9
        self.reach_out_t = -1e9
        self.unreachable_n = 0
        self.reach_cache = (None, None, -1e9)
        self.last_step = None
