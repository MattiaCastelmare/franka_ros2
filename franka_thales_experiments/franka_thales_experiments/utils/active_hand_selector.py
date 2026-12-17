#!/usr/bin/env python3
"""ACTIVE / STANDBY hand selector: which hand (left / right = anatomy) feeds Kalman -> W75 -> HandState.

Per hand each frame: distance palm - gripper tip minus horizon x closing speed, arm extension rate and reach.
A hand becomes ENGAGED when it moves towards the robot (onset); the other hand takes over only with its own onset
plus a static advantage (65 % proximity, 35 % reach), or a strong static advantage, for N frames. An object in the
ACTIVE hand makes an onset transfer need interaction_object_onset_advantage more. A missing ENGAGED hand keeps its
role for interaction_engaged_memory_s."""

from collections import deque

import numpy as np
from franka_thales_msgs.msg import HandTrackingRaw
from rclpy.time import Time
from scipy.spatial.transform import Rotation
from tf2_ros import Buffer, TransformListener

from franka_thales_experiments.utils.config import load_config_file
from franka_thales_experiments.utils.tf_manager import TFManager
from franka_thales_experiments.utils.math_utils import linear_rate

LEFT, RIGHT, UNKNOWN = HandTrackingRaw.HAND_LEFT, HandTrackingRaw.HAND_RIGHT, HandTrackingRaw.HAND_UNKNOWN
OTHER = {LEFT: RIGHT, RIGHT: LEFT}
NAME = {LEFT: 'LEFT', RIGHT: 'RIGHT'}
POSE = {LEFT: (11, 15), RIGHT: (12, 16)}  # shoulder, wrist (COCO / MediaPipe pose ids)

PARAMS = ('interaction_switch_confirm_frames', 'interaction_switch_margin_m',
          'interaction_selector_horizon_s', 'interaction_min_closing_m_s',
          'interaction_min_arm_extension_rate_s', 'interaction_strong_closing_m_s',
          'interaction_closing_advantage_m_s', 'interaction_engaged_memory_s',
          'interaction_engaged_onset_advantage', 'interaction_engaged_recovery_advantage',
          'interaction_engaged_retract_m_s', 'interaction_history_gap_s', 'interaction_proximity_weight',
          'interaction_reach_weight', 'interaction_distance_scale_m', 'interaction_reach_scale',
          'interaction_retract_onset_advantage', 'interaction_far_ahead_margins',
          'interaction_pose_min_visibility', 'interaction_hip_min_visibility', 'interaction_object_memory_s',
          'interaction_object_onset_advantage', 'interaction_tcp_offset_m',
          'interaction_standby_reach', 'interaction_standby_weight')


def push(history, now, value, gap_s):
    """Append to a short history, restarting it after a gap > gap_s."""
    if history and not 0.0 < now - history[-1][0] <= gap_s:
        history.clear()
    history.append((now, value))
    return linear_rate(history)


# Presented hand: the ACTIVE hand gone for PRESENT_ABSENT_S or beyond PRESENT_FAR_M from the gripper tip, and the other
# within PRESENT_NEAR_M and not at the torso for PRESENT_HOLD_S -> the other one, without an onset (an onset can be
# missed). While following, the active hand is 0.3-0.6 m from the tip: never fires on it.
PRESENT_ABSENT_S, PRESENT_FAR_M, PRESENT_NEAR_M, PRESENT_HOLD_S = 1.5, 1.0, 0.85, 0.5


class HandSelector:

    def __init__(self, node, robot_config_path, target_frame, params):
        self.node, self.target_frame = node, target_frame
        for name in PARAMS:
            cast = int if name.endswith('_frames') else float
            setattr(self, name.replace('interaction_', ''), cast(params(name)))
        if self.switch_confirm_frames < 1:
            raise ValueError('interaction_switch_confirm_frames must be >= 1')

        # gripper tip from the robot TF at the frame stamp: ee_link + tcp_offset_m along ee_tip_axis (tcp,
        # the point of hand_distance; the TF of the bags stops at flange)
        config = load_config_file(robot_config_path)
        self.robot_cfg, self.distance_cfg = config['robot'], config['distance']
        self.base_frame = self.robot_cfg['base_frame']
        self.ee_link = self.robot_cfg.get('ee_link', 'flange')
        self.tip_axis = int(self.distance_cfg.get('ee_tip_axis', 2))  # iisy: tool z (TCP along robot.tcp_offset)

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, node)
        self.tf = TFManager(tf_buffer=self.tf_buffer, base_frame=self.base_frame, critical_links=[self.ee_link],
                            cache_max_age_s=float(self.distance_cfg.get('tf_cache_max_age_s', 0.5)),
                            logger=node.get_logger())

        # role state
        self.active = UNKNOWN
        # 11/11 (the user: "give it to left hand"): the hand asked by command (/handover/hand_request). While it is set the selector
        # gives only that hand, also when it is not seen (no hand: the arm waits), until 'auto'
        self.requested = UNKNOWN
        self.wrong_since, self.wrong_hand = None, UNKNOWN   # 25/11: the other hand held out while one is requested
        self.pending, self.pending_count = UNKNOWN, 0
        self.engaged, self.engaged_seen_s = UNKNOWN, None
        self.engaged_metric, self.engaged_reach = None, None
        self.distance_history = {LEFT: deque(maxlen=4), RIGHT: deque(maxlen=4)}
        self.arm_history = {LEFT: deque(maxlen=5), RIGHT: deque(maxlen=5)}
        self.object_seen = {LEFT: None, RIGHT: None}  # last stamp with an object in that hand (object_in_hand)

    # ------------------------------------------------------------ object in hand
    def object_callback(self, msg):
        """HandObjectState (object_in_hand, on the ACTIVE palm)."""
        if msg.valid and msg.object_present and int(msg.physical_hand) in (LEFT, RIGHT):
            self.object_seen[int(msg.physical_hand)] = msg.header.stamp.sec + 1e-9 * msg.header.stamp.nanosec

    def held_object(self, side, now):
        seen = self.object_seen.get(side)
        return seen is not None and -0.05 <= now - seen <= self.object_memory_s

    def static_advantage(self, active_metric, other_metric, active_reach, other_reach):
        """Score > 0 favours the other hand: proximity_weight robot proximity, reach_weight body reach
        (missing cues dropped, weights renormalised), plus the standby posture: a hand with reach below
        standby_reach (close to the torso) counts against itself, up to standby_weight."""
        weighted = total = 0.0
        cues = 0

        if active_metric is not None and other_metric is not None:
            da, dc = active_metric.get('distance'), other_metric.get('distance')
            if da is not None and dc is not None and np.isfinite(da) and np.isfinite(dc):
                weighted += self.proximity_weight * float(np.clip((da - dc) / self.distance_scale_m, -1.0, 1.0))
                total += self.proximity_weight
                cues += 1

        if (active_reach is not None and other_reach is not None
                and np.isfinite(active_reach) and np.isfinite(other_reach)):
            weighted += self.reach_weight * float(np.clip((other_reach - active_reach) / self.reach_scale, -1.0, 1.0))
            total += self.reach_weight
            cues += 1

        if total <= 1e-12:
            return None, 0
        return weighted / total + self.standby_weight * (self._standby(active_reach) - self._standby(other_reach)), cues

    def _standby(self, reach):
        """0 .. 1, how far a hand is below standby_reach (close to the torso)."""
        if reach is None or not np.isfinite(reach) or self.standby_reach <= 0.0:
            return 0.0
        return max(0.0, 1.0 - reach / self.standby_reach)

    # ------------------------------------------------------------ robot metric
    def _to_base(self, point, stamp):
        point = np.asarray(point, dtype=float)
        if not np.isfinite(point).all():
            return None
        if self.target_frame == self.base_frame:
            return point

        try:
            tf = self.tf_buffer.lookup_transform(self.base_frame, self.target_frame, Time.from_msg(stamp))
        except Exception:
            return None

        t, q = tf.transform.translation, tf.transform.rotation
        return Rotation.from_quat([q.x, q.y, q.z, q.w]).as_matrix() @ point + np.array([t.x, t.y, t.z])

    def _ee_point(self, stamp):
        transforms = self.tf.lookup_all([self.ee_link], stamp)
        if not transforms or self.ee_link not in transforms:
            return None

        rotation, position = transforms[self.ee_link]
        point = np.asarray(position, dtype=float) + self.tcp_offset_m * np.asarray(rotation)[:, self.tip_axis]
        return point if np.isfinite(point).all() else None

    def _metric(self, side, palm, ee, stamp, now):
        if palm is None or ee is None:
            return None
        palm = self._to_base(palm, stamp)
        if palm is None:
            return None

        distance = float(np.linalg.norm(palm - ee))
        if not np.isfinite(distance) or distance <= 0.0:
            return None

        rate = push(self.distance_history[side], now, distance, self.history_gap_s)
        closing = -rate if rate is not None else 0.0
        return {'distance': distance, 'closing': closing, 'rate_valid': rate is not None,
                'metric': distance - self.selector_horizon_s * float(np.clip(closing, -1.0, 1.0))}

    # ------------------------------------------------------------ body cues (normalised image coordinates)
    @staticmethod
    def _pose_xy(pose, index, min_visibility):
        q = pose.landmark[index]
        return np.array([float(q.x), float(q.y)]) if float(q.visibility) >= min_visibility else None

    def _extension_rate(self, pose, side, now):
        """Arm extension |shoulder - wrist| / body scale and its rate. 15/12/2026: the body scale of _reach (max of shoulder
        width and torso height), not the shoulder width alone, which collapses when the person is seen in profile and inflated
        the extension and its rate."""
        if pose is None or side not in POSE:
            return None
        shoulder, wrist = (self._pose_xy(pose, i, self.pose_min_visibility) for i in POSE[side])
        body = self._body_frame(pose)
        if body is None or shoulder is None or wrist is None:
            return None
        extension = float(np.hypot(*(wrist - shoulder))) / body[1]
        if not np.isfinite(extension):
            return None
        rate = push(self.arm_history[side], now, extension, self.history_gap_s)
        return {'extension_rate': rate if rate is not None else 0.0, 'rate_valid': rate is not None}

    def _reach(self, pose, side):
        """Wrist distance from the torso centre / body scale (max of shoulder width and torso height)."""
        try:
            return self._reach_unsafe(pose, side)
        except Exception:  # incomplete pose: no reach cue
            return None

    def _body_frame(self, pose):
        """(torso centre, body scale) in normalised image coordinates: centre between shoulders and hips (the shoulders
        without hips), scale = max(shoulder width, torso height); None without both shoulders."""
        ls, rs = self._pose_xy(pose, 11, self.pose_min_visibility), self._pose_xy(pose, 12, self.pose_min_visibility)
        if ls is None or rs is None:
            return None
        width = float(np.hypot(*(ls - rs)))
        if not np.isfinite(width) or width <= 1e-4:
            return None
        shoulders, scale = 0.5 * (ls + rs), width
        centre = shoulders
        lh, rh = self._pose_xy(pose, 23, self.hip_min_visibility), self._pose_xy(pose, 24, self.hip_min_visibility)
        if lh is not None and rh is not None:
            hips = 0.5 * (lh + rh)
            centre = 0.5 * (shoulders + hips)
            height = float(np.linalg.norm(shoulders - hips))
            if np.isfinite(height) and height > 1e-4:
                scale = max(scale, height)
        return centre, scale

    def _reach_unsafe(self, pose, side):
        if pose is None or side not in POSE:
            return None
        wrist = self._pose_xy(pose, POSE[side][1], self.pose_min_visibility)
        body = self._body_frame(pose)
        if body is None or wrist is None:
            return None
        centre, scale = body
        reach = float(np.linalg.norm(wrist - centre)) / scale
        return reach if np.isfinite(reach) else None

    # ------------------------------------------------------------ role switching
    def _set_active(self, side, reason):
        if self.active == side:
            return
        if not getattr(self, 'quiet', False):   # the auto copy (wrong hand) does not log
            self.node.get_logger().info(
                f'Active hand: {NAME.get(self.active, "UNKNOWN")} -> {NAME[side]} [{reason}]')
        self.active, self.pending, self.pending_count = side, UNKNOWN, 0

    def _switch_towards(self, side, reason, now, metric, reach):
        """One more frame of evidence for `side`; after N in a row it becomes ACTIVE and ENGAGED."""
        self.pending_count = self.pending_count + 1 if self.pending == side else 1
        self.pending = side
        if self.pending_count >= self.switch_confirm_frames:
            self._set_active(side, reason)
            self.engaged, self.engaged_seen_s = side, now
            self.engaged_metric = dict(metric) if metric is not None else None
            self.engaged_reach = reach

    def _no_switch(self):
        self.pending, self.pending_count = UNKNOWN, 0

    def _transfer(self, score, cues, onset, onset_threshold):
        """(own onset + static advantage, strong static advantage)."""
        by_onset = onset and score is not None and score >= onset_threshold
        by_recovery = score is not None and cues >= 2 and score >= self.engaged_recovery_advantage
        return by_onset, by_recovery

    def auto_copy(self):
        """27/11 (the user: "the wrong hand is simply the ACTIVE hand"): a copy of this selector as it is now, choosing on its own (no
        hand asked) and silent: while a hand is asked, the hand it takes as ACTIVE is the one held out."""
        import copy
        c = copy.copy(self)
        c.distance_history, c.arm_history = copy.deepcopy(self.distance_history), copy.deepcopy(self.arm_history)
        c.requested, c.wrong_since, c.wrong_hand, c.quiet, c.auto = UNKNOWN, None, UNKNOWN, True, None
        # from no hand: the selector sticks to its ENGAGED hand (142615 replay: the left of before kept, 19 false warnings)
        c.active, c.pending, c.pending_count = UNKNOWN, UNKNOWN, 0
        c.engaged, c.engaged_seen_s, c.engaged_metric, c.engaged_reach = UNKNOWN, None, None, None
        return c

    # ------------------------------------------------------------ main
    def select(self, result, palm_of, stamp):
        """result: front-end output; palm_of(hand landmarks) -> palm (MCP 5/9/17 mean) or None.
        Returns (active side, its landmarks, standby side, its landmarks)."""
        hands = {LEFT: getattr(result, 'left_hand_landmarks', None),
                 RIGHT: getattr(result, 'right_hand_landmarks', None)}
        pose = getattr(result, 'pose_landmarks', None)
        present = {side for side, lms in hands.items() if lms is not None}
        now = float(stamp.sec) + 1e-9 * float(stamp.nanosec)
        if self.requested in (LEFT, RIGHT):
            # the wrong hand: the one the selector would take by itself, for 1 s (lab 160529, beside the robot: the 2D reach rule never
            # fired; 142615: the asked hand lost for moments, the other hanging near, must not fire)
            if getattr(self, 'auto', None) is None:
                self.auto = self.auto_copy()
            would = self.auto.select(result, palm_of, stamp)[0]
            other = OTHER[self.requested]
            # the asked hand held out too (within PRESENT_NEAR_M of the gripper): it is the one used, never a warning (both hands out)
            rq = hands.get(self.requested)
            rm = self._metric(self.requested, palm_of(rq), self._ee_point(stamp), stamp, now) if rq is not None else None
            asked_out = rm is not None and rm['distance'] <= PRESENT_NEAR_M
            # 14/12/2026 (lab 11:38: 'wrong hand: right' with no hand in view): the auto copy sticks to its engaged hand also with no
            # hand at all; the other hand must really be there
            self.wrong_since = ((getattr(self, 'wrong_since', None) or now) if would == other and not asked_out and other in present
                                else None)
            self.wrong_hand = other if self.wrong_since is not None and now - self.wrong_since >= 1.0 else UNKNOWN
            self.wrong_debug = f'by itself the selector would take the {NAME.get(would, "UNKNOWN")} hand'
            if self.active != self.requested:
                self._set_active(self.requested, 'requested by command')
                self.engaged, self.engaged_seen_s, self.engaged_metric, self.engaged_reach = self.requested, now, None, None
            return self.requested, hands[self.requested], other, hands[other]
        self.wrong_since, self.wrong_hand, self.auto = None, UNKNOWN, None

        # per-hand cues: robot metric and arm extension
        ee = self._ee_point(stamp)
        metrics = {}
        for side in (LEFT, RIGHT):
            if hands[side] is not None:
                metric = self._metric(side, palm_of(hands[side]), ee, stamp, now)
                if metric is not None:
                    metrics[side] = metric
        body = {side: m for side in (LEFT, RIGHT) if (m := self._extension_rate(pose, side, now)) is not None}

        # bootstrap: the hand nearest the robot (or the only visible one)
        if self.active == UNKNOWN:
            if len(metrics) == 1:
                self._set_active(next(iter(metrics)), 'single robot-valid hand')
            elif len(metrics) == 2:
                self._set_active(min(metrics, key=lambda s: metrics[s]['metric']), 'robot-centric bootstrap')
            elif len(present) == 1:
                self._set_active(next(iter(present)), 'single visible hand bootstrap')

        active, other = self.active, OTHER.get(self.active, UNKNOWN)
        am, om = metrics.get(active), metrics.get(other)
        ab, ob = body.get(active), body.get(other)
        a_reach, o_reach = self._reach(pose, active), self._reach(pose, other)

        valid = lambda m: m is not None and m['rate_valid']
        closing_at_least = lambda m, v: valid(m) and m['closing'] >= v
        extending = lambda b: (b is not None and b['rate_valid']
                               and b['extension_rate'] >= self.min_arm_extension_rate_s)

        # onset = approaching the robot AND (arm extending OR strong approach)
        active_onset = closing_at_least(am, self.min_closing_m_s) and (
            extending(ab) or closing_at_least(am, self.strong_closing_m_s))
        closing_advantage = (om['closing'] - (am['closing'] if valid(am) else 0.0)) if om is not None else 0.0
        o_strong = closing_at_least(om, self.strong_closing_m_s) and (
            not valid(am) or closing_advantage >= self.closing_advantage_m_s)
        o_extending = extending(ob)
        o_onset = closing_at_least(om, self.min_closing_m_s) and (o_extending or o_strong)

        # only an onset creates engagement; while visible the ENGAGED hand refreshes its memory
        if self.engaged not in (LEFT, RIGHT) and active in present and active_onset:
            self.engaged, self.engaged_seen_s = active, now
            self.engaged_metric, self.engaged_reach = (dict(am) if am is not None else None), a_reach

        engaged = self.engaged == active
        if engaged and active in present:
            self.engaged_seen_s = now
            if am is not None:
                self.engaged_metric = dict(am)
            if a_reach is not None:
                self.engaged_reach = a_reach

        if active in present:
            if engaged:
                score, cues = self.static_advantage(am, om, a_reach, o_reach)
                retracting = valid(am) and am['closing'] <= -self.engaged_retract_m_s
                onset_threshold = self.retract_onset_advantage if retracting else self.engaged_onset_advantage
                # object in the ACTIVE hand: weighs only in doubt, never for a hand going to standby
                # (retracting, or less extended than the other one)
                if (not retracting and self.held_object(active, now)
                        and (a_reach is None or o_reach is None or a_reach >= o_reach)):
                    onset_threshold += self.object_onset_advantage
                by_onset, by_recovery = self._transfer(score, cues, o_onset, onset_threshold)
                far_ahead = (am is not None and om is not None
                             and np.isfinite(am['distance']) and np.isfinite(om['distance'])
                             and am['distance'] - om['distance'] >= self.far_ahead_margins * self.switch_margin_m)
                by_recovery = by_recovery and (o_onset or far_ahead)
                if by_onset or by_recovery:
                    self._switch_towards(
                        other,
                        f'ENGAGED transfer onset={int(by_onset)} recovery={int(by_recovery)} static={score:.3f} '
                        f'object={int(self.held_object(active, now))} retracting={int(retracting)} '
                        f'reach={a_reach}/{o_reach}',
                        now, om, o_reach)
                else:
                    self._no_switch()
            elif (om is not None and o_onset
                  and (am is None or om['metric'] + self.switch_margin_m < am['metric'])):
                arm_rate = ob['extension_rate'] if ob is not None else 0.0
                self._switch_towards(
                    other,
                    f'consensus onset d={om["distance"]:.3f}m closing={om["closing"]:.3f}m/s '
                    f'arm_rate={arm_rate:.3f}/s',
                    now, om, o_reach)
            else:
                self._no_switch()
        else:
            # ACTIVE missing: a short dropout of the ENGAGED hand does not end its role
            age = now - self.engaged_seen_s if (engaged and self.engaged_seen_s is not None) else float('inf')
            if age <= self.engaged_memory_s:
                score, cues = self.static_advantage(self.engaged_metric, om, self.engaged_reach, o_reach)
                by_onset, by_recovery = self._transfer(score, cues, o_onset, self.engaged_onset_advantage)
                if other in present and (by_onset or by_recovery):
                    self._switch_towards(other, f'ENGAGED dropout transfer age={age:.3f}s static={score:.3f}',
                                         now, om, o_reach)
                else:
                    self._no_switch()
            else:
                score, cues = (self.static_advantage(self.engaged_metric, om, self.engaged_reach, o_reach)
                               if (other in present and om is not None) else (None, 0))
                by_onset, by_recovery = self._transfer(score, cues, o_onset, self.engaged_onset_advantage)
                strong = o_strong and o_extending
                if other in present and (by_onset or by_recovery or strong):
                    self._switch_towards(
                        other,
                        f'ENGAGED long-dropout transfer onset={int(by_onset)} '
                        f'recovery={int(by_recovery)} strong={int(strong)}',
                        now, om, o_reach)
                else:
                    self._no_switch()

        # 22/11: the presented hand rule (see PRESENT_*)
        if active in present:
            self.active_seen_s = now
        a_gone = ((active not in present and now - getattr(self, 'active_seen_s', now) >= PRESENT_ABSENT_S)
                  or (am is not None and am['distance'] >= PRESENT_FAR_M))
        o_ready = (other in present and om is not None and om['distance'] <= PRESENT_NEAR_M
                   and (o_reach is None or o_reach >= self.standby_reach))
        if a_gone and o_ready and self.active == active:
            self.present_since = getattr(self, 'present_since', None) or now
            if now - self.present_since >= PRESENT_HOLD_S:
                where = 'gone' if am is None else '%.2f m away' % am['distance']
                self._set_active(other, 'presented hand: active %s, other %.2f m, reach %s' % (where, om['distance'], o_reach))
                self.engaged, self.engaged_seen_s, self.engaged_metric, self.engaged_reach = other, now, dict(om), o_reach
                self.present_since = None
        else:
            self.present_since = None
        active, other = self.active, OTHER.get(self.active, UNKNOWN)
        return active, hands.get(active), other, hands.get(other)


