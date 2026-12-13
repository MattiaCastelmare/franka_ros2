"""What the follow node knows of the hand and the object: joint states, the palm (D455, filtered and gated), the object seen
by the D405 and the D455, the view offset between the two cameras, the "hand still" filter.

Part of the handover_manager node: PerceptionMixin is a base class of HandoverManager (nodes/handover_manager.py) and uses its state.
"""
import numpy as np
from franka_thales_experiments.follow.common import stamp, vertical, JOINTS


class PerceptionMixin:

    def fk(self, q):
        qc = np.zeros(self.chain.n_joints)
        qc[self.cols] = q
        return self.chain.forward(qc)

    def on_js(self, msg):
        d = dict(zip(msg.name, msg.position))
        if all(j in d for j in JOINTS):
            self.q = np.array([d[j] for j in JOINTS])
            if len(msg.effort) == len(msg.name):
                e = dict(zip(msg.name, msg.effort))
                t = np.array([e[j] for j in JOINTS])
                self.tau = t if self.tau is None else self.tau + 0.15 * (t - self.tau)  # ~10 Hz at 250 Hz
            if self.home is None:
                T = self.fk(self.q)
                self.home = (T[:3, 3].copy(), vertical(T[:3, :3]))
                if len(self.home_joints) == len(JOINTS):  # 11/11 voice: started wherever the arm is, home is the handover pose
                    T_home = self.fk(np.array(self.home_joints, dtype=float))
                    self.home = (T_home[:3, 3].copy(), vertical(T_home[:3, :3]))
                self.p_t, self.v_t, self.R_t = T[:3, 3].copy(), np.zeros(3), T[:3, :3].copy()
                self.a_t, self.w_t, self.al_t = np.zeros(3), np.zeros(3), np.zeros(3)
                qc = np.zeros(self.cam_chain.n_joints)
                qc[self.cam_cols] = self.q
                T_tcp_cam = np.linalg.inv(T) @ self.cam_chain.forward(qc) @ self.T_link_cam
                self.cam = (T_tcp_cam[:3, 3].copy(), T_tcp_cam[:3, 2].copy())  # D405 position and axis, TCP frame

    def on_hand(self, msg):
        p = np.array([msg.palm_position.x, msg.palm_position.y, msg.palm_position.z])
        tracked = (msg.position_valid and int(msg.position_source) in (1, 2) and int(msg.physical_hand) != 0
                   and np.isfinite(p).all())
        # 6/11 lab: the tracker jumped to the other hand on the pendant (z = -0.2, 1 m away) and the arm went for it at full speed
        if self.phase in ('CONFIRM', 'FOLLOW', 'HOLD', 'DESCEND', 'PUSH', 'GRIP') and (np.linalg.norm(p[:2]) > self.max_dist or p[2] < self.min_z):
            return
        conf = float(msg.tracking_confidence)
        # The strict palm test only to start; once engaged any tracked position is good enough (the confidence drops with an
        # object in the hand).
        engaged = self.phase in ('CONFIRM', 'FOLLOW', 'HOLD', 'DESCEND', 'PUSH', 'GRIP')
        if not (tracked and (conf >= (self.follow_min_conf if engaged else self.min_conf)
                             and (engaged or msg.valid))):
            return
        t = stamp(msg.header)
        # A hand state older than the newest one is dropped (two tracker frames processed side by side).
        if self.palm_raw is not None and t <= self.tracked_t:
            return
        if engaged and self.palm is not None and not self.palm_gate(p, t):
            return
        # A palm farther than palm_spike_m from where the hand should be is left out, unless spike_frames in a row agree.
        if self.spike_m > 0.0 and self.palm is not None and self.palm_raw is not None and 0.0 < t - self.tracked_t < 0.2:
            v = self.palm_v if self.palm_v is not None else np.zeros(3)
            if float(np.linalg.norm(p - (self.palm_raw + v * (t - self.tracked_t)))) > self.spike_m:
                self.spikes = [x for x in self.spikes if t - x[0] < 0.2] + [(t, p.copy())]
                if len(self.spikes) < self.spike_frames or max(float(np.linalg.norm(x[1] - p)) for x in self.spikes) > self.spike_m:
                    return
            self.spikes = []
        dt = t - self.hand_t if self.palm is not None else 0.0
        v = msg.palm_velocity  # the tracker's own prediction (Kalman), when it has one
        self.palm_v_tracker = (np.array([v.x, v.y, v.z]) if msg.velocity_valid and np.isfinite([v.x, v.y, v.z]).all()
                               else None)
        if self.v_lp_tau > 0.0 and self.palm_v_tracker is not None:
            h = 0.033 if self.v_lp_t is None else float(np.clip(t - self.v_lp_t, 0.0, 0.2))
            self.palm_v_lp = (self.palm_v_tracker.copy() if self.palm_v_lp is None or h <= 0.0 or h >= 0.2
                              else self.palm_v_lp + (1.0 - np.exp(-h / self.v_lp_tau)) * (self.palm_v_tracker - self.palm_v_lp))
            self.v_lp_t = t
        self.set_palm(p, t, dt)
        # after a tracking gap the palm comes back where the hand went meanwhile: its speed over the gap (the filtered speed still says "slow")
        gap = t - self.tracked_t
        self.palm_gap_v = (float(np.linalg.norm(p - self.palm_raw)) / gap if self.palm_raw is not None and 0.1 < gap < 1.0 else 0.0)
        self.tracked_t = t
        self.palm_measured = int(msg.position_source) == 1   # 27/11: the gesture follows measured palms only (2 = estimated)
        self.palm_side = int(msg.physical_hand)              # 1 left, 2 right: the side of the gesture's reference point
        self.palm_raw = p
        # A jump up of more than z_spike_m over the 0.3 s median counts only from its z_spike_n-th sample in a row (~50 ms):
        # a hand really coming up is followed 50 ms later, a single wrong palm never.
        z = float(p[2])
        recent = [x[1] for x in self.z_hist if x[0] >= t - 0.3]
        if recent and self.z_spike_m > 0.0 and z - float(np.median(recent)) > self.z_spike_m:
            self.z_spike_cnt = getattr(self, 'z_spike_cnt', 0) + 1
            if self.z_spike_cnt < self.z_spike_n:
                z = float(np.median(recent))
        else:
            self.z_spike_cnt = 0
        self.palm_raw_z = z
        self.z_hist = [x for x in self.z_hist if x[0] >= t - self.z_fit_s] + [(t, z)]
        r = self.palm[:2] / max(np.linalg.norm(self.palm[:2]), 1e-6)
        if float(self.palm_v[:2] @ r) < -0.10:  # palm moving towards the base
            self.reach_out_t = t
        self.update_offer(t)

    def update_offer(self, t):
        """12/11: the hand held out (offer_on): it came offer_reach_m nearer to the base in the last offer_reach_window_s; drawn back offer_retract_m."""
        # Distance from the base over a 0.3 s median (single-frame palm jumps read as "drawn back").
        self.r_raw = [x for x in getattr(self, 'r_raw', []) if t - x[0] <= 0.3] + [(t, float(np.linalg.norm(self.palm[:2])))]
        r = float(np.median([x[1] for x in self.r_raw]))
        self.r_hist = [x for x in self.r_hist if t - x[0] <= self.offer_win] + [(t, r)]
        # only a hand in reach (12/11 lab: walking up from 1.3 m read as "held out" and, with the hand dropped out of reach each frame, logged 30 times)
        rh_ = self.palm[:2] / max(float(np.linalg.norm(self.palm[:2])), 1e-6)
        coming = self.palm_v is None or float(self.palm_v[:2] @ rh_) < -0.05  # 12/11: only a hand coming nearer, not one going back
        reached = r <= self.max_dist and max(x[1] for x in self.r_hist) - r >= self.offer_reach and coming
        if (reached or r <= self.offer_zone) and not self.offer_on:  # came nearer, or already well forward
            self.get_logger().info(f'hand held out ({100 * r:.0f} cm from the base)')
            self.offer_on, self.offer_r, self.offer_t = True, r, self.now()   # 22/11: offer_t, a hand held out again (look_retry_ok)
        # Going away from the base faster than offer_back_v and about to leave the held-out zone within offer_back_lead_s:
        # drawn back at once (moving the object back and forth in front of the robot does not do it).
        rh = self.palm[:2] / max(float(np.linalg.norm(self.palm[:2])), 1e-6)
        v_out = float(self.palm_v[:2] @ rh) if self.palm_v is not None else 0.0  # the filtered palm's speed away from the base, at once
        # ... for offer_retract_frames palm updates in a row.
        fast = (self.offer_on and v_out > self.offer_back_v and r + v_out * self.offer_back_lead > self.offer_zone + 0.10
                and r - self.offer_r > getattr(self, 'offer_back_min', 0.05))
        self.back_n = getattr(self, 'back_n', 0) + 1 if fast else 0
        if fast and self.back_n >= getattr(self, 'offer_back_frames', 1):
            self.get_logger().info(f'hand drawn back (going away at {v_out:.2f} m/s for {self.back_n} frames, {100 * r:.0f} cm from the base)')
            self.offer_on, self.offer_r, self.retract_t, self.back_n = False, None, None, 0
        if self.offer_on:
            self.offer_r = min(self.offer_r, r)
            # A slow move back counts as drawn back only out of the arm's reach (max_dist).
            if r > max(self.offer_r + self.offer_back, self.offer_zone + 0.10, self.max_dist):  # 12/11 bag: back past 75 cm, not a jitter at 66
                self.retract_t = self.retract_t if self.retract_t is not None else t
                if t - self.retract_t >= self.offer_back_s:
                    self.get_logger().info(f'hand drawn back ({100 * (r - self.offer_r):.0f} cm)')
                    self.offer_on, self.offer_r, self.retract_t = False, None, None
            else:
                self.retract_t = None

    def offered(self, now):
        """The hand held out. 1/12 (the user: the observer decides, not the brain): the observer's in_play (/handover/observer, the
        tracker's utils/interaction_observer.py: the held-out rule that was here plus the body: far, not held forward, down along the body,
        at the face) when fresh (observer_in_play); else the brain's own rule (offer_on), as before."""
        if not self.offer_needed:
            return True
        ob = getattr(self, 'obs_play', None)
        if getattr(self, 'observer_on', False) and ob is not None and now - ob[0] <= 0.3:
            if not ob[1] and ob[2] and ob[2] != 'not held out' and now - getattr(self, 'out_said_t', -1e9) > 2.0:
                self.out_said_t = now
                self.get_logger().info(f'observer: the hand out of play ({ob[2]})')
            return ob[1] and self.hand_fresh(now)
        return self.offer_on and self.hand_fresh(now)

    def on_observer(self, msg):
        """1/12: the observer's interaction state (see offered)."""
        self.obs_play = (self.now(), bool(msg.in_play), str(msg.in_play_reason))
        self.obs_state = (self.now(), int(msg.state))   # 13/12: HOLD / APPROACHING / RETREATING of the hand alone (observer_hand_only)

    def observer_state(self, now, max_age=0.3):
        """13/12: the observer's state of the hand ('HOLD', 'APPROACHING', 'RETREATING'), None when stale or lost."""
        o = getattr(self, 'obs_state', None)
        if o is None or now - o[0] > max_age:
            return None
        return {2: 'HOLD', 3: 'APPROACHING', 4: 'RETREATING'}.get(o[1])

    def set_palm(self, p, t, dt):
        self.palm, self.palm_v = self.palm_filter(p, dt)
        self.hand_t = t
        v = self.palm_v_tracker if self.palm_v_tracker is not None else self.palm_v
        speed = float(np.linalg.norm(v))
        low, high = self.predict_gate
        gate = float(np.clip((speed - low) / (high - low), 0.0, 1.0)) if high > low else 1.0
        horizon = self.predict_s + (float(np.clip(self.now() - t, 0.0, self.predict_max_age)) if self.predict_latency else 0.0)
        pred = self.palm + v * min(1.0, self.predict_max_v / max(speed, 1e-6)) * horizon * gate
        if self.goal_palm is None:
            self.goal_palm = pred.copy()
        e = pred - self.goal_palm
        n = float(np.linalg.norm(e))
        if n > self.deadband:
            self.goal_palm = self.goal_palm + e * (1.0 - self.deadband / max(n, 1e-9))

    def update_view_offset(self, target_xy, t, source_object):
        if self.palm is None or t - self.hand_t > 0.3 or (not source_object and t - self.view_seen_t < 0.3):
            return  # the object, when seen, wins over the centre of the hand
        if self.grip_model:
            now = self.now()
            if not source_object:
                return  # the hand centre (D405 hand) no more moves the offset: the grip model does
            in_hand = (now - self.hold_h_t <= 0.3 or self.d455_held(now)) and self.palm_raw is not None and now - self.tracked_t <= self.pair_age
            if in_hand and float(np.linalg.norm(np.asarray(target_xy) - self.palm_raw[:2])) <= self.held_max:
                v = max(float(np.linalg.norm(self.palm_v)) if self.palm_v is not None else 0.0, self.palm_gap_v)
                self.grip.update(t, self.palm_raw[:2], target_xy, v)
                self.view_seen_t = t
                self.view_n += 1
            return
        # The view offset is measured while the hand moves and in the first half second; at rest it stays.
        self.view_n += 1
        # 7/11 replay, 172406 at 52 s: the object left on the table moved the offset, and the arm with it, after the release. Only an object in the hand says where it is in the hand
        if self.guard_release and source_object and self.view_n > self.view_fast_n and self.now() - self.hold_h_t > 0.3 and self.now() - self.hold_t <= 1.0:
            self.view_off_t = t
            return
        # The offset is learnt only at low hand speed (palm and object are not of the same instant when fast); when the D405
        # object stays far from palm + offset for some frames the palm estimate moved: the offset follows at once.
        ref0 = self.palm_raw[:2] if self.offset_raw and self.palm_raw is not None else self.palm[:2]
        self.jump_n = self.jump_n + 1 if (self.jump_m > 0.0 and source_object and float(np.linalg.norm(target_xy - ref0 - self.view_off)) > self.jump_m) else 0
        jumped = self.jump_n >= self.jump_frames
        if (not jumped and self.offset_freeze_speed > 0.0 and self.view_n > self.view_fast_n and self.palm_v is not None
                and float(np.linalg.norm(self.palm_v)) >= self.offset_freeze_speed):
            self.view_off_t = t
            if source_object:
                self.view_seen_t = t
            return
        if self.freeze_offset and self.view_n > 15 and (self.palm_v is None or float(np.linalg.norm(self.palm_v)) < 0.05):
            self.view_off_t = t
            if source_object:
                self.view_seen_t = t
            return
        dt = 0.033 if self.view_off_t is None else float(np.clip(t - self.view_off_t, 0.0, 0.2))
        self.view_off_t = t
        if source_object:
            self.view_seen_t = t
        tau = self.view_tau_fast if self.view_n <= self.view_fast_n else self.view_tau
        tau = self.jump_tau if jumped else tau
        ref = self.palm_raw[:2] if self.offset_raw and self.palm_raw is not None else self.palm[:2]
        self.view_off += (1.0 - np.exp(-dt / tau)) * (np.clip(target_xy - ref, -0.15, 0.15) - self.view_off)
        if source_object and self.view_n > self.view_fast_n:  # the grip of this session, in the frame of the hand's direction: where the next offer starts
            r = self.palm[:2] / max(float(np.linalg.norm(self.palm[:2])), 1e-6)
            self.prior = (float(self.view_off @ r), float(self.view_off @ np.array([-r[1], r[0]])))

    def on_d405_object(self, msg):
        now = self.now()
        self.obj_seen = (now, np.array([msg.point.x, msg.point.y, msg.point.z]))
        # 24/11: kept 2 s (was 1): grasp_cycle.pad_near looks over 1.5 s; every other user filters its own window
        self.recent_objs = [x for x in self.recent_objs if now - x[0] <= 2.0] + [(now, self.obj_seen[1].copy())]
        # the first approach: the object the D405 sees near the palm, whatever the hand rule says, sets the view offset (no goal over the palm first)
        if (self.offset_d405_obj and self.phase in ('CONFIRM', 'FOLLOW') and self.view_n <= self.view_fast_n and self.palm_raw is not None and now - self.tracked_t <= 0.2
                and float(np.linalg.norm(self.obj_seen[1] - self.palm_raw)) <= 0.2 and not self.at_left_spot(self.obj_seen[1], now)):
            self.update_view_offset(self.obj_seen[1][:2], now, True)
        # The object's offset from the palm, low-passed (object_offset_tau_s) and capped (object_offset_max_m): follow_simple goes
        # over the object instead of the palm centre.
        if (self.obj_off_tau > 0.0 and self.phase in ('CONFIRM', 'FOLLOW') and self.palm_raw is not None and now - self.tracked_t <= 0.2
                and float(np.linalg.norm(self.obj_seen[1][:2] - self.palm_raw[:2])) <= 0.15 and not self.at_left_spot(self.obj_seen[1], now)):
            dt = float(np.clip(now - self.obj_off_t, 0.0, 0.2)) if self.obj_off_t is not None else 0.0
            self.obj_off_t = now
            raw = self.obj_seen[1][:2] - self.palm_raw[:2]
            self.obj_off = self.obj_off + min(1.0, dt / self.obj_off_tau) * (raw - self.obj_off)
            n = float(np.linalg.norm(self.obj_off))
            if n > self.obj_off_max:
                self.obj_off *= self.obj_off_max / n

    def on_d455_object(self, msg):
        """utils/d455_evidence through nodes/d455_object: present only when persistent and moving with the palm."""
        if msg.valid and msg.object_present:
            now = self.now()
            if now - self.d455_t > self.d455_new_gap:
                self.d455_run_t = now  # a new run of D455 positives (see d405_veto)
            self.d455_t = now
            c = np.array([msg.object_centroid_3d.x, msg.object_centroid_3d.y, msg.object_centroid_3d.z])
            if np.isfinite(c).all():
                self.d455_obj = (now, c)   # fuse_cameras
                self.d455_obj_hist = [x for x in getattr(self, 'd455_obj_hist', []) if now - x[0] <= 1.0] + [(now, c)]   # 13/12
        self.on_object(msg)

    def cameras_agree(self, now):
        """fuse_cameras: True / False when the D455 and D405 objects are both fresh (within / beyond fuse_agree_m), None otherwise."""
        o4, o5 = getattr(self, 'd455_obj', None), self.obj_seen
        if not getattr(self, 'fuse', False) or o4 is None or o5 is None or now - o4[0] > 0.3 or now - o5[0] > 0.3:
            return None
        return float(np.linalg.norm(o4[1] - o5[1])) <= self.fuse_agree

    def on_d455_holding_run(self, msg):
        self.d455_holding_run = (self.now(), int(msg.data))

    def on_d455_hold(self, msg):
        now = self.now()
        self.d455_hist = [x for x in getattr(self, 'd455_hist', []) if now - x[0] <= 6.0] + [(now, int(msg.data))]   # 19/11: grasp_verdict
        # (8/11: also requiring a fresh palm here slowed 172406 at 34.3 s and 185340 at 62.3 s by 0.6 s, the palm is often lost right after a release: not done)
        if int(msg.data) == 2 and self.d455_empty:
            self.d455_empty_t = self.now()

    def palm_in_d405(self):
        """The palm inside the D405 image, from the arm's own pose: outside it, a D405 that sees nothing says nothing."""
        if self.palm is None or self.q is None:
            return False
        if self.now() - self.tracked_t > 0.3:  # 8/11, 191456 at 147 s: a palm lost 0.8 s ago is not "in the image" (the score fell on a D405 seeing nothing)
            return False
        qc = np.zeros(self.cam_chain.n_joints)
        qc[self.cam_cols] = self.q
        T = self.cam_chain.forward(qc) @ self.T_link_cam
        p = T[:3, :3].T @ (self.palm - T[:3, 3])
        return p[2] > 0.05 and abs(p[0] / p[2]) < 0.9 and abs(p[1] / p[2]) < 0.5

    def object_state(self, now):
        """(speed factor, object gone), from the D405 hold score, or from object_present while the D405 is off (hand out of its image)."""
        if now - self.hold_t <= 1.0:
            zero = self.left_zero_s if self.left_seen else self.hold_zero_s
            if not self.left_seen and not self.near_take():
                zero *= self.away_zero_k  # away from where the object was taken: a release is less likely there, more patience
            # Grasping over a hand held out in the D405 image, the D405 alone needs grasp_hold_zero_s to call the object gone; a hand
            # taken back still stops at once.
            if self.grasp_on and self.phase == 'FOLLOW' and self.offered(now) and self.palm_in_d405() and not self.left_seen:
                zero = max(zero, self.grasp_hold_zero)
            if self.phase == 'FOLLOW' and not self.left_seen and getattr(self, 'follow_zero', 0.0) > 0.0:
                zero = max(zero, self.follow_zero)  # 17/11 (params.follow_hold_zero_s)
            return float(np.clip(self.hold_score / 0.5, 0.0, 1.0)), self.hold_zero_t is not None and now - self.hold_zero_t >= zero
        age = now - max(self.last_object_t, self.hold_h_t)
        age = max(0.0, age - self.hold_grace) if not self.hold_neg else age
        return (float(np.clip(1.0 - (age - self.fade_start) / self.fade_s, 0.0, 1.0)),
                age >= self.object_lost_s or (self.hold_neg and self.empty_clock >= self.seen_empty_s))

    def on_d405_hand(self, msg):
        """Centre of the hand seen by the D405 (also the part out of the image, from the MediaPipe landmarks): it wins
        over the D455 palm in the view goal, so the arm moves to frame the whole hand."""
        p = np.array([msg.point.x, msg.point.y, msg.point.z])
        t = stamp(msg.header)
        if np.isfinite(p).all():
            self.d405_hand, _ = self.d405_filter(p, t - self.d405_t)
            self.d405_t = t
            self.update_view_offset(self.d405_hand[:2], t, False)

    def object_as_palm(self, msg, t):
        """6/11 lab: the tracker misses a hand holding something (20 % of the frames) and MediaPipe on the D405 misses it
        too, while YOLO still finds the object: with no palm for object_palm_after_s the object stands in for it, moved
        by the object-palm offset of the last 2 s, so that the arm does not stop half way."""
        c = np.array([msg.object_centroid_3d.x, msg.object_centroid_3d.y, msg.object_centroid_3d.z])
        if not np.isfinite(c).all() or np.linalg.norm(c) < 0.01:
            return
        if self.palm_raw is not None and 0.0 <= t - self.tracked_t <= 0.1:
            self.obj_offsets.append((t, self.palm_raw - c))
        self.obj_offsets = [o for o in self.obj_offsets if t - o[0] <= 2.0]
        # never for long: an object left on the table must not keep the arm there
        if (self.phase not in ('CONFIRM', 'FOLLOW', 'HOLD') or self.palm is None or t - self.hand_t <= 0.0
                or not self.obj_after_s <= t - self.tracked_t <= self.obj_max_s):
            return
        offset = np.median([o[1] for o in self.obj_offsets], axis=0) if len(self.obj_offsets) >= 3 else np.zeros(3)
        p = c + offset
        if self.palm_gate(p, t):
            self.set_palm(p, t, t - self.hand_t)
            self.object_palm_n += 1

    def palm_gate(self, p, t):
        """A palm far from the last one for a hand's speed is ignored (6/11 lab: 30 cm in 0.4 s when the D405 sees a phone
        close up), unless it stays there: then it was the hand."""
        if np.linalg.norm(p - self.palm) <= self.gate_m + self.gate_speed * max(t - self.hand_t, 0.0):
            self.gate_since = None
            return True
        self.gate_since = self.gate_since if self.gate_since is not None else t
        if t - self.gate_since < self.gate_hold_s:
            return False
        self.gate_since = None
        return True  # after this pause the filter restarts from the new position (dt > 0.2 s)

    def on_object(self, msg):
        now = self.now()
        self.decay(now)
        if msg.valid and not msg.object_present:  # hand seen, no object: the clock of "it has left the object"
            if self.empty_t is not None:
                self.empty_clock += float(np.clip(now - self.empty_t, 0.0, 0.2))
            self.empty_t = now
        else:
            self.empty_t = None
        if msg.valid and not msg.gripper_camera:  # 16/11: every D455 frame of the hand, for d455_strong
            self.d455_frames = [x for x in self.d455_frames if now - x[0] <= 2.0] + [(now, bool(msg.object_present), float(msg.object_confidence))]
        if msg.valid and msg.object_present and not msg.gripper_camera:
            self.look_hits = [t for t in self.look_hits if now - t <= 2.0] + [now]
            c3 = np.array([msg.object_centroid_3d.x, msg.object_centroid_3d.y, msg.object_centroid_3d.z])
            ok3 = bool(np.isfinite(c3).all() and np.linalg.norm(c3) > 0.01)
            self.give_hits = [x for x in self.give_hits if now - x[0] <= 2.0] + [(now, c3 if ok3 else None)]
            if ok3 and getattr(self, 'over_object', 0.0) > 0.0:
                self.obj_box = (now, c3, np.array([msg.dimensions.x, msg.dimensions.y, msg.dimensions.z], float))
        if msg.valid and msg.object_present:
            self.empty_clock = 0.0
            self.object_as_palm(msg, stamp(msg.header))
            c = np.array([msg.object_centroid_3d.x, msg.object_centroid_3d.y])
            if msg.gripper_camera and np.isfinite(c).all() and np.linalg.norm(c) > 0.01:
                self.update_view_offset(c, stamp(msg.header), True)
            gain = self.ev_d405 if msg.gripper_camera else self.ev_d455
            self.evidence = min(1.0, self.evidence + gain * (1.0 - self.evidence))
            self.last_object_t = now
            if msg.gripper_camera:
                self.d405_hits.append(now)

    def hand_fresh(self, now):
        return self.palm is not None and now - self.hand_t <= self.hand_timeout

    def forward(self):
        return (self.palm is not None and np.linalg.norm(self.palm[:2]) <= self.max_dist and self.palm[2] >= self.min_z)

    def update_presence(self, now):
        good = self.hand_fresh(now) and self.forward()
        if good:
            self.hand_bad_since = None
            self.present = True
            # A hand back within offer_resume_s and offer_resume_m of where the tracker lost it is still held out.
            lost = getattr(self, 'offer_gone', None)
            if (lost is not None and not self.offer_on and now - lost[0] <= getattr(self, 'offer_resume_s', 2.0)
                    and float(np.linalg.norm(self.palm - lost[1])) <= getattr(self, 'offer_resume_m', 0.15)):
                self.offer_on, self.offer_r, self.retract_t = True, float(np.linalg.norm(self.palm[:2])), None
                self.get_logger().info('hand back where it was lost: still held out')
            self.offer_gone = None
        else:
            self.hand_bad_since = self.hand_bad_since or now
            if now - self.hand_bad_since >= self.hand_off_s:
                if self.present and self.offer_on and self.palm is not None:
                    self.offer_gone = (now, self.palm.copy())
                self.present = False
                self.offer_on, self.offer_r, self.retract_t = False, None, None

    def palm_pred(self):
        return self.goal_palm

    _STILL_STATE = ('hist', 'is_still', 'still_since', 'held_hand', 'was_still', 'still_gap', 'still_gap_t')

    def still_filter_second(self, hand, now):
        """13/11: the same dead band with its own state, on another signal (the tracker's palm brought to now, follow_simple): the point to
        follow is held still by it, while self.is_still and the grasp rules keep coming from the filtered palm, as always."""
        mine = getattr(self, '_still2', None)
        if mine is None:
            mine = dict(hist=[], is_still=False, still_since=None, held_hand=None, was_still=False, still_gap=np.zeros(3), still_gap_t=None)
        saved = {k: getattr(self, k) for k in self._STILL_STATE}
        for k, v in mine.items():
            setattr(self, k, v)
        try:
            out = self.still_filter(hand, now)
            self._still2 = {k: getattr(self, k) for k in self._STILL_STATE}
        finally:
            for k, v in saved.items():
                setattr(self, k, v)
        return out, self._still2['is_still']

    def still_filter(self, hand, now):
        """6/11 lab: without a deadband the arm stopped less but shook once arrived (TCP 15 cm/s with the hand still), with one it
        stopped while following a slow hand. So a deadband only while the hand is really still: held position, net motion over
        0.4 s under still_speed for 0.25 s; it goes as soon as the net motion exceeds move_speed."""
        self.hist.append((now, hand.copy()))
        while len(self.hist) > 2 and now - self.hist[0][0] > 0.4:
            self.hist.pop(0)
        dt = max(now - self.hist[0][0], 1e-3)
        net = float(np.linalg.norm(hand - self.hist[0][1])) / dt if dt > 0.2 else 1.0
        if net > self.move_speed:
            self.is_still, self.still_since = False, None
        elif net < self.still_speed:
            self.still_since = now if self.still_since is None else self.still_since
            if now - self.still_since >= 0.25:
                self.is_still = True
        else:
            self.still_since = None
        if self.held_hand is None or not self.is_still:
            # 7/11 demo: on leaving the deadband the goal stepped by up to the band (2 cm), a jerk at the start of each motion: the step fades instead
            if self.held_hand is not None and self.was_still and self.still_gap_tau > 0.0:
                self.still_gap = self.held_hand - hand
            self.was_still = False
            dt_g = float(np.clip(now - self.still_gap_t, 0.0, 0.1)) if self.still_gap_t is not None else 0.0
            self.still_gap_t = now
            self.still_gap = self.still_gap * (np.exp(-dt_g / self.still_gap_tau) if self.still_gap_tau > 0.0 else 0.0)
            self.held_hand = hand.copy()
            return hand + self.still_gap
        self.was_still, self.still_gap_t = True, now
        self.still_gap = np.zeros(3)
        if self.up_no_band and hand[2] > self.held_hand[2]:
            self.held_hand[2] = hand[2]  # upwards no deadband: a hand rising slowly towards the gripper is not "still"
        e = hand - self.held_hand
        n = float(np.linalg.norm(e))
        if n > self.still_band:
            self.held_hand = self.held_hand + e * (1.0 - self.still_band / n)
        return self.held_hand.copy()
