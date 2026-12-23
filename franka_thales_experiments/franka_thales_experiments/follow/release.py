"""Does the hand still hold the object? The hold score from the D405 status of each frame (on_hold), the rigid test, the place
where an object was left, the hand that walked away, the gripper fingers seen open.

Part of the handover_manager node: ReleaseMixin is a base class of HandoverManager (nodes/handover_manager.py) and uses its state.
"""
import numpy as np
from std_msgs.msg import String


class ReleaseMixin:

    def at_left_spot(self, p, now):
        """The object is where one was let go, and the hand had gone away from there since (a "release" with the object still in the still hand is no release:
        191456 at 65.7 s, the next "held" frames were taken for the object left and the arm went home again)."""
        if self.left_obj is None or now - self.left_obj_t > self.left_spot_s:
            return False
        if not self.left_away and self.palm_raw is not None and now - self.tracked_t <= 0.2:
            self.left_away = float(np.min(np.linalg.norm(self.left_obj - self.palm_raw, axis=1))) >= self.left_d0 + 0.04
        return self.left_away and float(np.min(np.linalg.norm(self.left_obj - p, axis=1))) <= self.left_spot_m

    def remember_left(self, now):
        """Where the object was let go: every object the D405 saw in the last 0.7 s (it jumps between the one let go and others on the table, 181532 at 202 s)."""
        pts = [o for t, o in self.recent_objs if now - t <= 0.7]
        if pts:
            self.left_obj, self.left_obj_t = np.array(pts), now
            self.left_d0 = float(np.min(np.linalg.norm(self.left_obj - self.palm_raw, axis=1))) if self.palm_raw is not None else 0.0
            self.left_away = False

    def start_ok(self, now):
        """Real evidence of an object in the hand, enough to move: the D455 (persistent, moving with the palm) or start_d405_frames D405 "held" frames in 0.5 s."""
        if self.legacy_start:
            return self.evidence > 0.0 and now - self.last_object_t <= 0.5
        self.look_start = False
        agree = self.cameras_agree(now)
        if agree is not None and self.d455_held(now) and not self.vetoed():
            if agree:
                return True   # fuse_cameras: both cameras see the object at the same place
            return False      # they see it in different places: no start on the D455
        if (self.d455_held(now) and not self.vetoed() and sum(1 for t in self.look_hits if now - t <= self.look_s) >= self.d455_start_hits
                and self.d455_strong(now)):
            # Also d455_start_hits D455 objects within look_s (a single D455 hit started on an empty hand).
            return True
        if sum(1 for t in self.d405_hits if now - t <= 0.5) < self.start_d405_n:
            # A look needs the hand to have come towards the robot (reach_out_t) within look_reach_s: an object offered always is.
            if (self.look_n > 0 and (self.look_reach_s <= 0.0 or now - self.reach_out_t <= self.look_reach_s)
                    and sum(1 for t in self.look_hits if now - t <= self.look_s) >= self.look_n
                    and self.d455_strong(now, getattr(self, 'look_frac', -1.0), getattr(self, 'look_conf', -1.0))):
                self.look_start = True  # only a look: the D405 decides (goal, CONFIRM)
                return True
            # look_consecutive D455 frames in a row with the object and the hand held out: a LOOK too (the D405 decides); after a
            # false alarm not again for look_retry_s.
            if (getattr(self, 'look_consecutive', 0) > 0 and self.offered(now) and self.look_retry_ok(now)
                    and self.d455_run(now) >= getattr(self, 'look_consecutive', 0)):
                self.look_start = True
                self.look_why = f'{self.d455_run(now)} D455 frames in a row'
                return True
            # The D455 hand class 'holding' (>= 0.8, look_d455_consecutive frames) also triggers a look (97 % of the real offers,
            # 3 false looks in 16 empty hands); the D405 confirms or vetoes.
            hr_t, hr_n = getattr(self, 'd455_holding_run', (-1e9, 0))
            if (getattr(self, 'look_holding_on', False) and getattr(self, 'look_consecutive', 0) > 0 and self.offered(now)
                    and self.look_retry_ok(now) and now - hr_t <= 0.3 and hr_n >= self.look_consecutive):
                self.look_start = True
                self.look_why = f'{hr_n} D455 frames in a row of a hand holding something'
                return True
            return False
        if not self.start_motion:
            return True
        # A held object moves with the hand: over the last second the object moved start_move_m like the palm, or "held" in
        # most D405 frames of that second (an object offered and kept still).
        h = [x for x in self.h_hist if now - x[0] <= 1.0]
        if len(h) >= 2:
            dp, do = h[-1][1] - h[0][1], h[-1][2] - h[0][2]
            if float(np.linalg.norm(do)) >= self.start_move and float(np.linalg.norm(do - dp)) <= 0.5 * float(np.linalg.norm(dp)) + 0.02:
                return True
        frames = [x for x in self.hold_log if now - x[0] <= 1.0]
        return len(frames) >= self.nf(10) and sum(1 for x in frames if x[1] == 1) >= 0.8 * len(frames)

    def near_take(self):
        """The palm back near where this object was taken (8/11, the user: "when I come back to where I took the object, check again, more carefully";
        on the 4 bags 8 of the 9 releases were within 35 cm of it, the holds went up to 20-150 cm away)."""
        if self.low_hold:
            return True
        if self.take_spot is None or self.palm_raw is None or self.take_m <= 0.0:
            return True
        return float(np.linalg.norm(self.palm_raw - self.take_spot)) <= self.take_m

    def walked_away(self):
        """The window release test: one object, still, that was by the palm at the start of the window, and the palm went away from it."""
        h = self.leave_hist
        if len(h) < self.leave_n or h[-1][0] - h[0][0] < 0.5 * self.leave_win:
            return False
        P = np.array([x[1] for x in h])
        O = np.array([x[2] for x in h])
        if float(np.max(np.linalg.norm(O - O[0], axis=1))) > self.leave_still:
            return False
        d = np.linalg.norm(P - O, axis=1)
        if d[0] > self.leave_near or float(np.linalg.norm(P[-1] - P[0])) < self.leave_palm or d[-1] - d[0] < self.leave_palm:
            return False
        return bool(np.all(d[-3:] > d[0] + 0.5 * self.leave_palm))  # gone and staying away, not one palm frame off

    def look_retry_ok(self, now):
        """22/11 (the user: "waiting 5 s after a false confirm makes no sense"): after a look the D405 did not confirm, a new look at once
        if the hand was drawn back and held out again since (offer_t), else after look_retry_s (1.5 s): no going back and forth every
        2.5 s on the same still hand, no long wait for a hand offered again."""
        return now - self.d455_veto_t > self.look_retry_s or getattr(self, 'offer_t', -1e9) > self.d455_veto_t

    def d455_run(self, now):
        """The D455 frames in a row with the object, up to now (the last 2 s)."""
        n = 0
        for x in reversed(self.d455_frames):
            if now - x[0] > 2.0 or not x[1]:
                break
            n += 1
        return n

    def d455_strong(self, now, frac=-1.0, conf=-1.0):
        """16/11 (start_evidence.py on the starts of 16/11): the D455 network called an empty hand "with an object" in 7-100 % of the frames
        of the second before 11 false starts, at a median confidence of 0.52-0.72 (all 0.69 or less where it saw it in half the frames or
        more); before the real starts it led, in 79-100 % of them at 0.74-0.87. A start from the D455 needs the object in d455_start_frac of its
        hand frames in look_s, at a median confidence of d455_start_conf; 0 = off (as before)"""
        frac = self.d455_start_frac if frac < 0.0 else frac  # 17/11: the LOOK passes its own thresholds (params look_d455_frac / conf)
        conf = self.d455_start_conf if conf < 0.0 else conf
        if frac <= 0.0 and conf <= 0.0:
            return True
        w = [x for x in self.d455_frames if now - x[0] <= self.look_s]
        if len(w) < 5:
            return False
        pos = [x[2] for x in w if x[1]]
        return bool(pos) and len(pos) >= frac * len(w) and float(np.median(pos)) >= conf

    def d455_held(self, now):
        return now - self.d455_t <= self.d455_fresh

    def vetoed(self):
        """13/11 lab (lab_voice_20261113_150833: after the veto, RETURN -> CONFIRM 'object again' on the same D455 run, ~150 times in 1 s, and
        a FOLLOW in the end): a veto holds until new evidence, a new run of D455 positives or a "held" of the D405 itself."""
        return self.d455_veto_t > max(self.d455_run_t, self.d405_held_raw_t)

    def d405_says_empty(self, now):
        """The D405 looks at the palm and calls it empty: d405_veto_frames raw "empty hand" in d405_veto_window_s with the palm in its image, no "held"."""
        if self.d405_veto_n <= 0:
            return False
        # 11/12: not while the arm is still on its way to the standoff (the hand at the image's edge, the object not yet in it: 'empty')
        if (getattr(self, 'phase', None) == 'CONFIRM' and getattr(self, 'over_object', 0.0) > 0.0 and getattr(self, 'prev_goal', None) is not None
                and float(np.linalg.norm(self.prev_goal - self.p_t)) > 0.04):
            return False
        # 22/12 night (twin, 42 offers: 31 of the 126 trials went home up to 9 times in 15 s, one every 2 s, with 50-100 D455 views of the
        # object in the hand and the hold score at 1.0: the D405 still far, or the object past its image's edge): that many D455 views in
        # the last second keep the D405's 'empty' from sending the arm home; without a D405 object no grasp is chosen anyway
        n_ = getattr(self, 'd405_veto_d455', 0)
        if n_ > 0 and self.hold_score >= 0.8 and sum(1 for t in self.look_hits if now - t <= 1.0) >= n_:
            return False
        # In CONFIRM only the frames of the look itself count (from 0.3 s after it began), not those of the hand moving in.
        since = self.phase_t + 0.3 if getattr(self, 'phase', None) == 'CONFIRM' else -1e9
        recent = [x for x in self.d405_raw if now - x[0] <= self.d405_veto_win and x[2] and x[0] >= since]
        return sum(1 for x in recent if x[1] == 2) >= self.nf(self.d405_veto_n) and not any(x[1] == 1 for x in recent)

    def on_fingers(self, msg):
        self.fingers = (self.fingers + [(self.now(), bool(msg.data))])[-3:]
        self.fing_hist = [x for x in getattr(self, 'fing_hist', []) if self.now() - x[0] <= 3.0] + [(self.now(), bool(msg.data))]
        # Armed again only with nothing held and armed in every frame for rearm_s.
        now = self.now()
        # Also read in STOP. The D405 decides: armed in every frame for rearm_s at HOME / STOP = armed, whatever the node believed
        # (an armed gripper holds nothing): holding, give, re-arm wait all cleared.
        # 1/12 (152319): after a grasp judged held with the view covered (covered_held), while the D405 is still covered: an 'armed'
        # read then is not believed (it would clear the object just grasped)
        cv = [v for t, v in getattr(self, 'cov_hist', []) if now - t <= 1.0]
        covered = (len(cv) >= 5 and min(cv) >= getattr(self, 'covered_frac', float('inf'))
                   and getattr(self, 'occluded_held_g', None) is not None and getattr(self, 'occluded_held_g', None) == getattr(self, 'grip_t', None))
        if not msg.data or self.phase not in ('HOME', 'STOP') or covered:
            self.armed_since = None
        elif getattr(self, 'armed_since', None) is None:
            self.armed_since = now
        if self.armed_since is not None and now - self.armed_since >= self.rearm_s and (self.holding or self.give_on or self.given_empty):
            self.holding, self.give_on, self.given_empty = False, False, False
            newer = getattr(self, 'gripper_active', False) and self.grasp_on and self.cmd_t > (getattr(self, 'grip_t', None) or 0.0)
            self.rearm_wait, self.await_cmd = False, not newer
            self.get_logger().info('the D405 sees the gripper armed: nothing in it (taken, or a give stopped before the release); '
                                   'waiting for a new command')
        if self.rearm_wait and self.armed_since is not None and now - self.armed_since >= self.rearm_s:
            self.rearm_wait = False
            lr = getattr(self, 'last_result', None)
            if self.grasp_on and lr is not None and lr[0] in ('missed', 'lost') and lr[1] == getattr(self, 'grip_t', None):
                # After a MISSED grasp the re-arm is the go-ahead: the grasp goes on by itself.
                self.await_cmd = False
                self.say_pub.publish(String(data="Thanks. I'll try again."))
                self.get_logger().info('Franka Hand reopened after a missed grasp: trying again')
            elif getattr(self, 'gripper_active', False) and self.grasp_on and self.cmd_t > (getattr(self, 'grip_t', None) or 0.0):
                # 11/12 (the user, on the videos: "the robot moves only when I take the hand back and offer again"): the Franka Hand opens by
                # itself, and the 'grasp' came after the last closing: that IS the new command. It was thrown away when the fingers had
                # opened (4-5 s lost, until the person offered again)
                self.await_cmd = False
                self.get_logger().info('the hand is open again, the grasp command came after the last closing: going on')
            else:
                # 18/11 (the user: "after the re-arm it waits for a new command"): the task of before does not start again by itself
                self.await_cmd = True
                self.get_logger().info('Franka Hand ready: waiting for a new command (follow / grasp / give)')

    def armed_sure(self, now):
        """17/11 (robot run 174845: twice the follow started with the gripper closed on an unsure or single 'armed' reading): armed in every
        D405 frame for armed_sure_s, at home with nothing held (armed_since)."""
        return getattr(self, 'armed_since', None) is not None and now - self.armed_since >= 0.5

    def gripper_open(self, now):
        """None if unknown; True: the armed fingers are in their place in the last frames; False: gone (2 of the last 3 frames, fresh)."""
        recent = [f for t, f in self.fingers if now - t <= 0.3]
        if len(recent) < 2:
            return None
        return sum(recent) >= len(recent) - 1 if len(recent) == 3 else all(recent)

    def nf(self, n, tuned_hz=30.0):
        """19/11 night (the user: "the cameras at their maximum"): n D405 frames, a threshold tuned with the D405 at tuned_hz, as the
        same TIME at the D405 rate measured now (d405_hold over the last 2 s): 60 Hz doubles it. Never fewer frames than tuned (a D405
        slower than that, on USB 2, keeps the tuned count: no decision on less evidence than before)."""
        log = getattr(self, 'd405_ticks', None)
        if not log or len(log) < 10 or log[-1] - log[0] < 0.5:
            return n
        k = max(1.0, (len(log) - 1) / (log[-1] - log[0]) / tuned_hz)
        return max(n, int(round(n * k)))

    def on_hold(self, msg):
        now = self.now()
        self.d405_ticks = [t for t in getattr(self, 'd405_ticks', []) if now - t <= 2.0] + [now]
        dt = float(np.clip(now - self.hold_t, 0.0, 0.2))
        self.hold_t = now
        status = int(msg.data)
        in_view = self.palm_in_d405()
        self.d405_raw = [x for x in self.d405_raw if now - x[0] <= 1.0] + [(now, status, in_view)]  # before any D455 override (d405_veto)
        if status == 1:
            self.d405_held_raw_t = now
        # Palm and object compared only with a fresh palm.
        seen = self.obj_seen is not None and now - self.obj_seen[0] <= 0.1 and self.palm_raw is not None and now - self.tracked_t <= self.pair_age
        left = False
        if status == 1 and seen and self.at_left_spot(self.obj_seen[1], now):
            status = 3  # the object left on the table, with the hand still next to it
        if (status == 1 and seen and self.held_max > 0.0 and now - self.tracked_t <= 0.2
                and float(np.linalg.norm(self.obj_seen[1] - self.palm_raw)) > self.held_max):
            status = 3
        if now - self.d455_empty_t <= self.d455_fresh and not self.d455_held(now) and status != 2:
            status = 2
        # Where one camera does not see the hand the other does: the D455 'held' (specific: 0-1 % of not-held frames) wins also
        # over a D405 that misses the object in the close-up view.
        if self.d455_held(now) and not self.latched and status in (0, 2, 3):
            status = 1
        ambiguous = False
        # A "held" with the object under the palm says nothing (held objects sit above it: p5 +1.2 cm).
        if (self.above_m > -1.0 and status == 1 and seen and not self.d455_held(now)
                and float(self.obj_seen[1][2]) < float(self.palm_raw[2]) + self.above_m):
            status, ambiguous = 0, True
        if (self.empty_near > 0.0 and status == 2 and seen and not self.latched and now - self.tracked_t <= 0.2 and now - self.d455_empty_t > self.d455_fresh
                and float(np.linalg.norm(self.obj_seen[1] - self.palm_raw)) <= self.empty_near):
            status, ambiguous = 0, True
        if seen and self.anchor is not None:
            # A hand letting go also moves away from the object (a palm estimate sliding along a turning hand does not).
            d_now, d_then = float(np.linalg.norm(self.palm_raw - self.obj_seen[1])), float(np.linalg.norm(self.anchor[0] - self.anchor[1]))
            # The margin grows with the palm speed by rigid_speed_s (the delay between the two cameras).
            v_p = max(float(np.linalg.norm(self.palm_v)) if self.palm_v is not None else 0.0, self.palm_gap_v)  # 181532 at 141.43 s: 7 cm after a 0.17 s gap
            rm = self.rigid_m + self.rigid_speed_s * v_p
            apart = (float(np.linalg.norm(self.palm_raw - self.anchor[0])) - float(np.linalg.norm(self.obj_seen[1] - self.anchor[1])) > rm and d_now - d_then > rm)
            # An object point that jumped elsewhere (another object) says nothing about the hand.
            if self.rigid_same > 0.0 and float(np.linalg.norm(self.obj_seen[1] - self.anchor[1])) > self.rigid_same:
                apart = False
            # let go means the object stayed: an object that moved as much as this since the last good frame went with the hand (palm estimate sliding along it)
            if self.static_m > 0.0 and float(np.linalg.norm(self.obj_seen[1] - self.anchor[1])) > self.static_m:
                apart = False
            self.left_n = self.left_n + 1 if apart else 0
            left = self.left_n >= self.nf(self.rigid_frames)
        else:
            apart = False
        self.leave_hist = [x for x in self.leave_hist if now - x[0] <= self.leave_win]
        if seen:
            self.leave_hist.append((now, self.palm_raw.copy(), self.obj_seen[1].copy()))
        if self.leave_win > 0.0 and not left and not self.latched and not self.d455_held(now) and self.walked_away():
            left = True
        # An object that moves with a fast palm is in that hand, whatever the image rule says.
        moving_fast = self.palm_v is not None and float(np.linalg.norm(self.palm_v)) >= self.moving_speed
        if self.together and status == 3 and seen and not apart and self.anchor is not None and moving_fast:
            pm = float(np.linalg.norm(self.palm_raw - self.anchor[0]))
            om = float(np.linalg.norm(self.obj_seen[1] - self.anchor[1]))
            if pm >= self.together_min and abs(pm - om) <= self.together_tol:
                status = 1
        # "Object alone" (not an empty hand, the release signal): the D405 object within fuse_palm_m of the D455 palm is in that
        # hand; an object lying on the open palm (within on_palm_xy_m, 0..on_palm_dz_m above) hides the hand from the D405 and is
        # on it.
        if (self.on_palm_xy > 0.0 and status == 3 and seen and not apart and now - self.tracked_t <= self.pair_age
                and not self.at_left_spot(self.obj_seen[1], now)
                and float(np.linalg.norm(self.obj_seen[1][:2] - self.palm_raw[:2])) <= self.on_palm_xy
                and 0.0 <= float(self.obj_seen[1][2] - self.palm_raw[2]) <= self.on_palm_dz):
            status = 1
        if (getattr(self, 'empty_on_palm', False) and status == 2 and seen and not apart and not self.latched and now - self.tracked_t <= self.pair_age
                and not self.at_left_spot(self.obj_seen[1], now)
                and float(np.linalg.norm(self.obj_seen[1][:2] - self.palm_raw[:2])) <= self.on_palm_xy
                and 0.0 <= float(self.obj_seen[1][2] - self.palm_raw[2]) <= self.on_palm_dz):
            status = 1  # 17/11: the object on the palm, the hand half out of the D405 image (see params.empty_on_palm)
        if status == 1:
            self.native_h_t = now
        if (self.fuse_m > 0.0 and status == 3 and seen and not apart and not self.latched and now - self.native_h_t <= self.fuse_s and now - self.tracked_t <= 0.2
                and float(np.linalg.norm(self.palm_raw - self.obj_seen[1])) <= self.fuse_m
                and (self.fuse_growth <= 0.0 or (self.anchor is not None and float(np.linalg.norm(self.palm_raw - self.obj_seen[1])) - float(np.linalg.norm(self.anchor[0] - self.anchor[1])) <= self.fuse_growth))):
            status = 1
        if status == 1 and seen and not apart and (self.rigid_near <= 0.0 or float(np.linalg.norm(self.palm_raw - self.obj_seen[1])) <= self.rigid_near):  # a "held" frame in the first frame apart must not reset the test: after a release they come alone
            grip_now = self.obj_seen[1] - self.palm_raw
            together = self.anchor is not None and float(np.linalg.norm(self.obj_seen[1] - self.anchor[1])) > 0.03 and float(np.linalg.norm(
                (self.palm_raw - self.anchor[0]) - (self.obj_seen[1] - self.anchor[1]))) <= 0.03
            if (self.anchor is None or self.anchor_tol <= 0.0 or together
                    or float(np.linalg.norm(grip_now - (self.anchor[1] - self.anchor[0]))) <= self.anchor_tol):
                self.anchor = (self.palm_raw.copy(), self.obj_seen[1].copy())
        if left:
            status = 2  # whatever the image rule says: the hand is not holding it
            self.remember_left(now)
            self.latched, self.left_seen = True, True
        # 17/11 (params.other_object_m, follow_nothing_neutral): frames that say nothing about the hand
        neutral = False
        if status == 1 and seen:
            self.last_onpalm = (now, self.obj_seen[1].copy(), self.palm_raw.copy())
        lo = getattr(self, 'last_onpalm', None)
        recent = lo is not None and now - lo[0] <= getattr(self, 'other_object_s', 3.0) and not self.latched and self.phase == 'FOLLOW'
        if (recent and getattr(self, 'other_object_m', 0.0) > 0.0 and status == 3 and seen
                and float(np.linalg.norm(self.obj_seen[1] - lo[1])) > self.other_object_m and float(np.linalg.norm(self.palm_raw - lo[2])) < 0.08):
            neutral = True
        if recent and getattr(self, 'nothing_neutral', False) and status == 0 and now - self.tracked_t <= 0.2:
            neutral = True
        self.hold_log = [x for x in self.hold_log if now - x[0] <= 1.0] + [(now, status)]
        if status == 1 and seen:
            self.h_hist = [x for x in self.h_hist if now - x[0] <= 1.0] + [(now, self.palm_raw.copy(), self.obj_seen[1].copy())]
        self.hold_streak = self.hold_streak + 1 if status == 1 else 0
        slow = self.palm_v is None or float(np.linalg.norm(self.palm_v)) < self.moving_speed
        self.empty_run = self.empty_run + 1 if status == 2 and slow else 0 if status == 1 else self.empty_run
        if self.empty_run >= self.nf(self.empty_latch_n):
            self.latched = True
        # a run of "held" undoes the latch, but not right after the D455 saw the hand empty (181532 at 202.8 s: the D405 next to the object just left)
        if status == 1 and self.hold_streak >= self.nf(6) and now - self.d455_empty_t > self.d455_block_s:
            self.latched, self.left_seen = False, False
        if status == 1:
            self.hold_h_t = now
            self.hold_hits = [t for t in self.hold_hits if now - t <= 0.5] + [now]
            if self.hold_streak >= self.nf(6):  # a stray frame after the release must not clear it (6/11 bags: 8 % of those frames, in pairs)
                self.hold_neg = False
        elif (status == 2 or (status == 3 and in_view)) and not neutral:
            self.hold_neg = True
        # With the palm out of the image only an empty hand says anything, for a while (palm_lost_grace: tried, off).
        palm_lost = now - self.tracked_t > 0.3
        if status in (0, 3) and not in_view and (not self.hold_neg or (palm_lost and self.lost_grace)):
            self.hold_out_t = now if self.hold_out_t is None else self.hold_out_t
            if now - self.hold_out_t < self.hold_grace:
                return
        elif in_view or status == 1:
            self.hold_out_t = None
        # a single "held" frame does nothing: after a release they come alone and each gave the arm up to 0.27 s towards the person (0.07 s with this rule)
        rate = 0.0 if status == 1 and (self.hold_streak < self.nf(2) or self.latched) else self.hold_rates.get(status, -1.0)
        if neutral:
            rate = 0.0
        if getattr(self, 'fuse', False) and status == 0 and rate < 0.0 and self.phase == 'FOLLOW' and self.d455_held(now):
            rate = 0.0   # fuse_cameras: the D405 sees nothing, the D455 sees the object in the hand
        if status == 2 and moving_fast and not self.latched:
            rate = -self.empty_moving_rate
        # The object in the hand until a moment ago and the hand moving fast (blur): the score waits. It ends with the object left
        # behind (rigid test), an empty hand once slower, or too long without a "held".
        if status == 1 and self.hold_streak >= self.nf(2) and not self.latched:
            self.held_ev_t = now
        if (self.suspend_s > 0.0 and status != 1 and moving_fast and not left and not self.latched and now - self.held_ev_t <= self.suspend_s
                and now - self.tracked_t <= 0.2):
            rate = 0.0
        if ambiguous:
            rate = 0.0
        if rate < 0.0 and not left and not self.near_take():
            rate *= self.away_rate_k
        # A D405 "held" with the object over 15 cm from the palm (left on the table) does not raise the score, nor any within
        # d455_empty_block_s of a D455 empty hand.
        if rate > 0.0 and status == 1 and not self.d455_held(now):
            if seen and self.hold_near > 0.0 and float(np.linalg.norm(self.obj_seen[1] - self.palm_raw)) > self.hold_near:
                rate = 0.0
            if now - self.d455_empty_t <= self.d455_block_s:
                rate = 0.0
        # On the way down only the rigid test and the hand moving end it (close up the D405 calls the hand "empty").
        if rate < 0.0 and not left and self.phase in ('DESCEND', 'PUSH', 'GRIP'):
            rate = 0.0
        if left:
            rate = -self.left_rate
        self.hold_score = float(np.clip(self.hold_score + rate * dt, 0.0, 1.0))
        self.hold_zero_t = None if self.hold_score > 0.0 else (now if self.hold_zero_t is None else self.hold_zero_t)
        if self.hold_dbg_f is not None:
            an = self.anchor
            pr = self.palm_raw if self.palm_raw is not None else np.zeros(3)
            ob = self.obj_seen[1] if self.obj_seen is not None else np.zeros(3)
            try:  # 9/11 lab: the disk filled up and the flush killed the node, the arm stood still: a debug log never stops the follow
                self.hold_dbg_f.write(' '.join('%.3f' % float(x) for x in [now, int(msg.data), status, seen, apart, self.left_n if seen and an is not None else -1, left, self.latched,
                                  rate, self.hold_score, moving_fast, in_view, self.hold_neg, now - self.tracked_t, *pr, *ob,
                                  *(an[0] if an is not None else np.zeros(3)), *(an[1] if an is not None else np.zeros(3))]) + '\n')
                self.hold_dbg_f.flush()
            except OSError as e:
                self.get_logger().error(f'hold debug log off: {e}')
                self.hold_dbg_f = None

    def decay(self, now):
        if self.ev_t is not None:
            self.evidence *= np.exp(-max(0.0, now - self.ev_t) / self.ev_tau)
        self.ev_t = now
