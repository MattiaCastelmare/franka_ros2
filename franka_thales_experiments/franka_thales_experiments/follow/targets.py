"""Where the TCP should go: the view pose over the palm, the follow pose, the speed caps, the reach check of the pose (IK in a
worker thread) and goal(), the state machine that picks the goal of the current phase.

Part of the handover_manager node: TargetMixin is a base class of HandoverManager (nodes/handover_manager.py) and uses its state.
"""
import numpy as np
import rclpy
from scipy.spatial.transform import Rotation, Slerp
import time as _time
from franka_thales_experiments.follow.common import vertical, look_at
from franka_thales_experiments.nodes.ruckig_follower import ik_step
from franka_thales_experiments.utils.grasp_commit import align_flip
from franka_thales_experiments.utils.urdf_chain import so3_log


class TargetMixin:

    def lateral_factor(self, now, strict):
        """Speed factor sideways: as towards the person, except for a short gap of the D405 while the hand is moving."""
        moving = self.palm_v is not None and float(np.linalg.norm(self.palm_v)) >= self.moving_speed
        if self.guard_release and now - self.tracked_t > 0.2:  # the speed of a palm no more tracked says nothing (172406 at 52 s: the arm went on sideways after the release)
            moving = False
        if moving and not self.latched and now - self.hold_t <= 1.0 and now - self.hold_h_t <= self.lateral_grace:
            return 1.0
        return strict

    def cap_velocity(self, now, dt):
        """Following with the object not sure: nothing towards the person, sideways see lateral_factor, upwards (away from the hand) always free."""
        f = self.object_state(now)[0]
        g = self.lateral_factor(now, f)
        rn = float(np.linalg.norm(self.p_t[:2]))
        radial = np.r_[self.p_t[:2] / max(rn, 1e-6), 0.0]
        out = max(float(self.v_t @ radial), 0.0) * radial
        up = np.array([0.0, 0.0, max(float(self.v_t[2]), 0.0)])
        # Moving towards the base is away from the person: free like upwards (the arm out by the body must be able to come in).
        inward = min(float(self.v_t @ radial), 0.0) * radial if self.free_inward else np.zeros(3)
        up = up + inward
        lat = self.v_t - out - up
        # Brake from the speed it has now, not from the maximum: an arm nearly still when the object is let go must not start
        # after the hand.
        self.v_cap = max(self.v_max * f, min(self.v_cap if self.v_cap is not None else self.v_max, float(np.linalg.norm(out)) + 1e-3) - self.stop_decel * dt)
        self.v_lat = max(self.v_max * g, min(self.v_lat if self.v_lat is not None else self.v_max, float(np.linalg.norm(lat)) + 1e-3) - self.stop_decel * dt)
        self.debug_f = (f, g)
        for part, cap in ((out, self.v_cap), (lat, self.v_lat)):
            n = float(np.linalg.norm(part))
            if n > cap:
                u = part / n
                part *= cap / n
                self.a_t = self.a_t - max(0.0, float(self.a_t @ u)) * u
        self.v_t = out + lat + up

    def reachable(self, p, R):
        """IK from the present joints (few iterations): (ok, reached position)."""
        q = self.q.copy()
        for _ in range(30):
            _time.sleep(0.0005)  # yield the GIL to the 100 Hz loop (this runs in its own thread)
            T = self.fk(q)
            err = np.r_[p - T[:3, 3], so3_log(R @ T[:3, :3].T)]
            if np.linalg.norm(err[:3]) < 0.008 and np.linalg.norm(err[3:]) < self.max_tilt:
                return True
            qc = np.zeros(self.chain.n_joints)
            qc[self.cols] = q
            q = ik_step(self.chain.jacobian(qc)[:, self.cols], err, self.ik_w, q, self.lo, self.hi)
        return False

    def reach_worker(self):
        """Reachability of the latest goal, in its own thread: the IK (~5-40 ms in Python) must not delay the 100 Hz
        target (it did: target ticks 60 ms apart, p99)."""
        import time as _t
        while rclpy.ok():
            req = self.reach_req
            if req is None or self.q is None or (self.reach_res is not None
                                                 and np.linalg.norm(req[0] - self.reach_res[0]) < 0.01):
                _t.sleep(0.02)
                continue
            self.reach_req = None
            p, R = req
            self.reach_res = (p, self._clamp(p, R))

    def clamp_reach(self, p, R):
        self.reach_req = (p.copy(), R.copy())
        if getattr(self, 'lockstep', False) and self.q is not None and (self.reach_res is None
                                                                       or np.linalg.norm(p - self.reach_res[0]) >= 0.01):
            self.reach_req = None   # 10/12 twin lockstep: what reach_worker does, here (same rule: a new goal 1 cm away)
            self.reach_res = (p.copy(), self._clamp(p, R))
        res = self.reach_res
        if res is not None and np.linalg.norm(p - res[0]) < 0.03:
            return p + (res[1] - res[0])
        return p

    def _clamp(self, p, R):
        """The goal, or the farthest reachable point on the way to it from the published target."""
        out = p
        if not self.reachable(p, R):
            # 5/11 night: anchored to the arm's own TCP (reachable), not to the published target (which may not be)
            anchor = self.fk(self.q)[:3, 3]
            a, b = 0.0, 1.0
            for _ in range(6):
                m = 0.5 * (a + b)
                if self.reachable(anchor + m * (p - anchor), R):
                    a = m
                else:
                    b = m
            out = anchor + a * (p - anchor)
            self.unreachable_n += 1
        return out

    def view_goal(self):
        now = self.now()
        if self.follow_simple:
            # Follow: the tracker's palm (already Kalman-filtered) brought to now with its velocity, the standoff above it, the tool
            # vertical; only the still-hand dead band on top.
            self.still_filter(self.palm_pred().copy(), now)  # the decisions (is_still, the grasp rules) as always, on the filtered palm
            # The grasp rules stay on the filtered palm; only the point to follow is the tracker's own palm, brought to now, through
            # its own dead band (deciding "still" on the slow filtered palm delayed a moving hand by 0.6 s).
            raw = self.raw_palm_now(now)
            if self.obj_off_tau > 0.0:
                raw = raw + np.r_[self.obj_off, 0.0]  # 16/11: over the object the D405 sees (its offset from the palm, low-passed)
            if self.follow_euro is not None:
                # One Euro (Casiez et al., CHI 2012) on the point to follow: smooth while slow, little lag while fast. Off by default.
                dt_e = 0.0 if self._euro_t is None else now - self._euro_t
                self._euro_t = now
                raw = self.follow_euro(raw, dt_e)[0]
            hand = self.band_point(raw, now) if self.follow_band > 0.0 else self.still_filter_second(raw, now)[0]
            # follow_z_band_m: the followed height holds within the band and moves only for a change lasting follow_z_hold_s, then
            # with follow_z_tau_s (the safety rule over a hand coming up still uses the raw palm). Off by default.
            if self.z_band > 0.0:
                hand = hand.copy()
                hand[2] = self.z_hold(hand[2], now)
            # Velocity of the point actually followed (after the band and the One Euro), low-passed ff_point_tau_s: the target
            # filter's feed-forward, exactly 0 while the band holds.
            if self._fp_prev is not None and now > self._fp_prev[0]:
                h = now - self._fp_prev[0]
                a = min(1.0, h / self.ff_point_tau) if self.ff_point_tau > 0.0 else 1.0
                self.follow_point_v = self.follow_point_v + a * ((hand - self._fp_prev[1]) / h - self.follow_point_v)
            self._fp_prev = (now, hand.copy())
            # The D405 framing kept (pure geometry of the camera on the flange): without it the D405 did not see the object.
            return self.frame_d405(hand, hand + np.array([0.0, 0.0, self.view_m]), vertical(self.R_t), now)
        if max(self.view_seen_t, self.d405_t) < now - self.view_keep:  # nothing seen for a while: it decays
            self.view_off *= np.exp(-0.01 / 1.0)
            self.z_off *= np.exp(-0.01 / 1.0)
        hand = self.palm_pred().copy()
        # 21/12/2026: view_d455_obj_m > 0: while the D405 has not seen an object for 0.5 s, the view goes over the D455's object (its xy
        # offset from the palm, at most this far). Off: in the twin 66/84 held against 64/84, but 6 hand contacts against 3
        vo = getattr(self, 'view_d455_obj', 0.0)
        b = self.obj_box
        if (vo > 0.0 and self.phase in ('CONFIRM', 'FOLLOW') and b is not None and now - b[0] <= 0.5
                and now - self.d405_t > 0.5 and not (self.gc_on and self.gc.t_commit is not None)):
            dxy = np.asarray(b[1][:2], float) - hand[:2]
            n_ = float(np.linalg.norm(dxy))
            hand[:2] += dxy * min(1.0, vo / max(n_, 1e-9))
        # In the approach the goal is where the hand is going (velocity x approach_lead_s, at most 25 cm), fading out: one
        # motion instead of going to where the hand was and back.
        k = float(np.clip((now - self.approach_t - self.approach_s) / self.approach_blend, 0.0, 1.0))
        if self.phase in ('CONFIRM', 'FOLLOW') and k < 1.0 and self.palm_v is not None and self.approach_lead > 0.0:
            lead = self.palm_v * self.approach_lead
            n = float(np.linalg.norm(lead))
            hand += (1.0 - k) * lead * min(1.0, 0.25 / max(n, 1e-9))
        if self.grip_model and self.phase in ('CONFIRM', 'FOLLOW', 'HOLD'):
            self.view_off = self.grip.offset(now, self.palm[:2])
        if self.deadband_v2:
            # The dead band on the palm alone; the view offset through its own dead band and a rate limit.
            hand = self.still_filter(hand, now)
            hand[:2] += self.view_offset_smooth(now)
        else:
            hand[:2] += self.view_off
            hand = self.still_filter(hand, now)
        p = hand + np.array([0.0, 0.0, self.view_m + self.z_off])
        return self.frame_d405(hand, p, vertical(self.R_t), now)

    def band_point(self, goal, now):
        """The follow point with a displacement dead band (follow_band_m): held while the palm stays near the held point, the palm itself
        once it leaves the band (no offset, no lag), held again where the tracker's palm stays within the band for follow_settle_s."""
        if self.band_hold is None:
            self.band_hold, self.band_moving, self.band_hist = goal.copy(), False, []
        if not self.band_moving:
            d = goal - self.band_hold
            # Out of the band, or rising towards the gripper by follow_band_rise_m.
            beyond = float(np.linalg.norm(d)) > self.follow_band or d[2] > self.follow_band_rise
            if getattr(self, 'band_frame_t', None) != self.tracked_t:  # count new tracker frames only
                self.band_frame_t = self.tracked_t
                self.band_out_n = self.band_out_n + 1 if beyond else 0
            if beyond and self.band_out_n >= getattr(self, 'follow_release_n', 1):
                self.band_moving, self.band_hist, self.band_out_n = True, [], 0
            else:
                return self.band_hold.copy()
        if self.palm_raw is not None:
            self.band_hist = [x for x in self.band_hist if now - x[0] <= self.follow_settle_s] + [(now, self.palm_raw.copy())]
            Q = np.array([x[1] for x in self.band_hist])
            if (now - self.band_hist[0][0] >= 0.9 * self.follow_settle_s
                    and float(np.max(np.linalg.norm(Q - Q.mean(0), axis=1))) < self.follow_band):
                self.band_moving, self.band_hold, self.band_hist = False, Q.mean(0), []
                return self.band_hold.copy()
        return goal

    def follow_velocity(self):
        """The palm velocity used for the prediction and the feed-forward: the W75 of the tracker, low-passed (palm_velocity_lp_s)."""
        if self.v_lp_tau > 0.0 and self.palm_v_lp is not None:
            return self.palm_v_lp
        if self.palm_v_tracker is not None:
            return self.palm_v_tracker
        return self.palm_v if self.palm_v is not None else np.zeros(3)

    def decision_velocity(self):
        """1/12 (test list 30/11 5e, the user: W75 instead of the One Euro): the palm velocity of the brain's checks. With
        decision_velocity_w75 the tracker's W75 as published (not low-passed), else the brain's One Euro filter (palm_v, as before)."""
        if getattr(self, 'decision_w75', False):
            # the tracker's W75 as validated (utils/palm_velocity.W75VelocityEstimator, /handover/hand_state palm_velocity), with no
            # further low-pass (palm_v_lp, for the follow's prediction, lags it)
            v = getattr(self, 'palm_v_tracker', None)
            if v is not None:
                return v
        return self.palm_v

    def z_hold(self, z, now):
        zr = getattr(self, 'z_ref', None)
        if zr is None or now - getattr(self, 'z_ref_t', -1e9) > 1.0 or self.phase != 'FOLLOW':
            self.z_ref, self.z_out_t = z, None
        elif abs(z - zr) > self.z_band:
            self.z_out_t = getattr(self, 'z_out_t', None) or now
            if now - self.z_out_t >= self.z_hold_s:
                h = min(1.0, (now - self.z_ref_t) / self.z_tau)
                self.z_ref = zr + h * (z - zr)
        else:
            self.z_out_t = None
        self.z_ref_t = now
        return self.z_ref

    def raw_palm_now(self, now):
        """The tracker's latest palm (its Kalman, no filter here) moved to now with the tracker's velocity, gated by the speed."""
        if self.palm_raw is None:
            return self.palm_pred().copy()
        v = self.follow_velocity()
        speed = float(np.linalg.norm(v))
        low, high = self.predict_gate
        gate = float(np.clip((speed - low) / (high - low), 0.0, 1.0)) if high > low else 1.0
        h = self.predict_s + float(np.clip(now - self.tracked_t, 0.0, self.predict_max_age))
        return self.palm_raw + v * min(1.0, self.predict_max_v / max(speed, 1e-6)) * h * gate

    def up_and_over(self, p, R, now):
        """11/12/2026 (the user, on the live twin: "it bumped the object at the start"; the can standing on the palm, its top 12 cm over
        it: the arm went from home, lower than the top, straight to the point over the hand, THROUGH the can, 31 N). Until a grasp is
        committed the gripper keeps over_radius_m from the object (its box from the D455) while it is lower than over_object_m over
        the object's top, and goes over it as it rises: one motion, up and over. Where the arm cannot get that high (a tall object
        offered high) it stays beside it, on its own side, the D405 turned to it (at most 40 deg): the view for a grasp from the side."""
        b = self.obj_box
        if self.over_object <= 0.0 or b is None or now - b[0] > 1.0 or self.phase not in ('CONFIRM', 'FOLLOW') \
                or (self.gc_on and self.gc.t_commit is not None):
            return p, R
        c, half = b[1], 0.5 * np.maximum(b[2], 0.0)
        if self.over_lead > 0.0 and self.palm_v is not None and self.hand_fresh(now):
            # 23/12/2026 (twin, two offers of the can hit at 100-300 N on the way to the standoff: the arm 9 cm over the lid went across it at
            # 25 cm/s while the giver was still lifting it at 20-27 cm/s, the lid at the fingertips 0.6 s later): over and beside where the
            # object will be in over_lead_s, never lower than where it is
            v = self.palm_v * min(1.0, 0.4 / max(float(np.linalg.norm(self.palm_v)), 1e-9))
            c = c + self.over_lead * np.array([v[0], v[1], max(float(v[2]), 0.0)])
        z_safe = float(c[2] + half[2] + self.over_object)
        # as high as the arm gets there with the tool down (grasp_rules: the point 33 cm behind the TCP within 78 cm of the shoulder)
        r = float(np.linalg.norm(p[:2]))
        z_max = 0.333 - 0.33 + np.sqrt(max(0.78 ** 2 - r ** 2, 0.0)) + 0.06
        p = p.copy()
        p[2] = max(p[2], min(z_safe, z_max, self.max_tcp_z))
        R0 = float(max(half[0], half[1])) + self.over_radius
        keep = R0 * float(np.clip((z_safe - self.p_t[2]) / 0.06, 0.0, 1.0))
        d = p[:2] - c[:2]
        n = float(np.linalg.norm(d))
        if n < keep:
            away = self.p_t[:2] - c[:2]
            if np.linalg.norm(away) < 0.03:
                away = -c[:2]
            p[:2] = c[:2] + keep * away / np.linalg.norm(away)
            if z_safe > z_max + 0.02:
                R = look_at(R, c - p, np.radians(40.0))
        return p, R

    def frame_d405(self, hand, p, R, now):
        """The TCP moved so that the D405's axis crosses the hand at its height (cam_weight; none while a grasp is fresh)."""
        grasping = self.grasp_on and self.grasp_fresh(now)
        w_goal = 0.0 if grasping else self.cam_weight
        dt = 0.0 if self.cam_w_t is None else float(np.clip(now - self.cam_w_t, 0.0, 0.1))
        self.cam_w_t = now
        self.cam_w += float(np.clip(w_goal - self.cam_w, -self.cam_w_rate * dt, self.cam_w_rate * dt))
        if self.cam is not None and self.cam_w > 0.0:
            cam, axis = R @ self.cam[0], R @ self.cam[1]
            if abs(axis[2]) > 0.3:  # where the camera axis crosses the height of the hand
                hit = p + cam + axis * ((hand[2] - p[2] - cam[2]) / axis[2])
                p[:2] += self.cam_w * (hand[:2] - hit[:2])
        return p, R

    def view_offset_smooth(self, now):
        """The view offset as the goal uses it: changes under view_band_m are not applied, larger ones are approached at most at
        view_rate_m_s (no step in the goal when the D405 re-centres or the grasp changes)."""
        dt = 0.0 if getattr(self, '_vo_t', None) is None else float(np.clip(now - self._vo_t, 0.0, 0.1))
        self._vo_t = now
        if getattr(self, '_vo', None) is None:
            self._vo = np.asarray(self.view_off, float).copy()
            self._vo_moving = False
        e = np.asarray(self.view_off, float) - self._vo
        n = float(np.linalg.norm(e))
        if n > self.view_band or (self._vo_moving and n > 0.002):  # outside the band: go there (hysteresis: until arrived)
            self._vo_moving = True
            self._vo = self._vo + e * min(1.0, self.view_rate * dt / max(n, 1e-9))
        else:
            self._vo_moving = False
        return self._vo.copy()

    def evidence_text(self, now):
        """12/11 (the user: a follow started with an empty hand): what said "object in the hand" at a start, for the log and the run report."""
        d455 = f'{now - self.d455_t:.2f} s ago' if now - self.d455_t < 9.0 else 'no'
        n405 = sum(1 for t in self.d405_hits if now - t <= 0.5)
        r = float(np.linalg.norm(self.palm[:2])) if self.palm is not None else float('nan')
        return (f'evidence: D455 object {d455}, D405 held {n405} in 0.5 s, look hits {sum(1 for t in self.look_hits if now - t <= 1.0)}, '
                f'hold score {self.hold_score:.2f}, palm {100 * r:.0f} cm from the base')

    def soft_start(self, now, p):
        """27/11 (lab 182933: the jerky moments were at each FOLLOW's start, the target accelerating at its limit from rest): over the
        first follow_soft_start_s of a FOLLOW the goal goes smoothly from where the target was to the follow's own; then as before."""
        T = getattr(self, 'follow_soft_start_s', 0.0)
        if T <= 0.0:
            return p
        if getattr(self, '_soft0', (None,))[0] != self.phase_t:
            self._soft0 = (self.phase_t, np.asarray(self.p_t, float).copy())
        x = (now - self.phase_t) / T
        if x >= 1.0:
            return p
        w = x * x * (3.0 - 2.0 * x)
        return self._soft0[1] + w * (np.asarray(p, float) - self._soft0[1])

    def q7_after(self, Rc):
        """10/12/2026: joint 7 predicted for the tool heading Rc (tool about vertical): q7 now + the yaw to turn / d(yaw)/d(q7), the
        sensitivity from the arm's own kinematics at the present joints. None without joints."""
        if self.q is None:
            return None
        yaw = lambda R: float(np.arctan2(R[1, 0], R[0, 0]))
        T0 = self.fk(self.q)
        q1 = np.array(self.q, float).copy(); q1[6] += 0.05
        delta = yaw(self.fk(q1)[:3, :3]) - yaw(T0[:3, :3])
        s_ = ((delta + np.pi) % (2 * np.pi) - np.pi) / 0.05
        s_ = s_ if abs(s_) > 0.3 else (1.0 if s_ >= 0 else -1.0)
        dy = (yaw(Rc) - yaw(T0[:3, :3]) + np.pi) % (2.0 * np.pi) - np.pi
        return float(self.q[6]) + dy / s_

    def camera_offset(self):
        """Lens offset in TCP coordinates. Preserve the manual XY option and its off switch."""
        xy = getattr(self, 'cam_xy', None)
        if xy is None:
            return None
        if getattr(self, 'camera_3d', False) and getattr(self, 'cam', None) is not None:
            return self.cam[0]
        return np.array([xy[0], xy[1], 0.0])

    def camera_away(self, R_ref, R, p):
        """Of the two symmetric headings of a grasp R at p (the Franka Hand's fingers are symmetric):
        10/12/2026, 13:20 (tazza10v, left-hand offers: the gripper came down turned ~90 deg from the grasp, joint 7 at -2.87 of +-2.90, a
        finger on the cup's rim; 10u a joint-7 reflex at 5.5 rad/s): first the heading whose joint 7 stays within grasp_q7_max_rad;
        then the shorter turn (the user: "minimal movements"), the other only if the shorter one's D405 comes within grasp_camera_min_m
        of the palm (the user: "the camera must not hit the fingers") and its camera is farther."""
        F = np.diag([-1.0, -1.0, 1.0])
        if getattr(self, 'grasp_cam_locked', False):
            if getattr(self, 'lock_remembers', False):
                # 23/12 (twin, 546 offers: with the lock coming and going before the descent 5 of 19 complete, 385 of 527 without): the locked
                # heading was not remembered, the next grasp without a lock went back to the old one, half a turn each time
                self._heading_last = (self.now(), R)
            return R   # 10/12: only this heading keeps the D405 off the hand / object (grasp node): never turned 180 deg
        sticky = getattr(self, 'heading_sticky_s', 0.0)
        last = getattr(self, '_heading_last', None)
        now_ = self.now()
        if getattr(self, 'heading_rare', False):
            # 12/12/2026 (the user: "changes of orientation must be rare: only if we find no grasp the first way, or a clearly better
            # one the other way"; twin RN: joint 7 travelling 1.9 rad per approach, 16 % with 2+ reversals, the night 1.2 rad): the
            # first way = the heading nearer the tool NOW (not the view's), kept for this grasp; the other only when the kept one
            # puts joint 7 beyond grasp_q7_max_rad (not feasible) or its D405 comes within grasp_camera_min_m of the palm while the
            # other's stays at least 4 cm farther (clearly better)
            keep = align_flip(last[1] if last is not None and now_ - last[0] < 2.0 else self.R_t, R)
            other = keep @ F
            lim_ = getattr(self, 'q7_max', 0.0)
            qk = self.q7_after(keep) if lim_ > 0.0 else None
            qo = self.q7_after(other) if lim_ > 0.0 else None
            flip = qk is not None and abs(qk) > lim_ and (qo is None or abs(qo) <= lim_)
            off = self.camera_offset()
            if not flip and off is not None and self.palm is not None and p is not None and (qo is None or abs(qo) <= lim_):
                pa = np.asarray(p, float)
                d_k = float(np.linalg.norm(pa + keep @ off - self.palm))
                d_o = float(np.linalg.norm(pa + other @ off - self.palm))
                flip = d_k < getattr(self, 'cam_min', 0.08) and d_o >= d_k + 0.04
            out = other if flip else keep
            if flip:
                self.heading_flips = getattr(self, 'heading_flips', 0) + 1
                self.get_logger().info(f'heading: the other way ({"joint 7 limit" if qk is not None and abs(qk) > lim_ else "the camera clear of the hand"})', throttle_duration_sec=1.0)
            self._heading_last = (now_, out)
            return out
        if sticky > 0.0 and last is not None and now_ - last[0] <= sticky:
            # 11/12/2026 (lockstep twin L40, the watch 'no grasp in 25 s': 69 waits 'turning to its heading' with the target at its
            # position, joint 7 travelling 11.4 rad between -1.18 and +1.57 with 10 reversals: the two symmetric headings chosen in
            # turn, frame by frame, and the wrist never arriving): the heading chosen last for this grasp is kept (the one of R's two
            # nearer it) while it keeps joint 7 within grasp_q7_max_rad; the choice below only when it would not
            keep = align_flip(last[1], R)
            lim_ = getattr(self, 'q7_max', 0.0)
            qk = self.q7_after(keep) if lim_ > 0.0 else None
            if qk is None or abs(qk) <= lim_:
                self._heading_last = (now_, keep)
                return keep
        out = self._camera_away_choice(R_ref, R, p, F)
        if sticky > 0.0:
            self._heading_last = (now_, out)
        return out

    def _camera_away_choice(self, R_ref, R, p, F):
        short = align_flip(R_ref, R)
        other = short @ F
        lim = getattr(self, 'q7_max', 0.0)
        if lim > 0.0:
            qs, qo = self.q7_after(short), self.q7_after(other)
            if qs is not None and qo is not None:
                ok_s, ok_o = abs(qs) <= lim, abs(qo) <= lim
                if ok_s != ok_o:
                    return short if ok_s else other
                if not ok_s:
                    return short if abs(qs) <= abs(qo) else other
        off = self.camera_offset()
        if off is None or self.palm is None or p is None:
            return short
        p = np.asarray(p, float)
        d_s = float(np.linalg.norm(p + short @ off - self.palm))
        if d_s >= getattr(self, 'cam_min', 0.08):
            return short
        d_o = float(np.linalg.norm(p + other @ off - self.palm))
        if lim > 0.0:
            qo = self.q7_after(other)
            if qo is not None and abs(qo) > lim:
                return short
        return other if d_o > d_s + 0.02 else short

    def early_yaw(self, now, R_view):
        """10/12/2026 (FR3, the user: "for long objects taken short from above the last joint turns the gripper at the very end; it
        could start before"): while following, before the grasp is committed and turned to, the view's orientation turned about the
        vertical towards the heading of the grasp seen now (of the two symmetric headings the nearer), low-passed (grasp_early_yaw_tau_s)
        so that a grasp switch is not a jerk: the last joint is already near the grasp's heading when the commit comes. Off: R_view."""
        if not getattr(self, 'early_yaw_on', False):
            return R_view
        g = self.grasp[1] if self.grasp_fresh(now) else None
        want = 0.0
        if g is not None:
            g = self.camera_away(R_view, g, self.grasp[0])   # 10/12: the heading with the camera away from the hand
            a = np.arctan2(g[1, 0], g[0, 0]) - np.arctan2(R_view[1, 0], R_view[0, 0])
            a = (a + np.pi) % (2 * np.pi) - np.pi
            want = float(a)
            lim = getattr(self, 'early_yaw_turns', 0)
            if lim > 0:   # 21/12 (the user: at most 2 turns): a new target heading only 25 deg from the kept one, at most lim per offer
                kept = getattr(self, '_ey_keep', None)
                if kept is None or (abs((want - kept + np.pi) % (2 * np.pi) - np.pi) > np.radians(25.0) and getattr(self, '_ey_n', 0) < lim):
                    self._ey_keep, self._ey_n = want, (getattr(self, '_ey_n', 0) + 1 if kept is not None else 1)
                want = self._ey_keep
        elif getattr(self, 'early_yaw_turns', 0) > 0 and getattr(self, '_ey_keep', None) is not None:
            want = self._ey_keep
        dt = float(np.clip(now - getattr(self, '_ey_t', now), 0.0, 0.1))
        self._ey_t = now
        cur = getattr(self, '_ey', 0.0)
        cur += (want - cur) * (1.0 - np.exp(-dt / max(self.early_yaw_tau, 1e-3)))
        self._ey = cur
        c, s_ = np.cos(cur), np.sin(cur)
        return np.array([[c, -s_, 0.0], [s_, c, 0.0], [0.0, 0.0, 1.0]]) @ R_view

    def standoff_point(self, p, R):
        """10/12 v32: the standoff pregrasp_m back along the approach, shortened (down to 4 cm) when that point is beyond the FR3's
        comfortable reach from the shoulder (v31: the can held 75-77 cm from the base, the standoff 12 cm further: never reached)."""
        d = self.pregrasp_m
        sh = np.array([0.0, 0.0, 0.333])
        rmax = float(getattr(self, 'standoff_reach_m', 0.0))
        if rmax > 0.0:
            while d > 0.04 and float(np.linalg.norm(p - d * R[:, 2] - sh)) > rmax:
                d -= 0.01
        if getattr(self, 'turn_clearance', False) and self.phase == 'FOLLOW' and self.q is not None:
            # At the nominal standoff the TCP is clear but a tilted finger can
            # already reach the rim. Project the two open finger boxes onto
            # the intended approach, using the measured wrist orientation.
            from franka_experiments.utils.grasp_rules import boxes
            center, half = boxes(0.08)[1]  # the other finger mirrors this one along y
            x, y, z = self.fk(self.q)[:3, :3].T @ R[:, 2]
            front = half[0] * abs(x) + (center[1] + half[1]) * abs(y) + half[2] * abs(z) + center[2] * z
            d += max(0.0, front - (half[2] + center[2]))
        return p - d * R[:, 2]

    def grasp_search_expired(self, now):
        """One window per confirmed offer. Never interrupt a descent, grip or lift."""
        limit = getattr(self, 'grasp_search_limit', 0.)
        start = getattr(self, 'grasp_search_start', None)
        return limit > 0. and self.phase == 'FOLLOW' and start is not None and now - start >= limit

    def follow_goal(self, now):
        p, R_view = self.view_goal()
        # In a plain follow the gripper never turns to a grasp: only the position with the standoff.
        if not self.grasp_on or self.grasp_search_expired(now):
            return p, R_view
        R_view = self.early_yaw(now, R_view)
        if getattr(self, 'follow_alone', False):   # 22/12: see handover_manager.follow_style
            return p, R_view
        if self.gc_on:  # a committed grasp: towards its heading from now on, while approaching (the orientation filter makes it one smooth turn)
            c = self.gc.current(now, self.palm_raw if self.palm_raw is not None else self.palm)
            # The wrist turns only to a grasp kept for grasp_turn_stable_s with the hand slower than grasp_turn_speed; otherwise it
            # keeps its heading.
            pv = self.decision_velocity()   # 1/12: W75 with decision_velocity_w75
            slow = pv is None or float(np.linalg.norm(pv)) < self.turn_speed
            rl = getattr(self, 'grasp_relook_s', 0.0)
            if (rl > 0.0 and c is not None and self.phase == 'FOLLOW' and self.gc.t_commit is not None and now - self.gc.t_commit > rl
                    and (self.grasp is None or now - self.grasp[2] > rl)):
                # 22/12/2026 (twin, the user's offers: 5 of 10 'no grasp in 15 s'): the committed grasp without a new one for grasp_relook_s: the
                # arm at its standoff no longer sees the object, so none can come: the commit dropped, back over the hand to look again
                self.get_logger().info(f'grasp: no new one for {rl:.1f} s: back over the hand to look again')
                self.gc.reset()
                self.grasp = c = None
            if getattr(self, 'standoff_goal', False) and c is not None and self.gc.t_commit is not None:
                # 10/12 v31: the committed grasp (moved with the palm, no jumps between candidates: v30's standoff jumped with each new
                # grasp, 701 waits 'turning', 24 % no grasp) -> its standoff pose is the follow's goal
                Rv = c[1] if getattr(self, 'grasp_cam_locked', False) else self.camera_away(R_view, c[1], c[0])
                return self.standoff_point(c[0], Rv), Rv
            if c is not None and self.gc.t_commit is not None and now - self.gc.t_commit >= self.turn_stable and slow:
                # 27/11 (lab 165126: the wrist turned -130 deg before the descent, +50 was the same grasp): of the two symmetric
                # headings the one nearer the follow's own (R_view), not the present one (the turn crept after the grasps' headings)
                return p, self.camera_away(R_view, c[1], c[0])   # 10/12: align_flip, the camera away from the hand
            # At the outer reach limit the D405 can see the object but not the
            # hand beside it. Move the viewpoint towards the base once, before
            # a grasp is available. The normal approach limits still apply.
            if (getattr(self, 'grasp_view_back', 0.) > 0. and self.phase == 'FOLLOW'
                    and self.gc.t_commit is None and self.palm is not None and self.hand_fresh(now)
                    and (self.grasp is None or self.grasp[2] < self.phase_t)):
                wait = now - self.phase_t - self.search_quiet_s
                radius = float(np.linalg.norm(self.palm[:2]))
                if wait > 0. and radius > 0.:
                    back = min(self.grasp_view_back, self.view_rate * wait)
                    p = p.copy()
                    p[:2] -= back * self.palm[:2] / radius
                    R_view = look_at(R_view, np.r_[back * self.palm[:2] / radius, -self.view_m], np.radians(20.))
            return p, R_view
        if self.grasp_fresh(now):
            R = self.grasp[1]
            if getattr(self, 'standoff_goal', False):
                # 10/12/2026 18:25 (the bench's executor: the gripper at the standoff, pregrasp_m back along the grasp's approach, then
                # straight in; the twin followed the palm with the view offset and came down off the axis: 14-18 % hand contacts vs the
                # bench's 3 %, the can's rim): with a fresh grasp the follow's goal IS the standoff pose, oriented as the grasp
                Rv = R if getattr(self, 'grasp_cam_locked', False) else self.camera_away(R_view, R, self.grasp[0])
                return self.standoff_point(self.grasp[0], Rv), Rv
            # heading of the claws only near the pregrasp (the wrist turns once, at the end, not while following)
            if np.linalg.norm(p - self.p_t) > self.align_m:
                return p, R_view
            Rv = R  # the grasp map's approach, up to 30 deg from the vertical
            flip = Rv @ np.diag([-1.0, -1.0, 1.0])  # the claws are symmetric: the heading nearer the follow's own (27/11, as above)
            if np.trace(R_view.T @ flip) > np.trace(R_view.T @ Rv):
                Rv = flip
            return p, Rv
        return p, R_view

    def with_rise_and_look(self, p, R):
        """Rise a little and look at the hand while far from the goal (one motion, fading out near it)."""
        far = float(np.clip((np.linalg.norm(p - self.p_t) - 0.08) / 0.25, 0.0, 1.0))
        far = self.far = self.far + 0.02 * (far - self.far) if far < self.far else self.far + 0.05 * (far - self.far)  # no rocking on noise
        p = p + np.array([0.0, 0.0, self.rise_m * far])
        if far > 0.0 and self.palm is not None:
            R_look = look_at(R, self.palm - self.p_t, self.look_tilt)
            R = Slerp([0.0, 1.0], Rotation.from_matrix([R, R_look]))(far).as_matrix()
        return p, R

    def shake_goal(self, now, home_p, home_R):
        """The head shake (SHAKE): +shake_deg, -shake_deg, back; about home, the stop pose or (22/11) the pose of the follow / give it
        interrupted, then that phase again. 22/11 (171304 replay at 243 s: "say no" in OFFER went SHAKE -> HOME at once, no turn): the
        give's own goal ran first and took the arm home; now goal() runs this before anything else."""
        base = getattr(self, 'shake_base', None)   # 19/11: from STOP, about the stop pose (then STOP again)
        bp, bR = base if base is not None else (home_p, home_R)
        bR = home_R   # 24/11 evening (the user: "always +- from the home position"): about the home orientation (the gripper straight), where the arm is
        # Head shake through 0 between +deg and -deg (a 180 deg step is ambiguous and the IK jumped).
        seq = [self.shake_deg, 0.0, -self.shake_deg, 0.0]
        yaw = np.radians(seq[min(self.shake_step, len(seq) - 1)])
        R = bR @ Rotation.from_euler('z', yaw).as_matrix()
        # A shake step ends when the ARM's wrist is within 15 deg of it (or after 3 s), not the target.
        R_arm = self.fk(self.q)[:3, :3] if self.q is not None else self.R_t
        step_t = getattr(self, 'shake_step_t', None)
        if step_t is None or getattr(self, 'shake_step_k', -1) != self.shake_step:
            self.shake_step_t, self.shake_step_k, step_t = now, self.shake_step, now
        # 24/11 evening: the next step from 20 deg away (15 before): one fluid motion, the whole no within 3 s
        if Rotation.from_matrix(R_arm.T @ R).magnitude() < np.radians(20.0) or now - step_t > 1.5:  # turn back before stopping
            self.shake_step += 1
            if self.shake_step >= len(seq):
                resume = getattr(self, 'shake_resume', None)
                b = self.belief(now) if hasattr(self, 'belief') else None
                taken = (resume in ('OFFER', 'PRESENT') and b is not None and b[2] == 0
                         and getattr(self, 'bel_out_t', -1e9) >= getattr(self, 'give_start_t', -1e9) - 1.0)
                if taken:   # 22/11 (171304 at 251-260 s): the object was taken during the give (or the shake): released, not given again
                    self.shake_base, self.shake_resume = None, None
                    self.give_goal_p, self.give_peak = bp.copy(), getattr(self, 'give_peak', 0.0)
                    self.give_failed_t = -1e9
                    self.set_phase('RELEASED', 'taken (the gripper empty, the D455 sees the object in the hand)')
                elif resume is not None:   # 22/11: a shake asked while following or giving: that phase again, from where it was
                    self.shake_base, self.shake_resume = None, None
                    self.set_phase(resume, 'shake done')
                elif base is not None:
                    self.frozen, self.shake_base = (bp.copy(), bR.copy()), None
                    self.set_phase('STOP', 'shake done')
                else:
                    self.set_phase('HOME')
        return bp, R

    def goal(self, now):
        """10/12/2026: _goal, and with the Franka Hand a touch (external force over hand_descend_force_n) outside the descent / grip /
        give stops the arm there and backs it up 2 cm (the FR3's collision behaviour; the twin: 300 N on the person's fingers in
        CONFIRM, the KUKA's contacts in the lab at most 12 N): for hand_touch_hold_s, then the phase goes on."""
        if getattr(self, 'gripper_active', False) and hasattr(self, 'touching') and self.q is not None \
                and self.phase in ('CONFIRM', 'FOLLOW', 'RETURN', 'HOME', 'OFFER', 'INSPECT', 'GESTURE') + (('LIFT',) if getattr(self, 'touch_in_lift', True) else ()):
            if self.touching(now) and now - getattr(self, '_touch_t', -1e9) > 0.3:
                T = self.fk(self.q)
                # 10/12/2026 (twin 12:23, the robot pressed on the person's body and hand 300-570 N in CONFIRM / RETURN, backing up
                # 2 cm UP into the same contact each time): back up 3 cm ALONG the external force (away from what it touches), +1 cm up
                f = np.asarray(self.f_ext, float)
                u = f / max(float(np.linalg.norm(f)), 1e-6)
                self._touch_t, self._touch_goal = now, (T[:3, 3] + 0.03 * u + np.array([0.0, 0.0, 0.01]), T[:3, :3].copy())
                self.get_logger().info(f'touch in {self.phase}: {float(np.linalg.norm(f)):.1f} N: stop and back off 3 cm along it')
            if now - getattr(self, '_touch_t', -1e9) < 0.6:
                self.abort_pose = None
                return self._touch_goal
        goal = self._goal(now)
        abort = getattr(self, 'abort_pose', None)
        if abort is not None:
            start, pose = abort
            if self.phase not in ('FOLLOW', 'RETURN') or not 0 <= now - start < 1.5 or self.hand_closed_cmd:
                self.abort_pose = None
            elif self.phase == 'RETURN' and self.q is not None:
                # After an unconfirmed close, clear the palm before moving home.
                # This remains a failed trial. Never enter LIFT or change its score.
                p, R = pose[:3, 3].copy(), pose[:3, :3].copy()
                if self.gripper_open(now) is not True:
                    return p, R
                p[2] += self.hand_abort_rise
                if self.fk(self.q)[2, 3] < p[2] - 0.005:
                    return p, R
                self.abort_pose = None
        return goal

    def _goal(self, now):
        home_p, home_R = self.home
        if self.phase == 'SHAKE':
            return self.shake_goal(now, home_p, home_R)
        if self.phase == 'GESTURE':   # 24/11: the open hand moves the gripper in its plane (follow/gesture.py)
            return self.gesture_goal(now)
        if self.phase == 'INSPECT':   # 27/11: over the pointed spot (follow/inspect.py)
            return self.inspect_goal(now)
        if not self.enabled and self.phase != 'SHAKE':  # stopped by a command: the pose of the stop, or home (a shake asked
            # by voice, 11/11, runs while waiting at home)
            if self.phase == 'STOP' and self.frozen is None:
                # A stop can arrive before on_js initializes the first measured pose.
                self.frozen = (self.p_t.copy(), self.R_t.copy())
            if self.frozen is not None:
                return self.frozen
            if self.phase not in ('HOME', 'RETURN'):
                self.set_phase('RETURN', 'disabled')
            if self.phase == 'RETURN' and np.linalg.norm(self.p_t - home_p) < 0.01:
                self.set_phase('HOME')
            return home_p, home_R
        # After a give given up: fingers closed in >= 90 % of at least late_fire_frames over the last second, at home, within
        # late_fire_s of the GRIP = the gripper fired late on the object: start a new verdict.
        if (not getattr(self, 'gripper_active', False) and self.give_after_grasp and not self.give_on
                and self.phase == 'HOME' and now - self.give_failed_t <= self.late_fire_s
                and now - getattr(self, 'grip_t', -1e9) <= self.late_fire_s):
            fh = [f for t, f in getattr(self, 'fing_hist', []) if now - t <= 1.0]
            # Closed fingers are no proof of an object: only a NEW verdict from now, never for a grasp already called missed.
            missed = getattr(self, 'last_result', None) in (('missed', getattr(self, 'grip_t', None)), ('lost', getattr(self, 'grip_t', None)))
            if len(fh) >= self.nf(self.late_fire_n) and sum(fh) <= 0.1 * len(fh) and not missed:
                self.get_logger().info('the gripper closed after the grasp (fired late): checking the gripper again')
                self.give_on, self.holding, self.last_fired, self.give_verified, self.grasp_on = True, True, True, False, False
                self.give_failed_t, self.give_check_t0 = -1e9, None
                self.grip_t, self.result_said = now, None   # the verdict window from the late firing
        if self.give_on:
            # An open, armed gripper holds nothing: back to the task, but only with 'open' in >= 90 % of at least
            # give_open_frames over give_open_s, and never within give_command_s of a spoken give.
            fh = [f for t, f in getattr(self, 'fing_hist', []) if now - t <= self.give_open_s]
            open_now = (len(fh) >= self.nf(self.give_open_n) and sum(fh) >= 0.9 * len(fh) and now - self.give_cmd_t > self.give_cmd_s)
            # The give is given up only when the D405 sees the gripper open (it decides, D455 not needed). A passive gripper
            # closed on an object stays partly open and reads 'armed': within verdict_wait_s of the grasp, and for good once
            # the verdict says 'held', the finger reading does not cancel the give.
            g_t = getattr(self, 'grip_t', None)
            pending = g_t is not None and now - g_t < self.verdict_wait and getattr(self, 'result_said', None) != g_t
            held_v = g_t is not None and getattr(self, 'last_result', None) == ('held', g_t)
            if self.phase in ('HOME', 'OFFER', 'PRESENT') and open_now and not pending and not held_v:
                self.give_open_t = getattr(self, 'give_open_t', None) or now
                self.get_logger().warn('the gripper is open: nothing to give, back to ' + self.base_task)
                self.give_failed_t = now  # 16/11: see the late firing below
                self.give_on, self.holding, self.last_fired, self.give_open_t = False, False, False, None
                self.grasp_on, self.give_verified, self.give_check_t0 = self.base_task == 'grasp', False, None
                if self.phase in ('OFFER', 'PRESENT'):
                    self.set_phase('RETURN', 'gripper open')
                return home_p, home_R
            else:
                self.give_open_t = None
            return self.give_goal(now)
        d405_n = sum(1 for t in self.d405_hits if now - t <= 1.5)
        self.d405_hits = [t for t in self.d405_hits if now - t <= 3.0]
        confirmed = self.evidence >= self.ev_confirm or d405_n >= self.d405_confirm_n
        if self.phase == 'HOME':
            if not self.arm_home_real(home_p, home_R) and now - self.phase_t < 8.0:   # 10/12: no new look before the real arm is home (8 s at most)
                return home_p, home_R
            if now - self.done_t <= self.cooldown_s:  # the object now in the gripper is in the D405's view: no new cycle at once
                return home_p, home_R
            if now - self.gone_t <= self.hold_cool and sum(1 for t in self.hold_hits if now - t <= 0.5) < 6:
                return home_p, home_R  # the object just left on the table, next to the hand: no new start on a flicker
            # With the grasp cycle on a gripper seen fired stays home, whatever the task (the latch is independent of it).
            if getattr(self, 'await_cmd', False):   # 18/11: re-armed after a grasp: a new command first (follow / grasp / give)
                self.get_logger().info('Franka Hand ready: waiting for a new command', throttle_duration_sec=10.0)
                return home_p, home_R
            # The gripper's state (armed once seen armed for 0.5 s, until it fires or is seen closed) decides, as for the voice.
            if self.present and ((self.grasp_on and self.gripper_state(now) != 'armed') or self.rearm_wait):  # 17/11: armed SURE, not only 'not seen closed'  # 143051 twin at 92 s: 15 frames read 'armed' (hand + tape under the D405), a momentary True must not open it
                self.get_logger().info('Franka Hand not ready: the arm stays home', throttle_duration_sec=3.0)
                # An object held out to a closed gripper is said; an empty hand gets nothing (it may wait for a give).
                if self.offered(now) and confirmed:
                    self.say_rearm()
                return home_p, home_R
            if (not (getattr(self, 'follow_holding', False) and self.holding)   # 24/11: an empty hand is the point of that follow
                    and (now - self.d455_veto_t <= self.false_alarm_hold or (self.d455_veto_t > -1e8 and self.d405_says_empty(now)))):
                self.why_home(now, 'empty')
                return home_p, home_R  # 16/11: see false_alarm_hold in params.py
            if getattr(self, 'follow_holding', False) and self.holding and self.present and self.offered(now):
                self.set_phase('FOLLOW', 'following the hand, the object in the gripper')
            elif self.present and self.start_ok(now) and self.offered(now):
                self.set_phase('CONFIRM', 'hand held out with an object; ' + self.evidence_text(now))
            else:
                if self.evidence > 0.5 and now - getattr(self, '_stay_t', -1e9) > 0.5:   # 11/12: an object seen and the arm stays: which condition
                    self._stay_t = now
                    ob = getattr(self, 'obs_play', None)
                    self.get_logger().info(f'STAYS HOME: present {self.present}, start_ok {self.start_ok(now)}, offered {self.offered(now)} (observer: '
                                           f'{ob[2] if ob else None}), D455 run {self.d455_run(now)}, last reach out {now - self.reach_out_t:.1f} s ago, '
                                           f'vetoed {self.vetoed()}, retry ok {self.look_retry_ok(now)}')
                # 20/11 (171304 at 246 s, the user: "it sees my hand"): a hand seen but past the reach is 'far', not 'no hand'
                self.why_home(now, ('far' if self.hand_fresh(now) else 'no hand') if not self.present else 'not out' if not self.offered(now) else 'no object')
            # Only a hand that STOPS out of reach is an offer out of reach: in the band, slower than 0.10 m/s, for shake_still_s.
            band = (self.shake_deg > 0.0 and self.hand_fresh(now) and self.max_dist < np.linalg.norm(self.palm[:2]) <= self.max_dist + self.shake_band
                    and self.palm_v is not None and float(np.linalg.norm(self.palm_v)) < 0.10)
            self.shake_band_t = (getattr(self, 'shake_band_t', None) or now) if band else None
            if self.present and self.start_ok(now) and self.offered(now):
                pass
            elif (band and now - self.shake_band_t >= self.shake_still_s and self.start_ok(now)
                  and now - self.reach_out_t <= 3.0  # an offer gesture (hand moving towards the robot), not a hand at rest
                  and now - self.shake_t > 6.0 and now - self.cmd_t > 3.0):
                self.shake_step, self.shake_t, self.shake_resume, self.shake_base = 0, now, None, None
                self.set_phase('SHAKE', 'offer out of reach')
            return home_p, home_R
        if self.phase in ('CONFIRM', 'FOLLOW') and not self.present:
            self.hold_goal = (self.p_t.copy(), self.R_t.copy())
            self.set_phase('HOLD', 'hand taken back')
        fh = getattr(self, 'follow_holding', False) and self.holding   # 24/11: following with the object in the gripper (see HOME)
        if self.phase == 'HOLD':
            if not fh and self.object_state(now)[1]:
                self.gone_t = now
                self.remember_left(now)
                # 20/11 (the user's note, 162429 at 118.9 s: "I put the object on the table: say the object is not in the hand, not 'lost'")
                self.set_phase('RETURN', 'object gone, the hand still there' if self.hand_fresh(now) else 'object gone')
                return home_p, home_R
            if fh and self.present:
                self.set_phase('FOLLOW', 'hand back')
            elif self.present and self.evidence > 0.05 and not self.vetoed():
                self.set_phase('FOLLOW' if confirmed or self.evidence > 0.3 else 'CONFIRM', 'hand back')
            elif now - self.phase_t >= self.hold_s:
                self.set_phase('RETURN', 'hand gone')
            return self.hold_goal
        # The hand counts as drawn back after offer_lost_s, not for one dropped frame.
        if self.phase in ('CONFIRM', 'FOLLOW') and not self.offered(now):  # 12/11: the hand drawn back (or never held out): no following
            self.not_offered_t = getattr(self, 'not_offered_t', None) or now
            if now - self.not_offered_t >= self.offer_lost_s:
                self.not_offered_t = None
                far = self.palm is not None and float(np.linalg.norm(self.palm[:2])) > self.max_dist
                self.set_phase('RETURN', 'hand out of reach' if far else 'hand not held out')   # 21/11: out of reach is said as such
                return home_p, home_R
        else:
            self.not_offered_t = None
        if self.phase == 'CONFIRM':
            if self.d405_says_empty(now):
                self.d455_veto_t, self.evidence = now, 0.0
                self.set_phase('RETURN', 'false alarm: the D405 sees the hand empty')
                return home_p, home_R
            if self.look_start:  # a look started by the D455 alone: confirmed only by the D405 or by d455_object
                confirmed = self.d455_held(now) or d405_n >= self.d405_confirm_n
            if self.follow_needs_d405:
                # Only the D405 turns a look into a FOLLOW (D455-only starts followed empty hands).
                confirmed = d405_n >= self.d405_confirm_n
            # replay_d455_confirm (bag replays only): the recorded D405 looked elsewhere, so with the D405 gated the D455's
            # look_consecutive frames confirm instead (said in the reason). Live the D405 always confirms.
            if (not confirmed and self.replay_d455_confirm and now - getattr(self, 'd405_gated_t', -1e9) <= 0.5
                    and self.d455_run(now) >= max(1, getattr(self, 'look_consecutive', 3))):
                self.set_phase('FOLLOW', 'object confirmed (replay: by the D455, the D405 showed another arm pose)')
            elif confirmed:
                self.grasp_search_start = now
                self.set_phase('FOLLOW', 'object confirmed')
            elapsed, waiting = self.phase == 'CONFIRM' and now - self.phase_t >= self.confirm_timeout, False
            if elapsed:
                # With the D455 still seeing the object the arm waits in CONFIRM up to confirm_extend_s more for the D405, instead of
                # going home and coming back.
                if (now - self.phase_t < self.confirm_timeout + self.confirm_extend
                        and self.d455_run(now) >= max(1, getattr(self, 'look_consecutive', 3))):
                    if getattr(self, 'confirm_extend_frac', 0.0) <= 0.0:
                        self.confirm_hold = getattr(self, 'confirm_hold', None) or (self.p_t.copy(), self.R_t.copy())
                        return self.confirm_hold
                    waiting = True
            if elapsed and not waiting:
                self.confirm_hold = None
                # No D405 "held" in the whole look is a veto too: a new look only after look_retry_s (or the hand held out again)
                # and new evidence.
                self.d455_veto_t, self.evidence = now, 0.0
                self.set_phase('RETURN', 'false alarm: no object')
                return home_p, home_R
            self.confirm_hold = None
            p, R = self.follow_goal(now)
            frac = self.look_fraction if self.look_start else self.confirm_fraction
            # A far hand (out of the D405 image) with a strong D455 (>= confirm_far_hits in 1 s): the look goes on to
            # confirm_far_fraction; FOLLOW still only on the D405's "held".
            if (not self.palm_in_d405() and sum(1 for t in self.look_hits if now - t <= 1.0) >= self.confirm_far_hits):
                frac = max(frac, self.confirm_far_fraction)
            if waiting:
                # 23/12 (twin, ball on the left palm: 5.5 s still at 30 % of the way, the D455 sure of the object, the D405 too far to
                # call it; then home): in the extra wait the arm goes nearer, 50 % of the way per second, up to confirm_extend_fraction
                frac = max(frac, min(self.confirm_extend_frac, frac + 0.5 * (now - self.phase_t - self.confirm_timeout)))
            a = frac * float(np.clip((now - self.phase_t) / 0.8, 0.0, 1.0))
            p = home_p + a * (p - home_p) if self.phase == 'CONFIRM' else p
            if self.phase == 'CONFIRM' and getattr(self, 'confirm_above', 0.0) > 0.0 and self.palm is not None:
                p = p.copy(); p[2] = max(p[2], float(self.palm[2]) + self.confirm_above)   # 9/12: over the hand
            p, R = self.with_rise_and_look(p, R)
            if self.phase == 'CONFIRM' and getattr(self, 'confirm_look', 0.0) > 0.0 and self.palm is not None:
                R = look_at(R, self.palm - p, self.confirm_look)   # 8/12: the D405 on the palm for the whole look
            return p, R
        if self.phase == 'FOLLOW' and fh:
            # 24/11: the person's hand is empty by design here: no 'false alarm' / 'object gone' exits, no grasp; the plain follow goal
            p, R = self.follow_goal(now) if self.follow_simple else self.with_rise_and_look(*self.follow_goal(now))
            return self.soft_start(now, p), R
        if self.phase == 'FOLLOW':
            if (now - self.phase_t <= self.d405_veto_follow_s and self.d405_held_raw_t < getattr(self, 'approach_t', -1e9)
                    and self.d405_says_empty(now)):
                self.d455_veto_t, self.evidence = now, 0.0
                self.set_phase('RETURN', 'false alarm: the D405 sees the hand empty')
                return home_p, home_R
            # 12/12/2026 (the user: "it must always go down and, if it does not take it, try again"; twin RN: 2 second descents in 88
            # hand-overs: after a miss the D405, right over the hand, lost the object for a moment and 'object gone' sent the arm home):
            # for grasp_retry_grace_s after a retry the object is not called gone (the arm rises, the D405 sees it again). The KUKA's
            # retry (grasp_verdict 'retry') is the same; its D405 kept the object in view
            if self.object_state(now)[1] and now - getattr(self, 'retry_t', -1e9) > getattr(self, 'retry_grace', 0.0):
                self.gone_t = now
                self.remember_left(now)
                # 20/11 (the user's note, 162429 at 118.9 s: "I put the object on the table: say the object is not in the hand, not 'lost'")
                self.set_phase('RETURN', 'object gone, the hand still there' if self.hand_fresh(now) else 'object gone')
                return home_p, home_R
            p, R = self.follow_goal(now) if self.follow_simple else self.with_rise_and_look(*self.follow_goal(now))
            p = self.soft_start(now, p)
            # The wait is for a hand that may be putting the object down, not for one the D405 sees surely holding it.
            sure = self.hold_score >= self.low_sure_score and now - self.native_h_t <= self.low_sure_s
            if sure and self.low_hold:
                self.low_hold = False
            if self.low_z > -1.0 and not sure and self.palm_raw is not None and now - self.tracked_t <= 0.3:
                z = float(self.palm_raw[2])
                if not self.low_hold and z < self.low_z:
                    self.low_hold, self.low_goal = True, (self.p_t.copy(), self.R_t.copy())
                    self.get_logger().info(f'hand down at the table ({100 * z:.0f} cm): the arm waits')
                elif self.low_hold and z > self.low_z + self.low_hyst:
                    self.low_hold = False
            if self.low_hold:
                return self.low_goal
            if self.grasp_on:
                self.search_talk(now)   # 20/11: what the robot is doing over the object, said to the operator
            if self.grasp_on and not self.grasp_search_expired(now) and self.ready_to_descend(now, p):
                low = self.reoffer_needed(now)   # 9/12: one new offer under reoffer_below (off by default)
                if low is not None:
                    self.ask_reoffer(now, low)
                    return home_p, home_R
                self.start_descend(R)
            return p, R
        if self.phase in ('DESCEND', 'PUSH', 'GRIP'):
            return self.grasp_goal(now)
        if self.phase == 'LIFT':
            if not getattr(self, 'gripper_active', False) and not self.last_fired and self.gripper_open(now) is False:
                self.last_fired = True
                self.get_logger().info('fired during the lift')
            if np.linalg.norm(self.p_t - self.lift_goal[0]) < 0.01:
                after = self.after_lift(now)   # 20/11: with the gripper state from the cameras, the verdict decides what comes next
                if after == 'wait':
                    return self.lift_goal
                if after == 'retry':
                    return self.lift_goal
                self.done_t = now
                self.set_phase('RETURN', 'grasp done' if after in (None, 'held') else 'grasp missed: ' + after)
            return self.lift_goal
        if self.phase == 'RETURN' and hasattr(self, 'flight_give') and self.flight_give(now):   # 10/12: an empty hand held out while returning with the object
            return self.p_t.copy(), home_R
        if self.phase == 'RETURN':
            # After "object gone" only evidence that came after it counts, and none in the first restart_after_gone_s.
            restart = (sum(1 for t in self.hold_hits if now - t <= 0.5 and t > self.gone_t) >= 6 if now - self.hold_t <= 1.0
                       else now - self.gone_t > self.hold_cool)
            # 7/11 night: after an "object gone" the same evidence as a start (n7, 181532 at 202 s: back to the hand next to the object just left, 13 cm)
            if not self.legacy_start:
                restart = restart and self.start_ok(now)
            settled = now - self.gone_t >= self.restart_after_gone and self.offered(now)
            # With the grasp on, only a gripper known armed restarts (the HOME re-arm latch applies here too).
            armed_ok = (not self.rearm_wait and not getattr(self, 'await_cmd', False)
                        and (not self.grasp_on or self.gripper_state(now) == 'armed'))
            # 10/12/2026 (FR3, the user: "after each grasp back home, not starting again from where it was"): return_restart false =
            # no new look from RETURN; the arm reaches home first, the next look starts from HOME
            if (getattr(self, 'return_restart', True) and self.present and now - self.done_t > self.cooldown_s and settled and not self.vetoed() and armed_ok
                    and ((self.d455_held(now) and self.d455_t > self.gone_t) or (now - self.last_object_t <= 0.3 and restart))):
                self.set_phase('CONFIRM', 'object again; ' + self.evidence_text(now))
            elif np.linalg.norm(self.p_t - home_p) < 0.01 and (self.arm_home_real(home_p, home_R) or now - self.phase_t > 8.0):   # 8 s: never stuck
                self.set_phase('HOME')
            return home_p, home_R
        return home_p, home_R

    def arm_home_real(self, home_p, home_R):
        """10/12/2026 (FR3 twin, tazza10u: HOME entered with the real TCP 12-25 cm and up to 67 deg from home, a new look 0.7 s later
        at 8 cm / 36 deg; the user: "it did not go back to the initial pose"): the MEASURED TCP (fk of the joints) within home_real_m
        and home_real_deg of home, not only the target. home_real_m 0 = off (the target only, as before)"""
        tol = getattr(self, 'home_real_m', 0.0)
        if tol <= 0.0 or self.q is None:
            return True
        T = self.fk(self.q)
        ang = np.degrees(Rotation.from_matrix(home_R.T @ T[:3, :3]).magnitude())
        return float(np.linalg.norm(T[:3, 3] - home_p)) <= tol and ang <= getattr(self, 'home_real_deg', 180.0)
