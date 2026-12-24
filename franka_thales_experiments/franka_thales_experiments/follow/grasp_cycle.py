"""The grasp at the end of the following (descend, push, grip, lift) and the robot-to-human give (offer, present, release).

Part of the handover_manager node: GraspCycleMixin is a base class of HandoverManager (nodes/handover_manager.py) and uses its state.
"""
import numpy as np
from scipy.spatial.transform import Rotation, Slerp
from std_msgs.msg import Bool, String
from franka_thales_experiments.utils.grasp_commit import d405_pad, align_flip, grip_yield
from franka_thales_experiments.follow.common import JOINTS, stamp


def _time_ns(t):
    return t.sec * 1_000_000_000 + t.nanosec


def _dls_force(J, dtau, lam=0.05):
    """Tool wrench from a joint torque change, damped least squares (J J^T + lam^2 I)^-1 J dtau: the plain pinv(J^T) exploded at the
    stretched elbow (19/11 review: 'peak force read' 941257 N in PRESENT)."""
    return np.linalg.solve(J @ J.T + lam * lam * np.eye(J.shape[0]), J @ dtau)


def _still_approaching(d, tcp, now):
    """Check measured travel along the approach every 80 ms, independent of the target."""
    if 'arrival_sample' not in d:
        return False
    t, prev = d['arrival_sample']
    dt = now - t
    if dt < 0.08:
        return dt >= 0 and d.get('arriving', False)
    d['arrival_sample'] = (now, tcp.copy())
    return dt <= 0.16 and (tcp - prev) @ d['axis'] > 0.02 * dt


def lift_dir(self, d):
    """22/12/2026 (twin, lab offers QA: 7 of 22 trials held the object but touched the hand, mostly the thumb against the closed
    gripper's body on the way up): the unit direction of the lift. lift_back_frac of it back along the approach (out the way the
    gripper came in), lift_palm_frac away from the giver's palm in the horizontal plane (only with the palm at least lift_palm_min_m
    to the side), the rest straight up; never downwards
    (z at least lift_min_up). Both 0 = straight up, as before."""
    up = np.array([0.0, 0.0, 1.0])
    a, b = float(getattr(self, 'lift_back', 0.0)), float(getattr(self, 'lift_palm', 0.0))
    if a <= 0.0 and b <= 0.0:
        return up
    away = np.zeros(3)
    palm = d.get('palm')
    if b > 0.0 and palm is not None:
        h = np.asarray(self.p_t, float) - np.asarray(palm, float)
        h[2] = 0.0
        n = float(np.linalg.norm(h))
        away = h / n if n > 1e-3 else away
        if n < float(getattr(self, 'lift_palm_min', 0.0)):   # an object on the palm: nothing beside the gripper to get away from
            b, away = 0.0, np.zeros(3)
    v = max(0.0, 1.0 - a - b) * up + a * (-np.asarray(d['axis'], float)) + b * away
    n = float(np.linalg.norm(v))
    if n < 1e-6:
        return up
    v = v / n
    zmin = float(getattr(self, 'lift_min_up', 0.5))
    if v[2] < zmin:   # keep at least this much of the lift upwards: never drag the object along or into the hand
        hz = v - v[2] * up
        hn = float(np.linalg.norm(hz))
        v = (hz / hn * np.sqrt(max(0.0, 1.0 - zmin ** 2)) if hn > 1e-6 else 0.0 * hz) + zmin * up
    return v / float(np.linalg.norm(v))


def sure_enough(self, scores, now):
    """22/12 night (twin, 44 lab trials: 41 of the 44 first descents took the object, 0 of the 5 later ones within the 7 s; grasps not from
    the rules under 0.6: 3 of 6, over it 19 of 21): everything ready for the descent, but the median score of the last 0.5 s (scores)
    under descend_sure_score -> wait for a better grasp, at most descend_sure_s, then go anyway. 0 = off."""
    need = getattr(self, 'descend_sure_score', 0.0)
    if need <= 0.0 or (len(scores) and float(np.median(scores)) >= need):
        self.sure_since = None
        return True
    since = getattr(self, 'sure_since', None)
    if since is None or now - since[1] > 1.0:   # a new wait (the last one ended, or the hand moved on since)
        since = (now, now)
    self.sure_since = (since[0], now)
    if now - since[0] < self.descend_sure_s:
        return False
    self.get_logger().info(f'grasp: no better score in {self.descend_sure_s:.1f} s, going down anyway', throttle_duration_sec=2.0)
    return True


def lateral_error(e, y, width, tol, most, opening=0.08):
    """hand_lateral_room_m: the TCP's sideways error e without what the open fingers forgive along their closing axis y: beside an object of this
    width each one keeps (opening - width) / 2, less 7 mm, at most `most` in all (23/12, twin, 88 lab offers: 7 descents on the cards and the
    stand given up for 0.8-1.3 cm, with 3 cm of room a side; none of them ever completed). Nothing for a wide object, nor across the pads."""
    if most <= tol or not width:
        return e
    y = np.asarray(y, float)
    along = float(e @ y)
    room = float(np.clip(0.5 * (opening - width) - 0.007, tol, most)) - tol
    return e - np.sign(along) * min(abs(along), room) * y


class GraspCycleMixin:

    def grasp_fresh(self, now):
        if self.grasp is None:
            return False
        age = now - self.grasp[2]
        if getattr(self, 'grasp_source_votes', False):
            if age < 0 or now > self.gc.valid_until or (self.gc_on and self.gc.t != self.grasp[2]):
                return False
        if age <= self.grasp_max_age:
            return True
        return (age <= self.grasp_still_age and self.grasp_palm is not None and self.palm_raw is not None and now - self.tracked_t <= 0.3
                and float(np.linalg.norm(self.palm_raw - self.grasp_palm)) <= self.grasp_still_m and self.hold_score >= self.descend_min_score)

    def on_grasp(self, msg):
        # 9/12: the published scores of the last 2 s, for the new-offer rule (reoffer_needed)
        now = t_g = self.now()
        votes = getattr(self, 'grasp_source_votes', False)
        moved = False
        if votes:
            # One depth image can be published repeatedly with a newer header and
            # deadline. Even the first publication may already be reprojected.
            src, frame = _time_ns(msg.source_stamp), _time_ns(msg.header.stamp)
            last = getattr(self, '_grasp_source_ns', 0)
            if not (0 < src <= frame and frame * 1e-9 <= now) or src < last:
                return
            moved = src == last
            if moved and frame <= self._grasp_frame_ns:
                return
            self._grasp_source_ns, self._grasp_frame_ns = src, frame
            t_g, deadline = src * 1e-9, _time_ns(msg.valid_until) * 1e-9
            if now > deadline or now - t_g > self.grasp_max_age:
                return
        if getattr(self, 'grasp_keep_heading', False) and self.q is not None:
            # 22/12/2026 (lab, the wrist locked: ruckig_follower lock_joint7_rad; the fake hand): the grasp's approach, the tool's own heading
            q_ = msg.pose.orientation
            z_ = Rotation.from_quat([q_.x, q_.y, q_.z, q_.w]).as_matrix()[:, 2]
            x_ = self.fk(self.q)[:3, 0]
            x_ = x_ - (x_ @ z_) * z_
            if float(np.linalg.norm(x_)) > 0.1:
                x_ = x_ / np.linalg.norm(x_)
                q_.x, q_.y, q_.z, q_.w = map(float, Rotation.from_matrix(np.column_stack([x_, np.cross(z_, x_), z_])).as_quat())
        p, o = msg.pose.position, msg.pose.orientation
        point = np.array([p.x, p.y, p.z])
        if getattr(self, 'grasp_deeper', 0.0) > 0.0:
            # 22/12/2026 (twin, the user's offers: held with the object 0.3-3.7 cm between the fingers, empty with the tips at its surface or over it)
            point = point + self.grasp_deeper * Rotation.from_quat([o.x, o.y, o.z, o.w]).as_matrix()[:, 2]
        if self.gc_on:
            if self.palm_raw is None or self.phase not in ('CONFIRM', 'FOLLOW', 'DESCEND'):
                self.grasp = None
                return
            if float(np.linalg.norm(point - self.palm_raw)) > getattr(self, 'grasp_max_palm', self.held_max * 0.6):
                if not moved:
                    self.grasp = None
                return
        if moved:
            # Apply only the translation to the already filtered point. A rejected
            # heading cannot move the accepted grasp or renew its confirmation.
            if (self.phase in ('CONFIRM', 'FOLLOW') and self.grasp is not None and
                    self.grasp[2] == t_g and self.grasp_fresh(now)):
                tracked = self.grasp[0] + (point - self._grasp_source_point)
                self._grasp_source_point = point
                self.grasp = (tracked, self.grasp[1], t_g)
                if self.gc_on:
                    self.gc.tracked_rel = tracked - self.palm_raw
            return
        rotation = Rotation.from_quat([o.x, o.y, o.z, o.w]).as_matrix()
        locked = not bool(msg.gripper_camera)
        self.raw_pads = [x for x in getattr(self, 'raw_pads', []) if t_g - x[0] <= 1.0] + [(t_g, point, rotation)]
        if self.gc_on:
            if self.phase == 'DESCEND':
                # Pad tracking still needs the D405, but the selected grasp's width
                # and allowed camera side must not change under the closing fingers.
                self.grasp = None
                return
            if getattr(self, 'wait_still_v', 0.0) > 0.0 and self.hand_moves_no_grasp(now):
                return
            res = self.gc.add(t_g, point, rotation, self.palm_raw)
            if res in ('commit', 'switch'):
                self.get_logger().info(f'grasp {res}: pad {np.round(point, 3).tolist()}')
            if res is not None and locked:
                # The fingers are symmetric, the wrist camera is not.
                self.gc.R = align_flip(rotation, self.gc.R)
            if votes and res is not None:
                self.gc.valid_until, self.gc.tracked_rel = deadline, None
                self._grasp_source_point = point
            c = self.gc.current(now, self.palm_raw)
            if res is None or c is None:
                self.grasp = (c[0], c[1], self.gc.t) if c is not None else None
                return
            point, rotation = c
        elif votes:
            self.gc.valid_until = deadline
            self._grasp_source_point = point
        self.grasp = (point, rotation, t_g)
        self.grasp_cam_locked = locked
        self.grasp_width = float(getattr(msg, 'width', 0.0)) or None
        self.grasp_palm = self.palm_raw.copy() if self.palm_raw is not None else None
        self.grasp_scores = [x for x in getattr(self, 'grasp_scores', []) if t_g - x[0] <= 2.0] + [(t_g, float(msg.score))]
        # The grasp point only refines the same offset from the palm (pad over it, pregrasp_m above): no switch between goals.
        if self.palm is not None and self.phase == 'FOLLOW':
            g = self.grasp[0] - self.pregrasp_m * self.grasp[1][:, 2]  # back along the approach, which may be tilted
            t = stamp(msg.header) if msg.header.stamp.sec else self.now()
            self.update_view_offset(g[:2], t, True)
            self.view_seen_t = t
            z_goal = g[2] - self.palm[2] - self.view_m
            # The grasps' height offset is applied only once a grasp is asked (a plain follow stays view_m over the palm), slowly
            # (grasp_z_gain) and not under grasp_z_band_m: the grasps' heights differ frame to frame.
            if not self.grasp_on and not getattr(self, 'z_off_always', False):
                self.z_off = 0.0
                return
            e = float(np.clip(z_goal, -0.05, 0.15)) - self.z_off
            if abs(e) > self.grasp_z_band:
                self.z_off += self.grasp_z_gain * (e - np.sign(e) * self.grasp_z_band)

    def object_stayed(self, now, since=None):
        """23/12/2026: grasp_wait_object_still_m > 0: True when the object the D405 sees is where it was (at `since`, a point, or over the last
        grasp_wait_still_s), whatever the tracked palm does. False when it is not seen: the palm decides, as before."""
        most = getattr(self, 'wait_object_still_m', 0.0)
        P = [x for x in getattr(self, 'recent_objs', []) if now - x[0] <= self.wait_still_s]
        if most <= 0.0 or len(P) < 4 or now - P[-1][0] > 0.3:
            return False
        new = np.median([x[1] for x in P[len(P) // 2:]], axis=0)
        old = np.median([x[1] for x in P[:len(P) // 2]], axis=0) if since is None else since
        return float(np.linalg.norm(new - old)) <= (most if since is not None else 0.5 * most)

    def hand_moves_no_grasp(self, now):
        """22/12/2026 (the user: "an early command must not be a problem: it stops at the pregrasp, finds the grasp, then goes down and closes"):
        grasp_wait_still_m_s > 0: no grasp is chosen while the hand moves faster than this, or has moved grasp_wait_moved_m in the last
        grasp_wait_still_s, and one chosen before is dropped: the arm waits over the hand, the camera on the object (view_goal), and chooses
        on what it sees once the hand is still."""
        v = getattr(self, 'wait_still_v', 0.0)
        if v <= 0.0 or self.phase not in ('CONFIRM', 'FOLLOW') or self.palm_raw is None:
            return False
        T = self.wait_still_s
        H = self._still_palms = [x for x in getattr(self, '_still_palms', []) if now - x[0] <= T] + [(now, self.palm_raw.copy())]
        half = [np.median([x[1] for x in H if (now - x[0] > 0.5 * T) == old] or [self.palm_raw], axis=0) for old in (True, False)]
        if self.gc.t_commit is not None and getattr(self, '_wait_palm', None) is not None:
            # chosen: dropped only for a hand really gone from there (the tracked palm of a still hand wanders 2 cm behind the gripper)
            moves = (float(np.linalg.norm(self.palm_raw - self._wait_palm)) > self.wait_drop_m
                     and not (getattr(self, '_wait_obj', None) is not None and self.object_stayed(now, self._wait_obj)))
            if not moves:
                return False
        else:
            # the medians of the two halves of the last T s: a real motion, not the tracked palm's noise (the ball: 30 s of grasps, none taken)
            moves = (float(np.linalg.norm(half[1] - half[0])) > v * 0.5 * T and not self.object_stayed(now)) or now - H[0][0] < 0.6 * T
        if moves:
            self._moves_t = now
        elif now - getattr(self, '_moves_t', -1e9) > T:
            self._wait_palm = self.palm_raw.copy()
            seen = [x[1] for x in getattr(self, 'recent_objs', []) if now - x[0] <= 0.5]
            self._wait_obj = np.median(seen, axis=0) if seen else None
            return False
        if self.gc.t_commit is not None or self.gc.buf:
            if self.gc.t_commit is not None:
                self.get_logger().info('grasp: the hand moves: dropped, waiting over it')
            self.gc.reset()
        self.grasp = None
        return True

    def ready_to_descend(self, now, p_goal):
        ok = False
        # 13/12 grasp_descend_on_hold: the descent starts only while the observer sees the hand held (not coming, not going)
        if getattr(self, 'descend_on_hold', False) and self.observer_state(now) in ('APPROACHING', 'RETREATING'):
            return False
        # 9/11 lab: 2 descents started with the hold score at 0.0-0.07 (an object 1.2 m from the palm) and ended at once: only with the object surely held
        # 10/12/2026 (the user: "the new evaluator gives high-confidence grasps: good grasps"; time to the grasp 9-15 s against the
        # KUKA's ~5.5): a grasp scored >= fast_score in the last 0.5 s takes the fast lane: the hand slow enough (< fast_hand_v, not
        # 'still'), the wrist within fast_align_deg, no settle time. Below it, the rules as before
        sc = [x[1] for x in getattr(self, 'grasp_scores', []) if now - x[0] <= 0.5]
        fast = getattr(self, 'fast_score', 0.0) > 0.0 and len(sc) > 0 and float(np.median(sc)) >= self.fast_score
        still_ok = self.is_still or (fast and self.palm_v is not None and float(np.linalg.norm(self.palm_v)) < self.fast_hand_v)
        if (self.grasp_fresh(now) and now - self.last_object_t <= 0.4
                and self.hold_score >= self.descend_min_score and still_ok and float(np.linalg.norm(p_goal[:2] - self.p_t[:2])) <= self.grasp_xy):
            R = self.grasp[1]  # the claws are symmetric: either heading
            turn = Rotation.from_matrix(self.R_t.T @ R).magnitude()
            if not getattr(self, 'grasp_cam_locked', False):   # 10/12: a camera-locked heading counts as published only
                turn = min(turn, Rotation.from_matrix(self.R_t.T @ R @ np.diag([-1.0, -1.0, 1.0])).magnitude())
            ok = turn <= np.radians(self.fast_align_deg if fast else self.descend_align_deg)   # 1/12: may start up to this, the turn ends on the way down (see grasp_goal); 10/12 fast lane
            st = getattr(self, 'standoff_tol', 0.0)
            tc_ = getattr(getattr(self, 'gc', None), 't_commit', None) if getattr(self, 'gc_on', False) else None
            if getattr(self, '_so_commit', None) != tc_:   # 12/12: another committed grasp: the standoff wait starts again
                self._so_commit, self.standoff_since = tc_, None
            if ok and st > 0.0 and self.q is not None:
                # 10/12/2026 17:50 (the user: "does it go to the standoff pose? that could solve it"; the can: a finger on its rim in
                # every descent, started with the TARGET within 2.5 cm and 35 deg): the REAL TCP at the standoff (pregrasp_m back
                # along the grasp's approach) within standoff_tol_m and turned within standoff_deg, as the bench's executor
                Tr = self.fk(self.q)
                so = self.standoff_point(self.grasp[0], R)   # 10/12 v32: shortened when out of reach
                rt = min(Rotation.from_matrix(Tr[:3, :3].T @ R).magnitude(),
                         Rotation.from_matrix(Tr[:3, :3].T @ R @ np.diag([-1.0, -1.0, 1.0])).magnitude())
                if getattr(self, 'grasp_cam_locked', False):
                    rt = Rotation.from_matrix(Tr[:3, :3].T @ R).magnitude()
                ok = float(np.linalg.norm(Tr[:3, 3] - so)) <= st and rt <= np.radians(self.standoff_deg)
                # 10/12 v31: the standoff the only thing missing for standoff_wait_s -> go (the grasp always within 10 s)
                sw = getattr(self, 'standoff_wait', 0.0)
                if not ok and sw > 0.0:
                    self.standoff_since = now if getattr(self, 'standoff_since', None) is None else self.standoff_since
                    ok = now - self.standoff_since >= sw
                elif not getattr(self, 'standoff_keep', False):
                    self.standoff_since = None
                # 12/12 (twin RT5-RT7: 'turning to its heading' with 'standoff since 0.2-0.4 s' over and over: the standoff moves with
                # the palm, the TCP 1.5-3 cm from it, in for an instant and out again; each instant in reset the 2 s wait and, out again,
                # the settle time: the descent never started) -> grasp_standoff_keep: the wait's clock is kept through those instants,
                # reset only by a new descent or another committed grasp (start_descend / the commit)
            if ok and getattr(self, 'gripper_active', False) and (
                    not self.hand_cli.service_is_ready() or not self.hand_settled(now) or self.gripper_open(now) is None):
                ok = False
            if ok and self.gripper_open(now) is False and getattr(self, 'gripper_active', False):
                # FR3: the Franka Hand not open yet (still opening after the last grasp / give): open it and wait, nothing to say
                if not self.hand_closed_cmd:
                    pass
                else:
                    self.hand_cmd(False, 'open before the grasp')
                ok = False
            elif ok and self.gripper_open(now) is False:  # fired already, or never armed: pushing would do nothing but press on the hand
                self.get_logger().warn('Franka Hand not ready: no grasp', throttle_duration_sec=2.0)
                self.say_rearm()  # 17/11: said on the speaker too (at most every 10 s)
                ok = False
        if not ok:
            if self.grasp is not None:  # why not yet (lab and tests): which condition holds it
                why = [k for k, v in (('grasp old', not self.grasp_fresh(now)), ('object old', now - self.last_object_t > 0.4),
                                      ('object not sure', self.hold_score < self.descend_min_score), ('target moving', not self.is_still), ('not over it', float(np.linalg.norm(p_goal[:2] - self.p_t[:2])) > self.grasp_xy)) if v]
                dg_ = ''
                if not why:   # 12/12 diag: which part of the heading / standoff gate holds it
                    try:
                        R_ = self.grasp[1]
                        t1 = Rotation.from_matrix(self.R_t.T @ R_).magnitude()
                        t2 = Rotation.from_matrix(self.R_t.T @ R_ @ np.diag([-1.0, -1.0, 1.0])).magnitude()
                        F_ = np.diag([-1.0, -1.0, 1.0])
                        ang_ = lambda A, B: np.degrees(min(Rotation.from_matrix(A.T @ B).magnitude(), Rotation.from_matrix(A.T @ B @ F_).magnitude()))
                        Rg_ = getattr(self, '_R_goal_dbg', None)
                        cc_ = self.gc.current(now, self.palm_raw if self.palm_raw is not None else self.palm) if getattr(self, 'gc_on', False) else None
                        dg_ = (f' (target turn {np.degrees(t1):.0f}/{np.degrees(t2):.0f} deg, goal vs grasp {ang_(Rg_, R_) if Rg_ is not None else -1:.0f} deg, '
                               f'committed vs grasp {ang_(cc_[1], R_) if cc_ is not None else -1:.0f} deg, cam locked {getattr(self, "grasp_cam_locked", False)}')
                        if self.q is not None:
                            Tr_ = self.fk(self.q)
                            so_ = self.standoff_point(self.grasp[0], R_)
                            rt_ = min(Rotation.from_matrix(Tr_[:3, :3].T @ R_).magnitude(), Rotation.from_matrix(Tr_[:3, :3].T @ R_ @ np.diag([-1.0, -1.0, 1.0])).magnitude())
                            dg_ += (f', TCP {100 * float(np.linalg.norm(Tr_[:3, 3] - so_)):.1f} cm / {np.degrees(rt_):.0f} deg from the standoff, q7 {float(self.q[6]):.2f}'
                                    f', standoff since {None if getattr(self, "standoff_since", None) is None else round(now - self.standoff_since, 1)}'
                                    f', gripper open {self.gripper_open(now)}, hand closed cmd {getattr(self, "hand_closed_cmd", None)}')
                        dg_ += ')'
                    except Exception as ex_:
                        dg_ = f' (diag {ex_})'
                if 'not over it' in why:   # 21/12 diag: the target held back (speed factors) or its goal still moving?
                    f_, g_ = getattr(self, 'debug_f', (1.0, 1.0))
                    dg_ += (f' (goal {np.round(p_goal, 3).tolist()}, target {np.round(self.p_t, 3).tolist()}, speed {100 * float(np.linalg.norm(self.v_t)):.0f} cm/s, '
                            f'factors out {f_:.2f} side {g_:.2f}, z_off {100 * float(self.z_off):.1f} cm, palm {np.round(self.palm, 3).tolist() if self.palm is not None else None})')
                self.get_logger().info(f'grasp waits: {", ".join(why) or "turning to its heading"}{dg_}', throttle_duration_sec=1.0)
            self.settle_since = None
            return False
        self.settle_since = now if self.settle_since is None else self.settle_since
        if now - self.settle_since < (0.0 if fast else self.grasp_settle_s):
            return False
        return sure_enough(self, sc, now)

    def wrist_turn(self, R):
        """Rotation still needed before the final approach to the object."""
        turn = Rotation.from_matrix(self.R_t.T @ R).magnitude()
        if getattr(self, 'grasp_cam_locked', False):
            return turn
        return min(turn, Rotation.from_matrix(self.R_t.T @ R @ np.diag([-1.0, -1.0, 1.0])).magnitude())

    def reoffer_needed(self, now):
        """9/12/2026 (bench of the lab PC): the score that asks for ONE new offer, None when the grasp goes ahead. Off with
        reoffer_below 0; after a request the next offer is taken whatever its score (reoffer_window_s, or until a descent)."""
        if getattr(self, 'reoffer_below', 0.0) <= 0.0:
            return None
        if self.reoffer_t is not None and now - self.reoffer_t <= self.reoffer_window_s:
            return None
        s = [v for t, v in getattr(self, 'grasp_scores', []) if now - t <= self.reoffer_score_s]
        if not s:
            return None
        best = max(s)
        return best if best < self.reoffer_below else None

    def ask_reoffer(self, now, score):
        """Back home asking the person to hold the object out another way (the bench's reoffer=1,romode=1)."""
        self.reoffer_t, self.settle_since = now, None
        self.get_logger().info(f'new offer asked: best grasp score {score:.2f} < {self.reoffer_below:.2f}')
        self.say_pub.publish(String(data='Please hold it out to me another way.'))
        self.set_phase('RETURN', f'low grasp score {score:.2f}: offer it another way')

    def start_descend(self, R):
        self.standoff_since = None   # 12/12: grasp_standoff_keep's clock ends with the descent
        self.reoffer_t = None   # 9/12: a descent ends the new-offer request (the next delivery decides again)
        axis = R[:, 2]  # down the approach, the tool axis
        if getattr(self, 'pad_track', False):
            # 1/12: the pad on the object the D405 sees now, not on the palm offset of the commit (utils/grasp_commit.d405_pad)
            # 1/12: x y z, the median (an outlier height committed: 172021 at 17:23:24); the height only LOWERED (127 descents: the
            # median lower by 5-7 cm on the pushes into the air, higher by 5-12 cm on grasps that fired: never raised; a pad lower
            # than the top fires on the contact in the descent)
            q = d405_pad(getattr(self, 'raw_pads', []), self.now(), R, self.grasp[0], self.pad_track_s, np.radians(self.pad_track_deg),
                         self.pad_track_max, self.pad_track_dz, self.pad_track_n, xyz=True)
            if q is not None:
                q = np.asarray(q, float).copy()
                q[2] = max(min(float(q[2]), float(self.grasp[0][2])), float(self.grasp[0][2]) - 0.07)   # lowered at most 7 cm (180326: 10.7)
            if q is not None and float(np.linalg.norm(q - self.grasp[0])) > 0.005:
                self.get_logger().info(f'pad on the D405 object: moved {100 * float(np.linalg.norm(q[:2] - self.grasp[0][:2])):.1f} cm '
                                       f'across, {100 * float(q[2] - self.grasp[0][2]):+.1f} cm in height')
                self.grasp = (np.asarray(q, float).copy(), self.grasp[1], self.grasp[2])
        if getattr(self, 'touch_shift', None) is None:
            self.touch_shift = np.zeros(3)
        g0 = self.grasp[0].copy() + self.touch_shift
        stop = getattr(self, 'stop_short', 0.0)
        if stop > 0.0:   # 21/12: grasp_stop_short_m (a dry run without the hand): the whole descent ends this far before the grasp
            g0 = g0 - stop * axis
        self.descend = dict(h0=float((g0 - self.p_t) @ axis), g=g0, palm=self.palm.copy(), R=R.copy(), s=0.0,
                            t=self.now(), axis=axis)
        self.set_phase('DESCEND', f'grasp {np.round(self.grasp[0], 3).tolist()}')

    def abort_grasp(self, why):
        self.descend, self.settle_since = None, None
        self.set_phase('FOLLOW', why)  # the same goal as before: the target filter brings it back up, no jump
        return self.follow_goal(self.now())

    def pad_force(self):
        """Vertical force on the pad [N] from the change in the joint torques since the push started (0 without torques)."""
        if self.tau is None or self.tau0 is None:
            return 0.0
        qc = np.zeros(self.chain.n_joints)
        qc[self.cols] = self.q
        J = self.chain.jacobian(qc)[:, self.cols]
        f = float(abs(_dls_force(J, self.tau - self.tau0)[:3] @ self.descend['axis']))
        self.peak_force = max(self.peak_force, f)
        return f

    def slide_free(self, d, now, dt, top, F, f):
        """23/12/2026 (twin, can and box on the palm: at a touch the gripper slid sideways while still pressing 15-80 N, the friction took
        the object along (4.0 -> 4.4 cm off the middle in 1 s), the descent was given up and the next one closed after 8-14 s): a touch over
        hand_soft_n first takes the target hand_soft_free_m over the REAL TCP, then steps hand_soft_max_m to the side of the finger that
        touches, and only then goes down again; at most twice. Returns why the grasp is given up, or None."""
        free = d.get('free')
        if free is None:
            if f <= self.soft_n:
                d['soft_hold'] = False
                return None
            R = np.asarray(d['R'], float)
            a, y, x = R[:, 2], R[:, 1], R[:, 0]
            fa, T = -float(F @ a), getattr(self, 'tau_ext', None)
            u, cy = np.zeros(3), 0.0
            if fa > 0.5 * f and T is not None and float(np.linalg.norm(T)) > 0.0:
                cy = -float(T @ x) / max(fa, 1e-3)
                u = np.sign(cy) * y if abs(cy) > 0.005 else u
            else:
                side = F - (F @ a) * a
                u = side / max(float(np.linalg.norm(side)), 1e-6)
            if self.palm is not None:   # never towards the giver's hand
                hp = np.asarray(self.palm, float) - top
                hp = hp - (hp @ a) * a
                if float(np.linalg.norm(hp)) > 1e-6 and float(u @ hp) > 0.0:
                    u = np.zeros(3)
            d['free_n'] = d.get('free_n', 0) + 1
            if not np.any(u) or d['free_n'] > 2:
                return f'contact {f:.0f} N on the way down, no way aside: up at once'
            s = d['s'] if self.q is None else min(d['s'], d['h0'] - float((top - self.fk(self.q)[:3, 3]) @ d['axis']))
            d['s'] = max(s, 0.0)
            free = d['free'] = {'t': now, 'u': u, 's': max(s - self.soft_free, 0.0), 'to': d.get('soft_off', np.zeros(3)) + self.soft_max * u}
            self.get_logger().info(f'soft contact: {f:.0f} N, the finger at {100 * cy:+.1f} cm along the closing: up '
                                   f'{100 * self.soft_free:.1f} cm and {100 * self.soft_max:.1f} cm aside')
        d['soft_hold'] = True
        if now - free['t'] > self.soft_hold_s:
            return f'soft contact {f:.0f} N for {self.soft_hold_s:.1f} s: again'
        if d['s'] <= free['s'] + 1e-4:   # up: now aside
            e = free['to'] - d.get('soft_off', np.zeros(3))
            n = float(np.linalg.norm(e))
            d['soft_off'] = d.get('soft_off', np.zeros(3)) + e * min(1.0, self.soft_v * dt / max(n, 1e-9))
            if n <= self.soft_v * dt + 1e-6 and f <= self.soft_n:
                d['free'], d['soft_hold'] = None, False
        return None

    def grasp_goal(self, now):
        """Straight down on the grasp point, which moves with the palm: below ~13 cm the D405 is too close to see it (min range 7 cm)."""
        d = self.descend
        moved = float(np.linalg.norm(self.palm[:2] - d['palm'][:2])) if self.palm is not None else 1e9
        # 1/12: the One Euro here (scripts/velocity_compare.py, 83 runs: with the hand < 0.10 m/s the W75 read > 0.25 m/s 1.9 % of the
        # samples, the One Euro 0.3 %: the W75 would abort descents for nothing); the W75 only for the wrist (targets.decision_velocity)
        speed = float(np.linalg.norm(self.palm_v)) if self.palm_v is not None else 1e9
        # Fired in DESCEND / PUSH = the grasp is done whatever the hand does: GRIP, LIFT, home; never back over the hand.
        if self.phase in ('DESCEND', 'PUSH') and self.gripper_open(now) is False and not getattr(self, 'gripper_active', False):
            d['grip_t'] = now
            self.rearm_wait, self.grip_t, self.last_fired = True, now, True
            self.set_phase('GRIP', f'fired: pushed {100 * d.get("push", 0.0):.1f} cm, peak force {self.peak_force:.1f} N'
                           + (f' (the hand moved {100 * moved:.0f} cm: no more following it)' if moved > self.abort_move else ''))
            return self.p_t.copy(), d['R']
        # 10/12/2026 (FR3 twin, tazza10n: 3 of 7 descents aborted 'hand moved 2-4 cm, 0.30-0.45 m/s' with the person's TRUE hand still,
        # drift <= 0.2 cm, speed p90 <= 0.04 m/s: the tracked palm jumps as the gripper comes over the hand): the speed only once it
        # lasts grasp_abort_speed_hold_s (a hand taken away keeps going); the 5 cm displacement as before, at once
        # 13/12 grasp_abort_on_retreat: the observer sees the hand withdrawn (RETREATING): no grasp on a hand going away
        if (getattr(self, 'abort_on_retreat', False) and self.phase in ('DESCEND', 'PUSH')
                and self.observer_state(now) == 'RETREATING'):
            return self.abort_grasp('the hand is being withdrawn (observer RETREATING)')
        fast = speed > self.abort_speed
        d['fast_t'] = (d.get('fast_t') or now) if fast else None
        fast = fast and now - d['fast_t'] >= getattr(self, 'abort_speed_hold', 0.0)
        # 10/12 (tazza10p trial 2: 'hand moved 5-6 cm' twice, the true hand still): the displacement too only once it lasts
        far = moved > self.abort_move
        d['far_t'] = (d.get('far_t') or now) if far else None
        far = far and (now - d['far_t'] >= getattr(self, 'abort_speed_hold', 0.0) or moved > 2.0 * self.abort_move)
        # 10/12/2026 13:50 (tazza10z, left-hand offers: 'hand moved 10-20 cm at 0.00-0.05 m/s' four times, the person's hand still: the
        # D455 tracker jumped to the other hand while the gripper covered this one): the D405 seeing the object still at the grasp point
        # (within grasp_d405_stay_m, seen in the last 0.6 s) overrules the D455 palm
        seen = getattr(self, 'obj_seen', None)
        stay = getattr(self, 'd405_stay', 0.0)
        d405_holds = (stay > 0.0 and seen is not None and now - seen[0] <= 0.6
                      and float(np.linalg.norm(np.asarray(seen[1])[:2] - d['g'][:2])) <= stay)
        # 10/12 14:00 (tazza11a, left hand: closed with the TCP 4-8 cm off the grasp point SIDEWAYS, 1-3 cm vertically): the grasp point
        # moved with the D455 palm (top = g + palm - palm0), which had jumped to the other hand. While the D405 holds the object at the
        # grasp, the palm's jump is not followed: the palm offset frozen at its last trusted value
        pt = d.get('palm_trust', d['palm'])
        if self.palm is not None and (not d405_holds or float(np.linalg.norm(self.palm[:2] - pt[:2])) <= 0.02):
            pt = self.palm.copy()   # the palm followed: no D405 check, or within 2 cm of the trusted one
        d['palm_trust'] = pt
        if (far or fast) and d405_holds:
            far = fast = False
            self.get_logger().info('the D455 palm moved, the D405 sees the object still at the grasp: going on', throttle_duration_sec=1.0)
        if self.phase != 'GRIP' and (not self.hand_fresh(now) or far or fast):
            # A PUSH abort first stops the arm for grasp_abort_wait_s: fired meanwhile = the grasp above; still armed = FOLLOW.
            if self.phase == 'PUSH' and self.abort_wait > 0.0:
                d['abort_t'] = d.get('abort_t') or now
                if now - d['abort_t'] < self.abort_wait:
                    return self.p_t.copy(), d['R']
            return self.abort_grasp(f'hand moved {100 * moved:.0f} cm, {speed:.2f} m/s')
        # the hand let the object go on the way down (simulation: with the 1.2 s of the follow the pad reached the empty hand): back up, unless in the last 2 cm
        if self.phase == 'DESCEND' and self.object_state(now)[0] < 0.6 and d['h0'] - d['s'] > 0.02:
            return self.abort_grasp('object gone')
        dt = float(np.clip(now - d['t'], 0.0, 0.05))
        d['t'] = now
        # the top of the object is at d['g'] + what the palm did since: the pad reaches it, then push_m past it
        disp = (d['palm_trust'] if d.get('palm_trust') is not None else self.palm) - d['palm']
        db = getattr(self, 'descend_palm_deadband', 0.0)
        if db > 0.0:
            # 11/12/2026 (lockstep twin L31, 29 descents: the TRUE hand moved 0.3 cm median during the descent (p75 0.6), the D455
            # palm 1.1 cm (p75 1.6, up to 4.7): the gripper covers the hand and the tracked palm wanders; the grasp point followed it
            # and closed 1.5 cm off the chosen grasp in the object's frame, the bench's executor 0): only the palm's displacement
            # beyond grasp_descend_palm_deadband_m is followed (a soft dead band: a hand really moving is still followed, less db)
            n_ = float(np.linalg.norm(disp))
            disp = disp * max(0.0, 1.0 - db / max(n_, 1e-9))
        if getattr(getattr(self, 'gc', None), 'abs_pad', False) and getattr(self, 'pad_track', False):
            # 12/12 grasp_commit_abs_pad: not the D455 palm (2-4 cm of noise): the pad follows the grasp node's poses (pad_track below),
            # which follow the object the D405 sees
            disp = np.zeros(3)
        top = d['g'] + disp
        # From the contact (PUSH) the hand is followed in x y only, the height stays at the contact; a hand giving way more
        # than push_give_m is not pressed further: abort.
        if self.phase == 'PUSH' and 'z_top' in d:
            top[2] = d['z_top']
            if self.palm is not None and float(d['palm_push'][2] - self.palm[2]) > self.push_give:
                return self.abort_grasp(f'the hand gave way {100 * float(d["palm_push"][2] - self.palm[2]):.1f} cm under the push')
        if self.phase == 'DESCEND' and getattr(self, 'pad_track', False) and d['h0'] - d['s'] >= self.pad_track_min_h:
            # 1/12: while the D405 still sees the object, the pad follows its grasps there (at most pad_track_speed)
            q = d405_pad(getattr(self, 'raw_pads', []), now, d['R'], top, self.pad_track_s, np.radians(self.pad_track_deg),
                         self.pad_track_max, self.pad_track_dz, self.pad_track_n)
            if q is not None:
                e = q - top[:2]
                n = float(np.linalg.norm(e))
                step = e * min(1.0, self.pad_track_v * dt / max(n, 1e-9))
                d['g'][:2] += step
                top[:2] += step
        if self.phase == 'DESCEND' and d['h0'] - d['s'] < self.descend_wait_m:
            # 10/12/2026 16:55 (v20: cube / box / mouse on the palm 0.8-2.1 cm aside after 1.5 s, the descent given up; the target kept
            # moving with the palm and the close-range D405 grasps): in the last descend_wait_m the target stays where it is in x y,
            # the arm converges on a still point
            if d.get('top_xy') is None:
                d['top_xy'] = top[:2].copy()
            top[:2] = d['top_xy']
        if self.phase == 'DESCEND' and getattr(self, 'd455_track', False) and d['h0'] - d['s'] < self.d455_track_h:
            # 13/12: the D405 is too near to see the object (the blind end of the descent): the target moves with the object as the
            # D455 sees it (median of its last 0.2 s against the median when the blind part began), at most grasp_d455_track_max_m
            H_ = getattr(self, 'd455_obj_hist', [])
            cur = [c for t_, c in H_ if now - t_ <= 0.2]
            if d.get('d455_ref') is None:
                ref = [c for t_, c in H_ if now - t_ <= 0.3]
                d['d455_ref'] = np.median(np.array(ref), axis=0) if len(ref) >= 3 else False
            if d['d455_ref'] is not False and len(cur) >= 2:
                dl = np.median(np.array(cur), axis=0) - d['d455_ref']
                dl[2] = 0.0
                n_ = float(np.linalg.norm(dl))
                if n_ > self.d455_track_max:
                    dl *= self.d455_track_max / n_
                top = top + dl
        if self.phase == 'GRIP' and getattr(self, 'grip_yield_v', 0.0) > 0.0 and getattr(self, 'gripper_active', False):
            # 22/12 (twin, 235 closings on palm offers: held 94 % with the object within 5 mm of the middle of the fingers, 82 % at
            # 5-10 mm, 64 % beyond: the first finger pushes the object out of the other's way): while closing, the arm yields to the
            # side of the finger that is pushed; the soft slide of the descent is kept (it was dropped at the closing)
            F = self.f_ext if (self.f_ext is not None and 0.0 <= now - self.f_ext_t < 0.1) else None
            d['grip_off'] = grip_yield(d.get('grip_off', np.zeros(3)), F, np.asarray(d['R'], float),
                                       None if self.palm is None else np.asarray(self.palm, float) - top,
                                       self.grip_yield_v, self.grip_yield_n, self.grip_yield_max, dt)
            top = top + d.get('soft_off', np.zeros(3)) + d['grip_off']
        elif self.phase == 'GRIP' and getattr(self, 'soft_free', 0.0) > 0.0:
            top = top + d.get('soft_off', np.zeros(3))   # 23/12: the sideways step is kept at the closing
        if self.phase == 'DESCEND' and getattr(self, 'soft_n', 0.0) > 0.0 and getattr(self, 'gripper_active', False):
            # 13/12 soft contact (see franka_hand): a finger on the object's edge -> hold the descent, slide that finger off the edge
            top = top + d.get('soft_off', np.zeros(3))
            F = self.f_ext if (self.f_ext is not None and now - self.f_ext_t < 0.1) else None
            f = float(np.linalg.norm(F)) if F is not None else 0.0
            if getattr(self, 'soft_free', 0.0) > 0.0:
                why = self.slide_free(d, now, dt, top, F, f)
                if why:
                    return self.abort_grasp(why)
            elif f > self.soft_n:
                d['soft_t'] = d.get('soft_t') or now
                R_ = np.asarray(d['R'], float)
                a_, y_, x_ = R_[:, 2], R_[:, 1], R_[:, 0]
                fa = -float(F @ a_)                                   # pushing the gripper back along its approach
                T_, cy = getattr(self, 'tau_ext', None), 0.0
                if fa > 0.5 * f and T_ is not None and float(np.linalg.norm(T_)) > 0.0:
                    cy = -float(T_ @ x_) / max(fa, 1e-3)               # where along the closing axis it touches
                    u = (np.sign(cy) * y_) if abs(cy) > 0.005 else np.zeros(3)
                else:
                    Fp = F - (F @ a_) * a_
                    u = Fp / max(float(np.linalg.norm(Fp)), 1e-6)
                # 13/12 (twin SF6, the bottle: the slide pushed the object into the giver's hand, 116 N): never slide towards the palm
                if self.palm is not None:
                    hp = np.asarray(self.palm, float) - top
                    hp = hp - (hp @ a_) * a_
                    if float(np.linalg.norm(hp)) > 1e-6 and float(u @ hp) > 0.0:
                        u = np.zeros(3)
                off = d.get('soft_off', np.zeros(3)) + self.soft_v * dt * u
                n_ = float(np.linalg.norm(off))
                if n_ > self.soft_max:
                    off = off * (self.soft_max / n_)
                d['soft_off'], d['soft_hold'] = off, True
                stop_n = getattr(self, 'soft_stop_n', 0.0)
                if stop_n > 0.0:
                    # 22/12 night (twin, cards on the palm: the gripper on the giver's thumb, 7 N at the touch, 172 N after the 1 s of the
                    # hold: the target was ahead of the arm and kept pressing): the target back to where the TCP really is, and over
                    # stop_n up at once
                    if f > stop_n:
                        return self.abort_grasp(f'contact {f:.0f} N on the way down: up at once')
                    if self.q is not None:
                        d['s'] = min(d['s'], max(d['h0'] - float((top - self.fk(self.q)[:3, 3]) @ d['axis']), 0.0))
                if not d.get('soft_said'):
                    d['soft_said'] = True
                    self.get_logger().info(f'soft contact: {f:.0f} N, the finger at {100 * cy:+.1f} cm along the '
                                           f'closing: the descent holds, sliding off the edge')
                if now - d['soft_t'] > self.soft_hold_s:
                    return self.abort_grasp(f'soft contact {f:.0f} N for {self.soft_hold_s:.1f} s: again')
            else:
                d['soft_t'], d['soft_hold'] = None, False
        if getattr(self, 'grip_hold_target', False):
            # 22/12 night (twin, phone and stand: the gripper, already closed, moved 1-2 cm while the giver's fingers were opening): the
            # x y target frozen at the end of the descent followed the D455 palm again from the closing on, the palm the gripper covers
            if self.phase == 'DESCEND':
                d['top_last'] = top.copy()
            elif self.phase == 'GRIP' and d.get('top_last') is not None:
                top = d['top_last'] + d.get('grip_off', np.zeros(3))
        if self.phase == 'DESCEND' and getattr(self, 'descend_refine', False) and d['h0'] - d['s'] > self.descend_wait_m:
            # 10/12/2026 14:40 (val11d, bag: the cube closed on its corners, the heading at the descent's start 32 deg off its faces,
            # the grasps published on the way down 7 deg; the user: "with the evaluator 86 %": the bench scored every frame's grasp):
            # on the way down, until descend_wait_m over the contact, the heading follows the newest D405 grasp on the same spot
            # (within 2.5 cm, approach within 20 deg), the nearer of its two symmetric headings, a third of the way per grasp
            fresh = [x for x in getattr(self, 'raw_pads', []) if now - x[0] <= 0.3 and float(np.linalg.norm(x[1][:2] - d['g'][:2])) <= 0.025
                     and float(x[2][:, 2] @ d['R'][:, 2]) >= np.cos(np.radians(20.0))]
            if fresh and fresh[-1][0] > d.get('refined_t', -1e9):
                d['refined_t'] = fresh[-1][0]
                Rn = fresh[-1][2] if getattr(self, 'grasp_cam_locked', False) else align_flip(d['R'], fresh[-1][2])
                d['R'] = Slerp([0.0, 1.0], Rotation.from_matrix([d['R'], Rn]))(1.0 / 3.0).as_matrix()
        if self.phase == 'DESCEND':
            # 1/12: a descent started with the wrist still turning (grasp_descend_align_deg) stops descend_wait_m before the contact
            # until the wrist is within grasp_align_deg: never on the object askew
            # 10/12/2026 (FR3, the user: "why does it take so long to go down"): hand_descend_time_s > 0 with the Franka Hand: the
            # descent is a minimum-jerk profile over the whole height (Flash & Hogan 1985: zero speed and acceleration at both ends),
            # not 5 cm/s held then stopped dead (the KUKA's passive-gripper speed): the TCP reaches the grasp point with the target
            # instead of ~1 s behind it, and the hand closes at once. 0 = the constant descend_speed_m_s as before
            T = getattr(self, 'descend_time', 0.0) if getattr(self, 'gripper_active', False) else 0.0
            if T > 0.0:
                tau = min(1.0, d.get('tau', 0.0) + dt / T)
                s_next = max(d['h0'], 0.0) * (10.0 * tau ** 3 - 15.0 * tau ** 4 + 6.0 * tau ** 5)
            else:
                s_next = d['s'] + self.descend_v * dt
            slow = getattr(self, 'descend_slow', 0.0)
            if slow > 0.0:
                # 23/12/2026 (twin, 263 trials: 82 % complete without a touch of the open gripper, 33 % with one; it touches at 9-10 cm/s,
                # 20-75 N at the first instant, before the soft contact can act): the last grasp_descend_slow_m at grasp_descend_slow_v_m_s,
                # braking at 0.5 m/s2 before it
                v_ = float(np.sqrt(self.descend_slow_v ** 2 + 2.0 * 0.5 * max(d['h0'] - d['s'] - slow, 0.0)))
                if s_next > d['s'] + v_ * dt:
                    s_next = d['s'] + v_ * dt
                    if T > 0.0 and d['h0'] > 0.0:   # the min-jerk phase of that height
                        x_ = min(max(s_next / d['h0'], 0.0), 1.0)
                        tau = float(np.interp(x_, [10 * v ** 3 - 15 * v ** 4 + 6 * v ** 5 for v in np.linspace(0, 1, 201)], np.linspace(0, 1, 201)))
            if d.get('free'):   # 23/12: up off the object, at 10 cm/s, while the sideways step is made
                s_next, tau = max(d['s'] - 0.10 * dt, d['free']['s']), d.get('tau', 0.0)
                if T > 0.0 and d['h0'] > 0.0:
                    x_ = min(max(s_next / d['h0'], 0.0), 1.0)
                    tau = float(np.interp(x_, [10 * v ** 3 - 15 * v ** 4 + 6 * v ** 5 for v in np.linspace(0, 1, 51)], np.linspace(0, 1, 51)))
            elif d.get('soft_hold'):   # 13/12 soft contact: no further down while a finger touches, and back up a little (2 cm/s, 1 cm)
                s_next, tau = max(d['s'] - self.soft_up * dt, d.get('soft_s0', d['s']) - 0.01), d.get('tau', 0.0)
                d.setdefault('soft_s0', d['s'])
                if T > 0.0 and d['h0'] > 0.0:   # the min-jerk phase matching the backed-up height
                    x_ = min(max(s_next / d['h0'], 0.0), 1.0)
                    tau = float(np.interp(x_, [10 * v ** 3 - 15 * v ** 4 + 6 * v ** 5 for v in np.linspace(0, 1, 51)], np.linspace(0, 1, 51)))
            # The alignment waits must not keep commanding a blocked target.
            contact = getattr(self, 'gripper_active', False) and hasattr(self, 'touching') and self.touching(now)
            if d.get('arriving'):
                if contact or d.get('soft_hold'):
                    return self.abort_grasp('contact awaiting TCP arrival')
                if now - d['at_t'] >= self.hand_close_timeout + self.hand_arrival_extra:
                    return self.abort_grasp('TCP arrival timeout')
            if d['h0'] - s_next < self.descend_wait_m and self.wrist_turn(d['R']) > np.radians(self.grasp_align_deg):
                if d.get('arriving'):
                    return self.abort_grasp('lost alignment awaiting TCP arrival')
                if contact:
                    return self.abort_grasp('contact during alignment')
                return top - d['axis'] * max(d['h0'] - d['s'], 0.0), d['R']
            # 10/12/2026 14:20 (val11b: mouse and box closed with the real TCP 1.9-2.7 cm SIDEWAYS of the grasp point, a finger on the
            # mouse's top; dropped / closed empty): the last descend_wait_m only with the real TCP within hand_lateral_tol_m of the
            # grasp point's line; until then the descent waits there (the arm catches up sideways)
            lat_tol = getattr(self, 'lateral_tol', 0.0)
            if lat_tol > 0.0 and self.q is not None and d['h0'] - s_next < self.descend_wait_m:
                tcp_l = self.fk(self.q)[:3, 3]
                e_ = top - tcp_l
                e_ = lateral_error(e_ - (e_ @ d['axis']) * d['axis'], d['R'][:, 1], getattr(self, 'grasp_width', None), lat_tol, getattr(self, 'lateral_room', 0.0))
                lat = float(np.linalg.norm(e_))
                if lat > lat_tol and d.get('arriving'):
                    return self.abort_grasp('lost lateral alignment awaiting TCP arrival')
                if lat > lat_tol and contact:
                    return self.abort_grasp('contact during alignment')
                if lat > lat_tol and now - d.get('lat_t', now) < 2.0:
                    d['lat_t'] = d.get('lat_t', now)
                    return top - d['axis'] * max(d['h0'] - d['s'], 0.0), d['R']
                if lat > lat_tol:   # 10/12 16:55 (v19: closings 1.4-3.2 cm aside, empty / dropped): still aside after 1.5 s: again, not askew
                    return self.abort_grasp(f'{100 * lat:.1f} cm aside of the grasp point after 2 s')
            if T > 0.0:
                d['tau'] = tau
            if contact and not d.get('touch') and not (getattr(self, 'soft_first', False) and d.get('soft_hold')):
                # 10/12: touching (the object or the hand) on the way down: no further down, close here (the KUKA's force limit)
                rem = float(d['h0'] - d['s'])
                if self.q is not None:   # the REAL TCP's distance from the grasp point (the target can be down already, the arm held up or aside)
                    tcp_ = self.fk(self.q)[:3, 3]
                    rem = max(rem, float((d['g'] - tcp_) @ d['axis']), float(np.linalg.norm((top - tcp_) - ((top - tcp_) @ d['axis']) * d['axis'])))
                # 10/12/2026 13:40 (left-hand cup offers: a finger on the rim 5-7 cm over the grasp point, closed there on the rim's
                # edge, the cup dropped): touching more than hand_touch_high_m over the grasp point = on something else (the rim, the
                # hand): no closing there, back up and try again
                if rem > (getattr(self, 'touch_close', 0.0) or getattr(self, 'touch_high', 1e9)):
                    # 10/12/2026 16:00 (diag A: the can 0/2 and the box 1/2, a finger on the rim, up and down at the same spot until the
                    # 25 s were over): the contact's side from the force (it pushes the robot away from what it hit): the next descents
                    # 1 cm further that way, at most 2 cm (touch_shift, reset at HOME)
                    fh = np.r_[np.asarray(self.f_ext, float)[:2], 0.0]
                    if float(np.linalg.norm(fh)) > 1.0 and False:   # 10/12 16:30 off (v18: 20 shifts, the can still 0/4)
                        sh = getattr(self, 'touch_shift', np.zeros(3)) + 0.01 * fh / float(np.linalg.norm(fh))
                        n_ = float(np.linalg.norm(sh))
                        self.touch_shift = sh * min(1.0, 0.02 / max(n_, 1e-9))
                    self.get_logger().info(f'touch on the way down: {float(np.linalg.norm(self.f_ext)):.1f} N, {100 * rem:.1f} cm over the grasp point: not there, again '
                                           f'(next descents {100 * float(np.linalg.norm(getattr(self, "touch_shift", np.zeros(3)))):.1f} cm aside)')
                    return self.abort_grasp(f'touch {100 * rem:.0f} cm over the grasp point')
                d['touch'] = float(np.linalg.norm(self.f_ext))
                d['h0'] = d['s']
                self.get_logger().info(f'touch on the way down: {d["touch"]:.1f} N, {100 * rem:.1f} cm short: closing there')
            if not d.get('touch'):
                d['s'] = s_next
            if d['h0'] - d['s'] <= 0.0 and getattr(self, 'gripper_active', False):
                # FR3 (1/12): the Franka Hand closes when the REAL TCP is at the grasp point (the KUKA's passive gripper went on
                # pushing 3 cm, so the target's arrival was enough; a parallel gripper closed with the TCP still lagging behind
                # takes the object off centre: twin 1/12, the ball dropped). As the FR3 executor (TIGHT): within hand_close_tol_m
                # for hand_close_dwell_s, or anyway after hand_close_timeout_s.
                d['s'] = d['h0']
                d['at_t'] = d.get('at_t') or now
                tcp = self.fk(self.q)[:3, 3] if self.q is not None else None
                close_to = tcp is not None and float(np.linalg.norm(tcp - top)) <= self.hand_close_tol
                if d.get('touch'):   # 10/12: stopped by a touch: the TCP is where it can be, close now
                    close_to, d['in_t'] = True, d.get('in_t') or (now - self.hand_close_dwell)
                d['in_t'] = (d.get('in_t') or now) if close_to else None
                elapsed = now - d['at_t']
                extra = getattr(self, 'hand_arrival_extra', 0.0)
                if (extra > 0 and tcp is not None and 'arrival_sample' not in d
                        and self.hand_close_timeout - 0.1 <= elapsed < self.hand_close_timeout):
                    d['arrival_sample'] = (now, tcp.copy())
                settled = d['in_t'] is not None and now - d['in_t'] >= self.hand_close_dwell
                if not settled and elapsed < self.hand_close_timeout:
                    return top, d['R']
                if not self.hand_settled(now) or self.gripper_open(now) is not True:
                    return self.abort_grasp('Franka Hand opening unconfirmed')
                if tcp is None or not np.isfinite(tcp).all() or not np.isfinite(top).all():
                    return self.abort_grasp('missing TCP or grasp position')
                err = float(np.linalg.norm(tcp - top))
                # Only rescue an otherwise aborted approach. During the extension require
                # continuous alignment, fresh force feedback and the full position dwell.
                if extra > 0 and not d.get('touch') and (d.get('arriving') or err > self.touch_high):
                    gap = top - tcp
                    along = float(gap @ d['axis'])
                    aligned = float(np.linalg.norm(gap - along * d['axis'])) <= self.hand_close_tol
                    clear = (not d.get('soft_hold') and self.f_ext is not None and 0 <= now - self.f_ext_t < 0.1
                             and 0 < self.descend_force and np.linalg.norm(self.f_ext) < self.descend_force)
                    if d.get('arriving') or (along > 0.02 and aligned and clear):
                        if not (aligned and clear and elapsed < self.hand_close_timeout + extra):
                            return self.abort_grasp('TCP arrival no longer confirmed')
                        if not close_to and (along <= 0 or not _still_approaching(d, tcp, now)):
                            return self.abort_grasp('TCP stopped short of the grasp point')
                        if not settled:
                            if not d.get('arriving'):
                                self.get_logger().info(f'waiting for moving TCP, {1000 * along:.0f} mm short')
                            d['arriving'] = True
                            return top, d['R']
                # 10/12/2026 (tazza10z: closed by the timeout with the TCP 8.1 cm from the grasp point, held up on the rim / the hand; the
                # cup dropped): after the timeout, farther than hand_touch_high_m = not at the object: again, no closing in the air
                if not d.get('touch') and np.isfinite(err) and err > getattr(self, 'touch_high', 1e9):
                    # 12/12 (RT2/RT3, 6 of the 13 failures: the arm stopped 1.6-2.5 cm from the grasp point by a contact, never closed;
                    # the user on 5 of them: "if it had closed the fingers it would have taken it"): the miss split along the approach,
                    # along the closing direction (the closing fingers take it up) and across it (the pads' 2 cm width: not taken up)
                    e_ = top - tcp; Rg_ = np.asarray(d['R'], float); ax_ = Rg_[:, 2]
                    al_, cl_, sd_ = float(e_ @ ax_), float(e_ @ Rg_[:, 1]), float(e_ @ Rg_[:, 0])
                    self.get_logger().info(f'blocked: TCP {np.round(tcp, 3).tolist()} grasp {np.round(top, 3).tolist()}: {100 * al_:.1f} cm short along '
                                           f'the approach, {100 * cl_:.1f} cm along the closing, {100 * sd_:.1f} cm across it')
                    bc_ = getattr(self, 'block_close', 0.0)
                    if bc_ > 0.0 and err <= bc_ and abs(sd_) <= self.block_side and -0.02 <= al_ <= 0.02:
                        d['push'], d['grip_t'] = 0.0, now
                        if not self.hand_cmd(True, f'stopped {100 * err:.1f} cm from the grasp point, the object between the fingers'):
                            return self.abort_grasp('Franka Hand close unavailable')
                        self.rearm_wait, self.grip_t, self.last_fired = True, now, False
                        self.set_phase('GRIP', f'closing the Franka Hand where it stopped (TCP {100 * err:.1f} cm from the grasp point)')
                        return top, d['R']
                    return self.abort_grasp(f'TCP {100 * err:.0f} cm from the grasp point after {self.hand_close_timeout:.1f} s')
                d['push'], d['grip_t'] = 0.0, now
                if not self.hand_cmd(True, f'at the grasp point, TCP {100 * err:.1f} cm from it'):
                    return self.abort_grasp('Franka Hand close unavailable')
                self.rearm_wait, self.grip_t, self.last_fired = True, now, False
                self.set_phase('GRIP', f'closing the Franka Hand at the grasp point (TCP {100 * err:.1f} cm from it)')
                return top, d['R']
            if d['h0'] - d['s'] <= 0.0:
                d['push'] = 0.0
                d['z_top'], d['palm_push'] = float(top[2]), self.palm.copy()   # 19/11: see above (PUSH in x y only)
                self.tau0, self.peak_force = None if self.tau is None else self.tau.copy(), 0.0
                self.set_phase('PUSH')
        elif self.phase == 'PUSH':
            d['push'] += self.push_v * dt
            force = self.pad_force()
            # fired: stop here. Going on is what would bring the tips onto the hand
            fired = self.gripper_open(now) is False
            if d['push'] >= self.push_m or force >= self.force_limit or fired:
                d['grip_t'] = now
                why = 'fired' if fired else 'force limit' if force >= self.force_limit else 'end of the push, not seen firing'
                self.rearm_wait, self.grip_t = True, now  # 16/11: see params.py (rearm_wait) and targets.goal (late firing)
                self.last_fired = fired  # 12/11: a fired grasp is an object in the gripper for the give (see give_goal)
                self.set_phase('GRIP', f'{why}: pushed {100 * d["push"]:.1f} cm, peak force {self.peak_force:.1f} N')
        elif self.phase == 'GRIP' and getattr(self, 'gripper_active', False):
            # FR3: the hand closing; done when the fingers are still (closed on the object, or on nothing), at most grip_s
            if not self.hand_closed_cmd:
                return self.abort_grasp('Franka Hand close rejected')
            held = self.hand_holds(now)
            if held and getattr(self, 'hand_window', None) is not None:
                # A slow slide can span multiple settling intervals. Limit the
                # total excursion throughout the subsequent pre-lift dwell too.
                lo, hi = d.get('held_range', (self.hand_width, self.hand_width))
                lo, hi = min(lo, self.hand_width), max(hi, self.hand_width)
                d['held_range'] = lo, hi
                # 21/12: the allowed creep of the closed width, hand_window_tol_m (0.5 mm as before; 3 mm in the twin: 58/80 held
                # against 64/80, so not raised)
                if hi - lo > getattr(self, 'hand_window_tol', 0.0005):
                    held = None
            if held is None and now - d['grip_t'] >= self.hand_grip_s:
                opening = self.hand_cmd(False, 'no confirmation of closing')
                if opening and getattr(self, 'hand_abort_rise', 0.) > 0 and self.q is not None:
                    # A diagonal return can sweep the open fingers across the thumb.
                    self.abort_pose = (now, self.fk(self.q).copy())
                return self.abort_grasp('no confirmation from the Franka Hand')
            # The wrist also reacts to a blocked object. Reopen on high force
            # without inferring which surface was touched.
            pn = getattr(self, 'grip_pinch_n', 0.0)
            if (pn > 0.0 and self.f_ext is not None and 0.0 <= now - self.f_ext_t < 0.1
                    and now - d['grip_t'] <= getattr(self, 'grip_pinch_s', 0.6)
                    and float(np.linalg.norm(self.f_ext)) > pn):
                reason = f'external force during closing ({float(np.linalg.norm(self.f_ext)):.0f} N)'
                self.hand_cmd(False, reason)
                return self.abort_grasp(reason)
            if (held and getattr(self, 'grip_wide', 0.0) > 0.0 and getattr(self, 'grasp_width', None)
                    and self.hand_width > self.grasp_width + self.grip_wide):
                self.hand_cmd(False, f'closed at {1000 * self.hand_width:.0f} mm, the object there is {1000 * self.grasp_width:.0f} mm: on the hand')
                return self.abort_grasp(f'the fingers met the hand ({1000 * self.hand_width:.0f} mm, object {1000 * self.grasp_width:.0f} mm)')
            # 10/12/2026 (FR3 twin, the cup: grip_s 0.5 s is the KUKA's latch; the Franka Hand needs ~0.4 s from 8 cm at 0.1 m/s + the
            # 0.2 s settle: it lifted at 6-11 mm, still closing, read 'on nothing'): the Franka Hand's own limit, hand_grip_s
            # The dwell must be continuous, including when a grasp starts to slip.
            if not held:
                d.pop('held_t', None)
                d.pop('held_range', None)
            elif d.get('held_t') is None:
                d['held_t'] = now
            # 10/12/2026 (the user: "close, then give me the time to take the fingers off the handle"): closed on the object, still
            # hand_lift_after_s before the lift (the person lets go; a lift at once ripped the cup off a fist round its handle)
            if held is False or (held and now - d['held_t'] >= self.hand_lift_after_s):
                self.last_fired = bool(held)
                self.get_logger().info(f'Franka Hand closed: {"an object between the fingers" if held else "on nothing"}'
                                       f' ({1000 * (self.hand_width or 0.0):.1f} mm)')
                self.lift_goal = (self.p_t + self.lift_m * lift_dir(self, d), d['R'])
                self.set_phase('LIFT')
                return self.lift_goal
            return top, d['R']
        elif self.gripper_open(now) is False and not self.last_fired:
            # 12/11 lab: a push ended by the force limit (10.8 N at 0.8 cm) and the latch let go in the 0.5 s after: fired all the same
            self.last_fired = True
            self.get_logger().info('fired during the grip')
        elif now - d['grip_t'] >= self.grip_s or (self.last_fired and now - d['grip_t'] >= self.grip_fired_s):
            # 19/11 review: fired, staying pressed 0.5 s only pushed the claws onto the hand: up at once (grip_fired_s)
            self.lift_goal = (self.p_t + self.lift_m * lift_dir(self, d), d['R'])
            self.set_phase('LIFT')
            return self.lift_goal
        return top - d['axis'] * (max(d['h0'] - d['s'], 0.0) - d.get('push', 0.0)), d['R']

    def lift_dir(self, d):
        return lift_dir(self, d)

    def give_clamp(self, goal):
        """19/11 review (153604: 3 PRESENT of 4 with joint_3 = joint_4 = 0, the elbow straight, Jacobian's smallest singular value 0, the
        'force read' 85637 / 941257 N; give_reach 1.0 m stretched the arm): the give goal kept where the elbow stays bent, the shoulder (z
        give_shoulder_z) to the wrist (tool0 + give_wrist_m over the TCP, tool down) at most give_arm_max_m."""
        dz = float(goal[2]) + self.give_wrist - self.give_shoulder_z
        r_max = float(np.sqrt(max(self.give_arm_max ** 2 - dz * dz, 0.04)))
        r = float(np.linalg.norm(goal[:2]))
        if r > r_max:
            goal = goal.copy()
            goal[:2] *= r_max / r
        return goal

    def ext_force(self):
        """External force on the tool [N, base frame] from the change in the joint torques since tau0 (zeros without torques)."""
        if self.tau is None or self.tau0 is None or self.q is None:
            return np.zeros(3)
        qc = np.zeros(self.chain.n_joints)
        qc[self.cols] = self.q
        J = self.chain.jacobian(qc)[:, self.cols]
        return _dls_force(J, self.tau - self.tau0)[:3]

    # The gripper's state from the two cameras (nodes/gripper_state.py) and the world state built on it.
    def depth_med(self, now, win=0.5):
        """25/11: median D405 depth in the gripper over the last win s (>= 5 frames), None without it."""
        px = [v for t, v in (getattr(self, 'grip_px', None) or []) if now - t <= win and v >= 0]
        n = self.nf(5) if hasattr(self, 'nf') else 5
        return float(np.median(px)) if px and len(px) >= n else None

    def depth_sure(self, now):
        """25/11: the gripper depth clearly full (>= depth_sure_px) and the D405 not seeing a hand HOLDING an object there ('held' in
        < 40 % of its frames), nor the D455 the person's hand holding one: 120218 at 12:05:30, the cup still in the user's hand right under the gripper gave 9530 px with the D405
        'held' in 10 of 13 frames ('Got it' with nothing in the gripper); the mandarin in the gripper (114355) 5600 px, no 'held'."""
        dm = self.depth_med(now)
        if dm is None or dm < getattr(self, 'depth_sure_px', 4500.0):
            return False
        st = [s_ for t, s_, _ in getattr(self, 'd405_raw', []) if now - t <= 0.5]
        if st and sum(1 for s_ in st if s_ == 1) >= 0.4 * len(st):
            return False
        # The D455 sees the person's hand still holding an object: the depth under the gripper is that object, not one in it.
        h4 = [s_ for t, s_ in getattr(self, 'd455_hist', []) if now - t <= 1.0]
        return not (len(h4) >= 5 and sum(1 for s_ in h4 if s_ == 1) >= 0.4 * len(h4))

    def depth_empty(self, now, win=1.0):
        """24/11: the D405 depth in the gripper says the object left: in the last 6 s the gripper showed an object clearly (90th percentile
        >= 2 x gripper_empty_px: 20000-47000 px in 100910) and over the last win s >= 80 % of >= 10 samples are under gripper_empty_px
        (empty 1200-2058 px). A small object (a key) never reaches the reference: the rule says nothing there. Text for the log, or None.
        (A 'D405 object at the pad' guard was tried first: when the person takes it, the object in the hand IS at the pad.)"""
        allpx = [v for t, v in (getattr(self, 'grip_px', None) or []) if now - t <= 6.0 and v >= 0]
        px = [v for t, v in (getattr(self, 'grip_px', None) or []) if now - t <= win and v >= 0]
        if not px or len(px) < self.nf(10) or sum(1 for v in px if v < self.empty_px) < 0.8 * len(px):
            return None
        ref = float(np.percentile(allpx, 90))
        if ref < 2.0 * self.empty_px:
            return None
        return f'the gripper depth says empty ({int(np.median(px))} px over {win:.0f} s, {int(ref)} px with the object)'

    def depth_full(self, now):
        """24/11: the D405 depth in the gripper says an object over the last 0.5 s (median >= verdict_px of >= 8 frames) and the D405 does
        not see a hand holding an object there ('held' in < 40 % of its frames: a hand under the gripper also fills it, 171304)."""
        px = [v for t, v in (getattr(self, 'grip_px', None) or []) if now - t <= 0.5 and v >= 0]
        if not px or len(px) < self.nf(8) or float(np.median(px)) < self.verdict_px:
            return False
        st = [s for t, s, _ in getattr(self, 'd405_raw', []) if now - t <= 0.5]
        return not st or sum(1 for s in st if s == 1) < 0.4 * len(st)

    def pad_near(self, now, win):
        """D405 objects within pad_obj_m of the pad in the last win s (0 without the joints)."""
        if self.q is None:
            return 0
        pad = self.fk(self.q)[:3, 3]
        return sum(1 for t, p in getattr(self, 'recent_objs', []) if now - t <= win and float(np.linalg.norm(p - pad)) <= self.pad_obj_m)

    def pad_object(self, now):
        """Pad witness, independent of the gripper nets: in the last second >= pad_obj_n D405 objects within pad_obj_m of the pad,
        with the D405 hold status not 'held' in >= 60 % of its frames. A missed grasp leaves the object in the hand ('held')."""
        if self.q is None:
            return False
        pad = self.fk(self.q)[:3, 3]
        near = sum(1 for t, p in getattr(self, 'recent_objs', []) if now - t <= 1.0 and float(np.linalg.norm(p - pad)) <= self.pad_obj_m)
        st = [s for t, s, _ in getattr(self, 'd405_raw', []) if now - t <= 1.0]
        free = sum(1 for s in st if s in (2, 3))
        return near >= self.nf(self.pad_obj_n) and len(st) >= self.nf(self.pad_obj_n) and free >= 0.6 * len(st)

    def object_elsewhere(self, now, use_d455=False):
        """24/11 lab (100910, the user: "I took it and it still believed it had the object in the gripper: it must be reliable"): the gripper
        estimator said 'object in it' from 147 to 219 s while the two other views said the object was in the hand: the D405 depth in the
        gripper at 1590-1960 px once the hand left (empty gripper; with an object 3300-20000 px), the D455 seeing the object in the person's
        hand 15-26 frames a second from 160 s, the hand 30+ cm from the gripper. Either says where the object is: (why) or None."""
        why = self.depth_empty(now)
        if why is not None:
            return why
        if not use_d455:
            return None
        h = [s for t, s in getattr(self, 'd455_hist', []) if now - t <= 1.0]
        far = self.palm is not None and float(np.linalg.norm(self.palm - self.p_t)) > 0.25
        if far and sum(1 for s in h if s == 1) >= self.elsewhere_d455_n:
            return f'the D455 sees the object in the hand ({sum(1 for s in h if s == 1)} frames in 1 s, the hand {100 * float(np.linalg.norm(self.palm - self.p_t)):.0f} cm from the gripper)'
        return None

    def on_belief(self, msg):
        now = self.now()
        a, o = int(msg.data[0]), int(msg.data[1])
        # 24/11: the gripper looked at (depth in it, D455 around it) from the GRIP to the verdict's deadline, whatever calls the verdict
        g_ = getattr(self, 'grip_t', None)
        if (g_ is not None and hasattr(self, 'check_pub') and 0.0 <= now - g_ <= getattr(self, 'bel_verdict_s', 2.5) + 0.5
                and now - getattr(self, 'check_pub_t', -1e9) >= 0.1):
            self.check_pub.publish(Bool(data=True))
            self.check_pub_t = now
        # 24/11: the estimator's 'object in it' overruled by the depth / the D455 (object_elsewhere) until it says empty itself or a new grasp
        g_now = getattr(self, 'grip_t', None)
        veto = getattr(self, 'bel_veto', None)
        if veto is not None and (o == 0 or (g_now is not None and g_now > veto)):
            self.bel_veto = veto = None
        if o == 1 and a == 0 and veto is None and self.phase in ('HOME', 'STOP', 'RETURN', 'OFFER', 'PRESENT'):
            # Only the gripper's own evidence (nets, its depth, a pull) says the object left it; the D455's 'object in a hand' is not
            # trusted for the gripper's content (it vetoed real holds).
            why = self.object_elsewhere(now)
            if why is not None:
                self.bel_veto = veto = now
                self.get_logger().warn(f'gripper state: the nets say an object in the gripper but {why}: the gripper is empty')
        if veto is not None:
            o = 0
        # Pad witness: the D405 object hanging at the pads for pad_obj_s with the gripper fired = held, whatever the nets (not in
        # a give). Latched until a re-arm, 1.5 s without it, or a give taken; counts only after a GRIP since the last give / re-arm
        # (else the person's hand under the pads fired it).
        if self.phase == 'RELEASED' or a == 1:
            self.pad_block_t = now
        g_last = getattr(self, 'grip_t', None)
        grasped_since = g_last is not None and g_last > getattr(self, 'pad_block_t', -1e9)
        lat = getattr(self, 'pad_latch', False)
        if lat and (a == 1 or self.phase == 'RELEASED' or self.pad_near(now, 1.5) == 0 or not grasped_since):
            self.pad_latch = lat = False
            self.pad_obj_since = None
        if a == 0 and o == 0 and not lat and grasped_since and self.phase not in ('OFFER', 'PRESENT', 'RELEASED') and self.pad_object(now):
            self.pad_obj_since = getattr(self, 'pad_obj_since', None) or now
            if now - self.pad_obj_since >= self.pad_obj_s:
                self.get_logger().warn('gripper state: the gripper nets say empty, but the D405 sees the object hanging at the pads '
                                       '(no hand holding it): object in the gripper')
                self.pad_latch = lat = True
        elif not lat and not self.pad_object(now):
            self.pad_obj_since = None
        if lat and a == 0:
            o = 1
        prev = getattr(self, 'bel', None)
        self.bel = (now, a, o)
        g = getattr(self, 'grip_t', None)
        if o and g is not None and now > g and getattr(self, 'bel_held_t', -1e9) < g:
            self.bel_held_t = now
            self.get_logger().info(f'gripper state: object in the gripper {now - g:.1f} s after the grasp')
        # The cameras see an object in the fired gripper for 1 s and the follow does not know it holds one (an unregistered
        # grasp, an object put in by hand): it holds it, ready to give.
        if o == 1 and a == 0:
            self.bel_obj_since = getattr(self, 'bel_obj_since', None) or now
            if (not self.holding and now - self.bel_obj_since >= 1.0 and self.phase in ('HOME', 'STOP', 'RETURN')):
                self.give_on, self.holding, self.last_fired, self.give_verified, self.grasp_on = True, True, True, True, False
                self.given_empty, self.rearm_wait = False, False
                self.get_logger().info('gripper state: an object in the gripper: holding it, ready to give it')
        else:
            self.bel_obj_since = None
        if prev is not None and prev[2] == 1 and o == 0:
            self.bel_out_t = now
            if self.holding and self.phase not in ('OFFER', 'PRESENT', 'RELEASED'):
                # out of the gripper outside a give (taken back at home, dropped): nothing held any more
                self.holding, self.given_empty, self.give_verified = False, True, False
                if self.give_on:   # as a give that found nothing in the gripper: back to the task
                    self.give_on, self.grasp_on, self.gave, self.done_t = False, self.base_task == 'grasp', False, now
                self.get_logger().warn('gripper state: the object left the gripper (outside a give): nothing to give')

    def after_lift(self, now):
        """20/11 (the user: "grasp, it tries, it closes but the object does not stay in: 'missed it', re-arm and try again; it goes down, does
        not take it and the gripper is still armed: 'missed it' and keep grasping, following the object, try again"): at the top of the LIFT,
        with the gripper state from the cameras: 'wait' (no verdict yet, the arm stays up), 'held' (home, then the give), 'retry' (missed,
        the gripper still armed: back to FOLLOW over the hand, the grasp goes on), 'rearm' (missed with the gripper fired: home, the re-arm
        latch, the grasp starts again by itself once re-armed). None without the estimator (as before: home)"""
        if self.belief(now) is None:
            return None
        v = self.grasp_verdict(now)
        if v is None:
            return 'wait'
        b = self.belief(now)
        self.last_fired = b[1] == 0 or getattr(self, 'occluded_held_g', None) == getattr(self, 'grip_t', None)   # the cameras' state, for the sentence ('I missed it. Rearm the gripper.' / '... I'll try again.')
        self.say_result(v)
        if v == 'held':
            return 'held'
        if v == 'missed' and b[1] == 1:   # never fired: still armed, nothing to re-arm
            self.rearm_wait = False
            self.descend, self.settle_since, self.grasp = None, None, None
            self.search_said_t = now   # no "looking for a grasp" right after "I missed it"
            self.set_phase('FOLLOW', 'grasp missed, the gripper still armed: trying again')
            self.retry_t = now   # 12/12 grasp_retry_grace_s
            self.retries = getattr(self, 'retries', 0) + 1
            if getattr(self, 'retry_grace', 0.0) > 0.0:
                # 12/12 (RP5 trial 1: 'hand object -> empty' already in the LIFT, the gripper over the hand; the 'gone' clock ran out 3 s
                # after the retry, before the D405 saw the object again from the standoff): the clock starts again at the retry
                self.hold_zero_t = None
            if getattr(self, 'retry_grace', 0.0) > 0.0 and getattr(self, 'gc', None) is not None:
                # 12/12 (the user: "after a failed grasp simply back to FOLLOW, to the standoff where the D405 sees well"): the missed
                # grasp is dropped, the next commit comes from what the grasp node sees from the standoff
                self.gc.reset()
            return 'retry'
        # Fired and empty, or missed with the gripper fired: NOTHING is held, so no give starts and no fallback confirms one.
        self.holding, self.given_empty = False, True
        self.rearm_wait = True
        return 'rearm'

    WHY_HOME = {'far': 'Please come a little closer.', 'no hand': "I can't see your hand.", 'not out': 'Hold your hand out towards me.',
                'no object': "I see your hand, but I can't see an object in it.", 'empty': 'Your hand looks empty to me.'}

    def why_home(self, now, why):
        """20/11 (the user: "when I hold the object in front of the cameras and it does not start, say why, briefly"): at HOME with a
        follow / grasp command given, the reason it stays, said once it has held for why_home_s (again only if it changes, or after
        why_home_repeat_s). Without a command in the last why_home_cmd_s, 'I can't see your hand' is not said (nobody is there)"""
        # The reason counts from this stay at HOME, and 'no object' not before 3 s after the object went.
        if getattr(self, 'why_phase_t', None) != self.phase_t:
            self.why_phase_t, self.why_k = self.phase_t, None
        if why == 'no object' and now - self.gone_t < 3.0:
            return
        if why != getattr(self, 'why_k', None):
            self.why_k, self.why_t = why, now
            return
        recent_cmd = now - self.cmd_t <= self.why_home_cmd_s
        if why == 'no hand' and not recent_cmd:
            return
        if not recent_cmd and not self.present:
            return
        if now - self.why_t < self.why_home_s:
            return
        last = getattr(self, 'why_said', (None, -1e9))
        if (last[0] != why and now - last[1] > 3.0) or now - last[1] > self.why_home_repeat_s:
            self.why_said = (why, now)
            self.get_logger().info(f'at home: {why} ({self.evidence_text(now)})')
            self.say_pub.publish(String(data=self.WHY_HOME[why]))
            # 27/11 (the user: "when I say grasp and I am a bit far, it can also say no with the gripper"): the head shake once
            # per command, right after it, from HOME
            if (why == 'far' and recent_cmd and self.phase == 'HOME' and self.home is not None
                    and getattr(self, 'far_shake_cmd_t', None) != self.cmd_t):
                self.far_shake_cmd_t = self.cmd_t
                self.shake_step, self.shake_t, self.shake_base, self.shake_resume = 0, now, None, None
                self.set_phase('SHAKE', 'the hand too far')

    def search_talk(self, now):
        """20/11 (the user: "tell the operator what is happening while it is over the object looking for a grasp"): once per approach
        'I'm looking for a safe way to grasp it.'; no grasp for search_quiet_s with the object there and the hand still: 'I can't find a safe
        grasp. Please move your hand a little.' (at most every search_repeat_s)."""
        if self.phase != 'FOLLOW' or now - self.last_object_t > 0.5:
            return
        # 20/11 (the user's note, 162429 at 159 s: "'Okay, I will take it' and at once 'I'm looking for...': too much, wait 3 s")
        if now - self.cmd_t < 3.0:
            return
        if getattr(self, 'search_start_t', None) is None or now - getattr(self, 'search_seen_t', -1e9) > 3.0:
            self.search_start_t = now       # a new approach (or the object back after 3 s)
            self.search_nogrip_t = now
        self.search_seen_t = now
        if now - getattr(self, 'search_said_t', -1e9) > self.search_repeat_s and now - self.search_start_t >= 0.5:
            if getattr(self, 'search_said_for', None) != self.search_start_t:
                self.search_said_for, self.search_said_t = self.search_start_t, now
                self.say_pub.publish(String(data="I'm looking for a safe way to grasp it."))
                return
        # "No safe grasp" only with hand and object about still for 5 s without a grasp; any grasp or motion restarts the 5 s.
        if self.grasp_fresh(now) or not self.is_still:
            self.search_nogrip_t = now
        elif (now - self.search_nogrip_t >= self.search_quiet_s and now - getattr(self, 'search_said_t', -1e9) > self.search_repeat_s):
            self.search_said_t = now
            self.say_pub.publish(String(data="I can't find a safe grasp. Please move your hand a little."))

    def belief(self, now, max_age=0.5):
        """(t, armed, object) of the gripper state estimator, None when it does not run / is stale."""
        b = getattr(self, 'bel', None)
        return None if b is None or now - b[0] > max_age else b

    def grasp_verdict(self, now):
        """25/11 lab (105632 at 167 s, the user: "it slipped, the gripper closed and empty, and it said got it; then give me: rightly
        nothing"): 'held' is said only when the world state agrees. The gripper depth (3075 px: the hand right under the gripper) gave a
        'held' with the world state closed and EMPTY since the snap. Such a 'held' waits: the world state turning closed_object confirms
        it (192004 at 201 s: same depth, the nets saw the object 2 s later and it was given), still closed_empty at bel_verdict_s +
        world_confirm_s = 'lost'. Every other verdict as before."""
        w = getattr(self, 'world', None) if getattr(self, 'world_seen_belief', False) else None
        g = getattr(self, 'grip_t', None)
        if g is not None and w is not None and getattr(self, 'verdict_wait_g', None) == g:
            # waiting on the world state (below): only it decides now, not a flicker of the nets in between
            if w.get('gripper') == 'closed_object' or self.depth_sure(now):
                self.get_logger().info('grasp verdict: the world state / the gripper depth sees the object in the gripper: held')
                return 'held'
            if now - g >= self.bel_verdict_s + getattr(self, 'world_confirm_s', 3.0):
                self.get_logger().info('grasp verdict: held by the depth / D455 only, the world state closed and empty: lost')
                return 'lost'
            return None
        v = self.grasp_verdict_sensors(now)
        # A gripper depth clearly full (>= depth_sure_px) is the object, whatever the nets say.
        if v == 'held' and self.depth_sure(now):
            return v
        if v == 'held' and w is not None and g is not None and w.get('gripper') == 'closed_empty':
            self.verdict_wait_g = g
            if now - g >= self.bel_verdict_s + getattr(self, 'world_confirm_s', 3.0):
                self.get_logger().info('grasp verdict: held by the depth / D455 only, the world state closed and empty: lost')
                return 'lost'
            self.get_logger().info('grasp verdict: held by the depth / D455 only, the world state closed and empty: waiting',
                                   throttle_duration_sec=1.0)
            return None
        return v

    def covered_held(self, now, g):
        """1/12 (152319, the user: "the object covered the whole D405 view, it went dark: like that it has the object in the gripper";
        "only when the D405 is practically all dark: an object fallen to the floor must not count"): the gripper nets cannot see the
        claws behind the object and stay 'armed'. From occluded_from_s after the GRIP (the arm up) to the verdict, the D405 view covered
        (depth missing or < 10 cm, gripper_state's /handover/gripper_covered) in at least covered_frac of the view in every frame,
        AND the D455 seeing the person's hand EMPTY (object in < 20 % of >= 5 frames) = held, fired. A fallen object leaves the view
        open. The D455's own look at the gripper is not used (in the misses it read the object still in the hand under it)."""
        a = g + getattr(self, 'occluded_from_s', float('inf'))
        cov = [v for t, v in getattr(self, 'cov_hist', []) if t >= a]
        hand = [x[1] for x in getattr(self, 'd455_frames', []) if x[0] >= a]
        if len(cov) < 5 or len(hand) < 5:
            return False
        frac = sum(hand) / len(hand)
        if min(cov) >= getattr(self, 'covered_frac', float('inf')) and frac < 0.2:
            self.occluded_held_g = g
            self.get_logger().info(f'grasp verdict: the D405 view covered ({100 * min(cov):.0f} % at least) and the D455 sees the hand '
                                   f'empty ({100 * frac:.0f} % object): held (the gripper nets cannot see the claws)')
            return True
        return False

    def grasp_verdict_sensors(self, now):
        """'held' / 'missed' from 1 to 3 s after the GRIP, None while it cannot tell. The D455 on the person's hand after the lift
        says it best: held = that hand EMPTY with the gripper depth full; missed = the object STILL IN THE HAND. Without the D455
        seeing the hand: the gripper depth alone, >= verdict_px."""
        g = getattr(self, 'grip_t', None)
        b = self.belief(now)
        if g is not None and b is not None:   # 20/11: the object in the gripper decides, fired or not (wedged)
            # Verdict: held once the object is in the gripper for bel_hold_s (0.8 s); missed if it was in and went out (slipped);
            # at bel_verdict_s (2.5 s) whatever the joint state says.
            seen = getattr(self, 'bel_held_t', -1e9)
            # During the verdict the gripper is looked at (gripper_check); the depth full (>= verdict_px) for bel_hold_s with no hand
            # holding it = held as well.
            if now - g <= self.bel_verdict_s + 0.5 and now - self.check_pub_t >= 0.1:
                self.check_pub.publish(Bool(data=True))
                self.check_pub_t = now
            full = self.depth_full(now)
            self.depth_full_t = (getattr(self, 'depth_full_t', None) or now) if full else None
            # held only with the gripper fired; 'lost' = fired and empty; 'missed' = never fired.
            fired = b[1] == 0
            if fired and seen > g and b[2] == 1 and now - seen >= self.bel_hold_s:
                return 'held'
            if fired and self.depth_full_t is not None and now - self.depth_full_t >= self.bel_hold_s:
                self.get_logger().info('grasp verdict: the gripper depth says an object in it (the nets did not): held')
                return 'held'
            if seen > g and b[2] == 0 and getattr(self, 'bel_out_t', -1e9) > seen:
                return 'lost' if fired else 'missed'   # in it, then out (slipped)
            if now - g >= self.bel_verdict_s:
                if not fired and self.covered_held(now, g):
                    return 'held'
                if not fired:
                    return 'missed'
                g4 = [v for t, v in getattr(self, 'g455_hist', []) if now - t <= 0.7]
                d455 = len(g4) >= 5 and sum(g4) >= 0.5 * len(g4)
                return 'held' if (b[2] == 1 or full or d455) else 'lost'
            return None
        if g is None or now - g < 1.0:
            return None
        h = [s for t, s in getattr(self, 'd455_hist', []) if g + 1.0 <= t <= g + 3.0]
        held, empty = sum(1 for s in h if s == 1), sum(1 for s in h if s == 2)
        px = [v for t, v in self.grip_px if t >= g + 1.0] if self.grip_px else []
        px_med = float(np.median(px)) if len(px) >= self.nf(5) else None
        # A passive gripper that did not fire holds nothing: not fired + fingers armed in >= 90 % of the frames since g + 1 s = missed.
        fh = [f for t, f in getattr(self, 'fing_hist', []) if t >= g + 1.0]
        if not self.last_fired and len(fh) >= self.nf(10) and sum(fh) >= 0.9 * len(fh):
            return 'missed'
        g4 = [v for t, v in getattr(self, 'g455_hist', []) if t >= g + 1.0]   # the D455 looking at the gripper (d455_object.gripper_look)
        g4_yes = len(g4) >= 5 and sum(g4) >= 0.5 * len(g4)
        if held >= 3 and empty < 5:
            return 'missed'   # the object still in the person's hand: whatever the gripper looks like
        if (empty >= 10 and held <= 5) or g4_yes:
            return 'held'
        if now - g < 3.0:
            return None
        if px_med is not None:
            return 'held' if px_med >= self.verdict_px else 'missed'
        return 'held' if self.last_fired else 'missed'

    def say_result(self, r):
        if r == 'missed' and self.last_fired:   # 24/11: fired and empty is LOST (re-arm), whichever rule called it
            r = 'lost'
        if getattr(self, 'result_said', None) != getattr(self, 'grip_t', None):
            self.result_said = getattr(self, 'grip_t', None)
            self.last_result = (r, self.result_said)
            self.result_pub.publish(String(data=r + ('|fired' if self.last_fired else '')))
            self.get_logger().info(f'grasp result: {r}' + (' (the object is no longer in the Franka Hand)' if r == 'lost' else
                                                            ' (no object held)' if r == 'missed' else ''))

    def hand_busy(self, now, grip, latch=True):
        """1/12: the person's hand holds an object (not the gripper's): D455 object frames away from the gripper (> 0.15 m) in at least
        give_busy_frac of the D455 hand frames of the last 1.5 s (at least 8 frames); latched for give_busy_hold_s."""
        frames = sum(1 for x in self.d455_frames if now - x[0] <= 1.5)
        hits = sum(1 for t, c in self.give_hits if now - t <= 1.5 and c is not None and float(np.linalg.norm(c - grip)) > 0.15)
        if frames >= 8 and hits >= self.give_busy_frac * frames:
            self.give_busy_t = now
            return True
        return latch and now - getattr(self, 'give_busy_t', -1e9) <= self.give_busy_hold

    def taken_now(self, now):
        """The object out of the gripper and in the person's hand (see give_goal, OFFER / PRESENT), over the last 0.7 s."""
        b = self.belief(now)
        # A gripper depth clearly full = not taken, whatever the nets say.
        if self.depth_sure(now):
            return False
        if b is not None:   # 20/11: the object left the gripper (in this give, or just before it): taken
            if now - self.phase_t >= 0.3 and b[2] == 0 and getattr(self, 'bel_out_t', -1e9) >= getattr(self, 'give_start_t', -1e9) - 1.0:
                self.taken_why = 'the gripper state: the object out of the gripper'
                return True
            # Taken: the gripper depth empty for 1 s (the nets alone kept 'object' after a take).
            why = self.depth_empty(now) if now - self.phase_t >= 0.5 else None
            self.taken_why = why or 'the gripper empty, the D455 sees the object in the hand'
            return why is not None
        self.grip_px = [x for x in self.grip_px if now - x[0] <= 6.0]
        if now - self.phase_t < 0.5:
            return False
        g4 = [v for t, v in getattr(self, 'g455_hist', []) if now - t <= 0.7]
        px = [v for t, v in self.grip_px if now - t <= 0.7 and v >= 0] if self.grip_px else []
        empty_gr = (len(g4) >= 5 and sum(g4) <= 0.2 * len(g4)) or (len(px) >= self.nf(5) and float(np.median(px)) < 0.5 * self.verdict_px)
        h = [s for t, s in getattr(self, 'd455_hist', []) if now - t <= 0.7]
        in_hand = sum(1 for s in h if s == 1) >= 3
        return empty_gr and in_hand

    def give_goal(self, now):
        home_p, home_R = self.home
        fresh = self.hand_fresh(now) and self.palm is not None
        # the force on the tool once per second (calibration: noise at rest, a real pull), from the torques when the arm got still at home
        if self.phase == 'HOME' and self.tau0 is None and self.tau is not None and now - self.phase_t > 2.0:
            self.tau0 = self.tau.copy()
        if self.phase in ('HOME', 'PRESENT'):
            F = self.ext_force()
            dt_ = (self.tau - self.tau0) if self.tau is not None and self.tau0 is not None else np.zeros(len(JOINTS))
            sv = '-'
            if self.q is not None:
                qc = np.zeros(self.chain.n_joints)
                qc[self.cols] = self.q
                sv = np.round(np.linalg.svd(self.chain.jacobian(qc)[:3, self.cols], compute_uv=False), 2).tolist()
            self.get_logger().info(f'give {self.phase}: tool force {np.linalg.norm(F):.1f} N {np.round(F, 1).tolist()}, joint torque change '
                                   f'{np.round(dt_, 2).tolist()} Nm, J sv {sv}', throttle_duration_sec=0.5)
        if self.phase == 'HOME' and self.give_check and not self.give_verified:
            # 12/11: the object in the gripper first (see params: give_check_object)
            self.give_check_t0 = now if self.give_check_t0 is None else self.give_check_t0
            # 10/12 (FR3): the Franka Hand knows: closed and settled wider than an empty close = the object is in it
            if getattr(self, 'gripper_active', False) and self.hand_holds(now) is True:
                self.give_verified = True
                self.get_logger().info('object in the gripper (Franka Hand fingers): give')
                return home_p, home_R
            # 19/11: the D455 / depth verdict first (grasp_verdict); the older tests below only once it cannot tell
            v = self.grasp_verdict(now)
            if v is None and now - getattr(self, 'grip_t', -1e9) < 3.0:
                if now - self.check_pub_t >= 0.1:
                    self.check_pub.publish(Bool(data=True))
                    self.check_pub_t = now
                return home_p, home_R
            # 24/11 evening (175418): 'lost' (fired and empty) is no give either; it fell through to the fired-gripper fallback below
            if v in ('missed', 'lost'):
                self.say_result(v)
                self.get_logger().warn(f'grasp {v} (the D455 sees the object still in the hand / nothing in the gripper): no give, back to '
                                       + self.base_task)
                self.give_failed_t = now
                self.give_on, self.grasp_on, self.gave, self.done_t = False, self.base_task == 'grasp', False, now
                self.holding, self.give_check_t0 = False, None
                return home_p, home_R
            if v == 'held':
                self.give_verified = True
                self.say_result('held')
                self.get_logger().info('object in the gripper (grasp verdict): give')
                return home_p, home_R
            if now - self.check_pub_t >= 0.1:
                self.check_pub.publish(Bool(data=True))
                self.check_pub_t = now
            if self.q is not None:
                pad = self.fk(self.q)[:3, 3]
                near = [x for x in self.recent_objs if now - x[0] <= 1.0 and float(np.linalg.norm(x[1] - pad)) <= self.give_check_m]
                seen = [float(np.linalg.norm(x[1] - pad)) for x in self.recent_objs if now - x[0] <= 1.0]
                self.get_logger().info(f'gripper check: {len(seen)} D405 objects in 1 s, nearest to the pad '
                                       f'{100 * min(seen):.0f} cm' if seen else 'gripper check: no D405 object in 1 s', throttle_duration_sec=1.0)
                self.grip_px = [x for x in self.grip_px if now - x[0] <= 1.0]
                full = [x for x in self.grip_px if x[1] >= self.give_check_px]
                if self.grip_px:
                    self.get_logger().info(f'gripper check, depth: {len(full)}/{len(self.grip_px)} frames over {self.give_check_px} px '
                                           f'(last {self.grip_px[-1][1]})', throttle_duration_sec=1.0)
                if len(near) >= self.nf(self.give_check_n) or len(full) >= self.nf(self.give_check_n):
                    self.give_verified = True
                    self.get_logger().info(f'object in the gripper (D405: {len(near)} objects at the pad, {len(full)} depth frames): give')
                # A grasp that fired is the object in the gripper unless the depth test says it is empty (YOLO does not see an object
                # hanging from the gripper).
                no_ref = len(self.grip_px) >= self.nf(5) and all(x[1] < 0 for x in self.grip_px)
                empty = len(self.grip_px) >= self.nf(10) and all(0 <= x[1] < self.give_check_px for x in self.grip_px)
                # Only passive fingers can latch late. An empty Franka Hand also reports closed.
                passive = not getattr(self, 'gripper_active', False)
                if passive and not self.last_fired and self.gripper_open(now) is False:
                    self.last_fired = True
                    self.get_logger().info('gripper seen closed at home')
                # Never against the gripper state that saw the object leave (given_empty).
                if (passive and not self.give_verified and self.last_fired and not empty and not self.given_empty
                        and (no_ref or now - self.give_check_t0 > 1.0 and not self.grip_px)):
                    self.give_verified = True
                    self.get_logger().info('object in the gripper (the grasp fired' + (', no gripper reference for the depth test' if no_ref else '')
                                           + '): give')
            if not self.give_verified:
                if now - self.give_check_t0 > self.give_check_s:
                    self.give_check_t0 = None
                    if self.give_after_grasp:
                        self.say_result('missed')
                        self.get_logger().warn('no object seen in the gripper: no give, back to ' + self.base_task)
                        self.give_failed_t = now  # 16/11: see the late firing in targets.goal
                        self.give_on, self.grasp_on, self.gave, self.done_t = False, self.base_task == 'grasp', False, now
                        self.holding = False
                    else:
                        self.get_logger().warn('no object seen in the gripper: nothing to give', throttle_duration_sec=5.0)
                return home_p, home_R
        if self.phase == 'HOME':
            # The receiver: an open hand in reach with nothing in it by the D455; a D455 positive counts only for an object away from
            # the gripper (> 0.15 m from the TCP and under it).
            grip = self.p_t - np.array([0.0, 0.0, 0.07])
            # A spoken give means the hand is empty (no test for give_cmd_s); otherwise the hand is "not empty" by hand_busy.
            # 1/12 (133932: three offers to a hand holding another object): "busy" = the D455 sees an object in the hand in at least
            # give_busy_frac of its hand frames over 1.5 s (20 frames in 1 s needed ~every frame at 21 Hz, and the detection
            # flickers), latched for give_busy_hold_s.
            busy = self.hand_busy(now, grip)
            empty = not busy or now - self.give_cmd_t <= self.give_cmd_s
            # An empty hand in reach for give_wait_s is enough (no reach-out gesture needed); a receiving hand up to give_reach_m
            # (1 m) starts the offer, the arm goes as far as it can.
            far_ok = (fresh and self.palm is not None and float(np.linalg.norm(self.palm[:2])) <= self.give_reach and self.palm[2] >= self.min_z)
            # A palm under give_min_z is not believed for an offer.
            low = self.palm is not None and self.palm[2] < self.give_min_z
            # 1/12: the user's hand in reach with another object in it: ask once (every 10 s) to put it down first
            if fresh and (self.present or far_ok) and busy and not low and now - self.give_cmd_t > self.give_cmd_s:
                self.busy_seen_t = getattr(self, 'busy_seen_t', None) or now
                if now - self.busy_seen_t >= 1.0 and now - getattr(self, 'busy_said_t', -1e9) >= 10.0:
                    self.busy_said_t = now
                    self.phase_pub.publish(String(data='HOME|hand busy: another object in the hand, put it down first'))
                    self.get_logger().info('give waits: the hand holds another object (asked to put it down)')
            else:
                self.busy_seen_t = None
            if fresh and (self.present or far_ok) and empty and not low:
                self.give_in_reach_t = self.give_in_reach_t or now
            else:
                self.give_in_reach_t = None
            # A give just asked (give_cmd_s) with the hand already in reach goes at once (the 2 s wait at HOME is for a HOME reached
            # by itself); only the first offer after the command.
            first = self.give_cmd_t > getattr(self, 'give_offer_t', -1e9)
            settle = 0.0 if (now - self.give_cmd_t <= self.give_cmd_s and first) else 2.0
            if (self.give_in_reach_t is not None and now - self.give_in_reach_t >= self.give_wait
                    and now - self.phase_t > settle):
                self.give_offer_t, self.give_in_reach_t = now, None   # 22/11: the next offer needs the hand in reach for give_wait again
                self.give_goal_p, self.give_still_t = None, None
                self.give_palm_ok = None  # 16/11: the last good palm of this offer only
                self.set_phase('OFFER', 'an empty hand reaching out')
            return home_p, home_R
        # Taken in OFFER or PRESENT: the gripper empty by both cameras and the D455 seeing the object in the person's hand.
        # Checked first, for both phases.
        if self.phase in ('OFFER', 'PRESENT'):
            if now - self.check_pub_t >= 0.1:
                self.check_pub.publish(Bool(data=True))
                self.check_pub_t = now
            # 10/12: with the force release the Franka Hand still closed means not taken (the cameras' tests are for the KUKA's latch)
            # 13/12: with the release by force and the Franka Hand the force and the fingers decide: the cameras' 'taken' (the twin R2A5:
            # a ball called out of the gripper during OFFER, released over nothing) only without them
            if not (getattr(self, 'gf_on', False) and (getattr(self, 'hand_closed_cmd', False) or getattr(self, 'gripper_active', False))) \
                    and self.taken_now(now):
                self.give_failed_t = -1e9
                self.give_goal_p = getattr(self, 'give_goal_p', None) if self.phase == 'PRESENT' else self.p_t.copy()
                self.give_peak = getattr(self, 'give_peak', 0.0)
                self.set_phase('RELEASED', f"taken ({getattr(self, 'taken_why', 'the gripper empty, the D455 sees the object in the hand')})")
                return self.give_goal_p, home_R
        if self.phase == 'OFFER' and self.palm is not None and now - self.give_cmd_t > self.give_cmd_s:
            # 1/12: the hand took another object while the arm was on its way (133932, 12:44:16): back home, and HOME asks to put it
            # down. Only while the gripper is still far from the palm (near it the D455 sees the gripper's own object in the hand).
            grip = self.p_t - np.array([0.0, 0.0, 0.07])
            if float(np.linalg.norm(grip - self.palm)) > 0.25 and self.hand_busy(now, grip, latch=False):
                self.set_phase('RETURN', 'hand busy: another object in the hand')
                return home_p, home_R
        if self.phase == 'OFFER':
            # A palm jumping more than give_jump_m is not believed for give_jump_hold_s (the arm between the D455 and the hand): the
            # last good palm is offered to; the hand is gone only if it stays away longer.
            palm = self.palm
            if fresh and palm is not None:
                last = getattr(self, 'give_palm_ok', None)
                # 16/11 (181850: the occluded palm read 87 cm away and 6 cm high, at the table): a receiving hand under give_min_z is not believed
                low = palm[2] < self.give_min_z
                if last is not None and (low or float(np.linalg.norm(palm - last[1])) > self.give_jump_m) and now - last[0] < self.give_jump_hold:
                    palm = last[1]
                elif not low:
                    self.give_palm_ok = (now, palm.copy())
                else:
                    palm = None  # a low palm and no good one to fall back to: as if not seen
            ok = getattr(self, 'give_palm_ok', None)
            # a palm that is only implausible (under give_min_z: the arm hiding the hand) is waited out longer, up to give_far_wait_s
            held = ok is not None and (now - ok[0] <= self.give_jump_hold or (fresh and self.palm is not None and self.palm[2] < self.give_min_z
                                                                              and now - ok[0] <= self.give_far_wait))
            # 16/11: a hand out of the follow reach but within give_reach_m: wait for it at the edge of the reach for give_far_wait_s
            far = (fresh and palm is not None and self.max_dist < float(np.linalg.norm(palm[:2])) <= self.give_reach)
            self.give_far_t = (getattr(self, 'give_far_t', None) or now) if far else None
            if far and now - self.give_far_t <= self.give_far_wait:
                r = float(np.linalg.norm(palm[:2]))
                edge = palm.copy(); edge[:2] *= (self.max_dist - 0.03) / r
                goal = edge + np.array([0.0, 0.0, self.give_above]); goal[2] = max(goal[2], self.min_tcp_z)
                goal = self.give_clamp(goal)
                self.give_still_t = None
                return goal, home_R
            if not held and (not fresh or not self.present or palm is None):
                self.give_palm_ok = None
                self.set_phase('RETURN', 'hand gone' if not far else 'hand out of reach')
                return home_p, home_R
            palm = palm if palm is not None and fresh else ok[1]
            # 14/12: the object's bottom over the palm (obj_below: TCP over the palm at the grasp), give_obj_clear_m of air under it
            above = max(self.give_above, (getattr(self, 'obj_below', None) or 0.0) + self.give_obj_clear)
            goal = palm + np.array([0.0, 0.0, above])
            goal[2] = max(goal[2], self.min_tcp_z)
            goal = self.give_clamp(goal)   # 19/11: no stretched elbow
            slow = self.palm_v is None or float(np.linalg.norm(self.palm_v)) < 0.08
            near = float(np.linalg.norm(goal - self.p_t)) < 0.03
            # 14/12/2026 night (twin R2K7 t7: the arm over the held-out hand for 12 s, 0.3 cm from its goal, never PRESENT: the palm's
            # velocity from the D455, the hand half under the gripper, over 0.08 m/s with the hand still): near for 1.5 s with the palm
            # within 3 cm over the last second is still too
            self.offer_palms = [x for x in getattr(self, 'offer_palms', []) if now - x[0] <= 1.0] + [(now, palm.copy())]
            self.offer_near_t = (getattr(self, 'offer_near_t', None) or now) if near else None
            if not slow and self.offer_near_t is not None and now - self.offer_near_t >= 1.5 and len(self.offer_palms) >= 5:
                P_ = np.array([x[1] for x in self.offer_palms])
                slow = float(np.max(np.linalg.norm(P_ - np.median(P_, axis=0), axis=1))) <= 0.03
            self.give_still_t = (self.give_still_t or now) if (slow and near) else None
            if (self.give_still_t is not None and now - self.give_still_t >= 0.5
                    and (not getattr(self, 'gf_on', False) or self.arm_still(now))):
                self.give_goal_p, self.give_peak, self.give_pull_t = self.p_t.copy(), 0.0, None
                self.give_palm0 = palm.copy()  # 16/11: the believed palm (see give_jump_m)
                self.tau0 = None if self.tau is None else self.tau.copy()  # the load of the object and of the pose: from here on only the pull
                self.give_gone_t = None   # 25/11 (113449): a leave of an earlier give (released by the gripper state) left it set: no wait
                self.set_phase('PRESENT', 'over the hand: take it')
                if getattr(self, 'gf_on', False):
                    self.gf_start(now)   # 10/12: the release by force (follow/give_force.py)
            return goal, home_R
        if self.phase == 'PRESENT' and getattr(self, 'gf_on', False):
            return self.gf_present_goal(now, home_p, home_R)
        if self.phase == 'PRESENT':
            F = self.ext_force()
            f = float(np.linalg.norm(F))
            self.give_peak = max(self.give_peak, f)
            if f >= self.give_pull and self.give_pull_t is None:
                self.give_pull_t = now
                self.get_logger().info(f'pull {f:.1f} N {np.round(F, 1).tolist()}')
            # The joint torques do not see a pull at rest (the gear friction takes it): the hand decides. A hand moved by
            # give_move_m..give_leave_m and still for give_move_s: back to OFFER, over it.
            if fresh and self.palm is not None:
                d = float(np.linalg.norm(self.palm - self.give_palm0))
                still = self.palm_v is None or float(np.linalg.norm(self.palm_v)) < 0.05
                if self.give_move_m < d <= self.give_leave and still:
                    self.give_moved_t = getattr(self, 'give_moved_t', None) or now
                    if now - self.give_moved_t >= self.give_move_s:
                        self.give_moved_t, self.give_still_t = None, None
                        self.set_phase('OFFER', f'the hand moved {100 * d:.0f} cm and stopped there: over it again')
                        return self.give_goal_p, home_R
                else:
                    self.give_moved_t = None
            gone = (fresh and float(np.linalg.norm(self.palm - self.give_palm0)) > self.give_leave) or (not fresh and now - self.hand_t > 1.0)
            b = self.belief(now)
            if not gone and now - self.phase_t <= self.give_timeout:
                self.give_gone_t = None   # 25/11: the hand back at the give point: a later leave waits its own time
            if (gone or now - self.phase_t > self.give_timeout) and b is not None and b[2] == 1:
                # When the hand leaves, the estimator decides first (up to belief_settle_s), the arm still where it gave.
                self.give_gone_t = getattr(self, 'give_gone_t', None) or now
                # Up to give_evidence_s the depth and the D455 are asked too (object_elsewhere): either = taken.
                why = self.object_elsewhere(now)
                if why is not None:
                    self.give_gone_t, self.bel_veto = None, now
                    self.give_failed_t = -1e9
                    self.set_phase('RELEASED', f'taken ({why})')
                    return self.give_goal_p, home_R
                if now - self.give_gone_t < max(self.bel_settle_s, self.give_evidence_s):
                    return self.give_goal_p, home_R
                self.give_gone_t = None
                # 20/11 (171304 at 149.7 s: RELEASED "hand gone" with the roll still in the gripper until 183 s): not given, home holding it
                self.get_logger().warn('give: the hand went away with the object still in the gripper: not given, back home holding it')
                self.set_phase('RETURN', 'hand gone, the object still in the gripper')
                return home_p, home_R
            if gone or now - self.phase_t > self.give_timeout:
                taken = any(now - t <= 1.5 for t in self.look_hits)
                # With the gripper estimator off a timeout or a hand gone is no release: the D455 seeing the object in the hand or a pull
                # is needed, else back home holding it.
                if b is None and not taken and self.give_pull_t is None:
                    self.get_logger().warn('give: no camera or pull says the object was taken: not given, back home holding it')
                    self.set_phase('RETURN', 'hand gone, the object still in the gripper')
                    return home_p, home_R
                why = 'timeout' if not gone else ('taken (the D455 sees it in the hand)' if taken else 'hand gone, object not seen in it')
                self.give_failed_t = -1e9  # 16/11: given: a gripper still closed afterwards is not a late firing
                self.set_phase('RELEASED', f'{why}, peak force read {self.give_peak:.1f} N')
                return self.give_goal_p, home_R
            return self.give_goal_p, home_R  # still: no compliance (it needs a torque that sees the pull)
        if self.phase == 'RELEASED':
            if now - self.phase_t >= 0.7:
                # The give ends the task: the arm waits at home for a new command.
                self.await_cmd = True
                self.set_phase('RETURN', 'object given')
            return self.give_goal_p + np.array([0.0, 0.0, 0.06 * min(1.0, (now - self.phase_t) / 0.7)]), home_R
        # RETURN and anything else
        if float(np.linalg.norm(self.p_t - home_p)) < 0.02:
            self.tau0 = None  # a new zero at home
            self.set_phase('HOME')
        return home_p, home_R
