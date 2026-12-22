"""Gesture mode (24/11/2026 evening, the user): "Franka, gesture" takes the OPEN HAND held up in front of the person as the reference;
then the gripper moves in its own vertical plane, where it is, by as much as the hand moves from the reference: the person's left =
the robot's left (they face each other: a mirror), up = up, down = down. Only these two directions: no depth, no rotation. The
closed hand (a fist, voice_commands) or "Franka, stop" ends it: the arm stays where it is (STOP) and the voice commands go on.

Frames: the robot base, z up. The robot faces the person along f, the horizontal direction base -> gripper; its left is z x f. The
person faces the robot (-f), so the person's left is -(z x f): a hand moved by s to the person's left moves the gripper by s along
the robot's left. The target goes through the follow's usual smoothing and limits (target filter, Ruckig, min_tcp_z, target_floor)."""
import numpy as np

UP = np.array([0.0, 0.0, 1.0])


def gesture_frame(p0):
    """The robot's left in its vertical plane at the gripper position p0 (base frame): z x f, f the horizontal base -> p0 direction."""
    f = np.array([p0[0], p0[1], 0.0])
    n = float(np.linalg.norm(f))
    f = f / n if n > 1e-3 else np.array([0.0, 1.0, 0.0])
    return np.cross(UP, f)


def person_left(palm0, cam_right=None):
    """The person's left. 25/11 lab (114913, the user: "I move my hand to my left and it goes to its right"): the person stands BESIDE
    the robot FACING THE D455 (the lab images; the twin's SIM_SIDE=left too), not facing the robot: the hand moved 14 cm in -x, 9 in +y,
    16 cm along the D455 image's right = the person's left, while -(z x f) from the base called it 10 cm to the right. With cam_right
    (the D455 image's right, horizontal, base frame) that is the person's left; without it, the person facing the robot: -(z x f)."""
    if cam_right is not None:
        c = np.array([cam_right[0], cam_right[1], 0.0])
        n = float(np.linalg.norm(c))
        if n > 1e-3:
            return c / n
    return -gesture_frame(palm0)


def gesture_target(p0, left, palm0, palm, lat_max, up_max, down_max, min_z=-np.inf, pleft=None):
    """The gripper target for the palm moved from palm0: its sideways shift along the PERSON's left (pleft, from where the hand is;
    default -left) put along the ROBOT's left, its height as it is, each clipped (lat_max either side, up_max up, down_max down), never
    under min_z (the table at the fingers). Only the plane's two directions: the depth of the hand is dropped. Twin 182736: with the
    gripper 24 cm to one side the robot's axis was 35 deg off the person's and 10 cm of hand gave 7.4 cm. Returns the position and the
    (lateral, vertical) shift."""
    d = np.asarray(palm, float) - np.asarray(palm0, float)
    pleft = -np.asarray(left, float) if pleft is None else np.asarray(pleft, float)
    lat = float(np.clip(np.dot(d, pleft), -lat_max, lat_max))
    up = float(np.clip(d[2], -down_max, up_max))
    up = max(up, min_z - float(p0[2]))
    return np.asarray(p0, float) + lat * left + up * UP, (lat, up)


def parse_body(text):
    """(left shoulder, right shoulder, nose or None) from the tracker's gesture string, None without the shoulders."""
    f = dict(x.split('=', 1) for x in text.split() if '=' in x)
    try:
        v = np.array([float(a) for a in f['shoulders'].split(',')])
        nose = np.array([float(a) for a in f['nose'].split(',')]) if 'nose' in f else None
        return (v[:3], v[3:6], nose) if v.size == 6 and np.isfinite(v).all() else None
    except (KeyError, ValueError):
        return None


def parse_body_extra(text):
    """1/12: the tracker's torso estimates (hand_tracker.torso_axes): {'shoulders_in': (6,), 'hips': (6,), 'torso_n': (3,)}, those seen."""
    out = {}
    for x in text.split():
        k, _, v = x.partition('=')
        if k in ('shoulders_in', 'hips', 'torso_n'):
            try:
                a = np.array([float(c) for c in v.split(',')])
            except ValueError:
                continue
            if a.size == (3 if k == 'torso_n' else 6) and np.isfinite(a).all():
                out[k] = a
    return out


def torso_axis(extras):
    """1/12 (the user at 0 deg, beside the robot facing its way: "it goes somewhere else"; 155045: at the gesture start the shoulder line was
    33 deg off the strokes, the torso plane 4, the shoulders taken inside the torso 6, the hips 5; seen three-quarters, the depth of a
    keypoint on the body's edge is the background): the person's left-right AXIS [rad, base frame, mod pi] = the median of the three
    estimates (each the mean of its doubled angles over the samples), None with none. Torso plane: the horizontal normal turned 90 deg."""
    est = []
    for key in ('torso_n', 'shoulders_in', 'hips'):
        th = []
        for e in extras:
            if key not in e:
                continue
            v = e[key]
            if key == 'torso_n':
                if float(np.hypot(v[0], v[1])) < 0.3:
                    continue
                th.append(np.arctan2(v[1], v[0]) + np.pi / 2)
            else:
                d = v[:3] - v[3:]
                if float(np.hypot(d[0], d[1])) < 0.05:
                    continue
                th.append(np.arctan2(d[1], d[0]))
        if len(th) >= 5:
            est.append(0.5 * float(np.angle(np.exp(2j * np.array(th)).mean())))
    if not est:
        return None
    ref = est[0]
    al = [ref + 0.5 * float(np.angle(np.exp(2j * (a - ref)))) for a in est]   # the same half-turn as the first
    return float(np.median(al))


def person_axes(samples, hand=None):
    """25/11 (the user: "take ME as the reference: a move parallel to my shoulders moves it only sideways, forward / back only when I
    move the hand forward / back"): the person's horizontal left and forward from (left shoulder, right shoulder, nose) samples.
    27/11 (the user beside the robot: the same stroke came out differently each time; 1 s windows of the D455 read 108, 128, -18,
    126 deg; the nose read behind the shoulders while the hand was raised): the shoulder line as an AXIS (mean of the doubled angle:
    left / right swaps do not count), its forward side where the reference HAND is (held up in front, 14-32 cm ahead in every gesture
    of that run), the nose of every sample voting only with the hand within 8 cm of the shoulder line. None with no sample or a
    shoulder line under 15 cm."""
    S = [s for s in samples if s is not None and float(np.linalg.norm((s[0] - s[1])[:2])) >= 0.15]
    if not S:
        return None
    th = np.array([np.arctan2(s[0][1] - s[1][1], s[0][0] - s[1][0]) for s in S])
    c = np.exp(2j * th).mean()
    a = 0.5 * float(np.angle(c))
    left = np.array([np.cos(a), np.sin(a), 0.0])
    fwd = np.cross(left, UP)                      # facing f, the left is z x f: f = left x z
    mid = np.median([(s[0] + s[1]) / 2.0 for s in S], axis=0)
    ahead = float(np.dot(np.asarray(hand, float) - mid, fwd)) if hand is not None else 0.0
    votes = [float(np.dot(s[2] - (s[0] + s[1]) / 2.0, fwd)) for s in S if s[2] is not None]
    if abs(ahead) >= 0.08:
        if ahead < 0:
            left, fwd = -left, -fwd
    elif votes and np.mean(np.array(votes) < -0.02) > 0.5:   # the nose mostly behind: the other way round
        left, fwd = -left, -fwd
    elif not votes and float(np.dot(np.median([s[0] - s[1] for s in S], axis=0), left)) < 0:
        left, fwd = -left, -fwd                   # no nose: the labels' own left
    return left, fwd


def body_to_robot(d, pleft, pfwd, left, fwd, sl, sf):
    """The hand's displacement d (base frame) in the person's axes, put on the robot's: the part along the person's left on the robot's
    left (sign sl), the part along their forward on the robot's forward (sign sf), the height as it is. sl / sf = the signs that make it
    the same world vector when the person stands square to the robot (the gesture as validated), fixed at the start of the gesture."""
    d = np.asarray(d, float)
    return np.array([sl * float(d @ pleft), sf * float(d @ pfwd), float(d[2])])


def hand_speed(hist, now, window=0.1):
    """Speed [m/s] of the palm over the last `window` s of (t, palm) samples; None with too few."""
    old = [h for h in hist if now - h[0] >= window]
    if not old or not hist:
        return None
    t0, p0 = old[-1]
    t1, p1 = hist[-1]
    return float(np.linalg.norm(np.asarray(p1) - np.asarray(p0))) / max(t1 - t0, 1e-3)


class GestureMixin:
    def gesture_goal_3d(self, now, g, palm):
        """25/11 (the user: "now that real time distance and the anti-collision work, 3D moves too: forward, oblique; my hand is the gripper:
        it starts from a reference and moves by as much as the hand in 3D space"): the gripper moves by the hand's own displacement from
        the reference (base frame: the same vector), clipped in the gripper's frame (left +-gesture_lateral_m, forward +-gesture_forward_m,
        up gesture_up_m, down gesture_down_m, never under the table), the gripper straight. Dead band on the 3D displacement with
        hysteresis (the noise of a still hand is not followed; any direction, oblique too), a last step once the hand is still, the
        target speed cap and the obstacles (obstacle_limit) as in 2D."""
        left = np.asarray(g['left'], float)
        fwd = np.cross(left, UP)
        d = np.asarray(palm, float) - np.asarray(g['palm0'], float)
        # 25/11 (run 180206: the user turned ~40 deg to the robot, a sideways stroke went left AND forward; 181354, the user: "take MY
        # frame, compute where the hand goes in it and move the gripper by that"): the hand relative to the person's body - origin the
        # middle of the shoulders (median of the last 0.5 s: the body's sway is not followed), axes from the shoulder line (median of the
        # 1 s before the gesture: a single frame read 9 and 31 deg for the same stance) - its displacement in those axes put on the robot's
        # 27/11: the person's axes come with the reference point (gesture_reference), set before the gesture starts
        if 'pframe' in g:
            # 27/11: the shoulders' midpoint is no longer followed (in profile the D455 moves it 3-5 cm: drift forward / back); the
            # person's axes from the start, the hand's own displacement
            d_body = np.asarray(palm, float) - np.asarray(g['palm0'], float)
            v = body_to_robot(d_body, *g['pframe'][:2], left, fwd, *g['pframe'][2:])
        else:
            v = np.array([d @ left, d @ fwd, d[2]])
        # 27/11 evening (lab 165126: jerky moves; the palm smooth, 1.1 cm per frame at most, but the command stepped up to 21 cm in
        # one frame when an axis held on an anchor crossed the dominant-axis threshold): the command moves by the hand's own step
        # (the filtered palm in the robot's axes), each axis weighted by its share of the motion of the last 0.15 s (under 30 % of
        # the largest: 0, over 70 %: 1, smooth between; gesture_axis_ratio its middle), nothing for a hand under 2 cm/s. Offline on
        # 165126: no step over 1 cm (59 before), straight strokes 0.0 cm off their axis (p90; 2.0 before). The limits as before.
        tv = [w for w in g.get('v_hist', []) if now - w[0] <= 0.15] + [(now, np.asarray(v, float))]
        g['v_hist'] = tv
        cmd = np.asarray(g.get('cmd3', np.zeros(3)), float).copy()
        lo = np.array([-self.gesture_lat_m, -getattr(self, 'gesture_fwd_m', 0.25), -self.gesture_down_m])
        hi = np.array([self.gesture_lat_m, getattr(self, 'gesture_fwd_m', 0.25), self.gesture_up_m])
        if 'v_prev' in g and now > tv[0][0]:
            vel = (tv[-1][1] - tv[0][1]) / (now - tv[0][0])
            if float(np.linalg.norm(vel)) >= 0.02:
                mid = getattr(self, 'gesture_axis_ratio', 0.5)
                r = np.abs(vel) / float(np.abs(vel).max())
                w = np.clip((r - (mid - 0.2)) / 0.4, 0.0, 1.0)
                cmd = cmd + w * w * (3.0 - 2.0 * w) * (np.asarray(v, float) - g['v_prev'])
            # 1/12 (the user: "with a fast hand it drifts"): the steps lost to the axis weights and to the limits add up (155943:
            # robot - hand 16 cm median, 17 at the end); a hand nearly still (< 5 cm/s) pulls the command back to where it is, with
            # time constant gesture_pull_s (offline on the hand of 155943 / 155045: 16 -> 8.5 / 7 -> 4 cm, the strokes untouched)
            tau = getattr(self, 'gesture_pull_s', 0.0)
            if tau > 0.0 and float(np.linalg.norm(vel)) < 0.05:
                cmd = cmd + min(1.0, max(now - g.get('pull_t', now), 0.0) / tau) * (np.clip(np.asarray(v, float), lo, hi) - cmd)
        g['pull_t'] = now
        g['v_prev'] = np.asarray(v, float)
        cmd = np.array([np.clip(cmd[0], -self.gesture_lat_m, self.gesture_lat_m),
                        np.clip(cmd[1], -getattr(self, 'gesture_fwd_m', 0.25), getattr(self, 'gesture_fwd_m', 0.25)),
                        np.clip(cmd[2], -self.gesture_down_m, self.gesture_up_m)])
        cmd[2] = max(cmd[2], self.gesture_min_z - float(g['p0'][2]))
        want = g['p0'] + cmd[0] * left + cmd[1] * fwd + cmd[2] * UP
        if 'goal3' not in g or float(np.linalg.norm(cmd - g.get('cmd_checked', cmd + 1.0))) > 0.005:
            # 25/11 (the user: "going up it reached poses where it could not keep the gripper straight and tilted it"): the follower's IK
            # weighs the orientation 0.1 and trades it for the position out of reach; here the goal is first checked with the gripper
            # straight (full weight), and pulled back along p0 -> goal to the farthest point that is (the gripper stops, it never tilts).
            # 27/11: checked every 5 mm of the command (the target is continuous now), in between the exact goal if the last was reached
            g['goal3'] = self.straight_reachable(g['p0'], want, g['R0'])
            g['cmd_checked'], g['reach_ok'] = cmd.copy(), bool(np.allclose(g['goal3'], want))
        elif g.get('reach_ok', False):
            g['goal3'] = want
        g['cmd3'] = cmd
        goal = g['goal3']
        step, dt = goal - g['last'], min(max(now - g['tt'], 0.0), 0.1)
        n, cap = float(np.linalg.norm(step)), self.gesture_max_target_v * dt
        acc = getattr(self, 'gesture_max_target_acc', 0.0)
        if acc > 0.0 and dt > 0.0:   # 22/12: the speed grows and falls by at most this (0 = off), braking in time for the goal
            want_v = step / n * min(self.gesture_max_target_v, float(np.sqrt(2.0 * acc * n)), n / dt) if n > 1e-6 else np.zeros(3)
            v0 = np.asarray(g.get('vel', np.zeros(3)), float)
            dv = want_v - v0
            m = float(np.linalg.norm(dv))
            vel = v0 + (dv * (acc * dt / m) if m > acc * dt else dv)
            step = self.obstacle_limit(now, vel * dt)
            g['vel'] = step / dt
            g['last'] = g['last'] + step
        else:
            step = step * (cap / n) if n > cap else step
            g['last'] = g['last'] + self.obstacle_limit(now, step)
        g['seen_t'], g['tt'] = now, now
        self.get_logger().info(f'gesture 3D: left {100 * cmd[0]:+.1f} cm, forward {100 * cmd[1]:+.1f} cm, up {100 * cmd[2]:+.1f} cm',
                               throttle_duration_sec=1.0)
        return g['last'].copy(), g['R0'].copy()

    def straight_ik(self, p, R, q0, iters=120):
        """(position error m, orientation error rad) of a damped least squares IK to (p, R) from q0 within the joint limits, the
        orientation at full weight (the follower's IK: 0.1)."""
        from scipy.spatial.transform import Rotation as _R
        q = np.asarray(q0, float).copy()
        # the joints' own limits minus 3 deg (not the follow's 0.2 rad: at home joint 5 is 20 deg from its limit and the 0.2 rad
        # margin cut the straight rise at +6.7 cm, where the arm reaches +10 cm straight)
        if not hasattr(self, '_ik_lim'):
            idx = {n: i for i, n in enumerate(self.chain.joint_names)}
            names = [self.chain.joint_names[c] for c in self.cols]
            self._ik_lim = (np.array([self.chain.lower[idx[n]] for n in names]) + np.radians(3.0),
                            np.array([self.chain.upper[idx[n]] for n in names]) - np.radians(3.0))
        lo, hi = self._ik_lim
        for _ in range(iters):
            qc = np.zeros(self.chain.n_joints)
            qc[self.cols] = q
            T = self.chain.forward(qc)
            e = np.r_[p - T[:3, 3], _R.from_matrix(R @ T[:3, :3].T).as_rotvec()]
            if np.linalg.norm(e[:3]) < 1e-4 and np.linalg.norm(e[3:]) < 1e-3:
                break
            J = self.chain.jacobian(qc)[:, self.cols]
            q = q + J.T @ np.linalg.solve(J @ J.T + 1e-4 * np.eye(6), e)
            q = np.clip(q, lo, hi)
        qc = np.zeros(self.chain.n_joints)
        qc[self.cols] = q
        T = self.chain.forward(qc)
        return float(np.linalg.norm(p - T[:3, 3])), float(_R.from_matrix(R @ T[:3, :3].T).magnitude())

    def straight_reachable(self, p0, goal, R, pos_tol=0.005, rot_tol=np.radians(1.0), backoff=0.01):
        """goal if the arm reaches it with the gripper straight (R), else the farthest point of p0 -> goal it does (bisection, 6 steps)."""
        q = getattr(self, 'q', None)
        if q is None or not hasattr(self, 'chain'):
            return np.asarray(goal, float)
        ok = lambda x: (lambda e: e[0] <= pos_tol and e[1] <= rot_tol)(self.straight_ik(x, R, q))
        if ok(goal):
            return np.asarray(goal, float)
        a, b = 0.0, 1.0
        for _ in range(6):
            m = 0.5 * (a + b)
            if ok(p0 + m * (goal - p0)):
                a = m
            else:
                b = m
        # backoff short of the edge: there the follower's IK (orientation weight 0.1) still tilted the gripper 4 deg (twin 25/11)
        a = max(0.0, a - backoff / max(float(np.linalg.norm(goal - p0)), 1e-6))
        p = p0 + a * (goal - p0)
        self.get_logger().warn(f'gesture: {100 * (1 - a):.0f} % of the move out of reach with the gripper straight: '
                               f'stopped at {np.round(100 * p, 1).tolist()} cm', throttle_duration_sec=1.0)
        return p

    def on_link_distances(self, msg):
        """25/11 (the user: "in gesture the real time distance, so it sees the distances to the objects in real time and never hits
        anything, a 12 cm margin"): /cbf/per_link_distances of obstacle_distance (base frame): (link, gap, unit direction to the obstacle)
        of the control points of the moving part only (gesture_safety_links: the forearm, the wrist and the gripper; the shoulder and the
        upper arm read the cable along the arm and the cabinet as obstacles).
        27/11: LinkDistance.direction is obstacle -> control point (distance_engine: cp - obstacle), so it is negated here; read as it
        was, the anti-collision held back the steps AWAY from the obstacle and let through the ones towards it (twin: "back 8 cm" refused
        with the commanding hand in front of the gripper)."""
        rows = []
        for ld in msg.links:
            if not ld.valid or ld.robot_link_name not in self.gesture_safety_links or not np.isfinite(ld.distance):
                continue
            d = -np.array([ld.direction.x, ld.direction.y, ld.direction.z])
            if not np.isfinite(d).all() or np.linalg.norm(d) < 1e-6:
                d = np.array([ld.closest_point_human.x - ld.closest_point_robot.x, ld.closest_point_human.y - ld.closest_point_robot.y,
                              ld.closest_point_human.z - ld.closest_point_robot.z])
            nd = float(np.linalg.norm(d))
            if np.isfinite(nd) and nd > 1e-6:
                rows.append((ld.robot_link_name, float(ld.distance), d / nd))
        self.link_dist = (self.now(), rows)

    def obstacle_limit(self, now, step):
        """The gesture step with the obstacles (on_link_distances): within gesture_obstacle_margin_m of one, no component towards it;
        within gesture_obstacle_stop_m, no motion at all except away from every near obstacle. With gesture safety enabled, hold the target if the distances are missing or stale."""
        ld = getattr(self, 'link_dist', None)
        if ld is None or not ld[1] or not 0.0 <= now - ld[0] <= 0.3:
            if getattr(self, 'gesture_safety_on', False):
                self.get_logger().warn('gesture: missing or stale obstacle distances, holding target',
                                       throttle_duration_sec=5.0)
                return np.zeros_like(step)
            return step
        # the target runs ahead of the arm (the follower's lag, ~2-4 cm in the twin): the gap the arm will have once it gets there is
        # the measured one minus that lead towards the obstacle (twin 25/11: margin 12 cm, the arm stopped at 9.6 without it)
        lead = np.zeros(3)
        g = getattr(self, 'gesture', None)
        if g is not None and getattr(self, 'q', None) is not None and hasattr(self, 'fk'):
            try:
                lead = np.asarray(g['last'], float) - self.fk(self.q)[:3, 3]
            except Exception:  # noqa: BLE001
                lead = np.zeros(3)
        near3 = [(d - max(0.0, float(lead @ n)), n, lk) for lk, d, n in ld[1]]
        near3 = [x for x in near3 if x[0] < getattr(self, 'gesture_obstacle_margin', 0.12)]
        near = [(d, n) for d, n, _ in near3]
        if not near:
            return step
        out = np.asarray(step, float).copy()
        stop_m = getattr(self, 'gesture_obstacle_stop', 0.06)
        stop = min(d for d, _ in near) < stop_m
        for d, n in near:
            towards = float(out @ n)
            if towards > 0.0:
                out = out - towards * n
        if stop and any(float(out @ n) > -1e-4 for d, n in near if d < stop_m):
            out = np.zeros(3)   # too close: only a step that moves away from every near obstacle goes through
        if np.linalg.norm(out - step) > 1e-5:
            dm, nm, lk = min(near3, key=lambda x: x[0])
            self.get_logger().warn(f'gesture: obstacle {100 * dm:.1f} cm from {lk} (towards {np.round(nm, 2).tolist()}): '
                                   + ('stopped' if not out.any() else 'no motion towards it'), throttle_duration_sec=1.0)
            self.obstacle_t = now
        return out

    def start_gesture(self):
        """'gesture': the reference = the open hand now and the gripper where the arm is now (forward kinematics of the joints)."""
        now = self.now()
        # 27/11: the hand is not needed now (the reference point is in front of the person), the person is
        if self.q is None or len([t for t, _ in getattr(self, 'body_hist', []) if now - t <= 1.0]) < 5:
            self.get_logger().warn("'gesture' with no person seen now: not started (stand in front of the D455)")
            return False
        T = self.fk(self.q)
        # 24/11 evening (twin, the user: "it bends, it must stay straight: only horizontal and vertical lines"): the orientation is ALWAYS
        # the home one (the gripper straight), never the arm's of the moment (the wrist turned by a "no" shake, a pose): the gripper turns
        # back straight through the follow's rotation limit, then only moves left / right / up / down
        p0, R0 = T[:3, 3].copy(), np.asarray(self.home[1], float).copy()
        # 1/12 (161840 at 16:23:09, "Franka, gesture" with the arm stopped 16 cm over home: "100 % of the move out of reach", the arm
        # never moved): a start where the gripper cannot be straight starts from home instead (the follower takes the arm there)
        if getattr(self, 'q', None) is not None and hasattr(self, 'chain') and hasattr(self, 'straight_ik'):
            e = self.straight_ik(p0, R0, self.q)
            if not (e[0] <= 0.005 and e[1] <= np.radians(1.0)):
                self.get_logger().warn(f'gesture: the gripper cannot be straight at {np.round(100 * p0, 1).tolist()} cm: '
                                       'starting from home')
                p0 = np.asarray(self.home[0], float).copy()
        t0 = float(getattr(self, 'tracked_t', now))
        # 27/11 (the user: "when I start again after a stop, the reference of the first one"): the robot's axes and the person's frame
        # of the first gesture are kept (gesture_keep) until another task command or the person standing 40 cm elsewhere
        keep = getattr(self, 'gesture_keep', None)
        hand = np.asarray(self.palm_raw if self.palm_raw is not None else p0, float).copy()
        self.gesture = dict(p0=p0, R0=R0, left=keep['left'] if keep and getattr(self, 'gesture_keep_frame', False) else gesture_frame(p0), palm0=hand, last=p0.copy(), t0=now,
                            seen_t=now, hist=[(t0, hand)], raw=[(t0, hand)])
        self.descend, self.settle_since, self.frozen, self.enabled = None, None, None, False
        self.p_t, self.R_t = p0.copy(), T[:3, :3].copy()   # the target starts at the arm (no step); its rotation goes to R0 smoothly
        self.v_t, self.a_t, self.w_t, self.al_t = np.zeros(3), np.zeros(3), np.zeros(3), np.zeros(3)
        self.set_phase('GESTURE', 'command: the open hand is the reference')
        self.get_logger().info(f'gesture mode: gripper at {np.round(100 * p0, 1).tolist()} cm, its left {np.round(self.gesture["left"], 2).tolist()}, '
                               'waiting for your hand at the reference point in front of you')
        return True

    def gesture_reference(self, g, now):
        """The reference point (base frame), once per gesture: from the shoulders' middle of the last second, gesture_ref (forward,
        to the active hand's side, up) in the person's axes (kept from the gesture before for a person standing where they were).
        Published on /handover/gesture_reference for the tracker's view."""
        from geometry_msgs.msg import Point, PointStamped
        if 'ref' not in g:
            S = [b for t, b in getattr(self, 'body_hist', []) if now - t <= 1.0]
            if len(S) < 5:
                return None
            o = np.median([(b[0] + b[1]) / 2.0 for b in S], axis=0)
            keep = getattr(self, 'gesture_keep', None)
            # 1/12 (the user: "at 0 deg fine, then in the same run at 40 and at 90 it kept the 0 deg axes: take them again at every
            # 'Franka, gesture'"): kept only with gesture_keep_frame (off: the person's axes measured again each time)
            if keep is not None and getattr(self, 'gesture_keep_frame', False) and np.linalg.norm((o - keep['o0'])[:2]) < 0.40:
                pl, pf = keep['pframe'][:2]
            else:
                hint = self.palm_raw if self.palm_raw is not None and self.hand_fresh(now) else None
                ax = person_axes(S, hand=hint)
                if ax is None:
                    return None
                pl, pf = ax
                if getattr(self, 'gesture_torso_axis', False):
                    # 1/12: the left-right axis from the torso (torso_axis), its side (left / forward) from the shoulders' frame above
                    E = [e for t, e in getattr(self, 'body_extra_hist', []) if now - t <= 2.0]
                    a = torso_axis(E)
                    if a is not None:
                        tl = np.array([np.cos(a), np.sin(a), 0.0])
                        # the side: the hand held up in front at the start (>= 8 cm ahead of the shoulders' middle along the torso's
                        # forward); else the shoulders' frame (155943 at 0 deg: the shoulder line 116 deg, the torso 157: the sign from
                        # the shoulders came out mirrored, the robot going the other way)
                        ahead = float((hint - o) @ np.cross(tl, UP)) if hint is not None else 0.0
                        if abs(ahead) >= 0.08:
                            tl = tl if ahead > 0.0 else -tl
                        else:
                            tl = tl if float(tl @ pl) >= 0.0 else -tl
                        self.get_logger().info(f'gesture: your left-right axis from the torso {np.degrees(a) % 180:.0f} deg, from the '
                                               f'shoulders {np.degrees(np.arctan2(pl[1], pl[0])) % 180:.0f} deg: the torso one used')
                        pl, pf = tl, np.cross(tl, UP)
                g['left'] = gesture_frame(g['p0'])
                self.gesture_keep = dict(left=g['left'], pframe=(pl, pf, 1.0, 1.0), o0=o)
            g['pframe'], g['o0'] = (pl, pf, 1.0, 1.0), o
            fwd_m, side_m, up_m = self.gesture_ref
            side = -1.0 if getattr(self, 'palm_side', 2) == 2 else 1.0   # the right hand: to the person's right
            g['ref'] = o + fwd_m * pf + side * side_m * pl + up_m * UP
            self.get_logger().info(f'gesture: reference point {np.round(100 * g["ref"], 1).tolist()} cm in front of you')
        if not hasattr(self, 'create_publisher'):   # the unit tests' stand-in node
            return g['ref']
        if not hasattr(self, 'gesture_ref_pub'):
            self.gesture_ref_pub = self.create_publisher(PointStamped, '/handover/gesture_reference', 5)
        m = PointStamped(point=Point(x=float(g['ref'][0]), y=float(g['ref'][1]), z=float(g['ref'][2])))
        m.header.frame_id, m.header.stamp = 'base', self.get_clock().now().to_msg()
        self.gesture_ref_pub.publish(m)
        return g['ref']

    def gesture_goal(self, now):
        """The target in GESTURE: the hand's shift mirrored into the gripper's plane; with no fresh hand the last target holds."""
        g = self.gesture
        g.setdefault('tt', now)
        # 27/11 (lab 160529: the open hand lost, the tracker's arm estimate drifted the target 5-9 cm back): the target from measured
        # palms only; the too-fast stop on every palm (twin: a fast hand reads as estimated, the stop never fired)
        measured = getattr(self, 'palm_measured', True)
        if self.palm_raw is not None and self.hand_fresh(now):
            raw = np.asarray(self.palm_raw, float).copy()
            # 24/11, measured on the hand_state of 174508 / 151300 (60 Hz): the raw palm jumps (D455 depth noise): per frame p50 0.19 m/s,
            # 6 % of the frames over 1 m/s, the gripper would tremble and the speed stop fire all the time. The median of the last 5 samples:
            # p50 0.07 m/s; over 1 m/s only real fast moves and the tracker jumping to another hand, the ones that must stop it
            ts = float(getattr(self, 'tracked_t', now))   # the time of the tracker sample (the goal runs at 100 Hz, the tracker at 60)
            if ts > g['raw'][-1][0]:
                g['raw'] = (g['raw'] + [(ts, raw)])[-5:]
                palm = np.median(np.array([r[1] for r in g['raw']]), axis=0)
                # the reference too is the median of the first 5 samples, not the single raw palm of the command (twin 182403: a raw
                # reference 2 cm off read a still hand as raised: the gripper went up 2.2 cm during a sideways move). Held until then
                if not g.get('ref_ok', False):
                    # 27/11 (the user: "the reference in front of me, where I usually hold the hand; the gesture starts when my hand
                    # gets there, roughly"): the point in front of the person (gesture_reference); the hand within
                    # gesture_ref_radius_m of it starts the gesture, measured from where the hand is then (no jump)
                    ref = self.gesture_reference(g, now)
                    hand = np.asarray(self.palm, float) if getattr(self, 'palm', None) is not None else palm
                    # 22/12 (FR3 lab): and still there for gesture_ref_still_s (0 = off): a hand on its way up does not start it
                    still_s = getattr(self, 'gesture_ref_still_s', 0.0)
                    g['wait'] = [w for w in g.get('wait', []) if ts - w[0] <= still_s + 0.05] + [(ts, hand.copy())]
                    W = np.array([w[1] for w in g['wait']])
                    still = still_s <= 0.0 or (ts - g['wait'][0][0] >= still_s - 0.05 and float(np.ptp(W, axis=0).max()) <= 0.04)
                    if (measured and still and ref is not None and len(g['raw']) >= 5
                            and float(np.linalg.norm(hand - ref)) <= self.gesture_ref_radius_m):
                        g['palm0'], g['ref_ok'], g['hist'] = hand.copy(), True, [(ts, palm)]
                        self.get_logger().info(f'gesture: your hand at the reference point ({100 * float(np.linalg.norm(hand - ref)):.0f} cm '
                                               f'from it): gesture on')
                    return g['last'].copy(), g['R0'].copy()
                # 27/11 (twin at 90 deg: in a fast jump the tracker gives no palm for ~0.3 s, the speed over the gap stayed under the
                # limit and the stop never fired): a hand gone over 0.15 s and back 8 cm or more from where it was is a jump: stop
                last = g['hist'][-1] if g['hist'] else None
                if last is not None and ts - last[0] > 0.15 and float(np.linalg.norm(palm - last[1])) >= 0.08:
                    self.frozen = (g['last'].copy(), g['R0'].copy())
                    self.set_phase('STOP', f'gesture: the hand jumped {100 * float(np.linalg.norm(palm - last[1])):.0f} cm '
                                           f'in {ts - last[0]:.2f} s')
                    self.get_logger().warn('gesture mode stopped: the hand jumped')
                    return self.frozen
                g['hist'] = [h for h in g['hist'] if ts - h[0] <= 0.5] + [(ts, palm)]
            if not g.get('ref_ok', False):
                # 22/12 (FR3 lab, twice the red button): the goal runs at 100 Hz, the tracker at 60: in the cycles without a new sample the
                # wait above was skipped and the gripper moved before the hand was at the reference point; the start never being
                # declared, the jump and speed stops did not run either (the arm went after the other hand, 47 cm away)
                g['tt'] = now
                return g['last'].copy(), g['R0'].copy()
            v = hand_speed(g['hist'], g['hist'][-1][0]) or 0.0
            # 27/11 (the user: "take the filtered palm state, so the noise does not bother it"): the follow's filtered palm (its
            # Kalman / One-Euro, follow params) for the target; the median of 5 raw samples only for the speed stop and without it
            palm = np.asarray(self.palm, float) if getattr(self, 'palm', None) is not None else g['hist'][-1][1]
            if v > 0.5:
                self.get_logger().info(f'gesture: hand speed {v:.2f} m/s', throttle_duration_sec=0.1)
            if v is not None and v > self.gesture_max_hand_v:
                # the user: "a hand too fast: it stops". The gripper holds the last target (the one before the jump), as a stop
                self.frozen, self.enabled = (g['last'].copy(), g['R0'].copy()), False
                self.set_phase('STOP', f'gesture: the hand too fast ({v:.1f} m/s > {self.gesture_max_hand_v:.1f})')
                self.get_logger().warn(f'gesture mode stopped: the hand moved at {v:.1f} m/s')
                return self.frozen
            if not measured:
                return g['last'].copy(), g['R0'].copy()
            if getattr(self, 'gesture_3d', False):
                return self.gesture_goal_3d(now, g, palm)
            _, (lat, up) = gesture_target(g['p0'], g['left'], g['palm0'], palm, self.gesture_lat_m, self.gesture_up_m,
                                          self.gesture_down_m, self.gesture_min_z, person_left(g['palm0'], getattr(self, 'cam_right', None)))
            # per axis, with hysteresis: the commanded shift follows the hand's only beyond the dead band; inside it the gripper does not move.
            # The user: "up and down only when I raise or lower the hand, never during a horizontal move": while one axis is moving (changed
            # in the last 0.5 s) the other needs 3x the dead band (4.5 cm). Once the hand is still (0.3 s within 4 mm) one last step puts
            # the gripper exactly where the hand says (no 1.5 cm left behind), then it stays
            db = self.gesture_deadband_m
            cmd, moved = list(g.get('cmd', (0.0, 0.0))), g.setdefault('moved', [-1e9, -1e9])
            for i, x in enumerate((lat, up)):
                other_moving = now - moved[1 - i] <= 0.5 and moved[1 - i] > moved[i]
                if abs(x - cmd[i]) > (3.0 * db if other_moving else db):
                    cmd[i], moved[i] = x, now
            g['want'] = [w for w in g.get('want', []) if now - w[0] <= 0.3] + [(now, lat, up)]
            W = np.array([w[1:] for w in g['want']])
            still = now - g['want'][0][0] >= 0.25 and float(np.ptp(W, axis=0).max()) <= 0.004
            if still and not g.get('settled', False):
                cmd, g['settled'] = [lat if now - moved[0] <= 3.0 else cmd[0], up if now - moved[1] <= 3.0 else cmd[1]], True
            elif not still:
                g['settled'] = False
            g['cmd'] = cmd
            lat, up = cmd
            goal = g['p0'] + lat * g['left'] + up * UP
            # the target at most gesture_max_target_v towards that goal (the robot's own limits come after, in the follow's filter)
            step, dt = goal - g['last'], min(max(now - g['tt'], 0.0), 0.1)
            n, cap = float(np.linalg.norm(step)), self.gesture_max_target_v * dt
            step = step * (cap / n) if n > cap else step
            g['last'] = g['last'] + self.obstacle_limit(now, step)
            g['seen_t'] = now
            self.get_logger().info(f'gesture: left {100 * lat:+.1f} cm, up {100 * up:+.1f} cm', throttle_duration_sec=1.0)
        elif now - g['seen_t'] > 1.0:
            self.get_logger().info('gesture: no hand seen, the gripper holds', throttle_duration_sec=2.0)
        g['tt'] = now
        return g['last'].copy(), g['R0'].copy()
