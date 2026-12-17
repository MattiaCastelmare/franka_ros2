"""Inspect mode (27/11/2026, the user: "Franka, inspect there": I point with the index finger, the robot goes over the pointed spot,
12 cm above it, to look at it; the objects are on the robot's table: no collisions, an object there preferred to the flat table").

The point comes from the tracker (/handover/inspect_target, nodes/hand_tracker.py): the index finger's ray (knuckle -> tip) cast
into the D455 depth, the highest object near the hit if there is one. Here: the gripper straight down, inspect_standoff_m over it,
never under gesture_min_z (the table), never within inspect_finger_m of the fingertip, as far as reachable with the gripper
straight (GestureMixin.straight_reachable), at the gesture's target speed and with its obstacle limit. It stays there until
"stop" or "go home"."""
import numpy as np
from std_msgs.msg import String


def parse_inspect(text):
    """(target, fingertip) from 'target=x,y,z tip=x,y,z' (base frame), None if malformed."""
    try:
        f = dict(x.split('=', 1) for x in text.split() if '=' in x)
        t, p = (np.array([float(a) for a in f[k].split(',')]) for k in ('target', 'tip'))
        return (t, p) if t.size == 3 and p.size == 3 and np.isfinite(t).all() and np.isfinite(p).all() else None
    except (KeyError, ValueError):
        return None


def inspect_goal_point(target, tip, standoff, min_z, finger_m):
    """The gripper position for target: standoff above it (not under min_z), pushed horizontally away from the fingertip to at
    least finger_m from it."""
    g = np.asarray(target, float) + np.array([0.0, 0.0, standoff])
    g[2] = max(g[2], min_z)
    d = g - np.asarray(tip, float)
    n = float(np.linalg.norm(d))
    if n < finger_m:
        h = np.array([d[0], d[1], 0.0])
        h = h / np.linalg.norm(h) if np.linalg.norm(h) > 1e-6 else np.array([1.0, 0.0, 0.0])
        # the horizontal shift that brings the distance to finger_m, keeping the height
        dz = float(d[2])
        need = np.sqrt(max(finger_m ** 2 - dz ** 2, 0.0))
        g = np.asarray(tip, float) + need * h + np.array([0.0, 0.0, dz])
    return g


class InspectMixin:
    def on_inspect_target(self, msg):
        x = parse_inspect(msg.data)
        if x is not None and self.phase == 'INSPECT':
            self.inspect['target'], self.inspect['tip'] = x

    def start_inspect(self):
        now = self.now()
        if self.q is None:
            return False
        T = self.fk(self.q)
        p0 = T[:3, 3].copy()
        self.inspect = dict(t0=now, p0=p0, R=np.asarray(self.home[1], float).copy(), last=p0.copy(), tt=now)
        self.descend, self.settle_since, self.frozen, self.enabled = None, None, None, False
        self.p_t, self.R_t = p0.copy(), T[:3, :3].copy()
        self.v_t, self.a_t, self.w_t, self.al_t = np.zeros(3), np.zeros(3), np.zeros(3), np.zeros(3)
        self.set_phase('INSPECT', 'command: where the index finger points')
        return True

    def inspect_goal(self, now):
        g = self.inspect
        if 'goal' not in g:
            if 'target' not in g:
                if now - g['t0'] > self.inspect_wait_s:
                    self.get_logger().warn('inspect: no pointing finger seen: back home')
                    self.say_pub.publish(String(data="I can't see where you are pointing."))
                    self.set_phase('RETURN', 'inspect: no pointing seen')
                return g['last'].copy(), g['R'].copy()
            # 27/11 lab 174108: the gesture's floor (18 cm) left the gripper 24 cm over an object on a table 9 cm under the base
            want = inspect_goal_point(g['target'], g['tip'], self.inspect_standoff, self.inspect_min_z, self.inspect_finger)
            g['goal'] = self.straight_reachable(g['p0'], want, g['R'])
            self.get_logger().info(f'inspect: target {np.round(100 * g["target"], 1).tolist()} cm, the gripper to '
                                   f'{np.round(100 * g["goal"], 1).tolist()} cm')
            self.say_pub.publish(String(data='Looking there.'))
        # 27/11 (the user: "over the point it turns the gripper and moves very slowly, as if inspecting"): once there, a slow scan:
        # the wrist turned +-inspect_scan_deg (period inspect_scan_turn_s), the gripper on a circle of inspect_scan_r_m (period
        # inspect_scan_circle_s) around the point, straight down, both starting from zero (no jump)
        goal, R = g['goal'], g['R']
        # 27/11 (the user: "if the limit blocks it, it stops at the limit and inspects from there"): the scan starts at the spot, or
        # where the gripper has not moved for 0.5 s (held by the obstacle limit), around that point
        moved = float(np.linalg.norm(g['last'] - g.get('still_p', g['last'])))
        if moved > 0.003 or 'still_p' not in g:
            g['still_p'], g['still_t'] = g['last'].copy(), now
        if 'scan_t0' not in g and (float(np.linalg.norm(g['goal'] - g['last'])) < 0.01 or now - g['still_t'] > 0.5):
            if float(np.linalg.norm(g['goal'] - g['last'])) >= 0.01:
                self.get_logger().info(f'inspect: held {100 * float(np.linalg.norm(g["goal"] - g["last"])):.0f} cm short of the spot '
                                       '(an obstacle): scanning from here')
                g['goal'] = g['last'].copy()
            g['scan_t0'] = now
            self.get_logger().info('inspect: over the spot, scanning')
        if 'scan_t0' in g:
            ts = now - g['scan_t0']
            ramp = min(ts / 2.0, 1.0)
            a = 2.0 * np.pi * ts / self.inspect_scan_circle_s
            goal = g['goal'] + ramp * self.inspect_scan_r * np.array([np.sin(a), 1.0 - np.cos(a), 0.0])   # a circle through the point
            yaw = ramp * np.radians(self.inspect_scan_deg) * np.sin(2.0 * np.pi * ts / self.inspect_scan_turn_s)
            c, s_ = np.cos(yaw), np.sin(yaw)
            R = g['R'] @ np.array([[c, -s_, 0.0], [s_, c, 0.0], [0.0, 0.0, 1.0]])
        step, dt = goal - g['last'], min(max(now - g['tt'], 0.0), 0.1)
        n, cap = float(np.linalg.norm(step)), self.gesture_max_target_v * dt
        step = step * (cap / n) if n > cap else step
        # 27/11 lab 183829: the gesture's 12 cm obstacle margin blocked the scan (the inspected object itself 11 cm under the gripper,
        # by design): inspect's own, smaller margin
        keep_m = getattr(self, 'gesture_obstacle_margin', 0.12)
        self.gesture_obstacle_margin = self.inspect_obstacle_m
        try:
            g['last'] = g['last'] + self.obstacle_limit(now, step)
        finally:
            self.gesture_obstacle_margin = keep_m
        g['tt'] = now
        return g['last'].copy(), R.copy()
