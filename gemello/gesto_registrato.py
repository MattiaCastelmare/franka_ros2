#!/usr/bin/env python3
"""A gesture recorded in the lab played to the real brain and planner on the simulated FR3 (22/12/2026): the scenario of
gemello/gesto_registrato.launch.py. The recorded hand state, body, observer and obstacle distances, on the twin's clock; the command 'gesture' at t = 0.

  -p bag:=<run>/bag -p t0:=<time of the command in the bag> -p seconds:=8.5 -p out:=<file.npz>
  -p mode:=commands: the recorded hand, object, grasps AND voice commands at their own times (GRASP_SIM_Q0: the arm's joints then)
  -p mode:=recorded | normal | follow | grasp (the recorded hand, object and grasps) | inspect (-p target:=x,y,z -p tip:=x,y,z)   normal: the recorded person, the hand from t_still kept where it was plus smooth strokes of 15 cm (up, down,
                               to the person's left, to their front), with the noise of the recorded still hand"""
import copy
import os
import subprocess

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import JointState
from std_msgs.msg import String

from franka_thales_experiments.utils.urdf_chain import KinematicChain

TOPICS = ['/handover/hand_state', '/handover/gesture', '/handover/observer', '/cbf/per_link_distances']
FOLLOW = ['/handover/d405_hold', '/handover/d455_hold', '/handover/d455_object', '/handover/hand_object', '/handover/d405_object', '/handover/grasp_pose',
          '/handover/distance', '/handover/hand_tracking_filtered', '/handover/command']   # mode follow: also the object and the grasps, as recorded
START = 2.5     # s of recording before the command


def cache(bag, out):
    """The replay's topics of a whole run in one light file (a run of 3 GB of images took 100 s to read at every replay):
    python3 gesto_registrato.py cache <run>/bag <out.pkl>, then -p bag:=<out.pkl>"""
    import pickle
    import rosbag2_py
    r = rosbag2_py.SequentialCompressionReader()
    r.open(rosbag2_py.StorageOptions(uri=bag, storage_id='sqlite3'), rosbag2_py.ConverterOptions('', ''))
    r.set_filter(rosbag2_py.StorageFilter(topics=TOPICS + FOLLOW))
    types, out_ = {t.name: t.type for t in r.get_all_topics_and_types() if t.name in TOPICS + FOLLOW}, []
    while r.has_next():
        k, b, t = r.read_next()
        out_.append((t * 1e-9, k, bytes(b)))
    pickle.dump((types, out_), open(out, 'wb'))
    print(len(out_), 'messages')


def read(bag, t0, seconds):
    if bag.endswith('.pkl'):
        import pickle
        types, E = pickle.load(open(bag, 'rb'))
        types = {k: get_message(v) for k, v in types.items()}
        return [(t - t0, k, deserialize_message(b, types[k])) for t, k, b in E if -START <= t - t0 <= seconds], types
    import rosbag2_py
    r = rosbag2_py.SequentialCompressionReader()
    r.open(rosbag2_py.StorageOptions(uri=bag, storage_id='sqlite3'), rosbag2_py.ConverterOptions('', ''))
    r.set_filter(rosbag2_py.StorageFilter(topics=TOPICS + FOLLOW))
    types, out = {t.name: get_message(t.type) for t in r.get_all_topics_and_types()}, []
    while r.has_next():
        k, b, t = r.read_next()
        t = t * 1e-9 - t0
        if -START <= t <= seconds:
            out.append((t, k, deserialize_message(b, types[k])))
    return out, types


def turn_body(text, R, o):
    """The tracker's body string with the person turned by R about the vertical through o."""
    out = []
    for x in text.split():
        k, _, v = x.partition('=')
        if k in ('shoulders', 'shoulders_in', 'hips', 'hips_in', 'nose', 'torso_n'):
            a = np.array([float(c) for c in v.split(',')]).reshape(-1, 3)
            a = a @ R.T if k == 'torso_n' else (a - o) @ R.T + o
            x = k + '=' + ','.join(f'{c:.3f}' for c in a.ravel())
        out.append(x)
    return ' '.join(out)


def strokes(t):
    """Displacement (up, side, forward) [m] of the hand, 1.5 s per stroke, smooth, 0.7 s still between them."""
    d, t = np.zeros(3), t - 1.5
    for axis, a in ((0, 0.15), (0, -0.15), (1, 0.15), (1, -0.15), (2, 0.12), (2, -0.12)):
        s = np.clip(t / 1.5, 0.0, 1.0)
        d[axis] += a * (10 * s ** 3 - 15 * s ** 4 + 6 * s ** 5)
        t -= 2.2
    return d


class RecordedGesture(Node):
    def __init__(self):
        super().__init__('gesto_registrato')
        par = lambda k, v: self.declare_parameter(k, v).value
        # commands: pre = a command given at t = 0 (the recording started before); wrench = the real forces of the gives (npz t, f), on /replay/wrench
        self.pre, wf = [('' if v == 'none' else v) for v in (str(par('pre', 'none')), str(par('wrench', 'none')))]
        self.seconds, self.mode, self.out = float(par('seconds', 8.0)), str(par('mode', 'recorded')), str(par('out', '/tmp/gesto.npz'))
        t0, still = float(par('t0', 0.0)), float(par('t_still', 0.0))
        self.facing = float(par('facing_deg', -999.0))   # normal: where the person faces (base frame; 180 = the robot, 0 = as the robot)
        self.E, types = read(str(par('bag', '')), t0, self.seconds)
        if self.mode == 'inspect':   # the obstacle distances of the still robot, repeated
            far = [e[2] for e in self.E if e[1] == TOPICS[3] and e[0] < 0.0][-30:]
            self.seconds = float(par('inspect_s', 14.0))
            self.E = [(-START + k / 30.0, TOPICS[3], far[k % len(far)]) for k in range(int(30 * (self.seconds + START)))]
        if self.mode == 'normal':
            self.E = self.normal(still)
        if float(par('reach', 0.0)) > 0.0:
            self.judge_again(float(self.get_parameter('reach').value))
        self.pubs = {k: self.create_publisher(types[k], k, 10) for k in TOPICS + FOLLOW if k in types}
        # mode inspect: the command 'inspect', the pointed spot (what hand_tracker publishes) after 0.3 s
        self.target, self.tip = [np.array([float(a) for a in str(par(k, v)).split(',')]) for k, v in (('target', '0.5,-0.15,0.05'), ('tip', '0.65,-0.25,0.15'))]
        self.spot = self.create_publisher(String, '/handover/inspect_target', 5)
        self.spotted = False
        self.cmd = self.create_publisher(String, '/handover/command', 10)
        self.create_subscription(JointState, '/NS_1/franka/joint_states', self.on_joints, 50)
        self.create_subscription(PoseStamped, '/handover/tcp_target', lambda m: self.T.append(
            (self.now() - self.t0, m.pose.position.x, m.pose.position.y, m.pose.position.z)) if self.t0 else None, 50)
        self.create_subscription(String, '/handover/grasp_phase', self.on_phase, 20)
        urdf = subprocess.run(['xacro', '/ros2_ws/install/franka_description/share/franka_description/robots/fr3/fr3.urdf.xacro', 'hand:=true'],
                              capture_output=True, text=True).stdout
        self.chain = KinematicChain.from_urdf(urdf, 'base', 'fr3_hand_tcp')
        # human: the person's track (grasp_sim/human/lab_track.py): the twin's person stands, turns and moves the arm as the one recorded
        self.K, self.kn = None, -1
        hf = str(par('human', 'none'))
        if hf != 'none':
            from std_msgs.msg import Float64MultiArray
            self.F64 = Float64MultiArray
            z = np.load(hf, allow_pickle=True)
            self.K = {k: z[k] for k in z.files}
            self.K['t'] = self.K['t'] - t0
            self.kpub, self.hpub = self.create_publisher(Float64MultiArray, '/grasp_sim/person', 10), self.create_publisher(PoseStamped, '/grasp_sim/hand_target', 10)
        self.W, self.wi = None, 0
        if wf:
            from geometry_msgs.msg import WrenchStamped
            z = np.load(wf)
            self.Wt, self.W, self.WS = z['t'] - t0, z['f'], WrenchStamped
            self.wpub = self.create_publisher(WrenchStamped, '/replay/wrench', 10)
        self.t0, self.i, self.sent, self.T, self.J, self.H, self.phases, self.nj = None, 0, False, [], [], [], [], 0
        self.create_timer(0.005, self.tick)

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def judge_again(self, reach):
        """The recorded observer's in_play computed again with observer_min_reach_m = reach (the lab's other limits)."""
        import yaml
        from franka_thales_experiments.follow.gesture import parse_body
        from franka_thales_experiments.utils.interaction_observer import InteractionObserver
        c = yaml.safe_load(open('/ros2_ws/src/franka_thales_experiments/config/hand_tracking.yaml'))
        found = []

        def walk(d):
            for k, v in d.items():
                if isinstance(v, dict):
                    walk(v)
                elif k.startswith('observer_'):
                    found.append((k[9:], v))
        walk(c)
        y = dict(found)
        ob = InteractionObserver(**{k: float(y[k]) for k in ('max_dist', 'offer_zone', 'offer_reach', 'offer_win', 'offer_back', 'offer_back_s', 'offer_back_v',
                                                             'offer_back_lead', 'offer_back_min', 'palm_min_cutoff', 'palm_beta', 'hold_s')},
                                 offer_back_frames=int(y['offer_back_frames']),
                                 limits={**{k: float(y[k]) for k in ('max_base_m', 'min_fwd_m', 'min_h_rel', 'min_face_m')}, 'min_reach_m': reach})
        old = new = n = 0
        last = None
        for t, k, m in self.E:
            if k == TOPICS[0] and m.position_valid:
                p = m.palm_position
                last = ob.update(t, (p.x, p.y, p.z))
            elif k == TOPICS[1]:
                b = parse_body(m.data)
                if b:
                    ob.update_body(t, np.r_[b[0], b[1]], self.hips(m.data), None)
            elif k == TOPICS[2] and last is not None:
                n, old, new = n + 1, old + bool(m.in_play), new + bool(last[0])
                m.in_play, m.in_play_reason, m.base_distance = bool(last[0]), last[1], float(last[2])
        self.get_logger().info(f'observer judged again (reach {reach}): in play {100 * old / max(n, 1):.0f} % -> {100 * new / max(n, 1):.0f} % of {n}')

    @staticmethod
    def hips(text):
        for x in text.split():
            if x.startswith('hips='):
                return np.array([float(c) for c in x[5:].split(',')])
        return None

    def normal(self, still):
        """The person of the recording around t = still, repeated, the hand on smooth strokes."""
        win = [e for e in self.E if still - 0.35 <= e[0] <= still + 0.35]
        hands = [e for e in win if e[1] == TOPICS[0] and e[2].position_valid]
        c = np.mean([[m.palm_position.x, m.palm_position.y, m.palm_position.z] for _, _, m in hands], axis=0)
        # the body (shoulders, torso) is not in every message: the ones that have it, in turn, 30 a second
        seen = [e for e in self.E if e[1] == TOPICS[1] and 'shoulders=' in e[2].data and e[0] <= still]
        body = [e[2] for e in seen[-40:]]
        self.get_logger().info(f'normal: {len(seen)} body samples before the still hand, {len(hands)} hands')
        win = [e for e in win if e[1] != TOPICS[1]]
        S = np.array([[float(c) for c in m.data.split('shoulders=')[1].split()[0].split(',')] for m in body])
        o = np.median((S[:, :3] + S[:, 3:]) / 2.0, axis=0)
        left = np.median(S[:, :3] - S[:, 3:], axis=0)
        left[2] = 0.0
        left /= np.linalg.norm(left)
        ahead = np.cross(left, [0.0, 0.0, 1.0])
        if (c - o) @ ahead < 0:
            left, ahead = -left, -ahead
        R = np.eye(3)
        if self.facing > -900.0:
            a = np.radians(self.facing) - np.arctan2(ahead[1], ahead[0])
            R = np.array([[np.cos(a), -np.sin(a), 0.0], [np.sin(a), np.cos(a), 0.0], [0.0, 0.0, 1.0]])
            body = [String(data=turn_body(m.data, R, o)) for m in body]
        left, ahead = R @ left, R @ ahead
        self.axes = np.array([left, ahead])
        self.get_logger().info(f'normal: the person faces {np.degrees(np.arctan2(ahead[1], ahead[0])):.0f} deg')
        out, t = [], -START
        self.seconds = 16.5
        out += [(-START + k / 30.0, TOPICS[1], body[k % len(body)]) for k in range(int(30 * (self.seconds + START)))] if body else []
        while t < self.seconds:
            for e in win:
                m = copy.deepcopy(e[2])
                tt = t + e[0] - (still - 0.35)
                if e[1] == TOPICS[0]:
                    up, side, fwd = strokes(tt)
                    d = side * left + fwd * ahead + np.array([0.0, 0.0, up])      # along the PERSON's axes
                    v = (np.array(strokes(tt + 0.01)) - np.array(strokes(tt - 0.01))) / 0.02
                    p = m.palm_position
                    x = R @ (np.array([p.x, p.y, p.z]) - o) + o + d
                    p.x, p.y, p.z = map(float, x)
                    w = m.palm_velocity
                    w.x, w.y, w.z = map(float, v[1] * left + v[2] * ahead + np.array([0.0, 0.0, v[0]]))
                out.append((tt, e[1], m))
            t += 0.70
        return sorted(out, key=lambda e: e[0])

    def on_joints(self, m):
        self.nj += 1
        if self.t0 is None or self.nj % 5:
            return
        d = dict(zip(m.name, m.position))
        q = np.zeros(self.chain.n_joints)
        q[:7] = [d[f'fr3_joint{i}'] for i in range(1, 8)]
        self.J.append((self.now() - self.t0, *self.chain.forward(q)[:3, 3], *q[:7]))

    def on_phase(self, m):
        if self.t0 and (not self.phases or self.phases[-1][1] != m.data):
            self.phases.append((round(self.now() - self.t0, 2), m.data))

    def tick(self):
        now = self.now()
        if self.nj < 50 or now < 1.0:
            return
        if self.t0 is None:
            self.t0 = now + START + 1.0
        t = now - self.t0
        while self.i < len(self.E) and self.E[self.i][0] <= t:
            tt, k, m = self.E[self.i]
            self.i += 1
            if hasattr(m, 'header'):
                ns = int((self.t0 + tt) * 1e9)
                old = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
                m.header.stamp.sec, m.header.stamp.nanosec = ns // 10 ** 9, ns % 10 ** 9
                for f in ('source_stamp', 'valid_until', 'detection_stamp'):   # moved with the header
                    x = getattr(m, f, None)
                    if x is not None and x.sec:
                        n2 = ns + int((x.sec + x.nanosec * 1e-9 - old) * 1e9)
                        x.sec, x.nanosec = n2 // 10 ** 9, n2 % 10 ** 9
            if k == '/handover/command' and self.mode != 'commands':
                continue
            self.pubs[k].publish(m)
            if k == TOPICS[0]:
                p = m.palm_position
                self.H.append((tt, p.x, p.y, p.z, m.position_valid, m.physical_hand))
        if self.K is not None:
            k = int(np.clip(np.searchsorted(self.K['t'], t), 0, len(self.K['t']) - 1))
            if k != self.kn and self.K['valid'][k]:
                self.kn = k
                self.kpub.publish(self.F64(data=[*map(float, self.K['stand'][k]), *map(float, self.K['facing'][k]), float(str(self.K['side']) == 'r')]))
                h = PoseStamped()
                h.header.stamp = self.get_clock().now().to_msg()
                h.pose.position.x, h.pose.position.y, h.pose.position.z = map(float, self.K['palm'][k])
                o = h.pose.orientation
                o.x, o.y, o.z, o.w = map(float, Rotation.from_matrix(self.K['R'][k]).as_quat())
                self.hpub.publish(h)
        if self.W is not None:
            m = self.WS()
            m.header.stamp = self.get_clock().now().to_msg()
            k = int(np.searchsorted(self.Wt, t))
            f = self.W[k] if k < len(self.Wt) and self.Wt[k] - t < 0.05 else np.zeros(3)
            m.wrench.force.x, m.wrench.force.y, m.wrench.force.z = map(float, f)
            self.wpub.publish(m)
        if t >= 0.0 and not self.sent and self.mode == 'commands' and self.pre:
            self.sent = True
            self.cmd.publish(String(data=self.pre))
        if t >= 0.0 and not self.sent and self.mode != 'commands':
            self.sent = True
            self.cmd.publish(String(data=self.mode if self.mode in ('inspect', 'follow', 'grasp') else 'gesture'))
        if self.mode == 'inspect' and t >= 0.3 and not self.spotted:
            self.spotted = True
            self.spot.publish(String(data='target=%.3f,%.3f,%.3f tip=%.3f,%.3f,%.3f' % (*self.target, *self.tip)))
        if t > self.seconds + 0.7:
            np.savez(self.out, H=np.array(self.H), T=np.array(self.T), J=np.array(self.J), phases=np.array([f'{a} {b}' for a, b in self.phases]))
            self.get_logger().info(f'saved {self.out}: {self.phases}')
            os._exit(0)


def main():
    import sys
    if len(sys.argv) > 3 and sys.argv[1] == 'cache':
        return cache(sys.argv[2], sys.argv[3])
    rclpy.init()
    rclpy.spin(RecordedGesture())


if __name__ == '__main__':
    main()
