#!/usr/bin/env python3
"""Prova del pianificatore del FR3 (franka_thales_experiments ruckig_follower) nel gemello, senza cervello (1/12/2026).

Gira nel container franka_ros2 (lancia tutto prova_follower.sh). Pubblica /handover/tcp_target + twist a 100 Hz (come il cervello):
il TCP di partenza, poi un movimento a campana (minimum-jerk) di `--amp` m avanti-indietro lungo y in `--period` s, ripetuto,
e alla fine fermo. Registra i giunti (/NS_1/joint_states, 1 kHz) e a fine prova stampa: errore TCP-bersaglio, velocita' massima,
accelerazione rms e jerk p95 del TCP (FK dei giunti, come motion_csv.py: 100 Hz, media su 5 campioni), riflessi del firmware.
  python3 prova_follower.py --secs 14 --out /ros2_ws/src/risultati/prova_follower.npz"""
import argparse
import json

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped, TwistStamped
from rclpy.node import Node
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import JointState
from std_msgs.msg import String

from franka_thales_experiments.utils.robot_description import joint_names, tcp_frame, urdf_xml


class Prova(Node):
    def __init__(self, a):
        super().__init__('prova_follower', parameter_overrides=[rclpy.parameter.Parameter('use_sim_time', value=True)])
        import pinocchio as pin
        self.pin, self.m = pin, pin.buildModelFromXML(urdf_xml())
        self.d, self.fid = self.m.createData(), self.m.getFrameId(tcp_frame())
        self.idx = [self.m.joints[self.m.getJointId(n)].idx_q for n in joint_names()]
        self.a, self.T0, self.t0 = a, None, None
        self.log, self.tgt, self.reflex = [], [], []
        self.pub = self.create_publisher(PoseStamped, '/handover/tcp_target', 1)
        self.tw = self.create_publisher(TwistStamped, '/handover/tcp_target_twist', 1)
        self.create_subscription(JointState, '/NS_1/joint_states', self.on_js, 10)
        self.create_subscription(String, '/grasp_sim/reflex', lambda m: self.reflex.append(m.data), 10)
        self.create_timer(0.01, self.tick)

    def fk(self, q):
        x = self.pin.neutral(self.m); x[self.idx] = q
        self.pin.framesForwardKinematics(self.m, self.d, x)
        return self.d.oMf[self.fid].homogeneous.copy()

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_js(self, m):
        pos = dict(zip(m.name, m.position))
        if not all(n in pos for n in joint_names()):
            return
        q = np.array([pos[n] for n in joint_names()])
        t = m.header.stamp.sec + 1e-9 * m.header.stamp.nanosec
        if self.T0 is None and t > 0.5:
            self.T0, self.t0 = self.fk(q), t + 1.0
        self.log.append([t, *q])

    def tick(self):
        if self.T0 is None:
            return
        t = self.now() - self.t0
        if t < 0.0:
            return
        P = self.a.period
        k = t / P
        if k < self.a.cycles:
            s = k % 1.0
            u = 2.0 * s if s < 0.5 else 2.0 - 2.0 * s                 # avanti nella prima meta', indietro nella seconda
            du = (2.0 if s < 0.5 else -2.0) / P
            mj = 10 * u ** 3 - 15 * u ** 4 + 6 * u ** 5               # minimum-jerk 0 -> 1
            dmj = (30 * u ** 2 - 60 * u ** 3 + 30 * u ** 4) * du
            y, vy = self.a.amp * mj, self.a.amp * dmj
        else:
            y, vy = 0.0, 0.0
        p = self.T0[:3, 3] + np.array([0.0, y, 0.0])
        q = Rotation.from_matrix(self.T0[:3, :3]).as_quat()
        st = self.get_clock().now().to_msg()
        msg = PoseStamped(); msg.header.stamp, msg.header.frame_id = st, 'base'
        msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = map(float, p)
        msg.pose.orientation.x, msg.pose.orientation.y, msg.pose.orientation.z, msg.pose.orientation.w = map(float, q)
        tw = TwistStamped(); tw.header = msg.header; tw.twist.linear.y = float(vy)
        self.pub.publish(msg); self.tw.publish(tw)
        self.tgt.append([self.now(), *p])

    def report(self, out):
        L = np.array(self.log); G = np.array(self.tgt)
        if len(L) < 100 or len(G) < 10:
            return {'errore': 'pochi dati', 'giunti': len(L), 'bersagli': len(G)}
        np.savez(out, js=L, tgt=G)
        t = L[:, 0]; keep = t >= self.t0
        L, t = L[keep], t[keep]
        P = np.array([self.fk(q)[:3, 3] for q in L[::10, 1:]]); tt = t[::10]      # 100 Hz
        Ps = np.array([np.convolve(P[:, i], np.ones(5) / 5, 'same') for i in range(3)]).T[2:-2]; ts = tt[2:-2]
        dt = np.median(np.diff(ts))
        v = np.gradient(Ps, dt, axis=0); acc = np.gradient(v, dt, axis=0); jer = np.gradient(acc, dt, axis=0)
        gi = np.interp(ts, G[:, 0], G[:, 2])
        err = np.abs(Ps[:, 1] - gi)
        return {'durata_s': round(float(ts[-1] - ts[0]), 1), 'giunti_hz': round(float(1.0 / np.median(np.diff(t))), 1),
                'errore_y_mediano_cm': round(100 * float(np.median(err)), 2), 'errore_y_max_cm': round(100 * float(err.max()), 2),
                'vel_max_m_s': round(float(np.linalg.norm(v, axis=1).max()), 3),
                'acc_rms_m_s2': round(float(np.sqrt((np.linalg.norm(acc, axis=1) ** 2).mean())), 3),
                'jerk_p95_m_s3': round(float(np.percentile(np.linalg.norm(jer, axis=1), 95)), 2),
                'riflessi': self.reflex}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--secs', type=float, default=14.0); ap.add_argument('--amp', type=float, default=0.2)
    ap.add_argument('--period', type=float, default=4.0); ap.add_argument('--cycles', type=int, default=2)
    ap.add_argument('--out', default='/ros2_ws/src/risultati/prova_follower.npz')
    a = ap.parse_args()
    rclpy.init(); n = Prova(a)
    while rclpy.ok() and (n.t0 is None or n.now() - n.t0 < a.secs):
        rclpy.spin_once(n, timeout_sec=0.1)
    print(json.dumps(n.report(a.out)), flush=True)
    n.destroy_node(); rclpy.shutdown()


if __name__ == '__main__':
    main()
