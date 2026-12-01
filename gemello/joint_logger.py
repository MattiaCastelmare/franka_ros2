#!/usr/bin/env python3
"""Joint + phase logger of a full-simulation run (10/11): /NS_1/joint_states and /handover/grasp_phase to <out>.npz, saved
every 20 s and at exit; for the motion metrics of the approach to the pregrasp (motion_metrics.py).
  ROS_DOMAIN_ID=87 ROS_LOCALHOST_ONLY=1 python3 joint_logger.py <out.npz>"""
import sys
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState
from std_msgs.msg import String


class Logger(Node):
    def __init__(self, out):
        super().__init__('joint_logger')
        self.out, self.js, self.ph, self.names = out, [], [], None
        self.create_subscription(JointState, '/NS_1/joint_states', self.on_js, qos_profile_sensor_data)
        self.create_subscription(String, '/handover/grasp_phase', self.on_phase, 10)
        # 12/11 night: the hand of the simulation too (its true palm), for the delay of the TCP on the hand
        from geometry_msgs.msg import PoseStamped
        self.hand = []
        self.create_subscription(PoseStamped, '/grasp_sim/hand_target', lambda m: self.hand.append(
            [m.header.stamp.sec + 1e-9 * m.header.stamp.nanosec, m.pose.position.x, m.pose.position.y, m.pose.position.z]), 10)
        self.create_timer(20.0, self.save)

    def on_js(self, m):
        if self.names is None:
            self.names = list(m.name)
        self.t = m.header.stamp.sec + 1e-9 * m.header.stamp.nanosec  # simulation time
        self.js.append([self.t] + list(m.position))

    def on_phase(self, m):
        p = m.data.split('|')[0]
        if not self.ph or self.ph[-1][1] != p:
            self.ph.append((getattr(self, 't', 0.0), p))

    def save(self):
        if self.js:
            n = min(len(r) for r in self.js)
            import os
            tmp = self.out + '.tmp.npz'  # 12/11 night: atomic (a kill during the write left an empty file)
            np.savez_compressed(tmp, hand=np.array(getattr(self, 'hand', []) or np.zeros((0, 4))), js=np.array([r[:n] for r in self.js], np.float32 if False else np.float64),
                                names=np.array(self.names or []), ph_t=np.array([p[0] for p in self.ph]),
                                ph=np.array([p[1] for p in self.ph]))
            os.replace(tmp, self.out)


def main():
    rclpy.init()
    n = Logger(sys.argv[1])
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    n.save()


if __name__ == '__main__':
    main()
