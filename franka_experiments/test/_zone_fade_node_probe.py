#!/usr/bin/env python3
"""Drive the REAL cbf_safety_filter node in-process and report what STEP 3a did.

Helper of test_zone_task_fade_switch.py (run there as a subprocess, one per arm,
so each arm gets its own rclpy context and its own global --ros-args).

usage: _zone_fade_node_probe.py <gap_m> <ros-args...>
Prints one JSON object: the ladder's task weight, the filter's w_task, the mean
published q̈_safe over the last ticks, and the obstacle rows' scheduled gains.
"""
import json
import sys
import threading
import time

import numpy as np
import rclpy
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray
from geometry_msgs.msg import Point
from franka_msgs.msg import MultiLinkDistance, LinkDistance

from franka_experiments.nodes.cbf_safety_filter import CBFSafetyFilter, FR3_JOINTS

GAP = float(sys.argv[1])
Q = np.array([0.0, -0.4, 0.0, -1.8, 0.0, 1.6, 0.8])
QDOT = np.array([0.05, -0.04, 0.03, 0.05, -0.02, 0.04, 0.0])
NOM = np.array([2.0, -1.0, 0.5, 0.0, 0.3, -0.2, 0.1])


class Stimulus(Node):
    def __init__(self):
        super().__init__('zone_fade_probe_stimulus')
        self.out = []
        self.pub_js = self.create_publisher(JointState, '/NS_1/franka/joint_states', 10)
        self.pub_nom = self.create_publisher(Float64MultiArray, '/NS_1/qddot_nom', 10)
        self.pub_dist = self.create_publisher(
            MultiLinkDistance, '/cbf/per_link_distances',
            QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
        self.create_subscription(Float64MultiArray, '/NS_1/qddot_safe',
                                 lambda m: self.out.append(np.array(m.data)), 10)
        self.create_timer(0.01, self._js)
        self.create_timer(0.02, self._nom)
        self.create_timer(1.0 / 30.0, self._dist)

    def _js(self):
        m = JointState()
        m.header.stamp = self.get_clock().now().to_msg()
        m.name = list(FR3_JOINTS)
        m.position = Q.tolist()          # held still: a constant state, so the
        m.velocity = QDOT.tolist()       # steady-state output is deterministic
        self.pub_js.publish(m)

    def _nom(self):
        self.pub_nom.publish(Float64MultiArray(data=NOM.tolist()))

    def _dist(self):
        ld = LinkDistance()
        ld.robot_link_name = 'fr3_link5'
        ld.distance = GAP
        ld.closest_point_robot = Point(x=0.3, y=0.0, z=0.6)
        ld.closest_point_human = Point(x=0.3, y=GAP, z=0.6)
        ld.confidence = 0.9
        ld.valid = True
        m = MultiLinkDistance()
        m.header.stamp = self.get_clock().now().to_msg()
        m.links = [ld]
        self.pub_dist.publish(m)


def main():
    rclpy.init(args=sys.argv)
    flt = CBFSafetyFilter()
    stim = Stimulus()
    ex = MultiThreadedExecutor(num_threads=4)
    ex.add_node(flt)
    ex.add_node(stim)
    th = threading.Thread(target=ex.spin, daemon=True)
    th.start()
    time.sleep(3.0)
    con = flt._con
    out = np.array(stim.out[-30:]) if stim.out else np.zeros((0, 7))
    rep = {
        'zones': flt._zones is not None,
        'fade_flag': getattr(flt.P, 'zone_task_fade_enabled', None),
        'ladder_task_w': None if flt._zones is None else float(flt._zones.task_w),
        'diag_w_task': float(flt._diag_w_task),
        'n_out': len(stim.out),
        'qddot_safe_mean': out.mean(axis=0).tolist() if len(out) else None,
        'qddot_safe_spread': float(np.ptp(out, axis=0).max()) if len(out) else None,
        'd_obs_min': None if con is None else float(con.d_obs_min),
        'k0_row': None if con is None or con.k0_row is None else con.k0_row.tolist(),
        'k1_row': None if con is None or con.k1_row is None else con.k1_row.tolist(),
        'G': None if con is None else np.asarray(con.G).tolist(),
        'k_brake': float(flt.P.k_brake),
    }
    ex.shutdown(timeout_sec=1.0)
    print('PROBE ' + json.dumps(rep))
    sys.stdout.flush()
    import os
    os._exit(0)          # skip rclpy teardown (F-8-59: shutdown under a live spin aborts)


if __name__ == '__main__':
    main()
