#!/usr/bin/env python3
"""Move the FR3 to a named joint pose on the running robot layer (voice "franka home" / "franka work").

From kuka-thales's pose_server (there on KUKA's joint_trajectory_controller). Here the arm moves through the same
chain as a task: a joint-space quintic from the measured state to the pose, sent as q̈ on /NS_1/qddot_safe
(feedforward + a joint PD), which qddot_to_torque turns into τ_ff and rt_torque_controller integrates into its
reference. So it needs the robot layer of easy_torque (robot_layer:=only: driver or twin, qddot_to_torque) and
NOTHING else commanding the arm (no task running: the voice supervisor ends it first).

  ros2 run franka_experiments pose_server --ros-args -p goto:=work -p exit_after_goto:=true

Named poses in config/poses.yaml (poses_file). A pose outside the CBF's joint ranges minus limit_margin_deg is
refused. The move lasts max(min_time, 1.875·max|Δq| / peak_speed) (the quintic's peak speed is 1.875 Δq / T); after
it the PD holds the pose until every joint is within tolerance and still, then the node exits (0) with
exit_after_goto, else it keeps holding. Exit 1: pose unknown or refused, no joint state, or not reached in
goto_timeout.
"""

from __future__ import annotations

import os
import sys
import time

import numpy as np
import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray

from franka_experiments.utils.constants import FR3_JOINT_NAMES

QDDOT_MAX = np.array([6.0, 2.585, 3.5, 4.0, 6.0, 5.5, 6.0])   # [rad/s²] the CBF's box (fr3_control.yaml, capped 6)


def quintic(q0, q1, T, t):
    """(q, q̇, q̈) of the rest-to-rest quintic from q0 to q1 over T, at t (clamped to [0, T])."""
    s = float(np.clip(t / T, 0.0, 1.0))
    d = np.asarray(q1) - np.asarray(q0)
    pos = 10 * s ** 3 - 15 * s ** 4 + 6 * s ** 5
    vel = (30 * s ** 2 - 60 * s ** 3 + 30 * s ** 4) / T
    acc = (60 * s - 180 * s ** 2 + 120 * s ** 3) / T ** 2
    return q0 + d * pos, d * vel, d * acc


def move_time(q0, q1, peak_speed, min_time):
    return max(float(min_time), 1.875 * float(np.max(np.abs(np.asarray(q1) - np.asarray(q0)))) / float(peak_speed))


def load_poses(path=''):
    path = path or os.path.join(get_package_share_directory('franka_experiments'), 'config', 'poses.yaml')
    with open(path, encoding='utf-8') as fh:
        return {k: np.asarray(v, dtype=float) for k, v in yaml.safe_load(fh)['poses'].items()}


def cbf_ranges():
    from franka_experiments.utils.cbf_hard_limits import FR3_VEL_Q_REF_LOWER, FR3_VEL_Q_REF_UPPER
    from franka_experiments.utils.config import load_franka_joint_limits
    jl = load_franka_joint_limits([f'joint{i}' for i in range(1, 8)])
    return np.maximum(jl['q_min'], FR3_VEL_Q_REF_LOWER), np.minimum(jl['q_max'], FR3_VEL_Q_REF_UPPER)


class PoseServer(Node):
    def __init__(self):
        super().__init__('pose_server')
        dp = self.declare_parameter
        self.poses = load_poses(str(dp('poses_file', '').value))
        self.goto = str(dp('goto', '').value)
        self.exit_after = bool(dp('exit_after_goto', False).value)
        self.peak_speed = float(dp('peak_speed', 0.4).value)        # [rad/s] fastest joint at the middle
        self.min_time = float(dp('min_time', 2.5).value)            # [s]
        self.margin = np.radians(float(dp('limit_margin_deg', 5.0).value))
        self.tol = float(dp('tolerance', 0.02).value)                # [rad] reached: every joint within this
        self.still = float(dp('still_speed', 0.02).value)            # [rad/s] ... and slower than this
        self.timeout = float(dp('goto_timeout', 60.0).value)         # [s]
        self.kp = float(dp('kp', 25.0).value)                        # [1/s²] joint PD on the quintic
        self.kd = float(dp('kd', 10.0).value)                        # [1/s]
        rate = float(dp('rate_hz', 200.0).value)
        self.pub = self.create_publisher(Float64MultiArray, str(dp('qddot_topic', '/NS_1/qddot_safe').value), 10)
        self.create_subscription(JointState, str(dp('joint_state_topic', '/NS_1/franka/joint_states').value),
                                 self._on_js, qos_profile_sensor_data)
        self.q = self.qd = None
        self.plan = None         # (q0, q1, T, t0)
        self.done = False
        self.code = 1
        self.t_start = time.monotonic()
        self.msg = Float64MultiArray()
        self.create_timer(1.0 / rate, self._tick)
        self.get_logger().info(f'pose_server: poses {sorted(self.poses)}'
                               + (f', going to {self.goto}' if self.goto else ''))

    def _on_js(self, msg):
        idx = {n: i for i, n in enumerate(msg.name)}
        if all(n in idx for n in FR3_JOINT_NAMES) and len(msg.velocity) == len(msg.name):
            self.q = np.array([msg.position[idx[n]] for n in FR3_JOINT_NAMES])
            self.qd = np.array([msg.velocity[idx[n]] for n in FR3_JOINT_NAMES])

    def _start(self):
        if self.goto not in self.poses:
            self.get_logger().error(f'no pose {self.goto!r} in {sorted(self.poses)}')
            return self._finish(1)
        q1 = self.poses[self.goto]
        lo, hi = cbf_ranges()
        bad = np.flatnonzero((q1 < lo + self.margin) | (q1 > hi - self.margin))
        if bad.size:
            self.get_logger().error(f'pose {self.goto} refused: joints {[int(j) + 1 for j in bad]} within '
                                    f'{np.degrees(self.margin):.0f} deg of the CBF ranges')
            return self._finish(1)
        T = move_time(self.q, q1, self.peak_speed, self.min_time)
        self.plan = (self.q.copy(), q1, T, time.monotonic())
        self.get_logger().info(f'to {self.goto} in {T:.1f} s (largest joint move '
                               f'{np.degrees(np.max(np.abs(q1 - self.q))):.0f} deg)')

    def _tick(self):
        if self.done or self.q is None:
            if not self.done and time.monotonic() - self.t_start > 10.0:
                self.get_logger().error('no joint state in 10 s: is the robot layer up?')
                self._finish(1)
            return
        if self.plan is None:
            if not self.goto:
                return
            self._start()
            if self.plan is None:
                return
        q0, q1, T, t0 = self.plan
        t = time.monotonic() - t0
        qd_ref, vd_ref, ad_ref = quintic(q0, q1, T, t)
        qdd = ad_ref + self.kp * (qd_ref - self.q) + self.kd * (vd_ref - self.qd)
        qdd = np.clip(qdd, -QDDOT_MAX, QDDOT_MAX)
        self.msg.data = qdd.tolist()
        self.pub.publish(self.msg)
        if t >= T:
            err = float(np.max(np.abs(q1 - self.q)))
            if err < self.tol and float(np.max(np.abs(self.qd))) < self.still:
                if self.code != 0:
                    self.get_logger().info(f'at {self.goto} (largest joint error {np.degrees(err):.2f} deg)')
                    self.code = 0
                if self.exit_after:
                    self._finish(0)
            elif t > T + self.timeout:
                self.get_logger().error(f'{self.goto} not reached: largest joint error {np.degrees(err):.1f} deg')
                self._finish(1)

    def _finish(self, code):
        self.code = code
        self.done = True


def main(args=None):
    rclpy.init(args=args)
    node = PoseServer()
    try:
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=0.05)
    except KeyboardInterrupt:
        pass
    code = node.code if node.done else 1
    node.destroy_node()
    rclpy.try_shutdown()
    sys.exit(code)


if __name__ == '__main__':
    main()
