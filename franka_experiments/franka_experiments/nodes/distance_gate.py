"""Distance gate — waits until no control point is closer than d_safe + margin, then exits.

From kuka-thales (cbf_check.launch.py there): the launch starts the CBF chain
only when this node exits cleanly. Until then the torque controller receives no τ_ff and holds
the arm, so a robot that would start already inside the barrier (the arm read as its own
obstacle, the table, a cable in view) does not move: this node logs which control point is
under the threshold and where the obstacle is, every `report_period` seconds.

Clear means: distances arriving on EVERY topic (the camera and, with human:=true, the human
arm), and every valid one ≥ d_safe + margin for `clear_time` seconds in a row. With
`joint_state_topic` set the robot must be publishing its state too. d_safe is params.d_safe of
fr3_control.yaml unless `threshold` is set. easy_torque.launch.py uses it the same way: the
perception starts first, the controller and the commanders when this node exits.
"""

from __future__ import annotations

import sys
import time
from functools import partial

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy

from franka_msgs.msg import MultiLinkDistance
from sensor_msgs.msg import JointState
from franka_experiments.utils.config import load_package_config
from franka_experiments.utils.params import declare_float, declare_str


class DistanceGate(Node):
    def __init__(self):
        super().__init__('distance_gate')
        topics = self.declare_parameter('topics', ['/cbf/per_link_distances']).value
        d_safe = float(load_package_config('control').get('params', {}).get('d_safe', 0.15))
        margin = declare_float(self, 'margin', 0.05, minimum=0.0, description='[m] over d_safe')
        threshold = declare_float(self, 'threshold', 0.0, minimum=0.0,
                                  description='[m]; 0 = d_safe + margin')
        self.threshold = threshold if threshold > 0.0 else d_safe + margin
        self.clear_time = declare_float(self, 'clear_time', 2.0, positive=True, description='[s]')
        self.report_period = declare_float(self, 'report_period', 2.0, positive=True,
                                           description='[s]')
        self.label = declare_str(self, 'label', 'CBF', description='what waits for the gate')

        qos = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.topics = [t for t in topics if t]
        for topic in self.topics:
            self.create_subscription(MultiLinkDistance, topic,
                                     partial(self._on_distances, topic), qos)
        # per topic: last message, clear since, control points under the threshold
        self.last_msg = {t: None for t in self.topics}
        self.clear_since = {t: None for t in self.topics}
        self.worst = {t: {} for t in self.topics}
        js_topic = declare_str(self, 'joint_state_topic', '', allow_empty=True,
                               description="also wait for the robot's state ('' = no)")
        self.js_seen = not js_topic
        if js_topic:
            self.create_subscription(JointState, js_topic, self._on_joint_state, qos)
        self.done = False
        self.t_start = time.monotonic()
        self.last_report = self.t_start
        self.create_timer(0.1, self._tick)
        self.get_logger().info(
            f'{self.label} starts when every control point stays ≥ {self.threshold:.2f} m from '
            f'any obstacle for {self.clear_time:g} s ({", ".join(t for t in topics if t)})')

    def _on_joint_state(self, _msg):
        self.js_seen = True

    def _on_distances(self, topic, msg):
        now = time.monotonic()
        self.last_msg[topic] = now
        under = {}
        for i, link in enumerate(msg.links):
            if link.valid and link.distance < self.threshold:
                p = link.closest_point_human
                under[f'{link.robot_link_name}[{i}]'] = (link.distance, (p.x, p.y, p.z))
        self.worst[topic] = under
        if under:
            self.clear_since[topic] = None
        elif self.clear_since[topic] is None:
            self.clear_since[topic] = now

    def _tick(self):
        now = time.monotonic()
        silent = [t for t in self.topics
                  if self.last_msg[t] is None or now - self.last_msg[t] > 1.0]
        for t in silent:
            self.clear_since[t] = None
        if silent or not self.js_seen:
            if now - self.last_report >= self.report_period:
                self.last_report = now
                what = (f'no distances on {", ".join(silent)}: is the obstacle source running '
                        '(real_time_distance and the camera or the bag, human_distance)?'
                        if silent else 'no joint state yet: is the robot up?')
                self.get_logger().warn(f'{self.label} waiting, {what}')
            return
        clear = all(self.clear_since[t] is not None and now - self.clear_since[t] >= self.clear_time
                    for t in self.topics)
        if clear:
            self.get_logger().info(f'all control points ≥ {self.threshold:.2f} m for '
                                   f'{self.clear_time:g} s: starting the {self.label}')
            self.done = True
            return
        worst = {k: v for w in self.worst.values() for k, v in w.items()}
        if worst and now - self.last_report >= self.report_period:
            self.last_report = now
            items = sorted(worst.items(), key=lambda kv: kv[1][0])
            text = ', '.join(f'{k} {d:.3f} m (obstacle at {p[0]:+.2f} {p[1]:+.2f} {p[2]:+.2f})'
                             for k, (d, p) in items[:4])
            self.get_logger().warn(
                f'{self.label} NOT started, under {self.threshold:.2f} m: {text}. Remove the '
                'obstacle, or check the mask in the overlay if it is the arm itself')


def main(args=None):
    rclpy.init(args=args)
    node = DistanceGate()
    try:
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=0.1)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception:  # noqa: BLE001 - after a SIGTERM the context goes away mid-spin
        if rclpy.ok():
            raise
    done = node.done
    node.destroy_node()
    rclpy.try_shutdown()
    sys.exit(0 if done else 1)


if __name__ == '__main__':
    main()
