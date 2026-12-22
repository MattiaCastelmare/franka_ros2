#!/usr/bin/env python3
"""Grasps without the D405 (21/12/2026: the FR3 without its hand and its wrist camera): a stand-in for the wrist camera's nodes.

For a lab session in which the real grasp cannot happen, but the whole cycle should run on the real arm with the real person: the
look, the follow, the descent (stopped short: the brain's grasp_stop_short_m), the closing of the fake hand
(scripts/fake_franka_hand.py), the lift and the give. Not a grasp planner: the grasp is the D455's object centre, approached
straight down, the fingers closing across the line from the robot's base to the object. Never with the real D405 nodes running
(the same topics twice).

  /handover/d405_hold (std_msgs/Int8, rate_hz): always 0 = 'nothing in the D405 image'; the brain then takes the D455's 'held' for it
      (follow/release.on_hold: the D455 held wins over the D405), so the look is confirmed by the D455 alone
  /handover/grasp_pose (GraspPose, grasp_hz): while the D455 object is fresh (<= max_age_s), its centroid raised above_m (0.06), tool z down; score 0.9
      on the gripper camera (gripper_camera true), valid for valid_s

  python3 scripts/d455_grasp_finto.py --ros-args [-p base_frame:=base] [-p grasp_topic:=/handover/grasp_pose] [-p publish_hold:=true]
"""
import numpy as np
import rclpy
from builtin_interfaces.msg import Time as TimeMsg
from franka_thales_msgs.msg import GraspPose, HandObjectState
from rclpy.node import Node
from scipy.spatial.transform import Rotation
from std_msgs.msg import Int8


def stamp(t):
    s = int(t)
    return TimeMsg(sec=s, nanosec=int(round((t - s) * 1e9)) % 1000000000)


class D455GraspFinto(Node):

    def __init__(self):
        super().__init__('d455_grasp_finto')
        par = lambda k, v: self.declare_parameter(k, v).value
        self.base = str(par('base_frame', 'base'))
        self.max_age, self.valid = float(par('max_age_s', 0.3)), float(par('valid_s', 0.5))
        self.width, self.score = float(par('width_m', 0.04)), float(par('score', 0.9))
        # the grasp point this far above the D455 centroid (21/12: on the centroid the twin's gripper hit the tops of the cans and boxes
        # while following, 20-190 N in 11 of 20 offers; the real D455 node gives no object size)
        self.above = float(par('above_m', 0.06))
        # 21/12 (twin P3: 26 of 33 descents ended 1.3 cm aside: a vertical tool 65-70 cm out is at the end of the FR3's reach): the tool leans
        # this much towards the robot
        self.lean = np.radians(float(par('lean_deg', 15.0)))
        self.obj = None
        self.create_subscription(HandObjectState, str(par('object_topic', '/handover/d455_object')), self.on_obj, 10)
        self.grasp_pub = self.create_publisher(GraspPose, str(par('grasp_topic', '/handover/grasp_pose')), 10)
        self.create_timer(1.0 / float(par('grasp_hz', 10.0)), self.publish_grasp)
        if bool(par('publish_hold', True)):
            self.hold_pub = self.create_publisher(Int8, '/handover/d405_hold', 10)
            self.create_timer(1.0 / float(par('rate_hz', 30.0)), lambda: self.hold_pub.publish(Int8(data=0)))
        self.get_logger().info('stand-in for the D405: grasps on the D455 object centre, straight down (no real grasp planning)')

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_obj(self, msg):
        c = np.array([msg.object_centroid_3d.x, msg.object_centroid_3d.y, msg.object_centroid_3d.z], float)
        if msg.valid and msg.object_present and np.isfinite(c).all():
            self.obj = (self.now(), c)

    def publish_grasp(self):
        now = self.now()
        if self.obj is None or now - self.obj[0] > self.max_age:
            return
        c = self.obj[1] + np.array([0.0, 0.0, self.above])
        radial = np.array([c[0], c[1], 0.0])
        if float(np.linalg.norm(radial)) < 0.1:   # not an object held out to the robot (an empty centroid is 0, 0, 0)
            return
        radial = radial / float(np.linalg.norm(radial))
        z = np.sin(self.lean) * radial + np.array([0.0, 0.0, -np.cos(self.lean)])   # down, leaning towards the robot
        y = np.cross(z, radial)
        y = y / float(np.linalg.norm(y))                                          # closing across the base -> object line
        x = np.cross(y, z)
        q = Rotation.from_matrix(np.column_stack([x, y, z])).as_quat()
        m = GraspPose(width=self.width, score=self.score, confidence=self.score, gripper_camera=True)
        m.header.frame_id, m.header.stamp = self.base, stamp(now)
        m.source_stamp, m.valid_until = stamp(now), stamp(now + self.valid)
        m.pose.position.x, m.pose.position.y, m.pose.position.z = map(float, c)
        m.pose.orientation.x, m.pose.orientation.y, m.pose.orientation.z, m.pose.orientation.w = map(float, q)
        self.grasp_pub.publish(m)


def main():
    rclpy.init()
    node = D455GraspFinto()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
