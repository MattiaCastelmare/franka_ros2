#!/usr/bin/env python3
"""22/12/2026: what the robot BELIEVES against what the twin KNOWS, during a physical run (read-only): the published grasp and the brain's object
against the true object's pose, 10 times a second -> npz. python3 percepito.py out.npz (same ROS_DOMAIN_ID as the twin)."""
import sys

import numpy as np
import rclpy
from franka_thales_msgs.msg import GraspPose, HandObjectState, HandState
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from tf2_msgs.msg import TFMessage


class P(Node):
    def __init__(self):
        super().__init__('percepito')
        self.D = {k: [] for k in ('obj', 'tcp', 'grasp', 'cen', 'palm')}
        self.create_subscription(TFMessage, '/tf', self.tf, 200)
        s = lambda h: h.stamp.sec + 1e-9 * h.stamp.nanosec
        v = lambda p: [p.x, p.y, p.z]
        self.create_subscription(GraspPose, '/handover/grasp_pose', lambda m: self.D['grasp'].append(
            [s(m.header), m.source_stamp.sec + 1e-9 * m.source_stamp.nanosec, *v(m.pose.position), m.pose.orientation.x, m.pose.orientation.y, m.pose.orientation.z,
             m.pose.orientation.w, m.score, float(m.gripper_camera)]), 50)
        self.create_subscription(HandObjectState, '/handover/hand_object', lambda m: self.D['cen'].append([s(m.header), *v(m.object_centroid_3d)]) if m.object_present else None, 50)
        self.create_subscription(HandState, '/handover/hand_state', lambda m: self.D['palm'].append([s(m.header), *v(m.palm_position)]) if m.position_valid else None, 50)
        self.create_timer(3.0, self.save)

    def tf(self, m):
        for t in m.transforms:
            k = {'grasp_sim_object': 'obj', 'fr3_hand_tcp': 'tcp'}.get(t.child_frame_id)
            if k:
                p, q = t.transform.translation, t.transform.rotation
                self.D[k].append([t.header.stamp.sec + 1e-9 * t.header.stamp.nanosec, p.x, p.y, p.z, q.x, q.y, q.z, q.w])

    def save(self):
        np.savez(sys.argv[1], **{k: np.array(v) for k, v in self.D.items()})


if __name__ == '__main__':
    rclpy.init()
    try:
        rclpy.spin(P())
    except (KeyboardInterrupt, Exception):
        pass
