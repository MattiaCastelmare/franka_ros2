#!/usr/bin/env python3
"""A fixed sphere obstacle with EXACT distances, for tests of the task and the CBF alone.

Publishes on the depth camera's topic (/cbf/per_link_distances, what real_time_distance
publishes) one LinkDistance per robot control point (fr3_complete.yaml robot / distance): the
surface gap ||p_cp - c|| - r_cp - r between the control point's capsule and the sphere
(c, r), the unit normal sphere -> control point, the sphere's surface point. No perception in
between: no robot mask, no dilation margin subtracted from the distances (real_time_distance's
blind halo), no depth noise, no obstacle track. easy_torque.launch.py sim_sphere:=[x,y,z,r]
(from kuka-thales, where it is the clean controller comparison: repeatable to < 1 mm).

The sphere is drawn in RViz on /sim_obstacle/marker, as depth_camera_sim's, and its state
[x, y, z, r, vx, vy, vz] goes on /sim_obstacle/sphere (mpc_commander sphere_topic).

Moving sphere (easy_torque sim_sphere_motion:=[tx, ty, tz, delay, move_s, hold_s]): `sphere` is
its parking spot. Each time the task enters `trigger_phase` (/task/phase), after `delay` s the
sphere moves to [tx, ty, tz] in move_s s (cosine profile), stays hold_s s, and goes back in move_s
s: a hand reaching into the task at the same point of every cycle, whatever the task clock does.
"""

import os

import numpy as np
import pinocchio as pin
import rclpy
from ament_index_python.packages import get_package_share_directory
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rclpy.qos import DurabilityPolicy
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray, String
from visualization_msgs.msg import Marker

from franka_msgs.msg import LinkDistance, MultiLinkDistance
from franka_experiments.utils.distance_utils import load_robot_config
from franka_experiments.utils.human_utils import define_control_points, init_pinocchio_from_xacro
from franka_experiments.utils.node_runtime import spin_quietly, teardown

BASE_FRAME = 'fr3_link0'


class SphereDistance(Node):
    def __init__(self):
        super().__init__('sphere_distance')
        self.declare_parameter('sphere', [0.5, 0.0, 0.3, 0.05])   # [x, y, z, r] in fr3_link0
        self.declare_parameter('rate_hz', 30.0)                   # the D455's frame rate
        self.declare_parameter('joint_state_topic', '/NS_1/franka/joint_states')
        self.declare_parameter('topic', '/cbf/per_link_distances')
        self.declare_parameter('motion', [0.0] * 6)               # [tx, ty, tz, delay, move_s, hold_s]; move_s <= 0: fixed
        self.declare_parameter('trigger_phase', 'LATERAL_TRANSFER')
        self.declare_parameter('phase_topic', '/task/phase')
        self.declare_parameter('state_topic', '/sim_obstacle/sphere')
        sphere = [float(v) for v in self.get_parameter('sphere').value]
        if len(sphere) != 4 or sphere[3] <= 0.0:
            raise ValueError(f'sphere must be [x, y, z, r > 0], got {sphere}')
        self.park, self.radius = np.array(sphere[:3]), sphere[3]
        self.center, self.velocity = self.park.copy(), np.zeros(3)
        motion = [float(v) for v in self.get_parameter('motion').value]
        if len(motion) != 6:
            raise ValueError(f'motion must be [tx, ty, tz, delay, move_s, hold_s], got {motion}')
        self.target = np.array(motion[:3])
        self.delay, self.move_s, self.hold_s = max(0.0, motion[3]), motion[4], max(0.0, motion[5])
        self.moving = self.move_s > 0.0
        self.trigger_phase = str(self.get_parameter('trigger_phase').value)
        self.t_trigger = None   # [s] node clock at the last trigger, None = parked
        self.n_published = 0

        config = load_robot_config(os.path.join(
            get_package_share_directory('franka_experiments'), 'config', 'fr3_complete.yaml'))
        self.robot_cfg, self.dist_cfg = config['robot'], config['distance']
        ok, self.model, self.data = init_pinocchio_from_xacro(self)
        if not ok:
            raise RuntimeError('Pinocchio initialization failed')
        self.joint_names = list(self.model.names)[1:]   # the arm (the fingers are locked)
        self.frame_ids = {f.name: self.model.getFrameId(f.name)
                          for f in self.model.frames if f.name.startswith('fr3_link')}
        self.q = None

        self.create_subscription(
            JointState, str(self.get_parameter('joint_state_topic').value), self.on_joint_states,
            QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
        self.pub = self.create_publisher(
            MultiLinkDistance, str(self.get_parameter('topic').value),
            QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
        self.pub_marker = self.create_publisher(Marker, '/sim_obstacle/marker', 2)
        self.pub_state = self.create_publisher(
            Float64MultiArray, str(self.get_parameter('state_topic').value),
            QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE))
        if self.moving:
            self.create_subscription(
                String, str(self.get_parameter('phase_topic').value), self.on_phase,
                QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                           durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_timer(1.0 / float(self.get_parameter('rate_hz').value), self.step)
        self.get_logger().info(
            f'sphere at [{sphere[0]:.3f}, {sphere[1]:.3f}, {sphere[2]:.3f}] r {sphere[3]:.3f} m '
            f'-> {self.get_parameter("topic").value} (exact distances, no perception)'
            + (f'; at {self.trigger_phase} + {self.delay:.2f}s it moves to {motion[:3]} in '
               f'{self.move_s:.2f}s, stays {self.hold_s:.2f}s, goes back in {self.move_s:.2f}s'
               if self.moving else ''))

    def now_s(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def on_phase(self, msg: String):
        if msg.data != self.trigger_phase:
            return
        if self.t_trigger is not None and self.now_s() - self.t_trigger < self.delay + 2 * self.move_s + self.hold_s:
            return   # still on its way: this trigger is skipped
        self.t_trigger = self.now_s()
        self.get_logger().info(f'{msg.data}: the sphere leaves in {self.delay:.2f}s')

    def update_motion(self):
        """Centre and velocity at this instant: park -> target -> park, cosine profile."""
        if not self.moving or self.t_trigger is None:
            self.center, self.velocity = self.park.copy(), np.zeros(3)
            return
        tau = self.now_s() - self.t_trigger - self.delay
        T, H = self.move_s, self.hold_s
        if tau < 0.0 or tau >= 2 * T + H:
            lam, lam_dot = 0.0, 0.0
            if tau >= 2 * T + H:
                self.t_trigger = None
        elif tau < T:
            lam, lam_dot = 0.5 * (1 - np.cos(np.pi * tau / T)), 0.5 * np.pi / T * np.sin(np.pi * tau / T)
        elif tau < T + H:
            lam, lam_dot = 1.0, 0.0
        else:
            u = tau - T - H
            lam, lam_dot = 0.5 * (1 + np.cos(np.pi * u / T)), -0.5 * np.pi / T * np.sin(np.pi * u / T)
        self.center = self.park + lam * (self.target - self.park)
        self.velocity = lam_dot * (self.target - self.park)

    def on_joint_states(self, msg: JointState):
        pos = dict(zip(msg.name, msg.position))
        try:
            self.q = np.array([pos[n] for n in self.joint_names], dtype=float)
        except KeyError:
            pass

    def step(self):
        self.update_motion()
        self.publish_marker()
        state = Float64MultiArray()
        state.data = [*map(float, self.center), float(self.radius), *map(float, self.velocity)]
        self.pub_state.publish(state)
        if self.q is None:
            return   # no robot state: nothing published, the CBF sees a stale channel
        pin.forwardKinematics(self.model, self.data, self.q)
        pin.updateFramePlacements(self.model, self.data)
        transforms = {name: (self.data.oMf[fid].rotation.copy(), self.data.oMf[fid].translation.copy())
                      for name, fid in self.frame_ids.items()}
        msg = MultiLinkDistance()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = BASE_FRAME
        for cp in define_control_points(transforms, self.robot_cfg, self.dist_cfg):
            p = np.asarray(cp['position'], dtype=float)
            delta = p - self.center
            dist = float(np.linalg.norm(delta))
            n = delta / dist if dist > 1e-9 else np.array([0.0, 0.0, 1.0])
            surface = self.center + self.radius * n
            ld = LinkDistance()
            ld.robot_link_name = cp['source_capsule']
            ld.human_capsule = 'sphere'
            ld.closest_point_robot.x, ld.closest_point_robot.y, ld.closest_point_robot.z = map(float, p)
            ld.closest_point_human.x, ld.closest_point_human.y, ld.closest_point_human.z = map(float, surface)
            ld.direction.x, ld.direction.y, ld.direction.z = map(float, n)
            ld.distance = max(0.0, dist - float(cp['radius']) - self.radius)
            ld.valid = True
            ld.confidence = 1.0
            ld.zone = 'sphere'
            # A perfect track: the sphere's exact velocity (read with obstacle_velocity_source tracker)
            ld.track_id, ld.frames_seen = 1, min(self.n_published + 1, 2**31)
            ld.obstacle_velocity.x, ld.obstacle_velocity.y, ld.obstacle_velocity.z = map(float, self.velocity)
            msg.links.append(ld)
        self.pub.publish(msg)
        self.n_published += 1

    def publish_marker(self):
        m = Marker()
        m.header.frame_id, m.header.stamp = BASE_FRAME, self.get_clock().now().to_msg()
        m.ns, m.id, m.type, m.action = 'sim_obstacle', 0, Marker.SPHERE, Marker.ADD
        m.pose.position.x, m.pose.position.y, m.pose.position.z = map(float, self.center)
        m.pose.orientation.w = 1.0
        m.scale.x = m.scale.y = m.scale.z = 2.0 * self.radius
        m.color.r, m.color.g, m.color.b, m.color.a = 1.0, 0.4, 0.0, 0.8
        self.pub_marker.publish(m)


def main(args=None):
    rclpy.init(args=args)
    node = SphereDistance()
    try:
        spin_quietly(node)
    finally:
        teardown(node)


if __name__ == '__main__':
    main()
