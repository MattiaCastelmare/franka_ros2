#!/usr/bin/env python3
"""Kinematic FR3 for the handover simulation (launch/handover_sim.launch.py): no Gazebo, no dynamics.

  command   qddot of the handover commander (qddot_nom), integrated qddot -> qdot -> q: the ideal
            tracking of qddot_to_torque + rt_torque_controller; clipped to the joint limits of
            config/fr3_control.yaml (the same qddot_max the commander uses)
  watchdog  no command for > command_timeout_s: brakes to rest (as accel_timeout of rt_torque_controller)
  start     first bag joint state on initial_state_topic (pose of the real robot), else initial_q
  output    JointState on joint_states_topic and joint_states_fast (fingers included), stamped with the
            bag clock (use_sim_time): the perception pipeline aligns hand and gripper by stamp
  gripper   std_srvs/SetBool on gripper_service (True = close): only the fingers move
"""

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray
from std_srvs.srv import SetBool

from franka_experiments.utils.config import load_package_config
from franka_experiments.utils.constants import FR3_JOINT_NAMES, NUM_JOINTS

FINGER_JOINTS = ('fr3_finger_joint1', 'fr3_finger_joint2')
FINGER_OPEN_M = 0.04      # per finger, Franka hand fully open
FINGER_SPEED_M_S = 0.05


class HandoverSimRobot(Node):

    def __init__(self):
        super().__init__('handover_sim_robot')
        self.declare_parameter('rate_hz', 200.0)
        self.declare_parameter('command_timeout_s', 0.1)
        self.declare_parameter('brake_time_s', 0.2)
        self.declare_parameter('initial_q', [0.0, -0.785, 0.0, -2.356, 0.0, 1.571, 0.785])
        self.declare_parameter('initial_state_topic', '/bag/joint_states')
        self.declare_parameter('initial_state_wait_s', 1.0)
        self.declare_parameter('gripper_service', '/NS_1/gripper_controller/set_gripper')

        # joint limits: [q_min, q_max, qdot_max, deceleration_limit (= commander qddot_max), effort]
        config = load_package_config('control')
        topics, limits = config['topics'], config['joint_limits']
        rows = np.array([limits[f'joint{i}'] for i in range(1, NUM_JOINTS + 1)], dtype=float)
        self.q_min, self.q_max = rows[:, 0], rows[:, 1]
        self.qdot_max, self.qddot_max = rows[:, 2], rows[:, 3]

        self.command_timeout_ns = int(float(self.get_parameter('command_timeout_s').value) * 1e9)
        self.brake_time_s = float(self.get_parameter('brake_time_s').value)
        self.initial_wait_ns = int(float(self.get_parameter('initial_state_wait_s').value) * 1e9)

        # state: None until the start pose is known
        self.q = self.qdot = None
        self.bag_q = None
        self.first_tick_ns = self.last_ns = None
        self.command, self.command_ns, self.commanded = None, None, False
        self.fingers, self.finger_target = FINGER_OPEN_M, FINGER_OPEN_M

        # standard and fast stream: the commander reads the first, distance_handover_estimator the second
        js_topics = list(dict.fromkeys((topics['joint_states_topic'],
                                        topics.get('joint_states_fast', topics['joint_states_topic']))))
        self.js_publishers = [self.create_publisher(JointState, topic, 10) for topic in js_topics]
        self.create_subscription(Float64MultiArray, topics['qddot_nom'], self.command_callback, 10)
        self.initial_sub = self.create_subscription(
            JointState, str(self.get_parameter('initial_state_topic').value), self.initial_callback, 10)
        self.create_service(SetBool, str(self.get_parameter('gripper_service').value), self.gripper_callback)
        self.create_timer(1.0 / float(self.get_parameter('rate_hz').value), self.step)

        self.get_logger().info(
            f'Sim robot: {topics["qddot_nom"]} -> {", ".join(js_topics)}; waiting for the bag clock')

    # ------------------------------------------------------------ inputs
    def initial_callback(self, msg):
        if self.bag_q is not None:
            return

        index = {name: i for i, name in enumerate(msg.name)}
        if not all(name in index and index[name] < len(msg.position) for name in FR3_JOINT_NAMES):
            return
        q = np.array([msg.position[index[name]] for name in FR3_JOINT_NAMES], dtype=float)
        if np.isfinite(q).all():
            self.bag_q = q

    def command_callback(self, msg):
        command = np.asarray(msg.data, dtype=float)
        if command.shape != (NUM_JOINTS,) or not np.isfinite(command).all():
            self.get_logger().warn(f'Ignoring qddot command of {len(msg.data)} values / not finite',
                                   throttle_duration_sec=2.0)
            return
        self.command = command
        self.command_ns = self.get_clock().now().nanoseconds

    def gripper_callback(self, request, response):
        self.finger_target = 0.0 if request.data else FINGER_OPEN_M
        response.success = True
        response.message = f'sim gripper {"closing" if request.data else "opening"}'
        self.get_logger().info(response.message)
        return response

    # ------------------------------------------------------------ integration
    def start(self, now_ns):
        """Start pose: the real robot at the start of the bag, else initial_q."""
        if self.first_tick_ns is None:
            self.first_tick_ns = now_ns
        if self.bag_q is None and now_ns - self.first_tick_ns < self.initial_wait_ns:
            return False

        if self.bag_q is not None:
            self.q = np.clip(self.bag_q, self.q_min, self.q_max)
            source = 'bag joint states'
        else:
            self.q = np.clip(np.asarray(self.get_parameter('initial_q').value, dtype=float),
                             self.q_min, self.q_max)
            source = 'initial_q (no bag joint states)'
        self.qdot = np.zeros(NUM_JOINTS)
        self.destroy_subscription(self.initial_sub)
        self.get_logger().info(f'Sim robot start pose from {source}: {np.round(self.q, 3).tolist()}')
        return True

    def step(self):
        now_ns = self.get_clock().now().nanoseconds
        if self.q is None:
            if not self.start(now_ns):
                return
            self.last_ns = now_ns
            self.publish(now_ns)
            return

        if now_ns < self.last_ns:  # bag restarted: keep the state, restart the time base
            self.get_logger().warn('Clock went backwards (bag restarted?): time base reset')
            self.last_ns = now_ns
            return
        dt = min((now_ns - self.last_ns) * 1e-9, 0.05)  # a paused bag does not become one huge step
        self.last_ns = now_ns
        if dt <= 0.0:
            return

        # commanded acceleration, or braking to rest when the command stops (watchdog)
        fresh = self.command is not None and now_ns - self.command_ns <= self.command_timeout_ns
        if fresh != self.commanded:
            self.commanded = fresh
            if fresh:
                self.get_logger().info('qddot command received: following it')
            else:
                self.get_logger().warn('No qddot command: braking to rest')
        qddot = self.command if fresh else -self.qdot / self.brake_time_s
        qddot = np.clip(qddot, -self.qddot_max, self.qddot_max)

        # semi-implicit Euler with the velocity and position limits of the joints
        qdot = self.qdot + qddot * dt
        if np.any(np.abs(qdot) > self.qdot_max):
            self.get_logger().warn('Joint velocity limit reached: clipped', throttle_duration_sec=2.0)
            qdot = np.clip(qdot, -self.qdot_max, self.qdot_max)
        q = self.q + 0.5 * (self.qdot + qdot) * dt

        at_limit = (q < self.q_min) | (q > self.q_max)
        if at_limit.any():
            self.get_logger().warn(
                f'Joint position limit reached: joints {(np.flatnonzero(at_limit) + 1).tolist()}',
                throttle_duration_sec=2.0)
            q = np.clip(q, self.q_min, self.q_max)
            qdot[at_limit] = 0.0
        self.q, self.qdot = q, qdot

        step = FINGER_SPEED_M_S * dt
        self.fingers += float(np.clip(self.finger_target - self.fingers, -step, step))
        self.publish(now_ns)

    def publish(self, now_ns):
        msg = JointState()
        msg.header.stamp = Time(nanoseconds=now_ns).to_msg()
        msg.name = list(FR3_JOINT_NAMES) + list(FINGER_JOINTS)
        msg.position = self.q.tolist() + [self.fingers, self.fingers]
        msg.velocity = self.qdot.tolist() + [0.0, 0.0]
        msg.effort = [0.0] * (NUM_JOINTS + len(FINGER_JOINTS))
        for publisher in self.js_publishers:
            publisher.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = HandoverSimRobot()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):  # Ctrl+C / launch shutdown
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
