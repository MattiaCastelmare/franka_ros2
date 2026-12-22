#!/usr/bin/env python3
"""A Franka Hand that is not there (21/12/2026: the FR3's hand stayed in Germany): the brain's gripper interface without the gripper.

Same interface as franka_rt_controllers' gripper_controller for the brain (follow/franka_hand.py): the std_srvs/SetBool service
(True = close) and the finger joints fr3_finger_joint1/2 as sensor_msgs/JointState, on their own topic (the brain's
hand_joint_states_topic points there, and so does the virtual tool's robot_state_publisher: the fingers drawn on the robot move).
A close goes to closed_width_m (default 3 cm: the brain reads 'closed on an object' and lifts; 0 = 'closed on nothing', it tries
again), an open to open_width_m, at speed_m_s (the Franka Hand: at most 0.1 m/s of opening). empty_on_home (the twin): at the operator's
'home' (/handover/command) the fingers meet, as if the object were gone, and the brain itself opens the hand ('closed on nothing').

  python3 scripts/fake_franka_hand.py --ros-args -p service:=/NS_1/gripper_controller/set_gripper \
      -p joint_topic:=/handover/fake_hand/joint_states [-p closed_width_m:=0.03] [-p use_sim_time:=true]
"""
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_srvs.srv import SetBool


class FakeFrankaHand(Node):

    def __init__(self):
        super().__init__('fake_franka_hand')
        par = lambda k, v: self.declare_parameter(k, v).value
        self.closed_w, self.open_w = float(par('closed_width_m', 0.03)), float(par('open_width_m', 0.08))
        self.speed = float(par('speed_m_s', 0.1))
        self.names = list(par('joint_names', ['fr3_finger_joint1', 'fr3_finger_joint2']))
        self.w = self.target = self.open_w
        self.pub = self.create_publisher(JointState, str(par('joint_topic', '/handover/fake_hand/joint_states')), 10)
        self.create_service(SetBool, str(par('service', '/NS_1/gripper_controller/set_gripper')), self.on_cmd)
        if bool(par('empty_on_home', False)):
            # the twin (between its trials only 'home': nobody takes the object that is not in the hand)
            from std_msgs.msg import String
            self.create_subscription(String, '/handover/command', self.on_command, 10)
        self.dt = 1.0 / float(par('rate_hz', 100.0))
        self.create_timer(self.dt, self.step)
        self.get_logger().info(f'fake Franka Hand ready: closes to {100 * self.closed_w:.1f} cm, opens to {100 * self.open_w:.1f} cm '
                               '(no real gripper: nothing is grasped)')

    def on_cmd(self, req, res):
        self.target = self.closed_w if req.data else self.open_w
        self.get_logger().info(f'fake Franka Hand: {"close" if req.data else "open"}')
        res.success, res.message = True, 'fake hand'
        return res

    def on_command(self, msg):
        if msg.data.strip().lower() == 'home' and self.target == self.closed_w:
            self.target = 0.0
            self.get_logger().info("fake Franka Hand: the object gone ('home'), fingers closed on nothing")

    def step(self):
        e = self.target - self.w
        self.w += max(-self.speed * self.dt, min(self.speed * self.dt, e))
        m = JointState()
        m.header.stamp = self.get_clock().now().to_msg()
        m.name = self.names
        m.position = [0.5 * self.w] * len(self.names)
        m.velocity = [0.0] * len(self.names)
        self.pub.publish(m)


def main():
    rclpy.init()
    node = FakeFrankaHand()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
