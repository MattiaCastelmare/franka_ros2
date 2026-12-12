#!/usr/bin/env python3
"""Switch the FR3 (robot layer up) between the tasks' controller and hand guiding (voice "franka collab" / "resume").

From kuka-thales's robot_mode (there KUKA's control modes through robot_manager). On the FR3 it is a controller
switch on the running controller_manager:

  ros2 run franka_experiments robot_mode --ros-args -p mode:=hand_guiding
  ros2 run franka_experiments robot_mode --ros-args -p mode:=position

  position      rt_torque_controller active: the tasks' chain (τ_ff from qddot_to_torque, its joint PD on the
                integrated q̈); it realigns its reference on the measured state when activated, so the arm stays
                where hand guiding left it
  hand_guiding  gravity_compensation_example_controller (franka_example_controllers) active: zero torque, the
                firmware compensating gravity, the arm moved by hand

easy_torque robot_layer:=only loads the gravity compensation controller inactive. Exit 0 if the robot is in the
requested mode, 2 if the switch to hand guiding failed but rt_torque_controller is active again, 1 otherwise.
"""

from __future__ import annotations

import sys
import time

import rclpy
from rclpy.node import Node

TASK_CONTROLLER = 'rt_torque_controller'
HAND_GUIDING_CONTROLLER = 'gravity_compensation_example_controller'
MODES = {'position': (TASK_CONTROLLER, HAND_GUIDING_CONTROLLER),
         'hand_guiding': (HAND_GUIDING_CONTROLLER, TASK_CONTROLLER)}


class RobotMode(Node):
    def __init__(self):
        super().__init__('robot_mode')
        from controller_manager_msgs.srv import ListControllers, SwitchController
        self.mode = str(self.declare_parameter('mode', '').value)
        cm = str(self.declare_parameter('controller_manager', '/NS_1/controller_manager').value)
        self.timeout = float(self.declare_parameter('timeout', 5.0).value)
        self.SwitchController, self.ListControllers = SwitchController, ListControllers
        self.switch = self.create_client(SwitchController, f'{cm}/switch_controller')
        self.list = self.create_client(ListControllers, f'{cm}/list_controllers')

    def call(self, client, request):
        if not client.wait_for_service(timeout_sec=self.timeout):
            self.get_logger().error(f'{client.srv_name} not available: is the robot layer up?')
            return None
        future = client.call_async(request)
        rclpy.spin_until_future_complete(self, future, timeout_sec=self.timeout)
        return future.result()

    def states(self):
        res = self.call(self.list, self.ListControllers.Request())
        return None if res is None else {c.name: c.state for c in res.controller}

    def set_mode(self, mode) -> bool:
        activate, deactivate = MODES[mode]
        states = self.states()
        if states is None:
            return False
        if activate not in states:
            self.get_logger().error(f'{activate} not loaded (easy_torque robot_layer:=only loads it)')
            return False
        if states.get(activate) == 'active' and states.get(deactivate) != 'active':
            self.get_logger().info(f'already in {mode} ({activate} active)')
            return True
        req = self.SwitchController.Request()
        req.activate_controllers = [activate]
        req.deactivate_controllers = [deactivate] if states.get(deactivate) == 'active' else []
        req.strictness = self.SwitchController.Request.STRICT
        res = self.call(self.switch, req)
        ok = res is not None and res.ok
        time.sleep(0.1)
        states = self.states() or {}
        ok = ok and states.get(activate) == 'active'
        line = f"{mode}: {activate} {states.get(activate, '?')}, {deactivate} {states.get(deactivate, '?')}"
        # separate calls: rclpy refuses one call site logging at two severities
        if ok:
            self.get_logger().info(line)
        else:
            self.get_logger().error(line)
        return ok


def main(args=None):
    rclpy.init(args=args)
    node = RobotMode()
    code = 1
    try:
        if node.mode not in MODES:
            node.get_logger().error(f"mode must be one of {sorted(MODES)}, got '{node.mode}'")
        elif node.set_mode(node.mode):
            code = 0
        elif node.mode == 'hand_guiding' and node.set_mode('position'):
            code = 2
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    sys.exit(code)


if __name__ == '__main__':
    main()
