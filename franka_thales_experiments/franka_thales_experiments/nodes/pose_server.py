"""Action ~/move_to_pose: the robot to a joint pose (named ones in config/poses.yaml), through the
joint_trajectory_controller.

By default in three phases, always in this order: arm (joints 2, 3: up and back), base (joint 1), wrist (4, 5, 6, 7);
each from rest, its time from the largest joint move (avg_speed, at least min_phase_time); phases already in place
skipped. With a duration in the request (or phased:=false) one segment. Poses beyond the URDF limits minus
limit_margin_deg are refused. goto:=<pose> goes there once the robot is active.
ros2 action send_goal /pose_server/move_to_pose franka_thales_msgs/action/MoveToPose "{pose_name: ready}"
"""

import threading
import time

import numpy as np
import yaml
from control_msgs.action import FollowJointTrajectory
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.duration import Duration
from rclpy.node import Node
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectoryPoint

from franka_thales_experiments.utils.ros_utils import (
    run_node,
    ControllerSwitcher,
    JointStateCache,
    subscribe_robot_description,
)
from franka_thales_msgs.action import MoveToPose

# Motion phases: name and joint indices (order fr3_joint1 ... fr3_joint7)
PHASES = (("arm", (1, 2)), ("base", (0,)), ("wrist", (3, 4, 5, 6)))
TOLERANCE = 0.01  # [rad] a phase closer than this is already in place


def plan_phases(start, target, avg_speed, min_phase_time, phased=True):
    """Points (positions, arrival time [s]) from start to target.

    With phased one point per phase not yet in place, else a single one with all the joints.
    """
    phases = PHASES if phased else (("all", tuple(range(len(target)))),)
    q = np.array(start, dtype=float)
    points, elapsed = [], 0.0
    for _, idx in phases:
        idx = list(idx)
        move = float(np.max(np.abs(target[idx] - q[idx])))
        if move < TOLERANCE:
            continue
        q = q.copy()
        q[idx] = target[idx]
        elapsed += max(min_phase_time, move / avg_speed)
        points.append((q, elapsed))
    return points


class PoseServer(Node):
    def __init__(self):
        super().__init__("pose_server")
        self.declare_parameter("poses_file", "")
        self.declare_parameter("base_link", "base")
        self.declare_parameter("tip_link", "fr3_hand_tcp")
        # Mean speed per joint [rad/s]: the cubic profile peaks at 1.5 times that.
        self.declare_parameter("avg_speed", 0.3)
        self.declare_parameter("min_phase_time", 2.5)
        self.declare_parameter("phased", True)
        # 22/12/2026 (the user: "go work takes ages"): when no joint moves more than this [rad], all of them together in one
        # segment instead of one group after the other. 0 = off
        self.declare_parameter("direct_max_rad", 0.0)
        # 22/12/2026 (lab, the D405 taped to the flange): joint 7 stays where it is, whatever the pose asks (also the "no" shake)
        self.declare_parameter("keep_joint7", False)
        self.declare_parameter("limit_margin_deg", 5.0)
        self.declare_parameter("switch_controllers", False)
        self.declare_parameter("velocity_controller", "rt_torque_controller")
        self.declare_parameter("trajectory_controller", "joint_trajectory_controller")
        self.declare_parameter("goto", "")
        self.declare_parameter("goto_timeout", 120.0)

        self.poses = {}
        poses_file = self.get_parameter("poses_file").value
        if poses_file:
            with open(poses_file, encoding="utf-8") as f:
                poses = yaml.safe_load(f)["poses"]
            self.poses = {name: [float(v) for v in values] for name, values in poses.items()}
        self.chain = None
        self.joints = None
        self.busy = threading.Lock()

        self.create_subscription(JointState, "/NS_1/joint_states", self.on_joint_states, 10)
        self.description_sub = subscribe_robot_description(
            self,
            self.get_parameter("base_link").value,
            self.get_parameter("tip_link").value,
            self.on_chain, topic="/NS_1/robot_description",
        )
        group = ReentrantCallbackGroup()
        controller = self.get_parameter("trajectory_controller").value
        self.jtc = ActionClient(
            self,
            FollowJointTrajectory,
            f"/NS_1/{controller}/follow_joint_trajectory",
            callback_group=group,
        )
        self.switcher = ControllerSwitcher(self, "/NS_1/controller_manager")
        self.server = ActionServer(
            self,
            MoveToPose,
            "~/move_to_pose",
            execute_callback=self.execute,
            goal_callback=self.on_goal,
            cancel_callback=lambda _: CancelResponse.ACCEPT,
            callback_group=group,
        )
        self.get_logger().info(f"Poses available: {', '.join(sorted(self.poses)) or 'none'}")
        goto = self.get_parameter("goto").value
        if goto:
            if goto not in self.poses:
                raise RuntimeError(f"goto: pose '{goto}' unknown: {sorted(self.poses)}")
            threading.Thread(target=self.go_to_startup_pose, args=(goto,), daemon=True).start()

    def on_chain(self, chain):
        self.chain = chain
        self.joints = JointStateCache(chain.joint_names)

    def on_joint_states(self, msg):
        if self.joints is not None:
            self.joints.update(msg)

    def target_of(self, pose_name, joint_positions):
        """The request's target positions, or (None, error message)."""
        if pose_name:
            if pose_name not in self.poses:
                return None, f"Pose '{pose_name}' unknown: {sorted(self.poses)}"
            target = np.array(self.poses[pose_name])
        else:
            target = np.array(joint_positions, dtype=float)
        n = self.chain.n_joints
        if not np.isfinite(target).all():
            return None, "Joint positions must be finite"
        if target.size != n:
            return None, f"{n} joint positions needed, not {target.size}"
        margin = np.radians(self.get_parameter("limit_margin_deg").value)
        outside = (target < self.chain.lower + margin) | (target > self.chain.upper - margin)
        if np.any(outside):
            names = [j for j, o in zip(self.chain.joint_names, outside) if o]
            return None, (f"Out of the URDF limits minus "
                          f"{self.get_parameter('limit_margin_deg').value:.0f} deg: "
                          f"{', '.join(names)}")
        return target, ""

    def ready(self):
        return self.chain is not None and self.joints.ready

    def on_goal(self, goal):
        if not self.ready():
            self.get_logger().error("Robot not available yet")
            return GoalResponse.REJECT
        target, error = self.target_of(goal.pose_name, goal.joint_positions)
        if target is None:
            self.get_logger().error(error)
            return GoalResponse.REJECT
        if self.busy.locked():
            self.get_logger().error("Another motion is already running")
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def execute(self, goal_handle):
        request = goal_handle.request
        target, error = self.target_of(request.pose_name, request.joint_positions)
        result = MoveToPose.Result()
        if target is None:
            success, result.message = False, error
        else:
            feedback = MoveToPose.Feedback()

            def on_progress(progress):
                feedback.progress = progress
                goal_handle.publish_feedback(feedback)

            success, result.message = self.move(
                target, request.duration, on_progress, lambda: goal_handle.is_cancel_requested)
        if goal_handle.is_cancel_requested:
            goal_handle.canceled()
        elif success:
            goal_handle.succeed()
        else:
            goal_handle.abort()
        result.success = success
        return result

    def move(self, target, duration=0.0, on_progress=None, cancelled=None):
        """Moves the robot to target; returns (success, message). Blocking."""
        if not self.busy.acquire(blocking=False):
            return False, "Another motion is already running"
        try:
            return self._move(target, duration, on_progress, cancelled or (lambda: False))
        finally:
            self.busy.release()

    def _move(self, target, duration, on_progress, cancelled):
        p = self.get_parameter
        if p("switch_controllers").value and not self.switcher.activate(
            p("trajectory_controller").value, [p("velocity_controller").value]
        ):
            return False, "Cannot activate the joint_trajectory_controller"

        start = self.joints.position.copy()
        if p("keep_joint7").value:
            target = np.array(target, dtype=float)
            target[6] = start[6]
        if duration > 0.0:
            points = [(target, float(duration))]
        else:
            near = float(np.max(np.abs(target - start))) <= p("direct_max_rad").value
            points = plan_phases(start, target, p("avg_speed").value,
                                 p("min_phase_time").value, p("phased").value and not near)
        if not points:
            return True, "Already at the pose"
        total = points[-1][1]

        if not self.jtc.wait_for_server(timeout_sec=5.0):
            return False, "joint_trajectory_controller not available"
        jtc_goal = FollowJointTrajectory.Goal()
        jtc_goal.trajectory.joint_names = list(self.chain.joint_names)
        for q, t in points:
            point = JointTrajectoryPoint()
            point.positions = [float(v) for v in q]
            point.velocities = [0.0] * len(q)
            point.time_from_start = Duration(seconds=t).to_msg()
            jtc_goal.trajectory.points.append(point)

        done = threading.Event()
        send_future = self.jtc.send_goal_async(jtc_goal)
        send_future.add_done_callback(lambda _: done.set())
        done.wait(5.0)
        jtc_handle = send_future.result() if send_future.done() else None
        if jtc_handle is None or not jtc_handle.accepted:
            return False, "Trajectory refused by the joint_trajectory_controller"

        done.clear()
        result_future = jtc_handle.get_result_async()
        result_future.add_done_callback(lambda _: done.set())
        t0 = time.monotonic()
        while not done.wait(0.1):
            if cancelled():
                jtc_handle.cancel_goal_async()
                return False, "Cancelled"
            if on_progress is not None:
                on_progress(min(1.0, (time.monotonic() - t0) / total))

        jtc_result = result_future.result().result
        if jtc_result.error_code != FollowJointTrajectory.Result.SUCCESSFUL:
            return False, (f"Controller error {jtc_result.error_code}: "
                           f"{jtc_result.error_string} (external control stopped?)")
        error = float(np.max(np.abs(self.joints.position - target)))
        phases = "1 phase" if len(points) == 1 else f"{len(points)} phases"
        return True, f"Reached in {total:.1f} s ({phases}), max error {error:.4f} rad"

    def go_to_startup_pose(self, name):
        """goto: waits for the robot to be active and goes to the pose (retries while the controller refuses)."""
        log = self.get_logger()
        deadline = time.monotonic() + self.get_parameter("goto_timeout").value
        log.info(f"goto: waiting for the robot to be active to go to '{name}'")
        while time.monotonic() < deadline:
            if self.ready():
                target, error = self.target_of(name, [])
                if target is None:
                    log.error(f"goto: {error}")
                    return
                log.info(f"goto: moving to '{name}'")
                success, message = self.move(target)
                if success:
                    log.info(f"goto: '{name}' {message}")
                    return
                # Before the motion (controllers not ready yet) it retries, after it not
                if not any(s in message for s in ("refused", "not available", "Cannot")):
                    log.error(f"goto: '{name}' not reached: {message}")
                    return
            time.sleep(1.0)
        log.error(f"goto: robot not active after {self.get_parameter('goto_timeout').value:.0f} s "
                  "Check the FR3 driver, joint states and trajectory controller.")


def main(args=None):
    run_node(PoseServer, args, multithreaded=True)


if __name__ == "__main__":
    main()
