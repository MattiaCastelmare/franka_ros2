"""Synthetic person to try the human chain without a camera: publishes HumanArmState as human_tracker does.

Same topics as human_tracker (/human/<side>_arm_state, frame fr3_link0): one arm reaches into the FR3's
workspace in cycles, the other stays by the side. Each cycle: rest, reach to reach_target with a minimum-jerk
profile, hold, return. The velocities are the profile's analytic ones, the covariances a small constant
diagonal (a tracker that has converged).

For repeatable runs of human_distance, the CBF's human rows, the MPC with the forecast and the logger in the
FR3 twin (easy_torque real:=false simulator:=python human:=true human_source:=synthetic); the real perception
is tried with a bag or the camera. Port of kuka-thales' synthetic_human, placed for the FR3: the person 1 m in
front of the robot (+x), facing it, the left arm reaching next to the pick point (pick_place.yaml: y = −0.28).
"""

import numpy as np
from geometry_msgs.msg import Point, Vector3
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy

import rclpy
from rclpy.executors import ExternalShutdownException

from franka_msgs.msg import HumanArmState


def min_jerk(s):
    """Position and derivative (w.r.t. s) of the minimum-jerk profile on s in [0, 1]."""
    s = np.clip(s, 0.0, 1.0)
    return 10 * s**3 - 15 * s**4 + 6 * s**5, 30 * s**2 - 60 * s**3 + 30 * s**4


class SyntheticHuman(Node):
    def __init__(self):
        super().__init__('synthetic_human')
        dp = self.declare_parameter
        dp('rate', 30.0)                              # [Hz] as the camera
        dp('reaching_side', 'left')                   # right | left | none
        dp('publish_sides', ['left', 'right'])        # pose_side: both of human_params.yaml
        dp('frame_id', 'fr3_link0')
        # The person 1 m in front of the FR3 (+x), facing it: their left is −y, the pick side
        dp('right_shoulder', [1.00, 0.20, 0.55])
        dp('left_shoulder', [1.00, -0.20, 0.55])
        dp('reach_target', [0.45, -0.22, 0.42])       # hand: next to the pick point (0.31, -0.28, ~0.50)
        dp('upper_arm', 0.30)
        dp('forearm', 0.27)
        dp('hand', 0.08)
        dp('t_rest', 4.0)                             # [s]
        dp('t_reach', 1.2)
        dp('t_hold', 2.0)
        dp('t_retract', 1.2)
        dp('start_delay', 6.0)                        # [s] after the start of the task
        dp('position_std', 0.01)                      # [m] diagonal of the covariance
        g = lambda name: self.get_parameter(name).value  # noqa: E731

        self.sides = list(g('publish_sides'))
        self.reaching = g('reaching_side')
        self.frame_id = g('frame_id')
        self.shoulder = {'right': np.array(g('right_shoulder')), 'left': np.array(g('left_shoulder'))}
        self.target = np.array(g('reach_target'))
        self.lengths = (g('upper_arm'), g('forearm'), g('hand'))
        self.phases = [g('t_rest'), g('t_reach'), g('t_hold'), g('t_retract')]
        self.start_delay = g('start_delay')
        self.cov = np.zeros(36)
        for k in range(4):
            self.cov[9 * k: 9 * k + 9] = (np.eye(3) * g('position_std') ** 2).ravel()
        self.frames = 0
        self.t0 = None

        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE)
        self.pubs = {s: self.create_publisher(HumanArmState, f'/human/{s}_arm_state', qos)
                     for s in self.sides}
        self.create_timer(1.0 / g('rate'), self._tick)
        self.get_logger().info(
            f'synthetic_human: {self.reaching} arm towards {self.target.tolist()} every '
            f'{sum(self.phases):.1f} s, sides published {self.sides}')

    def _rest_keypoints(self, side):
        """Arm by the side: elbow, wrist and hand below the shoulder."""
        sh = self.shoulder[side]
        ua, fa, hd = self.lengths
        down = np.array([0.0, 0.0, -1.0])
        fwd = np.array([-0.35, 0.0, -0.94])           # forearm a bit forward (towards the robot, −x)
        fwd /= np.linalg.norm(fwd)
        el = sh + ua * down
        wr = el + fa * fwd
        return np.array([sh, el, wr, wr + hd * fwd])

    def _reach_keypoints(self, side):
        """Hand on reach_target, elbow in the vertical plane between shoulder and hand."""
        sh = self.shoulder[side]
        ua, fa, hd = self.lengths
        hand = self.target
        d = hand - sh
        u = d / np.linalg.norm(d)
        wr = hand - hd * u
        reach = np.linalg.norm(wr - sh)
        # Shoulder-elbow-wrist triangle: the elbow below the line between them
        reach = min(reach, ua + fa - 1e-3)
        a = (ua**2 - fa**2 + reach**2) / (2 * reach)
        h = np.sqrt(max(ua**2 - a**2, 0.0))
        uw = (wr - sh) / np.linalg.norm(wr - sh)
        side_axis = np.cross(uw, [0.0, 0.0, 1.0])
        bend = np.cross(side_axis, uw)
        bend = -bend / np.linalg.norm(bend) if np.linalg.norm(bend) > 1e-6 else np.array([0, 0, -1.0])
        el = sh + a * uw + h * bend
        return np.array([sh, el, wr, hand])

    def _profile(self, t):
        """Reach fraction in [0, 1] and its time derivative."""
        tr, ta, th, tb = self.phases
        tc = (t - self.start_delay) % sum(self.phases) if t >= self.start_delay else -1.0
        if tc < tr:
            return 0.0, 0.0
        if tc < tr + ta:
            s, ds = min_jerk((tc - tr) / ta)
            return s, ds / ta
        if tc < tr + ta + th:
            return 1.0, 0.0
        s, ds = min_jerk((tc - tr - ta - th) / tb)
        return 1.0 - s, -ds / tb

    def _tick(self):
        now = self.get_clock().now()
        t = now.nanoseconds * 1e-9
        if self.t0 is None:
            self.t0 = t
        self.frames += 1
        stamp = now.to_msg()
        for side in self.sides:
            rest = self._rest_keypoints(side)
            if side == self.reaching:
                s, ds = self._profile(t - self.t0)
                reach = self._reach_keypoints(side)
                kp, vel = rest + s * (reach - rest), ds * (reach - rest)
            else:
                kp, vel = rest, np.zeros_like(rest)
            msg = HumanArmState()
            msg.header.stamp = stamp
            msg.header.frame_id = self.frame_id
            msg.shoulder, msg.elbow, msg.wrist, msg.hand = (Point(x=p[0], y=p[1], z=p[2]) for p in kp)
            (msg.shoulder_vel, msg.elbow_vel, msg.wrist_vel,
             msg.hand_vel) = (Vector3(x=v[0], y=v[1], z=v[2]) for v in vel)
            msg.visibility = [1.0] * 4
            msg.measured = [True] * 4
            msg.keypoint_valid = [True] * 4
            msg.measurement_age = [0.0] * 4
            msg.confidence = 1.0
            msg.valid = True
            msg.occluded = False
            msg.position_covariance = self.cov.tolist()
            msg.velocity_covariance = (self.cov * 4.0).tolist()
            msg.position_velocity_covariance = [0.0] * 36
            msg.frames_seen = [min(self.frames, 2**32 - 1)] * 4
            self.pubs[side].publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = SyntheticHuman()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        try:            # a second Ctrl-C (launch escalating) must not print a traceback here
            node.destroy_node()
            rclpy.try_shutdown()
        except (KeyboardInterrupt, ExternalShutdownException):
            pass


if __name__ == '__main__':
    main()
