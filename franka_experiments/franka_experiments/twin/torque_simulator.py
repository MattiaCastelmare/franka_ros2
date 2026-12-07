"""FR3 twin: the robot plus rt_torque_controller in one Python node, for easy_torque real:=false simulator:=python.

It stands for franka_bringup + FrankaHardwareInterface + rt_torque_controller (twin/arm.py): τ_ff on
command_topic (torque_cmd, relative to the namespace: /NS_1/torque_cmd) and q̈ on accel_topic, the controller's
law at 1 kHz, libfranka's torque limits and one-cycle delay, the arm's dynamics without gravity and the
firmware's joint_velocity_violation reflex. It publishes franka/joint_states (/NS_1/franka/joint_states, the
joint_state_broadcaster's topic on the real robot: position, measured velocity, effort = the torque sent,
not the measured τ_J) and, after a reflex, why on ~/reflex; ~/error_recovery (std_srvs/Trigger) moves the
robot again.

The node is called rt_torque_controller, so the controllers YAML easy_torque generates for the real robot
(launch_support.generate_rt_controllers_yaml) gives it the same gains, timeouts and envelope as the C++
controller; what is not in it keeps rt_torque_controller.cpp's default.

The 1 kHz cycles run in batches on a timer of publish_rate_hz (default 500 Hz: 2 cycles per tick, the state
published after each batch): a message is seen from the next batch, at most 1/publish_rate_hz late.
real_time_factor > 0 runs the simulated time at that rate and publishes /clock (every node then needs
use_sim_time), for a PC that cannot keep up with the whole stack.
"""

from __future__ import annotations

import time

import numpy as np
import rclpy
from builtin_interfaces.msg import Time
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rosgraph_msgs.msg import Clock as ClockMsg
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray, String
from std_srvs.srv import Trigger

from franka_experiments.twin.arm import ARM_JOINTS, ARMATURE, Q_NEUTRAL, FR3Twin, arm_model
from franka_experiments.twin.torque_law import DEFAULTS, RtTorqueLaw
from franka_experiments.utils.kinematics import generate_urdf_from_xacro


class TorqueSimulator(Node):
    def __init__(self):
        super().__init__('rt_torque_controller')
        dp = self.declare_parameter
        # rt_torque_controller's own parameters (the generated controllers YAML sets them)
        dp('arm_id', 'fr3')
        dp('joints', ARM_JOINTS)
        dp('command_topic', 'torque_cmd')
        dp('accel_topic', '/NS_1/qddot_safe')
        for name in ('d_gains', 'p_gains', 'qdot_max', 'velocity_offset', 'velocity_q_ref_upper',
                     'velocity_q_ref_lower', 'deceleration_limit'):
            dp(name, list(DEFAULTS[name]))
        for name in ('e_max', 'p_max', 'qdot_margin', 'ff_fade_band', 'command_timeout', 'accel_timeout'):
            dp(name, float(DEFAULTS[name]))
        # The twin's own
        dp('initial_positions', Q_NEUTRAL)
        dp('dt', 0.001)                     # [s] libfranka's cycle
        dp('substeps', 2)                   # integration steps per cycle
        dp('publish_rate_hz', 500.0)        # timer rate: cycles run in batches of 1 / (dt · rate)
        dp('joint_noise', True)             # the real FR3's joint-state noise
        dp('torque_rate_limit', True)       # franka::limitRate 1000 N·m/s
        dp('one_cycle_delay', True)         # the torque of cycle k acts at k + 1
        dp('reflex', True)                  # joint_velocity_violation stops the robot
        dp('viscous_friction', [0.0] * 7)   # [N·m·s/rad] not in qddot_to_torque's model
        dp('armature', ARMATURE.tolist())   # [kg·m²] the motors' inertia (Menagerie MJCF); not in qddot_to_torque
        dp('mass_scale', 1.0)               # every link's mass and inertia times this
        dp('real_time_factor', 0.0)         # > 0: simulated time at this rate, /clock published
        g = lambda name: self.get_parameter(name).value  # noqa: E731

        joints = list(g('joints'))
        if joints != ARM_JOINTS:
            raise RuntimeError(f'joints {joints}: the twin models {ARM_JOINTS}')
        self.joint_names = joints
        law = RtTorqueLaw(
            p_gains=g('p_gains'), d_gains=g('d_gains'), qdot_max=g('qdot_max'),
            velocity_offset=g('velocity_offset'), velocity_q_ref_upper=g('velocity_q_ref_upper'),
            velocity_q_ref_lower=g('velocity_q_ref_lower'), deceleration_limit=g('deceleration_limit'),
            e_max=g('e_max'), p_max=g('p_max'), qdot_margin=g('qdot_margin'), ff_fade_band=g('ff_fade_band'))
        self.twin = FR3Twin(
            arm_model(generate_urdf_from_xacro(), float(g('mass_scale'))), law,
            q0=g('initial_positions'), dt=g('dt'), substeps=g('substeps'),
            viscous_friction=g('viscous_friction'), armature=g('armature'), joint_noise=g('joint_noise'),
            torque_rate_limit=g('torque_rate_limit'), one_cycle_delay=g('one_cycle_delay'), reflex=g('reflex'))
        self.cmd_timeout, self.acc_timeout = float(g('command_timeout')), float(g('accel_timeout'))
        tick = 1.0 / float(g('publish_rate_hz'))
        self.cycles = max(1, int(round(tick / self.twin.dt)))
        self.cmd = self.acc = None          # (data, receipt time)
        self.was_holding = False
        self.reported_reflex = ''

        self.create_subscription(Float64MultiArray, g('command_topic'), self._on_cmd, 1)
        self.create_subscription(Float64MultiArray, g('accel_topic'), self._on_acc, 1)
        self.js_pub = self.create_publisher(JointState, 'franka/joint_states', 10)
        self.reflex_pub = self.create_publisher(String, '~/reflex', 10)
        self.create_service(Trigger, '~/error_recovery', self._on_recovery)

        self.rtf = float(g('real_time_factor'))
        self.sim_t = time.time()
        period = self.cycles * self.twin.dt
        if self.rtf > 0.0:
            self.clock_pub = self.create_publisher(ClockMsg, '/clock', 10)
            self.create_timer(period / self.rtf, self._tick, clock=Clock(clock_type=ClockType.STEADY_TIME))
        else:
            self.create_timer(period, self._tick)
        self.get_logger().info(
            f'FR3 twin: {1.0 / self.twin.dt:.0f} Hz in batches of {self.cycles}, τ_ff from '
            f'{g("command_topic")}, q̈ from {g("accel_topic")}, gravity compensated, '
            f'noise {self.twin.joint_noise}, limitRate {self.twin.rate_limit}, delay {self.twin.delay}, '
            f'reflex {self.twin.reflex_enabled}'
            + (f', /clock at {self.rtf:g}x real time' if self.rtf > 0.0 else ''))

    def _now(self) -> float:
        return self.sim_t if self.rtf > 0.0 else self.get_clock().now().nanoseconds * 1e-9

    def _vector(self, msg, what):
        if len(msg.data) != len(self.joint_names):
            self.get_logger().warn(f'{what}: {len(msg.data)} values, IGNORED', throttle_duration_sec=1.0)
            return None
        return np.asarray(msg.data, dtype=float), self._now()

    def _on_cmd(self, msg):
        self.cmd = self._vector(msg, 'torque_cmd') or self.cmd

    def _on_acc(self, msg):
        self.acc = self._vector(msg, 'qddot') or self.acc

    def _on_recovery(self, _request, response):
        was = self.twin.reflex
        self.twin.error_recovery()
        self.reported_reflex = ''
        response.success = True
        response.message = f'recovered from: {was}' if was else 'no error'
        self.get_logger().info(f'error_recovery: {response.message}')
        return response

    def _tick(self):
        now = self._now()
        q_m = v_m = tau = None
        for k in range(self.cycles):
            t = now + k * self.twin.dt
            cmd_ok = self.cmd is not None and t - self.cmd[1] < self.cmd_timeout
            acc_ok = self.acc is not None and t - self.acc[1] < self.acc_timeout
            q_m, v_m, tau = self.twin.step(self.cmd[0] if cmd_ok else None, cmd_ok,
                                           self.acc[0] if acc_ok else None, acc_ok)
        law = self.twin.law
        if law.holding and self.cmd is not None and not self.was_holding:
            self.get_logger().error('torque_cmd stale: HOLD on the current pose')
        self.was_holding = law.holding and self.cmd is not None
        if self.twin.reflex and self.twin.reflex != self.reported_reflex:
            self.reported_reflex = self.twin.reflex
            self.get_logger().error(f'REFLEX {self.twin.reflex}: the robot stops (~/error_recovery to resume)')
            self.reflex_pub.publish(String(data=self.twin.reflex))

        if self.rtf > 0.0:
            self.sim_t += self.cycles * self.twin.dt
            sec = int(self.sim_t)
            stamp = Time(sec=sec, nanosec=int((self.sim_t - sec) * 1e9))
            self.clock_pub.publish(ClockMsg(clock=stamp))
        else:
            stamp = self.get_clock().now().to_msg()
        js = JointState(name=self.joint_names, position=q_m.tolist(), velocity=v_m.tolist(),
                        effort=tau.tolist())
        js.header.stamp = stamp
        self.js_pub.publish(js)


def main(args=None):
    rclpy.init(args=args)
    node = TorqueSimulator()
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
