"""pick_place_qddot_commander's task clock with an arm that does not follow (held at home).

- resume_at_checkpoint false: the reference stops where the arm fell behind and waits there.
- resume_at_checkpoint true: at the stall the reference restarts from the TCP with a straight
  move to the checkpoint (pick, from the move to pick), and the preview shows that move.

The real node on its own ROS context (domain 90), reference_only, publishers replaced by
sinks, its clock driven from here.
"""

import numpy as np
import pytest
import rclpy
from rclpy.clock import ClockType
from rclpy.parameter import Parameter
from rclpy.time import Time
from sensor_msgs.msg import JointState

from franka_experiments.nodes.pick_place_qddot_commander import PickPlaceQddotCommander
from franka_experiments.utils.constants import FR3_JOINT_NAMES

Q_HOME = np.array([0.0, -0.785, 0.0, -2.356, 0.0, 1.578, 0.785])
DT = 0.01


class Clock:
    def __init__(self, t):
        self.t = t

    def now(self):
        return Time(nanoseconds=int(round(self.t * 1e9)), clock_type=ClockType.ROS_TIME)


class Sink:
    def __init__(self):
        self.last = None

    def publish(self, msg):
        self.last = msg


@pytest.fixture(scope='module')
def context():
    ctx = rclpy.Context()
    rclpy.init(context=ctx, domain_id=90)
    yield ctx
    rclpy.shutdown(context=ctx)


def held_at_home(context, seconds, **params):
    """Tick the node for `seconds` with the arm held at home; returns the node and the
    phases met, in order."""
    params = {'reference_only': True, 'warmup_s': 0.1, 'ramp_s': 0.1, 'z_offset': 0.0, **params}
    node = PickPlaceQddotCommander(context=context,
                                   parameter_overrides=[Parameter(k, value=v) for k, v in params.items()])
    node.destroy_timer(node.timer)
    for name in ('pub', '_sp_pub', '_phase_pub', '_cycle_pub', '_ref_pub', '_clock_pub', '_traj_pub'):
        setattr(node, name, Sink())
    clock = Clock(100.0)
    node.get_clock = lambda: clock
    node.t0 = clock.now()
    js = JointState(name=list(FR3_JOINT_NAMES), position=Q_HOME.tolist(), velocity=[0.0] * 7)
    phases = []
    for _ in range(int(round(seconds / DT))):
        clock.t += DT
        node._js_cb(js)
        node._tick()
        if node._last_phase is not None and (not phases or phases[-1] != node._last_phase):
            phases.append(node._last_phase)
    return node, phases


def reference(node):
    p = node._ref_msg.pose.position
    return np.array([p.x, p.y, p.z])


def test_without_checkpoints_the_reference_waits_where_the_arm_fell_behind(context):
    node, phases = held_at_home(context, 4.0, resume_at_checkpoint=False)
    home = node.trajectory.home
    assert phases == ['STARTUP_RAMP', 'MOVE_TO_PICK']
    assert node._clock_msg.data[1] < 0.1                 # stopped
    gap = np.linalg.norm(reference(node) - home)
    assert 0.08 < gap < node.clock.e_stop + 0.01         # where e reached e_stop, between home and pick
    node.destroy_node()


def test_with_checkpoints_the_reference_heads_for_pick_from_the_tcp(context):
    node, phases = held_at_home(context, 4.0, resume_at_checkpoint=True)
    traj = node.trajectory
    assert phases == ['STARTUP_RAMP', 'MOVE_TO_PICK', 'RECOVER_TO_PICK']
    rec = traj._recovery
    assert rec.window[1] == pytest.approx(traj.prefix_time + traj.phases[0].duration)   # up to pick
    assert np.linalg.norm(traj._task_at(rec.t_join)[0] + rec.offset - traj.home) < 1e-3   # from the held TCP
    # The preview ends nearer pick than it starts: the move, not a frozen point
    points = node._traj_pub.last.points
    first, last = (np.array([pt.transforms[0].translation.x, pt.transforms[0].translation.y,
                             pt.transforms[0].translation.z]) for pt in (points[0], points[-1]))
    assert np.linalg.norm(last - traj.pick) <= np.linalg.norm(first - traj.pick) + 1e-9
    node.destroy_node()


def test_with_checkpoints_a_held_arm_keeps_the_same_checkpoint(context):
    node, phases = held_at_home(context, 10.0, resume_at_checkpoint=True)
    assert phases == ['STARTUP_RAMP', 'MOVE_TO_PICK', 'RECOVER_TO_PICK']
    assert node.trajectory._recovery.window[1] == pytest.approx(node.trajectory.prefix_time + node.trajectory.phases[0].duration)
    # The reference never runs further than e_stop from the held TCP
    assert np.linalg.norm(reference(node) - node.trajectory.home) < node.clock.e_stop + 0.01
    node.destroy_node()
