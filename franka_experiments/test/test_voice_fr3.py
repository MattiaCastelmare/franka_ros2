"""The FR3 parts of the voice commander (12/12/2026): stop reasons, pose_server's quintic, the launch arguments."""

import numpy as np
import pytest

from franka_experiments.voice.franka_stop import StopReasonParser, motion_hint, parse_reason
from franka_experiments.voice.supervisor import easy_torque_args


@pytest.mark.parametrize('line, key', [
    ('[ros2_control_node-1] libfranka: Move command aborted: motion aborted by reflex! '
     '["joint_velocity_violation"]', 'joint_velocity'),
    ('[rt_torque_controller-3] [ERROR] [1.0] [NS_1.rt_torque_controller]: REFLEX joint_velocity_violation: '
     'fr3_joint2 at -0.17 rad/s (position envelope: -0.17..+2.62 at q -1.766): the robot stops', 'joint_velocity'),
    ('libfranka: Move command aborted: motion aborted by reflex! ["cartesian_reflex"]', 'collision'),
    ('franka::ControlException: libfranka: ["communication_constraints_violation"]', 'communication'),
    ('libfranka: Move command aborted: motion aborted by reflex! ["some_new_violation"]', 'other'),
])
def test_stop_reasons_of_libfranka_and_the_twin(line, key):
    found = parse_reason(line)
    assert found is not None and found[0] == key
    assert StopReasonParser().feed(line) == found


def test_ordinary_lines_are_no_stop():
    assert parse_reason('[mpc_commander-11] [INFO] MPC 50 solves, 0 failed') is None
    assert parse_reason('joint_velocity_violation threshold set to 0.95') is None   # no stop marker


def test_motion_hint_names_a_joint_at_its_limit():
    lo, hi = -np.ones(7), np.ones(7)
    q = np.zeros(7)
    q[3] = 0.99
    spoken, _ = motion_hint([(0.0, np.zeros(7)), (0.1, q)], lo, hi)
    assert spoken == 'joint 4 at its limit'


def test_pose_server_quintic_rests_at_both_ends():
    from franka_experiments.nodes.pose_server import move_time, quintic
    q0, q1 = np.zeros(7), np.full(7, 0.5)
    T = move_time(q0, q1, peak_speed=0.4, min_time=1.0)
    assert T == pytest.approx(1.875 * 0.5 / 0.4)
    for t, q_ref in ((0.0, q0), (T, q1), (2 * T, q1)):
        q, v, a = quintic(q0, q1, T, t)
        assert np.allclose(q, q_ref) and np.allclose(v, 0.0) and np.allclose(a, 0.0, atol=1e-9)
    _, v_mid, _ = quintic(q0, q1, T, T / 2)
    assert np.max(v_mid) == pytest.approx(0.4)          # the peak speed asked


def test_the_voice_mode_becomes_the_franka_launch_arguments():
    assert easy_torque_args({'mode': 'sim', 'human': 'true'}) == {
        'human': 'true', 'real': 'false', 'simulator': 'python'}
    assert easy_torque_args({'mode': 'real'}) == {'real': 'true'}
    assert easy_torque_args({'mode': 'mock'}) == {'real': 'true', 'use_fake_hardware': 'true'}
