"""22/12/2026: the brain and the planner are really built with the lab's options (a parameter read twice stopped the brain at the start)."""
import pytest

rclpy = pytest.importorskip('rclpy')


@pytest.mark.parametrize('extra', [[], ['-p', 'give_force_release:=true', '-p', 'ext_wrench_topic:=torques', '-p', 'give_down_if_touch:=true']])
def test_handover_manager_starts(extra):
    from franka_thales_experiments.nodes.handover_manager import HandoverManager
    rclpy.init(args=['test', '--ros-args', *extra])
    try:
        n = HandoverManager()
        assert n.gf_torques is bool(extra) and n.gf_on is bool(extra)
        n.destroy_node()
    finally:
        rclpy.shutdown()


def test_follower_starts():
    from franka_thales_experiments.nodes.ruckig_follower import RuckigFollower
    rclpy.init(args=['test', '--ros-args', '-p', 'lock_joint7_rad:=0.6939', '-p', 'fb_lowpass_hz:=15.0'])
    try:
        RuckigFollower().destroy_node()
    finally:
        rclpy.shutdown()
