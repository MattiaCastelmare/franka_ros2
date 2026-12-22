"""22/12/2026 (lab 16:44): which controller moves the arm, from the active ones (voice_commands.active_arm)."""
from franka_thales_experiments.nodes.voice_commands import active_arm


def test_active_arm():
    other = 'joint_state_broadcaster'
    assert active_arm({other, 'rt_torque_controller'}) == 'follow'
    assert active_arm({other, 'joint_trajectory_controller'}) == 'poses'
    assert active_arm({other}) is None      # still starting: nothing decided
