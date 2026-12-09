"""25/11/2026 (113449 at 11:37:11, the user: "I had taken it; it said I still have the object, then that it dropped it"): the hand left
1 s before the gripper state saw it empty; a leave timer left over from the give before (released by the gripper state) made the
give give up at once. Each leave waits its own belief_settle_s / give_evidence_s."""
from franka_thales_experiments.follow.grasp_cycle import GraspCycleMixin


def test_stale_leave_timer_is_reset_at_present():
    import inspect
    code = inspect.getsource(GraspCycleMixin.give_goal)
    i = code.index("self.set_phase('PRESENT'")
    assert 'self.give_gone_t = None' in code[max(0, i - 200):i]
    assert 'if not gone and now - self.phase_t <= self.give_timeout:' in code
