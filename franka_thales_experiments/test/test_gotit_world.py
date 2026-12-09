"""25/11/2026 (105632 at 167 s, the user: "it grasped, it slipped, it said got it while it did not have it"): a 'held' of the
sensors (the gripper depth: the hand under the gripper) against the world state closed and EMPTY waits; the world state decides:
closed_object -> held (192004 at 201 s), still closed_empty -> lost. Without the conflict the sensors' verdict as before."""
from franka_thales_experiments.follow.grasp_cycle import GraspCycleMixin


class Log:
    def info(self, *a, **k):
        pass

    warn = info


class Fake(GraspCycleMixin):
    def __init__(self, sensors, world):
        self.sensors, self.world, self.world_seen_belief = sensors, dict(gripper=world), True
        self.grip_t, self.bel_verdict_s = 0.0, 2.5

    def get_logger(self):
        return Log()

    def grasp_verdict_sensors(self, now):
        return self.sensors


def test_slip_depth_held_world_empty_is_lost():
    f = Fake('held', 'closed_empty')
    assert f.grasp_verdict(2.5) is None   # no 'Got it' yet
    f.sensors = 'lost'                     # a flicker of the nets in between does not decide
    assert f.grasp_verdict(4.0) is None
    assert f.grasp_verdict(5.5) == 'lost'


def test_world_sees_object_later_is_held():
    f = Fake('held', 'closed_empty')
    assert f.grasp_verdict(2.2) is None
    f.world['gripper'] = 'closed_object'
    assert f.grasp_verdict(4.5) == 'held'


def test_no_conflict_unchanged():
    for s, w in (('held', 'closed_object'), ('lost', 'closed_empty'), ('missed', 'armed'), (None, 'unknown')):
        assert Fake(s, w).grasp_verdict(2.5) == s


def test_without_estimator_unchanged():
    f = Fake('held', 'closed_empty')
    f.world_seen_belief = False
    assert f.grasp_verdict(2.5) == 'held'


def test_depth_clearly_full_is_held_whatever_the_nets():
    # 25/11 lab 114355: a mandarin at the edge of the D405 image, the nets empty, the depth 5600 px: held
    f = Fake('held', 'closed_empty')
    f.grip_px = [(2.5 - 0.05 * i, 5600) for i in range(8)]
    assert f.grasp_verdict(2.5) == 'held'
    f = Fake('held', 'closed_empty')
    f.grip_px = [(2.5 - 0.05 * i, 3075) for i in range(8)]   # the hand under the gripper (105632): still waits
    assert f.grasp_verdict(2.5) is None


def test_cup_still_in_the_hand_is_not_held_by_depth():
    # 25/11 lab 120218: the cup in the user's hand under the gripper, depth 9530 px, the D455 sees the hand holding it: no 'Got it'
    f = Fake('held', 'closed_empty')
    f.grip_px = [(2.0 - 0.05 * i, 9530) for i in range(8)]
    f.d455_hist = [(2.0 - 0.07 * i, 1) for i in range(14)]
    assert f.grasp_verdict(2.0) is None
    f.d455_hist = [(2.0 - 0.07 * i, 0) for i in range(14)]   # the hand seen empty: the depth is the object in the gripper
    assert f.grasp_verdict(2.1) == 'held'
