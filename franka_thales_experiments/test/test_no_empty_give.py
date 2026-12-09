"""24/11/2026 evening (the user: "it thought it had the object and came to give it to me with nothing in the gripper: check ALL the
cases at every change"). Two runs: 174508 (the banana slipped out after "got it") and 175418 at 93 s ("I lost it. Rearm the gripper."
and 4 s later "Giving you the object."): the verdict 'lost' (fired and empty) left holding True and the give check at home handled
only 'missed' / 'held', so the fired-gripper fallback started a give of an empty gripper. The give may start ONLY after 'held'."""
import numpy as np
import pytest

from franka_thales_experiments.follow.grasp_cycle import GraspCycleMixin


class Log:
    def info(self, *a, **k):
        pass

    warn = info


class Pub:
    def publish(self, m):
        pass


class Fake(GraspCycleMixin):
    """The state right after a grasp (LIFT: holding True, given_empty False), the verdict forced by the test."""

    def __init__(self, verdict, armed):
        self.verdict, self.armed = verdict, armed
        self.home = (np.array([0.0, 0.4, 0.5]), np.eye(3))
        self.phase, self.phase_t, self.phases = 'LIFT', 0.0, []
        self.holding, self.given_empty, self.just_grasped = True, False, True
        self.give_on, self.grasp_on, self.gave, self.done_t, self.base_task = False, True, False, None, 'grasp'
        self.give_check, self.give_verified, self.give_check_t0, self.grip_t = True, False, None, 0.0
        self.rearm_wait, self.last_fired, self.said = False, False, []
        self.check_pub, self.check_pub_t, self.recent_objs, self.grip_px = Pub(), -1e9, [], []
        self.give_check_s, self.give_check_px, self.give_check_m, self.give_check_n, self.give_after_grasp = 3.0, 3000, 0.05, 5, True
        self.tau, self.tau0, self.q, self.palm, self.present = None, None, None, None, False
        self.descend = self.settle_since = self.grasp = None
        self.p_t = np.array([0.0, 0.4, 0.5])
        self.give_hits, self.give_cmd_s, self.give_cmd_t = [], 15.0, -1e9
        self.d455_frames, self.give_busy_frac, self.give_busy_hold = [], 0.5, 1.5
        self.give_reach, self.min_z, self.give_min_z, self.give_wait, self.give_in_reach_t = 1.0, -0.05, 0.10, 0.7, None

    def belief(self, now, max_age=0.5):
        return (now, self.armed, 1 if self.verdict == 'held' else 0)   # (t, armed, object)

    def grasp_verdict(self, now):
        return self.verdict

    def say_result(self, r):
        self.said.append(r)

    def hand_fresh(self, now):
        return False

    def ext_force(self):
        return np.zeros(3)

    def gripper_open(self, now):
        return None

    def nf(self, n):
        return n

    def get_logger(self):
        return Log()

    def set_phase(self, p, why=''):
        self.phase, self.phases = p, self.phases + [p]

    def fk(self, q):
        return np.eye(4)

    class chain:   # the force log at home reads the Jacobian's singular values
        n_joints = 6

        @staticmethod
        def jacobian(q):
            return np.eye(6)

    cols = list(range(6))


@pytest.mark.parametrize('verdict, armed, after, holding', [
    ('held', 0, 'held', True),       # fired with the object: holding, the give will start at home
    ('lost', 0, 'rearm', False),     # 175418 at 93 s: fired and empty -> nothing held
    ('missed', 0, 'rearm', False),   # missed with the gripper fired (said 'lost'): nothing held
    ('missed', 1, 'retry', True),    # never fired, still armed: the grasp goes on (back to FOLLOW), no give either
])
def test_after_lift_holding_only_when_held(verdict, armed, after, holding):
    f = Fake(verdict, armed)
    assert f.after_lift(1.0) == after
    assert f.holding is holding
    assert f.given_empty is (not holding)


@pytest.mark.parametrize('verdict', ['lost', 'missed'])
def test_no_give_at_home_without_the_object(verdict):
    # 175418: at home the give check saw 'lost' and fell through to "the grasp fired = object in it": give of nothing
    f = Fake(verdict, 0)
    f.phase, f.phase_t, f.give_on, f.last_fired = 'HOME', 0.0, True, True
    f.grip_px = [(1.0, -1)] * 10        # no closed-empty gripper reference on this PC (the depth test gives -1)
    f.give_goal(1.0)
    assert not f.give_verified
    assert not f.give_on and not f.holding


def test_give_at_home_with_the_object():
    f = Fake('held', 0)
    f.phase, f.phase_t, f.give_on = 'HOME', 0.0, True
    f.give_goal(1.0)
    assert f.give_verified


def test_fired_fallback_never_against_a_gripper_seen_empty():
    # 174508: the gripper state saw the object leave on the way home (given_empty); no verdict yet at home (None, 3 s after the grip),
    # no gripper reference: the fallback "fired = object in it" must not confirm a give
    f = Fake(None, 0)
    f.phase, f.phase_t, f.give_on, f.last_fired = 'HOME', 0.0, True, True
    f.holding, f.given_empty = False, True
    f.q = np.zeros(6)                   # the arm's joints known: the D405 / depth / fired-fallback block runs
    f.grip_px = [(5.0, -1)] * 10
    f.give_goal(5.0)
    assert not f.give_verified


def test_fired_fallback_still_gives_a_held_object_without_reference():
    # the 12/11 case the fallback is for: fired, the object in it, YOLO not seeing it, no gripper reference: the give must still start
    f = Fake(None, 0)
    f.phase, f.phase_t, f.give_on, f.last_fired = 'HOME', 0.0, True, True
    f.q = np.zeros(6)
    f.grip_px = [(5.0, -1)] * 10
    f.give_goal(5.0)
    assert f.give_verified
