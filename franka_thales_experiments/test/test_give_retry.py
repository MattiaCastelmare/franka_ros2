"""22/11/2026 (171304 replay at 457-461 s: the right hand lowered after "right hand", OFFER -> "hand gone" -> OFFER three times in
1.3 s): in HOME a palm under give_min_z is not a hand in reach, and only the first offer after a spoken give skips the 2 s settle."""
import numpy as np

from franka_thales_experiments.follow.grasp_cycle import GraspCycleMixin


class Log:
    def info(self, *a, **k):
        pass

    warn = info


class Fake(GraspCycleMixin):
    def __init__(self):
        self.home = (np.array([0.0, 0.4, 0.5]), np.eye(3))
        self.phase, self.phase_t, self.phases = 'HOME', 0.0, []
        self.tau, self.tau0, self.q, self.give_check = None, None, None, False
        self.give_hits, self.give_cmd_s, self.give_cmd_t = [], 15.0, -1e9
        self.d455_frames, self.give_busy_frac, self.give_busy_hold = [], 0.5, 1.5
        self.give_reach, self.min_z, self.give_min_z, self.give_wait, self.give_in_reach_t = 1.0, -0.05, 0.10, 0.7, None
        self.present, self.palm, self.p_t = True, None, np.array([0.0, 0.4, 0.5])

    def hand_fresh(self, now):
        return True

    def ext_force(self):
        return np.zeros(3)

    def get_logger(self):
        return Log()

    def set_phase(self, p, why=''):
        self.phase, self.phases = p, self.phases + [p]


def run(f, t0, t1, z):
    f.palm = np.array([0.0, 0.6, z])
    for t in np.arange(t0, t1, 0.05):
        f.give_goal(float(t))
        if f.phase != 'HOME':
            return float(t)
    return None


def test_low_palm_is_not_offered_to():
    f = Fake()
    f.give_cmd_t = 0.0
    assert run(f, 0.0, 3.0, 0.0) is None   # the hand lowered under the table edge: no offer


def test_first_offer_at_once_the_next_after_the_settle():
    f = Fake()
    f.give_cmd_t = 0.0
    t = run(f, 0.0, 3.0, 0.25)
    assert t is not None and t < 1.0       # the spoken give: at once (give_wait only)
    f.phase, f.phase_t = 'HOME', 2.0       # that offer ended (hand gone)
    t2 = run(f, 2.0, 6.0, 0.25)
    assert t2 is not None and t2 >= 4.0    # the 2 s settle again, not a loop


class Pub:
    def publish(self, m):
        pass


def test_taken_during_the_offer_is_released():
    # 22/11 (171304 at 251-260 s): the object pulled out while the arm was still coming over the hand (OFFER): the gripper estimator
    # saw it leave, the check ran only in PRESENT; now RELEASED in OFFER too
    f = Fake()
    f.check_pub, f.check_pub_t = Pub(), -1e9
    f.phase, f.phase_t, f.give_start_t = 'OFFER', 0.0, 0.0
    f.palm = np.array([0.0, 0.6, 0.25])
    f.bel, f.bel_out_t = (1.0, 0, 0), 0.9   # (t, armed, object): fired, empty since 0.9 s
    f.give_goal(1.0)
    assert f.phase == 'RELEASED'


def test_still_in_the_gripper_keeps_offering():
    f = Fake()
    f.check_pub, f.check_pub_t = Pub(), -1e9
    f.phase, f.phase_t, f.give_start_t = 'OFFER', 0.0, 0.0
    f.bel, f.bel_out_t = (1.0, 0, 1), -1e9   # the object still in the gripper
    assert f.taken_now(1.0) is False
