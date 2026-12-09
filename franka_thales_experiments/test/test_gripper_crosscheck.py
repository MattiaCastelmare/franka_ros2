"""24/11 lab (100910): the gripper estimator cross-checked by the D405 depth and the D455 (grasp_cycle.object_elsewhere, on_belief veto),
and the palm height spike gate (perception.on_hand)."""
import numpy as np
from std_msgs.msg import Float32MultiArray

from franka_thales_experiments.follow.grasp_cycle import GraspCycleMixin


class Log:
    def info(self, *a, **k): pass
    def warn(self, *a, **k): pass


class Fake(GraspCycleMixin):
    def __init__(self):
        self.t = 100.0
        self.grip_px, self.d455_hist, self.recent_objs = [], [], []
        self.empty_px, self.elsewhere_d455_n, self.give_check_m = 2000.0, 8, 0.10
        self.palm, self.p_t, self.q = np.array([0.0, 0.6, 0.15]), np.array([0.0, 0.6, 0.45]), None
        self.phase, self.holding, self.give_on, self.grip_t = 'HOME', True, True, 90.0
        self.base_task, self.given_empty, self.give_verified = 'grasp', False, True

    def now(self):
        return self.t

    def nf(self, n):
        return n

    def get_logger(self):
        return Log()


def belief(f, armed, obj):
    m = Float32MultiArray()
    m.data = [float(armed), float(obj)]
    f.on_belief(m)
    return f.bel


def test_estimator_object_kept_without_other_evidence():
    f = Fake()
    assert belief(f, 0, 1)[2] == 1   # nothing else says where the object is: the estimator stands


def test_empty_gripper_depth_overrules_the_estimator():
    f = Fake()
    f.grip_px = [(f.t - 0.05 * k, 1600) for k in range(16)] + [(f.t - 3.0 - 0.05 * k, 30000) for k in range(20)]   # 100910: 20000-47000 held, then 1200-2058
    assert belief(f, 0, 1)[2] == 0
    f.grip_px = []
    assert belief(f, 0, 1)[2] == 0   # the veto holds until the estimator agrees or a new grasp
    f.grip_t = f.t + 1.0
    f.t += 2.0
    assert belief(f, 0, 1)[2] == 1


def test_small_object_never_called_empty_by_the_depth():
    f = Fake()
    f.grip_px = [(f.t - 0.05 * k, 1600) for k in range(16)] + [(f.t - 3.0 - 0.05 * k, 3000) for k in range(20)]   # a key: 3000 px held
    assert belief(f, 0, 1)[2] == 1


def test_d455_object_in_the_hand_away_from_the_gripper():
    # 24/11 lab 150211: at HOME the D455 'object in a hand' 71 cm away vetoed a held object: never outside a give
    f = Fake()
    f.d455_hist = [(f.t - 0.05 * k, 1) for k in range(10)]
    assert belief(f, 0, 1)[2] == 1
    f = Fake()
    f.phase = 'PRESENT'   # 24/11 lab 151300: not in a give either (a 'released' with the object still in the gripper)
    f.d455_hist = [(f.t - 0.05 * k, 1) for k in range(10)]
    assert belief(f, 0, 1)[2] == 1
    g = Fake()
    g.palm = g.p_t + np.array([0.0, 0.0, -0.10])   # the hand at the gripper (PRESENT): the D455 'held' says nothing
    g.d455_hist = [(g.t - 0.05 * k, 1) for k in range(10)]
    assert belief(g, 0, 1)[2] == 1


def test_depth_needs_a_full_second_of_empty():
    f = Fake()
    f.grip_px = [(f.t - 0.05 * k, 1600) for k in range(6)]   # 0.3 s only: not enough
    assert belief(f, 0, 1)[2] == 1
    g = Fake()
    g.grip_px = [(g.t - 0.05 * k, 1600 if k % 3 else 20000) for k in range(20)]   # an object in a third of the frames: not empty
    assert belief(g, 0, 1)[2] == 1


def test_taken_in_present_from_the_depth():
    f = Fake()
    f.phase, f.phase_t, f.give_start_t = 'PRESENT', f.t - 2.0, f.t - 2.0
    f.belief = lambda now, max_age=0.5: (now, 0, 1)   # the nets still say 'object' (100910 at 156.5-158.5 s)
    assert not f.taken_now(f.t)
    f.grip_px = [(f.t - 0.05 * k, 1500) for k in range(20)] + [(f.t - 3.0 - 0.05 * k, 30000) for k in range(20)]
    assert f.taken_now(f.t)


class FakeGrasp(GraspCycleMixin):
    """the PUSH of a grasp (grasp_goal) with the hand moving away"""
    def __init__(self, fired):
        self.t = 50.0
        self.phase, self.fired = 'PUSH', fired
        self.palm = np.array([0.10, 0.55, 0.20])             # moved 10 cm from where the descent started
        self.palm_v = np.array([0.0, 0.10, 0.0])
        self.descend = {'palm': np.array([0.0, 0.55, 0.20]), 'R': np.eye(3), 'push': 0.012, 't': 49.9, 'g': np.array([0.0, 0.55, 0.25]),
                        'axis': np.array([0.0, 0.0, -1.0]), 'h0': 0.1, 's': 0.1, 'z_top': 0.25, 'palm_push': np.array([0.0, 0.55, 0.20])}
        self.abort_move, self.abort_speed, self.peak_force, self.abort_wait = 0.05, 0.3, 2.0, 0.5
        self.p_t = np.array([0.0, 0.55, 0.30])
        self.phases = []
        self.settle_since = None

    def now(self):
        return self.t

    def get_logger(self):
        return Log()

    def hand_fresh(self, now):
        return True

    def gripper_open(self, now):
        return not self.fired

    def set_phase(self, p, why=''):
        self.phases.append((p, why))
        self.phase = p

    def follow_goal(self, now):
        return self.palm + np.array([0, 0, 0.2]), np.eye(3)



def test_fired_in_the_push_is_a_grasp_even_if_the_hand_moves():
    # 24/11 lab 151300 at 652.7 s: the hand moved 5 cm in the PUSH, the gripper had fired: it went back to FOLLOW (up towards the user)
    f = FakeGrasp(fired=True)
    p, R = f.grasp_goal(f.t)
    assert f.phases and f.phases[-1][0] == 'GRIP', f.phases
    assert np.allclose(p, f.p_t)                       # it stays where it is (then LIFT straight up), not towards the hand
    g = FakeGrasp(fired=False)                         # not fired yet: it stops where it is for 0.5 s ...
    p, R = g.grasp_goal(g.t)
    assert not g.phases and np.allclose(p, g.p_t)
    g.t += 0.2
    g.fired = True                                     # ... and fires 0.2 s later (151300: 70 ms after the abort): a grasp
    g.grasp_goal(g.t)
    assert g.phases and g.phases[-1][0] == 'GRIP'
    h = FakeGrasp(fired=False)                         # never fires: back to FOLLOW after the wait
    h.grasp_goal(h.t)
    h.t += 0.6
    h.grasp_goal(h.t)
    assert h.phases and h.phases[-1][0] == 'FOLLOW'


class _Pub:
    def publish(self, m):
        pass


def _verdict(armed, obj, after_s, seen_after=0.3):
    """the verdict after_s s after the GRIP with the joint state (armed, obj) since seen_after s after it"""
    f = Fake()
    f.grip_t, f.bel_verdict_s, f.bel_hold_s, f.verdict_px = f.t, 2.5, 0.8, 3000
    f.check_pub, f.check_pub_t = _Pub(), -1e9
    f.bel_held_t = f.grip_t + seen_after if obj else -1e9
    f.t = f.grip_t + after_s
    f.bel = (f.t, armed, obj)
    return f.grasp_verdict(f.t)


def test_grasp_outcomes_fired_object_lost_missed():
    # 24/11 (the user): held = fired AND the object in it; fired and empty = lost (re-arm); not fired = missed (try again)
    assert _verdict(0, 1, 1.2) == 'held'
    assert _verdict(0, 0, 1.2) is None and _verdict(0, 0, 2.6) == 'lost'
    assert _verdict(1, 0, 2.6) == 'missed'
    assert _verdict(1, 1, 2.6) == 'missed'     # an object seen with the gripper still armed is no grasp
