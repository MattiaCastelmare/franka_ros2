"""13/12/2026: the robot-to-human release by force (follow/give_force.py), on a fake brain: what releases and what must not."""
import numpy as np

from franka_thales_experiments.follow.give_force import GiveForceMixin


class _Log:
    def info(self, *a, **k):
        pass

    warn = info


class Fake(GiveForceMixin):
    """The brain's state the give reads, with the parameters of handover_manager.yaml."""

    def __init__(self, push_cos=0.7):
        self.t = 0.0
        self.gf_on, self.gf_sign, self.gf_lp, self.gf_bias_s = True, 1.0, 0.03, 0.3
        self.gf_k, self.gf_tau, self.gf_dead, self.gf_yield = 250.0, 0.15, 1.5, 0.05
        self.gf_soft_n, self.gf_soft_force, self.gf_grasp_force = 2.0, 15.0, 40.0
        self.gf_pull_hold, self.gf_share, self.gf_share_min, self.gf_max = 0.1, 0.7, 2.5, 20.0
        self.gf_open_speed, self.gf_hand_m, self.gf_hand_s = 0.05, 0.30, 2.0
        self.gf_push_cos, self.give_pull = push_cos, 5.0
        self.gf_touch_m, self.gf_soft_wk, self.gf_max_hold, self.gf_hand_touch_t = 0.15, 4.0, 0.05, -1e9
        self.gf_loosen_approach, self.grips, self.gf_yield_rel = False, [], 0.03
        self.gf_lift_m, self.gf_down_cos = 0.03, 0.8
        self.gf_force_pub, self.gf_grasp_cli, self.gf_move_cli = None, None, None
        self.F, self.F_t, self.F_hist, self.F_empty = None, -1e9, [], np.zeros(3)
        self.gf, self.gf_hand_seen_t = None, -1e9
        self.p_t = np.array([0.5, -0.2, 0.45])            # the TCP over the hand, 54 cm from the base
        self.palm = self.palm_raw = np.array([0.5, -0.2, 0.32])
        self.palm_v, self.give_palm0, self.give_goal_p = np.zeros(3), self.palm.copy(), None
        self.give_move_m, self.give_move_s, self.give_leave, self.give_timeout = 0.03, 1.5, 0.10, 15.0
        self.min_tcp_z, self.hand_width, self.phase, self.phase_t, self.hand_t = 0.1, 0.05, 'PRESENT', 0.0, 0.0
        self.opened, self.phases = False, []

    def now(self):
        return self.t

    def get_logger(self):
        return _Log()

    def hand_fresh(self, now):
        return self.palm is not None

    def hand_cmd(self, close, why=''):
        self.opened = not close

    def set_phase(self, phase, why=''):
        self.phase = phase
        self.phases.append(phase)

    def gf_open(self, why):
        self.opened = True

    def gf_regrasp(self, force, why):
        self.grips.append(force)
        return True

    def feed(self, F, seconds, dt=0.01):
        """The external force F (on the robot, base frame) for this long; the give's step at 100 Hz."""
        for _ in range(int(round(seconds / dt))):
            self.t += dt
            self.F, self.F_t = np.asarray(F, float), self.t
            self.F_hist.append((self.t, self.F.copy()))
            self.gf_present_goal(self.t, np.zeros(3), np.eye(3))


WEIGHT = np.array([0.0, 0.0, -3.0])          # a 300 g object hanging in the gripper


def _start(**kw):
    b = Fake(**kw)
    b.feed(WEIGHT, 0.5)                       # the bias: the weight
    return b


def test_pull_towards_the_person_releases():
    b = _start()
    out = np.r_[b.p_t[:2], 0.0] / np.linalg.norm(b.p_t[:2])
    b.feed(WEIGHT + 8.0 * out, 0.3)
    assert b.opened


def test_push_towards_the_robot_does_not_release():
    b = _start()
    out = np.r_[b.p_t[:2], 0.0] / np.linalg.norm(b.p_t[:2])
    b.feed(WEIGHT - 8.0 * out, 0.5)
    assert not b.opened


def test_push_without_the_direction_gate_releases():
    b = _start(push_cos=2.0)
    out = np.r_[b.p_t[:2], 0.0] / np.linalg.norm(b.p_t[:2])
    b.feed(WEIGHT - 8.0 * out, 0.5)
    assert b.opened                           # as before the gate: any 8 N change released


def test_the_receiver_taking_the_weight_releases():
    b = _start()
    b.feed(WEIGHT * 0.2, 0.4)                 # 80 % of the weight carried by the hand, no pull
    assert b.opened


def test_no_release_without_a_hand_near():
    b = _start()
    b.palm = b.palm_raw = np.array([0.9, 0.3, 0.3])   # the palm 60 cm away: a bump, not a take
    b.gf_hand_seen_t = -1e9
    out = np.r_[b.p_t[:2], 0.0] / np.linalg.norm(b.p_t[:2])
    b.feed(WEIGHT + 8.0 * out, 0.5)
    assert not b.opened


def test_the_arm_follows_the_pull_a_little():
    b = _start()
    out = np.r_[b.p_t[:2], 0.0] / np.linalg.norm(b.p_t[:2])
    b.feed(WEIGHT + 4.0 * out, 0.6)           # under the release: the arm gives way along the pull
    d = b.gf['d']
    assert not b.opened and 0.005 < float(d @ out) <= 0.05


def test_a_sideways_pull_releases():
    b = _start()
    side = np.array([-b.p_t[1], b.p_t[0], 0.0]) / np.linalg.norm(b.p_t[:2])   # square to the radial direction (the person across the table)
    b.feed(WEIGHT + 8.0 * side, 0.3)
    assert b.opened


def test_no_loosening_with_the_hand_far():
    """R2C6 t11: a 2.3 N wobble loosened the grip with the receiver 20 cm away: the bottle slid out."""
    b = _start()
    b.palm = b.palm_raw = np.array([0.7, -0.2, 0.40])   # the palm 20 cm away
    b.feed(WEIGHT + np.array([0.0, 0.0, 2.5]), 0.3)
    assert b.grips == []


def test_the_loosened_grip_holds_the_weight():
    b = _start()
    out = np.r_[b.p_t[:2], 0.0] / np.linalg.norm(b.p_t[:2])
    b.feed(WEIGHT + 3.0 * out, 0.05)
    assert b.grips and b.grips[0] >= 15.0
    b2 = Fake()
    b2.feed(np.array([0.0, 0.0, -6.0]), 0.5)           # a 600 g object: 4 x 6 N = 24 N
    b2.feed(np.array([0.0, 0.0, -6.0]) + 3.0 * out, 0.05)
    assert b2.grips and b2.grips[0] >= 24.0 - 1e-6


def test_a_short_hit_does_not_release():
    """R2C6 t3: the receiver's hand arriving hit the object at 22 N for a moment: not a take."""
    b = _start()
    out = np.r_[b.p_t[:2], 0.0] / np.linalg.norm(b.p_t[:2])
    b.feed(WEIGHT + 25.0 * out, 0.03)
    b.feed(WEIGHT, 0.3)
    assert not b.opened


def test_a_hard_pull_releases_after_it_lasts():
    b = _start()
    out = np.r_[b.p_t[:2], 0.0] / np.linalg.norm(b.p_t[:2])
    b.feed(WEIGHT + 25.0 * out, 0.08)
    assert b.opened


def test_a_hand_reaching_for_the_object_is_not_gone():
    """R2F8 t11: the receiver's hand moving 10+ cm TOWARDS the object was 'the hand went away': the robot left with it."""
    b = _start()
    b.palm = b.palm_raw = np.array([0.7, -0.25, 0.30])     # held out 20 cm off ...
    b.gf['palm_d0'] = None
    b.feed(WEIGHT, 0.1)
    b.palm = b.palm_raw = b.palm_v = None
    b.palm = b.palm_raw = np.array([0.52, -0.2, 0.36])    # ... then reaching to just under the object
    b.palm_v = np.zeros(3)
    b.feed(WEIGHT, 0.5)
    assert b.phase == 'PRESENT' and not b.opened


def test_the_hand_going_away_pulling_releases():
    """R2F7 t4: the receiver pulled the pen 10 cm away, the arm yielding, the force under the thresholds: 'gone', back home with it."""
    b = _start()
    toward = np.array([0.25, 0.0, 0.0])
    b.feed(WEIGHT + np.array([6.0, 0.0, 0.0]), 0.05)        # a pull, too short to release
    b.feed(WEIGHT + np.array([1.0, 0.0, 0.0]), 0.05)
    b.palm = b.palm_raw = b.palm + toward                   # the hand 25 cm away with it
    b.feed(WEIGHT + np.array([1.0, 0.0, 0.0]), 0.2)
    assert b.opened and 'RETURN' not in b.phases


def test_the_arm_following_the_pull_releases():
    b = _start()
    out = np.r_[b.p_t[:2], 0.0] / np.linalg.norm(b.p_t[:2])
    b.give_pull = 50.0                                      # the force rules out of the way: only the yield
    b.gf_max, b.gf_share = 1e9, 1e9
    b.feed(WEIGHT + 12.0 * out, 1.5)
    assert b.opened


def test_after_a_pull_the_robot_never_takes_it_back():
    b = _start()
    b.feed(WEIGHT + np.array([6.0, 0.0, 0.0]), 0.05)
    b.palm = b.palm_raw = b.palm + np.array([0.12, 0.0, 0.0])
    b.feed(WEIGHT, 1.0)
    assert 'RETURN' not in b.phases


def test_an_object_resting_on_the_palm_is_lifted_and_rezeroed():
    """R2L7 t21: the zero read 40 N up (the can stood on the palm): up 3 cm, a new zero, no 160 N grip."""
    b = Fake()
    z0 = b.p_t[2]
    b.feed(np.array([0.0, 0.0, 40.0]), 0.5)
    assert b.gf['p0'][2] > z0 + 0.02
    b.feed(WEIGHT, 0.5)                                   # lifted off the palm: the weight
    assert b.gf['F0'] is not None and b.gf['F0'][2] < 0.0


def test_the_loosened_grip_never_over_the_grasp_force():
    b = Fake()
    b.feed(np.array([0.0, 0.0, -30.0]), 0.5)              # a heavy object: 4 x 30 N = 120 N
    out = np.r_[b.p_t[:2], 0.0] / np.linalg.norm(b.p_t[:2])
    b.feed(np.array([0.0, 0.0, -30.0]) + 3.0 * out, 0.05)
    assert b.grips and b.grips[0] <= 40.0


def test_a_support_taken_away_is_not_a_take():
    """R2L7 t21: the palm under the object withdrawn: the change points straight down."""
    b = _start()
    b.feed(WEIGHT + np.array([0.0, 0.0, -9.0]), 0.5)
    assert not b.opened


def test_weight_on_a_palm_going_away_does_not_release():
    """R2L5 t22: the receiver's palm withdrawn as the object came to rest on it."""
    b = _start()
    b.palm_v = np.array([0.0, -0.2, 0.0])
    b.feed(WEIGHT * 0.1, 0.4)
    assert not b.opened


def test_a_palm_coming_up_under_the_object_is_not_lifted_away():
    """R2M5 t16: the receiver's hand reaching under the cup pushed it up: no lift away from the hand."""
    b = Fake()
    b.palm_v = np.array([0.0, 0.0, 0.2])
    z0 = b.p_t[2]
    b.feed(np.array([0.0, 0.0, 10.0]), 0.5)
    assert b.gf['p0'][2] < z0 + 0.01


def _follow(v, F_after, seconds=0.3):
    """A pull that releases, then F_after while the fingers open; the arm's target along the pull before and after [m]."""
    b = _start(push_cos=2.0)
    b.gf_follow_v, b.gf_follow_max = v, 0.04
    pull = np.array([0.0, -8.0, 0.0])                       # towards the person at the table's edge
    while not b.opened:
        b.feed(WEIGHT + pull, 0.01)
    d0 = b.gf['d'].copy()
    b.feed(WEIGHT + F_after, seconds)
    return b, d0, b.gf['d'].copy()


def test_the_arm_goes_on_with_the_pull_while_the_fingers_open():
    """24/12, the user: the robot comes slowly along while the hand pulls, so that the gripper has the time to open."""
    b, d0, d1 = _follow(0.08, np.array([0.0, -8.0, 0.0]))
    assert 0.020 < -(d1 - d0)[1] < 0.026 and abs((d1 - d0)[0]) < 1e-6      # 8 cm/s for 0.3 s, straight along the pull
    b, d0, d1 = _follow(0.0, np.array([0.0, -8.0, 0.0]))
    assert np.allclose(d0, d1)                                             # off by default: it stops where it gave


def test_the_arm_stops_once_nothing_pulls_it():
    b, d0, d1 = _follow(0.08, np.zeros(3))
    assert np.linalg.norm(d1 - d0) < 0.002


def test_the_arm_follows_a_few_centimetres_at_most():
    b, d0, d1 = _follow(0.30, np.array([0.0, -8.0, 0.0]), 0.5)
    assert abs(np.linalg.norm(d1 - d0) - 0.04) < 1e-6


def test_a_pull_down_never_takes_the_arm_under_its_lowest_height():
    b = _start(push_cos=2.0)
    b.gf_follow_v, b.gf_follow_max, b.gf_down_cos = 0.30, 0.04, 2.0
    b.min_tcp_z = b.p_t[2] - 0.01
    while not b.opened:
        b.feed(WEIGHT + np.array([0.0, 0.0, -9.0]), 0.01)
    b.feed(WEIGHT + np.array([0.0, 0.0, -9.0]), 0.2)
    p, _ = b.gf_present_goal(b.t, np.zeros(3), np.eye(3))
    assert p[2] >= b.min_tcp_z - 1e-9


def _turning(v, rate, seconds, dt=0.01):
    """The answers of arm_still with one joint turning at rate(t) [rad/s]."""
    b = Fake()
    b.give_still_v, b.q, out = v, np.zeros(7), []
    for _ in range(int(round(seconds / dt))):
        b.t += dt
        b.q = b.q + np.r_[np.zeros(6), rate(b.t) * dt]
        out.append(b.arm_still(b.t))
    return out


def test_the_object_is_presented_only_with_the_wrist_still():
    """R5VID t2: PRESENT with the wrist still turning the bottle upright, the turn's torques read as a pull: it fell."""
    r = _turning(0.08, lambda t: 1.0 if t < 0.8 else 0.0, 1.5)
    assert not any(r[:80]) and r[-1] and r.index(True) <= 105               # still within ~0.25 s of the end of the turn
    assert all(_turning(0.0, lambda t: 1.0, 0.5))                            # off by default


def test_an_arm_never_still_is_presented_after_a_wait():
    r = _turning(0.08, lambda t: 0.5, 3.5)
    assert not any(r[:290]) and r[-1]


def _torques(sign, hand, seconds, push_cos=0.7, lift=0.0):
    """The give on the joint torques: the arm holds the object's weight and the hand's force (N, on the tool), so its torques read the opposite."""
    b = Fake(push_cos=push_cos)
    b.gf_lift_m = lift
    b.gf_torques, b.gf_tau_sign, b.tau, b.tau0, on_tool = True, sign, np.zeros(7), np.zeros(7), [WEIGHT]
    b.ext_force = lambda: -on_tool[0]
    for k in range(int(round(seconds / 0.01)) + 50):
        b.t += 0.01
        on_tool[0] = WEIGHT + (np.asarray(hand, float) if k >= 50 else 0.0)
        if b.opened:
            break
        b.gf_present_goal(b.t, np.zeros(3), np.eye(3))
    return b


def test_the_arm_yields_with_the_hand_and_not_against_it():
    hand = np.array([0.0, -4.0, 0.0])
    assert _torques(-1.0, hand, 0.3).gf['d'][1] < -0.002                       # the arm goes where the hand pulls
    assert _torques(1.0, hand, 0.3).gf['d'][1] > 0.002                         # as it read until 24/12: against it


def test_a_pull_away_from_the_robot_releases_and_a_push_towards_it_does_not():
    out = np.array([0.5, -0.2, 0.0]) / np.hypot(0.5, 0.2)                      # from the base to the tool
    assert _torques(-1.0, 9.0 * out, 1.0).opened and not _torques(-1.0, -9.0 * out, 1.0).opened
    assert not _torques(1.0, 9.0 * out, 1.0).opened                            # the default reads that pull as a push: never released


def test_the_weight_of_the_object_is_not_read_as_the_palm_under_it():
    assert _torques(-1.0, np.zeros(3), 1.0, lift=0.03).gf.get('lifts', 0) == 0
    assert _torques(1.0, np.zeros(3), 1.0, lift=0.03).gf.get('lifts', 0) == 1     # the default lifts the arm 3 cm for a 300 g object: its weight reads up
