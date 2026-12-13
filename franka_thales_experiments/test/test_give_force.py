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
