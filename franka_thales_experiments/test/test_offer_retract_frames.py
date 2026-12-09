"""22/11/2026 (the user's notes, 171304 at 92, 308 and 428 s: "it says my hand is not held out: say it only when confirmed for 3-4
frames"): the quick retract (palm going away from the base faster than offer_retract_speed) ends the offer only after
offer_retract_frames palm updates in a row; a single fast frame (the D455 palm jumping) does not."""
import numpy as np

from franka_thales_experiments.follow.perception import PerceptionMixin


class Log:
    def info(self, *a, **k):
        pass


class Fake(PerceptionMixin):
    def __init__(self):
        self.r_hist, self.offer_win, self.max_dist, self.offer_reach, self.offer_zone = [], 1.0, 0.85, 0.15, 0.75
        self.offer_back_v, self.offer_back_lead, self.offer_back_min, self.offer_back = 0.30, 0.3, 0.08, 0.20
        self.offer_back_s, self.offer_back_frames = 0.5, 4
        self.offer_on, self.offer_r, self.retract_t = True, 0.60, None

    def get_logger(self):
        return Log()


def step(f, t, r, v_out):
    f.palm = np.array([r, 0.0, 0.2])
    f.palm_v = np.array([v_out, 0.0, 0.0])
    f.update_offer(t)


def test_one_fast_frame_keeps_the_offer():
    f = Fake()
    step(f, 0.00, 0.70, 0.6)    # one jump outwards
    step(f, 0.03, 0.62, 0.0)
    step(f, 0.06, 0.62, 0.0)
    assert f.offer_on


def test_four_fast_frames_end_it():
    f = Fake()
    for k in range(4):
        step(f, 0.03 * k, 0.70 + 0.02 * k, 0.6)
    assert not f.offer_on


class FakeP(Fake):
    def __init__(self):
        super().__init__()
        self.hand_timeout, self.hand_off_s, self.min_z, self.present, self.hand_bad_since = 0.3, 0.3, 0.0, True, None


def test_hand_lost_briefly_stays_held_out():
    """22/11 (171304 replay at 77-79 s): the tracker loses the hand for ~1 s, the hand comes back where it was: still held out."""
    f = FakeP()
    f.palm, f.hand_t = np.array([0.6, 0.0, 0.2]), 10.0
    f.update_presence(10.0)
    f.update_presence(10.5)            # no new palm: stale
    f.update_presence(10.9)
    assert not f.present and not f.offer_on
    f.palm, f.hand_t = np.array([0.62, 0.02, 0.2]), 11.2
    f.update_presence(11.2)
    assert f.present and f.offer_on
    f.update_presence(11.6)
    f.update_presence(12.0)
    f.palm, f.hand_t = np.array([0.6, 0.0, 0.2]), 15.0   # back after 3 s: a new offer has to be seen
    f.update_presence(15.0)
    assert f.present and not f.offer_on
