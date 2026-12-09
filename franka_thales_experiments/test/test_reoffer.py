"""9/12/2026: the one-new-offer rule of the brain (reoffer_below; bench of the lab PC: gq5d5, alpha 3, new offer under 0.35)."""
from types import SimpleNamespace

from franka_thales_experiments.follow.grasp_cycle import GraspCycleMixin


class Brain(GraspCycleMixin):
    def __init__(self, below=0.35):
        self.reoffer_below, self.reoffer_window_s, self.reoffer_score_s = below, 60.0, 0.5
        self.reoffer_t, self.grasp_scores, self.settle_since = None, [], 1.0
        self.said, self.phases = [], []
        self.say_pub = SimpleNamespace(publish=lambda m: self.said.append(m.data))

    def get_logger(self):
        return SimpleNamespace(info=lambda *a, **k: None)

    def set_phase(self, phase, reason=''):
        self.phases.append((phase, reason))


def test_off_by_default():
    b = Brain(below=0.0)
    b.grasp_scores = [(10.0, 0.1)]
    assert b.reoffer_needed(10.0) is None


def test_low_score_asks_once_then_takes_the_next_offer():
    b = Brain()
    b.grasp_scores = [(9.8, 0.20), (10.0, 0.30)]
    low = b.reoffer_needed(10.0)
    assert low == 0.30
    b.ask_reoffer(10.0, low)
    assert b.phases[-1][0] == 'RETURN' and 'another way' in b.phases[-1][1] and b.said
    b.grasp_scores = [(20.0, 0.10)]             # the second offer, even worse: taken anyway
    assert b.reoffer_needed(20.0) is None
    b.grasp_scores = [(71.0, 0.10)]             # after the window a new delivery decides again
    assert b.reoffer_needed(71.0) == 0.10


def test_high_score_goes_down_and_old_scores_do_not_count():
    b = Brain()
    b.grasp_scores = [(9.0, 0.10), (10.0, 0.80)]   # the 0.10 is older than reoffer_score_s
    assert b.reoffer_needed(10.0) is None
    b.grasp_scores = [(9.0, 0.10)]
    assert b.reoffer_needed(10.0) is None          # no recent score: no request
