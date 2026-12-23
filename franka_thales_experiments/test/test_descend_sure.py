"""22/12/2026: a descent waits a little for a better scored grasp (grasp_cycle.sure_enough)."""
from types import SimpleNamespace

from franka_thales_experiments.follow.grasp_cycle import sure_enough


def brain(score):
    return SimpleNamespace(descend_sure_score=score, descend_sure_s=1.0, get_logger=lambda: SimpleNamespace(info=lambda *a, **k: None))


def test_off_and_good_scores_go_at_once():
    assert sure_enough(brain(0.0), [0.1], 0.0) and sure_enough(brain(0.6), [0.5, 0.7, 0.8], 0.0)


def test_low_score_waits_at_most_descend_sure_s():
    b = brain(0.6)
    out = [sure_enough(b, [0.3], 0.1 * i) for i in range(12)]
    assert not any(out[:10]) and out[11]


def test_a_better_grasp_ends_the_wait_and_a_later_descent_waits_again():
    b = brain(0.6)
    assert not sure_enough(b, [], 0.0) and sure_enough(b, [0.7], 0.3)
    assert not sure_enough(b, [0.2], 0.4)
    assert not sure_enough(b, [0.2], 5.0)
