"""11/12/2026: handover_candidates.StableChoice, the grasp that stays similar over the frames, not the best of each one."""
import numpy as np
from franka_experiments.utils.handover_candidates import StableChoice

PALM = np.array([0.5, -0.2, 0.4])


def _R(ap, y):
    ap, y = np.asarray(ap, float), np.asarray(y, float)
    return np.column_stack([np.cross(y, ap), y, ap])


TOP, TOP_TURNED, SIDE = _R([0, 0, -1], [0, 1, 0]), _R([0, 0, -1], [1, 0, 0]), _R([1, 0, 0], [0, 1, 0])
P = np.tile(PALM + [0, 0, 0.08], (3, 1))
R = np.stack([TOP, TOP_TURNED, SIDE])


def _run(scores, **kw):
    c = StableChoice(**kw)
    return [int(c.order(np.array(q), P, R, PALM, 0.1 * k)[0]) for k, q in enumerate(scores)], c


def test_one_lucky_frame_does_not_win():
    seq, c = _run([[0.6, 0.3, 0.3]] * 5 + [[0.6, 0.75, 0.3]] + [[0.6, 0.3, 0.3]] * 4)
    assert set(seq) == {0} and c.switches == 0


def test_a_better_family_that_lasts_wins_once():
    seq, c = _run([[0.5, 0.2, 0.3]] * 5 + [[0.3, 0.2, 0.9]] * 12)
    assert seq[0] == 0 and seq[-1] == 2 and c.switches == 1


def test_no_direction_is_preferred():
    assert set(_run([[0.4, 0.3, 0.6]] * 6)[0]) == {2}
    assert set(_run([[0.6, 0.3, 0.4]] * 6)[0]) == {0}


def test_the_half_turn_is_the_same_grasp():
    c = StableChoice()
    half = TOP @ np.diag([-1.0, -1.0, 1.0])
    c.order(np.array([0.6]), P[:1], TOP[None], PALM, 0.0)
    c.order(np.array([0.6]), P[:1], half[None], PALM, 0.1)
    assert c.switches == 0


def test_rescore_keeps_the_order_and_never_raises():
    q = np.array([0.4, 0.9, 0.5])
    o = np.array([0, 2, 1])
    s = StableChoice.rescore(q, o)
    assert list(np.argsort(-s)) == [0, 2, 1] and np.all(s <= q)
