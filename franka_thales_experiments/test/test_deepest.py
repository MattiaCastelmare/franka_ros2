"""22/12/2026: a shallow grasp gives way to its deeper twin where the hand leaves room (grasp_rules.deepest)."""
import numpy as np
from franka_experiments.utils import grasp_rules as GR

DOWN = np.diag([1.0, -1.0, -1.0])


def grasp(depth, clear, x=0.0, R=DOWN, kind='box'):
    return dict(p=np.array([x, 0.0, 0.1 - depth]), R=R, depth=depth, clear=clear, kind=kind)


def depths(C, **k):
    return [c['depth'] for c in GR.deepest(C, k.get('depth', 0.022), k.get('clear', 0.006))]


def test_the_twin_goes_first_and_nothing_is_lost():
    assert depths([grasp(0.014, 0.012), grasp(0.022, 0.007), grasp(0.032, 0.007)]) == [0.022, 0.014, 0.032]


def test_not_towards_the_hand_nor_for_another_place_or_approach():
    assert depths([grasp(0.014, 0.012), grasp(0.022, 0.004)]) == [0.014, 0.022]
    assert depths([grasp(0.014, 0.012), grasp(0.022, 0.012, x=0.015)]) == [0.014, 0.022]
    Q = DOWN @ np.array([[0.0, -1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, 1.0]])
    assert depths([grasp(0.014, 0.012), grasp(0.022, 0.012, R=Q)]) == [0.014, 0.022]


def test_a_thin_object_takes_the_deepest_there_is():
    assert depths([grasp(0.010, 0.012), grasp(0.014, 0.012)]) == [0.014, 0.010]
    assert depths([grasp(0.010, 0.012, kind='rim'), grasp(0.014, 0.012, kind='rim')]) == [0.010, 0.014]


def test_an_empty_list():
    assert GR.deepest([], 0.022, 0.006) == []
