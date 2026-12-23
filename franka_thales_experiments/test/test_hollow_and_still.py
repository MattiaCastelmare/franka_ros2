"""23/12/2026: an object once seen hollow keeps its rim (grasp_rules.follow_opening), and a palm that jumps while the object stays put does not count."""
from types import SimpleNamespace

import numpy as np
from franka_experiments.utils import grasp_rules as GR
from franka_thales_experiments.follow.grasp_cycle import GraspCycleMixin

RNG = np.random.default_rng(0)
C = np.array([.55, -.2, .45])


def cup(sector=2 * np.pi, n=2500, noise=.0008):
    t, h = RNG.uniform(0, sector, n), RNG.uniform(0, .09, n)
    P = np.column_stack((.038 * np.cos(t), .038 * np.sin(t), h))
    return P + C + RNG.normal(0, noise, P.shape)


def test_a_whole_rim_is_an_opening():
    o = GR.find_opening(cup())
    assert o is not None and abs(o[1] - .038) < .003 and np.linalg.norm(o[2][:2] - C[:2]) < .003


def test_half_a_rim_is_followed():
    o, half = GR.find_opening(cup()), cup(np.pi)
    assert GR.find_opening(half) is None
    f = GR.follow_opening(half + [.012, -.006, .004], o)
    assert f is not None and np.linalg.norm(f[2] - (o[2] + [.012, -.006, .004])) < .004


def test_the_followed_rim_gives_rim_grasps():
    o, half = GR.find_opening(cup()), cup(np.pi)
    hand = np.array([C + [.0, .0, -.05]])
    kinds = lambda **k: {c['kind'] for c in GR.candidates(half, hand, np.array([.01]), **k)}
    assert 'rim' not in kinds() and 'rim' in kinds(opening=GR.follow_opening(half, o))


def test_a_full_box_is_not_the_cup():
    o = GR.find_opening(cup())
    box = RNG.uniform([-.03, -.03, 0], [.03, .03, .09], (2500, 3)) + C
    assert GR.find_opening(box) is None and GR.follow_opening(box, o) is None


def test_same_place():
    P = cup()
    assert GR.same_place(P[::3] + RNG.normal(0, .001, P[::3].shape), P, .006)
    assert not GR.same_place(P + [.04, 0, 0], P, .006) and not GR.same_place(None, P, .006) and not GR.same_place(P[:10], P, .006)


def brain(most, jump, moved, n=20):
    b = SimpleNamespace(wait_object_still_m=most, wait_still_s=.6, wait_still_v=.1, wait_drop_m=.05, phase='FOLLOW', palm_raw=C + [jump, 0, 0],
                        recent_objs=[(.03 * i, C + [moved * (i >= n // 2), 0, 0]) for i in range(n)], _wait_palm=C.copy(), _wait_obj=C.copy(),
                        gc=SimpleNamespace(t_commit=1., buf=[1], reset=lambda: None), grasp=1, get_logger=lambda: SimpleNamespace(info=lambda *a: None))
    b.object_stayed = lambda now, since=None: GraspCycleMixin.object_stayed(b, now, since)
    return b


def test_a_palm_jump_alone_does_not_drop_the_grasp():
    assert GraspCycleMixin.hand_moves_no_grasp(brain(0., .065, 0.), .6)          # as before
    assert not GraspCycleMixin.hand_moves_no_grasp(brain(.02, .065, 0.), .6)     # the object stayed
    assert GraspCycleMixin.hand_moves_no_grasp(brain(.02, .065, .06), .6)        # the object went too


def test_an_unseen_object_leaves_it_to_the_palm():
    b = brain(.02, .065, 0.)
    b.recent_objs = []
    assert GraspCycleMixin.hand_moves_no_grasp(b, .6)
