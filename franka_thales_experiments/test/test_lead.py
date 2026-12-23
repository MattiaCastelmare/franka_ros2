"""23/12/2026 rules_lead_s: the published grasp leads; one from outside the rules' list gets a place of its own in it."""
import os
import sys
from types import SimpleNamespace

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'scripts'))
import grasp_pose_rl as G  # noqa: E402


def node():
    P, R = np.arange(6.).reshape(2, 3), np.stack([np.eye(3)] * 2)
    n = SimpleNamespace(_rules_set=(5., np.zeros(3), P, R), _rules_sh=np.array([.01, 0., 0.]), rules_lead_s=.5, _lead=None, _rules_told=None,
                        _pub_poses=(np.array([[0., 0, 0], [9., 9, 9]]), np.stack([np.eye(3), np.diag([1., -1, -1])])),
                        get_logger=lambda: SimpleNamespace(info=lambda *a: None))
    return n


def test_a_rule_leads():
    n = node()
    G.RLPoseNode._lead_goes_on(n, 'rule 1', 1, 7.)
    assert n._lead == (5., 1, 7.) and len(n._rules_set[2]) == 2


def test_an_outsider_gets_its_own_place():
    n = node()
    G.RLPoseNode._lead_goes_on(n, 'cem recentre', 1, 7.)
    assert n._lead == (5., 2, 7.) and np.allclose(n._rules_set[2][2], [8.99, 9, 9]) and np.allclose(n._rules_set[3][2], np.diag([1., -1, -1]))
    assert n._rules_set[0] == 5. and n._rules_told is n._rules_set


def test_every_stage_has_a_name():
    src = open(G.HG.__file__).read()
    assert all(f'mark({i})' in src for i in range(1, len(G.HG.REFUSED_BY))) and f'mark({len(G.HG.REFUSED_BY)})' not in src


def test_the_evaluator_moves_the_good_rules_first():
    judged = np.array([0., .1, .4, .35, .9])          # the last one is not a rule
    ids, q = __import__('franka_experiments.utils.grasp_rules', fromlist=['x']).good_first([0, 1, 2, 3, 4], judged, judged, 4, .3)
    assert ids == [2, 3, 0, 1, 4] and (np.diff(q) < 0).all()
    ids, _ = __import__('franka_experiments.utils.grasp_rules', fromlist=['x']).good_first([0, 1], judged, judged, 4, .3)
    assert ids == [0, 1]


def test_a_good_grasp_of_any_origin_comes_before_a_bad_rule():
    GR = __import__('franka_experiments.utils.grasp_rules', fromlist=['x'])
    judged = np.array([0., .1, .4, .05, .9, .2])      # the last two are not rules
    ids, q = GR.good_first([0, 1, 2, 3, 4, 5], judged, judged, 4, .3, True)
    assert ids == [2, 4, 0, 1, 3, 5] and (np.diff(q) < 0).all()
    assert GR.good_first([0, 1, 2, 3, 4, 5], judged, judged, 4, .3)[0] == [2, 0, 1, 3, 4, 5]


def test_a_bad_published_grasp_gives_way_then_a_new_decision():
    n = SimpleNamespace(_rules_set=(5., 0, 0, 0), rules_good=.3, rules_bad_s=.3, rules_redo_bad=True, _bad_since=None, _redo_for=None)
    judge, way = (lambda o, t: G.RLPoseNode._judge_published(n, o, t)), (lambda q, t: G.RLPoseNode._gives_way(n, [0, 1], q, t))
    judge(.1, 6.0)
    assert not way([.1, .9], 6.1)                     # not bad for long enough
    judge(.1, 6.2), judge(.2, 6.4)
    assert way([.1, .9], 6.4) and n._redo_for is None  # a good one in the list: no new decision
    assert not way([.1, .2], 6.4) and n._redo_for == 5.
    judge(.5, 6.5)
    assert n._bad_since is None and not way([.1, .9], 6.9)
    judge(.1, 7.0), judge(.1, 7.9)                     # nothing published in between: counted from the start
    assert not way([.1, .9], 7.95)
    n._rules_set = (7.6, 0, 0, 0)
    judge(.1, 8.0), judge(.1, 8.35)
    n._redo_for = None
    assert not way([.1, .2], 8.35) and n._redo_for is None   # decided 0.75 s ago
