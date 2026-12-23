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
