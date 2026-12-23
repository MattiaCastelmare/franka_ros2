"""23/12/2026: grasp_pose_rl._palm_lets (rules_palm_filter): the rules decide on grasps that the palm-side check of the publication accepts;
_rules_held (rules_hold_n): a decision with approved grasps is not given away for a moment of low scores."""
import os
import sys
from types import SimpleNamespace

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'scripts'))
from grasp_pose_rl import RLPoseNode  # noqa: E402

N = np.array([0., -1., 0.])     # the palm sideways, facing -y: a grasp comes from its side when it goes towards +y


def _c(deg, kind='box'):
    """A level grasp that goes `deg` away from straight into the palm."""
    a = np.array([np.sin(np.radians(deg)), np.cos(np.radians(deg)), 0.])
    return dict(kind=kind, deg=deg, R=np.stack([np.cross(a, [0., 0., 1.]), [0., 0., 1.], a], 1))


def _node(inside):
    return SimpleNamespace(rules_palm_inside=np.radians(inside), palm_approach=np.radians(70.), palm_top_deg=20.)


def _left(inside, *cs):
    return [c['deg'] for c in RLPoseNode._palm_lets(_node(inside), list(cs), N)]


def test_without_a_margin_as_the_publication():
    assert _left(0., _c(30), _c(65), _c(85)) == [30, 65]
    assert _left(0., _c(85), _c(110)) == []


def test_margin_first_then_the_whole_cone_then_all():
    assert _left(10., _c(30), _c(65), _c(85)) == [30]
    assert _left(10., _c(65), _c(85)) == [65]
    assert _left(10., _c(85), _c(110)) == [85, 110]


def test_level_across_a_standing_body_stays():
    assert _left(10., _c(30), _c(80, 'body'), _c(80)) == [30, 80]


def test_held_by_what_the_evaluator_said_at_the_decision():
    me = SimpleNamespace(rules_hold_n=2, rules_good=0.3, _approved=None, _rules_set=(5.0, None))
    held = lambda *a: RLPoseNode._rules_held(me, *a)    # noqa: E731
    assert held([0.5, 0.1, 0.4])
    assert held([0.0, 0.1, 0.0])                        # a later frame of the same decision: still held
    me._rules_set = (6.0, None)                         # a new decision, one grasp approved
    assert not held([0.5, 0.1, 0.0]) and not held([0.5, 0.6, 0.7])
    me.rules_hold_n = 0
    me._rules_set = (7.0, None)
    assert not held([0.9, 0.9, 0.9])                    # off


def test_reachable_keeps_only_what_the_arm_solves_there_and_back():
    from franka_experiments.utils import grasp_rules as GR
    solved = []

    def solve(q, p, R):
        solved.append(p[2])
        return None if p[2] < 0. or p[1] < -0.5 else q
    node = SimpleNamespace(GR=GR, _reach=SimpleNamespace(tcp_rotation=lambda q: np.eye(3), solve=solve))
    level = _c(0)['R']
    good, low, no_way_back = (dict(kind='box', p=np.array(p), R=level) for p in ([0., 0., .2], [0., 0., -.1], [0., -.45, .2]))
    assert RLPoseNode._reachable(node, [low, no_way_back, good], np.zeros(9)) == [good]
