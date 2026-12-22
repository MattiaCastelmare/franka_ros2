"""grasp_rules.edges_last (22/12/2026): the grasps of an object's edge after those of its body, never across a hand-clearance tier."""
import numpy as np
from franka_experiments.utils import grasp_rules as G

BOX = np.random.default_rng(0).uniform([-.06, -.03, -.03], [.06, .03, .0], (4000, 3))


def pose(x, clear, kind='box'):
    return dict(p=np.array([x, 0., -.01]), R=np.eye(3), clear=clear, kind=kind)


def test_edge_after_body_in_the_same_tier():
    edge, body = pose(.055, .05), pose(.02, .03)
    assert G.edges_last([edge, body], BOX, .015) == [body, edge]


def test_no_grasp_near_the_hand_gains_a_place():
    edge, near = pose(.055, .05), pose(0., .001)
    assert G.edges_last([edge, near], BOX, .015) == [edge, near]


def test_order_kept_among_bodies_and_small_objects_not_punished():
    a, b = pose(.03, .03), pose(0., .03)
    assert G.edges_last([a, b], BOX, .015) == [a, b]
    small = BOX * [.1, 1., 1.]                # 12 mm long: its middle is not an edge
    c = pose(0., .03)
    lo, half = G.pad_edge(small, c['p'], c['R'])
    assert lo >= .7 * half
