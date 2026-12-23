"""11/12 and 23/12/2026: targets.up_and_over: on the way to the standoff the gripper goes up beside the object, then over it."""
import types

import numpy as np

from franka_thales_experiments.follow.targets import TargetMixin


def arm(lead, v=(0., 0., .25), z=.52, hand=True):
    """A can (12 cm) held out at (0.5, -0.3), its middle 0.40 m high; the tool at height z, 25 cm nearer the robot's axis."""
    h = types.SimpleNamespace(over_object=.08, over_radius=.13, over_lead=lead, phase='FOLLOW', gc_on=False, max_tcp_z=.9,
                              palm_v=np.array(v, float), p_t=np.array([.5, -.05, z]), hand_fresh=lambda now: hand)
    h.obj_box = (0., np.array([.5, -.3, .40]), np.array([.066, .066, .12]))
    return h


def goal(h):
    return TargetMixin.up_and_over(h, np.array([.5, -.3, .50]), np.diag([1., -1., -1.]), .1)[0]


def test_an_object_that_stays_is_passed_over_as_before():
    old, new = goal(arm(0., z=.54)), goal(arm(.6, v=(0., 0., 0.), z=.54))
    np.testing.assert_allclose(old, new)
    np.testing.assert_allclose(old[:2], [.5, -.3], atol=1e-6)             # 8 cm over its top: over it already


def test_an_object_being_lifted_is_waited_for_beside_it_and_higher():
    old, new = goal(arm(0.)), goal(arm(.6))
    away = lambda p: float(np.linalg.norm(p[:2] - [.5, -.3]))
    assert away(new) > .15 and away(new) > away(old) + .10 and new[2] > old[2] + .03   # as high as the arm gets there
    np.testing.assert_allclose(goal(arm(.6, z=.72))[:2], [.5, -.3], atol=1e-6)   # high enough for where it will be: over it


def test_going_down_or_a_hand_not_seen_changes_nothing():
    np.testing.assert_allclose(goal(arm(.6, v=(0., 0., -.3))), goal(arm(0.)))
    np.testing.assert_allclose(goal(arm(.6, hand=False)), goal(arm(0.)))
    assert np.linalg.norm(goal(arm(.6, v=(0., 2., 0.)))[:2] - [.5, -.3]) < .6 * .4 + .17   # a jump of the tracked palm is limited
