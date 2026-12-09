"""25/11/2026 (the user: "if I say right it must give it to the right; if I hold out the left it must say: that is the left hand"):
with a hand requested, the other one HELD OUT near the robot (its arm extended, more than the asked one's) while the asked one is away
(or unseen for 1.5 s), for 1 s, is reported as the wrong hand; the requested hand stays the active one.
142615 (the D455 images): the asked right hand held out and lost by the tracker for moments, the left one hanging at the side near the
robot: never a warning."""
import numpy as np

from franka_thales_experiments.utils import active_hand_selector as AS
from test_presented_hand import run, selector

OUT, HANGING = 1.0, 0.1   # arm reach: held out / hanging at the side


def with_reach(s, left, right):
    s._reach = lambda pose, side: {AS.LEFT: left, AS.RIGHT: right}[side]
    return s


def test_left_held_out_while_right_asked_is_reported():
    s = with_reach(selector(), OUT, HANGING)
    s.requested = AS.RIGHT
    assert run(s, np.array([0.6, 0, 0]), np.array([1.25, 0, 0]), 0.0, 0.8) == AS.RIGHT
    assert s.wrong_hand == AS.UNKNOWN            # not yet (1 s)
    assert run(s, np.array([0.6, 0, 0]), np.array([1.25, 0, 0]), 0.8, 1.5) == AS.RIGHT   # the asked hand stays active
    assert s.wrong_hand == AS.LEFT


def test_the_right_hand_held_out_is_not_reported():
    s = with_reach(selector(), HANGING, OUT)
    s.requested = AS.RIGHT
    run(s, np.array([1.25, 0, 0]), np.array([0.6, 0, 0]), 0.0, 1.5)
    assert s.wrong_hand == AS.UNKNOWN


def test_asked_hand_lost_for_moments_and_the_other_hanging_near_is_not_reported():
    # 142615: the right hand held out, lost by the tracker, the left hanging at the side 0.7 m from the gripper
    s = with_reach(selector(), HANGING, OUT)
    s.requested = AS.RIGHT
    for k in range(4):
        run(s, np.array([0.7, 0, 0]), np.array([0.5, 0, 0]), 2.0 * k, 2.0 * k + 1.0)
        run(s, np.array([0.7, 0, 0]), None, 2.0 * k + 1.0, 2.0 * k + 2.0)   # the right one unseen 1 s
        assert s.wrong_hand == AS.UNKNOWN


def test_both_hands_close_is_not_reported():
    s = with_reach(selector(), OUT, OUT)
    s.requested = AS.LEFT
    run(s, np.array([0.62, 0, 0]), np.array([0.55, 0, 0]), 0.0, 1.5)   # the asked one only 7 cm farther: no warning
    assert s.wrong_hand == AS.UNKNOWN


def test_no_request_no_report():
    s = with_reach(selector(), HANGING, OUT)
    run(s, np.array([1.25, 0, 0]), np.array([0.6, 0, 0]), 0.0, 1.5)
    assert s.wrong_hand == AS.UNKNOWN


def test_beside_the_robot_left_held_out_nearer_the_gripper_is_reported():
    # 160529 (the user beside the robot): "right hand" asked, the left held out 0.88 m from the gripper, the right hanging 1.24 m;
    # the 2D reach read the hanging right as the longer arm (0.76 vs 0.27)
    s = with_reach(selector(), 0.27, 0.76)
    s.requested = AS.RIGHT
    run(s, np.array([0.88, 0, 0]), np.array([1.24, 0, 0]), 0.0, 1.5)
    assert s.wrong_hand == AS.LEFT


def test_beside_the_robot_asked_hand_held_out_is_not_reported():
    # 160529, then the right held out: right 0.80 m from the gripper, the left hanging 1.42 m (reach 0.58 vs 0.33)
    s = with_reach(selector(), 0.58, 0.33)
    s.requested = AS.RIGHT
    run(s, np.array([1.42, 0, 0]), np.array([0.80, 0, 0]), 0.0, 1.5)
    assert s.wrong_hand == AS.UNKNOWN
