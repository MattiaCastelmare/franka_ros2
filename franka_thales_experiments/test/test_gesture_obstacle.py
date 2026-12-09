"""25/11/2026 (the user: "in gesture the real time distance, never hit anything, 12 cm margin"): follow/gesture.obstacle_limit on the
distances of obstacle_distance (forearm, wrist, gripper): far = the step as it is; within 12 cm = no component towards the obstacle;
within 6 cm = only away from it; no distances (the node off) = the step as it is."""
import numpy as np
import pytest

from franka_thales_experiments.follow.gesture import GestureMixin


class Log:
    def warn(self, *a, **k):
        pass

    info = warn


class Fake(GestureMixin):
    def __init__(self, d=None, n=(1.0, 0.0, 0.0)):
        self.gesture_obstacle_margin, self.gesture_obstacle_stop, self.gesture_safety_on = 0.12, 0.06, True
        self.link_dist = None if d is None else (10.0, [('link_6', d, np.array(n, float))])

    def get_logger(self):
        return Log()


STEP_TOWARDS, STEP_SIDE, STEP_AWAY = np.array([0.01, 0.0, 0.0]), np.array([0.0, 0.01, 0.0]), np.array([-0.01, 0.0, 0.0])


def test_far_obstacle_step_unchanged():
    f = Fake(d=0.30)
    assert np.allclose(f.obstacle_limit(10.0, STEP_TOWARDS + STEP_SIDE), STEP_TOWARDS + STEP_SIDE)


def test_within_margin_no_motion_towards_it():
    f = Fake(d=0.09)
    out = f.obstacle_limit(10.0, STEP_TOWARDS + STEP_SIDE)
    assert out[0] == pytest.approx(0.0) and out[1] == pytest.approx(0.01)
    assert np.allclose(f.obstacle_limit(10.0, STEP_AWAY), STEP_AWAY)


def test_too_close_only_away():
    f = Fake(d=0.04)
    assert np.allclose(f.obstacle_limit(10.0, STEP_TOWARDS), 0.0)
    assert np.allclose(f.obstacle_limit(10.0, STEP_SIDE), 0.0)
    assert np.allclose(f.obstacle_limit(10.0, STEP_AWAY), STEP_AWAY)


def test_no_distances_step_unchanged():
    assert np.allclose(Fake().obstacle_limit(10.0, STEP_TOWARDS), STEP_TOWARDS)
    f = Fake(d=0.04)
    assert np.allclose(f.obstacle_limit(10.5, STEP_TOWARDS), STEP_TOWARDS)   # distances 0.5 s old: stale


def test_message_direction_is_obstacle_to_robot():
    """27/11: obstacle_distance publishes LinkDistance.direction obstacle -> control point (distance_engine: cp - obstacle). An
    obstacle in +x of the gripper within the margin must hold back the +x step and let the -x step through."""
    from types import SimpleNamespace as NS
    f = Fake()
    f.gesture_safety_links = ('tool0',)
    f.now = lambda: 10.0
    P = lambda x, y, z: NS(x=x, y=y, z=z)
    ld = NS(valid=True, robot_link_name='tool0', distance=0.09, direction=P(-1.0, 0.0, 0.0),
            closest_point_robot=P(0.0, 0.0, 0.0), closest_point_human=P(0.2, 0.0, 0.0))
    f.on_link_distances(NS(links=[ld]))
    assert f.obstacle_limit(10.0, STEP_TOWARDS)[0] == pytest.approx(0.0)
    assert np.allclose(f.obstacle_limit(10.0, STEP_AWAY), STEP_AWAY)
