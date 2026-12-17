"""25/11/2026 (the user: "in gesture the real time distance, never hit anything, 12 cm margin"): follow/gesture.obstacle_limit on the
distances of obstacle_distance (forearm, wrist, gripper): far = the step as it is; within 12 cm = no component towards the obstacle;
within 6 cm = only away from it; no distances = hold when safety is on."""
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
        self.link_dist = None if d is None else (10.0, [('fr3_link6', d, np.array(n, float))])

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


def test_no_distances_hold_target_when_safety_is_on():
    assert np.allclose(Fake().obstacle_limit(10.0, STEP_TOWARDS), 0.0)
    f = Fake(d=0.04)
    assert np.allclose(f.obstacle_limit(10.5, STEP_TOWARDS), 0.0)   # distances 0.5 s old: stale


def test_message_direction_is_obstacle_to_robot():
    """27/11: obstacle_distance publishes LinkDistance.direction obstacle -> control point (distance_engine: cp - obstacle). An
    obstacle in +x of the gripper within the margin must hold back the +x step and let the -x step through."""
    from types import SimpleNamespace as NS
    f = Fake()
    f.gesture_safety_links = ('fr3_hand',)
    f.now = lambda: 10.0
    P = lambda x, y, z: NS(x=x, y=y, z=z)
    ld = NS(valid=True, robot_link_name='fr3_hand', distance=0.09, direction=P(-1.0, 0.0, 0.0),
            closest_point_robot=P(0.0, 0.0, 0.0), closest_point_human=P(0.2, 0.0, 0.0))
    f.on_link_distances(NS(links=[ld]))
    assert f.obstacle_limit(10.0, STEP_TOWARDS)[0] == pytest.approx(0.0)
    assert np.allclose(f.obstacle_limit(10.0, STEP_AWAY), STEP_AWAY)


def test_gesture_links_have_published_control_points():
    from pathlib import Path
    import yaml
    config = Path(__file__).parents[1] / 'config'
    robot = yaml.safe_load((config / 'fr3_complete.yaml').read_text())['robot']
    published = {s['link'] for s in robot['segments'] if s['control_points']} & set(robot['segment_links'])
    for node in ('voice_commands', 'handover_manager'):
        params = yaml.safe_load((config / 'params' / (node + '.yaml')).read_text())
        monitored = set(params['gesture_safety_links'].split(','))
        assert monitored == {'fr3_link4', 'fr3_link6', 'fr3_link7', 'fr3_hand'}
        assert monitored <= published
