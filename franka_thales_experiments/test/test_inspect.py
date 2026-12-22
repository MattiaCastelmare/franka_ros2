"""27/11/2026 "kuka, inspect there": the pointed spot from the index finger's ray in the depth (hand_tracker.inspect_target) and
the gripper over it (follow/inspect.py)."""
import numpy as np

from franka_thales_experiments.follow.inspect import inspect_goal_point, parse_inspect
from franka_thales_experiments.nodes.hand_tracker import HumanHandTracker as Tracker


def test_parse():
    t, p = parse_inspect('target=0.1,0.6,0.05 tip=0.0,0.4,0.2')
    assert np.allclose(t, [0.1, 0.6, 0.05]) and np.allclose(p, [0.0, 0.4, 0.2])
    assert parse_inspect('target=0.1,0.6') is None


def test_goal_over_the_target_not_under_the_table_not_at_the_finger():
    g = inspect_goal_point([0.1, 0.6, 0.05], [0.1, 0.3, 0.30], 0.12, 0.10, 0.10)
    assert np.allclose(g, [0.1, 0.6, 0.17])                        # 12 cm over it
    g = inspect_goal_point([0.1, 0.6, -0.05], [0.1, 0.3, 0.30], 0.12, 0.10, 0.10)
    assert np.isclose(g[2], 0.10)                                    # never under min_z
    g = inspect_goal_point([0.1, 0.6, 0.05], [0.1, 0.6, 0.20], 0.12, 0.10, 0.10)
    assert np.linalg.norm(g - [0.1, 0.6, 0.20]) >= 0.0999            # pushed out to 10 cm from the fingertip


class Fake:
    INSPECT_REACH_M = Tracker.INSPECT_REACH_M
    inspect_target = Tracker.inspect_target

    def __init__(self):
        # a camera 1.2 m over the table looking straight down (the base z up, the camera z down)
        self.fx = self.fy = 400.0; self.cx, self.cy = 212.0, 120.0
        self.camera_rotation = np.diag([1.0, -1.0, -1.0]); self.camera_translation = np.array([0.0, 0.0, 1.2])
        self.INSPECT_ROBOT_CYL_R = 0.0   # 14/12/2026: this synthetic scene has no robot at the origin (the live filter leaves out its base)

    def get_logger(self):
        class L:
            def warn(self, *a, **k):
                pass
        return L()


def depth(box=None):
    """424x240 depth [mm] of the table (z = 0) with an optional box (x0, x1, y0, y1, height) on it."""
    f = Fake(); D = np.full((240, 424), 1200, np.uint16)
    if box is not None:
        x0, x1, y0, y1, h = box
        vv, uu = np.mgrid[0:240, 0:424]
        x, y = (uu - f.cx) * 1.2 / f.fx, -(vv - f.cy) * 1.2 / f.fy
        D[(x >= x0) & (x <= x1) & (y >= y0) & (y <= y1)] = int(1000 * (1.2 - h))
    return D


def hand(tip, direction):
    H = [np.full(3, np.nan)] * 21
    H[8] = np.asarray(tip, float); H[5] = np.asarray(tip, float) - 0.05 * np.asarray(direction, float)
    return H


def test_points_at_a_box_within_20_cm():
    f = Fake()
    d = np.array([0.0, 1.0, -1.0]) / np.sqrt(2)                      # pointing forward and down at 45 deg
    t, tip, how = f.inspect_target(hand([0.0, 0.0, 0.25], d), depth((-0.04, 0.04, 0.10, 0.20, 0.10)), '16UC1')
    assert 'object' in how and abs(t[2] - 0.10) < 0.02 and 0.10 <= t[1] <= 0.20


def test_flat_table_the_table_under_the_spot():
    f = Fake()
    d = np.array([0.0, 1.0, 0.0])                                    # pointing level: no surface within 20 cm
    t, tip, how = f.inspect_target(hand([0.0, 0.0, 0.25], d), depth(), '16UC1')
    assert 'table' in how and abs(t[2]) < 0.01 and abs(t[1] - 0.20) < 0.01


def test_object_farther_and_off_the_ray():
    # 27/11 lab 174108: the object not at 20 cm, a few cm off the axis: the one nearest the ray, its centre and top
    f = Fake()
    d = np.array([0.0, 1.0, -0.5]); d /= np.linalg.norm(d)          # pointing forward, 27 deg down
    t, tip, how = f.inspect_target(hand([0.0, 0.0, 0.25], d), depth((0.0, 0.06, 0.26, 0.34, 0.08)), '16UC1')
    assert 'nearest the ray' in how and abs(t[0] - 0.03) < 0.02 and abs(t[1] - 0.30) < 0.03 and abs(t[2] - 0.08) < 0.02
