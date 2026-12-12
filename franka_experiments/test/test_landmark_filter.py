"""One filter of the MediaPipe landmarks on the merged stream of the workers."""

from types import SimpleNamespace

import numpy as np

from franka_experiments.utils.human_measurement import LandmarkFilter, OneEuroFilter

SHAPE = (480, 640, 3)


def pose(points, visibility=0.9):
    """A stand-in NormalizedLandmarkList from pixel points."""
    return SimpleNamespace(landmark=[
        SimpleNamespace(x=u / SHAPE[1], y=v / SHAPE[0], visibility=visibility) for u, v in points])


BODY = np.array([[300.0, 100.0], [340.0, 200.0], [360.0, 300.0], [320.0, 400.0]])


def pixels(p):
    return np.array([[lm.x * SHAPE[1], lm.y * SHAPE[0]] for lm in p.landmark])


def test_still_noise_is_smoothed():
    rng = np.random.default_rng(0)
    f = LandmarkFilter()
    out = []
    for k in range(200):
        out.append(pixels(f.apply(pose(BODY + rng.normal(0, 1.0, BODY.shape)), SHAPE, k / 30)))
    out = np.array(out[50:])
    assert np.std(out[:, 0, 0]) < 0.7                      # 1 px of input noise


def test_fast_motion_follows_with_little_lag():
    f = LandmarkFilter()
    for k in range(60):                                   # 600 px/s = ~2 object sizes/s
        p = f.apply(pose(BODY + [20.0 * k, 0.0]), SHAPE, k / 30)
    assert abs(pixels(p)[0, 0] - (300.0 + 20.0 * 59)) < 25.0   # within ~1 frame of motion


def test_restarts_after_a_gap_and_on_a_missing_pose():
    f = LandmarkFilter(reset_after_s=0.5)
    f.apply(pose(BODY), SHAPE, 0.0)
    p = f.apply(pose(BODY + 100.0), SHAPE, 1.0)           # gap: no smoothing towards the old pose
    assert np.allclose(pixels(p), BODY + 100.0)
    assert f.apply(None, SHAPE, 1.1) is None
    p = f.apply(pose(BODY), SHAPE, 1.2)
    assert np.allclose(pixels(p), BODY)


def test_visibility_is_low_passed():
    f = LandmarkFilter(visibility_tau_s=0.3)
    f.apply(pose(BODY, 0.9), SHAPE, 0.0)
    p = f.apply(pose(BODY, 0.1), SHAPE, 1 / 30)
    assert 0.8 < p.landmark[0].visibility < 0.9


def test_one_euro_first_value_passes_through():
    f = OneEuroFilter(1.0, 0.0, 1.0)
    assert f.apply([3.0], 0.0)[0] == 3.0
    assert 3.0 < f.apply([4.0], 0.1)[0] < 4.0
