"""grasp_commit.grip_yield (22/12/2026): the closing gripper yields to the side of the finger that is pushed."""
import numpy as np
from franka_thales_experiments.utils.grasp_commit import grip_yield

R, Z = np.eye(3), np.zeros(3)


def run(F, to_palm=None, n=200):
    off = Z
    for _ in range(n):
        off = grip_yield(off, F, R, to_palm, .06, 3., .015, .01)
    return off


def test_yields_along_the_push_and_stops_at_the_limit():
    assert np.allclose(run(np.array([0., 20., 0.])), [0., .015, 0.])
    assert np.allclose(run(np.array([0., -20., 0.])), [0., -.015, 0.])


def test_only_the_closing_axis_and_only_over_the_threshold():
    assert np.allclose(run(np.array([30., 2., 30.])), Z) and np.allclose(run(None), Z)


def test_half_way_towards_the_palm():
    assert np.allclose(run(np.array([0., 20., 0.]), np.array([0., .05, -.05])), [0., .0075, 0.])
    assert np.allclose(run(np.array([0., -20., 0.]), np.array([0., .05, -.05])), [0., -.015, 0.])
