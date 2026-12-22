"""grasp_rules.release_sweep with the thumb's side unknown (22/12/2026): nothing as before, or both sides swept."""
import numpy as np
from franka_experiments.utils import grasp_rules as G


def hand(width):
    kp = np.zeros((21, 3))
    kp[1:5] = [[.02 + .02 * i, .03, 0.] for i in range(4)]
    for f in range(4):
        y = width * (0.5 - f / 3.)
        kp[5 + 4 * f:9 + 4 * f] = [[.09 + .02 * i, y, 0.] for i in range(4)]
    return kp


def test_unknown_side_gives_both(monkeypatch):
    n = np.array([0., 0., 1.])
    assert G.release_sweep(hand(.01), n) is None
    monkeypatch.setattr(G, 'SWEEP_BOTH', True)
    both = G.release_sweep(hand(.01), n)
    for s in (1., -1.):
        one = G.release_sweep(hand(.01), n, s)
        assert all((np.abs(both - p).sum(1) < 1e-12).any() for p in one)


def test_known_side_unchanged(monkeypatch):
    n = np.array([0., 0., 1.])
    a = G.release_sweep(hand(.07), n)
    monkeypatch.setattr(G, 'SWEEP_BOTH', True)
    assert np.array_equal(a, G.release_sweep(hand(.07), n))
