"""11/12/2026: rl_grasp.grasp_tiers, the user's rule: a can STANDING on the palm -> from the side first; LYING -> A1 first."""
import numpy as np
from franka_experiments.utils import rl_grasp as RL


def _cyl(axis, h=0.12, r=0.033, n=600, base=(0.55, -0.2, 0.40)):
    rng = np.random.default_rng(0)
    t, z = rng.uniform(0, 2 * np.pi, n), rng.uniform(0, h, n)
    P = np.c_[r * np.cos(t), r * np.sin(t), z]
    if axis == 'x':   # lying along x, resting on the palm
        P = np.c_[P[:, 2] - h / 2, P[:, 1], P[:, 0] + r]
    return P + np.array(base)


def _R(ap, y):
    ap, y = np.asarray(ap, float), np.asarray(y, float)
    ap /= np.linalg.norm(ap)
    y = y - (y @ ap) * ap
    y /= np.linalg.norm(y)
    return np.column_stack([np.cross(y, ap), y, ap])


TOP_A1_LYING = _R([0, 0, -1], [0, 1, 0])      # from above, closing across the lying can (its minor horizontal axis is y)
TOP_A2_LYING = _R([0, 0, -1], [1, 0, 0])
SIDE = _R([1, 0, 0], [0, 1, 0])                # horizontal, from the robot's side
OBLIQUE = _R([1, 0, -1], [0, 1, 0])


def test_standing_can_side_first():
    tiers, standing, _ = RL.grasp_tiers(_cyl('z'), 0.40, np.stack([SIDE, TOP_A1_LYING, OBLIQUE]), True)
    assert standing
    assert list(tiers) == [0, 1, 2]


def test_lying_can_a1_first():
    tiers, standing, _ = RL.grasp_tiers(_cyl('x'), 0.40, np.stack([TOP_A1_LYING, TOP_A2_LYING, SIDE, OBLIQUE]), True)
    assert not standing
    assert list(tiers) == [0, 1, 1, 2]
