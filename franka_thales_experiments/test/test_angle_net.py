"""23/12/2026: angle_net: the squarest grasp first, only when the first is doubtful, never nearer to the hand."""
import numpy as np
import torch

from franka_experiments.utils import angle_net as AN


def order(good, kinds=None, clear=None):
    n = len(good)
    return AN.squarest_first(kinds or ['box'] * n, clear or [0.02] * n, good, 0.8, 0.2, 0.008)


def test_a_doubtful_first_gives_way_and_nothing_is_lost():
    assert order([0.4, 0.5, 0.9]) == [2, 0, 1]


def test_sure_first_small_gain_rim_or_nearer_to_the_hand_change_nothing():
    assert order([0.85, 1.0]) == [0, 1]
    assert order([0.6, 0.7]) == [0, 1]
    assert order([0.1, 0.9], kinds=['rim', 'box']) == [0, 1]
    assert order([0.1, 0.9], kinds=['box', 'rim']) == [0, 1]
    assert order([0.1, 0.9], clear=[0.02, 0.005]) == [0, 1]
    assert order([0.1]) == [0]


def test_the_score_does_not_depend_on_the_base_frame(tmp_path):
    torch.manual_seed(0)
    torch.save([AN.AngleNet().state_dict() for _ in range(2)], tmp_path / 'n.pt')
    J, rng = AN.AngleJudge(tmp_path / 'n.pt'), np.random.default_rng(0)
    obs = np.c_[rng.uniform(-0.4, 0.4, (384, 3)), np.r_[np.ones(256), -np.ones(128)]].astype(np.float32)
    c, s = np.cos(0.7), np.sin(0.7)
    Z = np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])
    D, p, cv = np.diag([1.0, -1.0, -1.0]), np.array([0.01, 0.0, 0.01]), np.array([0.5, 0.1, 0.4])
    a = J.good(obs, np.zeros(3), np.eye(3), [p], [D])
    b = J.good(obs, cv, Z, [Z @ p + cv], [Z @ D])
    assert np.allclose(a, b, atol=1e-5) and 0.0 < a[0] < 1.0
