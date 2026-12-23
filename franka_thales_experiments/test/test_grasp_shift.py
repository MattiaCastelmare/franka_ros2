"""grasp_shift: grasps moved along the closing, never a rim one, never nearer to the hand."""
import numpy as np
import torch

from franka_experiments.utils.grasp_shift import Shifter, ShiftNet, features, shift

R = np.array([[0., 1., 0.], [1., 0., 0.], [0., 0., -1.]])


def pick(kind='box', clear=.02):
    return [dict(p=np.zeros(3), R=R, kind=kind, clear=clear, opening=.08)]


def test_moves_along_the_closing():
    out, mv = shift(pick(), lambda P, B: np.array([.008]), lambda p, B, o: .02, lambda p, B, o: True, .008)
    assert np.allclose(out[0]['p'], .008 * R[:, 1]) and np.isclose(mv[0], .008)


def test_rim_stays():
    out, mv = shift(pick('rim'), lambda P, B: 1 / 0, lambda p, B, o: .02, lambda p, B, o: True, .008)
    assert np.allclose(out[0]['p'], 0) and mv[0] == 0


def test_half_or_nothing_near_the_hand():
    out, mv = shift(pick(), lambda P, B: np.array([.008]), lambda p, B, o: .02 if np.linalg.norm(p) < .005 else .003, lambda p, B, o: True, .008)
    assert np.isclose(mv[0], .004)
    out, mv = shift(pick(), lambda P, B: np.array([.008]), lambda p, B, o: .003, lambda p, B, o: True, .008)
    assert mv[0] == 0 and out[0]['clear'] == .02


def test_limit_and_few_points(tmp_path):
    torch.manual_seed(0)
    f = str(tmp_path / 'n.pt')
    torch.save([ShiftNet().state_dict()], f)
    n = Shifter(f, .01)
    cloud = np.random.default_rng(0).uniform(-.01, .01, (300, 3)) + .04 * R[:, 1]
    d = n.middle(cloud, np.zeros((0, 3)), [np.zeros(3)], [R])
    assert np.isclose(abs(d[0]), .01)
    assert n.middle(cloud[:5], np.zeros((0, 3)), [np.zeros(3)], [R])[0] == 0
    assert features(cloud, np.zeros((0, 3)), np.zeros(3), R, np.random.default_rng(0))[0].shape == (256, 4)
