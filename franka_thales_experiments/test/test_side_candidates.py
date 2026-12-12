"""11/12/2026: side_v2 of the RL grasp node: flat grasps from the robot's side on a tall object held on an upturned palm."""
import os
import sys
from types import SimpleNamespace

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'scripts'))
from franka_experiments.utils import rl_grasp as RL  # noqa: E402


def side(obs, cv, A, palm_z, az='-30,-15,0,15,30', h=0.06):
    import grasp_pose_rl as G
    me = SimpleNamespace(side_az=[float(v) for v in az.split(',')], side_min_h=h)
    return G.RLPoseNode._side_candidates(me, obs, cv, A, palm_z)


def can(x=0.65, y=-0.20, z0=0.50, r=0.033, h=0.12, n=4000, seed=0):
    g = np.random.default_rng(seed)
    a, zz = g.uniform(0, 2 * np.pi, n), g.uniform(z0, z0 + h, n)
    pts = np.c_[x + r * np.cos(a), y + r * np.sin(a), zz]
    obs, cv, A = RL.observation(pts, np.zeros((0, 3)), g)
    return obs, cv, A


def test_flat_from_the_robot_side_under_the_top():
    obs, cv, A = can()
    acts = side(obs, cv, A, 0.50)
    assert len(acts) == 20                                   # 5 azimuths x 2 tilts x 2 heights
    P, R = RL.grasp_poses(acts, cv, A)
    ap = R[:, :, 2]
    assert np.all(np.abs(ap[:, 2]) < np.sin(np.radians(11)))   # flat (0 / 10 deg down): the palm rule lets them through
    assert np.all(RL.palm_approach_ok_batch(R))
    assert np.all(ap @ A[:, 0] > np.cos(np.radians(33)))      # away from the robot, within the azimuths
    assert np.all(np.abs(R[:, :, 1] @ RL.Z) < 1e-6)           # closing axis horizontal
    assert np.all((P[:, 2] > 0.50 + 0.07) & (P[:, 2] < 0.62)) # 2.5-4 cm under the top (0.62), well over the palm
    mid = np.array([0.65, -0.20])
    yc = R[:, :2, 1]
    off = np.einsum('ni,ni->n', P[:, :2] - mid, yc)
    assert np.all(np.abs(off) < 0.012)                        # the object's middle between the pads (visible-points estimate)


def test_short_or_wide_objects_get_none():
    obs, cv, A = can(h=0.04)
    assert len(side(obs, cv, A, 0.50)) == 0                   # not taller than 6 cm over the palm
    obs, cv, A = can(r=0.05)
    assert len(side(obs, cv, A, 0.50)) == 0                   # 10 cm across: wider than the open gripper
