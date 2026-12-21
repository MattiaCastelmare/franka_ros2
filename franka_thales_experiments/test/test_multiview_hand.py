"""D455 depth outliers in side offers, with and without independent D405 support."""
import os
import sys
from types import SimpleNamespace

import numpy as np
import pytest

from franka_experiments.utils import grasp_rules as rules


def scene(i=8):
    kp = np.zeros((21, 3))
    kp[0, 0] = -.08
    fingers = kp[5:].reshape(4, 4, 3)
    fingers[:, :, 0] = [0., .040, .070, .090]
    fingers[:, :, 1] = np.array([-.030, -.010, .010, .030])[:, None]
    camera = kp[i] + [0., 0., 1.]
    wrist = kp[i] + [.35, 0., .08]
    grid = np.mgrid[-.003:.004:.002, -.003:.004:.002].reshape(2, -1).T
    skin = kp[i] + np.column_stack((grid, np.zeros(len(grid))))
    kp[i, 2] += .09
    obj = skin + [0., 0., .09]
    return kp, np.zeros(3), camera, wrist, obj, skin


@pytest.mark.parametrize('joint', [8, 9, 15, 17])
def test_multiview_repairs_only_the_occluded_landmark(joint):
    kp, *views = scene(joint)
    expected = kp.copy()
    expected[joint, 2] = 0.
    fixed = rules.multiview_hand(kp, *views)
    assert np.allclose(fixed, expected)
    assert kp[joint, 2] == .09


def test_multiview_preserves_real_obstacles_and_uncertain_depth():
    kp, palm, camera, wrist, obj, skin = scene()
    for points, surface in ((obj[:3], skin), (obj + .1, skin), (obj, skin[:3]),
                            (obj, skin + [.04, 0., 0.]), (obj, np.vstack((skin, obj))),
                            (obj, np.vstack((skin, skin + [0., 0., .05])))):
        assert rules.multiview_hand(kp, palm, camera, wrist, points, surface) is kp
    assert rules.multiview_hand(kp, palm, camera, camera, obj, skin) is kp
    kp[7, 2] = .09   # correcting 8 alone would still leave an impossible chain
    assert rules.multiview_hand(kp, palm, camera, wrist, obj, skin) is kp
    kp[7, 2] = np.nan
    assert rules.multiview_hand(kp, palm, camera, wrist, obj, skin) is kp


def test_multiview_keeps_a_plausible_hand():
    kp, palm, camera, wrist, obj, skin = scene()
    kp[5:8, 2] = [.02, .06, .08]
    assert rules.multiview_hand(kp, palm, camera, wrist, obj, skin) is kp


def test_multiview_node_expires_on_stale_or_replaced_frames():
    sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'scripts'))
    from grasp_pose_base import hand_frame_at
    from grasp_pose_rl import RLPoseNode

    kp, palm, camera, wrist, obj, skin = scene()
    transform = np.eye(4)
    transform[:3, 3] = camera
    transform[:3, :3] = np.diag([-1., 1., -1.])
    depth = np.full((7, 7), 910, np.uint16)
    msg = SimpleNamespace(encoding='16UC1', width=7, height=7, data=depth.tobytes())
    info = SimpleNamespace(k=[500., 0., 3., 0., 500., 3., 0., 0., 1.])
    node = SimpleNamespace(_raw21=(1., kp), _hand_frame=skin, _hand_mask_t=1., rules_min_skin=10,
                           _d455=[(1., msg)], _d455_info=info, _pose=(np.eye(3), wrist),
                           _d455_transform=lambda _: transform,
                           palms=[(1., palm)], normals=[(1., np.array([0., 1., 0.]))], rules_skel_palm=.05,
                           GR=rules, get_logger=lambda: SimpleNamespace(info=lambda *a, **k: None))
    check = RLPoseNode._match_hand_depth
    check(node, 1., obj)
    assert np.isclose(hand_frame_at(node, 1.)[1][8, 2], 0.)
    assert hand_frame_at(node, 1.06) is node._raw21
    node._raw21 = (1., kp.copy())
    assert hand_frame_at(node, 1.) is node._raw21
    for attr, value in [('_hand_mask_t', 1.06), ('_d455', [(.94, None)]), ('palms', [(.94, palm)]),
                        ('normals', [(1., np.array([0., 0., 1.]))]), ('_raw21', (.94, kp))]:
        original = getattr(node, attr)
        setattr(node, attr, value)
        check(node, 1., obj)
        assert hand_frame_at(node, 1.) is node._raw21
        setattr(node, attr, original)
    for z in (0, 780):
        depth[1:4, 1:6] = z
        msg.data = depth.tobytes()
        check(node, 1., obj)
        assert hand_frame_at(node, 1.) is node._raw21
