"""11/12/2026: side_v2 of the RL grasp node: flat grasps from the robot's side on a tall object held on an upturned palm."""
import os
import sys
from types import SimpleNamespace

import numpy as np
import pytest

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


def test_retry_only_after_all_candidates_were_rejected():
    from grasp_pose_rl import RLPoseNode
    node = SimpleNamespace(rules_retry=0.5)
    assert not RLPoseNode._rules_unpublished(node, 3.49, 3.)
    assert RLPoseNode._rules_unpublished(node, 3.5, 3.)
    node.last_published_frame = 2.98  # an earlier decision
    assert RLPoseNode._rules_unpublished(node, 3.5, 3.)
    node.last_published_frame = 3.
    assert not RLPoseNode._rules_unpublished(node, 10., 3.)
    node.rules_retry = 0.
    assert not RLPoseNode._rules_unpublished(node, 10., 5.)


def test_palm_side_filter_keeps_vertical_exception_only_when_palm_is_not_down():
    from grasp_pose_base import palm_side_ok
    angles = np.radians([0., 60., 75., 90.])
    axes = np.column_stack([np.sin(angles), np.zeros(4), -np.cos(angles)])
    limit = np.radians(70.)
    assert palm_side_ok(axes, RL.Z, limit, 20.).tolist() == [True, True, False, False]
    assert not palm_side_ok(axes, -RL.Z, limit, 20.).any()
    assert palm_side_ok(axes, np.array([-1., 0., 0.]), limit, 20.).all()


def test_cross_view_requires_fresh_bones_and_matching_depth():
    from grasp_pose_rl import RLPoseNode
    kp = np.zeros((21, 3))
    kp[:, 0] = np.arange(21) * 0.006
    node = SimpleNamespace(_raw21=(1., kp), rules_min_skin=10, rules_skin=0.012, rules_skel_palm=0.05)
    def check(node, t, skin):
        return RLPoseNode._cross_view_skeleton(node, t, skin, np.zeros(3))

    assert check(node, 1.05, kp) is not None
    assert RLPoseNode._cross_view_skeleton(node, 1.05, kp, np.ones(3)) is None
    assert check(node, 1.2, kp) is None
    assert check(node, 1.05, kp[:5]) is None
    assert check(node, 1.05, kp + 0.1) is None
    kp[7:] = np.nan
    assert check(node, 1.05, kp) is None


def test_closing_sweep_rejects_wrist_and_between_fingers_contacts():
    from grasp_pose_base import closing_clear
    points = np.ones((21, 3))
    tips = np.zeros((2, 3))
    tips[1, 0] = 0.2
    axes = np.stack([np.eye(3)] * 2)
    points[0] = [0., 0.05, 0.04]  # 29.5 mm from a finger, inside a 33 mm wrist
    assert closing_clear(tips, axes, (1., points), 1.1, 0.033, 0.01).tolist() == [False, True]
    points[0] = 1.
    points[5] = [0., 0., 0.]  # pass through the open fingers, collide during closure
    assert closing_clear(tips, axes, (1., points), 1.1, 0.033, 0.01).tolist() == [False, True]
    assert not closing_clear(tips, axes, (1., points), 1.2, 0.033, 0.01).any()
    points[0] = np.nan
    assert not closing_clear(tips, axes, (1., points), 1.1, 0.033, 0.01).any()


def test_moved_pose_rechecks_the_new_hand_frame_in_tcp_axes():
    from grasp_pose_base import GraspPoseNode
    kp = np.ones((21, 3))
    kp[5] = [0., 0.04, -0.01]
    node = SimpleNamespace(_raw21=(1., kp), closing_wrist_radius=0.033, d455_gap=0.01)
    q = SimpleNamespace(x=0., y=0., z=0., w=1.)
    check = GraspPoseNode._shift_clear
    assert check(node, np.array([0.1, 0., 0.]), q, 1.05)
    assert not check(node, np.zeros(3), q, 1.05)
    assert not check(node, np.array([0.1, 0., 0.]), q, 1.2)
    node.closing_wrist_radius = 0.
    assert check(node, np.zeros(3), q, 1.2)


@pytest.mark.parametrize('on, off_mm, found', [(True, 0., True), (False, 0., False), (True, 100., False)])
def test_the_d455_bones_stand_in_for_an_upturned_hand_the_d405_does_not_see(on, off_mm, found):
    """rules_cross_any: whatever way the palm faces, but only bones that lie on the hand seen by the D405."""
    from grasp_pose_rl import RLPoseNode
    palm = np.array([0.6, 0., 0.5])
    kp = np.zeros((21, 3))
    kp[:, 0] = np.arange(21) * 0.006
    kp += palm
    node = SimpleNamespace(
        _raw21=(1., kp), rules_min_skin=10, rules_skin=0.012, rules_skel_palm=0.05, _hand_frame=kp + [0., 0., off_mm / 1000.],
        _skeleton_now=None, rules_cross_view=False, rules_cross_any=on, _rules_seen_t=1., rules_gap=2.,
        _rules_set=(1., palm, palm[None], np.eye(3)[None]), rules_redo=0.05,
        _frame_palm=lambda: (1.05, palm, np.array([0., 0., 1.])),
        _rules_unpublished=lambda *a: False, _rules_track=lambda *a: np.zeros(3),
        get_logger=lambda: SimpleNamespace(info=lambda *a, **k: None))
    node._cross_view_skeleton = lambda t, skin, p: RLPoseNode._cross_view_skeleton(node, t, skin, p)
    RLPoseNode._rules_actions(node, kp, kp, palm, np.eye(3))
    assert (node._skeleton_now is not None) == found


def test_cached_rule_keeps_matching_bones_for_final_checks():
    from grasp_pose_rl import RLPoseNode
    kp = np.zeros((21, 3))
    kp[:, 0] = np.arange(21) * 0.006
    palm = np.array([0.6, 0., 0.5])
    kp += palm
    node = SimpleNamespace(
        _raw21=(1., kp), rules_min_skin=10, rules_skin=0.012, rules_skel_palm=0.05, _hand_frame=kp,
        _skeleton_now=None, rules_cross_view=True, _rules_seen_t=1., rules_gap=2.,
        _rules_set=(1., palm, palm[None], np.eye(3)[None]), rules_redo=0.05,
        _frame_palm=lambda: (1.05, palm, np.array([0., 1., 0.])),
        _rules_unpublished=lambda *a: False, _rules_track=lambda *a: np.zeros(3),
        get_logger=lambda: SimpleNamespace(info=lambda *a, **k: None))
    node._cross_view_skeleton = lambda t, skin, p: RLPoseNode._cross_view_skeleton(node, t, skin, p)
    RLPoseNode._rules_actions(node, kp, kp, palm, np.eye(3))
    assert node._skeleton_now is not None
    node._skeleton_now = None
    node._raw21 = (0., kp)
    RLPoseNode._rules_actions(node, kp, kp, palm, np.eye(3))
    assert node._skeleton_now is None


def test_off_palm_recovery_waits_for_matching_depth_and_resets():
    from grasp_pose_rl import RLPoseNode
    palm = np.array([0.6, 0., 0.5])
    kp = np.tile(palm, (21, 1))
    kp[:, 0] += np.arange(21) * 0.006
    bad = (kp[:10] + 0.2, kp[1:11] + 0.2)
    node = SimpleNamespace(
        rules_min_skin=10, rules_skin=0.012, rules_skel_palm=0.05, rules_cross_view=True,
        rules_cross_delay=1., rules_gap=2., rules_redo=0.05,
        _rules_set=(1., palm, palm[None], np.eye(3)[None]), _rules_seen_t=1.,
        _rules_unpublished=lambda *a: False, _rules_track=lambda *a: np.zeros(3),
        get_logger=lambda: SimpleNamespace(info=lambda *a, **k: None))
    node._cross_view_skeleton = lambda t, skin, p: RLPoseNode._cross_view_skeleton(node, t, skin, p)

    def frame(t, skel=bad, skin=kp):
        node._skeleton_now, node._raw21, node._hand_frame = skel, (t, kp), skin
        node._frame_palm = lambda: (t, palm, np.array([0., 0., 1.]))
        RLPoseNode._rules_actions(node, kp, kp, palm, np.eye(3))
        return node._skeleton_now

    assert frame(1.) is bad
    assert frame(1.95) is bad
    assert frame(2., skin=kp + 1.) is bad
    recovered = frame(2.05)
    assert recovered is not bad and recovered is not None
    assert frame(2.1, skel=recovered) is recovered
    assert frame(2.2) is bad
    assert frame(3.2) is not bad
    node._rules_set = (6., palm, palm[None], np.eye(3)[None])
    node._rules_views = []
    node._rules_why = lambda *a: None
    assert frame(6.) is bad


def test_palm_between_landmarks_blocks_the_closing_volume():
    from grasp_pose_base import closing_clear
    points = np.zeros((21, 3))
    points[:, 2] = 0.055
    points[0, 2] = -0.06
    assert not closing_clear(np.zeros((1, 3)), np.eye(3)[None], (1., points), 1., 0.033, 0.01)[0]
    points[0, 2] = 0.055
    assert closing_clear(np.zeros((1, 3)), np.eye(3)[None], (1., points), 1., 0.033, 0.01)[0]


def test_keep_only_the_rule_actually_published_after_collision_checks(monkeypatch):
    import grasp_pose_rl as G
    node = SimpleNamespace(deepen_m=0., normals=[], clearance=0.01, finger_clearance=0.01,
                           extra_gap=0., pub_extent=None, _published_rule=None)
    monkeypatch.setattr(G.HG, 'stamp', lambda msg: 12.)
    candidates = {'rule': np.array([[10., 2.], [10., 7.]])}
    for selected in (1, None):
        monkeypatch.setattr(G.HG.GraspPoseNode, 'publish', lambda *args: selected)
        G.RLPoseNode.publish(node, None, None, candidates)
        assert node._published_rule == (10., 7)


def test_locked_heading_checks_actual_orientation_and_preserves_prior_vetoes():
    from grasp_pose_rl import RLPoseNode
    node = SimpleNamespace(_frame_palm=lambda: (1., None, np.array([0., 0., 1.])),
                           rules_release_margin=0., rules_palm_release_margin=0., tcp_at_depth=1., _cam_locked={0},
                           _reach=SimpleNamespace(solve=lambda q, p, R: q if R[1, 1] > 0. else None))
    tips = np.zeros((3, 3))
    axes = np.stack([np.eye(3)] * 3)
    free = np.array([True, True, False])
    check = RLPoseNode._check_rule_poses
    check(node, free, tips, axes, np.ones(3), (1., np.zeros(7)))
    assert free.tolist() == [True, True, False]
    axes[0, :, 1:] *= -1.
    check(node, free, tips, axes, np.ones(3), (1., np.zeros(7)))
    assert free.tolist() == [False, True, False]
    free[0] = True
    check(node, free, tips, axes, np.ones(3), None)
    assert free.tolist() == [False, True, False]
    node.rules_release_margin = .01
    node._frame_palm = lambda: (1., None, np.array([0., 1., 0.]))
    node._raw21 = (0., np.zeros((21, 3)))
    check(node, free, tips, axes, np.ones(3), None)
    assert not free.any()


def test_track_prior_uses_depth_to_disambiguate_palm_jitter():
    from grasp_pose_rl import RLPoseNode
    x, y = np.meshgrid(np.arange(20) * .002, np.arange(20) * .002)
    cloud = np.c_[x.ravel(), y.ravel(), np.full(x.size, .5)]
    origin, drift = np.zeros(3), np.array([.01, 0., 0.])
    node = SimpleNamespace(rules_track=True, rules_track_max=.03, _rules_ref=(cloud, origin),
                           rules_track_prior=True, _obj_frame=cloud, _obj_frame_t=1.)
    def track(view, last=.95):
        node._obj_frame = view
        node._rules_shift = (last, origin, origin)
        return RLPoseNode._rules_track(node, 1., drift, (last, origin))

    np.testing.assert_allclose(track(cloud), origin, atol=1e-10)
    np.testing.assert_allclose(track(cloud + drift), drift, atol=1e-10)
    np.testing.assert_allclose(track(cloud, last=.6), drift, atol=1e-10)
    node.rules_track_prior = False
    np.testing.assert_allclose(track(cloud), drift, atol=1e-10)


def test_ru_policy_waits_for_side_offer_with_matching_hand_and_live_checks():
    from grasp_pose_rl import RLPoseNode
    p = np.array([.50, .1, .4])
    a = p[None]
    n = np.array([1., 0., 0.])
    node = SimpleNamespace(rules_side_policy_delay=.4, rules_live_guard=True, rules_release_margin=.012,
                           _frame_palm=lambda: (1., p, n), _rules_set=None, _rules_side_since=.2,
                           _skeleton_now=(a, a + .01), _hand_frame=np.repeat(a, 10, axis=0),
                           rules_skel_palm=.05, rules_min_skin=10, rules_skin=.012)
    assert RLPoseNode._side_policy_ready(node)
    for name, value in (('rules_side_policy_delay', -1.), ('_rules_side_since', .9), ('_rules_set', (1.,)),
                        ('_skeleton_now', None), ('_hand_frame', None), ('_hand_frame', a + 1.),
                        ('rules_live_guard', False), ('rules_release_margin', 0.)):
        old = getattr(node, name)
        setattr(node, name, value)
        assert not RLPoseNode._side_policy_ready(node)
        setattr(node, name, old)
    n[:] = [0., 0., 1.]
    assert not RLPoseNode._side_policy_ready(node)


def test_path_rechecks_current_clouds_and_preserves_camera_lock_and_vetoes():
    from grasp_pose_rl import RLPoseNode
    from franka_experiments.utils import grasp_rules
    node = SimpleNamespace(_frame_palm=lambda: (1., None, np.array([0., 0., 1.])),
                           rules_palm_release_margin=0., rules_path_margin=.002, rules_min_skin=1,
                           tcp_at_depth=1., _cam_locked=set(), _reach=SimpleNamespace(solve=lambda *args: np.zeros(7)),
                           _hand_frame=np.ones((1, 3)), GR=grasp_rules)
    axes = np.stack([np.diag([1., -1., -1.])[:, [2, 1, 0]]] * 2)
    for t, obj, expected in ((.9, np.zeros((1, 3)), False), (1., None, False),
                             (1., np.array([[0., .039, 0.]]), False),
                             (1., np.array([[0., 0., 0.], [-.059, -.002, .165]]), True)):
        node._obj_frame, node._obj_frame_t = obj, t
        free = np.array([True, False])
        RLPoseNode._check_rule_poses(node, free, np.zeros((2, 3)), axes, np.ones(2), (1., np.zeros(7)))
        assert free.tolist() == [expected, False]
    assert node._cam_locked == {0}
    node._hand_frame = None
    RLPoseNode._check_rule_poses(node, free, np.zeros((2, 3)), axes, np.ones(2), (1., np.zeros(7)))
    assert not free.any()


def test_lift_rechecks_the_current_hand_and_vetoes_unknown_skin():
    from grasp_pose_rl import RLPoseNode
    from franka_experiments.utils import grasp_rules
    node = SimpleNamespace(_frame_palm=lambda: (1., None, np.array([0., 0., 1.])),
                           rules_palm_release_margin=0., rules_lift_margin=.003, rules_min_skin=1,
                           tcp_at_depth=1., _cam_locked=set(), _reach=SimpleNamespace(solve=lambda *args: np.zeros(7)),
                           GR=grasp_rules)
    axes = np.diag([1., -1., -1.])[:, [2, 1, 0]][None]
    for skin, expected in ((None, False), (np.zeros((1, 3)), False), (np.array([[-.06, .002, .054]]), True)):
        node._hand_frame = skin
        free = np.ones(1, bool)
        RLPoseNode._check_rule_poses(node, free, np.zeros((1, 3)), axes, np.ones(1), (1., np.zeros(7)))
        assert bool(free[0]) == expected
    assert node._cam_locked == {0}


@pytest.mark.parametrize("normal", [[0., 0., 1.], [1., 0., 0.]])
def test_release_vetoes_a_blocked_pose_and_locks_the_safe_camera_side(normal):
    from grasp_pose_rl import RLPoseNode
    rotation = np.array([[0., 0., -1.], [0., 1., 0.], [1., 0., 0.]])
    node = SimpleNamespace(_frame_palm=lambda: (1., None, np.array(normal)),
                           _raw21=(1., np.zeros((21, 3))), rules_palm_release_margin=.006 * normal[2],
                           rules_release_margin=.006 * normal[0],
                           tcp_at_depth=1., _cam_locked=set(), _reach=SimpleNamespace(solve=lambda *args: np.zeros(7)),
                           GR=SimpleNamespace(release_sweep=lambda *args: np.zeros((1, 3)),
                                              release_clear=lambda p, R, *args: p[0] > 0 and R[2, 0] > 0))
    tips = np.array([[.5, 0., 0.], [-.5, 0., 0.]])
    axes = np.stack([rotation[:, [2, 1, 0]]] * 2)
    free = np.ones(2, bool)
    check = RLPoseNode._check_rule_poses
    check(node, free, tips, axes, np.ones(2), (1., np.zeros(7)))
    assert free.tolist() == [True, False]
    assert node._cam_locked == {0}
    node._raw21 = None
    check(node, free, tips, axes, np.ones(2), (1., np.zeros(7)))
    assert not free.any()


@pytest.mark.parametrize('case', ['moved', 'joined', 'another', 'hand', 'near', 'same frame'])
def test_decided_grasps_are_recentred_in_place_away_from_the_hand(case):
    """23/12 rules_recentre_m: from five views after the decision; not onto the hand, not with the D405 near, not on the decision's own view."""
    from grasp_pose_rl import RLPoseNode
    from franka_experiments.utils import grasp_rules as G
    rng = np.random.default_rng(1)
    box = np.c_[rng.uniform(-.04, .04, 600), .008 + rng.uniform(-.025, .025, 600), rng.uniform(-.01, .01, 600)]
    R = np.diag([1., -1., -1.])                                            # straight down, closing along -y
    rs = (1., np.zeros(3), np.zeros((1, 3)), R[None].copy())
    hand = np.array([[0., .058, 0.]]) if case == 'hand' else np.array([[0., 0., -.2]])
    node = SimpleNamespace(GR=G, rules_recentre=.015, rules_recentre_min=.003, rules_recentre_n=5, rules_recentre_from=.13,
                           _pose=(np.eye(3), np.array([0., 0., .10 if case == 'near' else .20])), _rc=(rs[0], hand, np.full(1, .005), []),
                           get_logger=lambda: SimpleNamespace(info=lambda *a, **k: None))
    if case in ('joined', 'another'):   # the policy's grasp added to the same decision; another decision
        rs = (rs[0] + (case == 'another'), rs[1], np.vstack([rs[2], rs[2]]), np.concatenate([rs[3], rs[3]]))
    for i in range(1, 6):
        node._obj_frame, node._obj_frame_t = box, 1. if case == 'same frame' else 1. + .1 * i
        RLPoseNode._recentre(node, node._obj_frame_t, rs)
    expected = .008 if case in ('moved', 'joined') else 0.
    np.testing.assert_allclose(rs[2], [[0., expected, 0.]] * len(rs[2]), atol=1.5e-3)


def test_body_grasps_keep_a_score_unless_refused():
    from grasp_pose_rl import RLPoseNode
    turn = lambda d: np.array([[np.cos(d), -np.sin(d), 0.], [np.sin(d), np.cos(d), 0.], [0., 0., 1.]])
    R = np.array([turn(v) for v in (0., .3, .6, .9)])
    node = SimpleNamespace(_rules_n=4, _rules_set=(1., None, np.zeros((4, 3)), R), _body_R=R[[1, 2, 3]], rules_body_score=.5)
    scores = np.array([.1, 0., .8, np.nan, .05])                  # a rule from above, three across the body, one of the policy
    out = RLPoseNode._trust_body(node, scores)
    np.testing.assert_allclose(out, [.1, .5, .8, np.nan, .05])
    assert RLPoseNode._trust_body(node, [.1, -1., .2, .3, .05])[1] == -1. and scores[1] == 0.


def test_only_the_body_grasps_are_taken_beyond_what_this_frame_shows():
    from grasp_pose_base import GraspPoseNode
    g = dict(score=np.zeros(3), src=np.array([4., 0., 2.], np.float32))
    assert GraspPoseNode._known_place(SimpleNamespace(_known_src=np.array([0, 1])), g).tolist() == [False, True, False]
    for me in (SimpleNamespace(), SimpleNamespace(_known_src=np.zeros(0, int))):
        assert not GraspPoseNode._known_place(me, g).any()
    assert not GraspPoseNode._known_place(SimpleNamespace(_known_src=np.array([0])), dict(score=np.zeros(3))).any()


def test_the_body_grasps_keep_off_the_other_cameras_bones_as_at_publication(monkeypatch):
    import grasp_pose_base as HG
    import grasp_pose_rl
    R = np.column_stack([[0., 0., -1.], [0., 1., 0.], [1., 0., 0.]])            # level, closing along y
    C = [dict(p=np.array([.5, 0., .4 + up]), R=R, width=.066) for up in (0., .06)]
    bones = np.array([[.40, -.05, .37], [.60, -.05, .37]]), np.array([[.40, .05, .37], [.60, .05, .37]])      # a palm 3 cm under the first
    a = np.radians(np.arange(0., 360., 6.))
    can = np.array([[.5 + .033 * np.cos(v), .033 * np.sin(v), h] for v in a for h in np.arange(.34, .46, .005)])
    H = np.array([[.5, y, .335] for y in np.arange(-.04, .04, .005)])
    monkeypatch.setattr(HG, 'hand_frame_at', lambda me, t: (t, None))
    monkeypatch.setattr(HG, 'skeleton_of', lambda k: bones)
    lets = lambda gap, **k: grasp_pose_rl.RLPoseNode._body_lets(SimpleNamespace(d455_gap=gap, **k), C, 1., can, H, np.zeros(len(H))).tolist()
    assert lets(.025) == [False, True] and lets(0.) == [True, True]
    axes = np.stack([R[:, 2], R[:, 1], np.cross(R[:, 2], R[:, 1])], 1)[None]
    assert not HG.skeleton_clear(C[0]['p'][None], axes, np.array([.066]), *bones, gap=.025)[0]              # the same verdict as the check itself
    monkeypatch.setattr(HG, 'hand_frame_at', lambda me, t: (t - 1., None))                                   # an old hand says nothing
    assert lets(.025) == [True, True]
    C[:] = [dict(p=np.array([.5 - back, 0., .4]), R=R, width=.066) for back in (0., .009, .014)]             # pads at the axis: the hand's body on the can
    assert lets(0., cam_check=True, camera_bounds=([9.] * 3, [9.1] * 3)) == [False, True, True]


def test_a_grasp_across_a_round_body_is_never_made_shallower():
    import grasp_pose_base as HG
    x, y = np.array([1., 0., 0.]), np.array([0., 1., 0.])
    R = np.column_stack([x, y, np.cross(x, y)])[None].repeat(2, 0)
    a = np.radians(np.arange(0., 360., 6.))
    can = np.array([[.5 + .033 * np.cos(v), .033 * np.sin(v), h] for v in a for h in np.arange(-.06, .06, .005)])
    def run(known):
        g = dict(score=np.array([.9, .8]), t=np.array([[.48, 0., 0.]] * 2), R=R.copy(), width=np.array([.07, .07]), depth=np.array([.02, .02]),
                 height=np.array([.02, .02]), src=np.array([0., 1.]))
        me = SimpleNamespace(crop_stride=1, cam_check=True, finger_out=.037, camera_bounds=([9.] * 3, [9.1] * 3), stats={}, last=None, _known_src=np.array(known))
        me._known_place = lambda g_: HG.GraspPoseNode._known_place(me, g_)
        tips = g['t'] + .02 * x
        return HG.GraspPoseNode._collision_free(me, can, g, np.ones(2, bool), tips, R.copy()).tolist(), g['depth'].round(3).tolist()
    free, depth = run([])
    assert free == [True, True] and max(depth) < .02
    free, depth = run([0])
    assert free == [False, True] and depth[0] == .02 and depth[1] < .02
