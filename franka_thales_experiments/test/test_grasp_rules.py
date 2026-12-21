"""11/12/2026: franka_experiments/utils/grasp_rules.py, the grasp from the user's rules."""
import numpy as np
from franka_experiments.utils import grasp_rules as G

Z = np.array([0.0, 0.0, 1.0])


def _box(size, c=(0.5, -0.2, 0.45), n=1500):
    rng = np.random.default_rng(0)
    q, i = rng.uniform(-0.5, 0.5, (n, 3)), rng.integers(0, 3, n)
    q[np.arange(n), i] = 0.5 * np.sign(q[np.arange(n), i])
    return q * np.array(size) + np.array(c)


def _palm(z, c=(0.5, -0.2)):
    x, y = np.meshgrid(np.linspace(-0.05, 0.05, 15), np.linspace(-0.05, 0.05, 15))
    return np.c_[x.ravel() + c[0], y.ravel() + c[1], np.full(x.size, z)], np.zeros(x.size)


def test_a_lying_bar_from_above_across_it():
    P = _box((0.16, 0.035, 0.035))
    g = G.grasp(P, *_palm(0.43))
    assert -g['R'][2, 2] > np.cos(np.radians(20)) and abs(g['R'][1, 1]) > 0.95 and g['width'] < 0.045


def test_too_wide_from_above_takes_the_thickness():
    P = _box((0.15, 0.15, 0.02))
    H = _palm(0.43, (0.5 + 0.09, -0.2))          # held by the far edge
    g = G.grasp(P, *H)
    assert g is not None and g['width'] < 0.05 and abs(g['R'][2, 1]) > 0.8      # closes vertically, on the 2 cm


def test_stays_off_the_hand_and_within_reach():
    P = _box((0.16, 0.035, 0.035))
    H = _palm(0.45, (0.43, -0.2))
    g = G.grasp(P, *H, reach=True)
    assert g['clear'] >= G.HAND_MIN and G.reachable(g['p'], g['R'][:, 2]) and g['p'][0] > 0.5       # the free end
    assert G.grasp(_box((0.16, 0.035, 0.035), (1.5, 0.0, 0.45)), *H, reach=True) is None            # too far: ask to come nearer


def test_a_corner_only_as_the_last_resort():
    P = _box((0.15, 0.15, 0.02))
    C = G.candidates(P, np.array([[0.0, 0.0, -9.0]]), np.zeros(1))
    assert any(c['corner'] for c in C) and not min(C, key=G.cost)['corner']
    only = [c for c in C if c['corner']]
    assert min(only, key=G.cost)['corner']


def test_a_can_standing_from_the_side_lying_from_above():
    rng = np.random.default_rng(1)
    t, z = rng.uniform(0, 2 * np.pi, 2000), rng.uniform(0, 0.12, 2000)
    k = rng.random(2000) < 0.3                                   # closed at both ends (open, it is a glass)
    rad, z = np.where(k, 0.033 * np.sqrt(rng.random(2000)), 0.033), np.where(k, 0.12 * (z > 0.06), z)
    stand = np.c_[rad * np.cos(t) + 0.5, rad * np.sin(t) - 0.2, z + 0.45]
    lie = np.c_[z - 0.06 + 0.5, rad * np.cos(t) - 0.2, rad * np.sin(t) + 0.483]
    assert G.grasp(stand, *_palm(0.448))['tilt'] >= 60
    assert G.grasp(lie, *_palm(0.448))['tilt'] <= 30


def test_the_camera_and_the_hand_clear_of_the_object():
    g = G.grasp(_box((0.05, 0.05, 0.06)), *_palm(0.42))
    assert G.object_free(g['p'], g['R'], _box((0.05, 0.05, 0.06)), g['opening'])


def _bar(slope_deg, L=0.18, r=0.012, c=(0.5, -0.2, 0.5)):
    rng = np.random.default_rng(2)
    t, z = rng.uniform(0, 2 * np.pi, 1500), rng.uniform(-L / 2, L / 2, 1500)
    s = np.radians(slope_deg)
    l, v = np.array([0.0, np.cos(s), np.sin(s)]), np.array([0.0, -np.sin(s), np.cos(s)])
    return z[:, None] * l + r * np.cos(t)[:, None] * np.array([1.0, 0.0, 0.0]) + r * np.sin(t)[:, None] * v + np.array(c), l


def test_a_long_object_square_to_its_own_axis():
    free = (np.array([[0.0, 0.0, -9.0]]), np.zeros(1))
    for slope in (0.0, 15.0, 30.0, -10.0):
        P, l = _bar(slope)
        g = G.grasp(P, *free)
        assert abs(np.degrees(np.arcsin(g['R'][:, 2] @ l))) < 3.0 and abs(g['R'][:, 1] @ l) < 0.05
        assert abs(g['tilt'] - abs(slope)) < 3.0


def test_a_cup_on_its_rim_straight_down():
    rng = np.random.default_rng(3)
    t, z = rng.uniform(0, 2 * np.pi, 3000), rng.uniform(0, 0.09, 3000)
    k = rng.random(3000) < 0.2
    rad = np.where(k, 0.038 * np.sqrt(rng.random(3000)), rng.choice([0.036, 0.040], 3000))
    P = np.c_[0.5 + rad * np.cos(t), -0.2 + rad * np.sin(t), 0.45 + np.where(k, 0.0, z)]
    g = G.grasp(P, *_palm(0.44))
    assert g['kind'] == 'rim' and g['tilt'] < 5.0 and g['width'] < 0.012


def test_only_valid_stable_rules_can_be_locked():
    assert G.accepted_grasps([0.1, np.nan, np.inf], 0.3, 2)[0] == []
    ids, q = G.accepted_grasps([0.8, 0.6, 0.9], 0.3, 2, previous=1)
    assert ids == [1, 0, 2] and q[0] == 0.6 and np.all(np.diff(q) < 0)
    assert G.accepted_grasps([0.8, 0.1, 0.9], 0.3, 2, previous=1)[0] == [0, 2]
    assert G.accepted_grasps([0.8, 0.6, 0.9], 0.3, 2, previous=2)[0] == [0, 1, 2]


def test_rule_shortlist_counts_finger_flips_only_once_when_requested():
    p = np.zeros(3)
    first = dict(p=p, R=np.eye(3))
    flip = dict(p=p, R=np.diag([-1., -1., 1.]))
    across = dict(p=p, R=np.array([[0., -1., 0.], [1., 0., 0.], [0., 0., 1.]]))
    shifted = dict(p=np.array([0.012, 0., 0.]), R=flip['R'])
    options = [first, flip, across, shifted]
    assert G.shortlist(options, 2)[1] is flip
    selected = G.shortlist(options, 3, unique=True)
    assert selected[0] is first and selected[1] is across and selected[2] is shifted


def test_adaptive_grasps_use_independent_support_and_reach_without_lowering_clearance():
    # CE favours the well aligned face, AD the more central contact.
    a = dict(clear=.024, side=0., off=.020, width=.04, depth=.02, corner=False,
             p=np.array([.04, 0., 0.]), R=np.eye(3), face_angle=0., reach=.8)
    b = dict(a, p=np.zeros(3), face_angle=25., off=0.)
    w = dict(G.W, face=.85, middle=1.6, reach=.6)
    points = np.array([[x, y, 0.] for x in (-.003, 0., .003) for y in (-.02, .02)])
    assert G.pad_support(b, [points[:3]]) == 0
    assert G.adaptive_order([a, b], w, [points], 1)[0] is a
    assert G.adaptive_order([a, b], w, [points, points.copy()], 1)[0] is b
    b['clear'] = G.HAND_PREFER / 2
    assert G.adaptive_order([a, b], w, [points, points.copy()], 1)[0] is a
    b.update(clear=.024, reach=.2)
    assert G.adaptive_order([a, b], w, [points, points.copy()], 1)[0] is a
    a.update(reach=.2)
    b.update(reach=.6)
    ordered = G.adaptive_order([a, b], w, [], 2)
    assert len(ordered) == 2 and ordered[0] is b and ordered[1] is a


def test_reach_preference_preserves_hand_clearance_priority():
    far = dict(clear=0.02, side=0., off=0., width=0.04, depth=0.02, corner=False, reach=0.2)
    easy = dict(far, reach=0.8)
    near_hand = dict(far, reach=1., clear=G.HAND_PREFER / 2)
    assert G.ranked([far, easy, near_hand], G.W)[0] is far
    assert G.ranked([far, easy, near_hand], dict(G.W, reach=5.0)) == [easy, far, near_hand]


def test_upright_grasps_center_the_full_span_and_respect_the_opening():
    rng = np.random.default_rng(42)
    angle = rng.uniform(-np.pi, np.pi, 700)
    for radius in (0.033, 0.045):
        P = np.c_[0.52 + radius * np.cos(angle), -0.18 + radius * np.sin(angle), rng.uniform(0.42, 0.54, len(angle))]
        out = []
        G.upright_grasps(P, P.mean(0), *_palm(0.41), True, False, out)
        assert bool(out) == (radius < 0.04)
        for c in out:
            span = (P - c['p']) @ c['R'][:, 1]
            assert np.isclose(span.min(), -span.max())
            assert np.isclose(np.ptp(span), c['width'])
            assert c['clear'] >= G.HAND_MIN


def test_box_gaps_match_explicit_samples_along_rotated_approaches():
    from scipy.spatial.transform import Rotation
    rng = np.random.default_rng(16)
    for R in Rotation.random(10, random_state=rng).as_matrix():
        p = rng.random(3)
        cloud = p + rng.uniform(-0.14, 0.14, (70, 3))
        radii = rng.uniform(0., 0.01, len(cloud))
        opening = rng.uniform(0.01, 0.08)
        hand, fingers, free = np.inf, np.inf, True
        for offset in set(G.BACK + G.OBJECT_BACK):
            local = (cloud - (p - offset * R[:, 2])) @ R
            for i, (center, half) in enumerate(G.boxes(opening)):
                gap = np.abs(local - center) - half
                if offset in G.BACK:
                    dist = np.linalg.norm(np.maximum(gap, 0.), axis=1) + np.minimum(gap.max(1), 0.)
                    hand = min(hand, (dist - radii).min())
                if offset in G.OBJECT_BACK:
                    nearest = gap.max(1).min()
                    free = free and nearest >= (0.008 if i in (0, 3) else -0.001)
                    if i in (1, 2):
                        fingers = min(fingers, nearest)
        assert np.isclose(G.hand_clearance(p, R, cloud, radii, opening), hand, rtol=0., atol=1e-12)
        assert np.isclose(G.finger_margin(p, R, cloud, opening), fingers, rtol=0., atol=1e-12)
        assert G.object_free(p, R, cloud, opening) == free


def test_sphere_recovers_center_from_partial_depth_and_rejects_flat_or_oversize():
    rng = np.random.default_rng(16)
    u = rng.normal(size=(1200, 3))
    u /= np.linalg.norm(u, axis=1)[:, None]
    u = u[u[:, 2] > 0.]
    center = np.array([0.49, -0.15, 0.46])
    P = center + 0.035 * u + rng.normal(0., 0.0003, u.shape)
    P[:25] += 0.008
    mid, radius = G.sphere_fit(P)
    assert np.linalg.norm(mid - center) < 0.001 and abs(radius - 0.035) < 0.001
    assert G.sphere_fit(_box((0.05, 0.05, 0.05))) is None
    assert G.sphere_fit(_palm(0.42)[0]) is None
    assert G.sphere_fit(center + 0.045 * u) is None
    assert G.sphere_fit(P[:30]) is None
    choices = G.sphere_grasps(P, *_palm(0.42), True, False)
    assert choices
    for c in choices:
        assert c['clear'] >= G.HAND_MIN
        assert np.linalg.norm((center - c['p']) @ c['R'][:, :2]) < 0.001
        assert np.linalg.norm(center - c['p']) < 0.013


def test_turn_preference_uses_current_tcp_without_overriding_clearance():
    far = dict(clear=0.02, side=0., off=0., width=0.04, depth=0.02, corner=False)
    flip = dict(far, R=np.diag([-1., -1., 1.]))
    across = dict(far, R=np.array([[0., -1., 0.], [1., 0., 0.], [0., 0., 1.]]))
    near = dict(far, R=np.eye(3), clear=G.HAND_PREFER / 2)
    poses = [flip, near, across]
    assert [p['turn'] for p in G.ranked(poses, R_now=np.eye(3))] == [90., 180., 0.]
    assert G.ranked(poses)[0] is flip
    assert 'turn' not in flip


def test_thumb_release_mirrors_the_hand_and_rejects_missing_landmarks():
    kp = np.zeros((21, 3))
    kp[1], kp[4] = [-.035, .045, 0], [.05, .01, .04]
    kp[1:5] = np.linspace(kp[1], kp[4], 4)
    kp[0], kp[9] = [-.075, 0, 0], [.025, 0, 0]
    kp[5, 1], kp[17, 1] = .04, -.04
    mirror = np.diag([1., -1., 1.])
    path = G.release_sweep(kp, Z)
    np.testing.assert_allclose(G.release_sweep(kp @ mirror, Z), path @ mirror)
    # A hand body well clear of the curled thumb can intersect its extension.
    tcp = np.array([.037, .17, .107])
    assert G.hand_clearance(tcp, np.eye(3), kp[1:5], .01) > 0.
    assert G.hand_clearance(tcp, np.eye(3), path, .01) < 0.
    assert not G.release_clear(tcp, np.eye(3), path, .01)
    assert not G.release_clear(path[-1] + [0., 0., .18], np.eye(3), path, .01)
    assert not G.release_clear(path[-1], np.eye(3), path, .01)
    assert G.release_clear(tcp + [.4, 0., 0.], np.eye(3), path, .01)
    # A bent index finger is clear, but its tip crosses the gripper when it opens.
    assert not G.release_clear(np.array([.09, .04, .015]), np.eye(3), path, .01)
    kp[4, 1] = np.nan
    assert G.release_sweep(kp, Z) is None
    assert G.release_sweep(np.zeros((21, 3)), Z) is None


def test_opposing_pads_prefer_aligned_contact_patches():
    pts = np.array([[x, y, -.015] for x in np.linspace(-.01, .01, 5) for y in (-.03, .03)])
    p, R = np.zeros(3), np.eye(3)
    assert G.pad_offset(pts, p, R) == 0.
    pts[::2, 2] += .02
    np.testing.assert_allclose(G.pad_offset(pts, p, R), .02)
    np.testing.assert_allclose(G.pad_offset(pts, p, np.diag([-1., -1., 1.])), .02)
    assert G.pad_offset(pts[:3], p, R) is None
    ok = dict(clear=.02, side=0., off=0., width=.04, depth=.02, corner=False)
    off = dict(ok, pad_offset=.02)
    assert G.cost(ok) == G.cost(off)
    assert G.ranked([off, ok], dict(G.W, pad_offset=.4))[0] is ok


def test_face_candidates_preserve_the_closing_axis_and_clearance():
    from scipy.spatial.transform import Rotation
    for y in (Z, -Z, np.array([.6, 0., .8])):
        for a in G.face_approaches(y):
            assert abs(a @ y) < 1e-10
            assert np.isclose(np.linalg.norm(a), 1.) and a[2] <= 1e-10
    center = np.array([.5, -.2, .45])
    R = Rotation.from_euler('xyz', [14., 6., 23.], degrees=True).as_matrix()
    points = (_box((.09, .055, .05)) - center) @ R.T + center
    hand, radii = _palm(.40)
    old = G.candidates(points, hand, radii, reach=True, preopen=False)
    new = G.candidates(points, hand, radii, reach=True, preopen=False, aligned=True)
    assert old and len(new) > len(old)
    assert all('face_angle' not in c for c in old)
    for c in new[len(old):]:
        assert c['face_angle'] < 1e-4
        assert c['clear'] >= G.HAND_MIN and G.object_free(c['p'], c['R'], points)
        assert G.reachable(c['p'], c['R'][:, 2])
        np.testing.assert_allclose(np.linalg.det(c['R']), 1.)
    square, angled = new[-1], dict(new[-1], face_angle=20.)
    assert G.cost(square) == G.cost(angled)
    assert G.cost(square, dict(G.W, face=.35)) < G.cost(angled, dict(G.W, face=.35))


def test_low_ring_reserves_space_below_the_pad_only_when_enabled():
    t = np.linspace(0., 2 * np.pi, 120, endpoint=False)
    for height in (.026, .09):
        points = np.vstack([np.c_[.5 + r * np.cos(t), -.2 + r * np.sin(t), np.full_like(t, .5 + z)]
                            for r in (.036, .04) for z in np.linspace(0., height, 12)])
        for reserve in (0., .016):
            choices = G.candidates(points, *_palm(.44), rim_reserve=reserve)
            rims = [c for c in choices if c['kind'] == 'rim']
            assert rims
            expected = min(.022, height - reserve)
            for c in rims:
                np.testing.assert_allclose([c['depth'], c['p'][2]], [expected, .5 + height - expected], atol=1e-6)


def test_motion_cost_keeps_clearance_veto_and_fallback_order():
    poses = [dict(p=np.array([x, 0., 0.]), R=R, clear=gap) for x, R, gap in [
        (.06, np.eye(3), .03), (.001, np.eye(3), .003), (.01, np.eye(3), .03),
        (0., np.diag([-1., -1., 1.]), .03)]]
    cost = G.rule_motion_cost(poses)
    np.testing.assert_allclose(cost[0][3], [12., .2, 2., 0.])
    scores = [.7, .8, .7, .1, .9, .92]
    def order(previous):
        return G.accepted_grasps(scores, .3, 4, previous=previous, motion_cost=cost, motion_weight=1.)[0]
    assert order(None) == [0, 1, 2, 4, 5]
    assert order(3) == [2, 0, 1, 4, 5]
    scores[3] = .8
    assert order(3) == [3, 2, 0, 1, 4, 5]
    assert order(4) == [0, 1, 2, 3, 4, 5]


def test_mid_tilt_adds_checked_poses_without_changing_the_default_grid():
    P = _box((.055, .05, .055), c=(.52, -.14, .5))
    H, r = _palm(.43, (.52, -.14))
    def generate(**options):
        return G.candidates(P, H, r, reach=True, preopen=False, **options)
    extra = [c for c in generate(mid_tilt=True) if abs(c['tilt'] - 22.5) < 1e-5]
    assert extra and not any(abs(c['tilt'] - 22.5) < 1e-5 for c in generate())
    for c in extra:
        assert G.reachable(c['p'], c['R'][:, 2])
        assert G.object_free(c['p'], c['R'], P)
        assert G.hand_clearance(c['p'], c['R'], H, r) >= G.HAND_MIN


def test_quality_weight_keeps_vetoes_published_grasp_and_fallback_order():
    scores = [.4, .9, .1, np.nan, .99, .98]
    ids, values = G.accepted_grasps(scores, .3, 4, quality_weight=4.)
    assert ids == [1, 0, 4, 5]
    assert np.all(values <= np.array(scores)[ids]) and np.all(np.diff(values) < 0)
    assert G.accepted_grasps(scores, .3, 4, previous=0, quality_weight=4.)[0] == [0, 1, 4, 5]


def test_rim_lean_reaches_far_wall_with_orthonormal_collision_free_poses():
    t = np.linspace(0., 2 * np.pi, 120, endpoint=False)
    points = np.vstack([np.c_[.56 + r * np.cos(t), -.15 + r * np.sin(t), np.full_like(t, .5 + z)]
                        for r in (.036, .04) for z in np.linspace(0., .09, 14)])
    hand, radii = _palm(.46, (.49, -.15))
    def far(lean):
        return [c for c in G.candidates(points, hand, radii, reach=True, preopen=False, rim_lean_deg=lean)
                if c['kind'] == 'rim' and c['p'][0] > .597 and c['tilt'] < 16.]
    assert not far(0.)
    poses = far(15.)
    assert poses
    for c in poses:
        p, R = c['p'], c['R']
        np.testing.assert_allclose(R.T @ R, np.eye(3), atol=1e-8)
        np.testing.assert_allclose(np.linalg.det(R), 1.)
        assert G.reachable(p, R[:, 2]) and G.object_free(p, R, points)
        assert G.hand_clearance(p, R, hand, radii, .08) >= G.HAND_MIN


def test_path_checks_the_camera_between_approach_samples_for_hand_and_object():
    p = np.zeros(3)
    R = np.array([[0., 0., -1.], [0., 1., 0.], [1., 0., 0.]])
    hand = np.array([[.144, -.002, .059]])
    assert G.hand_clearance(p, R, hand, 0.) > .002
    assert G.lift_clear(p, R, hand, 0., .002)
    assert not G.path_clear(p, R, hand, 0., p[None], .002)
    flipped = R * [-1., -1., 1.]
    assert G.path_clear(p, flipped, hand, 0., p[None], .002)
    obj = np.array([[0., 0., 0.], [.165, -.002, .059]])
    assert G.object_free(p, R, obj)
    assert not G.path_clear(p, R, hand + 1., 0., obj, .002)
    assert G.path_clear(p, flipped, hand + 1., 0., obj, .002)


def test_path_checks_open_retreat_and_distinguishes_pad_contact_from_hand_contact():
    p = np.zeros(3)
    R = np.array([[0., 0., -1.], [0., 1., 0.], [1., 0., 0.]])
    hand = np.array([[0., 0., -.2]])
    obj = np.array([[0., .02, 0.]])
    assert G.path_clear(p, R, hand, 0., obj, .002)
    assert not G.path_clear(p, R, obj, 0., obj, .002)
    assert not G.path_clear(p, R, hand + .31 * Z, 0., obj, .002)
    # A stationary object catches a finger halfway through the failed exit.
    snag = np.vstack([obj, [[0., .0495, .035]]])
    assert G.object_free(p, R, snag) and G.object_free(p + .075 * Z, R, snag)
    assert not G.path_clear(p, R, hand, 0., snag, .002)


def test_path_checks_alignment_margin_bone_radii_and_missing_evidence():
    p, R = np.zeros(3), np.diag([1., -1., -1.])
    hand = np.array([[.021, 0., 0.]])
    obj = np.array([[0., .0385, 0.]])
    assert G.path_clear(p, R, hand, 0., obj, .001)
    assert not G.path_clear(p, R, hand, 0., obj, .002)
    assert not G.path_clear(p, R, hand, np.array([.010]), p[None], .002)
    for bad in (None, np.empty((0, 3)), np.full((1, 3), np.nan)):
        assert not G.path_clear(p, R, bad, 0., p[None], .002)
        assert not G.path_clear(p, R, hand, 0., bad, .002)


def test_lift_checks_the_continuous_vertical_path_and_closing_fingers():
    p = np.array([.5, -.2, .4])
    R = np.array([[0., 0., -1.], [0., 1., 0.], [1., 0., 0.]])
    hand = p + [[0., 0., .059]]
    assert G.lift_clear(p, R, hand, 0., .002, rise=0.)
    assert G.lift_clear(p + .12 * Z, R, hand, 0., .002, rise=0.)
    assert not G.lift_clear(p, R, hand, 0., .002)
    assert not G.lift_clear(p, R, p[None], 0., .002)
    assert G.lift_clear(p, R, hand - .12 * Z, 0., .002)
    assert not G.lift_clear(p, R, np.empty((0, 3)), 0., .002)


def test_lift_checks_the_camera_side_and_per_point_radius():
    p = np.zeros(3)
    R = np.diag([1., -1., -1.])
    hand = np.array([[.09, .002, .054]])
    assert G.lift_clear(p, R, hand, 0., .002)
    assert not G.lift_clear(p, R, hand, np.array([.01]), .002)
    assert G.lift_clear(p, R * [-1., -1., 1.], hand, .01, .002)


def test_closing_clearance_checks_skin_and_bones_between_open_jaws():
    p = np.array([.5, -.2, .4])
    R = np.array([[0., -1., 0.], [1., 0., 0.], [0., 0., 1.]])
    hand = p + np.array([[0., .013, -.01], [.0295, .012, 0.]]) @ R.T
    radii = np.array([0., .010])
    assert G.hand_clearance(p, R, hand, radii) > .005
    assert G.closing_clearance(p, R, hand, radii) == 0.
    np.testing.assert_allclose(G.closing_clearance(p, R, hand[1:], radii[1:]), .009)
    assert G.closing_clearance(p, R, hand[:0], radii[:0]) == np.inf
