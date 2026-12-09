"""25/11/2026 (run 180206: the user turned ~40 deg to the robot, a sideways stroke parallel to the shoulders went left AND forward):
the gesture in the person's own axes from the shoulders (and the nose for which way is forward)."""
import numpy as np

from franka_thales_experiments.follow.gesture import body_to_robot, parse_body, person_axes


def rot(a):
    return np.array([np.cos(a), np.sin(a), 0.0])


def test_parse():
    b = parse_body('active=open standby=none shoulders=0.1,0.2,1.3,-0.2,0.2,1.3 nose=0,0.3,1.5')
    assert np.allclose(b[0], [0.1, 0.2, 1.3]) and np.allclose(b[2], [0, 0.3, 1.5])
    assert parse_body('active=open standby=none') is None


def test_turned_person_sideways_stroke_is_only_sideways():
    th = np.radians(40.0)
    fwd_p = rot(-np.pi / 2 + th)                 # the person faces the robot, turned 40 deg
    left_p = np.cross([0, 0, 1.0], fwd_p)
    mid = np.array([-0.5, 0.7, 1.3])
    s = (mid + 0.18 * left_p, mid - 0.18 * left_p, mid + 0.1 * fwd_p + [0, 0, 0.2])
    pl, pf = person_axes([s] * 5)
    assert np.allclose(pl, left_p, atol=1e-6) and np.allclose(pf, fwd_p, atol=1e-6)
    left_r = np.array([-1.0, 0, 0]); fwd_r = np.cross(left_r, [0, 0, 1.0])
    sl, sf = (1.0 if pl @ left_r >= 0 else -1.0), (1.0 if pf @ fwd_r >= 0 else -1.0)
    v = body_to_robot(0.2 * left_p, pl, pf, left_r, fwd_r, sl, sf)
    assert abs(v[0]) > 0.199 and abs(v[1]) < 1e-9          # 20 cm sideways, nothing forward
    v = body_to_robot(0.1 * fwd_p, pl, pf, left_r, fwd_r, sl, sf)
    assert abs(v[1]) > 0.099 and abs(v[0]) < 1e-9


def test_swapped_labels_fixed_by_nose():
    fwd_p = rot(-np.pi / 2); left_p = np.cross([0, 0, 1.0], fwd_p); mid = np.zeros(3)
    swapped = (mid - 0.18 * left_p, mid + 0.18 * left_p, mid + 0.1 * fwd_p)
    pl, pf = person_axes([swapped])
    assert np.allclose(pl, left_p) and np.allclose(pf, fwd_p)


def test_square_person_is_the_world_vector():
    left_r = np.array([-1.0, 0, 0]); fwd_r = np.cross(left_r, [0, 0, 1.0])
    pl, pf = -left_r, -fwd_r                       # facing the robot: a mirror
    sl, sf = -1.0, -1.0
    d = np.array([0.05, -0.08, 0.03])
    v = body_to_robot(d, pl, pf, left_r, fwd_r, sl, sf)
    assert np.allclose(v, [d @ left_r, d @ fwd_r, d[2]])


def test_person_at_90_deg_keeps_the_mapping():
    """27/11 (the user beside the robot, at 90 deg, "in the robot's sense"): no flip either side of 90 deg."""
    left_r = np.array([-1.0, 0, 0]); fwd_r = np.cross(left_r, [0, 0, 1.0])
    for deg in (85.0, 90.0, 95.0):
        fwd_p = rot(-np.pi / 2 + np.radians(deg)); left_p = np.cross([0, 0, 1.0], fwd_p)
        v = body_to_robot(0.2 * left_p, left_p, fwd_p, left_r, fwd_r, 1.0, 1.0)
        assert np.allclose(v, [0.2, 0.0, 0.0])            # your left -> the robot's left
        v = body_to_robot(0.1 * fwd_p, left_p, fwd_p, left_r, fwd_r, 1.0, 1.0)
        assert np.allclose(v, [0.0, 0.1, 0.0])            # your forward -> the robot's forward
