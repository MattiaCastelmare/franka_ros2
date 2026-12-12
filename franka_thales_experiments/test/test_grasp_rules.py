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
