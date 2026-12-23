"""23/12/2026: the rules' cloud put on the points seen now (grasp_rules.lock_to_view)."""
import numpy as np

from franka_experiments.utils import grasp_rules as GR


def cap(n, seed, top=0.3):
    r = np.random.default_rng(seed)
    u = r.normal(size=(6 * n, 3))
    u /= np.linalg.norm(u, axis=1, keepdims=True)
    return 0.035 * u[u[:, 2] > top][:n] + r.normal(0, 0.0005, (n, 3))


def test_the_shift_is_found_from_a_part_of_the_object():
    full, now, d = cap(1500, 0), cap(400, 1), np.array([0.009, -0.004, 0.002])
    now = now[now[:, 0] > -0.01]
    assert np.allclose(GR.lock_to_view(full + d, now), -d, atol=0.0025)   # a smooth cut cap, the worst case: 10 mm -> under 2 mm


def test_too_little_or_another_place_changes_nothing():
    assert GR.lock_to_view(cap(500, 0), cap(20, 1)) is None
    assert GR.lock_to_view(None, cap(100, 1)) is None
    assert GR.lock_to_view(cap(500, 0), cap(300, 1) + [0.2, 0.0, 0.0]) is None


def test_a_noisy_palm_does_not_move_a_still_object():
    ref, last = cap(800, 0), np.zeros(3)
    for k in range(20):
        dpalm = np.random.default_rng(k).normal(0, 0.012, 3) * [1, 1, 0.3]
        last, seen = GR.still_shift(ref, cap(500, 100 + k), last, dpalm)
        assert seen and np.linalg.norm(last) < 0.004


def test_a_moving_object_is_followed_and_a_moving_hand_when_nothing_is_seen():
    ref, last = cap(800, 0), np.zeros(3)
    for k in range(1, 13):
        true = np.array([0.005 * k, 0.0, 0.0])
        last, seen = GR.still_shift(ref, cap(500, k) + true, last, np.zeros(3))
        assert seen and np.linalg.norm(last - true) < 0.005
    far = np.array([0.06, 0.0, 0.0])
    s, seen = GR.still_shift(ref, cap(500, 3) + far, np.zeros(3), far + [0.008, 0.0, 0.0])
    assert seen and np.linalg.norm(s - far) < 0.005
    assert np.allclose(GR.still_shift(ref, None, np.zeros(3), far)[0], far)
    assert np.allclose(GR.still_shift(ref, None, np.zeros(3), [0.02, 0.0, 0.0])[0], 0.0)
