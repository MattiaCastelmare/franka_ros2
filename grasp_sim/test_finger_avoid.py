"""22/12/2026: the giver's finger opens beside the gripper, never through it (mujoco_world.open_step, finger_turned, finger_clearance)."""
import numpy as np
import pytest

pytest.importorskip('mujoco')
pytest.importorskip('rclpy')
import mujoco_world as W   # noqa: E402

G = np.array([[0, 0, 0], [0.04, 0, 0], [0.04, 0, 0.03], [0.02, 0, 0.03]], float)   # curled towards +z
O = np.array([[0, 0, 0], [0.04, 0, 0], [0.07, 0, 0], [0.09, 0, 0]], float)


@pytest.fixture(autouse=True)
def opening_time(monkeypatch):
    monkeypatch.setattr(W, 'FINGER_OPEN_S', 0.3)


def place(c):
    return W.finger_turned(W.World.finger_points(G, O, c[0]), G[-1] - O[-1], c[1], c[2])


def run(clear, n=200):
    c, low = (0.0, 0.0, 0.0), np.inf
    for _ in range(n):
        c = W.open_step(c, clear, 0.005)
        low = min(low, clear(c))
    return c, low


def ball(p, r):
    def f(c):
        q = place(c)
        x = np.concatenate([a + np.linspace(0, 1, 15)[:, None] * (b - a) for a, b in zip(q, q[1:])])
        return float(np.linalg.norm(x - p, axis=1).min()) - r - 0.008   # 8 mm = the finger's radius
    return f


def test_free_finger_opens_straight():
    assert run(lambda c: 0.03, 61)[0] == (1.0, 0.0, 0.0)


@pytest.mark.parametrize('p', [(0.085, 0.004, 0.03), (0.085, 0.0, 0.005), (0.07, -0.01, 0.02)])
def test_never_enters_a_still_obstacle(p):
    _, low = run(ball(np.array(p), 0.01))
    assert low >= 0.0


def test_open_finger_leaves_a_gripper_that_comes():
    p, c, low = np.array([0.08, 0.002, 0.05]), (1.0, 0.0, 0.0), np.inf
    for _ in range(60):   # 15 cm/s towards the open finger, 4.5 cm
        p = p - np.array([0, 0, 0.15 * 0.005])
        c = W.open_step(c, ball(p, 0.01), 0.005)
        low = min(low, ball(p, 0.01)(c))
    assert low >= -0.001


def test_turned_keeps_lengths_and_goes_back():
    q = W.finger_turned(O, G[-1] - O[-1], 0.2, 0.3)
    assert np.allclose(np.linalg.norm(np.diff(q, axis=0), axis=1), [0.04, 0.03, 0.02]) and q[-1][2] < -0.01


def test_points_ends():
    assert np.allclose(W.World.finger_points(G, O, 0.0), G) and np.allclose(W.World.finger_points(G, O, 1.0), O)
