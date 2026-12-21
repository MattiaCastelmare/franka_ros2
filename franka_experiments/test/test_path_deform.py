"""R9: the path that goes around the obstacles (utils/path_deform.py). Pure Python, no ROS graph."""
import math

import numpy as np
import pytest

from franka_experiments.utils.path_deform import (
    DETOUR, RUN, WAIT, ArmProxy, DeformConfig, DeformedPath, ObstacleStore, PacedPhase, PathDeformer, directions,
    exit_distance, relax, smooth_above,
)
from franka_experiments.utils.timing_law import LinearTimingLaw
from franka_experiments.utils.trajectory import CircularPath

RATE, DT, OFF = 1.0 / 6.0, 0.01, 0.095
CENTRE, BALL = np.array([0.4, 0.0, 0.45]), np.array([0.40, -0.25, 0.45])          # ball on the circle at s = 0.5
HAND = np.array([[-.041, 0, .215], [-.012, 0, .212], [.015, 0, .174], [.012, 0, .139], [0, 0, .003]])
ARM = ((0, 0, .333), (-.141, 0, .628), (.249, 0, .678), (.319, 0, .461), .232)
W = 2 * math.pi / 9.6


def moving(t):
    return np.array([0.4, -0.35 - 0.6 * math.cos(W * t), 0.62]), np.array([0.0, 0.6 * W * math.sin(W * t), 0.0])


def still(_t):
    return BALL, np.zeros(3)


class World:
    """Reference + a hand that obeys the commander's PD law (no filter) + ideal perception of the visible surface."""

    def __init__(self, balls=(), cfg=DeformConfig(), soft=0.0):
        self.circle, self.cfg, self.balls, self.t = CircularPath(CENTRE, 0.25, 'yz'), cfg, balls, 0.0
        self.store = ObstacleStore(cfg)
        self.f = PathDeformer(cfg, self.store, lambda x: self.circle.position(x).copy(), RATE, ArmProxy(*ARM))
        self.path = DeformedPath(self.circle, 0.0, self.f)
        self.hand, self.v, self.frozen, self.perceive, self.H, self.X = self.circle.position(0.0).copy(), np.zeros(3), False, True, [], []
        self.ph = PacedPhase(RATE, soft, cfg, self.f, 0.0, lambda s: np.array(self.path.position(s)), lambda: self.hand,
                             lambda: self.t)

    def gap(self, p):
        return min((float(np.linalg.norm(p + HAND - b(self.t)[0], axis=1).min()) - 0.1 for b in self.balls),
                   default=math.inf)

    def step(self, n=1):
        for _ in range(n):
            self.t += DT
            if self.perceive:
                o, v, ids = [], [], []
                for i, b in enumerate(self.balls):
                    c, vel = b(self.t)
                    u = (c - self.store.cam) / np.linalg.norm(c - self.store.cam)
                    o, v, ids = o + [c - 0.05 * u], v + [vel], ids + [i + 1]
                self.store.update(self.t, o, v, [OFF] * len(o), [50] * len(o), ids, HAND, self.gap(self.hand),
                                  on_path=self.ph.err < 0.04)
            out = self.ph.step(DT)
            p, vd, ad = (np.array(x) for x in (self.path.position(out[0]), self.path.velocity(*out[:2]),
                                                self.path.acceleration(*out)))
            if not self.frozen:
                self.v = self.v + DT * (ad + 20 * (p - self.hand) + 9 * (vd - self.v))
                self.hand = self.hand + DT * self.v
            self.H.append((self.t, self.ph.state, *out, self.gap(self.hand),
                           float(np.linalg.norm(p - self.circle.position(out[0])))))
            self.X.append(p)
        return self

    @property
    def h(self):
        return np.array(self.H)


@pytest.mark.parametrize('soft', [0.0, 2.5])
def test_no_obstacle_is_bit_identical_to_the_shipped_reference(soft):
    w, ref, circle = World(soft=soft).step(1300), LinearTimingLaw(RATE, soft), CircularPath(CENTRE, 0.25, 'yz')
    for row, x in zip(w.H, w.X):
        s = ref.step(DT)
        assert tuple(row[2:5]) == s and np.array_equal(x, circle.position(s[0]))


def test_still_ball_the_reference_goes_around_without_stopping_or_jumping():
    w = World([still]).step(3000)
    h, X = w.h, np.array(w.X)
    assert h[:, 5].min() > 0.12                                     # hand gap, no filter at all
    # ~5 laps in 30 s; the elastic detour bends more than one straight shift, so it is paced slower
    assert h[-1, 2] > 4.0 and not (h[:, 1] == WAIT).any()
    assert np.all(np.diff(h[:, 2]) >= 0.0)                          # the phase never goes back
    assert np.linalg.norm(np.diff(X, axis=0), axis=1).max() < 0.9 * DT        # [m/s] no jump (circle: 0.26)
    assert w.f.n_switch == 0
    far = np.abs((h[:, 2] % 1.0) - 0.5) > 0.33                          # the blocked arc + the smoothing window
    assert h[far, 6].max() < 0.01                                   # the circle is untouched away from the ball


def test_moving_ball_keeps_one_side_and_the_gap():
    w = World([moving]).step(3000)
    h = w.h
    assert h[h[:, 0] > 1.0, 5].min() > 0.10
    assert w.f.n_switch <= 4 and h[-1, 2] > 3.5
    assert w.f.moving.e[0] < 0                    # the arm retreats, it does not reach over the ball


def in_front(t):
    """The moving ball of the combined cell: 20 cm in front of the circle."""
    return np.array([0.6, 0.35 * math.sin(W * t), 0.5]), np.array([0.0, 0.35 * W * math.cos(W * t), 0.0])


def test_open_detour_never_turns_to_the_opposite_side():
    w = World([still, moving], cfg=DeformConfig(mixed_range=0.0))
    e, a = [None, None], [0.0, 0.0]
    for _ in range(2500):
        w.step()
        for i, d in enumerate((w.f.still, w.f.moving)):
            if e[i] is not None and not np.array_equal(e[i], d.e) and a[i] > 0.1:
                assert float(e[i] @ d.e) > 0.0
            e[i], a[i] = (None if d.e is None else d.e.copy()), float(d._a.max())
    assert w.h[200:, 5].min() > 0.05                                # hand gap, no filter


def test_each_group_has_its_own_detour():
    w = World([still, in_front], cfg=DeformConfig(mixed_range=0.0)).step(3000)
    f = w.f
    assert f.still.e is not None and f.moving.e is not None and not np.array_equal(f.still.e, f.moving.e)
    assert np.linalg.norm(f.moving.T, axis=1).max() < 0.2           # a few cm back are enough for the ball in front
    assert w.h[200:, 5].min() > 0.10 and w.h[-1, 2] > 3.5


def test_velocity_and_acceleration_are_the_derivatives_of_the_path():
    w = World([still]).step(400)
    f, p = w.f, w.path
    f.V[:] = 0.0                                                    # frozen field: pure function of s
    h = 1.0 / f.N                                                   # D is piecewise linear on this grid
    for s in np.linspace(1.2, 1.8, 13) + 0.0011:
        num = (p.position(s + h) - p.position(s - h)) / (2 * h)
        np.testing.assert_allclose(p.velocity(s, 1.0), num, atol=0.01)
        np.testing.assert_allclose(p.velocity(s, RATE), np.asarray(p.velocity(s, 1.0)) * RATE, atol=1e-9)


def test_lagging_hand_stops_the_reference_and_the_stop_is_bounded():
    w = World([still]).step(250)
    w.frozen = True
    w.step(200)
    assert w.ph.state == WAIT and w.ph._s_dot < 0.02 * RATE
    s0 = w.ph.s
    w.step(int((w.cfg.wait_max_s + 2.0) / DT))
    assert w.ph.s - s0 > 0.05                                       # released at the creeping pace: no deadlock


def test_lost_perception_holds_the_reference():
    w = World([still]).step(250)
    w.perceive = False
    w.step(int(w.cfg.stale_s / DT) + 60)
    s0 = w.ph.s
    w.step(800)
    assert w.ph.s == s0


def test_detour_closes_when_the_ball_leaves():
    w = World([lambda t: still(t) if t < 5.0 else (np.array([0.4, 3.0, 0.45]), np.zeros(3))]).step(1400)
    assert not w.f.active and w.h[-1, 6] == 0.0 and w.ph.state == RUN
    assert (w.h[:, 1] == DETOUR).any()


def test_exit_distance_is_the_smallest_free_displacement():
    P, E = np.array([[0.0, 0, 0]]), np.array([[1.0, 0, 0], [0, 1, 0]])
    c, R = np.array([[0.1, 0, 0], [0.35, 0, 0]]), np.array([0.2, 0.1])
    a = exit_distance(P, E, np.zeros((1, 3)), c, R)
    assert a[0, 0] == pytest.approx(0.45) and a[1, 0] == pytest.approx(math.sqrt(0.2 ** 2 - 0.1 ** 2))
    assert (exit_distance(P + 5.0, E, np.zeros((1, 3)), c, R) == 0.0).all()


def test_smoothing_never_undercuts_the_requirement():
    a = np.clip(np.random.default_rng(0).normal(0, 0.2, 120), 0, None)
    assert (smooth_above(a, 5) >= a - 1e-12).all()


def test_directions_are_unit_and_distinct():
    E = directions()
    assert len(np.unique(E.round(6), axis=0)) == len(E) == 50
    np.testing.assert_allclose(np.linalg.norm(E, axis=1), 1.0)


def test_still_obstacles_outlive_moving_ones():
    cfg = DeformConfig()
    st = ObstacleStore(cfg)
    for k in range(40):
        t = 0.01 * k
        st.update(t, [BALL, BALL + [0, 0.5 + 0.3 * t, 0]], [np.zeros(3), [0, 0.3, 0]], [OFF] * 2, [50] * 2, [1, 2],
                  HAND, 1.0)
    assert len(st.spheres(t, False)[0]) >= 1 and len(st.spheres(t, True)[0]) >= 3
    assert st.spheres(t, True)[0][:, 1].min() > 0.1
    assert len(st.spheres(t + 1.0, False)[0]) >= 1 and len(st.spheres(t + 1.0, True)[0]) == 0
    assert len(st.spheres(t + cfg.still_memory_s + 0.1, False)[0]) == 0


def test_a_ghost_velocity_does_not_make_a_still_obstacle_move():
    """F-8-173: in cell D08 the still ball carried a velocity in 14 % of its entries and changed group for 5 s."""
    cfg = DeformConfig()
    st = ObstacleStore(cfg)
    for k in range(300):
        ghost = [0.0, 0.3 if k % 140 > 100 else 0.0, 0.0]
        st.update(0.01 * k, [BALL] * 2, [ghost] * 2, [OFF] * 2, [50] * 2, [7] * 2, HAND, 1.0)
        assert len(st.spheres(0.01 * k, True)[0]) == 0 and len(st.spheres(0.01 * k, False)[0]) == 1


def test_the_elastic_detour_hugs_the_ball():
    """It is clear of the ball and leaves the circle on a shorter arc than one straight shift."""
    P = np.array([CircularPath(CENTRE, 0.25, 'yz').position(k / 120).copy() for k in range(120)])
    c, R, e = BALL[None], np.array([0.265]), np.array([[0.5, 0.866, 0.0]])
    a = exit_distance(P, e, HAND, c, R)[0]
    D = relax(P, a[:, None] * e, HAND, c, R, 40)
    assert np.linalg.norm((P + D)[:, None] + HAND - BALL, axis=-1).min() > 0.264
    shift = smooth_above(a, 5)
    assert (np.linalg.norm(D, axis=1) > 0.05).sum() < 0.85 * (shift > 0.05).sum()
    assert np.linalg.norm(D, axis=1).mean() < 0.75 * shift.mean()


def test_still_detour_off_leaves_the_shipped_reference_for_a_still_ball():
    w, ref = World([still], cfg=DeformConfig(still_detour=0.0)).step(1300), LinearTimingLaw(RATE, 0.0)
    assert [tuple(r[2:5]) for r in w.H] == [ref.step(DT) for _ in range(1300)]
    assert w.h[:, 6].max() == 0.0
    w = World([moving], cfg=DeformConfig(still_detour=0.0)).step(1300)
    assert w.h[:, 6].max() > 0.1                                    # moving obstacles still get theirs


def test_points_seen_on_one_still_ball_give_one_centre():
    cfg, n = DeformConfig(), np.array([[0.6, 0.8, 0.0], [0.0, 0.6, 0.8], [0.4, 0.2, 0.894], [0.8, 0.5, 0.33]])
    st = ObstacleStore(cfg)
    for k in range(40):
        st.update(0.02 * k, [BALL + 0.05 * n[k % 4]], [np.zeros(3)], [OFF], [50], [3], HAND, 1.0)
    c, R = st.spheres(0.8, False)
    assert len(c) == 1 and np.linalg.norm(c[0] - BALL) < 0.015
    # furniture: points on a plane are not replaced by a ball
    st = ObstacleStore(cfg)
    for k in range(40):
        o = [0.4 + 0.035 * (k % 5), -0.3, 0.4 + 0.035 * (k % 3)]
        st.update(0.02 * k, [o], [np.zeros(3)], [OFF], [50], [4], HAND, 1.0)
    assert len(st.spheres(0.8, False)[0]) > 5


def test_the_elastic_detour_passes_beside_the_ball_not_across_the_circle():
    """Seen along the normal of its plane the circle is followed everywhere: the detour goes out of the plane."""
    P = np.array([CircularPath(CENTRE, 0.25, 'yz').position(k / 120).copy() for k in range(120)])
    n, e = np.array([1.0, 0.0, 0.0]), np.array([[-1.0, 0.0, 0.0]])
    a = exit_distance(P, e, HAND, BALL[None], np.array([0.265]))[0]
    D = relax(P, a[:, None] * e, HAND, BALL[None], np.array([0.265]), 40, n, 0.25, 0.05)
    front = np.linalg.norm((P[:, None] - (P + D)[None])[..., 1:], axis=-1).min(1)
    assert front.max() < 0.05 and np.linalg.norm((P + D)[:, None] + HAND - BALL, axis=-1).min() > 0.264


def test_a_moving_obstacle_near_the_path_closes_the_still_detour():
    """Still ball alone: detour. Still + moving: only the moving one shifts the path. Moving gone: detour again."""
    far = np.array([0.4, 3.0, 0.62]), np.zeros(3)
    w = World([still, lambda t: in_front(t) if 8.0 < t < 16.0 else far])
    w.step(790)
    assert not w.f.mixed and np.abs(w.f.still.T).max() > 0.2
    w.step(500)
    assert w.f.mixed and np.abs(w.f.still.T).max() < 0.01
    w.step(1100)                                                    # 8 s after the moving ball left (memory: 5 s)
    assert not w.f.mixed and np.abs(w.f.still.T).max() > 0.2
    assert np.linalg.norm(np.diff(np.array(w.X), axis=0), axis=1).max() < 0.9 * DT        # no jump at the changes
