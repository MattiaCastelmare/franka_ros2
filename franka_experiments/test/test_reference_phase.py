"""R7: the obstacle-aware phase law (utils/reference_phase.py). Pure Python, no ROS graph."""
import math
from types import SimpleNamespace as NS

import numpy as np
import pytest

from franka_experiments.utils import tppc
from franka_experiments.utils.reference_phase import (
    RUN, SKIP, WAIT, ObstacleAwarePhase, ObstacleSet, RefPhaseConfig, clearance, entries_from_links,
)
from franka_experiments.utils.timing_law import LinearTimingLaw
from franka_experiments.utils.trajectory import CircularPath

RATE, DT = 1.0 / 6.0, 0.01
CENTRE = np.array([0.4, 0.0, 0.45])
BALL = np.array([0.40, -0.25, 0.45])                # on the circle at s = 0.5
HAND = np.array([[0.0, 0.0, 0.0], [0.0, 0.0, 0.13]])
OFF = 0.05                                          # capsule radius, no dilation


class World:
    """The phase law, a first-order hand and a ball; *gap_floor* keeps the hand out of the ball like the CBF does."""

    def __init__(self, cfg=RefPhaseConfig(), soft=0.0, ball=None, vel=None, frames=100, follow=True):
        self.circle = CircularPath(CENTRE, 0.25, 'yz')
        self.t, self.cfg = 0.0, cfg
        self.ball, self.vel, self.frames = ball, vel or (lambda t: np.zeros(3)), frames
        self.obs = ObstacleSet(cfg.memory_s)
        self.hand, self.follow, self.perceive, self.log = self.P(0.0), follow, True, []
        self.ph = ObstacleAwarePhase(RATE, soft, cfg, self.obs, path=lambda s: np.array([self.P(x) for x in s]),
                                     hand=lambda: self.hand, clock=lambda: self.t, log=self.log.append)
        self.H = []

    def P(self, s):
        return self.circle.position(float(s)).copy()

    def gap_at(self, p):
        return (math.inf if self.ball is None
                else float(np.linalg.norm(p + HAND - self.ball(self.t), axis=1).min()) - OFF - self.cfg.obstacle_radius)

    def step(self, n=1):
        for _ in range(n):
            self.t += DT
            if self.perceive:
                if self.ball is None:
                    self.obs.update(self.t, [], [], [], [], [], HAND, math.inf)
                else:
                    d = self.hand + HAND - self.ball(self.t)
                    nn = d / np.linalg.norm(d, axis=1)[:, None]
                    self.obs.update(self.t, self.ball(self.t) + self.cfg.obstacle_radius * nn, nn,
                                    np.tile(self.vel(self.t), (2, 1)), [OFF] * 2, [self.frames] * 2, HAND,
                                    self.gap_at(self.hand))
            s, sd, sdd = self.ph.step(DT)
            if self.follow:
                self.hand = self.hand + np.clip((self.P(s) - self.hand) * 10.0 * DT, -0.006, 0.006)
            self.H.append((self.t, self.ph.state, s, sd, sdd, self.gap_at(self.P(s))))
        return self

    @property
    def h(self):
        return np.array(self.H)


@pytest.mark.parametrize('soft', [0.0, 2.5])
def test_no_obstacle_is_bit_identical_to_the_shipped_law(soft):
    w, ref = World(soft=soft).step(1500), LinearTimingLaw(RATE, soft)
    assert [tuple(r[2:5]) for r in w.H] == [ref.step(DT) for _ in range(1500)]
    assert w.ph.counts == dict(wait=0, skip=0, resume=0)


def test_far_obstacle_does_not_touch_the_phase():
    w = World(ball=lambda t: np.array([1.0, 0.6, 0.45])).step(1300)
    assert (w.h[:, 1] == RUN).all() and w.ph.s == pytest.approx(13.0 * RATE)


def test_static_ball_stop_wait_skip_and_resume():
    w = World(ball=lambda t: BALL).step(3000)
    h, cfg = w.h, w.cfg
    seq = [int(a) for a, b in zip(h[1:, 1], h[:-1, 1]) if a != b][:3]
    assert seq == [WAIT, SKIP, RUN]
    i_wait, i_skip = (int(np.flatnonzero(h[:, 1] == k)[0]) for k in (WAIT, SKIP))
    assert h[i_wait, 2] < 0.5                                              # stopped before the ball
    assert h[i_skip, 0] - h[i_wait, 0] == pytest.approx(cfg.static_s, abs=0.05)
    assert (h[i_wait:i_skip, 2] == h[i_wait, 2]).all()                     # frozen while waiting
    assert 0.5 < h[i_skip, 2] < 1.0                                        # forward, beyond the ball, same lap
    assert h[:, 5].min() >= cfg.d_safe + cfg.block_margin - 1e-3           # the reference is NEVER in the occupied arc
    assert w.ph.s > 2.0                                                    # and it keeps lapping


def test_moving_ball_resume_from_the_same_point():
    # crosses the circle near s = 0.5 between t = 2 and 4 s, then leaves
    ball = lambda t: BALL + np.array([0.0, -0.6 + 0.3 * min(t, 8.0), 0.0]) if t < 3.0 else BALL + [0.8 * (t - 3.0), 0.3, 0.0]
    vel = lambda t: np.array([0.0, 0.3, 0.0]) if t < 3.0 else np.array([0.8, 0.0, 0.0])
    w = World(ball=ball, vel=vel).step(1200)
    h = w.h
    assert w.ph.counts['wait'] >= 1 and w.ph.counts['skip'] == 0
    s = h[:, 2]
    assert np.all(np.diff(s) >= 0.0) and np.diff(s).max() <= RATE * DT + 1e-12     # no jump: resumes where it stopped


def test_moving_blocker_is_skipped_after_wait_max():
    vel = lambda t: np.array([0.0, 0.0, 0.2 * math.cos(4.0 * t)])
    w = World(ball=lambda t: BALL + [0, 0, 0.05 * math.sin(4.0 * t)], vel=vel).step(2500)
    h = w.h
    i_wait, i_skip = (int(np.flatnonzero(h[:, 1] == k)[0]) for k in (WAIT, SKIP))
    assert h[i_skip, 0] - h[i_wait, 0] > 1.5                               # it is not taken for a still obstacle


def test_untracked_still_ball_is_recognised_by_displacement():
    w = World(ball=lambda t: BALL, frames=0).step(1500)
    assert w.ph.counts['skip'] >= 1


def test_reference_derivatives_are_consistent_and_bounded_except_at_the_jump():
    w = World(ball=lambda t: BALL).step(3000)
    s, sd, sdd, st = w.h[:, 2], w.h[:, 3], w.h[:, 4], w.h[:, 1]
    run = (st[1:] == RUN) & (st[:-1] == RUN)
    np.testing.assert_allclose(np.diff(s)[run], sd[1:][run] * DT, atol=1e-12)
    np.testing.assert_allclose(np.diff(sd)[run], sdd[1:][run] * DT, atol=1e-12)
    assert np.abs(sdd).max() <= 2.0 * RATE / w.cfg.brake_s + 1e-9
    assert (sd >= 0.0).all() and sd.max() <= RATE + 1e-12


def test_late_resume_when_the_hand_does_not_come_back():
    w = World(ball=lambda t: BALL if t < 3.0 else np.array([2.0, 0, 0.45])).step(250)
    assert w.ph.state == WAIT
    w.follow, w.hand = False, w.hand + [0.2, 0, 0]
    w.step(int((0.5 + w.cfg.rejoin_max_s + 0.4) / DT))
    assert w.ph.state == RUN and w.ph.counts['skip'] == 0                  # bounded, not parked for ever


def test_unreached_target_moves_on():
    w = World(ball=lambda t: BALL, follow=True).step(200)
    w.step(150)
    while w.ph.state != SKIP:
        w.step()
    s0, w.follow = w.ph.s, False
    w.hand = w.P(0.2)
    w.step(int(w.cfg.skip_max_s / DT) + 5)
    assert w.ph.state == SKIP
    assert 0.0 < w.ph.s - s0 < 0.1             # the NEXT free point, not the one after the ball a lap later (R03)


def test_lost_perception_holds_and_empty_message_does_not():
    w = World().step(300)
    w.perceive = False
    w.step(200)
    s = w.ph.s
    w.step(1000)
    assert w.ph.state == WAIT and w.ph.s == s and w.ph.counts['skip'] == 0
    w.perceive = True
    w.step(100)
    assert w.ph.state == RUN and w.ph.s > s


def test_never_received_perception_runs_on_time():
    w = World()
    w.perceive = False
    assert w.step(1000).ph.s == pytest.approx(10.0 * RATE)


def test_hysteresis_band_is_not_a_deadlock():
    """Still obstacle whose clearance along the whole path stays between the two thresholds."""
    cfg = RefPhaseConfig()
    need = cfg.d_safe + 0.5 * (cfg.block_margin + cfg.clear_margin) + OFF + cfg.obstacle_radius
    w = World(ball=lambda t: BALL + [need, 0.0, 0.0])
    w.ph._pure = False
    w.ph._go(WAIT, 0.0, 'test')
    w.step(1500)
    assert w.ph.s > 1.0


def test_nothing_free_holds_and_says_so():
    w = World(cfg=RefPhaseConfig(block_margin=0.60, clear_margin=0.65), ball=lambda t: BALL).step(1500)
    assert w.ph.state == WAIT and any('no free point' in m for m in w.log)


def test_clearance_equals_the_measured_gap_at_the_hand():
    c, _ = clearance(np.array([[0.1, 0.2, 0.3]]), np.zeros(1), np.zeros((1, 3)),
                     np.array([[0.5, 0.2, 0.3]]), np.zeros((1, 3)), np.array([0.07]), 0.05)
    assert c[0] == pytest.approx(0.4 - 0.05 - 0.07)


def _link(name, pr, ph, d, valid=True, tid=1, frames=20, v=(0.0, 0.0, 0.0)):
    p = lambda a: NS(x=a[0], y=a[1], z=a[2])
    return NS(robot_link_name=name, closest_point_robot=p(pr), closest_point_human=p(ph), distance=d, valid=valid,
              track_id=tid, frames_seen=frames, obstacle_velocity=p(v))


def test_entries_drop_table_held_and_invalid():
    hand = ('fr3_link8',)
    links = [_link('fr3_link8', (0.4, 0, 0.5), (0.4, -0.3, 0.5), 0.2),
             _link('fr3_link4', (0.1, 0, 0.5), (0.4, -0.3, 0.5), 0.3, tid=0),
             _link('fr3_link8', (0.4, 0, 0.2), (0.4, 0, 0.0), 0.11),              # table: offset yes, obstacle no
             _link('fr3_link8', (0.4, 0, 0.6), (0.0, 0.0, 0.0), 0.05),            # held entry (F-2-11)
             _link('fr3_link8', (0.4, 0, 0.7), (0.4, 0, 0.8), 0.01, valid=False)]
    o, n, v, off, fr, offsets, gap = entries_from_links(links, np.array([0.4, 0, 0.4]), hand, 0.05)
    assert len(o) == 2 and fr == [20, 0] and gap == pytest.approx(0.2)
    assert len(offsets) == 3 and off[0] == pytest.approx(0.1)


def test_tppc_preview_of_a_parked_target_sees_the_ball_in_between():
    """SKIP publishes a constant preview P(s_exit): predict_conflict must still find the ball on the hand->exit chord
    and give the exit as its goal, or TPPC would not circumvent (the filter is unchanged by R7)."""
    c = CircularPath(CENTRE, 0.25, 'yz')
    p, exit_ = c.position(0.28).copy(), c.position(0.78).copy()
    ball = 0.5 * (p + exit_) + np.array([0.03, 0.0, 0.0])
    n = (p - ball) / np.linalg.norm(p - ball)
    tau = np.linspace(0.15, 1.5, 10)
    prev = dict(stamp=0.0, p_ee=p, tau=tau, P=np.tile(exit_, (10, 1)))
    h_hat, k, goal = tppc.predict_conflict(prev, p, ball + 0.05 * n, n, np.zeros(3), 0.05, OFF, 0.10, 0.10)
    assert h_hat < 0.0 and k == 0
    np.testing.assert_allclose(goal, exit_ - ball, atol=1e-12)


def test_hysteresis_order_is_enforced():
    with pytest.raises(ValueError):
        World(cfg=RefPhaseConfig(block_margin=0.05, clear_margin=0.05))
