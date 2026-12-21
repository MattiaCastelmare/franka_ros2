"""Deformed reference path (R9, 2026-12-14, opt-in): follow the circle AROUND an obstacle instead of skipping an arc.

R7 moved the target beyond the blocked arc and the hand took the chord through the circle. Here the phase stays
continuous and the PATH is displaced, only where it is blocked and only as much as needed:

    P_d(s) = P(s) + D(phi),   D(phi) = a_still(phi) e_still + a_moving(phi) e_moving

* Still and moving obstacles get one detour each. While an obstacle moves near the path only the moving detour is
  open (``mixed_range``); the filter alone then keeps the hand off a still obstacle.
* ``e`` is ONE direction per detour, chosen among 50 fixed directions: smallest detour, whole arm clear (hand control
  points exactly, forearm by a geometric proxy), away from the side the camera cannot see (F-8-171). Hysteresis and a
  dwell time keep it from flipping.
* ``a(phi)`` is the smallest displacement along e that takes every hand control point out of every inflated obstacle
  sphere, then smoothed from above (never below the required value).
* A still detour is then relaxed like an elastic band (``relax``): it hugs the obstacle instead of cutting straight
  across, and leaves the circle on a shorter arc (168 -> 132 deg for a ball on the path, R9 record).
* The applied field follows its target with a critically damped filter, so the reference has continuous velocity.
* The pace slows down when the hand lags, when the field is still opening ahead, when the detour bends sharply, and
  waits (bounded) when no direction is free.

DIRECTION AND TIMING ONLY, never safety: the CBF rows are untouched and remain the only guarantee. Obstacle model: the
camera sees a surface point o and nothing behind it, so the sphere centre is put BEHIND the point along the camera ray,
c = o + r_o u. ``off`` is the capsule radius + mask dilation that perception subtracted (|cp - o| - distance), hence the
perceived gap of a hand point h is |h - c| - r_o - off. Pure NumPy, no ROS.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Callable, Optional

import numpy as np

from franka_experiments.utils.timing_law import LinearTimingLaw, TimingLaw

RUN, WAIT, DETOUR = 0, 1, 3


@dataclass(frozen=True)
class DeformConfig:
    d_safe: float = 0.10            # [m] the filter's own d_safe
    margin: float = 0.0             # [m] perceived gap kept by the deformed path = d_safe + margin
    still_detour: float = 1.0       # 1 = still obstacles get a detour; 0 = the path ignores them (filter and TPPC only)
    mixed_range: float = 0.40       # [m] a moving obstacle this close to the path closes the still detour (0 = never)
    elastic_iters: int = 40         # relaxation of the still detour around the obstacle (0 = one straight shift)
    # Equal shrinking = shortest way round. k_out < k_in with plane_weight > 0 sends the hand BEHIND the obstacle: the
    # whole circle is followed seen from the front, but joint 4 folds to its limit and the hand sticks (F-8-175).
    elastic_in: float = 0.15        # shrink per step of the displacement in the plane of the path ...
    elastic_out: float = 0.15       # ... and across it
    plane_weight: float = 0.0       # [m] cost of a still direction lying in the plane of the path
    max_detour: float = 0.30        # [m] larger displacements count as "no way around"
    smooth: float = 0.045           # [cycles] half width of the smoothing window
    field_omega: float = 6.0        # [rad/s] filter that opens and closes the detour
    field_speed: float = 0.5        # [m/s] fastest change of the displacement
    release_speed: float = 0.5      # [m/s] the required displacement decays at most this fast (perception flicker)
    plan_period_s: float = 0.05     # [s] displacement along the current direction
    dwell_s: float = 1.0            # [s] minimum time between two changes of direction
    switch_gain: float = 0.10       # [m] a new direction must be better by this
    switch_gain_open: float = 0.50  # [m] ... by this while the hand is going round a still obstacle
    motion_memory_s: float = 5.0    # [s] an obstacle that moved is expected to move again for this long
    choice_horizon_s: float = 2.5   # [s] the direction is chosen on the whole sweep of a moving obstacle
    margin_behind: float = 0.015    # [m] extra gap when the hand passes behind the obstacle (perception optimistic)
    behind_weight: float = 0.25     # [m] cost of a direction pointing straight away from the camera, still obstacles
    behind_weight_moving: float = 0.05  # [m] ... moving obstacles: retreating is the only way out for the forearm
    inward_weight: float = 0.06     # [m] cost of a direction pointing to the centre of the path (cutting it)
    forearm_gap: float = 0.10       # [m] perceived forearm gap below which a direction is penalised
    forearm_block: float = 0.04     # [m] ... and below which the point counts as not passable
    err_lo: float = 0.04            # [m] hand lag: full pace below
    err_hi: float = 0.10            # [m] ... stopped above
    accel_max: float = 3.0          # [m/s^2] path acceleration that sets the pace on the detour
    speed_max: float = 0.45         # [m/s] ... and fastest reference on the detour (circle alone: 0.26)
    fit_tol: float = 0.015          # [m] still points that fit one sphere this well are one obstacle (0 = off)
    wait_max_s: float = 4.0         # [s] any stop is released after this ...
    creep: float = 0.3              # ... at this fraction of the nominal pace
    blocked_pace: float = 0.6       # pace where no displacement up to max_detour is enough (the filter is in charge)
    brake_s: float = 0.3            # [s] nominal pace -> 0 (and back)
    predict_s: float = 0.4          # [s] a moving obstacle also occupies where it will be within this time
    static_speed: float = 0.06      # [m/s] slower tracked obstacles are still
    moved_m: float = 0.06           # [m] ... and an obstacle is moving only if it went this far within 1 s
    min_frames: int = 8             # tracker frames before its velocity is trusted
    memory_s: float = 0.25          # [s] moving or untracked obstacles are kept this long
    still_memory_s: float = 5.0     # [s] confirmed still obstacles are kept this long after the last sight
    stale_s: float = 0.5            # [s] no message at all for this long -> hold
    obstacle_radius: float = 0.05   # [m] r_o
    min_obstacle_z: float = 0.05    # [m] base frame: the support plane is not an obstacle for the reference
    camera_x: float = 1.993         # [m] camera origin in the base frame (DIAG scene extrinsics)
    camera_y: float = 0.032
    camera_z: float = 1.080


class ArmProxy:
    """Forearm as a segment elbow -> wrist for a hand held at constant orientation: the elbow lies in the vertical
    plane through shoulder and wrist, upwards (what the commander's null-space posture task produces). Checked against
    the full kinematics on the deformed circle: 1-2 cm, mostly on the conservative side (R9 record)."""

    N = 7

    def __init__(self, shoulder, elbow, wrist, p_tcp, d_min: float = 0.0) -> None:
        self.d_min = float(d_min)               # [m] shoulder-wrist distance with the elbow folded to its limit
        self.s = np.asarray(shoulder, dtype=float)
        e, w = np.asarray(elbow, dtype=float), np.asarray(wrist, dtype=float)
        self.l1, self.l2 = float(np.linalg.norm(e - self.s)), float(np.linalg.norm(w - e))
        self.w0 = w - np.asarray(p_tcp, dtype=float)

    def forearm(self, p_tcp: np.ndarray):
        """(..., 3) TCP points -> ((..., N, 3) forearm points, (...) reach deficit [m], > 0 = too far or too close)."""
        W = p_tcp + self.w0
        d = W - self.s
        n = np.maximum(np.linalg.norm(d, axis=-1, keepdims=True), 0.1)
        u = d / n
        short = np.maximum(n[..., 0] - 0.95 * (self.l1 + self.l2), self.d_min - n[..., 0])
        n = np.minimum(n, self.l1 + self.l2 - 1e-3)
        x = (self.l1 ** 2 - self.l2 ** 2 + n ** 2) / (2.0 * n)
        h = np.sqrt(np.maximum(self.l1 ** 2 - x ** 2, 0.0))
        z = np.array([0.0, 0.0, 1.0]) - u * u[..., 2:3]
        z /= np.maximum(np.linalg.norm(z, axis=-1, keepdims=True), 1e-6)
        E = self.s + x * u + h * z
        t = np.linspace(0.0, 1.0, self.N)[:, None]
        return E[..., None, :] + (W - E)[..., None, :] * t, short


class ObstacleStore:
    """Obstacle spheres from the perception entries: short memory for moving ones, long for confirmed still ones."""

    VOXEL = 0.03
    TRAIL = 0.08
    NEAR_TRAIL = 0.12

    def __init__(self, cfg: DeformConfig) -> None:
        self.cfg = cfg
        self.cam = np.array([cfg.camera_x, cfg.camera_y, cfg.camera_z])
        self._recent: list = []         # (t, c, v, off, moving)
        self._moved: dict = {}          # track id -> last time it moved
        self._hist: dict = {}           # track id -> [(t, mean point)] of the last second
        self._still: dict = {}          # voxel -> [t, c, off, track id]
        self.hand: Optional[np.ndarray] = None
        self.t_last: Optional[float] = None
        self.hand_gap = math.inf
        self._trail: dict = {}          # coarse voxel -> (t, c, off): where moving obstacles have been (choice only)

    def update(self, t, o, v, off, frames, track_ids, hand_offsets, hand_gap, on_path=True) -> None:
        cfg = self.cfg
        if self.t_last is not None and t < self.t_last:
            # the clock went backwards
            self._recent, self._still, self._trail, self._moved, self._hist = [], {}, {}, {}, {}
        self.t_last, self.hand_gap = float(t), float(hand_gap)
        if len(hand_offsets) and (on_path or self.hand is None):
            self.hand = np.asarray(hand_offsets, dtype=float).reshape(-1, 3)
        moving = set()
        self._trail = {k: e for k, e in self._trail.items() if t - e[0] <= cfg.motion_memory_s}
        self._moved = {k: e for k, e in self._moved.items() if t - e <= cfg.motion_memory_s}
        went = self._displacement(float(t), o, track_ids)
        for oi, vi, di, fi, ti in zip(o, v, off, frames, track_ids):
            oi, vi = np.asarray(oi, dtype=float), np.asarray(vi, dtype=float)
            u = oi - self.cam
            c = oi + cfg.obstacle_radius * u / max(float(np.linalg.norm(u)), 1e-6)
            sure = ti and fi >= cfg.min_frames
            # the estimated velocity alone is not enough: a still ball gets a ghost one when another passes by (F-8-173)
            # ... except for a new track where nothing still was: waiting for its displacement would cost up to 1 s
            fast = sure and float(np.linalg.norm(vi)) >= cfg.static_speed and (
                went.get(ti, 0.0) >= cfg.moved_m
                or (t - self._hist[ti][0][0] < 0.6
                    and not any(np.linalg.norm(c - e[1]) < 2 * self.VOXEL for e in self._still.values())))
            if fast:
                # only a real displacement counts for the whole memory; a fast new track is on probation
                keep = float(t) if went.get(ti, 0.0) >= cfg.moved_m else float(t) - cfg.motion_memory_s + 0.3
                self._moved[ti] = max(keep, self._moved.get(ti, -math.inf))
                self._trail[tuple(np.round(c / self.TRAIL).astype(int))] = (float(t), c, float(di))
            # a track that moved is still a moving obstacle while it turns round; an untracked point is one only near
            # where a moving obstacle has just been
            mov = ti in self._moved if sure else any(
                np.linalg.norm(c - e[1]) < self.NEAR_TRAIL for e in self._trail.values())
            if mov:
                moving.add(ti)
            if sure and not mov:
                self._still[tuple(np.round(c / self.VOXEL).astype(int))] = [float(t), c, float(di), ti, oi]
            else:
                self._recent.append((float(t), c, vi if fast else np.zeros(3), float(di), mov))
        moving.discard(0)
        for k in [k for k, e in self._still.items() if e[3] in moving or t - e[0] > cfg.still_memory_s]:
            del self._still[k]

    def _displacement(self, t: float, o, track_ids) -> dict:
        """Track id -> distance covered by its mean point within the last second; a jump restarts the history."""
        pts: dict = {}
        for oi, ti in zip(o, track_ids):
            if ti:
                pts.setdefault(ti, []).append(oi)
        self._hist = {k: h for k, h in self._hist.items() if t - h[-1][0] <= 0.5}
        out = {}
        for ti, p in pts.items():
            m, h = np.mean(p, axis=0), self._hist.setdefault(ti, [])
            if h and np.linalg.norm(m - h[-1][1]) > 0.05 + 1.0 * (t - h[-1][0]):
                h.clear()                                           # identity swap, not motion
            h.append((t, m))
            while t - h[0][0] > 1.0:
                h.pop(0)
            out[ti] = float(np.linalg.norm(m - h[0][1]))
        return out

    def _still_centres(self, entries: list) -> list:
        """(centre, off) of the still obstacles. The hand sees a different point of the same ball from every side, and
        the centre guessed from one point is up to 6 cm wrong: the detour followed that wobble (F-8-174). Points that
        lie on ONE sphere of radius r_o are replaced by it, all others (furniture) keep one guess per point."""
        r_o, tol = self.cfg.obstacle_radius, self.cfg.fit_tol
        out, left = [], list(entries)
        while left:
            near = [np.linalg.norm(e[4] - left[0][4]) <= 2.0 * r_o + tol for e in left]
            grp, left = [e for e, n in zip(left, near) if n], [e for e, n in zip(left, near) if not n]
            O, c0 = np.array([e[4] for e in grp]), np.mean([e[1] for e in grp], axis=0)
            c = c0.copy()
            if tol > 0.0 and len(grp) > 1:
                for _ in range(8):                                  # Gauss-Newton, weak prior: behind the points
                    w = c - O
                    d = np.maximum(np.linalg.norm(w, axis=1), 1e-6)
                    J = w / d[:, None]
                    c = c - np.linalg.solve(J.T @ J + 0.05 * np.eye(3), J.T @ (d - r_o) + 0.05 * (c - c0))
                if np.abs(np.linalg.norm(c - O, axis=1) - r_o).max() <= tol:
                    out.append((c, max(e[2] for e in grp)))
                    continue
            out += [(e[1], e[2]) for e in grp]
        return out

    def moving_near(self, now: float, P: np.ndarray, reach: float) -> bool:
        """Did an obstacle move within *reach* of the path in the last motion_memory_s?"""
        c = [e[1] for e in self._trail.values() if now - e[0] <= self.cfg.motion_memory_s]
        return bool(c) and bool((np.linalg.norm(P[:, None] - np.array(c)[None], axis=-1) < reach).any())

    def spheres(self, now: float, moving: bool, horizon: Optional[float] = None):
        """(c (k,3), R0 (k,)) of the still or of the moving obstacles: centres and r_o + off. Moving ones count also
        where they will be; with *horizon* (choice of the direction) on their whole sweep and where they have been."""
        cfg = self.cfg
        self._recent = [e for e in self._recent if now - e[0] <= cfg.memory_s]
        best: dict = {}

        def add(c, off):
            k = tuple(np.round(c / self.VOXEL).astype(int))
            if k not in best or off > best[k][1]:
                best[k] = (c, off)
        if not moving:
            for c, off in self._still_centres([e for e in self._still.values() if now - e[0] <= cfg.still_memory_s]):
                add(c, off)
        elif horizon is not None:
            for t, c, off in self._trail.values():
                if now - t <= cfg.motion_memory_s:
                    add(c, off)
        T = cfg.predict_s if horizon is None else horizon
        for t, c, v, off, mov in self._recent:
            if mov != moving:
                continue
            c = c + v * max(now - t, 0.0)
            n = 2 if horizon is None else min(8, 1 + int(T * float(np.linalg.norm(v)) / 0.08))
            for tau in ((0.0,) if not v.any() else np.linspace(0.0, T, n + 1)):
                add(c + v * tau, off)
        if not best:
            return np.empty((0, 3)), np.empty(0)
        c, off = zip(*best.values())
        return np.array(c), np.array(off) + cfg.obstacle_radius


def directions() -> np.ndarray:
    """50 unit vectors: 24 azimuths in the horizontal plane, 12 at elevation -45 and 45 degrees, up and down."""
    out = [(0.0, 0.0, 1.0), (0.0, 0.0, -1.0)]
    for el, n in ((-math.pi / 4, 12), (0.0, 24), (math.pi / 4, 12)):
        az = np.arange(n) * 2.0 * math.pi / n
        out += [(math.cos(el) * math.cos(a), math.cos(el) * math.sin(a), math.sin(el)) for a in az]
    return np.array(out)


def exit_distance(P: np.ndarray, E: np.ndarray, hand: np.ndarray, c: np.ndarray, R: np.ndarray) -> np.ndarray:
    """(M, N): smallest a >= 0 such that P + a e is outside every sphere (c, R) for every hand offset."""
    w = c[None, :, None, :] - P[:, None, None, :] - hand[None, None, :, :]          # (N, k, m, 3)
    w = w.reshape(len(P), -1, 3)
    w2, R2 = (w * w).sum(-1), np.repeat(R, len(hand))[None] ** 2
    al = np.einsum('nqi,mi->mnq', w, E)                                             # (M, N, q)
    h2 = R2[None] - (w2[None] - al * al)
    h = np.sqrt(np.maximum(h2, 0.0))
    lo, hi = np.where(h2 > 0.0, al - h, np.inf), np.where(h2 > 0.0, al + h, -np.inf)
    a = np.zeros(al.shape[:2])
    for _ in range(12):                                                              # union of intervals from a = 0
        new = np.maximum(a, np.where(lo <= a[..., None] + 1e-9, hi, 0.0).max(-1))
        if np.array_equal(new, a):
            break
        a = new
    return a


def smooth_above(a: np.ndarray, w: int) -> np.ndarray:
    """Periodic max filter then Hann average over the same window: smooth and never below *a*."""
    n = 2 * w + 1
    ext = np.concatenate([a[-2 * w:], a, a[:2 * w]])
    k = np.hanning(n + 2)[1:-1]
    return np.convolve(np.lib.stride_tricks.sliding_window_view(ext, n).max(1), k / k.sum(), 'valid')


def smooth_vec(D: np.ndarray, w: int) -> np.ndarray:
    """Periodic Hann average of a (N, 3) field."""
    k = np.hanning(2 * w + 3)[1:-1]
    ext = np.concatenate([D[-w:], D, D[:w]])
    return np.stack([np.convolve(ext[:, j], k / k.sum(), 'valid') for j in range(3)], axis=1)


def push_out(P: np.ndarray, D: np.ndarray, hand: np.ndarray, c: np.ndarray, R: np.ndarray, iters: int = 6) -> np.ndarray:
    """Move every P + D out of the deepest sphere, along its surface normal, until the hand is clear."""
    rows = np.arange(len(P))
    for _ in range(iters):
        w = (P + D)[:, None, None] + hand[None, :, None] - c[None, None]
        d = np.maximum(np.linalg.norm(w, axis=-1), 1e-6)
        pen = (R - d).reshape(len(P), -1)
        k = pen.argmax(1)
        m = np.maximum(pen[rows, k], 0.0)
        if m.max() < 1e-4:
            break
        D = D + m[:, None] * (w / d[..., None]).reshape(len(P), -1, 3)[rows, k]
    return D


def relax(P, D, hand, c, R, iters: int, normal=np.zeros(3), k_in: float = 0.15, k_out: float = 0.15) -> np.ndarray:
    """Elastic band: shrink the displacement towards the path, keep it smooth, push it out of the spheres. Shrinking
    the part across the plane of the path (unit *normal*) less makes the hand pass beside the obstacle, not skip it."""
    for _ in range(iters):
        D = D + 0.35 * (0.5 * (np.roll(D, 1, 0) + np.roll(D, -1, 0)) - D)
        across = (D @ normal)[:, None] * normal
        D = (1.0 - k_out) * across + (1.0 - k_in) * (D - across)
        D = push_out(P, D, hand, c, R)
    return D


class Detour:
    """One displacement a(phi) e of a path given on a grid, away from one group of obstacles."""

    CHUNK = 10
    COARSE = 3                                     # the directions are compared on every third grid point

    def __init__(self, cfg: DeformConfig, store: ObstacleStore, arm: Optional[ArmProxy], E: np.ndarray, P: np.ndarray,
                 moving: bool, log: Callable[[str], None]) -> None:
        self.cfg, self.store, self.arm, self.E, self.moving, self._log = cfg, store, arm, E, moving, log
        self._w = max(1, int(round(cfg.smooth * len(P))))
        self._u_cam = P.mean(0) - store.cam
        self._u_cam /= np.linalg.norm(self._u_cam)
        self._out = P - P.mean(0)                  # unit outward radius of the closed path
        self._out /= np.maximum(np.linalg.norm(self._out, axis=1, keepdims=True), 1e-9)
        self.normal = np.linalg.svd(P - P.mean(0), full_matrices=False)[2][2]       # of the plane of the path
        self._a = np.zeros(len(P))                 # required displacement after the bounded release
        self.T = np.zeros_like(P)
        self.blocked = np.zeros(len(P), dtype=bool)
        self.e: Optional[np.ndarray] = None
        self.n_switch = 0
        self._t_switch = -math.inf
        self._job = None                           # comparison of the directions in progress: [c, R, costs, t]

    def _near(self, P, c, R):
        """Only spheres that can touch the hand at a path point or within the largest detour."""
        if not len(c):
            return c, R
        d = np.linalg.norm(P[:, None, None] + self.store.hand[None, :, None] - c[None, None], axis=-1)
        keep = d.min((0, 1)) < R + self.cfg.max_detour
        return c[keep], R[keep]

    def _forearm_gap(self, P, c, R0):
        F, short = self.arm.forearm(P)
        d = np.linalg.norm(F[..., None, :] - c, axis=-1) - R0
        return d.min((-1, -2)), short

    def _costs(self, P, E, c, R0, R):
        """Cost [m] of the directions E."""
        cfg = self.cfg
        a = exit_distance(P, E, self.store.hand, c, R)
        cost = a.mean(1) + 10.0 * np.maximum(a.max(1) - cfg.max_detour, 0.0)
        cost += (cfg.behind_weight_moving if self.moving else cfg.behind_weight) * np.maximum(E @ self._u_cam, 0.0)
        share = a / np.maximum(a.sum(1, keepdims=True), 1e-9)
        cost += cfg.inward_weight * np.maximum(-(share * (E @ self._out[::self.COARSE].T)).sum(1), 0.0)
        Q = P[None] + np.minimum(a, 0.6)[..., None] * E[:, None]
        if not self.moving:
            cost += cfg.plane_weight * np.sqrt(np.maximum(1.0 - (E @ self.normal) ** 2, 0.0))
        hit = a > 1e-6
        cost += 10.0 * np.where(hit, np.maximum(cfg.min_obstacle_z + cfg.d_safe + 0.03 - Q[..., 2], 0.0), 0.0).max(1)
        if self.arm is not None:
            g, short = self._forearm_gap(Q, c, R0)
            cost += 5.0 * np.where(hit, np.maximum(cfg.forearm_gap - g, 0.0) + np.maximum(short, 0.0), 0.0).max(1)
        return cost

    def plan(self, now: float, dt: float, P: np.ndarray, c: np.ndarray, R0: np.ndarray, own: np.ndarray) -> None:
        """Displacement of the path P away from the spheres (c, R0), only where those of the own group block it."""
        cfg = self.cfg
        a = np.zeros(len(P))
        self.blocked[:] = False
        R = R0 + cfg.d_safe + cfg.margin
        hit = exit_distance(P, self.E[:1], self.store.hand, c[own], R[own])[0] > 0.0 if own.any() else None
        if hit is not None and hit.any():
            self._choose(now, P)
            if self.e is not None:
                cn, Rn = self._near(P, c, R + cfg.margin_behind * max(float(self.e @ self._u_cam), 0.0))
                a = np.where(hit, exit_distance(P, self.e[None], self.store.hand, cn, Rn)[0], 0.0)
                self.blocked = a > cfg.max_detour
                a = np.minimum(a, cfg.max_detour)
                if self.arm is not None:
                    g, _ = self._forearm_gap(P + a[:, None] * self.e, c, R0)
                    self.blocked |= (g < cfg.forearm_block) & (a > 0.0)
        self._a = np.maximum(a, self._a - cfg.release_speed * max(dt, 0.0))
        if self.e is not None and cfg.elastic_iters > 0 and not self.moving and a.any():
            D = relax(P, a[:, None] * self.e, self.store.hand, cn, Rn, cfg.elastic_iters, self.normal,
                      cfg.elastic_in, cfg.elastic_out)
            hits = self.arm is not None and bool((self._forearm_gap(P + D, c, R0)[0] < cfg.forearm_block)[a > 0.0].any())
            if hits:                                                      # the straight shift is the one that was checked
                D = a[:, None] * self.e
            else:
                self.blocked = np.linalg.norm(D, axis=1) > cfg.max_detour
            self.T = smooth_vec(D, max(1, self._w // 2))
        elif self.e is not None:
            self.T = smooth_above(self._a, self._w)[:, None] * self.e if self._a.any() else np.zeros_like(P)

    def _choose(self, now: float, P: np.ndarray) -> None:
        """Pick e. While the detour is open a new direction must not oppose the old one: the field moves on the
        straight line between the two, and for an obtuse angle that line runs back through the obstacle."""
        cfg, P = self.cfg, P[::self.COARSE]
        free = self.e is None or float(self._a.max()) < 0.02              # no detour open: any direction is fine
        if free or self._job is None or now - self._job[3] > 0.5:         # stale data never decides
            # both groups: the way round a still obstacle must not lie on the route of a moving one
            (c1, r1), (c2, r2) = (self.store.spheres(now, m, cfg.choice_horizon_s) for m in (False, True))
            c, R = self._near(P, np.concatenate([c1, c2]), np.concatenate([r1, r2]) + cfg.d_safe + cfg.margin)
            if not len(c):
                return
            if len(c) > 20:                                               # bounded cost: the 20 nearest to the path
                k = np.argsort(np.linalg.norm(P[:, None] - c[None], axis=-1).min(0) - R)[:20]
                c, R = c[k], R[k]
            self._job = [c, R, [], now]
        c, R, done, _ = self._job
        n = len(self.E) if free else self.CHUNK                           # open detour: a few per call (2-3 ms)
        done.extend(self._costs(P, self.E[len(done):len(done) + n], c, R - cfg.d_safe - cfg.margin, R))
        if len(done) < len(self.E):
            return
        self._job, cost = None, np.array(done)
        if self.e is not None:
            same = self.E @ self.e
            if not free:
                cost = np.where(same > 0.0, cost, np.inf)
            i, cur = int(np.argmin(cost)), float(cost[int(np.argmax(same))])
            gain = cfg.switch_gain if self.moving else cfg.switch_gain_open
            if not free and (now - self._t_switch < cfg.dwell_s or cost[i] > cur - gain):
                return
            if np.array_equal(self.E[i], self.e):
                return
            self.n_switch += 1
        i = int(np.argmin(cost))
        self.e, self._t_switch = self.E[i].copy(), now
        self._log(f'{"moving" if self.moving else "still"} obstacle: detour direction [{self.e[0]:+.2f}, '
                  f'{self.e[1]:+.2f}, {self.e[2]:+.2f}] cost {cost[i]:.3f} m')


class PathDeformer:
    """Owns D(phi) on a periodic grid. ``plan`` (slow) sets the target, ``advance`` (every tick) moves the field."""

    N = 120

    def __init__(self, cfg: DeformConfig, store: ObstacleStore, cycle: Callable[[float], np.ndarray],
                 rate: float, arm: Optional[ArmProxy] = None, log: Optional[Callable[[str], None]] = None) -> None:
        self.cfg, self.store, self._rate = cfg, store, float(rate)
        self.P = np.array([np.array(cycle(x), dtype=float) for x in np.arange(self.N) / self.N])
        self.P1 = (np.roll(self.P, -1, 0) - np.roll(self.P, 1, 0)) * self.N / 2.0
        self.E = directions()
        self.D = np.zeros((self.N, 3))
        self.V = np.zeros((self.N, 3))
        self.T = np.zeros((self.N, 3))
        self.still, self.moving = (Detour(cfg, store, arm, self.E, self.P, m, log or (lambda _m: None))
                                   for m in (False, True))
        self.blocked = np.zeros(self.N, dtype=bool)
        self.active = self.mixed = False
        self._t_plan = -math.inf

    @property
    def n_switch(self) -> int:
        return self.still.n_switch + self.moving.n_switch

    def plan(self, now: float) -> None:
        if 0.0 <= now - self._t_plan < self.cfg.plan_period_s:
            return
        dt, self._t_plan = min(now - self._t_plan, 1.0), now
        if self.store.hand is None:
            return
        cs, Rs = self.store.spheres(now, False)
        cm, Rm = self.store.spheres(now, True)
        if self.cfg.still_detour > 0.0:
            # with a moving obstacle around, only that one moves the path: two detours at once were less smooth and
            # kept the hand less on the circle (R9 record, 4 runs each); the filter alone handles the still one
            self.mixed = self.store.moving_near(now, self.P, self.cfg.mixed_range)
            own = np.full(len(cs), not self.mixed)
            self.still.plan(now, dt, self.P, cs, Rs, own)
        # the second detour starts from the first and clears both groups
        self.moving.plan(now, dt, self.P + self.still.T, np.concatenate([cm, cs]), np.concatenate([Rm, Rs]),
                         np.arange(len(cm) + len(cs)) < len(cm))
        self.T = self.still.T + self.moving.T
        self.blocked = self.still.blocked | self.moving.blocked

    # ── field ───────────────────────────────────────────────────────────────────────────────────────────────────
    def advance(self, dt: float) -> None:
        if not self.active and not self.T.any():
            return
        self.active = True
        w = self.cfg.field_omega
        self.V += dt * (w * w * (self.T - self.D) - 2.0 * w * self.V)
        n = np.linalg.norm(self.V, axis=1, keepdims=True)
        self.V *= np.minimum(1.0, self.cfg.field_speed / np.maximum(n, 1e-9))
        self.D += dt * self.V
        h = 1.0 / self.N
        self.D1 = (np.roll(self.D, -1, 0) - np.roll(self.D, 1, 0)) / (2.0 * h)
        self.D2 = (np.roll(self.D, -1, 0) - 2.0 * self.D + np.roll(self.D, 1, 0)) / (h * h)
        if not self.T.any() and max(np.abs(self.D).max(), np.abs(self.V).max()) < 1e-4:
            self.D[:] = self.V[:] = 0.0
            self.active = False

    def at(self, field: np.ndarray, phi: float) -> np.ndarray:
        x = (phi % 1.0) * self.N
        i = int(x) % self.N
        f = x - int(x)
        return (1.0 - f) * field[i] + f * field[(i + 1) % self.N]

    def pace(self, phi: float):
        """(sigma in [0, 1], a blocked point is close) from the stretch just ahead."""
        if not self.active:
            return 1.0, False
        cfg = self.cfg
        i = (int(phi % 1.0 * self.N) + np.arange(-1, int(0.08 * self.N) + 1)) % self.N
        lack = float(np.linalg.norm(self.T[i] - self.D[i], axis=1).max())
        sigma = float(np.clip((0.10 - lack) / 0.07, 0.0, 1.0))
        bend = float(np.linalg.norm(self.D2[i], axis=1).max()) * self._rate ** 2
        v = float(np.linalg.norm(self.P1[i] + self.D1[i], axis=1).max()) * self._rate
        return (min(sigma, math.sqrt(cfg.accel_max / max(bend, cfg.accel_max)), cfg.speed_max / max(v, cfg.speed_max)),
                bool(self.blocked[i].any()))


class DeformedPath:
    """P(s) + D(phi) with the GeometricPath evaluation interface; the detour fades in over the end of the lead-in."""

    FADE = 0.15

    def __init__(self, base, span: float, deformer: PathDeformer) -> None:
        self.base, self.span, self.f = base, float(span), deformer

    def _ramp(self, s: float):
        x = (s - self.span + self.FADE) / self.FADE
        return (0.0, 0.0) if x <= 0.0 else (1.0, 0.0) if x >= 1.0 else (x * x * (3 - 2 * x), 6 * x * (1 - x) / self.FADE)

    def position(self, s: float) -> np.ndarray:
        p = self.base.position(s)
        return p if not self.f.active else p + self._ramp(s)[0] * self.f.at(self.f.D, s - self.span)

    def velocity(self, s: float, s_dot: float) -> np.ndarray:
        v = self.base.velocity(s, s_dot)
        if not self.f.active:
            return v
        w, dw = self._ramp(s)
        f, phi = self.f, s - self.span
        return v + w * (f.at(f.D1, phi) * s_dot + f.at(f.V, phi)) + dw * s_dot * f.at(f.D, phi)

    def acceleration(self, s: float, s_dot: float, s_ddot: float) -> np.ndarray:
        a = self.base.acceleration(s, s_dot, s_ddot)
        if not self.f.active:
            return a
        f, phi = self.f, s - self.span
        return a + self._ramp(s)[0] * (f.at(f.D2, phi) * s_dot ** 2 + f.at(f.D1, phi) * s_ddot)

    def __getattr__(self, name):                         # tangent(), ... of the geometric path
        return getattr(self.__dict__['base'], name)


class PacedPhase(TimingLaw):
    """Phase that never jumps and never goes back: nominal rate times the pace. Bit-identical to LinearTimingLaw until
    the first slow-down."""

    def __init__(self, rate: float, soft_start_s: float, cfg: DeformConfig, deformer: PathDeformer, span: float,
                 point: Callable[[float], np.ndarray], hand: Callable[[], np.ndarray], clock: Callable[[], float],
                 log: Optional[Callable[[str], None]] = None) -> None:
        super().__init__()
        self._rate, self._law, self.cfg, self.f = float(rate), LinearTimingLaw(rate, soft_start_s), cfg, deformer
        self._span, self._point, self._hand, self._clock = float(span), point, hand, clock
        self._log = log or (lambda _m: None)
        self.reset(0.0)

    def reset(self, s0: float = 0.0) -> None:
        super().reset(s0)
        self._law.reset(s0)
        self._pure, self.state, self.err, self.sigma = True, RUN, 0.0, 1.0
        self._t_slow: Optional[float] = None
        self.n_wait, self.amp = 0, 0.0

    def step(self, dt: float):
        cfg, now, f = self.cfg, self._clock(), self.f
        f.plan(now)
        f.advance(dt)
        self.err = float(np.linalg.norm(self._point(self._s) - self._hand()))
        st = f.store
        sigma, blocked = f.pace(self._s - self._span) if self._s > self._span - DeformedPath.FADE else (1.0, False)
        if f.active or (not self._pure and cfg.still_detour > 0.0):
            sigma = min(sigma, float(np.clip((cfg.err_hi - self.err) / (cfg.err_hi - cfg.err_lo), 0.0, 1.0)))
        if blocked:
            sigma = min(sigma, cfg.blocked_pace)
        # every stop is released after wait_max_s, at a creeping pace (an unbounded one is the 4d4d450 deadlock)
        if sigma >= cfg.creep:
            self._t_slow = None
        elif self._t_slow is None:
            self._t_slow = now
        elif now - self._t_slow > cfg.wait_max_s:
            sigma = cfg.creep
        if st.t_last is not None and now - st.t_last > cfg.stale_s:
            sigma = 0.0                                                 # perception lost: hold, no release
        self.sigma = sigma
        if self._pure and sigma >= 1.0:
            self._s, self._s_dot, s_ddot = self._law.step(dt)
        else:
            self._pure = False
            acc, v0 = self._rate / cfg.brake_s, self._s_dot
            v = float(np.clip(self._rate * sigma, v0 - acc * dt, v0 + acc * dt))
            s_ddot = (v - v0) / dt if dt > 0.0 else 0.0
            self._s_dot = v
            self._s += v * dt
        wait = self._s_dot < 0.05 * self._rate and not self._pure
        amp = float(np.linalg.norm(f.at(f.D, self._s - self._span))) if f.active else 0.0
        state = WAIT if wait else DETOUR if amp > 0.02 else RUN
        if state != self.state:
            self.n_wait += state == WAIT
            self._log(f'reference {("RUN", "WAIT", "", "DETOUR")[self.state]} -> '
                      f'{("RUN", "WAIT", "", "DETOUR")[state]} s={self._s:.3f} detour={amp:.3f} m '
                      f'hand error={self.err:.3f} m pace={sigma:.2f} blocked={blocked}')
            self.state = state
        self.amp = amp
        return self._s, self._s_dot, s_ddot
