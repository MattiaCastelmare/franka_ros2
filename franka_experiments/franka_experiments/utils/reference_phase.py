"""Obstacle-aware phase law (R7, 2026-12-14, opt-in): the reference waits for an obstacle and skips a blocked arc.

The shipped commander advances its phase with time, also while the filter holds the arm away from the path, so the
reference runs ahead and the arm cuts through the circle to rejoin it. This law is a drop-in
:class:`~franka_experiments.utils.timing_law.TimingLaw` (``step(dt) -> (s, s_dot, s_ddot)``) with three states:

  RUN   nominal phase rate. Brakes (bounded |s_ddot|) so as to STOP BEFORE the first point of the path that is
        predicted occupied inside the look-ahead, or at once if an obstacle is already close to the hand.
  WAIT  s frozen. Back to RUN, from the same s, when the path ahead is free and the hand is back on P(s). If the
        blocking obstacle has been still for ``static_s`` (or after ``wait_max_s``) -> SKIP.
  SKIP  s jumps FORWARD to the first free point beyond the blocked arc and stays there until the hand arrives. The
        arm gets around the obstacle by itself (CBF + TPPC); the reference never lies inside the obstacle.

Every wait is bounded (``rejoin_max_s``, ``wait_max_s``, ``skip_max_s``): an error-driven governor without a release
is the deadlock reverted in 4d4d450. The only unbounded hold is "nothing on the whole path is free".

Clearance model (DIRECTION AND TIMING ONLY, never safety: the CBF rows are untouched). Same local sphere and rigid
hand translation as ``utils/tppc.py::predict_conflict``. For a hand control point i with offset r_i = cp_i - p_ee and
an obstacle entry j (closest point o_j, normal n_j, velocity v_j, offset_j = |cp - o| - distance):

    C(s, tau) = min_ij | P(s) + r_i - (o_j - r_o n_j + v_j (age_j + tau)) | - r_o - offset_j      [m]

so at the current hand position C equals the perceived surface gap the CBF uses (perception already subtracts the
capsule radius and a depth-dependent dilation, about 5 cm in the DIAG scene). The support plane is NOT an obstacle for
the reference (``min_obstacle_z``): at the bottom of the shipped circle the table reads 0.11 m, and a reference that
waited for it would stop on every lap of an empty scene. The CBF keeps its table rows. Pure NumPy, no ROS.
"""

from __future__ import annotations

import math
from collections import deque
from dataclasses import dataclass
from typing import Callable, Optional

import numpy as np

from franka_experiments.utils.timing_law import LinearTimingLaw, TimingLaw

RUN, WAIT, SKIP = 0, 1, 2
STATE_NAMES = ('RUN', 'WAIT', 'SKIP')


@dataclass(frozen=True)
class RefPhaseConfig:
    d_safe: float = 0.10            # [m] the filter's own d_safe
    block_margin: float = 0.03      # [m] occupied: C < d_safe + block_margin
    clear_margin: float = 0.05      # [m] free:     C > d_safe + clear_margin (hysteresis)
    near_margin: float = 0.02       # [m] obstacle "at the hand": measured hand gap < d_safe + near_margin
    lookahead_s: float = 1.5        # [s] of nominal motion checked ahead
    stop_buffer: float = 0.02       # [cycles] stop this far before the first occupied point
    brake_s: float = 0.4            # [s] nominal rate -> 0 (and back)
    static_s: float = 1.0           # [s] blocker still for this long -> SKIP
    static_speed: float = 0.06      # [m/s] tracked obstacle slower than this = still
    static_disp: float = 0.03       # [m] untracked obstacle: displacement below this = still
    min_frames: int = 8             # tracker frames before its velocity is trusted
    wait_max_s: float = 4.0         # [s] a blocker that keeps moving on the path is skipped after this
    rejoin_tol: float = 0.05        # [m] hand "on" P(s)
    rejoin_max_s: float = 3.0       # [s] path free but hand not back: resume anyway
    skip_max_s: float = 5.0         # [s] target not reached: try the next free point
    skip_free_arc: float = 0.04     # [cycles] the path must stay free this far beyond the target
    memory_s: float = 0.25          # [s] obstacle entries kept this long (perception flicker)
    stale_s: float = 0.5            # [s] no message at all for this long -> hold
    obstacle_radius: float = 0.05   # [m] r_o of the sphere model
    min_obstacle_z: float = 0.05    # [m] base frame: points below are the support plane, ignored by the reference


def entries_from_links(links, p_ee: np.ndarray, hand_links, min_obstacle_z: float, with_tracks: bool = False):
    """``MultiLinkDistance.links`` -> the arguments of :meth:`ObstacleSet.update` after the stamp.

    (o, n, v, off, frames, hand_offsets, hand_gap). Every valid entry is an obstacle point, whichever link measured it;
    only the entries of *hand_links* (rigid with the EE) give control-point offsets and the measured hand gap.
    *with_tracks* appends the list of track ids (0 = untracked), for R9."""
    o, n, v, off, fr, hand, gap, ids = [], [], [], [], [], {}, math.inf, []
    for ld in links:
        if not ld.valid:
            continue
        pr = np.array((ld.closest_point_robot.x, ld.closest_point_robot.y, ld.closest_point_robot.z))
        ph = np.array((ld.closest_point_human.x, ld.closest_point_human.y, ld.closest_point_human.z))
        is_hand = ld.robot_link_name in hand_links
        if is_hand:
            hand[tuple(np.round(pr, 4))] = pr - p_ee
        d_ctr = float(np.linalg.norm(pr - ph))
        # (0, 0, 0) is the held entry that carries no obstacle point (F-2-11)
        if d_ctr < 1e-6 or ph[2] < min_obstacle_z or not np.isfinite(d_ctr + ld.distance) or not ph.any():
            continue
        o.append(ph)
        n.append((pr - ph) / d_ctr)
        v.append((ld.obstacle_velocity.x, ld.obstacle_velocity.y, ld.obstacle_velocity.z))
        off.append(d_ctr - float(ld.distance))
        fr.append(int(ld.frames_seen) if ld.track_id else 0)
        ids.append(int(ld.track_id))
        if is_hand:
            gap = min(gap, float(ld.distance))
    out = (o, n, v, off, fr, list(hand.values()), gap)
    return out + (ids,) if with_tracks else out


class ObstacleSet:
    """Obstacle entries of the last ``memory_s`` seconds and the hand control-point offsets."""

    def __init__(self, memory_s: float) -> None:
        self._mem = float(memory_s)
        self._msgs: deque = deque()
        self.hand_offsets: Optional[np.ndarray] = None     # (m, 3) cp_i - p_ee
        self.t_last: Optional[float] = None
        self.hand_gap = math.inf                            # [m] smallest measured hand gap of the last message

    def update(self, t: float, o, n, v, off, frames, hand_offsets, hand_gap: float, on_path: bool = True) -> None:
        """One perception message. Arrays (k, 3), (k, 3), (k, 3), (k,), (k,); k = 0 means nothing is near.

        The hand offsets are refreshed only with *on_path*: during an evasion the wrist tilts, and those offsets would
        not describe the hand AT a path point."""
        self.t_last = float(t)
        self.hand_gap = float(hand_gap)
        if len(hand_offsets) and (on_path or self.hand_offsets is None):
            self.hand_offsets = np.asarray(hand_offsets, dtype=float).reshape(-1, 3)
        # ~90 Hz messages are thinned to one per 50 ms plus the newest: bounded cost, same coverage in time
        if len(self._msgs) >= 2 and self._msgs[-1][0] - self._msgs[-2][0] < 0.05:
            self._msgs.pop()
        self._msgs.append((float(t), np.asarray(o, dtype=float).reshape(-1, 3),
                           np.asarray(n, dtype=float).reshape(-1, 3), np.asarray(v, dtype=float).reshape(-1, 3),
                           np.asarray(off, dtype=float).reshape(-1), np.asarray(frames, dtype=float).reshape(-1)))
        self._trim(self.t_last)

    def _trim(self, now: float) -> None:
        while self._msgs and (now - self._msgs[0][0] > self._mem or now < self._msgs[0][0]):
            self._msgs.popleft()

    def centres(self, now: float, r_o: float, min_frames: int):
        """(c (k,3) at *now*, v (k,3), off (k,), tracked (k,)); untrusted velocities are zeroed."""
        self._trim(now)
        msgs = [m for m in self._msgs if len(m[4])]
        if not msgs:
            e = np.empty((0, 3))
            return e, e, np.empty(0), np.empty(0, dtype=bool)
        age = np.concatenate([np.full(len(m[4]), max(now - m[0], 0.0)) for m in msgs])
        o, n, v, off, fr = (np.concatenate([m[i] for m in msgs]) for i in range(1, 6))
        tracked = fr >= min_frames
        v = np.where(tracked[:, None], v, 0.0)
        return o - r_o * n + v * age[:, None], v, off, tracked


def clearance(P: np.ndarray, tau: np.ndarray, hand: np.ndarray, c: np.ndarray, v: np.ndarray, off: np.ndarray,
              r_o: float):
    """C at the path points P (N,3) reached at times tau (N,) -> (C (N,), index of the closest obstacle (N,))."""
    N = len(P)
    if len(c) == 0 or len(hand) == 0:
        return np.full(N, math.inf), np.full(N, -1)
    G = P[:, None, :] + hand[None, :, :]                                # (N, m, 3)
    cc = c[None, :, :] + v[None, :, :] * tau[:, None, None]             # (N, k, 3)
    d = np.linalg.norm(G[:, :, None, :] - cc[:, None, :, :], axis=3).min(axis=1) - r_o - off[None, :]
    j = np.argmin(d, axis=1)
    return d[np.arange(N), j], j


class ObstacleAwarePhase(TimingLaw):
    """See the module docstring. *path* maps an array of phases (N,) to points (N, 3); *hand* returns p_ee (3,);
    *clock* returns the current time [s] on the clock of ``obstacles.update``."""

    N_AHEAD = 24        # samples of the look-ahead
    N_CYCLE = 180       # samples of one cycle in the search for a free point (2 degrees)

    def __init__(self, rate: float, soft_start_s: float, cfg: RefPhaseConfig, obstacles: ObstacleSet,
                 path: Callable[[np.ndarray], np.ndarray], hand: Callable[[], np.ndarray],
                 clock: Callable[[], float], log: Optional[Callable[[str], None]] = None) -> None:
        super().__init__()
        if not cfg.clear_margin > cfg.block_margin:
            raise ValueError('clear_margin must exceed block_margin (hysteresis)')
        self._rate = float(rate)
        self._law = LinearTimingLaw(rate, soft_start_s)
        self._acc = self._rate / max(cfg.brake_s, 1e-3)
        self.cfg, self.obs = cfg, obstacles
        self._path, self._hand, self._clock = path, hand, clock
        self._log = log or (lambda _m: None)
        self.reset(0.0)

    def reset(self, s0: float = 0.0) -> None:
        super().reset(s0)
        self._law.reset(s0)
        self._pure = True                # never constrained so far: the output IS LinearTimingLaw's
        self.state, self.reason = RUN, 'start'
        self._t_state = None
        self._still_since = None
        self._anchor = None
        self._free_since = None
        self._near_off_until = -math.inf
        self.s_hold = float(s0)          # where the reference stopped
        self.c_ahead = math.inf
        self.err = 0.0
        self.counts = dict(wait=0, skip=0, resume=0)

    # ── predicates ──────────────────────────────────────────────────────────────────────────────────────────────
    def _centres(self, now):
        return self.obs.centres(now, self.cfg.obstacle_radius, self.cfg.min_frames)

    def _clear(self, s_arr, tau, obs):
        c, v, off, _ = obs
        hand = self.obs.hand_offsets
        if hand is None:
            return np.full(len(s_arr), math.inf), np.full(len(s_arr), -1)
        return clearance(self._path(s_arr), tau, hand, c, v, off, self.cfg.obstacle_radius)

    def _ahead(self, obs):
        """(C, j, s_k) along the next ``lookahead_s`` of NOMINAL motion from s, the obstacle moving meanwhile."""
        tau = np.linspace(0.0, self.cfg.lookahead_s, self.N_AHEAD)
        s_k = self._s + self._rate * tau
        C, j = self._clear(s_k, tau, obs)
        return C, j, s_k

    def _is_still(self, now, obs, j) -> bool:
        """Has the blocking obstacle j been still for static_s? Keeps the timer."""
        c, v, _, tracked = obs
        if j < 0:
            self._still_since = None
            return False
        if tracked[j]:
            still = float(np.linalg.norm(v[j])) < self.cfg.static_speed
            self._anchor = c[j].copy()
        else:
            still = self._anchor is not None and float(np.linalg.norm(c[j] - self._anchor)) < self.cfg.static_disp
            if not still:
                self._anchor = c[j].copy()
        if not still:
            self._still_since = None
            return False
        if self._still_since is None:
            self._still_since = now
        return now - self._still_since >= self.cfg.static_s

    def _free_point(self, obs, s_from: float, beyond: bool = True) -> Optional[float]:
        """First free s at or after *s_from* (within one cycle), or None. With *beyond* (WAIT: the reference stands just
        BEFORE the blocked arc) the search starts at the first occupied point instead."""
        k = np.arange(self.N_CYCLE + 1)
        s = s_from + k / self.N_CYCLE
        need = self.cfg.d_safe + self.cfg.clear_margin
        # a moving obstacle must leave the point free now and during the look-ahead
        C = np.minimum(*(self._clear(s, np.full(len(s), t), obs)[0] for t in (0.0, self.cfg.lookahead_s)))
        C = np.minimum(C, self._clear(s, np.full(len(s), 0.5 * self.cfg.lookahead_s), obs)[0])
        occ = np.flatnonzero(C < self.cfg.d_safe + self.cfg.block_margin)
        start = int(occ[0]) if beyond and len(occ) else 0
        run = max(1, int(round(self.cfg.skip_free_arc * self.N_CYCLE)))
        free = C > need
        for i in range(start, len(s) - run):
            if free[i:i + run + 1].all():
                return float(s[i])
        return None

    def _go(self, state: int, now: float, reason: str) -> None:
        if state != self.state:
            self.counts[{RUN: 'resume', WAIT: 'wait', SKIP: 'skip'}[state]] += 1
            self._log(f'reference {STATE_NAMES[self.state]} -> {STATE_NAMES[state]} ({reason}) s={self._s:.3f} '
                      f'hand error={self.err:.3f} m, clearance ahead={self.c_ahead:.3f} m')
        self.state, self.reason, self._t_state = state, reason, now
        self._free_since = None
        if state == WAIT:
            self.s_hold = self._s
            self._still_since, self._anchor = None, None

    # ── one tick ────────────────────────────────────────────────────────────────────────────────────────────────
    def step(self, dt: float):
        now, cfg = self._clock(), self.cfg
        if self._t_state is None:
            self._t_state = now
        self.err = float(np.linalg.norm(self._path(np.array([self._s]))[0] - self._hand()))
        obs = self._centres(now)
        stale = self.obs.t_last is not None and now - self.obs.t_last > cfg.stale_s
        C, j, s_k = self._ahead(obs)
        self.c_ahead = float(C.min())
        if self.state == RUN:
            return self._run(dt, now, C, s_k, stale)
        self._s_dot = 0.0
        if self.state == WAIT:
            self._wait(now, obs, C, j, stale)
        else:
            self._skip(now, obs, stale)
        return self._s, 0.0, 0.0

    def _run(self, dt, now, C, s_k, stale):
        cfg = self.cfg
        near = (self.obs.hand_gap < cfg.d_safe + cfg.near_margin and not stale
                and now >= self._near_off_until)
        occ = np.flatnonzero(C < cfg.d_safe + cfg.block_margin)
        if stale or near:
            room = 0.0
        elif len(occ):
            room = max(float(s_k[occ[0]]) - cfg.stop_buffer - self._s, 0.0)
        else:
            room = math.inf
        v_max = math.sqrt(2.0 * self._acc * room) if math.isfinite(room) else math.inf
        if self._pure and v_max >= self._rate:
            self._s, self._s_dot, s_ddot = self._law.step(dt)
            return self._s, self._s_dot, s_ddot
        self._pure = False
        v_prev = self._s_dot
        v = min(v_max, self._rate, v_prev + self._acc * dt)
        v = max(v, v_prev - 2.0 * self._acc * dt, 0.0)       # an obstacle that appears late brakes harder, bounded
        s_ddot = (v - v_prev) / dt if dt > 0.0 else 0.0
        self._s_dot = v
        self._s += v * dt
        if v <= 1e-3 * self._rate and room <= 1e-3:
            self._s_dot = 0.0
            self._go(WAIT, now, 'perception stale' if stale else 'obstacle at the hand' if near else 'path occupied')
        return self._s, self._s_dot, s_ddot

    def _wait(self, now, obs, C, j, stale) -> None:
        cfg = self.cfg
        if stale:
            self._still_since = None
            self._t_state = now                              # perception lost: hold, no timeout
            return
        k = int(np.argmin(C))
        occupied = C[k] < cfg.d_safe + cfg.clear_margin
        if not occupied and self.obs.hand_gap >= cfg.d_safe + cfg.near_margin:
            self._still_since = None
            if self._free_since is None:
                self._free_since = now
            if self.err < cfg.rejoin_tol:
                self._go(RUN, now, 'path free, hand on the path')
            elif now - self._free_since > cfg.rejoin_max_s:
                self._go(RUN, now, 'path free, rejoin timeout')
            return
        self._free_since = None
        still = self._is_still(now, obs, int(j[k]))
        if still or now - self._t_state > cfg.wait_max_s:
            s_new = self._free_point(obs, self._s)
            if s_new is None:
                self._t_state = now
                self._still_since = None
                self._log('reference WAIT: no free point on the whole path, holding')
                return
            if s_new <= self._s + 1e-9:
                # Not occupied from here on (hysteresis band, or only the hand is close): staying would be a deadlock.
                self._near_off_until = now + cfg.lookahead_s
                self._go(RUN, now, 'path not occupied, still obstacle near the hand')
                return
            why = 'obstacle still' if still else 'wait timeout'
            self._go(SKIP, now, f'{why}, target s={s_new:.3f}')
            self._s = s_new

    def _skip(self, now, obs, stale) -> None:
        cfg = self.cfg
        if stale:
            self._t_state = now
            return
        if self.err < cfg.rejoin_tol:
            self._go(RUN, now, 'hand at the free point')
            return
        c_here = float(self._clear(np.array([self._s]), np.zeros(1), obs)[0][0])
        late = now - self._t_state > cfg.skip_max_s
        if c_here < cfg.d_safe + cfg.block_margin or late:
            s_new = self._free_point(obs, self._s + (cfg.skip_free_arc if late else 0.0), beyond=False)
            if s_new is not None and s_new > self._s:
                self._log(f'reference SKIP: target {self._s:.3f} -> {s_new:.3f} '
                          f'({"not reached" if late else "occupied"})')
                self._s = s_new
            self._t_state = now
