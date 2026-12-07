"""Cyclic Cartesian pick-and-place task shared by the commanders and the MPC.

Pure NumPy, no ROS. Positions are in ``fr3_link0`` (+y = robot left, +z = up).

The trajectory is parameterised by a VIRTUAL time ``s`` rather than by wall
time. ``TaskClock`` advances ``s`` at a rate ``s_dot`` in [0, 1] that drops when
the end-effector falls behind the reference, so an avoidance manoeuvre makes
the task wait instead of letting the reference run ahead and skip phases:

    p_d = p(s),   v_d = p'(s) s_dot,   a_d = p''(s) s_dot^2 + p'(s) s_ddot

where p'(s), p''(s) are the timed trajectory's velocity and acceleration.

After an interruption the task can also skip ahead instead of waiting where
it stopped (``start_recovery``): it rejoins its own path at the point closest
to the end-effector, between where it stopped and the next pick, place or home
(inside a descent / ascent: on the descent, which is redone), and runs on from
there while the offset from the end-effector to the path decays. With
``descent_from_top`` an interrupted descent / ascent is redone from its top
instead: a straight move up to it, then the descent.
"""

from __future__ import annotations

import math
from typing import List, NamedTuple, Tuple
import numpy as np


class TaskPhase:
    """One timed phase of the cyclic pick-and-place task."""
    def __init__(self, name: str, start: np.ndarray, goal: np.ndarray, duration: float, moving: bool):
        self.name = name
        self.start = start
        self.goal = goal
        self.duration = duration
        self.moving = moving


class Recovery(NamedTuple):
    """From virtual time s0 the task runs on from t_join, plus an offset that decays to zero."""
    s0: float           # virtual time at which it starts
    duration: float     # [s] of virtual time for the offset to decay
    offset: np.ndarray  # end-effector − path at t_join, at s0
    t_join: float       # trajectory time of the path point closest to the end-effector
    window: Tuple[float, float]   # trajectory times t_join was searched in
    hold: bool          # the task waits at t_join during the merge: a straight move to it
    cycle: int          # cycle index reported during the merge
    name: str           # phase name reported during the merge


class PickPlaceTrajectory:
    """Timed sequence of minimum-jerk Cartesian moves and stationary waits matching the trapezoidal profile."""

    def __init__(
        self,
        home: np.ndarray,
        lateral_offset: float,
        down_offset: float,
        drop_offset: float,
        move_time: float,
        drop_time: float,
        transfer_time: float,
        return_time: float,
        wait_pick: float,
        wait_drop: float,
        wait_transfer: float,
        wait_home: float,
        lateral_axis=(0.0, 1.0, 0.0),
        home_checkpoint: bool = True,
        recovery_speed: float = 0.2,
        recovery_min_time: float = 1.0,
        z_offset: float = 0.0,
        rise_time: float = 0.0,
        descent_from_top: bool = False,
        start=None,
    ) -> None:
        # The task runs z_offset above `home`: higher over the table the gripper keeps the full
        # d_safe from it. `start` is where the TCP is when the task begins (default: home); if it
        # is not the shifted home the trajectory opens with RISE_TO_HOME, ONCE, from start to the
        # shifted home; every cycle then starts and ends there.
        # The commander passes home = TCP at q_home and start = the measured TCP (9/11/2026):
        # anchoring home to the start pose made the task drift with wherever the previous run
        # left the arm (KUKA bench): 3.3 cm higher put joint_5 at 107 deg, 3 deg from its limit, and the
        # joint-limit row made it oscillate at the apex of the task.
        home = np.asarray(home, dtype=float) + np.array([0.0, 0.0, float(z_offset)])
        start = home.copy() - np.array([0.0, 0.0, float(z_offset)]) if start is None \
            else np.asarray(start, dtype=float).copy()
        self.start = start
        self.prefix = None
        if np.linalg.norm(home - start) > 1e-3:
            if rise_time <= 0.0:
                raise ValueError('RISE_TO_HOME needs rise_time > 0')
            self.prefix = TaskPhase('RISE_TO_HOME', start, home.copy(), float(rise_time), True)
        self.prefix_time = self.prefix.duration if self.prefix is not None else 0.0

        # fr3_link0 convention: +y = robot left, -y = robot right, +z = up. lateral_axis is the
        # robot's left at the start pose: +y with joint_1 = 0, rotated with joint_1 otherwise
        lateral = np.asarray(lateral_axis, dtype=float)
        lateral = lateral / np.linalg.norm(lateral)
        down = np.array([0.0, 0.0, -down_offset])
        pick = home - lateral_offset * lateral + down
        pick_down = pick - np.array([0.0, 0.0, drop_offset])

        place = home + lateral_offset * lateral + down
        place_down = place - np.array([0.0, 0.0, drop_offset])

        self.home = home
        self.pick = pick
        self.pick_down = pick_down
        self.place = place
        self.place_down = place_down

        self.phases: List[TaskPhase] = [
            TaskPhase('MOVE_TO_PICK', home, pick, move_time, True),
            TaskPhase('WAIT_AT_PICK', pick, pick, wait_pick, False),
            TaskPhase('SMALL_DESCENT_1', pick, pick_down, drop_time, True),
            TaskPhase('WAIT_AT_DROP_1', pick_down, pick_down, wait_drop, False),
            TaskPhase('SMALL_ASCENT_1', pick_down, pick, drop_time, True),
            TaskPhase('WAIT_AFTER_ASCENT_1', pick, pick, wait_drop, False),
            TaskPhase('LATERAL_TRANSFER', pick, place, transfer_time, True),
            TaskPhase('WAIT_AT_PLACE', place, place, wait_transfer, False),
            TaskPhase('SMALL_DESCENT_2', place, place_down, drop_time, True),
            TaskPhase('WAIT_AT_DROP_2', place_down, place_down, wait_drop, False),
            TaskPhase('SMALL_ASCENT_2', place_down, place, drop_time, True),
            TaskPhase('WAIT_AFTER_ASCENT_2', place, place, wait_drop, False),
            TaskPhase('RETURN_HOME', place, home, return_time, True),
            TaskPhase('WAIT_AT_HOME', home, home, wait_home, False),
        ]

        for phase in self.phases:
            if phase.duration <= 0.0:
                raise ValueError(f'Phase {phase.name} must have positive duration')

        self._end_times = np.cumsum([phase.duration for phase in self.phases])
        self.cycle_time = float(self._end_times[-1])
        self._p_out = np.zeros(3)
        self._v_out = np.zeros(3)
        self._a_out = np.zeros(3)

        # Where start_recovery may rejoin the path, per phase, as (window start, window end,
        # name) in trajectory time within the cycle (may be one cycle ahead): from where the
        # task stopped (start None) to the end of the move the phase belongs to (pick, place,
        # home); inside a descent / ascent, the descent, so it is redone.
        if recovery_speed <= 0.0 or recovery_min_time <= 0.0:
            raise ValueError('recovery_speed and recovery_min_time must be positive')
        self.recovery_speed = float(recovery_speed)
        self.recovery_min_time = float(recovery_min_time)
        self.descent_from_top = bool(descent_from_top)
        arrivals = {'WAIT_AT_PICK': 'PICK', 'WAIT_AT_PLACE': 'PLACE'}
        if home_checkpoint:
            arrivals['WAIT_AT_HOME'] = 'HOME'
        redo = {name: (f'SMALL_DESCENT_{k}', where) for k, where in ((1, 'PICK'), (2, 'PLACE'))
                for name in (f'SMALL_DESCENT_{k}', f'WAIT_AT_DROP_{k}', f'SMALL_ASCENT_{k}')}
        index = {phase.name: i for i, phase in enumerate(self.phases)}
        starts = self._end_times - np.array([phase.duration for phase in self.phases])
        n = len(self.phases)
        self._windows: List[Tuple[float | None, float, str]] = []
        for i, phase in enumerate(self.phases):
            if phase.name in redo:
                target, where = redo[phase.name]
                j = index[target]
                self._windows.append((float(starts[j]), float(self._end_times[j]), where))
                continue
            k = next(k for k in range(n) if self.phases[(i + k) % n].name in arrivals)
            j = (i + k) % n
            wrap = self.cycle_time if i + k >= n else 0.0
            self._windows.append((None, float(starts[j]) + wrap, arrivals[self.phases[j].name]))

        self._recovery: Recovery | None = None
        self._offset = 0.0      # trajectory time = s + _offset after the last recovery

    @staticmethod
    def _minimum_jerk(u: float) -> Tuple[float, float, float]:
        u = float(np.clip(u, 0.0, 1.0))
        u2 = u * u
        u3 = u2 * u
        u4 = u3 * u
        u5 = u4 * u
        sigma = 10.0 * u3 - 15.0 * u4 + 6.0 * u5
        dsigma_du = 30.0 * u2 - 60.0 * u3 + 30.0 * u4
        d2sigma_du2 = 60.0 * u - 180.0 * u2 + 120.0 * u3
        return sigma, dsigma_du, d2sigma_du2

    def _move(self, start: np.ndarray, goal: np.ndarray, duration: float, local_t: float) -> None:
        sigma, dsigma_du, d2sigma_du2 = self._minimum_jerk(local_t / duration)
        delta = goal - start
        self._p_out[:] = start + sigma * delta
        self._v_out[:] = (dsigma_du / duration) * delta
        self._a_out[:] = (d2sigma_du2 / (duration ** 2)) * delta

    def _phase_at(self, t: float) -> Tuple[int, int, float]:
        """(cycle index, phase index, time into the phase) at time t >= 0 from the first cycle's start."""
        cycle_index = int(t // self.cycle_time)
        cycle_t = t - cycle_index * self.cycle_time
        phase_index = int(np.searchsorted(self._end_times, cycle_t, side='right'))
        if phase_index >= len(self.phases):
            phase_index = len(self.phases) - 1
        phase_start_t = 0.0 if phase_index == 0 else self._end_times[phase_index - 1]
        return cycle_index, phase_index, cycle_t - phase_start_t

    def evaluate(self, t: float):
        """Reference at virtual time t, the merge of the last start_recovery included.

        After a recovery only t at or after its start is meaningful.
        """
        t = float(t)
        rec = self._recovery
        merging = rec is not None and t < rec.s0 + rec.duration
        p, v, a, name, cycle = self._task_at(rec.t_join if merging and rec.hold else max(0.0, t + self._offset))
        if merging:
            # The task from t_join (or held there) plus the offset, decaying with minimum jerk
            sigma, dsigma_du, d2sigma_du2 = self._minimum_jerk((t - rec.s0) / rec.duration)
            p += (1.0 - sigma) * rec.offset
            v -= (dsigma_du / rec.duration) * rec.offset
            a -= (d2sigma_du2 / rec.duration ** 2) * rec.offset
            return p, v, a, rec.name, rec.cycle
        return p, v, a, name, cycle

    def _task_at(self, t: float):
        """The task at trajectory time t >= 0 (prefix included), without the recovery."""
        if t < self.prefix_time:
            self._move(self.prefix.start, self.prefix.goal, self.prefix.duration, t)
            return self._p_out, self._v_out, self._a_out, self.prefix.name, 0
        cycle_index, phase_index, local_t = self._phase_at(t - self.prefix_time)
        phase = self.phases[phase_index]
        if not phase.moving:
            np.copyto(self._p_out, phase.goal)
            self._v_out[:] = 0.0
            self._a_out[:] = 0.0
        else:
            self._move(phase.start, phase.goal, phase.duration, local_t)
        return self._p_out, self._v_out, self._a_out, phase.name, cycle_index

    def start_recovery(self, s: float, p_from: np.ndarray) -> Recovery:
        """From virtual time s, rejoin the task path at the point closest to p_from and run on from there.

        The point is searched from where the task stopped to the end of the move it
        was on (pick, place, home); inside a descent / ascent, on the descent, so it
        is redone. The reference starts at p_from and is the task from that point
        plus the offset p_from − path, which decays with minimum jerk at peak speed
        recovery_speed (at least recovery_min_time): the arm merges back onto the
        path while the task goes on, instead of cutting across it. Interrupted again
        during the merge, it restarts from the new p_from in the same window.
        With descent_from_top, inside a descent / ascent the point is the top of the
        descent and the task waits there during the merge: a straight move up to it.
        Returns the merge (its name is the phase reported during it).
        """
        s = float(s)
        t_now = s + self._offset
        rec = self._recovery
        hold = False
        if rec is not None and s < rec.s0 + rec.duration:
            window, hold, cycle, name = rec.window, rec.hold, rec.cycle, rec.name
        elif t_now < self.prefix_time:
            # Interrupted on the way up: on the rise, then the first cycle
            window, cycle, name = (t_now, self.prefix_time), 0, 'RECOVER_TO_HOME'
        else:
            cycle, phase_index, _ = self._phase_at(t_now - self.prefix_time)
            lo, hi, where = self._windows[phase_index]
            base = self.prefix_time + cycle * self.cycle_time
            if lo is None:
                window = tuple(sorted((t_now, base + hi)))
            elif self.descent_from_top:
                window, hold = (base + lo, base + lo), True
            else:
                window = (base + lo, base + hi)
            name = f'RECOVER_TO_{where}'
        # The path point closest to p_from, every 20 ms of trajectory time (the earliest of equals)
        p_from = np.array(p_from, dtype=float)
        times = np.append(np.arange(window[0], window[1], 0.02), window[1])
        distances = [np.linalg.norm(self._task_at(max(0.0, t))[0] - p_from) for t in times]
        t_join = float(times[int(np.argmin(distances))])
        offset = p_from - self._task_at(max(0.0, t_join))[0]
        duration = max(self.recovery_min_time, 1.875 * float(np.linalg.norm(offset)) / self.recovery_speed)
        self._recovery = Recovery(s, duration, offset, t_join, window, hold, cycle, name)
        self._offset = t_join - s - (duration if hold else 0.0)
        return self._recovery

    def reference(self, s: float, s_dot: float, s_ddot: float):
        """Reference at virtual time s advancing at rate s_dot (chain rule on the timed trajectory).

        Returns new arrays (p_d, v_d, a_d), the phase name and the cycle index.
        """
        p, v, a, phase, cycle = self.evaluate(s)
        return p.copy(), v * s_dot, a * (s_dot * s_dot) + v * s_ddot, phase, cycle

    def preview(self, s: float, s_dot: float, step: float, n_points: int):
        """The reference over the next ``n_points`` instants, ``step`` seconds of real time apart.

        Point j is the reference at s + j·step·s_dot with s_dot held constant
        (s_ddot = 0): what a predictive controller tracks over its horizon. With
        s_dot = 0 every point is the current one, i.e. the task waits.
        Returns (p, v, a), each (n_points, 3).
        """
        p = np.empty((n_points, 3))
        v = np.empty((n_points, 3))
        a = np.empty((n_points, 3))
        for j in range(n_points):
            p[j], v[j], a[j], _, _ = self.reference(s + j * step * s_dot, s_dot, 0.0)
        return p, v, a


class TaskClock:
    """Virtual task time s that advances only while the end-effector keeps up with the reference.

        s_dot_target = clip((e_stop - e) / (e_stop - e_ok), 0, 1)
        s_dot        -> s_dot_target with |s_ddot| <= s_ddot_max
        s           += s_dot * dt

    e is the Cartesian tracking error. Below e_ok the clock runs at real time;
    at e_stop and above it stops, so the reference waits for the robot. The
    rate limit keeps the reference C^1 (a_d stays bounded by |p'| s_ddot_max).
    ``rate_cap`` lets an external supervisor (e.g. separation monitoring, the
    operator's pause) slow the task further; it acts with the clock disabled
    too (there the target is rate_cap alone: 1 = the timed reference).
    """

    def __init__(self, e_ok: float, e_stop: float, s_ddot_max: float, enabled: bool = True) -> None:
        if enabled and not 0.0 <= e_ok < e_stop:
            raise ValueError('TaskClock needs 0 <= e_ok < e_stop')
        if s_ddot_max <= 0.0:
            raise ValueError('TaskClock needs s_ddot_max > 0')
        self.e_ok = float(e_ok)
        self.e_stop = float(e_stop)
        self.s_ddot_max = float(s_ddot_max)
        self.enabled = bool(enabled)
        self.reset()

    def reset(self) -> None:
        self.s = 0.0
        self.s_dot = 1.0
        self.s_ddot = 0.0

    def target_rate(self, tracking_error: float, rate_cap: float = 1.0) -> float:
        if not self.enabled:
            return float(np.clip(rate_cap, 0.0, 1.0))
        rate = (self.e_stop - float(tracking_error)) / (self.e_stop - self.e_ok)
        return float(np.clip(min(rate, rate_cap), 0.0, 1.0))

    def step(self, dt: float, tracking_error: float, rate_cap: float = 1.0) -> Tuple[float, float, float]:
        """Advance by dt [s]; returns (s, s_dot, s_ddot)."""
        dt = max(0.0, float(dt))
        if not self.enabled and rate_cap >= 1.0 and self.s_dot == 1.0:
            self.s_ddot = 0.0
        elif dt > 0.0:
            target = self.target_rate(tracking_error, rate_cap)
            max_step = self.s_ddot_max * dt
            delta = float(np.clip(target - self.s_dot, -max_step, max_step))
            self.s_dot += delta
            self.s_ddot = delta / dt
        self.s += self.s_dot * dt
        return self.s, self.s_dot, self.s_ddot


class PhaseStats:
    """Scalar tracking statistics accumulated over one phase (or one cycle), for the log only."""

    def __init__(self) -> None:
        self.reset(0.0)

    def reset(self, t0: float) -> None:
        self.t0 = t0
        self.n = 0
        self.e_max = 0.0
        self.e_sq = 0.0
        self.e_last = 0.0
        self.rot_max = 0.0
        self.sdot_min = 1.0
        self.w_min = math.inf
        self.sat_n = 0
        self.scale_min = 1.0
        self.soft_n = 0
        self.hard_n = 0
        self.stale_n = 0

    def update(self, e: float, rot: float, s_dot: float, w: float, scale: float) -> None:
        self.n += 1
        self.e_max = max(self.e_max, e)
        self.e_sq += e * e
        self.e_last = e
        self.rot_max = max(self.rot_max, rot)
        self.sdot_min = min(self.sdot_min, s_dot)
        self.w_min = min(self.w_min, w)
        if scale < 1.0:
            self.sat_n += 1
            self.scale_min = min(self.scale_min, scale)

    @property
    def e_rms(self) -> float:
        return math.sqrt(self.e_sq / self.n) if self.n else 0.0

    @property
    def sat_pct(self) -> float:
        return 100.0 * self.sat_n / self.n if self.n else 0.0
    def phase_line(self, name: str, task_t: float, nominal: float):
        """(line, warn) for the phase that just ended: warn if anything abnormal happened in it."""
        dur = task_t - self.t0
        stretch = dur / nominal if nominal > 0.0 else 1.0
        msg = (f'  └ {name} done: {dur:.2f}s (nom {nominal:.2f}s, x{stretch:.2f}) | '
               f'e_pos max/rms/end={self.e_max * 1e3:.1f}/{self.e_rms * 1e3:.1f}/{self.e_last * 1e3:.1f}mm '
               f'e_rot max={self.rot_max:.2f}deg | s_dot min={self.sdot_min:.2f} | w min={self.w_min:.4f} | '
               f'qdd sat={self.sat_pct:.0f}% (scale min {self.scale_min:.2f}) | '
               f'reset soft/hard={self.soft_n}/{self.hard_n} | stale={self.stale_n}')
        return msg, bool(self.hard_n or self.stale_n or stretch > 1.5)

    def cycle_line(self, cycle: int, task_t: float, nominal: float) -> str:
        dur = task_t - self.t0
        return (f'=== Cycle {cycle + 1} done: {dur:.2f}s (nom {nominal:.2f}s, x{dur / nominal:.2f}) | '
                f'e_pos max/rms={self.e_max * 1e3:.1f}/{self.e_rms * 1e3:.1f}mm e_rot max={self.rot_max:.2f}deg | '
                f'qdd sat={self.sat_pct:.0f}% | reset soft/hard={self.soft_n}/{self.hard_n} | stale={self.stale_n} ===')
