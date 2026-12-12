"""Taught path (task:=taught): points marked in hand guiding, run as a task by the MPC or the OSC.

Teach and run (3/12/2026). The operator frees the arm ("kuka collab"), brings the tool to a
point and says "kuka mark": voice_commander stores the TCP position there (forward kinematics of
the measured joints) in a yaml file, here default_file(). Three or more points make a path;
"kuka path" selects it (task:=taught) and "kuka resume" / "kuka start" runs it: the
pick & place commander, with waypoints_file set, loops through the points in the order they were
marked (closed: back to the first; or back_and_forth), a minimum-jerk Cartesian move between two
points and a short wait at each; or (continuous, 9/12/2026) without stops, as the circle: straight
lines at constant speed, a short fly-by blend at each point (as a KUKA approximated point). The same task clock, preview, recovery after an interruption and
human-aware control (MPC + motion anticipation, or the CBF) as the pick & place: a lead-through
program that runs WITH the person around, instead of replaying blindly.

Only POSITIONS are taught. The tool orientation is the task's (down, the yaw of the task's q_home
turned toward the points), tilted only where the joint ranges need it, up to max_tilt_deg (35:
the user after the first robot test, 3/12/2026: "the tool may tilt 30-40 deg, it need not be
vertical"): the circle's least-tilt profile (utils/orientation_profile.min_tilt_profile) along one
loop of the path. Not the orientation the operator held: a hand-held one can sit on a wrist flip
that the controller then has to cross between two points (the circle's traps, 21-27/11/2026).
Checks:
  at mark time (check_point, voice_commander): the arm is there, so the joints are known: inside
    the task limits (by a margin), the TCP above min_z, not on top of the last point; and
    (reachable) the point reachable with the tool as the RUN will hold it, inside the task limits
    (3/12 sim: a point marked with a tilted wrist sat 46 mm out of reach with the tool down, joint_3
    at its 35 deg task bound) with at most max_tilt_deg of tilt (min_tilt_point);
  at start (check_path, then the least-tilt profile of the whole loop in the commander): at least
    3 points, all above min_z, within max_yaw_deg of their mean direction from the base (one tool
    yaw for all of them), every sample of the loop reachable with at most max_tilt_deg of tilt.

File (yaml):
    frame: fr3_link0
    points: [[x, y, z], ...]       # [m] TCP positions in fr3_link0, in marking order
    joints: [[q1, ..., q6], ...]   # [rad] where the arm was when each one was marked (record only)
    saved: '2026-12-03 15:04:05'
"""

from __future__ import annotations

import math
import os
import time
from typing import List, Optional, Sequence, Tuple

import numpy as np

from franka_experiments.utils.constants import NUM_JOINTS
from franka_experiments.utils.pick_place_task import PickPlaceTrajectory, TaskPhase

MIN_POINTS = 3


def default_file() -> str:
    """Where voice_commander writes the path and the commander reads it: KTE_TAUGHT_FILE, else
    next to the ROS logs (<ROS_LOG_DIR>/../taught_path.yaml: experiment_logs in the container)."""
    env = os.environ.get('KTE_TAUGHT_FILE', '')
    if env:
        return env
    logs = os.environ.get('ROS_LOG_DIR', os.path.expanduser('~/.ros/log'))
    return os.path.join(os.path.dirname(logs.rstrip('/')) or '.', 'taught_path.yaml')


def load(path: str) -> Tuple[np.ndarray, np.ndarray]:
    """(points (n, 3), joints (n, 7) or (0, 7)) of a taught-path file; no file = no points."""
    import yaml
    if not path or not os.path.exists(path):
        return np.zeros((0, 3)), np.zeros((0, NUM_JOINTS))
    with open(path, encoding='utf-8') as fh:
        raw = yaml.safe_load(fh) or {}
    points = np.asarray(raw.get('points') or [], dtype=float).reshape(-1, 3)
    joints = np.asarray(raw.get('joints') or [], dtype=float).reshape(-1, NUM_JOINTS)
    if len(joints) != len(points):
        joints = np.zeros((0, NUM_JOINTS))
    return points, joints


def save(path: str, points: Sequence[Sequence[float]], joints: Sequence[Sequence[float]]) -> None:
    """Write the path (atomically: the commander may read it at the same time)."""
    import yaml
    os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
    data = {'frame': 'fr3_link0',
            'points': [[round(float(v), 4) for v in p] for p in points],
            'joints': [[round(float(v), 4) for v in q] for q in joints],
            'saved': time.strftime('%Y-%m-%d %H:%M:%S')}
    tmp = path + '.tmp'
    with open(tmp, 'w', encoding='utf-8') as fh:
        yaml.safe_dump(data, fh, default_flow_style=None, sort_keys=False)
    os.replace(tmp, path)


def check_point(p: Sequence[float], q: Sequence[float], previous: Optional[Sequence[float]],
                min_z: float, min_spacing: float,
                limits: Optional[Tuple[np.ndarray, np.ndarray]] = None,
                limit_margin: float = 0.05) -> Optional[str]:
    """None if the point can be marked, else why not, as a phrase key of voice_commander.yaml:
    'point_low' (TCP below min_z), 'point_limits' (a joint within limit_margin [rad] of the task
    limits: the run would press on them), 'point_close' (within min_spacing of the last point)."""
    p = np.asarray(p, dtype=float)
    if p[2] < min_z:
        return 'point_low'
    if limits is not None:
        q = np.asarray(q, dtype=float)
        q_min, q_max = limits
        if np.any(q < q_min + limit_margin) or np.any(q > q_max - limit_margin):
            return 'point_limits'
    if previous is not None and np.linalg.norm(p - np.asarray(previous, dtype=float)) < min_spacing:
        return 'point_close'
    return None


def heading(p: Sequence[float]) -> float:
    """Direction of a point from the base axis, in the horizontal plane [rad]."""
    return math.atan2(float(p[1]), float(p[0]))


def mean_heading(points: np.ndarray) -> float:
    """The points' mean direction from the base (circular mean of their headings)."""
    angles = np.array([heading(p) for p in points])
    return math.atan2(float(np.mean(np.sin(angles))), float(np.mean(np.cos(angles))))


def check_path(points: np.ndarray, min_z: float, max_yaw_deg: float) -> Optional[str]:
    """None if the path can run, else why not (for the log)."""
    if len(points) < MIN_POINTS:
        return f'{len(points)} points, at least {MIN_POINTS} needed'
    low = [k + 1 for k, p in enumerate(points) if p[2] < min_z]
    if low:
        return f'point(s) {low} below z {min_z:.2f} m'
    centre = mean_heading(points)
    spread = [k + 1 for k, p in enumerate(points)
              if abs(math.degrees(math.remainder(heading(p) - centre, 2 * math.pi))) > max_yaw_deg]
    if spread:
        return f'point(s) {spread} more than {max_yaw_deg:g} deg around the base from the others'
    return None


def turned_q_home(q_home: Sequence[float], home_tcp: Sequence[float],
                  points: np.ndarray) -> Tuple[np.ndarray, float]:
    """(q_home with joint_1 turned toward the points, the turn [rad]): the task's posture and tool
    orientation for the path. home_tcp: the TCP at q_home (forward kinematics)."""
    q = np.asarray(q_home, dtype=float).copy()
    turn = math.remainder(mean_heading(points) - heading(home_tcp), 2.0 * math.pi)
    q[0] += turn
    return q, turn


def reachable(model, data, frame_id: int, q_idx, p, R, seeds, q_lo=None, q_hi=None,
              tol_p: float = 0.005, tol_r: float = 0.035, iters: int = 200):
    """(ok, q, pos_err) : can the frame reach position p with orientation R inside [q_lo, q_hi]?
    Damped least-squares IK (osc.solve_ik) from each seed (one value per joint) until one is
    within tol_p [m] and tol_r [rad]; q_idx: the arm joints' idx_q in the model."""
    import pinocchio as pin
    from franka_experiments.utils.osc import solve_ik
    q_full0 = pin.neutral(model)
    best = (False, None, float('inf'))
    for seed in seeds:
        seed = np.asarray(seed, dtype=float)
        if q_lo is not None:
            seed = np.clip(seed, q_lo, q_hi)
        q, ep, er = solve_ik(model, data, frame_id, q_idx, q_full0, seed,
                             np.asarray(p, dtype=float), np.asarray(R, dtype=float),
                             q_lo=q_lo, q_hi=q_hi, iters=iters)
        if ep < tol_p and er < tol_r:
            return True, q, ep
        if ep < best[2]:
            best = (False, q, ep)
    return best


def min_tilt_point(model, data, frame_id: int, q_idx, p, R0, seeds, q_lo, q_hi,
                   tol_p: float = 0.003) -> Tuple[bool, float, Optional[np.ndarray]]:
    """(reached, tilt [deg], q): the posture that puts the frame at p with the least rotation away
    from R0 inside [q_lo, q_hi], as min_tilt_profile does for one sample. First the IK with R0
    itself (no tilt needed: done), then SLSQP from each seed."""
    import pinocchio as pin
    from scipy.optimize import minimize
    p = np.asarray(p, dtype=float)
    R0 = np.asarray(R0, dtype=float)
    ok, q, _ = reachable(model, data, frame_id, q_idx, p, R0, seeds, q_lo, q_hi)
    if ok:
        return True, float(np.degrees(np.linalg.norm(pin.log3(_fk(model, data, frame_id, q_idx, q).rotation
                                                              @ R0.T)))), q
    lo, hi = np.asarray(q_lo, dtype=float), np.asarray(q_hi, dtype=float)
    best: Tuple[bool, float, Optional[np.ndarray]] = (False, float('inf'), None)
    for seed in seeds:
        q0 = np.clip(np.asarray(seed, dtype=float), lo, hi)
        res = minimize(
            lambda x: float(np.sum(pin.log3(_fk(model, data, frame_id, q_idx, x).rotation @ R0.T) ** 2)),
            q0, method='SLSQP', bounds=list(zip(lo, hi)),
            constraints=[{'type': 'eq',
                          'fun': lambda x: _fk(model, data, frame_id, q_idx, x).translation - p}],
            options={'maxiter': 200, 'ftol': 1e-10})
        q = np.clip(res.x, lo, hi)
        M = _fk(model, data, frame_id, q_idx, q)
        tilt = float(np.degrees(np.linalg.norm(pin.log3(M.rotation @ R0.T))))
        if np.linalg.norm(M.translation - p) <= tol_p and tilt < best[1]:
            best = (True, tilt, q)
    return best


def _fk(model, data, frame_id, q_idx, q):
    import pinocchio as pin
    qf = pin.neutral(model)
    qf[list(q_idx)] = q
    pin.framesForwardKinematics(model, data, qf)
    return data.oMf[frame_id]


def closest_first(points: np.ndarray, p_from: Sequence[float]) -> Tuple[np.ndarray, int]:
    """The loop of points started from the one closest to p_from (order kept): (points, index)."""
    k = int(np.argmin(np.linalg.norm(points - np.asarray(p_from, dtype=float), axis=1)))
    return np.roll(points, -k, axis=0), k


def loop_points(points: np.ndarray, mode: str) -> List[np.ndarray]:
    """The points one cycle visits after the first: closed (and continuous) = 2..n then 1;
    back_and_forth = 2..n then n-1..1."""
    pts = [np.asarray(p, dtype=float) for p in points]
    if mode == 'back_and_forth':
        return pts[1:] + pts[-2::-1]
    if mode not in ('closed', 'continuous'):
        raise ValueError(f"taught loop '{mode}': closed | back_and_forth | continuous")
    return pts[1:] + pts[:1]


def move_time(distance: float, peak_speed: float, min_time: float) -> float:
    """Duration of a minimum-jerk move whose peak speed (1.875 d / T) is peak_speed."""
    return max(float(min_time), 1.875 * float(distance) / float(peak_speed))


class TaughtTrajectory(PickPlaceTrajectory):
    """The taught points as a timed cyclic task, with PickPlaceTrajectory's evaluation, preview and
    recovery: phases MOVE_TO_P<k> (minimum jerk at peak_speed, at least min_move_time) and
    WAIT_AT_P<k> (wait_s), a cycle from the first point back to it; MOVE_TO_START first, from the
    measured TCP. After an interruption the task rejoins its path before the next point.
    loop='continuous': a closed loop without stops (as task:=circular): the straight lines between
    the points at peak_speed, blended at each point from flyby [m] before it to flyby after (at
    most half a line); only MOVE_TO_P<k> phases, wait_s unused."""

    def __init__(self, points, start, peak_speed: float = 0.2, min_move_time: float = 1.0,
                 wait_s: float = 0.5, loop: str = 'closed', recovery_speed: float = 0.2,
                 recovery_min_time: float = 1.0, first_index: int = 0, flyby: float = 0.1) -> None:
        # first_index: where points[0] was in the marked order (closest_first rotates the loop),
        # so that the phases keep the operator's numbering
        points = np.asarray(points, dtype=float).reshape(-1, 3)
        if len(points) < 2:
            raise ValueError('a taught path needs at least 2 points')
        if peak_speed <= 0.0 or wait_s <= 0.0 or min_move_time <= 0.0:
            raise ValueError('peak_speed, wait_s and min_move_time must be positive')
        start = np.asarray(start, dtype=float).copy()
        self.start = start
        self.points = points.copy()
        self.home = points[0].copy()
        self.continuous = loop == 'continuous'

        # the index of each visited point in the marked order (P1 = the first marked)
        self.phases: List[TaskPhase] = []
        here = points[0]
        labels = self._labels(len(points), loop, first_index)
        for p, label in zip(loop_points(points, loop), labels):
            d = float(np.linalg.norm(p - here))
            if self.continuous:
                # a straight line at peak_speed, no stop at the point (blended, _loop_at)
                self.phases.append(TaskPhase(f'MOVE_TO_{label}', here, p, d / peak_speed, True))
            else:
                self.phases.append(TaskPhase(f'MOVE_TO_{label}', here, p,
                                             move_time(d, peak_speed, min_move_time), True))
                self.phases.append(TaskPhase(f'WAIT_AT_{label}', p, p, float(wait_s), False))
            here = p

        self._end_times = np.cumsum([phase.duration for phase in self.phases])
        self.cycle_time = float(self._end_times[-1])

        # continuous: the lines blended at each point (_loop_at), and a speed ramp (min_move_time
        # long) on the last stretch into the first point, so the approach ends at rest and the
        # loop starts at speed with a continuous acceleration
        self._ramp = 0.0
        first = points[0].copy()
        if self.continuous:
            if flyby <= 0.0:
                raise ValueError('flyby must be positive')
            self._knots = self._end_times - np.array([ph.duration for ph in self.phases])
            self._line_p = np.array([ph.start for ph in self.phases])
            self._line_v = np.array([(ph.goal - ph.start) / ph.duration for ph in self.phases])
            lengths = np.array([np.linalg.norm(ph.goal - ph.start) for ph in self.phases])
            # half the blend [s] at the start point of each line (P1 for line 0): the blends never overlap
            self._half = np.minimum(flyby, 0.5 * np.minimum(lengths, np.roll(lengths, 1))) / peak_speed
            self._ramp = float(min_move_time)
            first = self._loop_at(-0.5 * self._ramp)[0]
        gap = float(np.linalg.norm(first - start))
        self._approach = move_time(gap, peak_speed, min_move_time) if gap > 1e-3 else 0.0
        self.prefix = None
        if self._approach + self._ramp > 0.0:
            self.prefix = TaskPhase('MOVE_TO_START', start, first, self._approach + self._ramp, True)
        self.prefix_time = self.prefix.duration if self.prefix is not None else 0.0
        self._p_out = np.zeros(3)
        self._v_out = np.zeros(3)
        self._a_out = np.zeros(3)

        if recovery_speed <= 0.0 or recovery_min_time <= 0.0:
            raise ValueError('recovery_speed and recovery_min_time must be positive')
        self.recovery_speed = float(recovery_speed)
        self.recovery_min_time = float(recovery_min_time)
        self.descent_from_top = False
        # Recovery windows as in PickPlaceTrajectory: from where the task stopped to the arrival
        # at the next point
        n = len(self.phases)
        starts = self._end_times - np.array([phase.duration for phase in self.phases])
        self._windows = []
        for i in range(n):
            if self.continuous:
                # no stops: up to the point the move is heading to
                self._windows.append((None, float(self._end_times[i]), self.phases[i].name[len('MOVE_TO_'):]))
                continue
            k = next(k for k in range(n) if self.phases[(i + k) % n].name.startswith('WAIT_AT_'))
            j = (i + k) % n
            wrap = self.cycle_time if i + k >= n else 0.0
            self._windows.append((None, float(starts[j]) + wrap, self.phases[j].name[len('WAIT_AT_'):]))
        self._recovery = None
        self._offset = 0.0
        self.orientation_profile = None    # set_min_tilt: R over the loop; None = fixed

    def _task_at(self, t: float):
        """The task at trajectory time t >= 0 (prefix included), without the recovery."""
        if not self.continuous:
            return super()._task_at(t)
        name, cycle = self.prefix.name if self.prefix is not None else '', 0
        if t < self._approach:
            self._move(self.prefix.start, self.prefix.goal, self._approach, t)
            return self._p_out, self._v_out, self._a_out, name, cycle
        if t < self.prefix_time:
            # speed ramp: loop time tau runs from -ramp/2 to 0 with d tau/dt a min-jerk 0 -> 1
            x = (t - self._approach) / self._ramp
            w, dw, _ = self._minimum_jerk(x)
            tau = self._ramp * (2.5 * x ** 4 - 3.0 * x ** 5 + x ** 6 - 0.5)
            p, d1, d2 = self._loop_at(tau)
            np.copyto(self._p_out, p)
            np.copyto(self._v_out, d1 * w)
            np.copyto(self._a_out, d2 * w * w + d1 * dw / self._ramp)
            return self._p_out, self._v_out, self._a_out, name, cycle
        cycle, phase_index, _ = self._phase_at(t - self.prefix_time)
        tau = t - self.prefix_time - cycle * self.cycle_time
        p, v, a = self._loop_at(tau)
        np.copyto(self._p_out, p)
        np.copyto(self._v_out, v)
        np.copyto(self._a_out, a)
        return self._p_out, self._v_out, self._a_out, self.phases[phase_index].name, cycle

    def _loop_at(self, tau: float):
        """(p, v, a) of the continuous loop at loop time tau (periodic): the line, plus the blend
        of the point closest in time. A blend of half-width h around a point changes the velocity
        from the incoming line's to the outgoing one's along a minimum-jerk profile."""
        T = self.cycle_time
        tau = float(tau) % T
        k = min(int(np.searchsorted(self._knots, tau, side='right')) - 1, len(self.phases) - 1)
        p = self._line_p[k] + self._line_v[k] * (tau - self._knots[k])
        v = self._line_v[k].copy()
        a = np.zeros(3)
        # the blend at line k's start point (tau past it, on the outgoing line) or at its end point
        for j, d, out in ((k, tau - self._knots[k], 1.0),
                          ((k + 1) % len(self.phases), tau - self._end_times[k], 0.0)):
            h = float(self._half[j])
            if abs(d) < h:
                dv = self._line_v[j] - self._line_v[j - 1]
                x = (d + h) / (2.0 * h)
                sigma, dsigma, _ = self._minimum_jerk(x)
                p += dv * (2.0 * h * (2.5 * x ** 4 - 3.0 * x ** 5 + x ** 6) - out * d)
                v += dv * (sigma - out)
                a = dv * dsigma / (2.0 * h)
        return p, v, a

    def loop_position(self, phi: float) -> np.ndarray:
        """TCP position at phase phi in [0, 1) of one cycle (min_tilt_profile's path)."""
        return self._task_at(self.prefix_time + (phi % 1.0) * self.cycle_time)[0].copy()

    def set_min_tilt(self, model, frame_id: int, q_idx, q_seed, R0, q_lo, q_hi,
                     max_tilt_deg: float, n: int = 0):
        """The least-tilt orientation profile of one loop (utils/orientation_profile), n samples
        (0: one every 0.15 s of the cycle, at least 48). Returns (ok, info): ok False if a sample
        is out of reach or needs more than max_tilt_deg; the profile is kept only when ok."""
        from franka_experiments.utils.orientation_profile import min_tilt_profile
        n = n or max(48, int(math.ceil(self.cycle_time / 0.15)))
        profile, info = min_tilt_profile(model, frame_id, q_idx, q_seed, R0, self.loop_position,
                                         q_lo, q_hi, n=n)
        info['n'] = n
        ok = bool(info['ok']) and info['max_tilt_deg'] <= max_tilt_deg
        if ok:
            self.orientation_profile = profile
        return ok, info

    def orientation(self, s: float) -> Optional[np.ndarray]:
        """Tool orientation at virtual time s (as evaluate maps s to the trajectory time; the
        approach MOVE_TO_START holds the loop's first one), None without a profile."""
        if self.orientation_profile is None:
            return None
        rec = self._recovery
        merging = rec is not None and s < rec.s0 + rec.duration
        t = rec.t_join if merging and rec.hold else max(0.0, float(s) + self._offset)
        phi = 0.0 if t < self.prefix_time else ((t - self.prefix_time) % self.cycle_time) / self.cycle_time
        return self.orientation_profile.rotation(phi)

    @staticmethod
    def _labels(n: int, loop: str, first_index: int = 0) -> List[str]:
        """P<k> of each visited point, k in the marked order (P1 = the first marked)."""
        order = list(range(1, n)) + [0] if loop != 'back_and_forth' \
            else list(range(1, n)) + list(range(n - 2, -1, -1))
        return [f'P{(k + first_index) % n + 1}' for k in order]
