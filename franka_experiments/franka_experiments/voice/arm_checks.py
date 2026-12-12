"""The arm's checks of the voice commander: may the task start from where the arm is, and the taught path
("franka mark", "franka forget", task:=taught): the points stored, checked and counted (utils/taught_path.py)."""

import os
import time

import numpy as np

from franka_experiments.voice.terminal import TERM


def cbf_ranges():
    """(lo, hi): the CBF's joint ranges on the FR3 (franka_description inside the firmware's velocity envelope)."""
    from franka_experiments.utils.cbf_hard_limits import FR3_VEL_Q_REF_LOWER, FR3_VEL_Q_REF_UPPER
    from franka_experiments.utils.config import load_franka_joint_limits
    jl = load_franka_joint_limits([f'joint{i}' for i in range(1, 8)])
    return np.maximum(jl['q_min'], FR3_VEL_Q_REF_LOWER), np.minimum(jl['q_max'], FR3_VEL_Q_REF_UPPER)


def pick_place_yaml_path():
    from ament_index_python.packages import get_package_share_directory
    return os.path.join(get_package_share_directory('franka_experiments'), 'config', 'pick_place.yaml')


class ArmChecks:
    """p: the node's parameters; joints(): (monotonic time, [q1..q6]) of the last joint state or None;
    task_args(): the launch arguments of the task (taught_file). task_start: the TaskStartCheck, loaded by
    load_task_start (its forward kinematics also serve the stop hints and the task-lost warning)."""

    def __init__(self, p, joints, task_args):
        self.p, self.joints, self.task_args = p, joints, task_args
        self.task_start = None

    def load_task_start(self, sc):
        """The check of where a task may start from (utils/task_start.py)."""
        if not self.p['resume_in_place']:
            return sc.Check('task start', sc.OK, 'always from work (resume_in_place false)')
        try:
            from franka_experiments.voice.task_start import TaskStartCheck
            self.task_start = TaskStartCheck.from_config(
                float(self.p['resume_max_gap']), float(self.p['resume_j1_tol']),
                float(self.p['resume_max_angle_deg']))
            return sc.Check('task start', sc.OK, 'from the arm when near, else from work '
                            f'(TCP {self.task_start.max_gap * 100:.0f} cm, base '
                            f"{np.degrees(self.task_start.j1_tol):.0f} deg, tool "
                            f"{self.p['resume_max_angle_deg']:g} deg)")
        except Exception as exc:  # noqa: BLE001 - then every start goes to work first
            return sc.Check('task start', sc.WARN, f'always from work ({exc})')

    def near_task(self):
        if not self.p['resume_in_place'] or self.task_start is None:
            return False, 'start from work'
        js = self.joints()
        if js is None or time.monotonic() - js[0] > 1.0:
            return False, 'no fresh joint states'
        try:
            if self.task_args().get('task') == 'taught':
                return self.near_taught(js[1])
            return self.task_start.near(js[1])
        except Exception as exc:  # noqa: BLE001
            return False, f'check failed ({exc})'

    def taught_file(self):
        from franka_experiments.utils import taught_path
        return self.task_args().get('taught_file') or taught_path.default_file()

    def taught_count(self):
        from franka_experiments.utils import taught_path
        try:
            return len(taught_path.load(self.taught_file())[0])
        except Exception:  # noqa: BLE001
            return 0

    def forget_points(self):
        path = self.taught_file()
        if os.path.exists(path):
            os.replace(path, path + '.old')        # the previous path kept, once

    def fk(self):
        """TaskStartCheck for its forward kinematics (built here if resume_in_place is off)."""
        if self.task_start is None:
            from franka_experiments.voice.task_start import TaskStartCheck
            self.task_start = TaskStartCheck.from_config(
                float(self.p['resume_max_gap']), float(self.p['resume_j1_tol']),
                float(self.p['resume_max_angle_deg']))
        return self.task_start

    def mark_point(self):
        """(phrase key, points) after storing the TCP where the arm is (utils/taught_path)."""
        from franka_experiments.utils import taught_path
        js = self.joints()
        if js is None or time.monotonic() - js[0] > 0.5:
            return 'point_failed', self.taught_count()
        q = np.asarray(js[1], dtype=float)
        try:
            fk = self.fk()
            tcp = fk._tcp(q)[0]
            if not hasattr(self, '_taught_limits'):
                # the CBF's own ranges, as the commander's checks
                self._taught_limits = cbf_ranges()
            path = self.taught_file()
            points, joints = taught_path.load(path)
        except Exception as exc:  # noqa: BLE001
            TERM.error(f'mark: {exc}')
            return 'point_failed', 0
        reason = taught_path.check_point(
            tcp, q, points[-1] if len(points) else None, float(self.p['taught_min_z']),
            float(self.p['taught_min_spacing']), self._taught_limits,
            float(self.p['taught_limit_margin']))
        if reason is not None:
            TERM.info(f'mark: {reason}: TCP ({tcp[0]:.3f}, {tcp[1]:.3f}, {tcp[2]:.3f}) m')
            return reason, len(points)
        if len(points) >= int(self.p['taught_max_points']):
            return 'points_full', len(points)
        # reachable with the tool as the run holds it (q_home turned toward the points)?
        try:
            with_new = np.vstack([points, tcp])
            q_task, _ = taught_path.turned_q_home(fk.q_home, fk._tcp(fk.q_home)[0], with_new)
            R_task = fk._tcp(q_task)[1]
            margin = float(self.p['taught_limit_margin'])
            lo, hi = (None, None) if self._taught_limits is None else \
                (self._taught_limits[0] + margin, self._taught_limits[1] - margin)
            q_idx = [fk.model.joints[j].idx_q for j in fk.joint_ids]
            if lo is None:
                lo, hi = np.full(7, -np.pi), np.full(7, np.pi)
            # the tool down, tilted at most taught_max_tilt_deg (the commander's profile)
            ok, tilt, _ = taught_path.min_tilt_point(fk.model, fk.data, fk.frame, q_idx, tcp,
                                                     R_task, [q, q_task], lo, hi)
        except Exception as exc:  # noqa: BLE001
            TERM.error(f'mark: reachability check failed ({exc})')
            return 'point_failed', len(points)
        cap = float(self.p['taught_max_tilt_deg'])
        if not ok or tilt > cap:
            TERM.info(f'mark: point_reach: TCP ({tcp[0]:.3f}, {tcp[1]:.3f}, {tcp[2]:.3f}) m, '
                      + (f'needs {tilt:.0f} deg of tool tilt (cap {cap:g})' if ok
                         else 'out of reach inside the joint ranges'))
            return 'point_reach', len(points)
        if tilt > 1.0:
            TERM.info(f'mark: tool tilted {tilt:.0f} deg there (cap {cap:g})')
        points = np.vstack([points, tcp])
        joints = np.vstack([joints.reshape(-1, 7), q]) if len(joints) == len(points) - 1 \
            else np.zeros((0, 7))
        taught_path.save(path, points, joints)
        TERM.info(f'mark: P{len(points)} = ({tcp[0]:.3f}, {tcp[1]:.3f}, {tcp[2]:.3f}) m -> {path}')
        return 'point_marked', len(points)

    def taught_problem(self):
        """The commander's start checks of the taught path (pick_place_qddot_commander
        _start_taught), here before the launch: it would hold the arm and only log why.
        'path_refused' or None (None also when the check itself fails: the commander checks)."""
        import yaml
        from franka_experiments.utils import taught_path
        try:
            with open(pick_place_yaml_path(), encoding='utf-8') as fh:
                cfg = yaml.safe_load(fh)
            tc = cfg['taught']
            # the commander's IK ranges: the CBF's own, recall_ik_margin in
            margin = float((cfg.get('posture_recall') or {}).get('recall_ik_margin', 0.05))
            points = taught_path.load(self.taught_file())[0]
            problem = taught_path.check_path(points, float(tc['taught_min_z']),
                                             float(tc['taught_max_yaw_deg']))
            if problem:
                TERM.error(f'taught path: {problem}: say "franka forget" and mark it again')
                return 'path_refused'
            js = self.joints()
            if js is None or time.monotonic() - js[0] > 1.0:
                return None
            fk = self.fk()
            tcp = fk._tcp(np.asarray(js[1], dtype=float))[0]
            ordered, first = taught_path.closest_first(points, tcp)
            q_task, _ = taught_path.turned_q_home(fk.q_home, fk._tcp(fk.q_home)[0], points)
            lim = cbf_ranges()
            lo, hi = lim[0] + margin, lim[1] - margin
            traj = taught_path.TaughtTrajectory(
                ordered, tcp, peak_speed=float(tc['taught_peak_speed']),
                min_move_time=float(tc['taught_min_move_time']), wait_s=float(tc['taught_wait_s']),
                loop=str(tc['taught_loop']), first_index=first, flyby=float(tc['taught_flyby']))
            q_idx = [fk.model.joints[j].idx_q for j in fk.joint_ids]
            ok, info = traj.set_min_tilt(fk.model, fk.frame, q_idx, q_task, fk._tcp(q_task)[1],
                                         lo, hi, float(tc['taught_max_tilt_deg']))
        except Exception as exc:  # noqa: BLE001
            TERM.error(f'taught path check failed ({exc}): the commander checks it')
            return None
        if not ok:
            TERM.error(f"taught path out of reach: tool tilt {info['max_tilt_deg']:.0f} deg "
                       f"(cap {float(tc['taught_max_tilt_deg']):g}), TCP up to "
                       f"{info['max_pos_err'] * 1000:.0f} mm off: \"franka forget\" and mark it again")
            return 'path_refused'
        return None

    def near_taught(self, q):
        """Near the taught path: the TCP within taught_resume_gap of a point and the tool
        within resume_max_angle_deg of the path's orientation (q_home turned toward the
        points, as the commander does); else work first."""
        import math
        from franka_experiments.utils import taught_path
        points = taught_path.load(self.taught_file())[0]
        if len(points) == 0:
            return False, 'no taught points'
        fk = self.fk()
        p, R = fk._tcp(np.asarray(q, dtype=float))
        gap = float(np.min(np.linalg.norm(points - p, axis=1)))
        if gap > float(self.p['taught_resume_gap']):
            return False, f'TCP {gap * 100:.0f} cm from the closest taught point'
        q_task, _ = taught_path.turned_q_home(fk.q_home, fk._tcp(fk.q_home)[0], points)
        R_task = fk._tcp(q_task)[1]
        cos = (np.trace(R_task.T @ R) - 1.0) / 2.0
        angle = math.degrees(math.acos(max(-1.0, min(1.0, cos))))
        if angle > float(self.p['resume_max_angle_deg']):
            return False, f'tool turned {angle:.0f} deg from the path'
        return True, f'TCP {gap * 100:.0f} cm from the closest taught point, tool {angle:.0f} deg'
