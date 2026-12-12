"""Why did the FR3 stop? The voice commander says it after "Robot halted." (from kuka-thales's kuka_stop.py, 12/12/2026).

The robot layer's log carries the reason:
  real robot  libfranka through franka_hardware, e.g.
                  libfranka: Move command aborted: motion aborted by reflex! ["joint_velocity_violation"]
                  ... control_command_success_rate ... communication_constraints_violation ...
  twin        twin/torque_simulator.py:
                  REFLEX joint_velocity_violation: fr3_joint2 at -0.17 rad/s (...)
The error names are franka::Errors' (franka/errors.h). The last joint states before the stop give a hint too
(motion_hint): a joint at its limit, or the arm fast. Pure Python, no ROS.
"""

from __future__ import annotations

import math
import re
from typing import Callable, Optional, Sequence, Tuple

# A line that announces a stop of the robot (libfranka's abort, the controller's error, the twin's reflex)
ERROR_MARKERS = ('aborted by reflex', 'REFLEX', 'Control command', 'libfranka: ', 'franka::ControlException',
                 'ControlException')

# substring of the error name -> (key, spoken, terminal); the first match wins, so the specific ones come first
REASONS = (
    ('joint_velocity_violation', 'joint_velocity', 'joint too fast',
     'joint_velocity_violation: a joint past its speed envelope (q̇_max, or near a position limit)'),
    ('joint_position_limits_violation', 'joint_limit', 'joint limit', 'a joint beyond its position limit'),
    ('self_collision_avoidance_violation', 'self_collision', 'self collision', 'the FR3 too close to itself'),
    ('cartesian_reflex', 'collision', 'collision', 'Cartesian reflex: a contact force over the collision threshold'),
    ('joint_reflex', 'collision', 'collision', 'joint reflex: an external torque over the collision threshold'),
    ('power_limit_violation', 'power', 'power limit', 'power_limit_violation: the motors asked too much power'),
    ('tau_j_range_violation', 'torque', 'torque limit', 'tau_j_range_violation: a joint torque out of range'),
    ('communication_constraints_violation', 'communication', 'connection too slow',
     'communication_constraints_violation: the 1 kHz loop missed packets (PC load? network? RT pinning?)'),
    ('control_command_success_rate', 'communication', 'connection too slow',
     'the control command success rate fell (packets lost on the FCI link)'),
    ('max_goal_pose_deviation', 'deviation', 'too far from the command', 'max_goal_pose_deviation_violation'),
    ('instability_detected', 'instability', 'unstable', 'instability_detected: the controller oscillated'),
)
_NAME = re.compile(r'([a-z_]+_(?:violation|reflex|rate|detected|discontinuity))')


def parse_reason(line: str) -> Optional[Tuple[str, str, str]]:
    """(key, spoken, terminal) of a log line naming a stop reason, else None."""
    if not any(m in line for m in ERROR_MARKERS):
        return None
    for needle, key, spoken, terminal in REASONS:
        if needle in line:
            return key, spoken, terminal
    m = _NAME.search(line)
    if m is not None and ('reflex' in line.lower() or 'abort' in line.lower()):
        return 'other', 'halted by the robot', m.group(1)
    return None


class StopReasonParser:
    """Fed line by line with the robot layer's output: the stop reasons it names, once per stop line."""

    def __init__(self):
        self.last = None

    def feed(self, line: str) -> Optional[Tuple[str, str, str]]:
        return parse_reason(line)


def motion_hint(history: Sequence[Tuple[float, Sequence[float]]], q_min: Sequence[float], q_max: Sequence[float],
                tcp: Optional[Callable[[Sequence[float]], Sequence[float]]] = None,
                limit_margin: float = math.radians(3.0), fast_tcp: float = 1.0,
                fast_joint: float = 0.85, qdot_max: Optional[Sequence[float]] = None) -> Tuple[str, str]:
    """(spoken, terminal) hint from the joint states before a stop: '' when nothing stands out.

    history: (t, q) oldest first, the last ~0.5 s before the stop.
    A joint within limit_margin of a limit wins; then the TCP faster than fast_tcp [m/s], then a joint above
    fast_joint of its speed limit.
    """
    if not history:
        return '', ''
    t_last, q_last = history[-1]
    for j, (q, lo, hi) in enumerate(zip(q_last, q_min, q_max)):
        if q - lo < limit_margin or hi - q < limit_margin:
            side = 'lower' if q - lo < limit_margin else 'upper'
            return (f'joint {j + 1} at its limit',
                    f'joint {j + 1} at {math.degrees(q):.1f} deg, {side} limit '
                    f'{math.degrees(lo if side == "lower" else hi):.1f} deg')
    older = [h for h in history if t_last - h[0] >= 0.08]
    if not older:
        return '', ''
    t0, q0 = older[-1]
    dt = t_last - t0
    if dt <= 0:
        return '', ''
    if tcp is not None:
        p0, p1 = tcp(q0), tcp(q_last)
        v = math.dist(p0, p1) / dt
        if v > fast_tcp:
            return 'the arm was fast', f'TCP {v:.2f} m/s just before'
    if qdot_max is not None:
        ratios = [abs(b - a) / dt / m for a, b, m in zip(q0, q_last, qdot_max) if m > 0]
        if ratios and max(ratios) > fast_joint:
            j = max(range(len(ratios)), key=lambda i: ratios[i])
            return (f'joint {j + 1} fast', f'joint {j + 1} at {100 * ratios[j]:.0f} % of its speed limit')
    return '', ''
