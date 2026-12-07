"""Joint position, velocity and torque limits for nominal acceleration QPs."""

import numpy as np

from fr3_sim.simulation.fr3_model import DQ_MAX, Q_MAX, Q_MIN, TAU_MAX


def vector(value, size, name, *, positive=False, nonnegative=False):
    """Accept a finite scalar or a vector, with explicit configuration errors."""
    result = np.asarray(value, dtype=float)
    if result.ndim == 0:
        result = np.full(size, float(result))
    if result.shape != (size,) or not np.all(np.isfinite(result)):
        raise ValueError(f'{name} must contain {size} finite values or a scalar')
    if positive and np.any(result <= 0):
        raise ValueError(f'{name} must be positive')
    if nonnegative and np.any(result < 0):
        raise ValueError(f'{name} must be nonnegative')
    return result.copy()


class JointLimits:
    """Operational position, velocity and torque limits."""

    def __init__(self, params):
        self.margin = vector(params.get('position_margin', 0.15), 7,
                             'safety.position_margin', positive=True)
        if np.any(self.margin <= 0.05) or np.any(2 * self.margin >= Q_MAX - Q_MIN):
            raise ValueError('position_margin must exceed runner margin 0.05 rad and fit joints')
        self.q_lower, self.q_upper = Q_MIN + self.margin, Q_MAX - self.margin
        self.velocity = vector(params.get('velocity_max', DQ_MAX), 7,
                               'safety.velocity_max', positive=True)
        self.torque = vector(params.get('torque_max', TAU_MAX), 7,
                             'safety.torque_max', positive=True)
        if np.any(self.velocity > DQ_MAX) or np.any(self.torque > TAU_MAX):
            raise ValueError('velocity/torque limits cannot exceed simulator limits')
