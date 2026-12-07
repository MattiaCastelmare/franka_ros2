"""Continuous circular tracking with online mass reduction for two laps."""
from __future__ import annotations

import numpy as np

from fr3_sim.controllers.weighted_qp_tracking import WeightedQPTrackingController
from fr3_sim.methods.circle_reference import CircleReference
from fr3_sim.methods.joint_limits import vector


class Controller(WeightedQPTrackingController):
    """Track consecutive circles using one constrained QP at each update."""

    def __init__(self, robot, params, dt):
        circle = params.get('circle', {})
        reference = CircleReference(robot.position(params['initial_q']),
                                    radius=circle.get('radius', 0.04),
                                    period=circle.get('period', 4.0),
                                    ramp=circle.get('ramp', 1.0),
                                    laps=circle.get('laps', 2),
                                    yaw=circle.get('yaw', 0.0))
        super().__init__(robot, params, dt, reference)
        q0 = vector(params['initial_q'], 7, 'initial_q')
        if np.any(q0 < self.limits.q_lower) or np.any(q0 > self.limits.q_upper):
            raise ValueError('initial_q must respect configured hard position margins')

    def update(self, t, q, dq):
        tau = super().update(t, q, dq)
        complete = not self.done and t >= self.reference.end_time - 1e-12
        self.log['trial_complete'] = float(complete)
        if complete:
            self.done = True
        return tau
