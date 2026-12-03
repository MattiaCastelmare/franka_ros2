"""Continuous circular tracking with online mass reduction for two laps."""
from __future__ import annotations

import numpy as np

from fr3_sim.controllers.weighted_qp_tracking import WeightedQPTrackingController
from fr3_sim.methods.circle_reference import CircleReference
from fr3_sim.methods.joint_limits import vector


class Controller(WeightedQPTrackingController):
    """Track consecutive circles using one constrained QP at each update."""

    def __init__(self, robot, params, dt):
        online_params = dict(params)
        online_params.pop('q_posture_ref', None)
        if 'posture_gain' in params.get('tracking', {}):
            online_params['tracking'] = dict(params['tracking'], posture_gain=0.0)
        # Older circular YAMLs can supply their hard position margin and OSQP settings.
        qp_settings = dict(params.get('qp', {}))
        qp_settings.pop('primary_regularization', None)
        qp_settings.pop('equality_tolerance', None)
        online_params['qp'] = qp_settings
        safety = params.get('safety', {})
        legacy_soft = safety.get('soft_constraints', {})
        if legacy_soft.get('enabled', False):
            hard_margin = legacy_soft.get('hard_position_margin', 0.06)
            buffer = np.asarray(safety.get('position_margin', 0.15)) - np.asarray(hard_margin)
            online_params['safety'] = dict(safety, position_margin=hard_margin, braking_buffer=buffer)
        circle = params.get('circle', {})
        reference = CircleReference(robot.position(params['initial_q']),
                                    radius=circle.get('radius', 0.04),
                                    period=circle.get('period', 4.0),
                                    ramp=circle.get('ramp', 1.0),
                                    laps=circle.get('laps', 2))
        super().__init__(robot, online_params, dt, reference)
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
