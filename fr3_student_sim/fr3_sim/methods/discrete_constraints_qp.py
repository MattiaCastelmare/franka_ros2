"""Nominal next-sample limits with enough travel to brake from that sample."""

import numpy as np

from fr3_sim.methods.constrained_qp import QPInfeasibleError, WeightedAccelerationQP, _positive
from fr3_sim.methods.joint_limits import vector


# Simultaneous braking checked against the nominal model on both experiments.
DEFAULT_BRAKING_DECELERATION = (9.0, 8.0, 8.0, 15.0, 10.0, 23.0, 46.0)
DEFAULT_POSITION_RESERVE = 0.001


class DiscreteConstraintsQP(WeightedAccelerationQP):
    """Keep the one-step state within the nominal braking envelope."""

    def __init__(self, limits, dt, settings=None, *, tracking_weight,
                 braking_deceleration=DEFAULT_BRAKING_DECELERATION, position_reserve=0.0):
        super().__init__(len(limits.q_lower), settings, tracking_weight=tracking_weight)
        self.limits = limits
        self.dt = _positive(dt, 'control period')
        self.braking_deceleration = vector(
            braking_deceleration, self.n, 'safety.discrete_braking_deceleration', positive=True,
        )
        self._braking_scale = self.braking_deceleration * self.dt**2
        reserve = vector(position_reserve, self.n, 'safety.discrete_position_reserve', nonnegative=True)
        self.q_lower = limits.q_lower + reserve
        self.q_upper = limits.q_upper - reserve
        if np.any(self.q_lower >= self.q_upper):
            raise ValueError('safety.discrete_position_reserve must fit within the operational joint range')

    def acceleration_bounds(self, q, dq, *, plant_step=0.0):
        """Bound u using nominal next-sample speed, position and stopping distance."""
        q = vector(q, self.n, 'q')
        dq = vector(dq, self.n, 'dq')
        distance = np.stack((q - self.q_lower, self.q_upper - q))
        outward_speed = np.stack((-dq, dq))
        toward_limit = self._outward_acceleration_cap(distance, outward_speed, plant_step)
        velocity_lower = (-self.limits.velocity - dq) / self.dt
        velocity_upper = (self.limits.velocity - dq) / self.dt
        return np.maximum(-toward_limit[0], velocity_lower), np.minimum(toward_limit[1], velocity_upper)

    def _outward_acceleration_cap(self, distance, outward_speed, plant_step):
        """Invert the discrete stopping-distance condition for both joint limits."""
        check_between_steps = plant_step < self.dt
        at_limit = check_between_steps & (distance <= 0.0) & (outward_speed > 0.0)
        if np.any(at_limit):
            _, joint = np.argwhere(at_limit)[0]
            raise QPInfeasibleError(f'joint {joint + 1} is moving outward at or beyond its position limit')

        # Semi-implicit steps shorten the braking distance by plant_step*s/2 for
        # s >= 0. This cancels the extra travel in the next update's position.
        initial_travel = 0.5 * (self.dt - plant_step) * outward_speed
        budget = distance - initial_travel
        nonnegative_budget = np.maximum(budget, 0.0)
        steps = np.floor((np.sqrt(1.0 + 8.0 * nonnegative_budget / self._braking_scale) - 1.0) / 2.0)
        triangular_travel = 0.5 * self._braking_scale * steps * (steps + 1.0)
        next_speed = (budget + triangular_travel) / (self.dt * (steps + 1.0))
        next_speed = np.where(budget < 0.0, 2.0 * budget / (self.dt + plant_step), next_speed)
        cap = (next_speed - outward_speed) / self.dt

        # A reversal inside this period can reach the limit before the next sample.
        must_reverse = (outward_speed > 0.0) & (distance < 0.5 * self.dt * outward_speed)
        must_reverse &= check_between_steps
        if np.any(must_reverse):
            stop_cap = -outward_speed[must_reverse]**2 / (2.0 * distance[must_reverse])
            cap[must_reverse] = np.minimum(cap[must_reverse], stop_cap)
        return cap
