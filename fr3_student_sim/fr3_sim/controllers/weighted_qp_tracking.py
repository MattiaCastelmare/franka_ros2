"""Cartesian tracking and online mass reduction with one constrained QP."""
from typing import NamedTuple

import numpy as np

from fr3_sim.controllers.base import StudentController
from fr3_sim.methods.cartesian_tracking import CartesianAccelerationTracking
from fr3_sim.methods.constrained_qp import QPInfeasibleError, WeightedAccelerationQP
from fr3_sim.methods.discrete_constraints_qp import (
    DEFAULT_BRAKING_DECELERATION, DEFAULT_POSITION_RESERVE, DiscreteConstraintsQP,
)
from fr3_sim.methods.joint_limits import JointLimits, vector
from fr3_sim.methods.mass_objective import DirectionalMassObjective
from fr3_sim.methods.singular_tracking import CartesianSingularityHandling
from fr3_sim.simulation.fr3_model import Q_MAX, Q_MIN


class TrackingGains(NamedTuple):
    mass: float
    damping: float
    posture: float = 0.0
    q_posture: np.ndarray | None = None


def gain_ramp(elapsed, duration):
    """Blend gains smoothly from zero to one on the current phase clock."""
    if duration == 0:
        return 1.0
    phase = min(max(float(elapsed / duration), 0.0), 1.0)
    return phase * phase * (3.0 - 2.0 * phase)


class WeightedQPTrackingController(StudentController):
    """Track a supplied reference with selectable nominal joint constraints."""

    def __init__(self, robot, params, dt, reference, *,
                 default_damping=10.0, default_ramp=0.5, default_mass_gain=0.1):
        super().__init__(robot, params, dt)
        if not np.isfinite(dt) or dt <= 0:
            raise ValueError('control period must be positive and finite')
        self.reference = reference
        tracking = params.get('tracking', {})
        singularity = tracking.get('singularity')
        self.singularity_handling = (CartesianSingularityHandling(singularity)
                                     if singularity is not None else None)
        self.tracking = CartesianAccelerationTracking(tracking.get('kp_position', 100.0),
                                                      tracking.get('kd_position', 20.0))
        self.startup_ramp_duration = float(tracking.get('startup_ramp_duration', default_ramp))
        mass = params['mass_minimization']
        self.mass_objective = DirectionalMassObjective(robot, mass['direction'])
        self._tracking_gains = TrackingGains(
            mass=float(mass.get('gain', default_mass_gain)),
            damping=float(tracking.get('nullspace_damping', default_damping)),
        )
        self._active_gains = self._tracking_gains
        for name, value in (('tracking.nullspace_damping', self._tracking_gains.damping),
                            ('tracking.startup_ramp_duration', self.startup_ramp_duration),
                            ('mass_minimization.gain', self._tracking_gains.mass)):
            if not np.isfinite(value) or value < 0:
                raise ValueError(f'{name} must be finite and nonnegative')
        safety = params.get('safety', {})
        self.joint_limit_method = safety.get('joint_limit_method', 'braking')
        if self.joint_limit_method not in ('braking', 'discrete'):
            raise ValueError('safety.joint_limit_method must be braking or discrete')
        self.limits = JointLimits(safety, braking=self.joint_limit_method == 'braking')
        qp_settings = params.get('qp', {})
        tracking_weight = tracking.get('qp_weight', 1000.0)
        if self.joint_limit_method == 'discrete':
            self.qp = DiscreteConstraintsQP(
                self.limits, dt, qp_settings, tracking_weight=tracking_weight,
                braking_deceleration=safety.get('discrete_braking_deceleration', DEFAULT_BRAKING_DECELERATION),
                position_reserve=safety.get('discrete_position_reserve', DEFAULT_POSITION_RESERVE),
            )
        else:
            self.braking_buffer = vector(safety.get('braking_buffer', 0.0), 7,
                                         'safety.braking_buffer', nonnegative=True)
            if np.any(2 * self.braking_buffer >= self.limits.q_upper - self.limits.q_lower):
                raise ValueError('safety.braking_buffer must fit within the configured joint range')
            self.qp = WeightedAccelerationQP(7, qp_settings, tracking_weight=tracking_weight)
        self.failure_damping = vector(params.get('failure_damping', [30, 30, 30, 20, 10, 10, 5]),
                                      7, 'failure_damping', positive=True)
        self.failure_reason = ''

    @property
    def mass_gain(self):
        return self._active_gains.mass

    @property
    def null_damping(self):
        return self._active_gains.damping

    @property
    def posture_gain(self):
        return self._active_gains.posture

    @property
    def q_posture(self):
        return self._active_gains.q_posture

    def update(self, t, q, dq):
        scale = gain_ramp(t, self.startup_ramp_duration)
        gains = self._tracking_gains
        return self._update_with_gains(t, q, dq, TrackingGains(scale * gains.mass, gains.damping), scale)

    def _update_with_gains(self, t, q, dq, gains, startup_scale):
        q, dq = np.asarray(q, dtype=float), np.asarray(dq, dtype=float)
        p_ref, v_ref, a_ref = self.reference.sample(t)
        p, J = self.robot.position(q), self.robot.jacobian_pos(q)
        M, c = self.robot.mass_matrix(q), self.robot.coriolis(q, dq)
        gravity = self.robot.gravity(q)
        M_inv = np.linalg.solve(M, np.eye(7))
        diagnostics = {}
        if self.singularity_handling is None:
            W = J @ M_inv @ J.T
            if np.linalg.eigvalsh(W)[0] <= 1e-8:
                raise ValueError('Cartesian inertia is singular at this configuration')
            Jbar = np.linalg.solve(W, J @ M_inv).T
            N = np.eye(7) - Jbar @ J
        else:
            Jbar, N, diagnostics = self.singularity_handling.inverse(J, M)

        ep, ev = p_ref - p, v_ref - J @ dq
        acceleration = self.tracking.acceleration(a_ref, ep, ev)
        target = acceleration - self.robot.jdot_dq(q, dq)
        mass, gradient = self.mass_objective.evaluate(q, J=J, M_inv=M_inv)
        tau_mass = -gains.mass * (N.T @ gradient)
        preference = Jbar @ target - gains.damping * (N @ dq) + M_inv @ tau_mass
        if gains.q_posture is not None:
            preference += gains.posture * (N @ (gains.q_posture - q))

        constraint_q, constraint_dq = q, dq
        if self.joint_limit_method == 'discrete' and self.actuator_delay > 0.0:
            delay = self.actuator_delay
            pending_acceleration = M_inv @ (self.tau_pending - c)
            constraint_dq = dq + delay * pending_acceleration
            constraint_q = q + delay * dq + 0.5 * delay * (delay + self.plant_step) * pending_acceleration
            M = self.robot.mass_matrix(constraint_q)
            c = self.robot.coriolis(constraint_q, constraint_dq)
            gravity = self.robot.gravity(constraint_q)

        # Limit the published torque and the nominal motor torque including gravity.
        halfwidth = self.limits.torque - 0.5 * np.abs(gravity)
        if np.any(halfwidth <= 0):
            raise QPInfeasibleError('no nonzero-width command/motor torque intersection')
        lower = upper = None
        try:
            if self.joint_limit_method == 'discrete':
                lower, upper = self.qp.acceleration_bounds(constraint_q, constraint_dq,
                                                           plant_step=self.plant_step)
            else:
                lower, upper = self.limits.braking_bounds(q, dq, position_buffer=self.braking_buffer)
            result = self.qp.solve(J, target, preference, M, c + 0.5 * gravity,
                                   lower, upper, halfwidth)
        except QPInfeasibleError as exc:
            self.failure_reason = str(exc)
            self.done = True
            tau = np.clip(-self.failure_damping * dq + 0.5 * gravity, -halfwidth, halfwidth)
            tau -= 0.5 * gravity
            u = np.linalg.solve(M, tau - c)
            status, iterations, milliseconds, violation = -1, 0, 0.0, np.nan
            if lower is None:
                lower = upper = np.full(7, np.nan)
        else:
            u = result.acceleration
            tau = M @ u + c
            status, iterations = result.status, result.iterations
            milliseconds, violation = result.milliseconds, result.max_violation

        self.log = {
            'p_ref': p_ref, 'v_ref': v_ref, 'a_ref': a_ref,
            'position_error': ep, 'velocity_error': ev, 'tracking_acceleration': acceleration,
            'mass_kg': mass, 'mass_gradient': gradient, 'tau_mass': tau_mass,
            'startup_scale': startup_scale, 'normal_speed': float(-self.mass_objective.normal @ (J @ dq)),
            'normal_speed_ref': float(-self.mass_objective.normal @ v_ref),
            'joint_limit_margin': np.minimum(q - Q_MIN, Q_MAX - q),
            'qdd_lower': lower, 'qdd_upper': upper, 'qdd_command': u,
            'task_acceleration_error': J @ u - target, 'tau_motor_predicted': tau + gravity,
            'qp_status': status, 'qp_iterations': iterations, 'qp_ms': milliseconds,
            'qp_constraint_violation': violation,
        }
        self.log.update(diagnostics)
        if self.joint_limit_method == 'discrete':
            position_step = 0.5 * self.dt * (self.dt + self.plant_step)
            self.log.update({
                'constraint_horizon_s': self.actuator_delay + self.dt,
                'q_next_predicted': constraint_q + self.dt * constraint_dq + position_step * u,
                'dq_next_predicted': constraint_dq + self.dt * u,
            })
        return tau
