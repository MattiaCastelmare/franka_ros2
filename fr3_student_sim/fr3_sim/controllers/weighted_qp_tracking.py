"""Cartesian tracking and online mass reduction with one constrained QP."""
import numpy as np

from fr3_sim.controllers.base import StudentController
from fr3_sim.methods.cartesian_tracking import CartesianAccelerationTracking
from fr3_sim.methods.constrained_qp import QPInfeasibleError
from fr3_sim.methods.discrete_constraints_qp import (
    DEFAULT_BRAKING_DECELERATION, DEFAULT_POSITION_RESERVE, DiscreteConstraintsQP,
)
from fr3_sim.methods.joint_limits import JointLimits, vector
from fr3_sim.methods.mass_objective import DirectionalMassObjective
from fr3_sim.methods.singular_tracking import CartesianSingularityHandling
from fr3_sim.simulation.fr3_model import Q_MAX, Q_MIN


def gain_ramp(elapsed, duration):
    """Activate mass reduction smoothly at startup."""
    if duration == 0:
        return 1.0
    phase = min(max(float(elapsed / duration), 0.0), 1.0)
    return phase * phase * (3.0 - 2.0 * phase)


class WeightedQPTrackingController(StudentController):
    """Track a supplied reference with discrete joint and torque constraints."""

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
        self.mass_gain = float(mass.get('gain', default_mass_gain))
        self.null_damping = float(tracking.get('nullspace_damping', default_damping))
        for name, value in (('tracking.nullspace_damping', self.null_damping),
                            ('tracking.startup_ramp_duration', self.startup_ramp_duration),
                            ('mass_minimization.gain', self.mass_gain)):
            if not np.isfinite(value) or value < 0:
                raise ValueError(f'{name} must be finite and nonnegative')
        safety = params.get('safety', {})
        if safety.get('joint_limit_method', 'discrete') != 'discrete':
            raise ValueError('safety.joint_limit_method must be discrete')
        self.joint_limit_method = 'discrete'
        self.limits = JointLimits(safety)
        qp_settings = params.get('qp', {})
        tracking_weight = tracking.get('qp_weight', 1000.0)
        self.qp = DiscreteConstraintsQP(
            self.limits, dt, qp_settings, tracking_weight=tracking_weight,
            braking_deceleration=safety.get('discrete_braking_deceleration', DEFAULT_BRAKING_DECELERATION),
            position_reserve=safety.get('discrete_position_reserve', DEFAULT_POSITION_RESERVE),
        )
        self.failure_damping = vector(params.get('failure_damping', [30, 30, 30, 20, 10, 10, 5]),
                                      7, 'failure_damping', positive=True)
        self.failure_reason = ''

    def update(self, t, q, dq):
        scale = gain_ramp(t, self.startup_ramp_duration)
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
        tau_mass = -scale * self.mass_gain * (N.T @ gradient)
        preference = Jbar @ target - self.null_damping * (N @ dq) + M_inv @ tau_mass

        constraint_q, constraint_dq = q, dq
        if self.actuator_delay > 0.0:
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
            lower, upper = self.qp.acceleration_bounds(constraint_q, constraint_dq,
                                                       plant_step=self.plant_step)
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
            'startup_scale': scale, 'normal_speed': float(-self.mass_objective.normal @ (J @ dq)),
            'normal_speed_ref': float(-self.mass_objective.normal @ v_ref),
            'joint_limit_margin': np.minimum(q - Q_MIN, Q_MAX - q),
            'qdd_lower': lower, 'qdd_upper': upper, 'qdd_command': u,
            'task_acceleration_error': J @ u - target, 'tau_motor_predicted': tau + gravity,
            'qp_status': status, 'qp_iterations': iterations, 'qp_ms': milliseconds,
            'qp_constraint_violation': violation,
        }
        self.log.update(diagnostics)
        position_step = 0.5 * self.dt * (self.dt + self.plant_step)
        self.log.update({
            'constraint_horizon_s': self.actuator_delay + self.dt,
            'q_next_predicted': constraint_q + self.dt * constraint_dq + position_step * u,
            'dq_next_predicted': constraint_dq + self.dt * u,
        })
        return tau
