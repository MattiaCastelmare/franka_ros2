"""Position tracking and nullspace damping shared by the baseline experiments.

Robotics 2: 13_CartesianControl, slides 8 and 11; and
02_KinematicRedundancy_2, slides 7 and 13.
Gravity is already compensated by the simulator.
"""

import numpy as np

from fr3_sim.controllers.base import StudentController

from fr3_sim.methods.cartesian_tracking import CartesianAccelerationTracking
from fr3_sim.methods.circle_reference import CircleReference
from fr3_sim.methods.singular_tracking import CartesianSingularityHandling


class PositionTrackingController(StudentController):
    """Track the fingertip position with minimum-norm joint acceleration."""

    def __init__(self, robot, params, dt):
        super().__init__(robot, params, dt)
        self.p_initial = robot.position(params['initial_q'])
        self.reference = self._make_reference(self.p_initial, params)
        tracking = params.get('tracking', {})
        self.cartesian_tracking = CartesianAccelerationTracking(
            tracking.get('kp_position', 100.0), tracking.get('kd_position', 20.0))
        self.kp_position = self.cartesian_tracking.kp_position
        self.kd_position = self.cartesian_tracking.kd_position
        singularity = tracking.get('singularity')
        self.singularity_handling = (CartesianSingularityHandling(singularity)
                                     if singularity is not None else None)

    def _make_reference(self, start_position, params):
        """Allow experiment adapters to reuse the tracking law with another path."""
        circle = params.get('circle', {})
        return CircleReference(
            start_position,
            radius=circle.get('radius', 0.04),
            period=circle.get('period', 4.0),
            ramp=circle.get('ramp', 1.0),
            laps=circle.get('laps', 2),
            yaw=circle.get('yaw', 0.0),
        )

    def update(self, t, q, dq):
        """Return joint torques without gravity compensation."""
        p_ref, v_ref, a_ref = self.reference.sample(t)
        p = self.robot.position(q)
        J = self.robot.jacobian_pos(q)
        position_error = p_ref - p
        velocity_error = v_ref - J @ dq

        # Cartesian PD with acceleration feedforward (lecture 13, slide 11).
        a = self.cartesian_tracking.acceleration(a_ref, position_error, velocity_error)

        # Minimum-norm Cartesian tracking component (lecture 02, slide 7).
        nullspace, diagnostics = None, {}
        if self.singularity_handling is None:
            J_pinv = np.linalg.pinv(J)
        else:
            J_pinv, nullspace, diagnostics = self.singularity_handling.inverse(J)
        qdd_task = J_pinv @ (a - self.robot.jdot_dq(q, dq))
        M = self.robot.mass_matrix(q)

        # Each array is a snapshot: the runner retains these values until saving.
        self.log = {
            'p_ref': p_ref.copy(),
            'v_ref': v_ref.copy(),
            'a_ref': a_ref.copy(),
        }
        if isinstance(self.reference, CircleReference):
            self.log['circle_center'] = self.reference.center.copy()
        self.log.update({
            'p_initial': self.p_initial.copy(),
            'position_error': position_error.copy(),
            'velocity_error': velocity_error.copy(),
            'tracking_acceleration': a.copy(),
        })
        self.log.update(diagnostics)
        qdd_command = self._add_nullspace(q, dq, J, J_pinv, M, qdd_task, nullspace)
        self.log['qdd_command'] = qdd_command.copy()
        return M @ qdd_command + self.robot.coriolis(q, dq)

    def _add_nullspace(self, q, dq, J, J_pinv, M, qdd_task, nullspace=None):
        """Combine task acceleration with any nullspace contribution."""
        return qdd_task


class DampedTrackingController(PositionTrackingController):
    """Add only velocity damping in the position Jacobian's null space."""

    def __init__(self, robot, params, dt):
        super().__init__(robot, params, dt)
        self.kd_nullspace = float(params.get('tracking', {}).get('kd_nullspace', 4.0))
        if not np.isfinite(self.kd_nullspace) or self.kd_nullspace < 0.0:
            raise ValueError('kd_nullspace must be finite and nonnegative')
        normal = np.asarray(params['wall_geometry']['normal'], dtype=float)
        if normal.shape != (3,) or not np.all(np.isfinite(normal)):
            raise ValueError('wall normal must contain three finite values')
        length = np.linalg.norm(normal)
        if not np.isfinite(length) or length <= 0.0:
            raise ValueError('wall normal must have a finite, nonzero norm')
        self.mass_direction = normal / length

    def _add_nullspace(self, q, dq, J, J_pinv, M, qdd_task, nullspace=None):
        N = np.eye(7) - J_pinv @ J if nullspace is None else nullspace
        dq_null = N @ dq
        qdd_null = self._nullspace_acceleration(q, N, dq_null)

        self.log['dq_null'] = dq_null.copy()
        self.log['qdd_null'] = qdd_null.copy()

        # m_n = 1 / (n.T J M^-1 J.T n), reusing the tracking matrices.
        # This adds no mass-gradient torque or mass-minimization objective.
        J_n = self.mass_direction @ J
        inverse_mass = float(J_n @ np.linalg.solve(M, J_n))
        self.log['mass_kg'] = 1.0 / inverse_mass if inverse_mass > 0.0 else np.inf
        return qdd_task + qdd_null

    def _nullspace_acceleration(self, q, N, dq_null):
        return -self.kd_nullspace * dq_null
