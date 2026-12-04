"""SVD tracking inverses with independent task-nullspace projection."""

import numpy as np


class CartesianSingularityHandling:
    """Bound inverse gains while retaining the null space of the selected task.

    The relative cutoff applies to singular values of the physical Jacobian.
    Damping regularizes the tracking inverse. Nullspace projection uses the
    retained task directions without damping, so an exact rank loss remains
    dynamically decoupled. Truncating a nonzero direction allows leakage only
    through that discarded Cartesian direction.
    """

    def __init__(self, options):
        options = dict(options or {})
        self.rcond = float(options.get('rcond', 1e-3))
        self.damping = float(options.get('damping', 1e-3))
        if not np.isfinite(self.rcond) or not 0.0 < self.rcond < 1.0:
            raise ValueError('singularity.rcond must be finite and between zero and one')
        if not np.isfinite(self.damping) or self.damping < 0.0:
            raise ValueError('singularity.damping must be finite and nonnegative')

    def inverse(self, J, M=None):
        """Return the tracking inverse, acceleration projector and diagnostics.

        With inertia M, the projector N satisfies J M^-1 N.T = 0 for an
        exact rank loss. Its transpose projects secondary joint torques.
        """
        J = np.asarray(J, dtype=float)
        if J.ndim != 2 or not min(J.shape) or not np.all(np.isfinite(J)):
            raise ValueError('J must be a nonempty finite matrix')
        U, singular_values, Vt = np.linalg.svd(J, full_matrices=False)
        retained = singular_values > self.rcond * singular_values[0]
        task_axes = U[:, retained]
        diagnostics = {
            'jacobian_singular_values': singular_values.copy(),
            'jacobian_rank': int(np.count_nonzero(retained)),
            'jacobian_sigma_min': float(singular_values[-1]),
        }
        n = J.shape[1]
        if M is None:
            scales = singular_values[retained]
            basis = Vt[retained].T
            gains = scales / (scales**2 + self.damping**2)
            inverse = (basis * gains) @ task_axes.T
            projector = np.eye(n) - basis @ basis.T
            return inverse, projector, diagnostics

        M = np.asarray(M, dtype=float)
        if M.shape != (n, n) or not np.all(np.isfinite(M)):
            raise ValueError('M must be a finite square matrix matching J')
        factor = np.linalg.cholesky(M)
        if not diagnostics['jacobian_rank']:
            return np.zeros((n, J.shape[0])), np.eye(n), diagnostics

        # M = L L.T, so J L^-T is the Jacobian in inertia-scaled coordinates.
        reduced_J = task_axes.T @ J
        whitened_J = np.linalg.solve(factor, reduced_J.T).T
        left, scales, right = np.linalg.svd(whitened_J, full_matrices=False)
        basis = np.linalg.solve(factor.T, right.T)
        gains = scales / (scales**2 + self.damping**2)
        inverse = (basis * gains) @ left.T @ task_axes.T
        projector = np.eye(n) - basis @ right @ factor.T
        return inverse, projector, diagnostics
