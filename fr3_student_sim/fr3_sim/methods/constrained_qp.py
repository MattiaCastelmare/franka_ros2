"""Weighted acceleration QP with shared hard joint/torque validation.

OSQP setup, numeric updates, persistent warm starts and acceptance checks are
shared with historical solvers without importing their implementations.
"""
from __future__ import annotations

from dataclasses import dataclass
from time import perf_counter

import numpy as np
import osqp
from scipy import sparse


class QPInfeasibleError(RuntimeError):
    """No verified constrained solution is available; never reuse a stale command."""


@dataclass(frozen=True)
class AccelerationQPResult:
    """Verified command and diagnostics from the single weighted solve."""

    acceleration: np.ndarray
    status: int
    iterations: int
    max_violation: float
    milliseconds: float


def _positive(value, name):
    array = np.asarray(value, dtype=float)
    if array.ndim != 0 or not np.isfinite(array) or array <= 0.0:
        raise ValueError(f'{name} must be a finite positive scalar')
    return float(array)


def _positive_integer(value, name):
    number = _positive(value, name)
    if isinstance(value, (bool, np.bool_)) or not number.is_integer():
        raise ValueError(f'{name} must be a positive integer')
    return int(number)


def _boolean(value, name):
    if not isinstance(value, (bool, np.bool_)):
        raise ValueError(f'{name} must be a boolean')
    return bool(value)


def _array(value, shape, name):
    array = np.asarray(value, dtype=float)
    if array.shape != shape or not np.all(np.isfinite(array)):
        raise ValueError(f'{name} must have shape {shape} and finite entries')
    return array


class _ConstrainedAccelerationQP:
    """Shared OSQP setup, updates and validation of joint/torque limits."""

    def __init__(self, n=7, settings=None):
        self.n = _positive_integer(n, 'n')
        values = {
            'feasibility_tolerance': 2e-4,
            'eps_abs': 1e-6,
            'eps_rel': 1e-6,
            'max_iter': 1000,
            'check_termination': 10,
            'polish': False,
            'adaptive_rho': True,
            'rho': 0.1,
        }
        incoming = dict(settings or {})
        unknown = set(incoming) - set(values)
        if unknown:
            raise ValueError(f'unknown QP settings: {sorted(unknown)}')
        values.update(incoming)
        self.feasibility_tolerance = _positive(values.pop('feasibility_tolerance'),
                                              'feasibility_tolerance')
        for key in ('eps_abs', 'eps_rel', 'rho'):
            values[key] = _positive(values[key], key)
        for key in ('max_iter', 'check_termination'):
            values[key] = _positive_integer(values[key], key)
        for key in ('polish', 'adaptive_rho'):
            values[key] = _boolean(values[key], key)
        # OSQP renamed these settings in 1.0; support both installed interfaces.
        if int(osqp.__version__.split('.')[0]) >= 1:
            values['polishing'] = values.pop('polish')
            values['warm_starting'] = True
        else:
            values['warm_start'] = True
        values['verbose'] = False
        self.settings = values
        self._primary = None
        self._P_pattern = sparse.triu(np.ones((self.n, self.n)), format='csc')
        self._P_rows = self._P_pattern.indices
        self._P_columns = np.repeat(np.arange(self.n), np.diff(self._P_pattern.indptr))

    def _matrix(self, values):
        """Keep explicit zeros so numerical updates never alter CSC sparsity."""
        result = sparse.csc_matrix(np.ones(values.shape))
        result.data[:] = values.ravel(order='F')
        return result

    def _hessian(self, values):
        result = self._P_pattern.copy()
        result.data[:] = values[self._P_rows, self._P_columns]
        return result

    def _run(self, level, P, linear, A, lower, upper):
        started = perf_counter()
        solver = getattr(self, '_' + level)
        if solver is None:
            solver = osqp.OSQP()
            solver.setup(P=self._hessian(P), q=linear, A=self._matrix(A),
                         l=lower, u=upper, **self.settings)
            setattr(self, '_' + level, solver)
        else:
            solver.update(Px=P[self._P_rows, self._P_columns], q=linear,
                          Ax=A.ravel(order='F'), l=lower, u=upper)
        result = solver.solve()
        return result, 1e3 * (perf_counter() - started)

    def _violation(self, acceleration, M, c, lower, upper, torque_limits):
        if acceleration is None:
            return np.inf
        acceleration = np.asarray(acceleration, dtype=float)
        if acceleration.shape != (self.n,) or not np.all(np.isfinite(acceleration)):
            return np.inf
        torque = M @ acceleration + c
        return float(max(0.0, np.max(lower - acceleration),
                         np.max(acceleration - upper),
                         np.max(np.abs(torque) - torque_limits)))

    def _solve_qp(self, P, linear, M, c, lower, upper, torque_limits, A, l, u,
                  *, description='QP'):
        try:
            result, milliseconds = self._run('primary', P, linear, A, l, u)
        except Exception as exc:
            raise QPInfeasibleError(f'{description} solver failed: {exc}') from exc
        violation = self._violation(result.x, M, c, lower, upper, torque_limits)
        if result.info.status_val not in (1, 2) or violation > self.feasibility_tolerance:
            raise QPInfeasibleError(
                f'{description} has no verified solution: {result.info.status} '
                f'(status={result.info.status_val}, iterations={result.info.iter}, '
                f'hard violation={violation:.6g})')
        return AccelerationQPResult(np.asarray(result.x, dtype=float).copy(),
                                    int(result.info.status_val), int(result.info.iter),
                                    violation, milliseconds)

    def _joint_torque_rows(self, M, c, lower, upper, torque_limits):
        M = _array(M, (self.n, self.n), 'M')
        c = _array(c, (self.n,), 'c')
        lower = _array(lower, (self.n,), 'lower')
        upper = _array(upper, (self.n,), 'upper')
        torque_limits = _array(torque_limits, (self.n,), 'torque_limits')
        if np.any(torque_limits <= 0.0):
            raise ValueError('torque_limits must be positive')
        if np.any(lower > upper):
            joint = int(np.argmax(lower - upper))
            raise QPInfeasibleError(
                f'contradictory acceleration bounds for joint {joint + 1}: '
                f'lower={lower[joint]:.6g} > upper={upper[joint]:.6g}')
        return (np.vstack((np.eye(self.n), M)), np.r_[lower, -torque_limits - c],
                np.r_[upper, torque_limits - c])


class WeightedAccelerationQP(_ConstrainedAccelerationQP):
    """One solve penalizes tracking error and deviation from the preference."""

    def __init__(self, n=7, settings=None, *, tracking_weight):
        super().__init__(n, settings)
        self.tracking_weight = _positive(tracking_weight, 'tracking.qp_weight')

    def solve(self, J, task_target, preference, M, c, lower, upper, torque_limits):
        A, l, u = self._joint_torque_rows(M, c, lower, upper, torque_limits)
        weighted_J_T = self.tracking_weight * J.T
        P = weighted_J_T @ J + np.eye(self.n)
        linear = -weighted_J_T @ task_target - preference
        return self._solve_qp(P, linear, M, c, lower, upper, torque_limits, A, l, u)
