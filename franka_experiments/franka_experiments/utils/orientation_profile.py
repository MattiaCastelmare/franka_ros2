"""Tool orientation along a cyclic path with the least tilt the joint ranges allow (21/11/2026).

task:=circular held the start orientation (TCP down) all along the circle. On the iisy that caps a
vertical circle in front of the robot at ~10 cm of radius: on the top of the loop joint_5 (and
joint_3 at the sides) run into the task limits. Letting the tool tilt only where it must, a circle
of 20 cm needs at most ~31 deg (10 deg on average), 25 cm ~48 deg (IK sweep of 21/11/2026).

min_tilt_profile solves, at n phases of one loop, the posture that keeps the TCP on the path with
the smallest rotation away from the reference orientation R0, inside [lo, hi] (SLSQP, warm-started
along the loop). The result is stored as world-frame rotation vectors w(φ), R(φ) = Exp(w(φ))·R0,
interpolated by a periodic cubic spline, so the reference, its angular velocity
ω = J_l(w)·w'(φ)·φ̇ and acceleration are smooth and continuous over the seam.
"""

from __future__ import annotations

import numpy as np
import pinocchio as pin


def _left_jacobian(w: np.ndarray) -> np.ndarray:
    """SO(3) left Jacobian: d/dt Exp(w) · Exp(w)ᵀ = [J_l(w)·ẇ]^ (pinocchio's Jexp3 is the right one)."""
    return pin.Jexp3(-np.asarray(w, dtype=np.float64))


class OrientationProfile:
    """R(φ) = Exp(w(φ))·R_base over φ ∈ [0, 1) (periodic); R_base can be re-anchored (rebase)."""

    def __init__(self, phases, rotvecs, R0):
        from scipy.interpolate import CubicSpline
        phases = np.asarray(phases, dtype=np.float64)
        w = np.asarray(rotvecs, dtype=np.float64)
        # periodic spline: append the first sample at φ = 1
        self._spl = CubicSpline(np.append(phases, 1.0), np.vstack([w, w[:1]]), bc_type='periodic')
        self._d1 = self._spl.derivative(1)
        self._R0 = np.asarray(R0, dtype=np.float64).copy()
        self.R_base = self._R0.copy()
        self.tilts = np.degrees(np.linalg.norm(w, axis=1))

    def rebase(self, R_start) -> None:
        """Apply the profile's rotations to R_start instead of R0 (the start orientation measured)."""
        self.R_base = np.asarray(R_start, dtype=np.float64).copy()

    def rotation(self, phi: float) -> np.ndarray:
        return pin.exp3(self._spl(phi % 1.0)) @ self.R_base

    def omega_phi(self, phi: float) -> np.ndarray:
        """dR/dφ as a world angular rate per unit phase."""
        p = phi % 1.0
        return _left_jacobian(self._spl(p)) @ self._d1(p)

    def reference(self, phi: float, phi_dot: float, phi_ddot: float, h: float = 1e-4):
        """(R, ω, α) at phase φ with phase rate φ̇ and acceleration φ̈ (world frame)."""
        R = self.rotation(phi)
        wp = self.omega_phi(phi)
        dwp = (self.omega_phi(phi + h) - self.omega_phi(phi - h)) / (2.0 * h)
        return R, wp * phi_dot, dwp * phi_dot ** 2 + wp * phi_ddot


def smooth_rotvecs(rotvecs, sigma: float) -> np.ndarray:
    """Circular Gaussian smoothing of the n periodic samples (sigma in samples; 0 = as they are).

    9/12/2026: where a joint reaches its bound in the sweep the least tilt goes from 0 to growing with a
    corner, and the cubic spline through the samples turns it into an angular-acceleration spike (robot
    CBF-C runs: q̈ of joint_5 +0.6 -> -2.4 -> +1.9 rad/s² in 0.3 s at the lower sides of the circle, the
    OSC's own command). sigma 2 (of 48): joint q̈ peaks 165/119/104 -> 39/42/26 deg/s² (j5/j3/j2), the
    joint pushed ~1.5 deg past the margin (offline, circle r 0.20, margin 15)."""
    w = np.asarray(rotvecs, dtype=np.float64)
    if sigma <= 0.0:
        return w
    n = len(w)
    k = np.arange(n)
    out = np.empty_like(w)
    for i in range(n):
        d = np.minimum(np.abs(k - i), n - np.abs(k - i))
        g = np.exp(-0.5 * (d / sigma) ** 2)
        out[i] = (g / g.sum()) @ w
    return out


def min_tilt_profile(model, frame_id: int, q_idx, q_seed, R0, path_position, lo, hi,
                     n: int = 48, tol_pos: float = 2e-3, smooth: float = 0.0):
    """Least-tilt orientation along one loop of path_position(φ), φ ∈ [0, 1).

    Returns (profile, info) with info = dict(ok, max_tilt_deg, mean_tilt_deg, max_pos_err, q_path).
    ok is False if some phase could not be reached inside [lo, hi] (the TCP more than tol_pos off).
    smooth: smooth_rotvecs sigma [samples] on the result (q_path stays the unsmoothed sweep).
    """
    from scipy.optimize import minimize
    data = model.createData()
    q_idx = list(q_idx)
    qf = pin.neutral(model)
    lo, hi = np.asarray(lo, float), np.asarray(hi, float)
    bounds = list(zip(lo, hi))

    def fk(q):
        qf[q_idx] = q
        pin.framesForwardKinematics(model, data, qf)
        return data.oMf[frame_id]

    q = np.clip(np.asarray(q_seed, float), lo, hi)
    phases = np.arange(n) / n
    rotvecs, q_path, worst = [], [], 0.0
    for phi in phases:
        p = np.asarray(path_position(phi), float)
        q0 = q.copy()
        res = minimize(
            lambda x: float(np.sum(pin.log3(fk(x).rotation @ R0.T) ** 2)) + 1e-3 * float(np.sum((x - q0) ** 2)),
            q0, method='SLSQP', bounds=bounds,
            constraints=[{'type': 'eq', 'fun': lambda x: fk(x).translation - p}],
            options={'maxiter': 200, 'ftol': 1e-10})
        q = np.clip(res.x, lo, hi)
        M = fk(q)
        worst = max(worst, float(np.linalg.norm(M.translation - p)))
        rotvecs.append(pin.log3(M.rotation @ R0.T))
        q_path.append(q.copy())
    # a rotation vector path must not jump by 2π between samples
    prof = OrientationProfile(phases, smooth_rotvecs(rotvecs, smooth), R0)
    info = dict(ok=worst <= tol_pos, max_tilt_deg=float(prof.tilts.max()),
                mean_tilt_deg=float(prof.tilts.mean()), max_pos_err=worst, q_path=np.array(q_path))
    return prof, info
