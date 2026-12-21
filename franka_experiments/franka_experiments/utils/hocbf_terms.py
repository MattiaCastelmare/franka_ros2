"""R10 (opt-in): the two terms of the distance barrier's second derivative the HOCBF row omits.

For a control point (CP) p on a capsule axis and an obstacle set O that TRANSLATES rigidly with velocity v_o and
acceleration a_o, let phi(x) = dist(x, O) and h = phi(p) - const (capsule radius, dilation margin, d_safe). Where phi
is twice differentiable (p outside O, unique closest point),

    h_dot  = n^T v_rel,                         n = grad phi = (p - o)/||p - o||,  v_rel = J_p qdot - v_o
    h_ddot = n^T J_p qddot + n^T Jdot_p qdot + kappa - n^T a_o,     kappa = v_rel^T (grad^2 phi) v_rel = n_dot^T v_rel

The HOCBF row  h_ddot + k1 h_dot + k0 h_bar >= 0  is therefore EXACT only with kappa and -n^T a_o in it. The shipped
row omits both (equivalently, it assumes kappa = 0 and a_o = 0). This module computes LOWER BOUNDS of both terms from
perceived quantities only, so that adding them to the row's known part can never be more permissive than the true
second derivative under the stated assumptions.

Geometric term (kappa)
----------------------
Facts (D):
  * Universal upper bound, any closed set: |x|^2 - phi(x)^2 = max_a (2 a^T x - |a|^2) is convex, so
    grad^2 phi <= (I - n n^T)/phi and kappa <= ||v_perp||^2 / phi. No geometric assumption.
  * Convex O: grad^2 phi >= 0, so kappa >= 0. Sphere of radius R: kappa = ||v_perp||^2/(R + phi).
  * Without a shape model there is NO positive lower bound: a flat face gives kappa = 0, a concave one kappa < 0.
    A constant curvature radius (the legacy enable_curvature_term) is therefore an assumption, not a bound.
  * Under rigid translation kappa = n_dot^T v_rel for ANY geometry, and n_dot is observable: the perceived normal is
    published every frame. This is what is used here, so no shape is assumed.

Estimator: least-squares slope s of the perceived normal over a short window (per component, with the residual
standard error), kappa_hat = s^T v_rel, and

    sigma^2  = sum_j v_rel_j^2 se_j^2 + s^T P_vv s          (slope error; tracker velocity covariance)
    kappa_lb = kappa_hat - t_{N-2} sigma                      (one-sided 97.5 %, Student t with N-2 dof)
    kappa    = min(max(kappa_lb, 0), ||v_perp||^2 / d_ctr)

The max(., 0) keeps the term one-directional: it never tightens below the shipped row (which already assumes
kappa = 0) and relaxes it only where the measurement shows, with confidence, that the normal turns WITH the relative
motion. The min(.) is the universal bound above (perceived d_ctr >= true axis distance when the perceived point lies
on the true surface, so the cap is conservative).

Obstacle-acceleration term (-n^T a_o)
-------------------------------------
  * 'bound' (robust): with a DECLARED bound ||a_o|| <= a_max on the obstacle class, -n^T a_o >= -a_max for every n.
    Exact as a bound; the bound itself is a modelling assumption that the caller states.
  * 'estimate' (uncertainty-aware, directional): -n^T a_o >= -n^T a_hat - z sigma_a, sigma_a the 1-sigma
    acceleration uncertainty of the tracker (not on the wire: a configured value), combined with the bound as
    max(., -a_max) and capped at 0 (no relaxation from an estimated acceleration: the estimate is one perception
    latency old and no jerk bound is available to bridge that latency).
No numerical differentiation is done here: a_hat is the tracker's Kalman state.

Everything here is pure numpy, ROS-free and unit-tested (test/test_hocbf_terms.py).
"""
from __future__ import annotations

from typing import Optional, Sequence

import numpy as np

#: Two-sided 95 % (one-sided 97.5 %) Student-t quantiles by degrees of freedom; 1.96 beyond the table.
_T975 = {1: 12.706, 2: 4.303, 3: 3.182, 4: 2.776, 5: 2.571, 6: 2.447, 7: 2.365, 8: 2.306, 9: 2.262, 10: 2.228,
         11: 2.201, 12: 2.179, 13: 2.160, 14: 2.145, 15: 2.131, 20: 2.086, 30: 2.042}

#: Fewest normal samples a slope may be fitted from (2 residual dof).
MIN_SAMPLES = 4


def t975(dof: int) -> float:
    """One-sided 97.5 % Student-t quantile (conservative: rounds the dof DOWN to the nearest tabulated one)."""
    if dof < 1:
        return float('inf')
    if dof > 30:
        return 1.96
    return _T975[max(k for k in _T975 if k <= dof)]


def normal_rate_fit(samples: Sequence) -> Optional[dict]:
    """Least-squares time slope of the perceived unit normal, with its standard error.

    ``samples``: ``(t, n)`` pairs, one per PERCEPTION frame (duplicates of one capture time must be removed by the
    caller). Returns ``None`` with fewer than :data:`MIN_SAMPLES` samples or a degenerate time span. ``rate`` is the
    slope at the window's mean time ``t_mid``; ``se`` its per-component standard error from the fit residuals.
    """
    if len(samples) < MIN_SAMPLES:
        return None
    t = np.array([float(a) for a, _ in samples])
    V = np.stack([np.asarray(b, dtype=np.float64) for _, b in samples])
    if not (np.all(np.isfinite(t)) and np.all(np.isfinite(V))):
        return None
    dt = t - t.mean()
    sxx = float(dt @ dt)
    if sxx <= 1e-12:
        return None
    Vc = V - V.mean(axis=0)
    slope = (dt[:, None] * Vc).sum(axis=0) / sxx
    resid = Vc - dt[:, None] * slope[None, :]
    dof = len(t) - 2
    s2 = (resid ** 2).sum(axis=0) / dof
    return dict(rate=slope, se=np.sqrt(s2 / sxx), n=len(t), dof=dof, t_mid=float(t.mean()), span=float(np.ptp(t)))


def geometric_kappa_lower_bound(fit: Optional[dict], n_hat: np.ndarray, v_rel: np.ndarray,
                                vel_cov: Optional[np.ndarray], d_ctr: float) -> dict:
    """Lower bound on kappa = n_dot^T v_rel (see the module docstring) and its parts.

    Returns ``dict(kappa, kappa_hat, kappa_lb, sigma, cap, n)``. ``kappa`` is what goes into the row: 0.0 whenever the
    fit is missing or the inputs are not finite (the shipped row's own assumption), never negative, never above the
    universal cap ``||v_perp||^2 / d_ctr``.
    """
    n_hat = np.asarray(n_hat, dtype=np.float64)
    v_rel = np.asarray(v_rel, dtype=np.float64)
    v_perp = v_rel - n_hat * float(n_hat @ v_rel)
    cap = float(v_perp @ v_perp) / d_ctr if d_ctr > 1e-6 else 0.0
    out = dict(kappa=0.0, kappa_hat=float('nan'), kappa_lb=float('nan'), sigma=float('nan'), cap=cap,
               n=0 if fit is None else int(fit['n']))
    if fit is None or not np.all(np.isfinite(v_rel)) or not np.isfinite(cap):
        return out
    s = np.asarray(fit['rate'], dtype=np.float64)
    # Only the part of the slope orthogonal to n is a rotation of a UNIT vector; the radial part is fit noise.
    s = s - n_hat * float(n_hat @ s)
    k_hat = float(s @ v_rel)
    var = float((v_rel ** 2) @ (np.asarray(fit['se']) ** 2))
    if vel_cov is not None:
        P = np.asarray(vel_cov, dtype=np.float64).reshape(3, 3)
        if np.all(np.isfinite(P)):
            var += max(float(s @ P @ s), 0.0)
    sig = float(np.sqrt(max(var, 0.0)))
    k_lb = k_hat - t975(int(fit['dof'])) * sig
    k = min(max(k_lb, 0.0), cap) if np.isfinite(k_lb) else 0.0
    out.update(kappa=float(k), kappa_hat=k_hat, kappa_lb=float(k_lb), sigma=sig)
    return out


def obstacle_accel_lower_bound(n_hat: np.ndarray, *, mode: str, a_max: float,
                               a_hat: Optional[np.ndarray] = None, sigma_a: float = 0.0,
                               z: float = 1.96) -> float:
    """Lower bound beta <= -n^T a_o (m/s^2), added to the row's known part. Always in [-a_max, 0].

    mode 'bound': -a_max (needs only the declared bound). mode 'estimate': max(-a_max, min(0, -n^T a_hat - z sigma_a)),
    falling back to 'bound' when the estimate is missing or not finite. Any other mode, or a_max <= 0: 0.0.
    """
    a_max = float(a_max)
    if not np.isfinite(a_max) or a_max <= 0.0 or mode not in ('bound', 'estimate'):
        return 0.0
    if mode == 'bound' or a_hat is None:
        return -a_max
    a = np.asarray(a_hat, dtype=np.float64)
    n = np.asarray(n_hat, dtype=np.float64)
    if not (np.all(np.isfinite(a)) and np.all(np.isfinite(n)) and np.isfinite(sigma_a)):
        return -a_max
    b = -float(n @ a) - float(z) * max(float(sigma_a), 0.0)
    return float(max(-a_max, min(0.0, b)))
