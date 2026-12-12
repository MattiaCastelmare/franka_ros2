"""Lateral evasion: what to do when backing off is no longer physically possible.

Every obstacle row asks to accelerate the control point ALONG n̂. With the acceleration box the authority along n̂ is

    a_max = Σⱼ max(aⱼ·lb_j, aⱼ·ub_j)        [m/s²]

so nulling a closing rate ḣ < 0 takes ḣ²/(2·a_max); when that exceeds the gap h, no admissible q̈ keeps the barrier
positive and the QP just pays slack. Getting out of the swept volume SIDEWAYS is usually far cheaper, but needs the
obstacle's direction of travel, which only the tracked 3D velocity has.

Escape direction: with d = p_robot − p_obs and the obstacle along v̂, d_⊥ = d − (d·v̂)v̂ is the miss distance, so d̂_⊥
grows it fastest (not n̂: for a glancing approach the two are nearly orthogonal). Head-on (‖d_⊥‖ → 0) every
perpendicular is equal and the tie goes to the one the arm accelerates along hardest (max ‖êᵀJ_p‖, a 2×2
eigenproblem).

It enters as a BIAS on q̈_nom, never as a row: a row would compete with the barrier for the same slack, a bias only
spends the part of q̈ the barrier leaves free; a wrong direction costs tracking error, never a violated barrier.
Separate from ``tangential_bias`` (which uses the arm's own intent when one direction is blocked); the two add.
Pure numpy.
"""

from __future__ import annotations

from typing import Optional, Tuple

import numpy as np


def normal_brake_authority(a: np.ndarray, acc_lb: np.ndarray,
                           acc_ub: np.ndarray, *, eta: float = 1.0) -> float:
    """[m/s²] the largest ``aᵀq̈`` the acceleration box allows, exact and separable:

        max{ aᵀq̈ : lb ≤ q̈ ≤ ub } = Σⱼ max(aⱼ·lbⱼ, aⱼ·ubⱼ)

    The robot's real authority along n̂ in THIS configuration (it collapses near a singularity).

    Args:
        a: (nv,) the row direction ``n̂ᵀJ_p``.
        acc_lb / acc_ub: (nv,) the box handed to the QP (pass the velocity-tightened one).
        eta: fraction reserved for this (the budget also serves the other rows and the task).

    Returns:
        A non-negative authority; 0.0 = no leverage ("cannot brake at all").
    """
    a = np.asarray(a, dtype=np.float64).ravel()
    lb = np.asarray(acc_lb, dtype=np.float64).ravel()
    ub = np.asarray(acc_ub, dtype=np.float64).ravel()
    return max(float(eta) * float(np.sum(np.maximum(a * lb, a * ub))), 0.0)


def evasion_urgency(h: float, h_dot: float, brake_authority: float, *,
                    engage_ratio: float = 0.7, h_floor: float = 0.01) -> float:
    """How badly the normal direction is losing, a weight in ``[0, 1]``:

        stop = ḣ² / (2·a_max),   r = stop / max(h, h_floor)

    r ≥ 1: the robot cannot stop the gap closing whatever the QP does. The weight is a SMOOTHSTEP over
    [engage_ratio, 1] (a hard switch on a vision quantity would jerk the arm sideways and back on noise; starting
    before r = 1 leaves the evasion room to work).

    Args:
        h: [m] barrier value; ≤ 0 saturates the weight.
        h_dot: [m/s] ``aᵀq̇ − v_obs``, positive = separating (only the closing half gives urgency).
        brake_authority: [m/s²] from :func:`normal_brake_authority`.
        engage_ratio: where the ramp starts.
        h_floor: [m] floor on the denominator.

    Returns:
        0.0 when receding, with ample braking distance or no authority; 1.0 when braking cannot succeed.
    """
    if h_dot >= 0.0:
        return 0.0                       # separating: nothing to escape from
    if brake_authority <= 1e-9:
        # No leverage along n̂ at all. Braking is not merely insufficient, it is
        # unavailable — the most urgent case there is, and the one where moving
        # sideways is the only option left.
        return 1.0
    stop = (h_dot * h_dot) / (2.0 * brake_authority)
    r = stop / max(float(h), float(h_floor))
    lo = float(engage_ratio)
    if r <= lo:
        return 0.0
    if r >= 1.0:
        return 1.0
    s = (r - lo) / (1.0 - lo)
    return float(s * s * (3.0 - 2.0 * s))          # smoothstep


def escape_direction(
    d_vec: np.ndarray,
    v_obs_vec: np.ndarray,
    Jp: Optional[np.ndarray] = None,
    *,
    v_min: float = 0.05,
    perp_min: float = 0.02,
) -> Optional[np.ndarray]:
    """(3,) unit direction that grows the miss distance fastest, or ``None`` (no meaningful lateral: no bias).

    Args:
        d_vec: (3,) ``p_robot − p_obs``, base frame.
        v_obs_vec: (3,) obstacle velocity from the track, base frame.
        Jp: (3, nv) point Jacobian, only to break the head-on tie (``None``: a deterministic geometric choice).
        v_min: [m/s] below this the obstacle's direction is noise.
        perp_min: [m] below this offset the approach is head-on.
    """
    d = np.asarray(d_vec, dtype=np.float64).ravel()
    v = np.asarray(v_obs_vec, dtype=np.float64).ravel()
    if d.size != 3 or v.size != 3 or not (np.all(np.isfinite(d))
                                          and np.all(np.isfinite(v))):
        return None
    v_norm = float(np.linalg.norm(v))
    if v_norm < float(v_min):
        return None
    v_hat = v / v_norm

    d_perp = d - float(d @ v_hat) * v_hat
    n_perp = float(np.linalg.norm(d_perp))
    if n_perp >= float(perp_min):
        return d_perp / n_perp

    # ── Head-on: every perpendicular direction is geometrically equivalent ──
    # Pick the one the arm can actually move along. Build an orthonormal basis
    # (u1, u2) of the plane ⊥ v̂ and maximise ‖(c₁u₁ + c₂u₂)ᵀJp‖ over unit c,
    # which is the top eigenvector of the 2×2 Gram matrix M Mᵀ with
    # M = [u₁ᵀJp ; u₂ᵀJp]. Closed form, no SVD, deterministic.
    u1 = np.cross(v_hat, np.array([0.0, 0.0, 1.0]))
    if float(np.linalg.norm(u1)) < 1e-6:
        u1 = np.cross(v_hat, np.array([0.0, 1.0, 0.0]))
    u1 /= np.linalg.norm(u1)
    u2 = np.cross(v_hat, u1)
    u2 /= np.linalg.norm(u2)
    if Jp is None:
        e = u1
    else:
        M = np.vstack([u1 @ np.asarray(Jp, dtype=np.float64),
                       u2 @ np.asarray(Jp, dtype=np.float64)])   # (2, nv)
        w, V = np.linalg.eigh(M @ M.T)
        c = V[:, int(np.argmax(w))]
        e = c[0] * u1 + c[1] * u2
        n_e = float(np.linalg.norm(e))
        if n_e < 1e-9:
            e = u1
        else:
            e = e / n_e
    # Sign: the eigenvector's is arbitrary, so resolve it toward whatever tiny
    # perpendicular offset does exist (keep going the way we are already off
    # the line), and deterministically otherwise — an unresolved sign would
    # flip frame to frame and the arm would shake instead of moving.
    ref = d_perp if n_perp > 1e-12 else np.array([1.0, 1.0, 1.0])
    if float(e @ ref) < 0.0:
        e = -e
    elif float(e @ ref) == 0.0 and float(e[np.argmax(np.abs(e))]) < 0.0:
        e = -e
    return e


def evasion_bias(rows, *, gain: float, max_bias: float,
                 min_leverage: float = 1e-3) -> np.ndarray:
    """(nv,) acceleration bias to ADD to ``q̈_nom`` (exact zeros when nothing is engaged).

    Args:
        rows: ``(g, w)`` pairs: g = êᵀJ_p (nv,) the escape direction in joint space, w ∈ [0, 1] its urgency.
        gain: [rad/s²] bias at full urgency for one control point.
        max_bias: [rad/s²] norm cap on the total (independent of how many control points face the obstacle).
        min_leverage: rows with ``‖g‖`` below this are dropped (the arm cannot move that way).
    """
    # The accumulator is sized from the FIRST row, whatever its urgency, so the
    # return shape is (nv,) for any non-empty input. Sizing it from the first
    # ENGAGED row instead returned a zero-length array when every row was idle,
    # which is a different type for the same meaning — and a caller adding it to
    # q̈_nom would broadcast-fail or, worse, silently produce an empty result.
    bias = None
    for g, w in rows:
        g = np.asarray(g, dtype=np.float64).ravel()
        if bias is None:
            bias = np.zeros(g.size)
        if w <= 0.0:
            continue
        n_g = float(np.linalg.norm(g))
        if n_g < min_leverage or not np.isfinite(n_g):
            continue
        bias += float(w) * (g / n_g)
    if bias is None:
        return np.zeros(0)                     # no rows at all
    bias *= float(gain)
    n_b = float(np.linalg.norm(bias))
    if max_bias > 0.0 and n_b > max_bias:
        bias *= max_bias / n_b
    return bias
