"""Escape direction when the obstacle cannot be outrun: retreat, or step aside.

The joint velocity box bounds how fast a control point can separate along n̂, in closed form
(:func:`cbf_state_rows.retreat_speed_available`):

    v_avail = Σᵢ |(n̂ᵀJ_p)ᵢ|·q̇max,ᵢ        (2-3 m/s at the flange, 0.1-0.2 m/s on link_4 points along their weak normal)

An obstacle closing faster is NOT outrun whatever the gains. So:

    outrunnable  ⇔  n̂ᵀv_obs ≤ margin · v_avail  →  escape = +n̂ and NO bias (the barrier's retreat is the response)
    otherwise    →  the unit e ⟂ v̂_obs the arm moves along FASTEST, Σᵢ max((eᵀJ_p)ᵢ·q̇min,ᵢ, (eᵀJ_p)ᵢ·q̇max,ᵢ)

blended with a smooth ramp on r = n̂ᵀv_obs / (margin·v_avail), never a switch, and added to the objective as

    q̈_nom += gain · J_p⁺ · (accel · m · w · ê_escape),   m = ramp in the closing speed (0 at v_obs = 0)

Rows untouched: a wrong direction costs tracking error only. n̂ points OBSTACLE → CONTROL POINT (n̂ᵀJ_p q̇ > 0 is
separating). Pure numpy.
"""

from __future__ import annotations

from typing import Optional, Tuple

import numpy as np

from franka_experiments.utils.cbf_state_rows import retreat_speed_available


def outrun_ratio(v_close: float, v_avail: float, *, margin: float,
                 v_avail_floor: float = 0.0) -> float:
    """``r = n̂ᵀv_obs / (margin·max(v_avail, v_avail_floor))``; ``r ≤ 1`` is outrunnable. 0.0 for a receding or static
    obstacle, ``inf`` for a closing one against no retreat authority. The floor keeps low-leverage points (0.1 m/s on
    link_4's weak normal) from reading estimation noise as "cannot be outrun": their problem is leverage, not
    direction.
    """
    v = float(v_close)
    if v <= 0.0:
        return 0.0
    den = float(margin) * max(float(v_avail), float(v_avail_floor))
    if den <= 1e-9:
        return float('inf')
    return v / den


def blend_weight(r: float, *, ramp_start: float) -> float:
    """Smoothstep from 0 at ``r = ramp_start`` to 1 at ``r = 1``.

    Engaging BEFORE the situation is provably hopeless is the whole value: an
    evasion that starts at r = 1 starts at the moment it stops mattering.
    ``ramp_start ≥ 1`` degenerates to a step at r = 1 and is clamped just
    below it so the function stays continuous.
    """
    lo = min(float(ramp_start), 1.0 - 1e-6)
    if not np.isfinite(r):
        return 1.0
    if r <= lo:
        return 0.0
    if r >= 1.0:
        return 1.0
    s = (r - lo) / (1.0 - lo)
    return float(s * s * (3.0 - 2.0 * s))


def _plane_basis(v_hat: np.ndarray) -> Tuple[np.ndarray, np.ndarray]:
    u1 = np.cross(v_hat, np.array([0.0, 0.0, 1.0]))
    if float(np.linalg.norm(u1)) < 1e-6:
        u1 = np.cross(v_hat, np.array([0.0, 1.0, 0.0]))
    u1 /= np.linalg.norm(u1)
    u2 = np.cross(v_hat, u1)
    u2 /= np.linalg.norm(u2)
    return u1, u2


def lateral_direction(
    v_obs_vec: np.ndarray,
    Jp: np.ndarray,
    qdot_max: np.ndarray,
    d_vec: np.ndarray,
    *,
    v_min: float = 0.15,
    qdot_min: Optional[np.ndarray] = None,
    n_samples: int = 72,
) -> Optional[np.ndarray]:
    """(3,) unit direction ⟂ v_obs the arm can move along fastest, or ``None``.

    The achievable speed along e over the velocity box (convex in e) is maximised by sampling ``n_samples``
    directions on the circle ⟂ v̂ (deterministic). The sign goes toward d_⊥ = d − (d·v̂)v̂, d = p_robot − p_obs (the side
    the point is already on: the miss distance grows); head-on it is fixed deterministically, so it cannot flip.
    ``None`` when ‖v_obs‖ < v_min (direction = noise) or no direction has leverage.
    """
    v = np.asarray(v_obs_vec, dtype=np.float64).ravel()
    d = np.asarray(d_vec, dtype=np.float64).ravel()
    if v.size != 3 or d.size != 3 or not (np.all(np.isfinite(v)) and np.all(np.isfinite(d))):
        return None
    v_norm = float(np.linalg.norm(v))
    if v_norm < float(v_min):
        return None
    v_hat = v / v_norm
    u1, u2 = _plane_basis(v_hat)
    Jp = np.asarray(Jp, dtype=np.float64)
    g1, g2 = u1 @ Jp, u2 @ Jp
    th = np.linspace(0.0, np.pi, int(n_samples), endpoint=False)   # ±e share a value
    best, best_e = -1.0, None
    for c, s in zip(np.cos(th), np.sin(th)):
        f = retreat_speed_available(c * g1 + s * g2, qdot_max, qdot_min)
        if f > best + 1e-12:
            best, best_e = f, c * u1 + s * u2
    if best_e is None or best <= 1e-9:
        return None
    e = best_e / np.linalg.norm(best_e)
    d_perp = d - float(d @ v_hat) * v_hat
    if float(np.linalg.norm(d_perp)) > 1e-9:
        if float(e @ d_perp) < 0.0:
            e = -e
    elif float(e[int(np.argmax(np.abs(e)))]) < 0.0:
        e = -e
    return e


def escape_direction(
    n_hat: np.ndarray,
    v_obs_vec: np.ndarray,
    Jp: np.ndarray,
    qdot_max: np.ndarray,
    d_vec: np.ndarray,
    *,
    margin: float,
    ramp_start: float,
    v_min: float = 0.15,
    qdot_min: Optional[np.ndarray] = None,
    v_avail_floor: float = 0.0,
    v_close: Optional[float] = None,
) -> Tuple[np.ndarray, float, float]:
    """``(ê_escape, w, r)`` for one control point.

    ``v_close`` is the CONDITIONED closing speed the barrier uses (on the raw track vector the trigger fired on a
    static obstacle); the track VECTOR gives only the direction. ``ê_escape = normalise((1 − w)·n̂ + w·ê_lat)`` with
    ``w = blend_weight(r)``: the direction rotates smoothly from the normal retreat to the lateral escape. Without a
    lateral direction: ``(n̂, 0, r)``.
    """
    n = np.asarray(n_hat, dtype=np.float64).ravel()
    n = n / max(float(np.linalg.norm(n)), 1e-12)
    a = n @ np.asarray(Jp, dtype=np.float64)
    v = np.asarray(v_obs_vec, dtype=np.float64).ravel()
    v_c = float(n @ v) if v_close is None else float(v_close)
    r = outrun_ratio(v_c, retreat_speed_available(a, qdot_max, qdot_min),
                     margin=margin, v_avail_floor=v_avail_floor)
    w = blend_weight(r, ramp_start=ramp_start)
    if w <= 0.0:
        return n, 0.0, r
    e_lat = lateral_direction(v, Jp, qdot_max, d_vec, v_min=v_min, qdot_min=qdot_min)
    if e_lat is None:
        return n, 0.0, r
    e = (1.0 - w) * n + w * e_lat
    ne = float(np.linalg.norm(e))
    if ne < 1e-9:                       # n̂ and ê_lat exactly opposed at w = ½
        return e_lat, w, r
    return e / ne, w, r


def evasion_bias(
    e_escape: np.ndarray,
    Jp: np.ndarray,
    v_close: float,
    w: float,
    *,
    gain: float,
    accel: float,
    v_ref: float,
    max_bias: float,
    damping: float = 0.05,
) -> np.ndarray:
    """(nv,) acceleration bias to ADD to q̈_nom, or exact zeros:

        q̈_bias = gain · J_p⁺ · (accel · m · w · ê_escape),   m = clip(v_close/v_ref, 0, 1)

    Zero for a zero or receding v_obs (m) and while outrunnable (w). ``J_p⁺`` is damped,
    ``J_pᵀ(J_pJ_pᵀ + λ²I)⁻¹``, and ``max_bias`` caps the norm.
    """
    m = min(max(float(v_close) / float(v_ref), 0.0), 1.0) if v_ref > 0.0 else (1.0 if v_close > 0 else 0.0)
    Jp = np.asarray(Jp, dtype=np.float64)
    nv = Jp.shape[1]
    if m <= 0.0 or w <= 0.0 or gain <= 0.0 or accel <= 0.0:
        return np.zeros(nv)
    e = np.asarray(e_escape, dtype=np.float64).ravel()
    JJt = Jp @ Jp.T + (float(damping) ** 2) * np.eye(3)
    q_bias = float(gain) * (Jp.T @ np.linalg.solve(JJt, float(accel) * m * float(w) * e))
    nb = float(np.linalg.norm(q_bias))
    if max_bias > 0.0 and nb > max_bias:
        q_bias *= max_bias / nb
    return q_bias
