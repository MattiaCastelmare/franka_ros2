"""Extra HOCBF rows for the QP: self-collision, joint position limits, singularity, workspace, the retreat cap and
the task-space speed rows, plus the obstacle-row construction (ConstraintBuilder).

Self-collision and joint limits used to live outside the QP (a post-solve veto, a per-joint box clip), acting at the
last moment on one joint. As HOCBF rows they engage gradually and the QP spreads the correction across joints; the
velocity/position box stays underneath as the hard floor (a row can be relaxed by the slack, a box cannot).

Row convention (as the obstacle rows of cbf_safety_filter):

    aᵀ q̈ + s  ≥  −k1·(aᵀ q̇) − k0·h − ċ

so a builder returns ``(a, h, jdq, label)``. Pure numpy plus the caller's kinematics; no ROS.
"""

from __future__ import annotations

from typing import List, NamedTuple, Optional, Sequence, Tuple

import numpy as np

from franka_experiments.utils.cbf_zones import ladder_from_params, ZONE_ACTIVE
from franka_experiments.utils.iso_ssm import (
    protective_separation, ssm_speed_cap)
from franka_experiments.utils.cbf_evasion import (
    escape_direction,
    evasion_bias,
    evasion_urgency,
    normal_brake_authority,
)
from franka_experiments.utils.self_collision import (
    Capsule,
    segment_segment_closest,
)

Row = Tuple[np.ndarray, float, float, str]


# ── Joint position limits ────────────────────────────────────────────────────

#: Points of the tool the workspace rows constrain: (frame, offset in the frame) — the flange
#: fr3_link8 and the hand's TCP (fr3_hand_tcp, 0.1034 m along link8's z; the CBF model has no hand).
WORKSPACE_POINTS = (('fr3_link8', (0.0, 0.0, 0.0)), ('fr3_link8', (0.0, 0.0, 0.1034)))


def workspace_rows(p, Jp, Jpd_qd, pdot, *, z_min, z_max, reach_max, horizon, label):
    """HOCBF rows keeping one point inside the tool's workspace (base_link).

    Same convention as the obstacle rows, aᵀq̈ + jdq ≥ −k1·aᵀq̇ − k0·h:

        floor    h = p_z − z_min               a = +J_z     jdq = +(J̇q̇)_z
        ceiling  h = z_max − p_z               a = −J_z     jdq = −(J̇q̇)_z
        reach    h = R − r,  r = ‖p_xy‖, u = p_xy / r
                 ḣ = −uᵀṗ_xy,  ḧ = −uᵀp̈_xy − (‖ṗ_xy‖² − (uᵀṗ_xy)²) / r
                 a = −uᵀJ_xy                   jdq = −uᵀ(J̇q̇)_xy − (‖ṗ_xy‖² − (uᵀṗ_xy)²) / r

    A face emits a row only when h < horizon. Returns [(a, h, jdq, label), ...].
    """
    rows = []
    h = float(p[2] - z_min)
    if h < horizon:
        rows.append((Jp[2].copy(), h, float(Jpd_qd[2]), f'ws:z-@{label}'))
    h = float(z_max - p[2])
    if h < horizon:
        rows.append((-Jp[2], h, float(-Jpd_qd[2]), f'ws:z+@{label}'))
    r = float(np.hypot(p[0], p[1]))
    h = float(reach_max - r)
    if h < horizon and r > 1e-6:
        u = np.array([p[0], p[1]]) / r
        v = np.asarray(pdot[:2], float)
        curv = (v @ v - (u @ v) ** 2) / r
        rows.append((-(u @ Jp[:2]), h, float(-(u @ Jpd_qd[:2]) - curv), f'ws:r@{label}'))
    return rows


def joint_limit_rows(
    q: np.ndarray,
    q_min: np.ndarray,
    q_max: np.ndarray,
    margin: float,
    horizon: float,
    nv: int,
    qdot: Optional[np.ndarray] = None,
    a_auth: Optional[np.ndarray] = None,
    lead: float = 1.5,
) -> List[Row]:
    """HOCBF rows keeping each joint inside ``[q_min+margin, q_max-margin]``.

        upper:  h = q_max − margin − q ,  ḣ = −q̇  ⇒  a = −e_j
        lower:  h = q − margin − q_min ,  ḣ = +q̇  ⇒  a = +e_j

    ``ċ = 0`` exactly (ḧ = ∓q̈). A row is emitted only while ``h < horizon`` (beyond it the row is non-binding and
    would only grow ``n_c``), in a deterministic order (joint, then upper before lower) so the sparsity pattern and
    the warm start stay valid.

    With ``qdot`` and ``a_auth`` the horizon becomes ``max(horizon, lead·q̇²/(2·a))`` in the direction of travel only,
    so the row exists before the box's braking curve (which bites from h < q̇²/(2·a_auth)) clips the joint; otherwise
    the QP cannot trade that joint against the others. ``qdot=None`` = the fixed horizon.
    """
    rows: List[Row] = []
    vel_aware = qdot is not None and a_auth is not None
    for j in range(nv):
        # Stopping distance in the direction of travel, or 0 when the joint is
        # moving away from that limit (no inflation for a receding joint).
        if vel_aware:
            v = float(qdot[j])
            aa = max(float(a_auth[j]), 1e-9)
            stop_up = (v * v) / (2.0 * aa) if v > 0.0 else 0.0
            stop_lo = (v * v) / (2.0 * aa) if v < 0.0 else 0.0
            hor_up = max(horizon, lead * stop_up)
            hor_lo = max(horizon, lead * stop_lo)
        else:
            hor_up = hor_lo = horizon

        h_up = float(q_max[j] - margin - q[j])
        if h_up < hor_up:
            a = np.zeros(nv)
            a[j] = -1.0
            rows.append((a, h_up, 0.0, f'q{j + 1}+'))
        h_lo = float(q[j] - margin - q_min[j])
        if h_lo < hor_lo:
            a = np.zeros(nv)
            a[j] = 1.0
            rows.append((a, h_lo, 0.0, f'q{j + 1}-'))
    return rows


# ── Retreat cap ──────────────────────────────────────────────────────────────
# The HOCBF row bounds the separation rate only from below, so a violated barrier keeps accelerating the arm away.
# A cap row is the same direction n̂ᵀJ bounded from above, stored with a = −n̂ᵀJ so the generic G = [−A | −e_group]
# assembly turns it into an upper bound.


def retreat_cap_speed(
    v_obs: float,
    h_bar: float,
    *,
    base: float,
    obs_gain: float,
    depth_gain: float,
    depth_speed_ref: float,
    engage_gap: float,
    max_speed: float,
) -> float:
    """[m/s] fastest separation rate a control point may be given.

        ramp   = clip(max(v_obs,0) / depth_speed_ref, 0, 1)
        relief = max_speed · clip(h̄ / engage_gap, 0, 1)
        v_cap  = min(max_speed, base + obs_gain·max(v_obs,0) + depth_gain·max(−h̄,0)·ramp + relief)

    PROPORTIONALITY: how fast the robot may back away is set by how fast the obstacle comes in, not by how alarming
    the geometry looks. As a function of h̄ the cap is V-shaped with its minimum at the barrier:

    * ``h̄ ≥ engage_gap``: relief saturates the cap (ordinary task motion is not throttled). A ramp, not a gate, so
      the cap never steps in at the worst moment; ``engage_gap ≤ 0`` disables the relief.
    * ``h̄ = 0``: purely proportional, ``base + obs_gain·v_obs`` (at obs_gain 1 the gap is held: ḣ ≤ base).
    * ``h̄ < 0``: the depth term escalates, gated by ``ramp`` so a slow obstacle deep inside d_safe does not
      authorise a fast retreat (``depth_speed_ref ≤ 0`` disables the ramp).

    ``base`` is the creep left for a stationary obstacle. Once the obstacle leaves d_safe and stops closing the extra
    terms vanish. The bound is SOFT (its own slack, priced below the barrier's): a shaping policy, not a guarantee.
    """
    v = max(float(v_obs), 0.0)
    h = float(h_bar)
    ref = float(depth_speed_ref)
    gap = float(engage_gap)
    ramp = 1.0 if ref <= 0.0 else min(v / ref, 1.0)
    # gap <= 0 means NO relief, i.e. the cap applies at full strength at every
    # distance — the pre-ramp behaviour. Same convention as depth_speed_ref
    # above: a non-positive value disables the refinement rather than
    # reinterpreting it.
    relief = 0.0 if gap <= 0.0 else float(max_speed) * min(max(h / gap, 0.0), 1.0)
    return min(float(max_speed),
               float(base)
               + float(obs_gain) * v
               + float(depth_gain) * max(-h, 0.0) * ramp
               + relief)


def retreat_cap_rhs(
    A_cap: np.ndarray,      # (n, nv) the STORED rows, i.e. −n̂ᵀJ
    qdot: np.ndarray,       # (nv,) measured joint velocity
    cap_v: np.ndarray,      # (n,) per-row cap from retreat_cap_speed
    horizon: float,         # [s] enforcement horizon T
) -> np.ndarray:
    """RHS of the cap rows for ``G x ≤ h_qp``: with ``a = −n̂ᵀJ`` stored, the one-step bound
    ``n̂ᵀJ (q̇ + q̈·T) ≤ v_cap`` is ``h_qp = (v_cap − n̂ᵀJ q̇) / T`` with ``n̂ᵀJ q̇ = −(A_cap q̇)``. Uses the RAW q̇.
    """
    return (cap_v + A_cap @ qdot) / float(horizon)


def link_speed_cap(clearance: float, *, v_max: float, reaction_s: float) -> float:
    """[m/s] fastest a control point may travel: ``min(v_max, clearance / reaction_s)``.

    ``v_max`` is the flat ceiling (joint speed and task speed decouple on a folded or near-singular arm). The second
    term is geometric: the barrier is evaluated every ~``reaction_s`` (perception + QP + actuation), and a point
    faster than its remaining gap over that blind time can cross the barrier BETWEEN samples (tunnelling), which
    no k0/k1 tuning fixes.
    """
    return min(float(v_max), max(float(clearance), 0.0) / float(reaction_s))


def obstacle_link_speed_cap(clearance: float, *, v_max: float, d_safe: float,
                            v_at_d_safe: float) -> float:
    """:func:`link_speed_cap` for an OBSTACLE gap: ``min(v_max, v_at_d_safe · clearance / d_safe)``, i.e. the blind
    time is ``d_safe / v_at_d_safe``, so a smaller d_safe allows a closer, faster approach. Below the real blind time
    (~0.085 s) the anti-tunnelling guarantee is gone. Self-collision gaps keep :func:`link_speed_cap`.
    """
    t = max(float(d_safe), 1e-6) / max(float(v_at_d_safe), 1e-6)
    return link_speed_cap(clearance, v_max=v_max, reaction_s=t)


def link_speed_row(
    Jp: np.ndarray,         # (3, nv) point Jacobian
    qdot: np.ndarray,       # (nv,)
    v_allow: float,         # [m/s] from link_speed_cap
    activate_frac: float,   # emit only above this fraction of v_allow
    label: str,
) -> Optional[Tuple[np.ndarray, float, str]]:
    """One task-space speed row for a control point, or ``None``.

    ``‖ṗ‖ ≤ v_allow`` linearised along the direction the point is moving, ``v̂ᵀJp q̇ ≤ v_allow`` with
    ``v̂ = Jp q̇ / ‖Jp q̇‖`` (exact for the current motion). Stored as ``a = −v̂ᵀJp`` (an upper bound, RHS from
    :func:`retreat_cap_rhs`). ``None`` below ``activate_frac·v_allow``, where the row is non-binding.

    Returns:
        ``(a, v_allow, label)`` or ``None``.
    """
    v = Jp @ qdot
    speed = float(np.linalg.norm(v))
    if speed < activate_frac * v_allow or speed < 1e-9:
        return None
    v_hat = v / speed
    return (-(v_hat @ Jp), float(v_allow), label)


# ── Retreat authority ────────────────────────────────────────────────────────
# How fast CAN a control point back away along n̂? Exact and closed form: the joint boxes are products of intervals,
# so a linear form is maximised joint by joint. Near a singularity ‖a‖ and both numbers collapse.
# a = n̂ᵀJ_p with n̂ pointing OBSTACLE → CONTROL POINT, so aᵀq̇ > 0 is SEPARATING; the maxima do not depend on the sign.


def retreat_speed_available(
    a: np.ndarray,          # (nv,) the row direction n̂ᵀJ_p
    qdot_max: np.ndarray,   # (nv,) per-joint velocity bound actually ALLOWED
    qdot_min: Optional[np.ndarray] = None,   # (nv,) lower bound; None → −qdot_max
) -> float:
    """[m/s] the fastest this control point can separate along n̂:

        v_avail = max{ aᵀq̇ : q̇min ≤ q̇ ≤ q̇max } = Σᵢ max(aᵢ·q̇min,ᵢ, aᵢ·q̇max,ᵢ)

    (``Σᵢ |aᵢ|·q̇max,ᵢ`` for a symmetric box). Pass the bound the filter enforces (``velocity_box_margin·qdot_max``);
    ``qdot_min`` allows an asymmetric box. 0.0 for the zero row.
    """
    a = np.asarray(a, dtype=np.float64).ravel()
    ub = np.asarray(qdot_max, dtype=np.float64).ravel()
    lb = -ub if qdot_min is None else np.asarray(qdot_min, dtype=np.float64).ravel()
    return max(float(np.sum(np.maximum(a * lb, a * ub))), 0.0)


def retreat_accel_available(
    a: np.ndarray,          # (nv,)
    acc_lb: np.ndarray,     # (nv,) lower acceleration bound (< 0)
    acc_ub: np.ndarray,     # (nv,) upper acceleration bound (> 0)
) -> float:
    """[m/s²] max{ aᵀq̈ : lb ≤ q̈ ≤ ub } — the same separable maximum over the
    ACCELERATION box. Identical to :func:`cbf_evasion.normal_brake_authority`
    at ``eta = 1``; kept as a named twin of :func:`retreat_speed_available`
    so the two limits that bound a retreat read side by side.
    """
    return normal_brake_authority(a, acc_lb, acc_ub, eta=1.0)


def retreat_speed_reachable(
    a: np.ndarray,
    qdot: np.ndarray,       # (nv,) CURRENT joint velocity
    t: float,               # [s] time horizon, e.g. the pipeline's blind time
    *,
    qdot_max: np.ndarray,
    acc_lb: np.ndarray,
    acc_ub: np.ndarray,
    qdot_min: Optional[np.ndarray] = None,
) -> float:
    """[m/s] separation rate this point can have ``t`` seconds from now: ``min(v_avail, aᵀq̇_now + a_avail·t)``.

    Starts from the CURRENT rate: a point closing on the obstacle must cancel that first, so over a short ``t`` the
    result is negative (not clamped). ``t = 0`` gives ``aᵀq̇``, ``t → ∞`` gives ``v_avail``.
    """
    a = np.asarray(a, dtype=np.float64).ravel()
    v_now = float(a @ np.asarray(qdot, dtype=np.float64).ravel())
    v_avail = retreat_speed_available(a, qdot_max, qdot_min)
    a_avail = retreat_accel_available(a, acc_lb, acc_ub)
    return min(v_avail, v_now + a_avail * max(float(t), 0.0))


def retreat_displacement_reachable(
    a: np.ndarray,
    qdot: np.ndarray,
    t: float,
    *,
    qdot_max: np.ndarray,
    acc_lb: np.ndarray,
    acc_ub: np.ndarray,
    qdot_min: Optional[np.ndarray] = None,
) -> float:
    """[m] distance along n̂ after ``t`` seconds of maximal retreat (the integral of :func:`retreat_speed_reachable`):
    ``v_now·t + ½·a_avail·t²`` until ``v_avail``, then linear. Negative while a closing point brakes.
    """
    a = np.asarray(a, dtype=np.float64).ravel()
    t = max(float(t), 0.0)
    v_now = float(a @ np.asarray(qdot, dtype=np.float64).ravel())
    v_avail = retreat_speed_available(a, qdot_max, qdot_min)
    a_avail = retreat_accel_available(a, acc_lb, acc_ub)
    if v_now >= v_avail:
        return v_avail * t                          # already at the box: coast
    if a_avail <= 0.0:
        return v_now * t                            # cannot accelerate: coast
    t1 = (v_avail - v_now) / a_avail                # time to reach the box
    if t <= t1:
        return v_now * t + 0.5 * a_avail * t * t
    return v_now * t1 + 0.5 * a_avail * t1 * t1 + v_avail * (t - t1)


# ── Obstacle-velocity feedforward ────────────────────────────────────────────
# A second, separately tunable use of v_app (ported from the Berdini implementation):
#   (a) h_eff = h − min(v_app² / (2·a_obs), brake_max): the OBSTACLE's stopping distance under an assumed
#       deceleration (not the robot's braking, which the joint box owns);
#   (b) a feedforward on the row RHS with its own gain k_ff, so reactivity is not welded to k1 (which also sets the
#       barrier damping). Both are zero when v_app is zero.


def velocity_feedforward_terms(
    v_app: float,
    *,
    decel: float,        # [m/s²] assumed obstacle deceleration a_obs
    gain: float,         # [-]    k_ff on the RHS feedforward
    brake_max: float,    # [m]    clamp on the braking-distance tightening
) -> Tuple[float, float]:
    """``(h_brake, b_ff)`` for one obstacle row.

    Args:
        v_app: closing speed along n̂ [m/s]; negative (receding) contributes nothing.
        decel: assumed obstacle deceleration ``a_obs`` [m/s²].
        gain: ``k_ff``.
        brake_max: cap on ``h_brake`` [m] (unclamped, 2 m/s at 4 m/s² is 0.5 m: one artefact = a maximal retreat).

    Returns:
        ``h_brake`` to subtract from the barrier, and ``b_ff`` ALREADY SIGNED for ``G x ≤ h_qp`` (a larger h_qp is a
        looser row, so ``b_ff ≤ 0`` and the caller adds it; ``b += k_ff·v_app`` in the ``aᵀq̈ + s ≥ b`` convention).
    """
    v = max(float(v_app), 0.0)
    h_brake = min(v * v / (2.0 * float(decel)), float(brake_max))
    return h_brake, -float(gain) * v


def velocity_standoff(v_app: float, *, time_s: float, max_m: float) -> float:
    """[m] extra standoff PROPORTIONAL to the closing speed: ``h_std = min(time_s·max(v_app, 0), max_m)``,
    ``d_safe_eff = d_safe + h_std``.

    The v_h·T term of speed-and-separation monitoring: everything downstream of h (the row's −k0·h, the retreat
    cap's relief, the evasion urgency) engages earlier for a fast obstacle. The braking term of
    :func:`velocity_feedforward_terms` is quadratic and small at walking speeds; the two add. Tighten only.
    """
    return min(float(time_s) * max(float(v_app), 0.0), float(max_m))


def uncertainty_margin(
    n_hat: np.ndarray,
    vel_cov: Optional[np.ndarray],
    *,
    k_sigma: float,
    t_latency: float,
    margin_max: float,
) -> float:
    """[m] barrier tightening from the tracker's ADMITTED uncertainty: ``k_sigma · sqrt(n̂ᵀ P_vv n̂) · t_latency``.

    ``n̂ᵀP_vv n̂`` is the variance of the very scalar the barrier consumes, reported by the Kalman filter itself: it
    collapses as a track converges and inflates while it coasts. Times a latency it is a distance comparable with the
    barrier (unlike constant margins, which are wrong in both directions at once).

    Args:
        n_hat: (3,) unit normal, obstacle → control point.
        vel_cov: (3, 3) velocity covariance in the frame of ``n_hat``, or ``None`` (→ 0.0).
        k_sigma: standard deviations to reserve.
        t_latency: [s] blind time; the same ``link_speed_reaction_s`` the speed rows use.
        margin_max: [m] clamp, shared with the braking term.

    Returns:
        A NON-NEGATIVE tightening to subtract from the barrier (0.0 without a usable covariance).
    """
    if vel_cov is None or k_sigma <= 0.0:
        return 0.0
    P = np.asarray(vel_cov, dtype=np.float64)
    if P.shape != (3, 3) or not np.all(np.isfinite(P)):
        return 0.0
    n = np.asarray(n_hat, dtype=np.float64).ravel()
    # max(..., 0.0): P is positive semi-definite in exact arithmetic, but a
    # quadratic form can land at -1e-20 after a Joseph update plus a frame
    # rotation plus a float32 trip through the message, and sqrt of that is NaN
    # — which would propagate into h and out through the whole QP.
    var = max(float(n @ P @ n), 0.0)
    return float(min(k_sigma * np.sqrt(var) * t_latency, margin_max))


# ── Latency compensation ─────────────────────────────────────────────────────
# The barrier is built from where the obstacle WAS at capture and acted on t_blind later (48 ms median / 85 ms p95
# at 30 fps): a person at 1 m/s is 5-9 cm nearer than the row believes. The obstacle is moved forward by the track's
# own motion model and the uncertainty of doing so is priced, both as tightenings only.


def latency_compensation_terms(
    n_hat: np.ndarray,
    v_vec: Optional[np.ndarray],
    a_vec: Optional[np.ndarray],
    pos_cov: Optional[np.ndarray],
    pv_cov: Optional[np.ndarray],
    vel_cov: Optional[np.ndarray],
    *,
    t_blind: float,
    k_sigma: float,
    margin_max: float,
) -> Tuple[float, float]:
    """``(h_pred, h_unc)``: two NON-NEGATIVE tightenings of one obstacle row.

        h_pred  = max(n̂ᵀ(v·t + ½·a·t²), 0)                    (only the displacement that CLOSES the gap)
        P_pp(t) = P_pp + t·(P_pv + P_pvᵀ) + t²·P_vv           (constant-velocity propagation; hence the clamp)
        h_unc   = min(k_sigma · sqrt(n̂ᵀ P_pp(t) n̂), margin_max)

    A receding or lateral obstacle tightens nothing. Missing covariance blocks count as zero; a term that cannot be
    evaluated is 0.0, never a guess.
    """
    n = np.asarray(n_hat, dtype=np.float64).ravel()
    t = max(float(t_blind), 0.0)
    h_pred = 0.0
    if v_vec is not None:
        v = np.asarray(v_vec, dtype=np.float64).ravel()
        if v.size == 3 and np.all(np.isfinite(v)):
            dp = v * t
            if a_vec is not None:
                a = np.asarray(a_vec, dtype=np.float64).ravel()
                if a.size == 3 and np.all(np.isfinite(a)):
                    dp = dp + 0.5 * a * t * t
            h_pred = max(float(n @ dp), 0.0)
    h_unc = 0.0
    if k_sigma > 0.0:
        def blk(m):
            if m is None:
                return None
            m = np.asarray(m, dtype=np.float64)
            return m if m.shape == (3, 3) and np.all(np.isfinite(m)) else None
        Ppp, Ppv, Pvv = blk(pos_cov), blk(pv_cov), blk(vel_cov)
        P = np.zeros((3, 3))
        if Ppp is not None:
            P += Ppp
        if Ppv is not None:
            P += t * (Ppv + Ppv.T)
        if Pvv is not None:
            P += t * t * Pvv
        var = max(float(n @ P @ n), 0.0)
        h_unc = float(min(k_sigma * np.sqrt(var), margin_max))
    return h_pred, h_unc


# ── Soft prediction of the human rows ────────────────────────────────────────
# Where a limb WILL BE is a forecast, so it gets its own SOFT row: same a, ċ, v_obs and gains as the hard row, the
# barrier moved to the predicted limb, slack family G_PRED priced at rho_slack_prediction. The hard row never gives
# way (the reactive + predictive split of UA-PCBF, Busellato et al. 2025, with the Kalman covariance as uncertainty).


def human_prediction_tightening(
    n_hat: np.ndarray,
    v_vec: Optional[np.ndarray],
    pos_cov: Optional[np.ndarray],
    pv_cov: Optional[np.ndarray],
    vel_cov: Optional[np.ndarray],
    *,
    horizon_s: float,
    k_sigma: float,
    margin_max: float,
    v_max: float,
) -> Tuple[float, float]:
    """``(shift, margin)`` [m]: the soft row's barrier is ``h − shift − margin``.

        shift  = horizon_s · n̂ᵀv          (n̂ᵀv clamped to ±v_max)
        margin = min( k_sigma · sqrt( n̂ᵀ P_pp(horizon_s) n̂ ), margin_max )
        P_pp(t) = P_pp + t·(P_pv + P_pvᵀ) + t²·P_vv

    The margin is :func:`latency_compensation_terms`' propagated uncertainty at
    the prediction horizon instead of the blind time. The shift is SIGNED, unlike
    every hard tightening: a receding limb's forecast is farther away, the soft
    row comes out looser than the hard one and is simply never the binding one.
    A term that cannot be evaluated is 0.0.
    """
    n = np.asarray(n_hat, dtype=np.float64).ravel()
    shift = 0.0
    if v_vec is not None:
        v = np.asarray(v_vec, dtype=np.float64).ravel()
        if v.size == 3 and np.all(np.isfinite(v)):
            vn = float(np.clip(n @ v, -v_max, v_max))
            shift = float(horizon_s) * vn
    _, margin = latency_compensation_terms(
        n, None, None, pos_cov, pv_cov, vel_cov,
        t_blind=horizon_s, k_sigma=k_sigma, margin_max=margin_max)
    return shift, margin


# ── Sensor range uncertainty ─────────────────────────────────────────────────
# A stereo/structured-light sensor converts disparity to range (z = f·B/d), so a roughly constant disparity error
# σ_d gives a range error growing QUADRATICALLY with range: σ_z = z² / (f_px·baseline_m) · σ_d. Present from the
# first frame, independent of any track; fitted once offline (scripts/range_noise_calibration.py).


def sensor_range_uncertainty(
    z: float,
    *,
    f_px: float,
    baseline_m: float,
    sigma_d_px: float,
    k_sigma: float,
    margin_max: float,
) -> float:
    """[m] barrier tightening from the depth SENSOR's own range noise:

        sigma_z = z² / (f_px · baseline_m) · sigma_d_px,   margin = min(k_sigma · sigma_z, margin_max)

    Independent of and additive with :func:`uncertainty_margin` (tracker velocity covariance).

    Args:
        z: [m] raw camera-frame range of the winning pixel (not the surface gap, not a base-frame distance, which
            would bring the extrinsic's bias in).
        f_px: [px] focal length (fx ≈ fy on the RealSense).
        baseline_m: [m] the sensor's physical baseline (not calibration_check.baseline_m).
        sigma_d_px: [px] disparity error fitted by scripts/range_noise_calibration.py.
        k_sigma: standard deviations to reserve.
        margin_max: [m] clamp.

    Returns:
        A NON-NEGATIVE tightening; exactly 0.0 for z <= 0, non-finite input or a non-positive f_px·baseline_m.
    """
    zf = float(z)
    if not np.isfinite(zf) or zf <= 0.0 or k_sigma <= 0.0:
        return 0.0
    f = float(f_px)
    b = float(baseline_m)
    denom = f * b
    if not np.isfinite(denom) or denom <= 0.0:
        return 0.0
    sd = float(sigma_d_px)
    if not np.isfinite(sd) or sd < 0.0:
        return 0.0
    sigma_z = (zf * zf / denom) * sd
    if not np.isfinite(sigma_z):
        return 0.0
    mm = float(margin_max)
    if not np.isfinite(mm) or mm <= 0.0:
        return 0.0
    return float(min(k_sigma * sigma_z, mm))


# ── Risk-weighted slack ──────────────────────────────────────────────────────
# One slack per family relaxes every row of the family by the same amount. Weighting the slack column,
#
#     aᵢᵀq̈ + s_g · w_max/wᵢ ≥ bᵢ,
#
# makes the relief inversely proportional to criticality: the QP bends the distant row and holds the near one. The
# column is −w_max/wᵢ, not −1/wᵢ: the latter inflates the shared slack and its ½ρs² cost by up to w_max² (s_obs
# 3.0 → 15.0 in a replay); with w_max/wᵢ the most critical row keeps exactly −1.0 and rho_slack needs no retuning.
# The weight is the logistic of Flacco, Kröger, De Luca and Khatib (depth-space collision avoidance, ICRA 2012):
# V(d) = V_max / (1 + exp(α·(2d/ρ − 1))), continuous (no active-set chatter) and bounded at both ends.


def joint_limit_risk_margin(
    a: np.ndarray,          # the row's direction, ±e_j from joint_limit_rows
    h: float,               # the row's barrier value [rad]
    qdot: np.ndarray,       # (nv,) measured joint velocity
    a_auth: np.ndarray,     # (nv,) braking authority, eta·min(|acc_lb|,|acc_ub|)
) -> float:
    """Criticality ARGUMENT of a joint-limit row: the margin left after braking.

        h_score = h − q̇²/(2·a_auth)   while the joint is CLOSING on this limit (closing speed −a_j·q̇_j > 0)
        h_score = h                     otherwise

    On the raw h the weight stays neutral where the box's braking curve is already clipping the joint; the
    post-braking margin separates "near a limit" from "closing on a limit". The joint-space twin of the obstacle
    braking term.
    """
    j = int(np.argmax(np.abs(a)))
    closing = -float(a[j]) * float(qdot[j])
    if closing <= 0.0:
        return float(h)
    aa = max(float(a_auth[j]), 1e-9)
    return float(h) - (closing * closing) / (2.0 * aa)


def risk_slack_weight(
    h: float,
    *,
    w_max: float,    # weight at h <= 0; 1.0 disables the weighting
    rho: float,      # [m] distance of influence — the knee sits at h = rho/2
    alpha: float,    # sigmoid shape; larger = sharper transition
) -> float:
    """Criticality weight for one row's slack column, in [1, w_max]:

        sigma(h) = 1 / (1 + exp(alpha·(2h/rho − 1))),   w(h) = 1 + (w_max − 1)·sigma(h)

    ``h ≥ rho`` gives w ≈ 1 (a distant row: multiplier w_max/w ≈ w_max, it yields); ``h ≤ 0`` gives w ≈ w_max
    (multiplier ≈ 1, today's column). With the velocity feedforward on, h carries the braking distance, so the weight
    is velocity-aware for free.
    """
    z = float(alpha) * (2.0 * float(h) / float(rho) - 1.0)
    # exp overflows to inf for z >> 0, which is the correct limit (sigma -> 0);
    # guard only the warning, not the value.
    sigma = 1.0 / (1.0 + np.exp(np.clip(z, -700.0, 700.0)))
    return 1.0 + (float(w_max) - 1.0) * float(sigma)


# ── Self-collision ───────────────────────────────────────────────────────────

class SelfCollisionRowBuilder:
    """HOCBF rows for capsule pairs closing on each other.

        h = ‖p_a − p_b‖ − r_a − r_b − margin         (surface gap, p_a / p_b the closest points of the segments)
        a = n̂ᵀ(J_a − J_b),   ċ = n̂ᵀ(J̇_a − J̇_b) q̇

    Pairs come from ``self_collision.build_capsule_pairs`` minus the exclusion list; only pairs below the
    (velocity-aware) horizon produce a row, so a normal pose contributes nothing.
    """

    def __init__(
        self,
        capsules: Sequence[Capsule],
        pairs: Sequence[Tuple[int, int]],
        frame_ids: Sequence[int],
        arm_v_ids: Sequence[int],
        margin: float = 0.0,
        horizon: float = 0.15,
        max_rows: int = 4,
        lead_s: float = 0.0,
        release: float = 1.0,
        gap_vel_alpha: float = 0.6,
    ):
        if not capsules:
            raise ValueError(
                'no capsules — the URDF was built without with_sc:=true')
        self._caps = list(capsules)
        self._pairs = [(int(i), int(j)) for i, j in pairs]
        self._fids = [int(f) for f in frame_ids]
        # The *_sc model may carry joints the QP does not control (fingers, held at zero velocity): Jacobian rows are
        # projected onto the arm columns AFTER the full-width product.
        self._arm_v = np.asarray(arm_v_ids, dtype=np.intp)
        self._margin = float(margin)
        self._horizon = float(horizon)
        self._max_rows = int(max_rows)
        self._lead_s = float(lead_s)
        self._release = float(release)
        self._gap_vel_alpha = float(gap_vel_alpha)
        # Per-pair closing-speed tracking and engaged set, both keyed by the
        # pair's index in self._pairs — a fixed, finite key set (24 pairs), so
        # neither dict can grow without bound.
        self._gap_prev: dict = {}    # k -> (gap, stamp) at the last rebuild
        self._gap_vel: dict = {}     # k -> EMA'd closing speed [m/s], >0 = closing
        self._engaged: set = set()   # k of the pairs that produced a row last time
        self.last_lead = 0.0         # DIAGNOSTIC: largest anticipation used [m]

        n_cap = len(self._caps)
        self._loc_p1 = np.array([c.p1 for c in self._caps], dtype=np.float64)
        self._loc_p2 = np.array([c.p2 for c in self._caps], dtype=np.float64)
        self._radius = np.array([c.radius for c in self._caps])
        # Pre-allocated world endpoints, refilled each call.
        self._w1 = np.zeros((n_cap, 3))
        self._w2 = np.zeros((n_cap, 3))
        self.last_min_gap = float('inf')
        self.last_pair = ''

    @property
    def n_pairs(self) -> int:
        return len(self._pairs)

    @property
    def n_capsules(self) -> int:
        return len(self._caps)

    def describe(self) -> str:
        return (f'{len(self._caps)} capsules, {len(self._pairs)} pairs, '
                f'margin={self._margin:.3f} m, horizon={self._horizon:.3f} m, '
                f'max_rows={self._max_rows}')

    def _world_endpoints(self, kin) -> None:
        """Place every capsule using the *_sc frame placements from *kin*."""
        for c, fid in enumerate(self._fids):
            oMf = kin.data.oMf[fid]
            R, t = oMf.rotation, oMf.translation
            self._w1[c] = R @ self._loc_p1[c] + t
            self._w2[c] = R @ self._loc_p2[c] + t

    def _closing_speed(self, k: int, gap: float, stamp) -> float:
        """EMA'd rate at which pair *k*'s gap shrinks [m/s], > 0 = closing: finite difference between rebuilds (the
        Jacobian ḣ exists only for pairs already selected). 0.0 on first sight, without a stamp, or with an unusable Δt.
        """
        prev = self._gap_prev.get(k)
        self._gap_prev[k] = (gap, stamp)
        if prev is None or stamp is None or prev[1] is None:
            return 0.0
        dt = stamp - prev[1]
        if not (1e-4 < dt < 0.5):
            return 0.0                      # duplicate frame, or a clock jump
        v_raw = (prev[0] - gap) / dt        # >0 when the surfaces approach
        v = (self._gap_vel_alpha * self._gap_vel.get(k, 0.0)
             + (1.0 - self._gap_vel_alpha) * v_raw)
        self._gap_vel[k] = v
        return v

    def build(self, kin, v_full: np.ndarray, stamp=None) -> List[Row]:
        """Rows for the pairs inside the (velocity-aware) horizon.

        *kin* must be updated at the current q, q̇ with ``with_jdot=True`` (the caller pays FK once per tick). *v_full*
        is the FULL-width velocity of that model; returned rows are projected onto ``arm_v_ids``. *stamp* [s] feeds
        the anticipation; ``None`` = the fixed horizon.

        Engagement: a fixed horizon gives a fast pair a row that demands a large deceleration in one tick (a q̈ step,
        a torque spike, a firmware velocity reflex). So the horizon is ``horizon + lead_s·v_close``: the row appears
        while h̄ is still large and tightens continuously. v_close is clamped to the approaching half and the
        hysteresis only keeps rows longer, so no row the fixed horizon would emit is ever dropped.
        """
        self._world_endpoints(kin)
        self.last_min_gap = float('inf')
        self.last_pair = ''
        self.last_lead = 0.0

        # Cheap scan first: distance only, no Jacobians. Jacobians cost a
        # Pinocchio call each and are paid solely for the pairs that make a row.
        near: List[Tuple[float, int, np.ndarray, np.ndarray]] = []
        for k, (i, j) in enumerate(self._pairs):
            pa, pb, d = segment_segment_closest(
                self._w1[i], self._w2[i], self._w1[j], self._w2[j])
            gap = d - self._radius[i] - self._radius[j]
            if gap < self.last_min_gap:
                self.last_min_gap = gap
                self.last_pair = f'{self._caps[i].body[-6:]}/{self._caps[j].body[-6:]}'

            lead = self._lead_s * max(self._closing_speed(k, gap, stamp), 0.0)
            if lead > self.last_lead:
                self.last_lead = lead
            horizon_eff = self._horizon + lead
            # Hysteresis: an engaged pair keeps its row until the gap opens past release·horizon_eff (no row flicker,
            # no OSQP setup() per flicker).
            limit = horizon_eff * self._release if k in self._engaged else horizon_eff
            if gap - self._margin < limit:
                near.append((gap, k, pa, pb))

        if not near:
            self._engaged.clear()
            return []
        # Cap the row count: the closest pairs are the ones that matter, and an
        # unbounded n_c would churn OSQP's factorization.
        near.sort(key=lambda t: t[0])
        self._engaged = {k for _, k, _, _ in near[: self._max_rows]}
        rows: List[Row] = []
        for gap, k, pa, pb in near[: self._max_rows]:
            i, j = self._pairs[k]
            delta = pa - pb
            norm = float(np.linalg.norm(delta))
            if norm < 1e-9:
                continue                     # exactly coincident: no normal
            n_w = delta / norm

            Ja, Jad = kin.point_jacobian(self._fids[i], pa)
            Jb, Jbd = kin.point_jacobian(self._fids[j], pb)
            # Full-width first, then project: slicing the Jacobian before the
            # product would silently drop the coupling through the wrist.
            a_full = n_w @ (Ja - Jb)
            a = np.ascontiguousarray(a_full[self._arm_v], dtype=np.float64)
            jdq = float(n_w @ ((Jad - Jbd) @ v_full))
            h = float(gap - self._margin)
            if not (np.all(np.isfinite(a)) and np.isfinite(h) and np.isfinite(jdq)):
                continue
            rows.append((a, h, jdq,
                         f'sc:{self._caps[i].body[-6:]}/{self._caps[j].body[-6:]}'))
        return rows


# ── Construction helper ──────────────────────────────────────────────────────

def build_self_collision_builder(
    urdf_path: str,
    resolve_frame_id,
    arm_v_ids: Sequence[int],
    exclude_pairs: Optional[Sequence[str]] = None,
    margin: float = 0.0,
    horizon: float = 0.15,
    max_rows: int = 4,
    lead_s: float = 0.0,
    release: float = 1.0,
    gap_vel_alpha: float = 0.6,
) -> SelfCollisionRowBuilder:
    """Parse the ``*_sc`` capsules from *urdf_path* and wire up a builder. ``exclude_pairs`` drops pairs that can
    never collide (else several interpenetrate at the home pose just from the capsule approximation).
    """
    from franka_experiments.utils.self_collision import (
        build_capsule_pairs, parse_sc_capsules)

    with open(urdf_path) as fh:
        capsules = parse_sc_capsules(fh.read())
    if not capsules:
        raise RuntimeError(
            f'{urdf_path} has no *_sc links — generated without with_sc:=true?')
    pairs = build_capsule_pairs(capsules, list(exclude_pairs or []))
    if not pairs:
        raise RuntimeError('every capsule pair was excluded')

    fids = []
    for c in capsules:
        fid = resolve_frame_id(c.frame)
        if fid is None:
            raise RuntimeError(f'frame "{c.frame}" not in the Pinocchio model')
        fids.append(int(fid))

    return SelfCollisionRowBuilder(capsules, pairs, fids, arm_v_ids,
                                   margin=margin, horizon=horizon,
                                   max_rows=max_rows, lead_s=lead_s,
                                   release=release, gap_vel_alpha=gap_vel_alpha)


# ═════════════════════════════════════════════════════════════════════════════
#  The constraint set
# ═════════════════════════════════════════════════════════════════════════════
# Assembles every family into the matrices the QP solves. Stateful (barrier smoothing, obstacle-velocity filters,
# frame counters persist between rebuilds); runs at the constraint rate (50 Hz), never on the QP tick, which only
# reads the snapshot it returns.

FR3_JOINTS = [f'fr3_joint{i}' for i in range(1, 8)]
# Keys as they appear in franka_description/robots/fr3/joint_limits.yaml
FR3_JOINT_KEYS = [f'joint{i}' for i in range(1, 8)]

# One slack per CONSTRAINT FAMILY: a shared slack let a joint-limit row (radians) relax every self-collision row
# (metres) until the firmware fired its own reflex.
NV         = 7
#: Most CONSECUTIVE frames the residual's rotation guard may discard for one control point (fallback of
#: obstacle_velocity_rot_hold_s, which is the duration actually configured). Without a bound, a point alternating
#: between two patches every frame would freeze v_obs forever, stale and possibly low.
_ROT_HOLD_MAX = 3

#: [s] the duration the 3 frames above stood for, at the 30 Hz they were
#: measured at. Default for `obstacle_velocity_rot_hold_s`.
_ROT_HOLD_S = 0.10

#: Hard cap on the median history when its window is a DURATION. Only there to
#: bound memory if the stream stalls; the window does the filtering. A constant
#: on purpose — deriving it from a nominal rate is how a 30 Hz assumption would
#: creep back in and silently shorten an 84 Hz stream's window.
_VMED_MAX_TAPS = 64

#: [s] longest gap over which the identity test's physical term (obstacle_velocity_max·Δt) keeps growing: uncapped,
#: a control point back after seconds out of range would get a threshold no jump could trip.
_IDENT_DT_MAX = 0.2

G_OBS, G_SC, G_QLIM, G_SING, G_CAP, G_SPD, G_PRED, G_WS = 0, 1, 2, 3, 4, 5, 6, 7

#: Rate-independent tuning: see the module that documents why every
#: window on this path is a duration and not a frame count.
from franka_experiments.utils.rate_scaling import ema_alpha_for, frames_for

#: The link the ISO 'reduced' mode's 250 mm/s row is built on, and the one
#: ``iso_safety_monitor`` applies its copy of the same cap to (its
#: ``iso_tcp_link`` parameter defaults to this). Last entry of
#: ``robot.segment_links`` in fr3_complete.yaml.
FR3_TCP_LINK = 'fr3_link8'
N_SLACK = 8
GROUP_NAMES = ('obs', 'sc', 'qlim', 'sing', 'cap', 'spd', 'pred', 'ws')
NX = NV + N_SLACK   # [qddot(7), s_obs, s_sc, s_qlim, s_sing, s_cap, s_spd, s_pred, s_ws]
#: Families whose slack is a VIOLATION: everything but the soft prediction rows, whose
#: slack is the price of a preference (enable_human_prediction), never a breach.
HARD_GROUPS = tuple(g for g in range(N_SLACK) if g != G_PRED)

# Livelock escape (Phase 3c): obstacle rows closer than this [m] are all
# removed from the escape direction, up to this many of them.
_LOCK_ROW_H = 0.05
_LOCK_MAX_ROWS = 3

# h̄ stored on a rate-cap row (its RHS is overwritten in the QP tick): a large positive sentinel keeps cap rows out of
# n_active_cps (h̄ < 0) and of the CBFDIAG argmin without a mask and without inf in the arithmetic.
CAP_H_SENTINEL = 1.0e3


# ── Immutable snapshots (atomic-swap shared state) ───────────────────────────

class JointSnap(NamedTuple):
    q:     np.ndarray   # (NV,)
    qdot:  np.ndarray   # (NV,)
    stamp: float


class NomSnap(NamedTuple):
    qddot: np.ndarray   # (NV,)
    stamp: float


class Obstacle(NamedTuple):
    link: str
    d:    float
    pr:   np.ndarray    # closest point on robot, world frame
    ph:   np.ndarray    # closest point on human, world frame
    conf: float
    # ── Obstacle track (LinkDistance.track_id / frames_seen / …) ────────────
    # Defaults = "no track" (a publisher without tracking, pre-tracker bags): every consumer then contributes zero.
    v_vec: Optional[np.ndarray] = None   # (3,) obstacle velocity, BASE frame
    frames_seen: int = 0                 # perception UPDATES behind v_vec
    vel_cov: Optional[np.ndarray] = None  # (3, 3) cov of v_vec, BASE frame
    track_id: int = 0                    # 0 = no track (diagnostic only)
    # ── Latency compensation (enable_latency_compensation) ──────────────────
    a_vec: Optional[np.ndarray] = None   # (3,) obstacle acceleration, BASE
    pos_cov: Optional[np.ndarray] = None  # (3, 3) P_pp of the track position
    pv_cov: Optional[np.ndarray] = None   # (3, 3) P_pv cross block
    # ── Control-point identity ──────────────────────────────────────────────
    # 'link#k' with k POSITIONAL over every entry of the MultiLinkDistance, valid or not (the label
    # cbf_safety_filter._on_distances builds and perception_msgs uses for skip_keys): the key of every per-control-point
    # filter, so it must not depend on which rows survived. '' = no label (count kept rows: replay harness, tests).
    cp_label: str = ''
    # ── Sensor range uncertainty (enable_sensor_range_uncertainty) ──────────
    # RAW camera-frame range to this obstacle point [m] (LinkDistance.range_m), a property of this frame's pixel, never
    # gated on frames_seen. None contributes zero.
    range_m: Optional[float] = None
    # CAPTURE time of the message this entry came from; None = ObstacleSnap.t_cap.
    # Set per entry when several distance sources share one snapshot.
    t_cap: Optional[float] = None
    # Distance source: 0 = per_link_distances, k = extra_distance_topics[k - 1]
    src: int = 0


class ObstacleSnap(NamedTuple):
    items: tuple        # tuple[_Obstacle, ...]
    stamp: float        # RECEIPT time [s] (node clock): every staleness check uses this
    t_cap: float        # CAPTURE time [s] (MultiLinkDistance.header.stamp), used ONLY to differentiate d in
                        # _obstacle_speed (receipt time carries transport jitter); falls back to `stamp`


class ConstraintSnap(NamedTuple):
    A:         np.ndarray  # (n_c, NV)     aᵢ = n̂ᵢᵀ Jᵢ rows
    h_bar:     np.ndarray  # (n_c,)        barrier values h̄ᵢ
    jdot_qdot: np.ndarray  # (n_c,)        ċᵢ = n̂ᵢᵀ(J̇ᵢ q̇) at the snapshot q̇
    G:         np.ndarray  # (n_c, NV+1)   prebuilt [−A | −1] for the QP
    t_dist:    float       # stamp of the distance data the geometry is based on
    links:     tuple       # (n_c,) link names, DIAGNOSTIC only — not used by QP
    d_obs_min: float       # [m] closest OBSTACLE surface gap, +inf without obstacle rows (not min(h_bar), which mixes
                           # radians and metres); on cbf_status for the commander's phase governor
    group:     np.ndarray  # (n_c,) constraint family per row → its slack column
    d_sc_min:  float       # [m] closest self-collision capsule gap, or +inf
    v_obs:     np.ndarray  # (n_c,) obstacle closing speed along n̂ [m/s], >= 0, zero on robot-only rows;
                           # SIGNED n̂ᵀv_track on confirmed-track rows with enable_vobs_in_hdot
    b_ff:      np.ndarray  # (n_c,) additive RHS feedforward, signed to tighten (≤ 0); None when the velocity
                           # feedforward is off, so the QP tick skips the add (bit-identical)
    cap_v:     np.ndarray  # (n_cap,) [m/s] the rate each RATE-CAP row allows (retreat caps and task-space speed caps,
                           # both stored negated: G = [−A | −e] makes them UPPER bounds, RHS from retreat_cap_rhs)
    n_cap:     int         # how many rate-cap rows: always the LAST n_cap rows, addressed by a slice. 0 = none
    n_rtr:     int         # of those, how many are RETREAT caps (first in the block)
    esc_bias:  Optional[np.ndarray] = None
                           # (NV,) [rad/s²] lateral-evasion bias added to q̈_nom (objective only, never a row), or None
    esc_w_max: float = 0.0
                           # largest per-row evasion urgency in [0, 1] (diagnostic: 1.0 = cannot brake out of it)
    outrun_bias: Optional[np.ndarray] = None
                           # (NV,) [rad/s²] outrun escape bias added to q̈_nom (objective only), or None
    livelock_dir: Optional[np.ndarray] = None
                           # (NV,) UNIT direction of the livelock escape: tangential to the closest obstacle row,
                           # in its nullspace; the node owns detector and magnitude. None when off
    k0_row: Optional[np.ndarray] = None
                           # (n_c,) per-row k0 from the zone ladder; None = the scalar k0_cbf (bit-identical)
    k1_row: Optional[np.ndarray] = None
                           # (n_c,) ditto for k1
    zone_row: Optional[np.ndarray] = None
                           # (n_c,) nearest rung per row (cbf_zones.ZONE_NAMES), DIAGNOSTIC only
    h_pen_row: Optional[np.ndarray] = None
                           # (n_c,) [m] floor on h̄ in the k0 term of obstacle rows (−inf elsewhere), bounding the
                           # retreat beyond the obstacle's own speed to retreat_excess_speed_max; None when 0



def build_optional_row_builders(P, kin, log):
    """Construct the self-collision and singularity row builders, or neither.

    Both fail soft: a URDF that will not build or a frame that does not resolve turns that family off (logged), never
    takes the safety filter down at boot. Returns the keyword arguments :class:`ConstraintBuilder` expects. Pinocchio
    and ``utils.kinematics`` (rclpy) are imported here, so the rest of the module stays importable without ROS.
    """
    import pinocchio as pin

    from franka_experiments.utils.cbf_singularity import SingularityRowBuilder
    from franka_experiments.utils.kinematics import (
        CBFKinematics, build_urdf_with_sc)

    sc_rows = sc_kin = sc_qi = sc_vi = sc_q = sc_v = sing_rows = None
    _sc_sd = P.self_collision_safety_distance
    _sc_exclude = [str(x) for x in (P.self_collision_exclude_pairs or [])]
    if P.self_collision_rows_enabled:
        try:
            sc_urdf = build_urdf_with_sc(
                hand=True,
                safety_distance=None if _sc_sd is None else float(_sc_sd))
            sc_kin = CBFKinematics(pin.buildModelFromUrdf(sc_urdf))
            # The sc model carries the hand + fingers, so its q/v vectors
            # are longer than 7. Map the arm joints into it once.
            sc_q = pin.neutral(sc_kin.model)
            sc_v = np.zeros(sc_kin.model.nv)
            sc_qi = [sc_kin.model.joints[
                sc_kin.model.getJointId(j)].idx_q for j in FR3_JOINTS]
            sc_vi = [sc_kin.model.joints[
                sc_kin.model.getJointId(j)].idx_v for j in FR3_JOINTS]
            sc_rows = build_self_collision_builder(
                sc_urdf, sc_kin.resolve_frame_id,
                arm_v_ids=sc_vi,
                exclude_pairs=_sc_exclude, margin=P.self_collision_row_margin,
                horizon=P.self_collision_row_horizon, max_rows=P.self_collision_max_rows,
                lead_s=P.self_collision_row_lead_s,
                release=P.self_collision_row_release,
                gap_vel_alpha=P.self_collision_gap_vel_alpha)
            log.info(
                f'self-collision rows: {sc_rows.describe()}')
        except Exception as exc:
            # The obstacle rows and the hard box are the primary protection;
            # a failure here must not take the safety filter down at boot.
            sc_rows = None
            log.error(
                f'self-collision rows DISABLED — setup failed: {exc}')
    else:
        log.warn('self-collision rows DISABLED by parameter')

    if P.singularity_rows_enabled:
        try:
            _sg_fid = kin.resolve_frame_id(P.singularity_frame)
            if _sg_fid is None:
                raise KeyError(f'frame {P.singularity_frame!r} not in the CBF model')
            sing_rows = SingularityRowBuilder(
                kin.model, _sg_fid,
                sigma_floor=P.singularity_sigma_floor, horizon=P.singularity_row_horizon, eps=P.singularity_grad_eps,
                rot_scale=P.singularity_rot_scale, min_leverage=P.singularity_min_leverage,
                label=f'sing:{P.singularity_frame}')
            log.info(
                f'singularity row: {sing_rows.describe()}')
        except Exception as exc:
            # Same policy as the self-collision block: a setup failure here
            # must not take the safety filter down at boot.
            sing_rows = None
            log.error(
                f'singularity row DISABLED — setup failed: {exc}')
    else:
        log.warn('singularity row DISABLED by parameter')


    return dict(sc_rows=sc_rows, sc_kin=sc_kin, sc_qi=sc_qi, sc_vi=sc_vi,
                sc_q=sc_q, sc_v=sc_v, sing_rows=sing_rows)


class ConstraintBuilder:
    """Assembles every CBF row into one immutable :class:`ConstraintSnap`.

    Owns the state that survives between rebuilds (barrier smoothing, per-label obstacle-velocity filters and frame
    counters, frame ids); everything else comes from ``P`` or per call, so a replay harness can drive it without ROS.
    ``diag_*`` attributes feed only the CBFDIAG line.
    """

    def __init__(self, P, kin, *, q_min, q_max, acc_lb, acc_ub,
                 sc_rows=None, sc_kin=None, sc_qi=None, sc_vi=None,
                 sc_q=None, sc_v=None, sing_rows=None, logger=None,
                 qdot_max=None, brake_acc=None):
        self._P, self._kin, self._log = P, kin, logger
        self._q_min, self._q_max = q_min, q_max
        self._lb, self._ub = acc_lb, acc_ub
        # Per-joint velocity bound the filter ENFORCES (velocity_box_margin
        # applied), for the retreat authority behind the outrun test. Optional
        # so older call sites keep working; without it the Phase-2 evasion is
        # inert and says so once.
        self._qdot_box = (None if qdot_max is None else
                          float(getattr(P, 'velocity_box_margin', 1.0))
                          * np.asarray(qdot_max, dtype=np.float64))
        self._outrun_warned = False
        # Braking authority per joint, byte-for-byte the expression
        # hard_accel_box uses, so the joint-limit row horizon and the box agree
        # on where the braking curve starts. Static — computed once.
        base = (np.minimum(np.abs(acc_lb), np.abs(acc_ub)) if brake_acc is None
                else np.asarray(brake_acc, dtype=np.float64))
        self._a_auth = P.position_brake_eta * base
        self._sc_rows, self._sc_kin = sc_rows, sc_kin
        self._sc_qi, self._sc_vi = sc_qi, sc_vi
        self._sc_q, self._sc_v = sc_q, sc_v
        self._sing_rows = sing_rows
        self._h_smooth, self._obs_vel, self._obs_frames = {}, {}, {}
        # Per-label median window for the CONSUMED closing speed, same
        # bounded key set (one per control point).
        self._obs_vmed: dict = {}

        # Rate-independent conditioning of v_obs: the conditioning was tuned on a 30 Hz stream with frame counts, while
        # the camera rate is a parameter and the builder runs at 50 Hz. Everything is a DURATION here; the frame counts
        # the gates still need are derived from the measured rate (set_input_rate). Frame-counted parameters remain as
        # fallbacks.
        self._vres_dt_min = float(getattr(P, 'obstacle_velocity_dt_min_s', 0.0))
        self._vres_tau = float(getattr(P, 'obstacle_velocity_tau_s', 0.0))
        self._vmed_window_s = float(
            getattr(P, 'obstacle_velocity_median_s', 0.0))
        self._rot_hold_s = float(
            getattr(P, 'obstacle_velocity_rot_hold_s', _ROT_HOLD_S))
        #: When a rejection run started, per label, for the time-based hold.
        self._obs_rothold_t0: dict = {}
        # Nominal until the node measures the stream; see set_input_rate.
        self._in_hz = float(getattr(P, 'obstacle_input_rate_hz', 30.0))
        self._min_frames_eff = int(P.obstacle_velocity_min_frames)
        self._ff_min_frames_eff = int(P.velocity_feedforward_min_frames)
        self._apply_input_rate(self._in_hz)
        # Fast-track trust: see _fast_track. Read once; getattr so a config
        # that predates the block keeps the old behaviour exactly.
        self._fast_on = bool(getattr(P, 'obstacle_velocity_fast_trust', False))
        self._fast_min_frames = int(getattr(P, 'obstacle_velocity_fast_min_frames', 3))
        self._fast_v = float(getattr(P, 'obstacle_velocity_fast_speed', 1.0))
        self._fast_k = float(getattr(P, 'obstacle_velocity_fast_k_sigma', 2.0))
        self._fast_max = float(getattr(P, 'obstacle_velocity_fast_max',
                                       P.obstacle_velocity_max))
        self._qlim_stuck, self._fid_cache = {}, {}
        # Per-label smoothing state for the uncertainty margin.
        self._unc_ema: dict = {}
        # Per-label speed-proportional standoff, for its decay smoothing.
        self._stand_ema: dict = {}
        # Per-label n̂ of the PREVIOUS perception frame, for the residual's
        # rotation guard (see _obstacle_speed). Same bounded key set as every
        # other per-label dict here: one entry per control point.
        self._obs_nhat: dict = {}
        # Consecutive rejections per label, so the guard can drop an isolated
        # hop without being able to freeze an estimate forever.
        self._obs_rothold: dict = {}
        # Which obstacle each control point saw last frame: (track_id, closest_point_human, capture stamp), keyed by
        # label (track ids are never reused, keying on them would leak).
        self._obs_ident: dict = {}
        # Gap-scheduled aggressiveness, or None when the flag is off — and None
        # is what keeps the QP rows bit-identical, because the node then passes
        # no per-row gain vectors and build_row_rhs falls back to the scalars.
        self._zones = ladder_from_params(P, logger)
        self.diag_h_hold = self.diag_v_obs = 0.0
        # Control point behind diag_v_obs (the max over ALL rows, while vel[...] on CBFDIAG belongs to the d_min row).
        self.diag_v_obs_link = ''
        self.diag_vapp = self.diag_hbrake = 0.0
        self.diag_hunc = 0.0
        self.diag_hrng = 0.0        # largest sensor-range tightening [m]
        # ISO layer (iso_ssm_speed_rows): tightest SSM speed cap and largest
        # S_p of the last rebuild. inf / 0.0 mean the ISO rows contributed
        # nothing, which is also their flag-off state.
        self.diag_ssm_cap = float('inf')
        self.diag_ssm_sp = 0.0
        self.diag_hlat = 0.0        # largest latency-compensation tightening [m]
        # enable_vobs_in_hdot: the n̂ᵀv_track of largest magnitude that went
        # into ḣ this rebuild (signed, m/s), and on how many rows.
        self.diag_vobs_hdot = 0.0
        self.diag_vobs_hdot_n = 0
        self.diag_hstand = 0.0      # largest speed-proportional standoff [m]
        self.diag_hpred = 0.0       # largest shift + margin of a soft prediction row [m]
        self.diag_fast = 0          # rows whose track passed the fast-track test
        self.diag_sigma = float('nan')
        self.sing_off_branch = False     # the arm across a one-sided singularity wall: no row (cbf_singularity)
        self.diag_esc_w = 0.0
        self.diag_outrun_r = 0.0    # largest closing/outrunnable ratio this rebuild
        self.diag_outrun_w = 0.0    # largest lateral blend weight this rebuild
        self.diag_w = self.diag_wq = None
        # Residual frames REJECTED because n̂ rotated too far between them.
        # Cumulative, never reset: the question it answers is "does this guard
        # ever fire on the real robot", and a per-rebuild counter would only
        # ever be read as 0 or 1. See _obstacle_speed.
        self.diag_rot_reject = 0
        # Control points whose closing-speed state was discarded on an identity change (cumulative; nid= in CBFDIAG).
        self.diag_ident_reset = 0

    # ── Rate-dependent gates ────────────────────────────────────────────────

    def _apply_input_rate(self, hz: float) -> None:
        """Derive the frame-counted evidence gates from a perception rate: counts of MEASUREMENTS (a coasting track
        accumulates none), sized from the configured span.
        """
        span = float(getattr(self._P, 'obstacle_velocity_min_span_s', 0.0))
        ff_span = float(getattr(self._P, 'velocity_feedforward_min_span_s', 0.0))
        if span > 0.0:
            self._min_frames_eff = frames_for(span, hz, minimum=2)
        if ff_span > 0.0:
            self._ff_min_frames_eff = frames_for(ff_span, hz, minimum=2)

    def set_input_rate(self, hz: float) -> bool:
        """Re-derive the gates for a measured perception rate (read at the next `build`). True if changed."""
        if not (hz > 0.0):
            return False
        before = (self._min_frames_eff, self._ff_min_frames_eff)
        self._in_hz = float(hz)
        self._apply_input_rate(self._in_hz)
        return (self._min_frames_eff, self._ff_min_frames_eff) != before

    def build(self, js, obs, now):
        if now - obs.stamp > self._P.distance_timeout:
            return None

        # with_jdot=True: also run computeJointJacobiansTimeVariation so that
        # point_jacobian() can return J̇p — needed for the J̇q̇ term of d̈
        # (h̄ has relative degree 2). One extra O(nv) backward pass at 50 Hz.
        self._kin.update(js.q, js.qdot, with_jdot=True)
        rows_a, rows_h, rows_jdq = [], [], []
        # Label per kept row: link#k with k the entry's POSITION in the MultiLinkDistance (Obstacle.cp_label), the same
        # control point on both sides of the wire; it keys every per-control-point filter below.
        rows_link     = []
        rows_group    = []          # constraint family per row (G_OBS/G_SC/G_QLIM)
        rows_vobs     = []          # obstacle closing speed along n̂ [m/s]
        # FALLBACK label counter, used only for obstacles that arrive without a
        # cp_label (the replay harness and the unit tests). See the label block
        # in the loop.
        link_seen: dict = {}
        d_sc_min      = np.inf      # closest self-collision surface gap [m]
        n_weak        = 0           # obstacles dropped this tick for low leverage
        min_a_dropped = np.inf      # smallest ‖a‖ among the dropped ones (debug)
        d_obs_min     = np.inf      # closest obstacle gap, obstacle rows only
        # Retreat-cap rows are collected here and spliced in as the TRAILING
        # rows of the snapshot (see the block after the self-collision rows), so
        # the mask is a contiguous tail slice instead of a per-append flag on
        # every one of the four row builders.
        cap_a, cap_val, cap_grp, cap_link = [], [], [], []
        # (Jp, clearance, label, v_app) per kept obstacle control point, for the speed rows built after the
        # self-collision pass; v_app is the same conditioned closing speed the barrier and the retreat cap use.
        spd_pts: list[tuple[np.ndarray, float, str, float]] = []
        # Phase-1 RHS feedforward, one entry per OBSTACLE row in append order.
        # Scattered onto the full-length vector via grp == G_OBS at the end, so
        # it survives any future reordering of the row builders.
        obs_bff: list[float] = []
        # Zone ladder input: the MEASURED surface gap of each obstacle row (not h̄, whose margins would move the rungs).
        obs_dz: list[float] = []
        # Distance source of each obstacle row, same append order (extra-source gains)
        obs_src: list[int] = []
        # Phase-2 slack weights, same per-OBSTACLE-row-in-append-order contract
        # as obs_bff and scattered the same way.
        obs_w: list[float] = []
        # (g, w) per obstacle row for the lateral-evasion bias; empty when the
        # flag is off, and then evasion_bias() is never called.
        esc_rows: list = []
        # Phase-2 escape bias, summed over the obstacle rows that cannot be
        # outrun; None until one contributes, so the flag-off path never
        # allocates and the snapshot field stays None.
        outrun_acc = None
        self.diag_outrun_r = self.diag_outrun_w = 0.0
        # Phase-3c: (h, a, Jp, n̂, v_vec, d) of the CLOSEST obstacle row, from
        # which the livelock escape direction is built once, after the loop,
        # plus every other obstacle row that is also nearly binding — the
        # escape must live in the nullspace of ALL of them (a wedge).
        lock_best = None
        lock_rows: list = []
        # Same contract for the JOINT-LIMIT family: one weight per emitted row,
        # in append order, scattered by family at the end.
        qlim_w: list[float] = []
        self.diag_h_hold = 0.0     # largest recovery held back this rebuild [m]
        self.diag_v_obs  = 0.0     # fastest approaching obstacle this rebuild
        self.diag_v_obs_link = ''  # ... and which control point reported it
        self.diag_vapp   = 0.0     # largest v_app the feedforward USED
        self.diag_hbrake = 0.0     # largest braking-distance tightening [m]
        self.diag_hunc   = 0.0     # largest uncertainty tightening [m]
        self.diag_hlat   = 0.0     # largest latency-compensation tightening [m]
        self.diag_hrng   = 0.0     # largest sensor-range tightening [m]
        self.diag_vobs_hdot   = 0.0
        self.diag_vobs_hdot_n = 0
        vobs_in_hdot = bool(getattr(self._P, 'enable_vobs_in_hdot', False))
        vobs_hdot_max = float(getattr(self._P, 'vobs_hdot_max', 2.0))
        self.diag_hstand = 0.0
        self.diag_hpred = 0.0
        self.diag_fast = 0
        # ISO layer: tightest SSM speed cap and largest S_p this rebuild.
        # inf/0.0 with the flag off, which is how the CBFDIAG line says
        # 'the ISO rows are not doing anything' without the config open.
        self.diag_ssm_cap = float('inf')
        self.diag_ssm_sp = 0.0
        stand_on = bool(getattr(self._P, 'enable_velocity_standoff', False))
        stand_t = float(getattr(self._P, 'velocity_standoff_time_s', 0.20))
        stand_max = float(getattr(self._P, 'velocity_standoff_max', 0.20))
        stand_alpha = float(getattr(self._P, 'velocity_standoff_alpha', 0.8))
        # Soft prediction rows of the human rows, appended after the obstacle loop:
        # (a, h_pred, ċ, v_obs, label, index of the hard row they predict)
        pred_on = bool(getattr(self._P, 'enable_human_prediction', False))
        pred_t = float(getattr(self._P, 'human_prediction_horizon_s', 0.3))
        pred_k = float(getattr(self._P, 'human_prediction_k_sigma', 0.5))
        pred_max = float(getattr(self._P, 'human_prediction_margin_max', 0.15))
        pred_rows: list = []
        # Price of each soft row's slack (human_prediction_rho_schedule: fixed / distance / sigma, see fr3_control.yaml).
        # One slack per family, so the price goes through the row's slack leverage m (a·q̈ >= b - m·s, cost ½ρs²):
        # ρ_eff = ρ/m², m = sqrt(ρ/ρ_eff).
        pred_sched = str(getattr(self._P, 'human_prediction_rho_schedule', 'fixed'))
        pred_rho = float(getattr(self._P, 'rho_slack_prediction', 20.0))
        pred_rho_near = float(getattr(self._P, 'human_prediction_rho_near', 100.0))
        pred_rho_far = float(getattr(self._P, 'human_prediction_rho_far', 5.0))
        pred_d_near = float(getattr(self._P, 'human_prediction_rho_d_near', 0.20))
        pred_d_far = float(getattr(self._P, 'human_prediction_rho_d_far', 0.40))
        pred_drop = float(getattr(self._P, 'human_prediction_rho_sigma_drop', 0.95))
        self.diag_pred_rho = float('nan')       # smallest ρ_eff of a soft row this snapshot

        for ob in obs.items:
            # obstacle_horizon is a COMPUTATIONAL cutoff, not a safety gate: the linear HOCBF row self-deactivates at
            # large d, and k1·ḣ + jdq engage a fast approach gradually. Only obstacles that would need an unrealistic
            # approach speed to engage (≈ 2.4 m/s at 1.2 m) are skipped, to bound n_c and OSQP setup() churn.
            if ob.d < d_obs_min:
                d_obs_min = ob.d    # BEFORE the horizon/leverage filters: the
                                    # governor wants the true closest distance,
                                    # not the closest one that produced a row.
            if ob.d > self._P.cbf_obstacle_horizon or ob.conf < self._P.min_confidence:
                continue

            # delta/‖delta‖ gives the unit normal n̂ (obstacle → control point).
            # ‖delta‖ itself is the CENTRE-to-obstacle distance and is NOT the
            # barrier argument — see the h assignment below.
            delta   = ob.pr - ob.ph
            d_ctr   = float(np.linalg.norm(delta))
            if d_ctr < 1e-8:
                continue
            n_w = delta / d_ctr

            fid = self._frame_id(ob.link)
            if fid is None:
                continue

            # point_jacobian returns (Jp, J̇p): Jp is the 3×7 position Jacobian
            # (same matrix as the old point_jacobian_pos), J̇p feeds jdq below.
            Jp, Jpd = self._kin.point_jacobian(fid, ob.pr)
            a      = (n_w @ Jp).astype(np.float64)      # (NV,)  aᵢ = n̂ᵀ Jp
            a_norm = float(np.linalg.norm(a))
            # Drop rows with too little leverage on q̈ along THIS obstacle's normal (‖aᵢ‖, not cond(Jp), which measures
            # the whole map and weakens a row only when n̂ aligns with the ill-conditioned direction).
            if a_norm < self._P.cbf_min_leverage:
                n_weak       += 1
                min_a_dropped = min(min_a_dropped, a_norm)
                continue

            # Barrier argument: the SURFACE gap published by perception (ob.d), not ‖pr − ph‖, which is measured from
            # the segment AXIS and omits radius and dilation margin (6-16 cm optimistic, the unsafe direction). a and
            # jdq stay exact: d_surface = d_ctr − r − margin with r constant.
            #
            # Asymmetric smoothing, obstacle rows only: 30 Hz perception makes h a staircase that k0 turns into q̈
            # steps. A CLOSER measurement is taken instantly, RECOVERY goes through an EMA, so h_eff <= the raw
            # measurement at every instant (more conservative, never less). Joint-state rows need none. Extrapolating h
            # with ḣ = aᵀq̇ instead assumes a static obstacle and made the steps worse.
            h_raw  = ob.d - self._P.d_safe
            # Stable positional label from the wire (see Obstacle.cp_label); the fallback counter advances HERE so it
            # indexes rows that reached this point, not rows that survived the later filters.
            if ob.cp_label:
                lbl = ob.cp_label
            else:
                k_fb = link_seen.get(ob.link, 0)
                link_seen[ob.link] = k_fb + 1
                lbl = f'{ob.link}#{k_fb}'
            t_cap = obs.t_cap if ob.t_cap is None else ob.t_cap
            h_prev = self._h_smooth.get(lbl)
            if h_prev is None or h_raw <= h_prev:
                h = h_raw                       # closer, or first sight
            else:
                h = self._P.cbf_h_recovery_alpha * h_prev + (1.0 - self._P.cbf_h_recovery_alpha) * h_raw
            self._h_smooth[lbl] = h
            self.diag_h_hold = max(self.diag_h_hold, h_raw - h)

            # ── Did this control point change OBSTACLE? ─────────────────────
            # Before any velocity estimate, because every velocity filter below
            # assumes the two frames it differences belong to the same body.
            # _h_smooth is deliberately NOT reset — see the method.
            if self._obstacle_identity_changed(lbl, ob, t_cap):
                self.diag_ident_reset += 1
                self._obs_vel.pop(lbl, None)
                self._obs_frames.pop(lbl, None)
                self._obs_nhat.pop(lbl, None)
                self._obs_rothold.pop(lbl, None)
                self._obs_vmed.pop(lbl, None)
                self._unc_ema.pop(lbl, None)

            # Obstacle velocity along n̂ (> 0 = closing), approaching half only: a positive v_obs can only tighten the row;
            # trusting the receding half would relax a barrier on a vision estimate.
            v_o = 0.0
            fast = self._fast_track(ob, n_w)
            if fast:
                self.diag_fast += 1
            if self._P.obstacle_velocity_enabled:
                if self._P.obstacle_velocity_source == 'tracker':
                    # Tracked 3D velocity projected on n̂. The residual's per-label state is not advanced here: the two
                    # estimators must not share a filter.
                    v_o = max(self._obstacle_speed_tracked(
                        ob, n_w, lbl, t_cap), 0.0)
                    n_seen = int(ob.frames_seen)
                    # Residual floor: a track is the velocity of a cluster CENTROID (a reaching hand moves while the body
                    # does not: 0.22-0.27 m/s residual vs 0.003 m/s track), and without a usable track the tracker
                    # answers 0. So the residual runs underneath and the QP gets the LARGER closing speed (both clamped
                    # to the approaching half: max() can only tighten). Gated on distance: the floor is for the
                    # close-in case. Not otherwise filtered: on static scenes the residual's EMA has p99 0.017-0.029 m/s.
                    gap_gate = self._P.obstacle_velocity_residual_floor_gap
                    if (self._P.obstacle_velocity_residual_floor
                            and (gap_gate <= 0.0 or h < gap_gate)):
                        v_res = max(self._obstacle_speed(
                            lbl, ob.d, t_cap, float(a @ js.qdot), n_w), 0.0)
                        if v_res > v_o:
                            v_o = v_res
                        # The frame gates read "enough evidence behind this
                        # estimate"; whichever estimator has more counts.
                        n_seen = max(n_seen, self._obs_frames.get(lbl, 0))
                else:
                    v_o = max(self._obstacle_speed(
                        lbl, ob.d, t_cap, float(a @ js.qdot), n_w), 0.0)
                    n_seen = self._obs_frames.get(lbl, 0)
                if v_o > self.diag_v_obs:
                    self.diag_v_obs = v_o
                    self.diag_v_obs_link = lbl
            else:
                n_seen = self._obs_frames.get(lbl, 0)
            # MEDIAN over the last perception frames, on the FINAL estimate (the row binds almost every tick, so whatever
            # moves v_obs comes out of the joints). On a static obstacle with the arm moving: none 2.26 rad/s² p95 step,
            # median 3 1.06, median 5 0.60, EMA 0.6 0.71 (twice the lag), a rate limit nothing (it never binds on
            # artefacts and lags most on the fastest approaches). Keyed on the CAPTURE stamp, so the window is in time;
            # with obstacle_velocity_median_s set, taps are dropped by age.
            k_med = int(self._P.obstacle_velocity_median)
            if k_med > 1:
                hist = self._obs_vmed.setdefault(lbl, [])
                if hist and t_cap - hist[-1][0] <= 1e-4:
                    hist[-1] = (t_cap, v_o)
                else:
                    hist.append((t_cap, v_o))
                if self._vmed_window_s > 0.0:
                    t_min = t_cap - self._vmed_window_s
                    while len(hist) > 2 and hist[0][0] < t_min:
                        hist.pop(0)
                    # A constant cap so a stalled stream cannot grow the list (not rate-derived: 64 taps exceed any
                    # window this parameter admits).
                    while len(hist) > _VMED_MAX_TAPS:
                        hist.pop(0)
                else:
                    while len(hist) > k_med:
                        hist.pop(0)
                v_med = float(np.median([x[1] for x in hist]))
                # A fast-trusted track is not the artefact the median exists
                # for (see _fast_track): its rising edge passes at once, the
                # median still governs the decay and every other row.
                v_o = max(v_med, v_o) if fast else v_med

            # Tracked velocity INSIDE ḣ (enable_vobs_in_hdot): ḣ = aᵀq̇ − n̂ᵀv_track, SIGNED (a receding obstacle relaxes
            # k1·ḣ: a term on ḣ, not on h). Replaces v_o in ḣ for this row; only |n̂ᵀv| is clamped; same confirmation
            # gate as the other track terms. The retreat cap and the evasion keep v_o.
            v_hdot, vobs_track = v_o, False
            if (vobs_in_hdot and ob.v_vec is not None
                    and (ob.frames_seen >= self._min_frames_eff or fast)):
                vn = float(n_w @ np.asarray(ob.v_vec, dtype=np.float64))
                if np.isfinite(vn):
                    lim = max(vobs_hdot_max, self._fast_max) if fast else vobs_hdot_max
                    v_hdot = float(np.clip(vn, -lim, lim))
                    vobs_track = True
            # NOT appended here: v_obs is indexed BY ROW, so it is appended in lockstep with rows_a inside the finiteness
            # guard below (appended here, one dropped obstacle shifted every later row's v_obs by one).

            # Phase 1 obstacle-velocity feedforward: (a) braking-distance tightening, (b) separately-gained RHS term, both
            # at the 50 Hz rebuild from the same conditioned v_app. AFTER `self._h_smooth[lbl] = h`, so the recovery EMA
            # tracks the MEASURED barrier (storing a tightened h would compound frame over frame).
            b_ff_i = 0.0
            # n_seen is the frame count of whichever estimator produced v_o
            # (see the source switch above), so this gate keeps meaning "this
            # estimate has enough evidence behind it" in BOTH modes rather than
            # silently reading the residual's counter while running the tracker.
            if self._P.enable_velocity_feedforward and n_seen >= self._ff_min_frames_eff:
                h_brake, b_ff_i = velocity_feedforward_terms(
                    v_o, decel=self._P.obstacle_decel_assumed, gain=self._P.velocity_feedforward_gain,
                    brake_max=self._P.velocity_braking_margin_max)
                if vobs_track:
                    # The velocity is already in ḣ above: the RHS feedforward
                    # on the same speed would count it twice. The braking
                    # tightening of h stays.
                    b_ff_i = 0.0
                h -= h_brake
                if v_o > self.diag_vapp:
                    self.diag_vapp = v_o
                if h_brake > self.diag_hbrake:
                    self.diag_hbrake = h_brake

            # Phase 3 uncertainty tightening: after the smoothing store (no compounding), gated on the velocity's frame
            # count (a one-measurement track has a huge covariance and would slam the margin to its clamp).
            if (self._P.enable_uncertainty_margin
                    and n_seen >= self._P.obstacle_velocity_min_frames):
                h_unc = uncertainty_margin(
                    n_w, ob.vel_cov, k_sigma=self._P.uncertainty_k_sigma,
                    t_latency=self._P.link_speed_reaction_s,
                    margin_max=self._P.velocity_braking_margin_max)
                # EMA'd across rebuilds: unsmoothed it jumped whenever the control point matched another track (a q̈
                # step through k0), from a term meant as a slowly-varying standoff.
                a_u = float(self._P.uncertainty_margin_alpha)
                if a_u > 0.0:
                    prev = self._unc_ema.get(lbl, h_unc)
                    h_unc = a_u * prev + (1.0 - a_u) * h_unc
                self._unc_ema[lbl] = h_unc
                h -= h_unc
                if h_unc > self.diag_hunc:
                    self.diag_hunc = h_unc

            # Phase 4 latency compensation: after the smoothing store, gated like the velocity.
            if (self._P.enable_latency_compensation
                    and n_seen >= self._P.obstacle_velocity_min_frames
                    and ob.v_vec is not None):
                h_pred, h_lat_unc = latency_compensation_terms(
                    n_w, ob.v_vec, ob.a_vec, ob.pos_cov, ob.pv_cov, ob.vel_cov,
                    t_blind=self._P.latency_t_blind, k_sigma=self._P.latency_k_sigma,
                    margin_max=self._P.latency_margin_max)
                h_lat = min(h_pred + h_lat_unc, self._P.latency_margin_max)
                h -= h_lat
                if h_lat > self.diag_hlat:
                    self.diag_hlat = h_lat

            # Sensor range uncertainty: after the smoothing store; NOT gated on frames (it prices this frame's pixel).
            # Additive with Phase 3/4.
            if self._P.enable_sensor_range_uncertainty and ob.range_m is not None:
                h_rng = sensor_range_uncertainty(
                    ob.range_m, f_px=self._P.sensor_range_f_px,
                    baseline_m=self._P.sensor_range_baseline_m,
                    sigma_d_px=self._P.sensor_range_sigma_d_px,
                    k_sigma=self._P.sensor_range_k_sigma,
                    margin_max=self._P.sensor_range_margin_max)
                h -= h_rng
                if h_rng > self.diag_hrng:
                    self.diag_hrng = h_rng

            # Speed-proportional standoff: d_safe_eff = d_safe + time_s·v_app with the conditioned v_o. Rise instant,
            # decay EMA'd (as cbf_h_recovery_alpha); the decay runs even while the frame gate holds the raw value at 0,
            # so a dropped track releases the barrier smoothly.
            if stand_on:
                raw = (velocity_standoff(v_o, time_s=stand_t, max_m=stand_max)
                       if (n_seen >= self._P.obstacle_velocity_min_frames or fast) else 0.0)
                prev = self._stand_ema.get(lbl)
                h_std = raw if (prev is None or raw >= prev) else (
                    stand_alpha * prev + (1.0 - stand_alpha) * raw)
                self._stand_ema[lbl] = h_std
                h -= h_std
                if h_std > self.diag_hstand:
                    self.diag_hstand = h_std

            # ċᵢ = n̂ᵀ(J̇p q̇): centripetal/Coriolis part of d̈ that does NOT
            # depend on q̈ (the relative-degree-2 term previously omitted).
            # Frozen at this snapshot's q̇ (js.qdot); the QP refreshes only aᵀq̇.
            jdq = float(n_w @ (Jpd @ js.qdot))          # scalar ċᵢ

            if np.all(np.isfinite(a)) and np.isfinite(h) and np.isfinite(jdq):
                rows_a.append(a)
                rows_h.append(h)
                rows_jdq.append(jdq)
                rows_group.append(G_OBS)
                # Appended INSIDE the finite guard, in lockstep with rows_a, so
                # neither can ever drift out of alignment with the obstacle
                # rows. rows_vobs is here for the same reason — it used to be
                # appended above, outside the guard; see the note there.
                rows_vobs.append(v_hdot)
                if vobs_track:
                    self.diag_vobs_hdot_n += 1
                    if abs(v_hdot) > abs(self.diag_vobs_hdot):
                        self.diag_vobs_hdot = v_hdot
                obs_bff.append(b_ff_i)
                obs_dz.append(float(ob.d))
                obs_src.append(int(ob.src))
                # Criticality weight from the barrier value that ACTUALLY goes
                # into the QP — i.e. after the Phase-1 braking tightening, so
                # with that flag on the weight is velocity-aware for free.
                obs_w.append(risk_slack_weight(
                    h, w_max=self._P.slack_weight_max, rho=self._P.slack_weight_rho,
                    alpha=self._P.slack_weight_alpha) if self._P.enable_weighted_slack else 1.0)
                # The SAME label the per-control-point filters above are
                # keyed on, so a CBFDIAG line names the control point whose
                # state produced it — and names it the way the publisher and
                # skip_keys do.
                rows_link.append(lbl)

                # ── Soft prediction row of a human row (enable_human_prediction) ──
                # From the FINAL barrier of the hard row (latency compensation and
                # every margin included), moved to the predicted limb. Only with a
                # confirmed Kalman track, like every other track-derived term.
                if (pred_on and ob.src != 0 and ob.v_vec is not None
                        and ob.frames_seen >= self._min_frames_eff):
                    shift, margin = human_prediction_tightening(
                        n_w, ob.v_vec, ob.pos_cov, ob.pv_cov, ob.vel_cov,
                        horizon_s=pred_t, k_sigma=pred_k, margin_max=pred_max,
                        v_max=self._P.obstacle_velocity_max)
                    if pred_sched == 'distance':
                        span = max(pred_d_far - pred_d_near, 1e-6)
                        f = float(np.clip((float(ob.d) - pred_d_near) / span, 0.0, 1.0))
                        rho_eff = pred_rho_near * (pred_rho_far / pred_rho_near) ** f
                    elif pred_sched == 'sigma':
                        u = margin / pred_max if pred_max > 0.0 else 0.0
                        rho_eff = pred_rho_near * (1.0 - pred_drop * float(np.clip(u, 0.0, 1.0)))
                    else:
                        rho_eff = pred_rho
                    rho_eff = max(rho_eff, 1e-6)
                    if not (rho_eff >= self.diag_pred_rho):      # NaN-safe min
                        self.diag_pred_rho = rho_eff
                    pred_rows.append((a, h - shift - margin, jdq, v_hdot,
                                      f'pred:{lbl}', len(rows_a) - 1,
                                      float(np.sqrt(pred_rho / rho_eff))))
                    if shift + margin > self.diag_hpred:
                        self.diag_hpred = shift + margin

                # Retreat cap for THIS control point on the same normal, one per kept obstacle row ALWAYS (the distance
                # dependence is in the cap value, so no activation churn or step). Stored with −a: an upper bound.
                if self._P.retreat_cap_enabled:
                    cap_a.append(-a)
                    cap_val.append(self._retreat_cap(v_o, h))
                    cap_grp.append(G_CAP)
                    cap_link.append(f'cap:{lbl}')
                if self._P.link_speed_rows_enabled:
                    spd_pts.append((Jp, ob.d, f'spd:{lbl}', v_o))

                # Lateral evasion (utils.cbf_evasion): "can this point still brake out of this?" from the robot's own
                # acceleration box in this pose; if not, the escape direction comes from the tracked velocity. A bias on
                # the objective only.
                if self._P.enable_lateral_evasion:
                    esc_rows.append(self._escape_row(ob, a, Jp, h, v_o, js.qdot))

                # Outrun test + lateral escape (utils.evasion_direction), from the joint VELOCITY box; objective only.
                if self._P.enable_outrun_evasion:
                    b_o = self._outrun_bias(ob, n_w, Jp, v_o, h)
                    if b_o is not None:
                        outrun_acc = b_o if outrun_acc is None else outrun_acc + b_o
                if (self._P.enable_livelock_escape
                        and (self._P.livelock_engage_gap <= 0.0
                             or h < self._P.livelock_engage_gap)):
                    if lock_best is None or h < lock_best[0]:
                        lock_best = (h, a, Jp, n_w, ob.v_vec, ob.pr - ob.ph)
                    if h < _LOCK_ROW_H:
                        lock_rows.append((h, a))

        # Soft prediction rows: after the obstacle rows, before every other family,
        # and never among the trailing rate-cap rows.
        pred_parent, pred_m = [], []
        for a_p, h_p, jdq_p, v_p, lbl_p, parent, m_p in pred_rows:
            pred_m.append(m_p)
            rows_a.append(a_p)
            rows_h.append(h_p)
            rows_jdq.append(jdq_p)
            rows_group.append(G_PRED)
            rows_vobs.append(v_p)
            rows_link.append(lbl_p)
            pred_parent.append(parent)

        # ── Joint-limit rows ────────────────────────────────────────────────
        # Same HOCBF convention: aᵀq̈ + s ≥ −k1(aᵀq̇) − k0·h − ċ, with ċ ≡ 0
        # because ḧ = ∓q̈ carries no drift term.
        if self._P.joint_limit_rows_enabled:
            for a, h, jdq, lbl in joint_limit_rows(
                    js.q, self._q_min, self._q_max,
                    self._P.joint_limit_row_margin, self._P.joint_limit_row_horizon, NV,
                    qdot=js.qdot if self._P.joint_limit_row_velocity_horizon else None,
                    a_auth=self._a_auth if self._P.joint_limit_row_velocity_horizon else None,
                    lead=self._P.joint_limit_row_horizon_lead):
                rows_a.append(a)
                rows_h.append(h)
                rows_jdq.append(jdq)
                rows_group.append(G_QLIM)
                rows_vobs.append(0.0)
                rows_link.append(lbl)
                # Criticality weight of this joint-limit row, scored on the margin left AFTER BRAKING (see
                # joint_limit_risk_margin), with its own rho in radians.
                qlim_w.append(risk_slack_weight(
                    joint_limit_risk_margin(a, h, js.qdot, self._a_auth),
                    w_max=self._P.slack_weight_max, rho=self._P.slack_weight_rho_qlim,
                    alpha=self._P.slack_weight_alpha)
                    if (self._P.enable_weighted_slack and self._P.slack_weight_rho_qlim > 0.0) else 1.0)

        # ── Workspace rows (G_WS) ───────────────────────────────────────────
        # The tool's box in base_link, independent of perception: floor, ceiling,
        # reach (see workspace_rows). Its own family, priced above every other.
        if getattr(self._P, 'workspace_rows_enabled', False):
            for frame, offset in WORKSPACE_POINTS:
                fid = self._frame_id(frame)
                if fid is None:
                    continue
                M = self._kin.data.oMf[fid]
                p_w = M.translation + M.rotation @ np.asarray(offset, float)
                Jp, Jpd = self._kin.point_jacobian(fid, p_w)
                for a, h, jdq, lbl in workspace_rows(
                        p_w, Jp, Jpd @ js.qdot, Jp @ js.qdot,
                        z_min=self._P.workspace_z_min, z_max=self._P.workspace_z_max,
                        reach_max=self._P.workspace_reach_max,
                        horizon=self._P.workspace_horizon,
                        label=f'{frame}+{offset[2]:.3f}'):
                    rows_a.append(a)
                    rows_h.append(h)
                    rows_jdq.append(jdq)
                    rows_group.append(G_WS)
                    rows_vobs.append(0.0)   # nothing moves the box
                    rows_link.append(lbl)

        # ── Singularity row ─────────────────────────────────────────────────
        # At most one row (σ_min is a single scalar barrier). Emitted only while
        # σ_min − floor < horizon, so a well-conditioned pose contributes
        # nothing and n_c stays stable.
        if self._sing_rows is not None:
            try:
                for a, h, jdq, lbl in self._sing_rows.build(
                        js.q, js.qdot, js.stamp):
                    rows_a.append(a)
                    rows_h.append(h)
                    rows_jdq.append(jdq)
                    rows_group.append(G_SING)
                    rows_vobs.append(0.0)   # nothing external moves this barrier
                    rows_link.append(lbl)
                self.diag_sigma = self._sing_rows.last_sigma
                self.sing_off_branch = bool(getattr(self._sing_rows, 'off_branch', False))
            except Exception as exc:
                self._log.error(
                    f'singularity row skipped this tick: {exc}',
                    throttle_duration_sec=2.0)

        # ── Self-collision rows ─────────────────────────────────────────────
        # Needs its own FK pass: self._kin is the hand-less model and has no
        # *_sc capsule frames. One extra Pinocchio update at the 50 Hz
        # constraint rate, not on the QP tick.
        if self._sc_rows is not None:
            try:
                for k_, (iq, iv) in enumerate(zip(self._sc_qi, self._sc_vi)):
                    self._sc_q[iq] = js.q[k_]
                    self._sc_v[iv] = js.qdot[k_]
                self._sc_kin.update(self._sc_q, self._sc_v, with_jdot=True)
                for a, h, jdq, lbl in self._sc_rows.build(self._sc_kin, self._sc_v,
                                                          stamp=js.stamp):
                    rows_a.append(a)
                    rows_h.append(h)
                    rows_jdq.append(jdq)
                    rows_group.append(G_SC)
                    rows_vobs.append(0.0)   # both bodies are the robot's own
                    rows_link.append(lbl)
                d_sc_min = self._sc_rows.last_min_gap
            except Exception as exc:
                self._log.error(
                    f'self-collision rows skipped this tick: {exc}',
                    throttle_duration_sec=2.0)

        if n_weak > 0:
            # Previously this drop was silent (no log/counter). Throttled so a
            # persistently weak-leverage obstacle can't spam the log.
            self._log.warn(
                f'{n_weak} obstacle(s) dropped: CBF leverage ‖a‖ < cbf_min_leverage='
                f'{self._P.cbf_min_leverage:.3g} (min ‖a‖={min_a_dropped:.3g})',
                throttle_duration_sec=2.0)

        # A joint-limit row binding tick after tick means the trajectory asks for a pose outside the usable range: a
        # commander/workspace problem the filter cannot fix, so say it.
        for a_, h_, _, lbl_ in zip(rows_a, rows_h, rows_jdq, rows_link):
            if lbl_.startswith('q') and h_ < 0.02:
                self._qlim_stuck[lbl_] = self._qlim_stuck.get(lbl_, 0) + 1
                if self._qlim_stuck[lbl_] % 100 == 0:
                    self._log.warn(
                        f'joint-limit row {lbl_} has been binding for '
                        f'{self._qlim_stuck[lbl_]} ticks (h={h_:+.4f} m). The '
                        f'commanded trajectory needs this joint past the row '
                        f'barrier — lower joint_limit_row_margin or fix the '
                        f'path; the QP is paying slack every tick.')
            elif lbl_ in self._qlim_stuck:
                del self._qlim_stuck[lbl_]

        # Task-space speed rows, built after the self-collision pass: each point's clearance is min(own obstacle gap,
        # closest self-collision gap). With iso_ssm_speed_rows the OBSTACLE term becomes the ISO 10218-2 Annex L bound
        # (largest speed that can still stop before the gap closes to C + Z_d + Z_r) [R], applied per control point
        # [E]; the self-collision term is unchanged. The row stays slack-relaxable (a hard row plus the box can be
        # infeasible when the arm is already over the cap); the independent monitor is what enforces the bound.
        iso_ssm = bool(getattr(self._P, 'iso_enabled', False)) and bool(
            getattr(self._P, 'iso_ssm_speed_rows', False))
        for Jp_i, clear_i, lbl_i, v_app_i in spd_pts:
            if iso_ssm:
                v_obst = ssm_speed_cap(
                    clear_i, v_app_i,
                    t_r=self._P.iso_t_reaction, a_s=self._P.iso_a_stop,
                    c=self._P.iso_c_intrusion, z_d=self._P.iso_z_depth,
                    z_r=self._P.iso_z_robot, v_max=self._P.link_speed_max)
                # Tightest SSM cap this rebuild, for CBFDIAG and cbf_status.
                if v_obst < self.diag_ssm_cap:
                    self.diag_ssm_cap = v_obst
                sp_i = protective_separation(
                    v_obst, v_app_i,
                    t_r=self._P.iso_t_reaction, a_s=self._P.iso_a_stop,
                    c=self._P.iso_c_intrusion, z_d=self._P.iso_z_depth,
                    z_r=self._P.iso_z_robot)
                if sp_i > self.diag_ssm_sp:
                    self.diag_ssm_sp = sp_i
            else:
                v_obst = obstacle_link_speed_cap(
                    clear_i, v_max=self._P.link_speed_max,
                    d_safe=self._P.d_safe,
                    v_at_d_safe=self._P.link_speed_v_at_d_safe)
            row = link_speed_row(
                Jp_i, js.qdot,
                min(v_obst,
                    link_speed_cap(d_sc_min, v_max=self._P.link_speed_max,
                                   reaction_s=self._P.link_speed_reaction_s)),
                self._P.link_speed_activate_frac, lbl_i)
            if row is not None:
                a_s, v_s, lbl_s = row
                cap_a.append(a_s)
                cap_val.append(v_s)
                cap_grp.append(G_SPD)
                cap_link.append(lbl_s)

        # ISO 'reduced' mode: one extra TCP speed row at 250 mm/s ([S] for manual modes, [E] as a cell-wide derate;
        # not a rated speed-monitoring function). On the control point of FR3_TCP_LINK, the link iso_safety_monitor caps
        # too; without one this frame, the last entry (furthest along the chain). The TCP's SSM row stays alongside.
        iso_reduced = (bool(getattr(self._P, 'iso_enabled', False))
                       and str(getattr(self._P, 'iso_mode', 'automatic')) == 'reduced')
        if iso_reduced and spd_pts:
            tcp_pts = [t for t in spd_pts if FR3_TCP_LINK in t[2]]
            Jp_t, _clear_t, lbl_t, _v_t = (tcp_pts or spd_pts)[-1]
            row = link_speed_row(
                Jp_t, js.qdot,
                float(getattr(self._P, 'iso_tcp_reduced_speed', 0.25)),
                self._P.link_speed_activate_frac, f'red:{lbl_t}')
            if row is not None:
                a_s, v_s, lbl_s = row
                cap_a.append(a_s)
                cap_val.append(v_s)
                cap_grp.append(G_SPD)
                cap_link.append(lbl_s)

        # Rate-cap rows, TRAILING so the QP addresses them by slice: retreat caps and speed caps, both upper bounds
        # aᵀq̇ ≤ v stored negated, RHS from retreat_cap_rhs. After the stuck-joint-limit loop (it keys on label prefix).
        n_cap = len(cap_a)
        if n_cap:
            rows_a.extend(cap_a)
            rows_h.extend([CAP_H_SENTINEL] * n_cap)   # not a barrier — see const
            rows_jdq.extend([0.0] * n_cap)            # RHS is overwritten in the QP
            rows_group.extend(cap_grp)
            rows_vobs.extend([0.0] * n_cap)           # v_obs is folded into cap_v
            rows_link.extend(cap_link)

        if not rows_a:
            return None

        A     = np.vstack(rows_a)
        h_bar = np.array(rows_h,   dtype=np.float64)
        jdq_v = np.array(rows_jdq, dtype=np.float64)    # (n_c,) ċᵢ
        n_c   = A.shape[0]
        # [−A | −e_group]: aᵀq̈ + s_family ≥ b. Only the row's OWN family column
        # is −1; the other slack columns stay 0, so a row can never be relaxed
        # by another family's slack.
        grp   = np.asarray(rows_group, dtype=np.intp)
        G     = np.zeros((n_c, NX))
        G[:, :NV] = -A
        # Slack column: aᵀq̈ + mᵢ·s_g ≥ bᵢ. With weighted slack mᵢ = w_max/wᵢ on obstacle (and joint-limit) rows (see
        # risk_slack_weight; the most critical row keeps 1.0); otherwise the literal −1.0, G bit-identical.
        # Zone ladder: each obstacle row is scheduled off ITS OWN gap (never d_obs_min). None when off, all the way to
        # build_row_rhs (bit-identical scalar expression).
        k0_row = k1_row = zone_row = None
        m_zone = None
        idx_obs = np.flatnonzero(grp == G_OBS)
        if self._zones is not None:
            if idx_obs.size != len(obs_dz):
                # Cannot happen with the current builders; degrade to the
                # scalar gains rather than schedule the wrong rows.
                self._log.error(
                    f'zone ladder disabled this tick: {idx_obs.size} obstacle '
                    f'rows vs {len(obs_dz)} gaps', throttle_duration_sec=2.0)
            else:
                k0_row = np.full(n_c, float(self._P.k0_cbf))
                k1_row = np.full(n_c, float(self._P.k1_cbf))
                zone_row = np.full(n_c, ZONE_ACTIVE, dtype=np.int64)
                m_zone = np.ones(n_c, dtype=np.float64)
                if idx_obs.size:
                    k0v, k1v, mv, zv = self._zones.gains_array(
                        np.asarray(obs_dz, dtype=np.float64))
                    k0_row[idx_obs] = k0v
                    k1_row[idx_obs] = k1v
                    m_zone[idx_obs] = mv
                    zone_row[idx_obs] = zv
                # Only obstacle rows are scheduled: the rungs are in obstacle metres, the other families' "distance"
                # is a capsule gap or a radian.
        # Gains of the extra-source rows (extra_k0_cbf / extra_k1_cbf): a row binds at h̄ < (k1/k0)·v_obs and asks
        # k1 m/s² per m/s of closing speed. 0 = global gain; overrides the zone ladder on those rows.
        ek0 = float(getattr(self._P, 'extra_k0_cbf', 0.0))
        ek1 = float(getattr(self._P, 'extra_k1_cbf', 0.0))
        if (ek0 > 0.0 or ek1 > 0.0) and idx_obs.size == len(obs_src):
            idx_extra = idx_obs[np.asarray(obs_src, dtype=np.int64) != 0]
            if idx_extra.size:
                if k0_row is None:
                    k0_row = np.full(n_c, float(self._P.k0_cbf))
                    k1_row = np.full(n_c, float(self._P.k1_cbf))
                if ek0 > 0.0:
                    k0_row[idx_extra] = ek0
                if ek1 > 0.0:
                    k1_row[idx_extra] = ek1
        # Bounded depth push (retreat_excess_speed_max): with h̄ < 0 a row rests at v = v_obs + (k0/k1)·|h̄|, and h̄
        # carries the speed-proportional margins too, so the arm fled at ~2x the approach speed. Flooring h̄ in the k0
        # term at −dv·k1/k0 caps the excess at dv; k1·v_obs is untouched.
        h_pen_row = None
        dv_pen = float(getattr(self._P, 'retreat_excess_speed_max', 0.0))
        if dv_pen > 0.0 and idx_obs.size:
            kk0 = k0_row if k0_row is not None else np.full(n_c, float(self._P.k0_cbf))
            kk1 = k1_row if k1_row is not None else np.full(n_c, float(self._P.k1_cbf))
            h_pen_row = np.full(n_c, -np.inf)
            h_pen_row[idx_obs] = -dv_pen * kk1[idx_obs] / np.maximum(kk0[idx_obs], 1e-9)
        # A soft prediction row is its hard row moved to the forecast: same gains
        # (zone ladder, extra_k*_cbf) and the same bounded depth push.
        idx_pred = np.flatnonzero(grp == G_PRED)
        if idx_pred.size:
            parent = np.asarray(pred_parent, dtype=np.intp)
            for arr in (k0_row, k1_row, zone_row, h_pen_row):
                if arr is not None:
                    arr[idx_pred] = arr[parent]
        m_pred = np.asarray(pred_m, dtype=np.float64) if idx_pred.size else None
        if m_pred is not None and np.allclose(m_pred, 1.0):
            m_pred = None                            # fixed schedule: G bit-identical
        m_row = None
        self.diag_w = self.diag_wq = None
        if self._P.enable_weighted_slack:
            m_row = np.ones(n_c, dtype=np.float64)
            for fam, wl, diag in ((G_OBS, obs_w, 'obs'), (G_QLIM, qlim_w, 'qlim')):
                idx_w = np.flatnonzero(grp == fam)
                if idx_w.size != len(wl):
                    m_row = None
                    self._log.error(
                        f'weighted slack disabled this tick: {idx_w.size} '
                        f'{diag} rows vs {len(wl)} weights',
                        throttle_duration_sec=2.0)
                    break
                if idx_w.size:
                    w_arr = np.asarray(wl, dtype=np.float64)
                    m_row[idx_w] = self._P.slack_weight_max / w_arr
                    if fam == G_OBS:
                        self.diag_w = w_arr
                    else:
                        self.diag_wq = w_arr
            if m_row is None:
                self.diag_w = self.diag_wq = None
        # The zone multiplier composes with the criticality one: criticality (w_max/w in [1, w_max]) loosens distant
        # rows, the ladder ([m_hold, 1]) tightens close ones; each is inert where the other works, and the product is
        # never looser than criticality alone.
        if m_zone is not None:
            m_row = m_zone if m_row is None else m_row * m_zone
        if m_pred is not None:
            if m_row is None:
                m_row = np.ones(n_c, dtype=np.float64)
            m_row[idx_pred] = m_row[idx_pred] * m_pred
        if m_row is None:
            G[np.arange(n_c), NV + grp] = -1.0
        else:
            G[np.arange(n_c), NV + grp] = -m_row
        # Phase-1 RHS feedforward, scattered onto the OBSTACLE rows by family
        # rather than by position, so it stays correct if the row builders are
        # ever reordered. None when the flag is off: the QP tick then skips the
        # add entirely and its expression is bit-identical to pre-Phase-1.
        b_ff = None
        if self._P.enable_velocity_feedforward:
            b_ff = np.zeros(n_c, dtype=np.float64)
            idx  = np.flatnonzero(grp == G_OBS)
            if idx.size == len(obs_bff):
                b_ff[idx] = obs_bff
            else:
                # Cannot happen with the current builders; if it ever does,
                # degrade to no feedforward rather than misalign the rows.
                self._log.error(
                    f'velocity feedforward disabled this tick: {idx.size} '
                    f'obstacle rows vs {len(obs_bff)} feedforward terms',
                    throttle_duration_sec=2.0)
                b_ff = None
        # ── Lateral-evasion bias ────────────────────────────────────────────
        # One vector for the whole snapshot, or None. None (not a zeros array)
        # so the 100 Hz tick can skip the add entirely and stay bit-identical
        # to the pre-evasion expression when the flag is off.
        esc_bias_v = None
        esc_w_max = 0.0
        if esc_rows:
            esc_w_max = max(w for _, w in esc_rows)
            b = evasion_bias(esc_rows, gain=self._P.lateral_evasion_gain,
                             max_bias=self._P.lateral_evasion_max_bias)
            if b.size == NV and float(np.linalg.norm(b)) > 0.0:
                esc_bias_v = b
        self.diag_esc_w = esc_w_max
        # Phase-2 bias: norm-capped as a WHOLE, so the swerve does not scale
        # with how many control points happen to face the same obstacle.
        outrun_v = None
        if outrun_acc is not None:
            n_o = float(np.linalg.norm(outrun_acc))
            if n_o > 0.0:
                cap = float(self._P.outrun_evasion_max_bias)
                if cap > 0.0 and n_o > cap:
                    outrun_acc = outrun_acc * (cap / n_o)
                outrun_v = outrun_acc

        lock_dir = None
        if lock_best is not None:
            lock_rows.sort(key=lambda r: r[0])
            lock_dir = self._livelock_direction(
                *lock_best[1:], extra_rows=[r[1] for r in lock_rows[:_LOCK_MAX_ROWS]])

        return ConstraintSnap(A, h_bar, jdq_v, G, obs.stamp,
                                    tuple(rows_link), float(d_obs_min),
                                    grp, float(d_sc_min),
                                    np.asarray(rows_vobs, dtype=np.float64),
                                    b_ff,
                                    np.asarray(cap_val, dtype=np.float64),
                                    int(n_cap),
                                    int(sum(1 for g in cap_grp if g == G_CAP)),
                                    esc_bias_v,
                                    float(esc_w_max),
                                    outrun_v,
                                    lock_dir,
                                    k0_row, k1_row, zone_row, h_pen_row)

    def _escape_row(self, ob, a: np.ndarray, Jp: np.ndarray, h: float,
                    v_obs: float, qdot: np.ndarray):
        """``(g, w)`` for one control point: escape direction in joint space and how badly the normal is losing.

        ``g = êᵀJ_p`` (the bias goes on q̈_nom, in joint space); a small ‖g‖ means the arm cannot move that way and the
        direction is dropped. ``h_dot = aᵀq̇ − v_obs`` includes the obstacle's motion (a still point next to a fast
        obstacle is in trouble). The STATIC acceleration box overstates the authority; ``lateral_evasion_authority``
        (< 1) covers that and the budget shared with the other rows.
        """
        w = evasion_urgency(
            float(h), float(a @ qdot) - float(v_obs),
            normal_brake_authority(a, self._lb, self._ub,
                                   eta=self._P.lateral_evasion_authority),
            engage_ratio=self._P.lateral_evasion_engage_ratio)
        if w <= 0.0 or ob.v_vec is None:
            return (np.zeros(NV), 0.0)
        e = escape_direction(ob.pr - ob.ph, ob.v_vec, Jp,
                             v_min=self._P.lateral_evasion_v_min)
        if e is None:
            return (np.zeros(NV), 0.0)
        return (e @ Jp, w)

    def _livelock_direction(self, a: np.ndarray, Jp: np.ndarray, n_w: np.ndarray,
                            v_vec, d_vec: np.ndarray, extra_rows=()):
        """(NV,) unit joint-space escape for the livelock nudge, or ``None``.

        Sideways is ⟂ v_obs when the obstacle moves (``lateral_direction``), else the fastest direction ⟂ n̂. Its
        joint-space image is projected onto the NULLSPACE of this row and of the other nearly binding obstacle rows
        (``extra_rows``), so the nudge has zero first-order effect on any barrier that matters (with one row only, a
        wedge flips the nullspace and the arm jiggles). Normalised; the node owns the magnitude.
        """
        from franka_experiments.utils.evasion_direction import lateral_direction
        if self._qdot_box is None:
            return None
        P = self._P
        axis = None
        if v_vec is not None:
            v = np.asarray(v_vec, dtype=np.float64).ravel()
            if v.size == 3 and np.all(np.isfinite(v)) and \
                    float(np.linalg.norm(v)) >= P.outrun_evasion_v_min:
                axis = v
        if axis is None:
            axis = n_w                       # any unit vector works as the axis
        e = lateral_direction(axis, Jp, self._qdot_box, d_vec, v_min=0.0)
        if e is None:
            return None
        g = e @ np.asarray(Jp, dtype=np.float64)
        rows = [np.asarray(a, dtype=np.float64)] + [np.asarray(r, dtype=np.float64)
                                                     for r in extra_rows]
        A = np.vstack(rows)
        # Projector onto the nullspace of the stacked rows; pinv handles the
        # duplicated row (a is usually also in extra_rows) and near-parallel
        # normals without a special case.
        g = g - A.T @ (np.linalg.pinv(A @ A.T) @ (A @ g))
        n_g = float(np.linalg.norm(g))
        if n_g < 1e-6:
            return None
        return g / n_g

    def _outrun_bias(self, ob, n_w: np.ndarray, Jp: np.ndarray, v_close: float,
                     h: float):
        """(NV,) joint-space escape bias for one control point, or ``None`` (never zeros, so the flag-off and
        static paths stay bit-identical). ``v_avail`` from the enforced velocity box, ``v_close`` the same conditioned
        speed the barrier and the retreat cap use.
        """
        from franka_experiments.utils.evasion_direction import (
            escape_direction as outrun_escape, evasion_bias as outrun_bias)
        if self._qdot_box is None:
            if not self._outrun_warned and self._log is not None:
                self._outrun_warned = True
                self._log.warn('enable_outrun_evasion is on but the builder has '
                               'no qdot_max — the escape bias is inert')
            return None
        if v_close <= 0.0 or ob.v_vec is None:
            return None
        P = self._P
        # DISTANCE GATE. Without it this fired at any range inside
        # cbf_obstacle_horizon (1.2 m), because the test compares a speed
        # against a speed and never looks at the gap. Stepping aside from
        # something a metre away is not evasion, it is noise with a direction.
        gap = float(P.outrun_evasion_engage_gap)
        gate = 1.0
        if gap > 0.0:
            if h > gap:
                return None
            # FADED over the outer third of the gate, never switched: the
            # bias is added to q̈_nom, so a step in the gate is a step in the
            # command. smoothstep, like every other blend in this filter.
            taper = 0.33 * gap
            x = min(max((gap - h) / taper, 0.0), 1.0)
            gate = x * x * (3.0 - 2.0 * x)
        # The trigger reads the CONDITIONED closing speed (as the barrier); the track VECTOR gives only the direction
        # (from the raw vector it fired at full urgency on a static obstacle the deadband held at zero).
        e, w, r = outrun_escape(
            n_w, ob.v_vec, Jp, self._qdot_box, ob.pr - ob.ph,
            margin=P.outrun_evasion_margin, ramp_start=P.outrun_evasion_ramp_start,
            v_min=P.outrun_evasion_v_min,
            v_avail_floor=P.outrun_evasion_v_avail_floor,
            v_close=v_close)
        if np.isfinite(r) and r > self.diag_outrun_r:
            self.diag_outrun_r = r
        elif not np.isfinite(r):
            self.diag_outrun_r = float('inf')
        if w > self.diag_outrun_w:
            self.diag_outrun_w = w
        if w <= 0.0:
            return None
        b = outrun_bias(e, Jp, v_close, w * gate, gain=P.outrun_evasion_gain,
                        accel=P.outrun_evasion_accel, v_ref=P.outrun_evasion_v_ref,
                        max_bias=P.outrun_evasion_max_bias)
        return b if b.any() else None

    def _retreat_cap(self, v_obs: float, h_bar: float) -> float:
        """[m/s] fastest separation rate this control point may be given.

        Thin binding of this node's parameters onto
        :func:`~franka_experiments.utils.cbf_state_rows.retreat_cap_speed`,
        which owns the formula and is where it is tested.
        """
        return retreat_cap_speed(
            v_obs, h_bar,
            base=self._P.retreat_cap_base_speed, obs_gain=self._P.retreat_cap_obstacle_gain,
            depth_gain=self._P.retreat_cap_depth_gain, depth_speed_ref=self._P.retreat_cap_depth_speed_ref,
            engage_gap=self._P.retreat_cap_engage_gap, max_speed=self._P.retreat_cap_max_speed)

    def _fast_track(self, ob, n_w: np.ndarray) -> bool:
        """Is this a young track whose CLOSING speed is beyond doubt?

        The span gate holds every track's velocity at 0 for ~265 ms (two-frame tracks report their prior), which a
        thrown object beats. A prior-dominated track has a covariance as large as its velocity, a real fast object a
        closing speed several sigma above zero, so a track younger than the gate is trusted when

            n̂ᵀv − k·sqrt(n̂ᵀ P_vv n̂)  >=  v_fast   and   frames_seen >= n_min

        (ball throw replay: 7 of 9 passes, ~180 ms before closest approach; static clutter never passes). Only the
        approaching half can pass, so it only tightens.
        """
        if not self._fast_on or ob.v_vec is None or ob.frames_seen < self._fast_min_frames:
            return False
        vn = float(n_w @ np.asarray(ob.v_vec, dtype=np.float64))
        if not np.isfinite(vn) or vn < self._fast_v:
            return False
        sn = 0.0
        if ob.vel_cov is not None:
            C = np.asarray(ob.vel_cov, dtype=np.float64)
            sn = float(np.sqrt(max(float(n_w @ C @ n_w), 0.0)))
            if not np.isfinite(sn):
                return False
        return vn - self._fast_k * sn >= self._fast_v

    def _obstacle_speed_tracked(self, ob, n_w: np.ndarray, lbl: str = '',
                                t_cap: float = 0.0) -> float:
        """Component of the TRACKED obstacle velocity along n̂ [m/s], > 0 = closing.

        ``n_w`` points OBSTACLE → CONTROL POINT and the residual defines v_obs = aᵀq̇ − ḋ = n̂ᵀṗ_obs, so the tracked
        estimate is the PLAIN projection (no sign flip) and the two sources are interchangeable here.

        No finite difference and no EMA (the Kalman filter already smooths and differentiates). A median and a
        deadband instead: a static depth blob's centroid wanders (tracked speed p90 0.19-0.25 m/s, excursions past
        1.6 m/s, not removable by tuning the filter). The median removes the 1-2 frame excursions at no cost on a real
        approach; the deadband makes a static scene exactly silent at the cost of the deadband itself (1.0 m/s reads
        0.84), which the un-deadbanded residual floor covers. Together: 2.95 → 1.41 rad/s² of p99 step.

        Returns 0.0 when the track is absent or too young (frames_seen counts MEASUREMENTS, not age).
        """
        fast = self._fast_track(ob, n_w)
        if ob.v_vec is None or (ob.frames_seen < self._min_frames_eff and not fast):
            return 0.0
        v = float(n_w @ np.asarray(ob.v_vec, dtype=np.float64))
        if not np.isfinite(v):
            return 0.0
        # Same clamp as the residual path (one bad frame must not fabricate m/s); a fast-trusted track gets the higher
        # ceiling a thrown object needs.
        vmax = max(self._P.obstacle_velocity_max, self._fast_max) if fast \
            else self._P.obstacle_velocity_max
        v = float(np.clip(v, -vmax, vmax))
        db = float(self._P.obstacle_velocity_track_deadband)
        if db > 0.0:
            # SOFT threshold, not a gate: subtracting keeps the map continuous.
            v = v - db if v > db else (v + db if v < -db else 0.0)
        return v

    def _obstacle_identity_changed(self, lbl: str, ob, t_cap: float) -> bool:
        """Did this control point's NEAREST OBSTACLE become a different body?

        Every temporal filter here is keyed on the control point. With two obstacles the argmin switches body, and the
        residual then differences the distance to TWO bodies (a 9 cm step in 33 ms = 2.7 m/s of fabricated approach,
        seen on hardware at the 2.0 m/s clamp, ending in a velocity reflex). The rotation guard, the median and the
        distance engine's spike rejection do not cover it.

        On a change only the closing-speed state is reset (residual anchor, frame counter, normal and hold, median
        window, uncertainty EMA): ``_obstacle_speed`` re-anchors and returns 0.0, while the memoryless tracker estimate
        still reports the new body's speed. ``_h_smooth`` is NOT reset: closer is taken at once and a jump farther is
        ramped, both already conservative.

        Signals:
        * ``track_id`` nonzero → different nonzero (ids are never reused); to/from 0 is not a change (dropouts).
        * a jump of ``closest_point_human``: ‖Δp_h‖ > max(jump_min, obstacle_velocity_max · Δt), Δt capped at
          ``_IDENT_DT_MAX``; jump_min sits above the argmin's patch hopping (~5 cm) and below two distinct bodies.

        ``obstacle_velocity_identity_jump <= 0.0`` disables the whole guard. False on first sight (identity recorded).
        """
        thr_min = float(getattr(self._P, 'obstacle_velocity_identity_jump', 0.0))
        if thr_min <= 0.0:
            return False
        ph = None if ob.ph is None else np.asarray(ob.ph, dtype=np.float64)
        if ph is not None and not np.all(np.isfinite(ph)):
            ph = None
        tid = int(ob.track_id)
        prev = self._obs_ident.get(lbl)
        self._obs_ident[lbl] = (tid, ph, float(t_cap))
        if prev is None:
            return False
        tid_prev, ph_prev, t_prev = prev
        if tid and tid_prev and tid != tid_prev:
            return True
        if ph is None or ph_prev is None:
            return False
        dt = float(t_cap) - t_prev
        if dt <= 1e-4:
            return False               # same perception frame — nothing moved
        thr = max(thr_min, self._P.obstacle_velocity_max * min(dt, _IDENT_DT_MAX))
        return bool(np.linalg.norm(ph - ph_prev) > thr)

    def _obstacle_speed(self, lbl: str, d_now: float, stamp: float,
                        adotq: float, n_hat: Optional[np.ndarray] = None) -> float:
        """Component of the OBSTACLE's velocity along n̂ [m/s], > 0 = closing, as the RESIDUAL

            v_obs = aᵀq̇ − ḋ_measured      (the gap closes at ḋ = n̂ᵀ(ṗ_robot − ṗ_obs) = aᵀq̇ − v_obs)

        rather than differentiating ``closest_point_human`` (an argmin that hops between patches). ``stamp`` is the
        depth CAPTURE time (receipt time carries transport jitter into the quotient).

        Rotation guard: when the nearest point hops to another patch the normal rotates and the difference becomes a
        projection error with a POSITIVE mean once clamped and maxed (a square wave of fabricated approach on a static
        obstacle). When n̂ rotated more than ``obstacle_velocity_normal_rot_max`` since the anchor frame the residual is
        discarded and the previous estimate HELD (not decayed), and the anchor re-set. Honest motion turns n̂ ~0.02 rad
        per frame, a 5 cm hop ~0.25; 0.0 disables. ``diag_rot_reject`` counts the rejections.

        Returns 0.0 until two perception frames have been seen.
        """
        self._obs_frames[lbl] = self._obs_frames.get(lbl, 0) + 1
        prev = self._obs_vel.get(lbl)
        if prev is None:
            self._obs_vel[lbl] = (d_now, stamp, 0.0)
            if n_hat is not None:
                self._obs_nhat[lbl] = np.array(n_hat, dtype=np.float64, copy=True)
            return 0.0
        d_prev, t_prev, v_prev = prev
        dt = stamp - t_prev
        # HOLD until the anchor is old enough: Δd/dt divides a fixed depth noise by dt, so a shorter interval (a faster
        # camera) means more noise into k1. Holding keeps the derivative's noise gain, the EMA, the median and the
        # rotation hold at their tuned durations at any rate; h still uses the newest distance. 0 = per-frame.
        if dt <= max(1e-4, self._vres_dt_min):
            return v_prev                  # not enough time yet — hold
        rot_max = float(getattr(self._P, 'obstacle_velocity_normal_rot_max', 0.0))
        if rot_max > 0.0 and n_hat is not None:
            n_new = np.asarray(n_hat, dtype=np.float64).ravel()
            n_old = self._obs_nhat.get(lbl)
            self._obs_nhat[lbl] = np.array(n_new, copy=True)
            if n_old is not None:
                # Both are unit vectors by construction upstream; clip anyway,
                # because acos of 1+1e-16 is a NaN that would silently disable
                # the guard for the rest of the run.
                c = float(np.clip(n_new @ n_old, -1.0, 1.0))
                held = self._obs_rothold.get(lbl, 0)
                # The hold is bounded in TIME, not in frames: what is being
                # bounded is how long a stale-low estimate may be trusted while
                # the geometry is too confusing to read, and that is a duration.
                t0 = self._obs_rothold_t0.get(lbl)
                if self._rot_hold_s > 0.0:
                    within = t0 is None or (stamp - t0) < self._rot_hold_s
                else:
                    within = held < _ROT_HOLD_MAX
                if c < np.cos(rot_max) and within:
                    self.diag_rot_reject += 1
                    self._obs_rothold[lbl] = held + 1
                    if t0 is None:
                        self._obs_rothold_t0[lbl] = stamp
                    # Re-anchor on the NEW geometry, keep the old velocity.
                    self._obs_vel[lbl] = (d_now, stamp, v_prev)
                    return v_prev
                self._obs_rothold[lbl] = 0
                self._obs_rothold_t0.pop(lbl, None)
        d_dot = (d_now - d_prev) / dt
        v_raw = adotq - d_dot
        # Cap at a physically plausible approach speed, same scale the distance
        # engine uses for its own spike rejection. A depth artefact can
        # otherwise fabricate metres per second out of one bad frame.
        v_raw = float(np.clip(v_raw, -self._P.obstacle_velocity_max, self._P.obstacle_velocity_max))
        # EMA weight from the time constant when configured (alpha = exp(-dt/tau) keeps the 75 ms at any update rate).
        a = (ema_alpha_for(self._vres_tau, dt) if self._vres_tau > 0.0
             else self._P.obstacle_velocity_alpha)
        v = a * v_prev + (1.0 - a) * v_raw
        self._obs_vel[lbl] = (d_now, stamp, v)
        return v

    def _frame_id(self, link: str) -> int | None:
        if link not in self._fid_cache:
            self._fid_cache[link] = self._kin.resolve_frame_id(link)
        return self._fid_cache[link]
