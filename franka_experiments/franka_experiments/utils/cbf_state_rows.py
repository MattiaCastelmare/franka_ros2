"""Extra HOCBF rows for the QP: self-collision and joint position limits.

Both were previously handled — badly — outside the QP:

* self-collision was a post-solve VETO that replaced the command wholesale, so
  the arm stopped dead instead of steering around the problem;
* joint position limits were a per-joint BOX clip, a hard wall that saturates
  one joint at the last moment. Measured on hardware: joint4 sitting exactly on
  its braking curve had its box collapse to ``lb = 0``, the commander kept
  asking for -4 rad/s², and the 4 rad/s² clip on that single joint produced
  ``dnorm=10.989`` with ``dq_ort=10.941`` — the whole deviation dumped
  orthogonally to anything the CBF was doing, a command the arm could not track
  (``trk_err=8.428``), ending in a ``joint_velocity_violation`` reflex.

As HOCBF rows both engage GRADUALLY and the QP spreads the correction across
joints in the least-squares sense, exactly as it already does for obstacles.
The velocity/position box stays underneath as the hard floor — a row can be
relaxed by the slack, a box cannot.

Row convention (identical to the obstacle rows in cbf_safety_filter):

    aᵀ q̈ + s  ≥  −k1·(aᵀ q̇) − k0·h − ċ

so a builder returns ``(a, h, jdq, label)`` and the node appends it to the same
``rows_a / rows_h / rows_jdq / rows_link`` lists.

Everything here is pure numpy plus the caller's kinematics object; no ROS.
"""

from __future__ import annotations

import math
import time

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
from franka_experiments.utils.self_shadow import shadow_row
from franka_experiments.utils.hocbf_terms import (
    geometric_kappa_lower_bound, normal_rate_fit, obstacle_accel_lower_bound)
from franka_experiments.utils.self_collision import (
    Capsule,
    segment_segment_closest,
)

Row = Tuple[np.ndarray, float, float, str]


# ── Joint position limits ────────────────────────────────────────────────────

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

    Two barriers per joint:

        upper:  h = q_max − margin − q ,  ḣ = −q̇  ⇒  a = −e_j
        lower:  h = q − margin − q_min ,  ḣ = +q̇  ⇒  a = +e_j

    ``ċ = 0`` exactly: ḧ = ∓q̈ has no drift term, unlike the Cartesian rows
    where J̇q̇ appears.

    A row is emitted only while ``h < horizon``; beyond that the linear HOCBF is
    non-binding anyway and the row would only inflate ``n_c`` (and with it OSQP
    ``setup()`` churn). Rows come out in a deterministic order — joint index,
    then upper before lower — so the QP's sparsity pattern is stable frame to
    frame and the warm start stays valid.

    VELOCITY-AWARE HORIZON (``qdot`` and ``a_auth`` given). A fixed distance
    horizon has a failure mode that was measured on hardware: the position
    braking curve in ``hard_accel_box`` starts clipping a joint as soon as

        h < q̇² / (2·a_auth)

    which for joint2 at 1.02 rad/s is 0.337 rad — BEYOND the 0.30 rad row
    horizon. So the hard, non-negotiable box clipped the joint while the soft,
    negotiable row did not yet exist. The QP could not trade that joint against
    the others, so it dumped the correction orthogonally instead: ``dq_ort``
    reached 19.5 rad/s² with ``vbite`` stuck on joint2 and ``s[qlim]`` at zero
    — the row was never even asked. That is the same shape as the joint4
    incident in this module's header, and it ends the same way.

    With ``qdot``/``a_auth`` the horizon becomes ``max(horizon, lead·q̇²/(2·a))``
    in the direction of travel only — a joint moving AWAY from a limit gets no
    inflation — so the row is guaranteed to exist before the box bites, and
    ``lead`` (> 1) sets how far ahead. The row still self-deactivates through
    ``−k0·h``; this only controls when it is present at all.

    ``qdot=None`` reproduces the fixed-horizon behaviour exactly.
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
#
# Every other row here bounds a barrier's rate from BELOW. These two helpers
# build the missing upper bound: how fast the filter is allowed to run away.
#
# The HOCBF row demands  n̂ᵀJ q̈ ≥ −k1·ḣ − k0·h̄ − ċ  and says nothing about the
# other side, so once h̄ < 0 the demanded floor grows with k0·|h̄| and the QP
# keeps accelerating the arm away for as long as the violation lasts. Fast
# retreat next to a person is its own hazard — and the arm is left with a large
# velocity and a large tracking error once the obstacle is gone.
#
# A cap row is the SAME direction n̂ᵀJ bounded from above, stored with a = −n̂ᵀJ
# so the node's generic ``G = [−A | −e_group]`` assembly turns it into an upper
# bound with no special case anywhere in the QP path.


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
        v_cap  = min( max_speed,
                      base
                      + obs_gain·max(v_obs,0)
                      + depth_gain·max(−h̄,0)·ramp
                      + relief )

    The governing idea is PROPORTIONALITY: how fast the robot may back away is
    set by how fast the obstacle is coming in, not by how alarming the geometry
    looks. A person stepping slowly toward the arm should be answered by the arm
    stepping slowly away; anything else is a hazard of its own.

    Read as a function of ``h̄`` the cap is V-shaped, with its minimum exactly at
    the barrier:

    * ``h̄ ≥ engage_gap`` — ``relief`` saturates the cap at ``max_speed``. The
      arm is doing its task, not avoiding, and a cap here would throttle
      ordinary motion along an arbitrary obstacle normal. That was measured:
      ``retreat=+0.161/0.150`` with the nearest obstacle 0.389 m away and no
      avoidance happening at all. ``relief`` is a RAMP rather than an on/off
      gate on purpose — a gate would have to sit either above the distance
      where a fast approach first engages the barrier (useless) or below it
      (a step in the cap at the worst moment). ``engage_gap ≤ 0`` disables the
      relief entirely, so the cap applies at full strength everywhere — the
      pre-ramp behaviour, kept reachable from configuration.
    * ``h̄ = 0`` — ``relief`` is zero and the cap is purely proportional:
      ``base + obs_gain·v_obs``. This is where avoidance happens and where the
      shaping is meant to be tightest.
    * ``h̄ < 0`` — the depth term escalates, gated by ``ramp``.

    The terms:

    * ``base`` — the creep, not a retreat speed. It is what remains when the
      obstacle is stationary, and its only job is to let the arm walk out of a
      violation that nothing is making worse. Keep it small: it is the one term
      that is NOT proportional to anything.
    * ``obs_gain·v_obs`` — the proportional term, and the one that should
      dominate. At ``obs_gain = 1`` the arm may separate exactly as fast as the
      obstacle closes, which holds the gap without outrunning anything: at the
      barrier the constraint is then simply ``ḣ = n̂ᵀJq̇ − v_obs ≤ base``.
      ``v_obs`` is clamped to the approaching half upstream, so a receding
      obstacle contributes nothing.
    * ``depth_gain·max(−h̄,0)·ramp`` — escalation for a violated barrier, scaled
      by ``ramp``. Without ``ramp`` this is the hole in the proportionality: a
      slow obstacle that ends up deep inside ``d_safe`` authorises a fast
      retreat purely because the geometry is bad — exactly the "l'ostacolo si
      muove lentamente ma il robot si allontana troppo velocemente" case. With
      it, depth can only amplify an approach that is actually happening.
      ``depth_speed_ref`` is the closing speed at which the escalation reaches
      full strength; ``≤ 0`` disables the ramp and restores the older,
      speed-independent behaviour.
    * ``max_speed`` — absolute ceiling regardless of the above.

    The clamps are what make the escalation temporary: the instant the obstacle
    leaves ``d_safe`` and stops closing, both extra terms vanish and the cap is
    ``base`` plus whatever ``relief`` the distance now buys.

    This bound is SOFT — it has its own slack, priced well below the barrier's,
    so a genuine emergency still overrules it. Being proportional is a shaping
    policy, not a safety guarantee; the barrier remains the guarantee.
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
    """RHS of the cap rows for ``G x ≤ h_qp``.

    With the row stored as ``a = −n̂ᵀJ``, the node's ``G[:, :nv] = −A`` gives
    ``+n̂ᵀJ q̈ − s ≤ h_qp``, and the one-step bound

        n̂ᵀJ (q̇ + q̈·T) ≤ v_cap

    is exactly ``h_qp = (v_cap − n̂ᵀJ q̇) / T``, with ``n̂ᵀJ q̇ = −(A_cap q̇)``.

    ``horizon`` is symmetric on purpose — see the parameter docs. Uses the RAW
    ``q̇``: this is a measured velocity, not the noisy derivative the barrier's
    ``k1`` term filters.
    """
    return (cap_v + A_cap @ qdot) / float(horizon)


def link_speed_cap(clearance: float, *, v_max: float, reaction_s: float) -> float:
    """[m/s] fastest a control point may travel, given the room it has left.

        v_allow = min( v_max, clearance / reaction_s )

    Two different bounds, and the tighter wins:

    * ``v_max`` is the flat ceiling — no part of the robot moves faster than
      this, whatever the configuration. The joint velocity box cannot express
      it: a folded or near-singular arm decouples joint speed from task speed
      in both directions, so modest ``q̇`` can whip a link and vice versa.
    * ``clearance / reaction_s`` is the GEOMETRIC bound, and the reason this
      exists at all. The barrier is rebuilt at 50 Hz from ~30 Hz perception,
      so between two evaluations a point travels ``v·Δt`` blind. Let it move
      faster than its own remaining gap divided by that blind time and it can
      cross the barrier BETWEEN samples — the constraint was never violated at
      any instant the QP looked at, and the links interpenetrate anyway. This
      is plain discretisation tunnelling, and no amount of k0/k1 tuning fixes
      it: the fix is to forbid the speed that makes the gap jumpable.

    ``reaction_s`` is that worst-case blind time: perception period + QP period
    + actuation lag, not the QP period alone.
    """
    return min(float(v_max), max(float(clearance), 0.0) / float(reaction_s))


def obstacle_link_speed_cap(clearance: float, *, v_max: float, d_safe: float,
                            v_at_d_safe: float) -> float:
    """:func:`link_speed_cap` for an OBSTACLE gap, scaled with ``d_safe``.

        v_allow = min( v_max, v_at_d_safe · clearance / d_safe )

    i.e. the blind time is ``d_safe / v_at_d_safe`` instead of the fixed
    ``link_speed_reaction_s``, so lowering ``d_safe`` lets a point approach
    proportionally closer and faster. ``v_at_d_safe = 1.0`` reproduces the
    fixed 0.20 s at ``d_safe = 0.20``. Once ``d_safe / v_at_d_safe`` drops
    below the real blind time (~0.085 s measured) the anti-tunnelling
    guarantee of the fixed term is gone — the price of a small ``d_safe``.
    Self-collision gaps keep the fixed-time :func:`link_speed_cap`: they have
    nothing to do with the obstacle barrier.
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

    ``‖ṗ‖ ≤ v_allow`` is a norm bound, not linear. Linearised along the
    direction the point is ACTUALLY travelling,

        v̂ᵀJp q̇ ≤ v_allow ,      v̂ = Jp q̇ / ‖Jp q̇‖

    which is exact for the current motion (``v̂ᵀJp q̇ = ‖ṗ‖``) and tightens the
    one direction that matters. Returned as ``a = −v̂ᵀJp`` so the node's generic
    ``G = [−A | −e]`` turns it into an UPPER bound, exactly like a retreat-cap
    row — and it shares that row's RHS builder, :func:`retreat_cap_rhs`.

    ``None`` when the point is slower than ``activate_frac·v_allow``: below that
    the row is non-binding and would only inflate ``n_c`` (and OSQP ``setup()``
    churn) on every control point at once. Same horizon-gate tradeoff every
    other row family here makes.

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
#
# How fast CAN this control point back away? Every row above bounds the
# separation rate from one side or the other; none of them says what the joint
# boxes physically allow along n̂. That number decides whether retreating along
# n̂ is a strategy at all — an obstacle closing faster than the point can ever
# move is not outrun, whatever the gains say — and, together with the pipeline's
# blind time, which obstacle speeds are evadable at all.
#
# Both maxima are EXACT and closed form. The velocity and acceleration boxes are
# products of per-joint intervals, so a linear form is maximised at a vertex,
# joint by joint; there is no LP to solve and nothing to converge. Near a
# singularity ‖a‖ collapses and both numbers collapse with it, which is the
# honest reading: the same joint box buys a fraction of the Cartesian authority
# it buys in a well-conditioned pose.
#
# Sign convention, so the numbers cannot be misread: ``a = n̂ᵀJ_p`` with n̂
# pointing OBSTACLE → CONTROL POINT, so ``aᵀq̇ > 0`` is SEPARATING and every
# function here maximises that. The maxima are invariant to the sign of n̂ —
# ``Σ|aᵢ|·q̇max,ᵢ`` is the same for ``±a`` — so a caller writing the row as
# ``−n̂ᵀJ_p`` (the retreat-cap storage) gets the same speed.


def retreat_speed_available(
    a: np.ndarray,          # (nv,) the row direction n̂ᵀJ_p
    qdot_max: np.ndarray,   # (nv,) per-joint velocity bound actually ALLOWED
    qdot_min: Optional[np.ndarray] = None,   # (nv,) lower bound; None → −qdot_max
) -> float:
    """[m/s] the fastest this control point can separate along n̂, at all.

        v_avail = max{ aᵀq̇ : q̇min ≤ q̇ ≤ q̇max } = Σᵢ max(aᵢ·q̇min,ᵢ, aᵢ·q̇max,ᵢ)

    which for the symmetric box is ``Σᵢ |aᵢ|·q̇max,ᵢ``. This is the LP over the
    joint velocity box solved exactly: the box is separable, so each joint
    independently takes the bound that helps.

    Pass the bound the filter actually enforces — ``velocity_box_margin ·
    qdot_max`` — not the datasheet limit, or the estimate is optimistic by that
    margin. With ``qdot_min`` the box may be asymmetric (the position braking
    curve makes it so near a joint limit); the estimate can then only shrink.

    Returns:
        A non-negative speed. Exactly 0.0 when ``a`` is the zero row — no
        joint motion changes this gap, so no retreat exists.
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
    """[m/s] separation rate this point can have ``t`` seconds from now.

        v(t) = min( v_avail,  aᵀq̇_now + a_avail·t )

    i.e. maximal acceleration along n̂ from the CURRENT rate, saturating at the
    velocity box. Starts from ``aᵀq̇`` and not from zero on purpose: a point
    already closing on the obstacle (``aᵀq̇ < 0``) has to cancel that first,
    and over a short ``t`` the answer is then NEGATIVE — after ``t`` seconds of
    maximal effort it is still moving toward the obstacle. That is the honest
    number and the caller must be able to see it, so it is not clamped.

    ``t = 0`` returns exactly ``aᵀq̇`` (nothing can change instantly); ``t → ∞``
    returns ``v_avail``.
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
    """[m] how far along n̂ the point can have moved after ``t`` seconds of
    maximal retreat — the integral of :func:`retreat_speed_reachable`:

        s(t) = v_now·t + ½·a_avail·t²                    while v(t) < v_avail
             = s(t₁) + v_avail·(t − t₁),  t₁ = (v_avail − v_now)/a_avail

    Signed like the speed: a point that is closing covers NEGATIVE distance
    until it has braked. With ``a_avail = 0`` the point coasts at ``v_now``.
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
#
# The HOCBF row already carries the obstacle's closing speed through the k1
# anticipation term (``ḣ = n̂ᵀJq̇ − v_obs``). These two terms are a SECOND,
# separately tunable use of the same estimate, ported from the Berdini
# implementation:
#
#   (a) a braking-distance tightening of the barrier itself,
#           h_eff = h − min( v_app² / (2·a_obs) , brake_max )
#       i.e. the barrier is measured not to where the obstacle IS but to where
#       it could still be after decelerating at a_obs. Note this is the
#       OBSTACLE's stopping distance under an ASSUMED deceleration — it is not
#       the robot's braking capability, which the joint accel box owns.
#
#   (b) a direct feedforward on the row's right-hand side, with its own gain
#       k_ff, so the "how hard do I react to a closing obstacle" lever is no
#       longer welded to k1 (which also sets the barrier's damping and cannot be
#       raised without making the whole row oscillate — measured on hardware at
#       k1 = 10.5, that single term was 159 % of h_qp's entire swing).
#
# Both are ZERO when v_app is zero, so the flag-off path is exact.


def velocity_feedforward_terms(
    v_app: float,
    *,
    decel: float,        # [m/s²] assumed obstacle deceleration a_obs
    gain: float,         # [-]    k_ff on the RHS feedforward
    brake_max: float,    # [m]    clamp on the braking-distance tightening
) -> Tuple[float, float]:
    """``(h_brake, b_ff)`` for one obstacle row.

    Args:
        v_app: closing speed of the obstacle along n̂ [m/s]. Negative values
            (receding) contribute nothing — the caller already clamps, and this
            clamps again so the function is safe to call on a raw estimate.
        decel: assumed obstacle deceleration ``a_obs`` [m/s²].
        gain: ``k_ff``.
        brake_max: hard cap on ``h_brake`` [m].

    Returns:
        ``h_brake`` — subtract it from the barrier: ``h_eff = h − h_brake``.
        ``b_ff``   — the RHS contribution, ALREADY SIGNED for this repo's
        convention. The QP row is assembled as ``G x ≤ h_qp`` with
        ``G[:, :nv] = −A``, i.e. ``aᵀq̈ + s ≥ −h_qp``, so a LARGER ``h_qp``
        is a LOOSER row. A closing obstacle must tighten, hence ``b_ff ≤ 0``
        and the caller adds it: ``h_qp += b_ff``. (In the ``aᵀq̈ + s ≥ b``
        convention of the source implementation this is the stated
        ``b += k_ff·v_app``; the sign flip is the convention, not a change.)

    ``brake_max`` is not optional hygiene. ``v_app`` is capped at
    ``obstacle_velocity_max`` = 2.0 m/s upstream, so an unclamped ``h_brake``
    reaches ``2²/(2·4) = 0.5 m`` — more than three times ``d_safe``. One depth
    artefact would then drive the barrier deeply negative and the QP would
    answer with a maximal retreat, which is the failure this filter has already
    been bitten by twice.
    """
    v = max(float(v_app), 0.0)
    h_brake = min(v * v / (2.0 * float(decel)), float(brake_max))
    return h_brake, -float(gain) * v


def velocity_standoff(v_app: float, *, time_s: float, max_m: float) -> float:
    """[m] extra safety distance PROPORTIONAL to the obstacle's closing speed.

        h_std = min( time_s · max(v_app, 0) , max_m )
        d_safe_eff = d_safe + h_std

    The separation-distance idea of speed-and-separation monitoring (ISO/TS
    15066: the human's contribution is v_h·(T_r + T_s)): the faster something
    closes, the further away the barrier sits, LINEARLY in the speed. A static
    obstacle is kept at exactly ``d_safe``; one closing at 0.5 m/s at
    ``d_safe + 0.5·time_s``. Everything downstream of ``h`` — the row's
    ``−k0·h`` term, the retreat cap's relief ramp, the evasion urgency —
    therefore engages earlier for a fast obstacle and later for a slow one.

    The braking term in :func:`velocity_feedforward_terms` is the same kind of
    tightening but QUADRATIC (``v²/2a``): negligible at a walking hand's
    0.3 m/s (1 cm at 4 m/s²), saturated a little above 1 m/s. This one is the
    proportional lever; the two add when both flags are on.

    Only the approaching half counts (``v_app`` is clamped here too), so the
    term can only tighten. ``max_m`` bounds what one bad estimate can do to
    the barrier, for the same reason ``brake_max`` exists.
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
    """[m] barrier tightening bought by the tracker's ADMITTED uncertainty.

        h_eff = h − k_sigma · sqrt(n̂ᵀ P_vv n̂) · t_latency

    WHY THIS IS POSSIBLE AT ALL, AND ONLY NOW
    -----------------------------------------
    Every other conservative term in this filter is tuned from a worst case
    guessed offline: ``d_safe``, ``obstacle_decel_assumed``,
    ``velocity_braking_margin_max``. They are constants, so they are wrong in
    both directions at once — too tight when the estimate happens to be good,
    too loose when it happens to be bad, and nothing in the filter can tell
    which situation it is in.

    A Kalman filter can. ``n̂ᵀP_vv n̂`` is the VARIANCE of the exact scalar the
    barrier consumes, reported by the estimator itself, and it moves: it
    collapses as a track accumulates measurements and inflates while a track
    coasts through an occlusion or is fed a wandering centroid. Multiplying its
    square root by a latency turns it into a DISTANCE — how far the obstacle
    could be from where the filter thinks it is, by the time the filter could
    react — which is directly comparable with the barrier it is subtracted
    from.

    The EMA'd scalar this replaces cannot support the term at all: it has no
    covariance, and there is nothing to derive one from. That is the structural
    argument for the whole pipeline, reduced to one function.

    Args:
        n_hat: (3,) unit normal, obstacle → control point.
        vel_cov: (3, 3) velocity covariance in the SAME frame as ``n_hat``, or
            ``None`` for "no estimate", which yields exactly 0.0.
        k_sigma: how many standard deviations to reserve. 2.0 ≈ 95 % of a
            Gaussian's one-sided mass.
        t_latency: [s] the blind time the uncertainty acts over — perception
            period + QP period + actuation lag. Deliberately the SAME value
            ``link_speed_cap`` uses (``link_speed_reaction_s``): both answer
            "how long can the world move without the filter noticing", and two
            independently-tuned constants for one physical quantity is how they
            drift apart.
        margin_max: [m] clamp, shared with the braking term for the same
            reason it exists there — an unbounded tightening driven by a
            perception artefact drives the barrier deeply negative and the QP
            answers with a maximal retreat.

    Returns:
        A NON-NEGATIVE tightening to SUBTRACT from the barrier. Never negative,
        so this term can only ever tighten — the same asymmetry every other
        estimate in this filter is held to. ``0.0`` exactly when there is no
        covariance, when the covariance is zero, or when ``k_sigma`` is 0.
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
#
# The barrier is built from where the obstacle WAS when the depth frame was
# captured, and acted on t_blind later (measured hop by hop in Phase 0: 48 ms
# median / 85 ms p95 at 30 fps, 118 / 168 ms at 15 fps). A person closing at
# 1 m/s is 5-9 cm nearer than the row believes; a thrown ball at 5 m/s is a
# quarter of a metre nearer. The k1 anticipation term reacts to the closing
# RATE, but the barrier VALUE itself still lags by the blind time. This moves
# the obstacle forward by the track's own motion model and prices the
# uncertainty of having done so, both as tightenings only.


def _median_exact(vals) -> float:
    """compute_opts o5: the value ``float(np.median(vals))`` returns, by sorting: the middle element,
    or for an even count the mean of the two middle ones computed as numpy does ((a + b) / 2).
    NaN anywhere -> NaN, as np.median."""
    v = sorted(float(x) for x in vals)
    n = len(v)
    if n == 0:
        return float('nan')
    if any(x != x for x in v):
        return float('nan')
    if n % 2:
        return v[n // 2]
    return (v[n // 2 - 1] + v[n // 2]) / 2.0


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
    """``(h_pred, h_unc)`` — two NON-NEGATIVE tightenings of one obstacle row.

    Prediction: the obstacle is moved to ``p + v·t + ½·a·t²`` and only the
    part of that displacement that CLOSES the gap is used,

        h_pred = max( n̂ᵀ(v·t + ½·a·t²), 0 )

    (n̂ points obstacle → control point, so motion along +n̂ closes). A
    receding or lateral obstacle tightens nothing: predicting it away would
    LOOSEN the barrier on a 30 Hz vision estimate, which no term here may do.

    Uncertainty: the position covariance propagated by the same model,

        P_pp(t) = P_pp + t·(P_pv + P_pvᵀ) + t²·P_vv
        h_unc   = min( k_sigma · sqrt( n̂ᵀ P_pp(t) n̂ ), margin_max )

    the exact constant-velocity propagation of the filter's own covariance
    (the acceleration blocks enter at t³ and beyond and are dropped —
    conservative at these horizons only if they are small, which a young
    track's are not; hence the clamp). Missing blocks are taken as zero,
    so an old-style message with velocity only still yields a term that is
    at least ``k_sigma·t·sqrt(n̂ᵀP_vv n̂)``.

    Every branch that cannot evaluate returns ``0.0`` for that term — never a
    guess, never a negative number.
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


# ── Sensor range uncertainty ─────────────────────────────────────────────────
#
# uncertainty_margin and latency_compensation_terms above both price what the
# TRACKER admits it does not know — a Kalman filter's own covariance. Neither
# says anything about the RAW DEPTH READING itself: a structured-light /
# stereo sensor's per-pixel range error is not a tracking artefact, it is a
# property of the sensor, present on the very first frame of a brand-new
# detection, before any track exists to have a covariance at all.
#
# Depth sensors of this kind measure a DISPARITY (or an equivalent phase/time
# offset) and convert it to range through z = f*B/disparity, so a roughly
# CONSTANT disparity error sigma_d [px] turns into a range error that grows
# QUADRATICALLY with range:
#
#     sigma_z(z) = z^2 / (f_px * baseline_m) * sigma_d_px
#
# (differentiate z = f*B/d w.r.t. d and take |dz/dd|*sigma_d). This is a
# textbook property of every stereo/structured-light depth camera on this
# rig — it is not measured per-track, it is fit ONCE offline
# (scripts/range_noise_calibration.py) against a static target at known
# distances, and the fitted constants live in configuration like every other
# sensor calibration value.


def sensor_range_uncertainty(
    z: float,
    *,
    f_px: float,
    baseline_m: float,
    sigma_d_px: float,
    k_sigma: float,
    margin_max: float,
) -> float:
    """[m] barrier tightening bought by the depth SENSOR's own range noise.

        sigma_z = z^2 / (f_px * baseline_m) * sigma_d_px
        margin  = min(k_sigma * sigma_z, margin_max)

    This is a NEW, independent term from :func:`uncertainty_margin` — that one
    prices the TRACKER's velocity covariance, this one prices the RAW RANGE
    MEASUREMENT the tracker (and the residual estimator) is built from. They
    answer different questions ("how sure is the filter about the velocity it
    inferred" vs "how sure is the sensor about the distance it just read") and
    are ADDITIVE, never alternatives: a fresh detection with no track yet has
    zero tracker uncertainty and full sensor uncertainty; an old, well-tracked
    obstacle still sits behind depth noise that does not shrink with more
    frames, because it is a property of THIS frame's pixel, not of history.

    Args:
        z: [m] raw range from the camera to the nearest obstacle point — the
            camera-frame depth of the winning pixel, NOT the surface gap `h`
            (which has the capsule radius and dilation margin subtracted) and
            NOT a base-frame Euclidean distance (which would reintroduce the
            extrinsic calibration's own several-centimetre bias into a term
            that is supposed to be about the sensor alone).
        f_px: [px] focal length. fx and fy are equal to within sensor
            manufacturing tolerance on the RealSense cameras this rig uses
            (see distance_engine's dilation-margin comment for the same
            simplification), so one scalar suffices.
        baseline_m: [m] the sensor's physical stereo/structured-light
            baseline — NOT `tracking.calibration_check.baseline_m` in
            fr3_complete.yaml, which is an unrelated drift-detector reference
            offset that happens to share a name.
        sigma_d_px: [px] disparity (or equivalent) measurement error,
            approximately constant for a given sensor — the number
            scripts/range_noise_calibration.py fits.
        k_sigma: how many standard deviations to reserve. 2.0 ~ 95% of a
            Gaussian's one-sided mass, the same convention every other
            k_sigma in this module uses.
        margin_max: [m] clamp, for the same reason every other margin_max in
            this module has one: an implausible single reading (a reflective
            surface, a sensor glitch) must not drive the barrier deeply
            negative and have the QP answer with a maximal retreat.

    Returns:
        A NON-NEGATIVE tightening to SUBTRACT from the barrier. Never
        negative and never NaN: `z <= 0`, a non-finite input, or a
        non-positive `f_px * baseline_m` all yield exactly 0.0 rather than a
        guess, the same discipline :func:`uncertainty_margin` holds itself to
        for a malformed covariance.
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
#
# The QP relaxes a family with ONE slack variable shared by every row in it:
#
#     aᵢᵀq̈ + s_g ≥ bᵢ        for every row i of family g,   cost ½ρ_g s_g²
#
# so when rows conflict the QP buys the same relief for all of them at once. A
# row 3 cm from contact and a row 40 cm away are relaxed by exactly the same
# amount. Weighting the slack COLUMN,
#
#     aᵢᵀq̈ + s_g / wᵢ ≥ bᵢ
#
# makes the relief each row receives inversely proportional to its criticality:
# a critical row (large w) gets little relief per unit of paid slack, a distant
# one gets a lot, so the QP's cheapest way out of a conflict is to bend the
# distant row and hold the near one. The slack stays SHARED — this is weighted
# sharing, not independent per-row relaxation, which would need one slack
# variable per row and hence a decision vector that resizes with n_c.
#
# NORMALISATION — the part that is easy to get wrong. Writing the column as
# −1/wᵢ makes the CRITICAL row's relief shrink while the distant row keeps
# today's. That sounds safer and is a trap: the shared slack is the max over
# wᵢ·rᵢ, so it inflates by up to w_max and its ½ρs² cost by up to w_max², and
# the obstacle family then out-prices ‖q̈ − q̈_nom‖² and distorts the solution
# far beyond "redistribute relaxation". Measured on the 4-row replay with the
# accel box saturated: s_obs went 3.0 → 15.0 for the same conflict.
#
# So the caller writes the column as −w_max/wᵢ instead. Identical RATIO between
# rows — the redistribution is the same — but the most critical row keeps
# EXACTLY today's column (−1.0) and the shared slack keeps today's magnitude,
# so no retuning of rho_slack is implied. The distant rows are the ones that
# move, gaining up to w_max× more relief, which is precisely the intent:
# relaxation is what a distant row is for.
#
# The weight uses the logistic that Flacco, Kröger, De Luca and Khatib use for
# the repulsive-vector magnitude in the depth-space collision-avoidance work
# ("A depth space approach to human-robot collision avoidance", ICRA 2012, and
# the JIRS 2015 journal version), where
#
#     V(d) = V_max / (1 + exp( α·(2d/ρ − 1) ))
#
# with ρ the distance of influence and α the shape. The same σ(·) is reused
# here as a criticality score rather than as a repulsion magnitude — same
# geometry, same knee at d = ρ/2, same saturation behaviour at both ends. It is
# borrowed for its shape and its provenance, not re-derived: a sigmoid is what
# keeps the weight continuous (so the QP's active set does not chatter as a
# control point drifts across a threshold) and bounded at both ends (so no
# single measurement can drive the weight to 0 or ∞).


def joint_limit_risk_margin(
    a: np.ndarray,          # the row's direction, ±e_j from joint_limit_rows
    h: float,               # the row's barrier value [rad]
    qdot: np.ndarray,       # (nv,) measured joint velocity
    a_auth: np.ndarray,     # (nv,) braking authority, eta·min(|acc_lb|,|acc_ub|)
) -> float:
    """Criticality ARGUMENT for a joint-limit row: margin left after braking.

        h_score = h − q̇²/(2·a_auth)      when the joint is CLOSING on this
        h_score = h                        limit, otherwise unchanged

    Scoring a joint-limit row on the raw ``h`` weights it far too late, and the
    numbers say so. The position braking curve in ``hard_accel_box`` starts
    clipping at ``h = q̇²/(2·a_auth)``; for the logged joint2 at 1.02 rad/s that
    is 0.335 rad, where a logistic with ``rho = 0.40`` scores only ``w = 1.07``
    — essentially neutral. The box was already fighting the joint while the
    weighting still considered it uninteresting.

    The post-braking margin fixes the ordering without a second parameter: at
    that same 0.335 rad the score is exactly 0.0, i.e. "no room left after
    stopping", and the weight saturates. A joint sitting at 0.335 rad with zero
    velocity scores 0.335 and stays neutral — which is correct, it is not in
    trouble. That is the difference between "near a limit" and "closing on a
    limit", and only the second is what the request was about.

    Direction matters: a joint moving AWAY from the limit this row guards gets
    no penalty. ``a`` is ``−e_j`` for an upper-limit row and ``+e_j`` for a
    lower one, so the closing speed is ``−a_j·q̇_j`` and only its positive part
    counts.

    This is the joint-space twin of the obstacle braking term in
    :func:`velocity_feedforward_terms`, and deliberately so — same physics, same
    shape, different units.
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
    """Criticality weight for one row's slack column. Returns w in [1, w_max].

        sigma(h) = 1 / (1 + exp( alpha·(2h/rho − 1) ))
        w(h)     = 1 + (w_max − 1)·sigma(h)

    Bounded BY CONSTRUCTION at both ends, which is the reason for the affine
    wrapper rather than using sigma directly:

    * ``h ≥ rho`` ⇒ ``sigma ≈ 0`` ⇒ ``w ≈ 1`` — a distant row, which the caller
      turns into the LARGEST slack multiplier (``w_max/w ≈ w_max``): the row
      that can afford to yield is the one that yields;
    * ``h ≤ 0``   ⇒ ``sigma ≈ 1`` ⇒ ``w ≈ w_max`` — a violated row, multiplier
      ``w_max/w ≈ 1``, i.e. EXACTLY today's slack column. The row that matters
      is left as it is rather than being tightened, which is what keeps the
      family's slack magnitude — and therefore its ½ρs² cost — unchanged;
    * ``w ≥ 1`` always, so the multiplier ``w_max/w`` lies in ``[1, w_max]``.
      Note what this claims and what it does not: relaxation is redistributed
      onto the rows that can afford it, and no row that matters is loosened —
      but distant rows genuinely do yield further than they do today. That is
      the mechanism, not a side effect.

    A useful interaction: when the Phase-1 feedforward is on, ``h`` already
    carries the obstacle's braking distance, so the criticality score becomes
    velocity-aware for free — a fast approach raises the weight before the
    geometry alone would.
    """
    z = float(alpha) * (2.0 * float(h) / float(rho) - 1.0)
    # exp overflows to inf for z >> 0, which is the correct limit (sigma -> 0);
    # guard only the warning, not the value.
    sigma = 1.0 / (1.0 + np.exp(np.clip(z, -700.0, 700.0)))
    return 1.0 + (float(w_max) - 1.0) * float(sigma)


# ── Self-collision ───────────────────────────────────────────────────────────

#: Self-collision ċ variants (Stage 5 extension, F-8-96 / F-8-107; opt-in).
SC_CDOT_MODES = ('coded', 'exact', 'slide_only')
#: self_collision_pieces (Stage 5 extension, 2026-11-27, opt-in): 'off' = one row per engaged
#: pair at its closest points (shipped); 'endpoints' = also one row per endpoint-to-segment
#: piece of that pair (see SelfCollisionRowBuilder._pieces_of).
SC_PIECE_MODES = ('off', 'endpoints')


def sc_cdot_terms(kin, fid_a, fid_b, a0, a1, b0, b1, pa, pb, d, n_w, v_rel):
    """The two terms of the exact capsule-gap ḧ that ``n̂ᵀ(J̇_a − J̇_b)q̇`` omits.

    With d(q) = min over s, t ∈ [0, 1] of ‖P_a(q, s) − P_b(q, t)‖ (segment axes
    P_a = a0 + s·u, P_b = b0 + t·w), the envelope theorem gives ḋ = n̂ᵀv_rel and

        d̈ = aᵀq̈ + n̂ᵀ(J̇_a − J̇_b)q̇ + κ + slide,
        κ     = (‖v_rel‖² − (n̂ᵀv_rel)²)/d ≥ 0        normal rotation
        slide = −βᵀ D_ss⁻¹ β ≤ 0                      the closest points sliding

    over the FREE parameters F ⊆ {s, t} (strictly inside (0, 1); an endpoint
    parameter is fixed):  G = [u, −w]_F, Π = I − n̂n̂ᵀ, D_ss = GᵀΠG/d,
    β_s = (Πv_rel/d)ᵀu + n̂ᵀ(ω_a × u),  β_t = −[(Πv_rel/d)ᵀw + n̂ᵀ(ω_b × w)].
    *v_rel* = (J_a − J_b)q̇ at the closest material points (full width), ω the
    frames' angular velocities (LOCAL_WORLD_ALIGNED; *kin* updated with q̇).
    Derived in Stage 5 (sg_stage5_20261125/scripts/f896_impact_v2.py) and
    checked there against central second differences (abs error ≤ 3.8e-7).

    Returns ``(kappa, slide, degenerate)``; *degenerate* is True when both
    parameters are free and the axes are near parallel (D_ss nearly singular;
    the pseudo-inverse is then the minimum-norm limit).
    """
    import pinocchio as pin
    kap = float((v_rel @ v_rel - (n_w @ v_rel) ** 2) / d)
    u = a1 - a0
    w = b1 - b0
    uu, ww = float(u @ u), float(w @ w)
    tol = 1e-6
    s = float((pa - a0) @ u / uu) if uu > 1e-18 else 0.0
    t = float((pb - b0) @ w / ww) if ww > 1e-18 else 0.0
    free_s = uu > 1e-18 and tol < s < 1.0 - tol
    free_t = ww > 1e-18 and tol < t < 1.0 - tol
    if not (free_s or free_t):
        return kap, 0.0, False
    lwa = pin.ReferenceFrame.LOCAL_WORLD_ALIGNED
    pv = (v_rel - n_w * float(n_w @ v_rel)) / d
    cols, beta = [], []
    if free_s:
        om_a = pin.getFrameVelocity(kin.model, kin.data, fid_a, lwa).angular
        cols.append(u)
        beta.append(float(pv @ u + n_w @ np.cross(om_a, u)))
    if free_t:
        om_b = pin.getFrameVelocity(kin.model, kin.data, fid_b, lwa).angular
        cols.append(-w)
        beta.append(float(-(pv @ w + n_w @ np.cross(om_b, w))))
    G = np.array(cols).T
    PG = G - np.outer(n_w, n_w @ G)
    Dss = (G.T @ PG) / d
    beta = np.array(beta)
    degenerate = False
    if Dss.shape[0] == 2:
        ev = np.linalg.eigvalsh(Dss)
        degenerate = bool(ev[0] <= 1e-6 * max(ev[1], 1e-300))
        slide = -float(beta @ np.linalg.pinv(Dss, rcond=1e-9) @ beta)
    else:
        dss = float(Dss[0, 0])
        slide = -float(beta[0] ** 2 / dss) if dss > 1e-300 else 0.0
    return kap, slide, degenerate


def _closest_on_segment(p: np.ndarray, a: np.ndarray, b: np.ndarray) -> np.ndarray:
    """The point of segment [a, b] closest to *p* (clamped projection)."""
    u = b - a
    uu = float(u @ u)
    s = 0.0 if uu <= 1e-18 else min(1.0, max(0.0, float((p - a) @ u) / uu))
    return a + s * u


class SelfCollisionRowBuilder:
    """HOCBF rows for capsule pairs that are closing on each other.

    The barrier is the SURFACE gap between two capsules,

        h = ‖p_a − p_b‖ − r_a − r_b − margin

    with ``p_a``/``p_b`` the closest points of the two segments. Both points are
    attached to moving links, so the relative Jacobian is what matters:

        ḣ = n̂ᵀ(ṗ_a − ṗ_b) = n̂ᵀ(J_a − J_b) q̇   ⇒   a = n̂ᵀ(J_a − J_b)
        ċ = n̂ᵀ(J̇_a − J̇_b) q̇

    This is the part the old post-solve veto could not do: it only knew the gap,
    not which joint motion changes it, so it had no way to ask the QP for a
    *different* command — only to refuse the one it had.

    Pair selection is the caller's (see ``self_collision.build_capsule_pairs``
    with the exclusion list from Franka's own SRDF). Only pairs whose gap is
    below ``horizon`` produce a row, so a normal pose contributes nothing.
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
        cdot_mode: str = 'coded',
        pieces: str = 'off',
    ):
        if cdot_mode not in SC_CDOT_MODES:
            raise ValueError(f'cdot_mode {cdot_mode!r}: expected one of {SC_CDOT_MODES}')
        if pieces not in SC_PIECE_MODES:
            raise ValueError(f'pieces {pieces!r}: expected one of {SC_PIECE_MODES}')
        if not capsules:
            raise ValueError(
                'no capsules — the URDF was built without with_sc:=true')
        self._caps = list(capsules)
        self._pairs = [(int(i), int(j)) for i, j in pairs]
        self._fids = [int(f) for f in frame_ids]
        # The *_sc model carries the hand and its finger joints, so Pinocchio's
        # nv exceeds the 7 the QP controls. Jacobian rows must be projected onto
        # the arm columns. Sound because the finger joints are held at zero
        # velocity, so they contribute nothing to ḣ — but the SLICE has to
        # happen after the full-width product, never before.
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
        # Stage 5 extension (F-8-96/F-8-107, opt-in): which ċ the rows carry.
        # 'coded' (default) = n̂ᵀ(J̇_a − J̇_b)q̇ at the closest MATERIAL points,
        # bit-identical to the pre-extension builder. See sc_cdot_terms.
        self._cdot_mode = cdot_mode
        self.n_cdot_degenerate = 0   # DIAGNOSTIC: near-parallel active pairs (pinv used)
        self.last_cdot_corr_min = 0.0  # DIAGNOSTIC: most negative correction, last build
        self.last_row_pairs: tuple = ()  # pair index k of each returned row, in order
        # Stage 5 extension (2026-11-27, opt-in): endpoint-piece rows. A piece row's
        # key in last_row_pairs is (k, p), p = 0..3 (see _pieces_of); 'off' adds none
        # and leaves build() bit-identical.
        self._pieces = pieces
        self.last_n_piece_rows = 0   # DIAGNOSTIC: piece rows in the last build

    @property
    def cdot_mode(self) -> str:
        return self._cdot_mode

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
        """EMA'd rate at which pair *k*'s gap is shrinking [m/s], >0 = closing.

        Finite difference of the gap between rebuilds, exactly the shape
        ``ConstraintBuilder._obstacle_speed`` already uses for the perceived
        obstacle — and for the same reason: the quantity that decides how early
        a row must engage is a RATE, and the Jacobian-based ``ḣ`` is only
        available for pairs whose Jacobians we have already paid for, which is
        the very set this is deciding. At the 50 Hz rebuild a 0.5 m/s closure
        moves the gap 10 mm per step, three orders of magnitude above the
        geometry's numerical noise, so the difference is well conditioned.

        Returns 0.0 (no anticipation, i.e. the pre-existing fixed horizon)
        whenever the timing is unusable: first sight of the pair, no stamp, or
        a Δt outside a sane window.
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
        """Rows for the pairs currently inside the (velocity-aware) horizon.

        *kin* must be a CBFKinematics already updated at the current q, q̇ with
        ``with_jdot=True`` — the caller owns that call so FK is paid once per
        tick no matter how many consumers need it.

        *v_full* is the FULL-width velocity of that model (nv, including any
        finger joints), not the 7-vector: the J̇ product needs every column.
        Returned rows are 7-wide, projected onto ``arm_v_ids``.

        *stamp* is the joint state's timestamp [s], used only to differentiate
        the gap for the anticipation term. ``None`` disables anticipation and
        restores the fixed-horizon behaviour exactly.

        ENGAGEMENT, and why it is not just ``gap < horizon``
        ---------------------------------------------------
        A fixed 0.08 m horizon gives a pair closing at 0.5 m/s about 160 ms of
        warning. The HOCBF row it then produces demands
        ``aᵀq̈ >= −k1·(aᵀq̇) − k0·h̄``, which at that speed and that gap is a
        large deceleration appearing in ONE tick — a step in q̈_safe, a torque
        spike through M·q̈, and the measured velocity overshooting into
        ``joint_velocity_violation``. The arm stopping "because of a pose where
        it would self-collide" is that step, not the collision.

        So the horizon is widened by how fast the pair is actually closing,
        ``horizon + lead_s · v_close``: at 0.5 m/s and lead_s = 0.35 the row
        appears at 0.26 m instead of 0.08 m, while h̄ is still large and
        ``−k0·h̄`` still leaves the row slack. The constraint then tightens
        CONTINUOUSLY over ~350 ms instead of stepping. A pair that is not
        closing keeps exactly the old horizon, so a normal pose still produces
        no rows.

        Strictly conservative in both directions: ``v_close`` is clamped to the
        approaching half, so the effective horizon is never SMALLER than the
        configured one, and the hysteresis below only ever keeps a row alive
        longer. Neither can remove a constraint that the old code would have
        emitted.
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
            # Hysteresis: a pair that already has a row keeps it until the gap
            # opens past release·horizon_eff. Without it a pair sitting near
            # the boundary adds and removes its row on alternate rebuilds —
            # each time a discontinuity in the constraint set, and (because
            # n_c changes) an OSQP setup() with the warm start thrown away.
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
        row_pairs = []
        self.last_cdot_corr_min = 0.0
        for gap, k, pa, pb in near[: self._max_rows]:
            row = self._pair_row(kin, v_full, k, pa, pb, gap, self._w1, self._w2)
            if row is not None:
                rows.append(row)
                row_pairs.append(k)
        self.last_n_piece_rows = 0
        if self._pieces == 'endpoints':
            for gap, k, pa, pb in near[: self._max_rows]:
                for p, ppa, ppb, pgap in self._pieces_of(k, pa, pb, self._w1, self._w2):
                    row = self._pair_row(kin, v_full, k, ppa, ppb, pgap, self._w1, self._w2)
                    if row is not None:
                        rows.append((row[0], row[1], row[2], f'{row[3]}#p{p}'))
                        row_pairs.append((k, p))
                        self.last_n_piece_rows += 1
        self.last_row_pairs = tuple(row_pairs)
        return rows

    def _piece_points(self, k, p, w1, w2):
        """Closest points (on capsule i, on capsule j) and gap of piece *p* of pair *k*:
        p = 0: endpoint a0, 1: a1 to segment b; 2: endpoint b0, 3: b1 to segment a."""
        i, j = self._pairs[k]
        a0, a1, b0, b1 = w1[i], w2[i], w1[j], w2[j]
        if p < 2:
            ppa = (a0 if p == 0 else a1).copy()
            ppb = _closest_on_segment(ppa, b0, b1)
        else:
            ppb = (b0 if p == 2 else b1).copy()
            ppa = _closest_on_segment(ppb, a0, a1)
        return ppa, ppb, float(np.linalg.norm(ppa - ppb)) - self._radius[i] - self._radius[j]

    def _pieces_of(self, k, pa, pb, w1, w2):
        """The endpoint-to-segment pieces of pair *k* that get their own row.

        The capsule-axis distance is d = min(d_II, d_0, d_1, d_2, d_3): the line-line
        distance while both closest points are interior, and the four distances of an
        endpoint to the other segment (``_piece_points``). Each piece is C¹ (a point-to-
        convex-set distance); d itself is a minimum, so it is only semiconcave: where
        the minimising piece changes, ḣ can only jump DOWN (with near-parallel axes,
        within a fraction of a millisecond). The pair row follows only the current
        minimiser, so the HOCBF never sees the piece about to take over (Stage 5
        extension, 2026-11-27). Enforcing the HOCBF on every piece that can become the
        minimum is the standard treatment of a min-barrier; the safe set {d ≥ ...} is
        unchanged, because every piece is ≥ d.

        A piece is returned when its gap minus the margin is inside the configured row
        horizon (the pair's engagement distance, without anticipation) and its closest
        points differ from the pair row's (*pa*, *pb*) (no duplicate rows). Returns
        [(p, pa_p, pb_p, gap_p)], pa_p on capsule i, pb_p on capsule j.
        """
        out = []
        for p in range(4):
            ppa, ppb, pgap = self._piece_points(k, p, w1, w2)
            if (float(np.linalg.norm(ppa - pa)) < 1e-6
                    and float(np.linalg.norm(ppb - pb)) < 1e-6):
                continue
            if pgap - self._margin < self._horizon:
                out.append((p, ppa, ppb, pgap))
        return out

    def _pair_row(self, kin, v_full, k, pa, pb, gap, w1, w2):
        """One HOCBF row (a, h, ċ, label) for pair *k* with closest points
        *pa*, *pb*; ``None`` when it has no normal or is not finite. *w1*/*w2*
        are the world endpoints the closest points came from (the builder's own
        buffers in ``build``, local arrays in ``evaluate_pairs``)."""
        i, j = self._pairs[k]
        delta = pa - pb
        norm = float(np.linalg.norm(delta))
        if norm < 1e-9:
            return None                      # exactly coincident: no normal
        n_w = delta / norm

        Ja, Jad = kin.point_jacobian(self._fids[i], pa)
        Jb, Jbd = kin.point_jacobian(self._fids[j], pb)
        # Full-width first, then project: slicing the Jacobian before the
        # product would silently drop the coupling through the wrist.
        a_full = n_w @ (Ja - Jb)
        a = np.ascontiguousarray(a_full[self._arm_v], dtype=np.float64)
        jdq = float(n_w @ ((Jad - Jbd) @ v_full))
        if self._cdot_mode != 'coded':
            kap, slide, degenerate = sc_cdot_terms(
                kin, self._fids[i], self._fids[j], w1[i], w2[i], w1[j], w2[j],
                pa, pb, norm, n_w, (Ja - Jb) @ v_full)
            corr = (kap + slide) if self._cdot_mode == 'exact' else slide
            self.n_cdot_degenerate += int(degenerate)
            self.last_cdot_corr_min = min(self.last_cdot_corr_min, corr)
            jdq = jdq + corr
        h = float(gap - self._margin)
        if not (np.all(np.isfinite(a)) and np.isfinite(h) and np.isfinite(jdq)):
            return None
        return (a, h, jdq, f'sc:{self._caps[i].body[-6:]}/{self._caps[j].body[-6:]}')

    def evaluate_pairs(self, kin, v_full: np.ndarray, ks):
        """Rows for the given pair indices *ks* at the state *kin* was updated
        with, WITHOUT touching the builder's engagement, closing-speed state or
        endpoint buffers (thread-safe against a concurrent ``build`` on another
        kinematics object). Used by the per-tick refresh (sc_rows_refresh: tick).

        Returns ``(rows, pairs, gaps)``: the rows in the order of *ks* (a pair
        without a normal is dropped, as in ``build``), their pair indices, and
        the surface gap of every evaluated pair.
        """
        n_cap = len(self._caps)
        w1 = np.empty((n_cap, 3))
        w2 = np.empty((n_cap, 3))
        for c, fid in enumerate(self._fids):
            oMf = kin.data.oMf[fid]
            R, t = oMf.rotation, oMf.translation
            w1[c] = R @ self._loc_p1[c] + t
            w2[c] = R @ self._loc_p2[c] + t
        rows, pairs, gaps = [], [], []
        for k in ks:
            if isinstance(k, tuple):            # endpoint piece (k, p), see _pieces_of
                kk, p = int(k[0]), int(k[1])
                pa, pb, gap = self._piece_points(kk, p, w1, w2)
                gaps.append(gap)
                row = self._pair_row(kin, v_full, kk, pa, pb, gap, w1, w2)
                if row is not None:
                    rows.append((row[0], row[1], row[2], f'{row[3]}#p{p}'))
                    pairs.append((kk, p))
                continue
            i, j = self._pairs[k]
            pa, pb, d = segment_segment_closest(w1[i], w2[i], w1[j], w2[j])
            gap = d - self._radius[i] - self._radius[j]
            gaps.append(gap)
            row = self._pair_row(kin, v_full, k, pa, pb, gap, w1, w2)
            if row is not None:
                rows.append(row)
                pairs.append(k)
        return rows, pairs, gaps


# ═════════════════════════════════════════════════════════════════════════════
#  The Self-Shadow Barrier rows
# ═════════════════════════════════════════════════════════════════════════════

class Shadow(NamedTuple):
    """One shadowed surface, as ``LinkDistance``'s ``shadow_*`` fields carry it.

    A depth return that the robot's OWN self-filter deleted and that the
    robot's own geometry cannot account for. Weaker evidence than an obstacle
    entry by construction — the pipeline threw these pixels away on the grounds
    that they MIGHT be the robot — which is why it gets its own constraint
    family, its own slack price and its own safety distance, and is never
    merged into the obstacle rows.
    """
    cp_label: str            # 'link#k', the control point this was measured on
    link: str                # that control point's end link
    d: float                 # surface gap [m] at CAPTURE time; may be < 0
    pr: np.ndarray           # (3,) the control point at capture, base frame
    ph: np.ndarray           # (3,) the shadowed surface point, base frame
    front_m: float = 0.0     # [m] in front of the debiased model surface


class ShadowRowBuilder:
    """HOCBF rows on the returns the depth self-filter deleted.

    THE BARRIER, and why the shadow point is FROZEN in the world:

        h = ‖p_j(q) − x‖ − offset − d_safe_ssb
        a = n̂ᵀJ_j,      ċ = n̂ᵀJ̇_j q̇,      v_obs = 0

    ``x`` is a depth measurement, and a depth measurement is a statement about
    the WORLD: a surface was observed at this place at this time. It does not
    move because the arm moved. So the row is an ordinary obstacle-shaped row
    with ``J_x = 0``, and the "unknown region moves with q" term that
    :func:`~franka_experiments.utils.self_shadow.shadow_row` carries is zero
    here by construction — it exists for the VOID regime, where nothing was
    observed and the unknown region really is a property of where the arm is.
    ``self_shadow.shadow_row`` is the single implementation of both.

    ``offset`` is the capsule radius perception had already subtracted
    (``‖pr − ph‖ − d``), carried so a row recomputed at the CURRENT control
    point position speaks the same units as the measurement and cannot
    double-count it — the same device ``memory_surface_gap`` uses, and for the
    same reason: the geometry is rebuilt at 50 Hz against a measurement
    captured earlier.

    THE HOLD. A shadow is a per-frame pixel measurement with no track behind
    it, so it flickers: the blob crosses the ``ssb_min_support_px`` threshold,
    or the guard band, between frames. Dropping the row on the first frame it
    is missing would make the constraint set churn (and, because n_c changes,
    throw away OSQP's warm start) exactly while something is close. A held row
    keeps the FROZEN point for ``hold_s`` and its surface is eroded by
    ``inflate_mps`` per second of age, so holding longer is strictly more
    conservative and never a stale certainty.

    Strictly additive: this builder can only ever add rows. It reads no
    obstacle row, writes none, and shares no state with them.
    """

    def __init__(self, *, d_safe: float, horizon: float, max_rows: int,
                 release: float = 1.0, hold_s: float = 0.0,
                 inflate_mps: float = 0.0, min_leverage: float = 0.0,
                 with_kappa: bool = False):
        self._d_safe = float(d_safe)
        self._horizon = float(horizon)
        self._max_rows = int(max_rows)
        self._release = float(release)
        self._hold_s = float(hold_s)
        self._inflate = float(inflate_mps)
        self._min_lev = float(min_leverage)
        self._kappa = bool(with_kappa)
        #: label -> (ph, offset, t_seen, front_m). Keyed on the control-point
        #: label, a FIXED finite key set, so it cannot grow without bound.
        self._held: dict = {}
        self._engaged: set = set()
        self.last_min_gap = float('inf')
        self.last_label = ''
        self.last_front_m = 0.0
        self.diag = {'seen': 0, 'held': 0, 'rows': 0, 'expired': 0,
                     'leverage': 0, 'degenerate': 0, 'no_kin': 0,
                     'out_of_horizon': 0, 'capped': 0}

    def describe(self) -> str:
        return (f'd_safe={self._d_safe:.3f} m, horizon={self._horizon:.3f} m, '
                f'max_rows={self._max_rows}, hold={self._hold_s * 1e3:.0f} ms, '
                f'erode={self._inflate:.2f} m/s')

    def build(self, shadows, stamp, *, cp_position, cp_jacobian, qdot,
              kappa_terms=None):
        """Rows for the shadows currently inside the horizon.

        Args:
            shadows: iterable of :class:`Shadow`, this frame's measurements.
            stamp: [s] capture time of the frame they came from. ``None``
                disables the hold entirely (every entry is this frame's), which
                is the conservative reading of "no usable clock".
            cp_position: ``label -> (3,) world position``, raising ``KeyError``
                on an unknown label. ``CBFKinematics.control_point_position``.
            cp_jacobian: ``label -> (J, J̇)``.
            qdot: (NV,) joint velocity, for the ``ċ`` term.
            kappa_terms: optional list, appended one κ per emitted row.

        Returns:
            ``[(a, h, ċ, label), …]`` — the same ``Row`` tuple every other
            family returns, so the assembler needs no special case.
        """
        for d in self.diag:
            self.diag[d] = 0
        self.last_min_gap = float('inf')
        self.last_label = ''
        self.last_front_m = 0.0

        # ── Refresh / expire the held set ─────────────────────────────────
        t = float(stamp) if stamp is not None else None
        for sh in shadows:
            off = float(np.linalg.norm(
                np.asarray(sh.pr, dtype=np.float64)
                - np.asarray(sh.ph, dtype=np.float64))) - float(sh.d)
            self._held[sh.cp_label] = (np.asarray(sh.ph, dtype=np.float64),
                                       off, t, float(sh.front_m))
            self.diag['seen'] += 1
        if t is not None:
            for lbl in [k for k, v in self._held.items()
                        if v[2] is None or not (0.0 <= t - v[2] <= self._hold_s)]:
                # A negative age is a clock that went backwards (a bag jump):
                # release, same as an expiry. Holding a measurement from the
                # future is not conservative, it is unexplainable.
                del self._held[lbl]
                self.diag['expired'] += 1
        elif self._hold_s <= 0.0:
            self._held = {k: v for k, v in self._held.items() if v[2] is None}
        self.diag['held'] = len(self._held)

        # ── Cheap scan: the gap only, no Jacobians ────────────────────────
        near = []
        for lbl, (ph, off, t_seen, front) in self._held.items():
            try:
                cp_now = np.asarray(cp_position(lbl), dtype=np.float64)
            except (KeyError, AttributeError, TypeError):
                self.diag['no_kin'] += 1
                continue
            age = 0.0 if (t is None or t_seen is None) else max(t - t_seen, 0.0)
            delta = cp_now - ph
            d_ctr = float(np.linalg.norm(delta))
            if d_ctr <= 1e-9:
                self.diag['degenerate'] += 1
                continue
            gap = d_ctr - off - self._inflate * age
            if gap < self.last_min_gap:
                self.last_min_gap = gap
                self.last_label = lbl
                self.last_front_m = front
            limit = (self._horizon * self._release if lbl in self._engaged
                     else self._horizon)
            if gap >= limit:
                self.diag['out_of_horizon'] += 1
                continue
            near.append((gap, lbl, cp_now, ph, off, age))

        if not near:
            self._engaged.clear()
            return []
        near.sort(key=lambda z: (z[0], z[1]))
        if len(near) > self._max_rows:
            self.diag['capped'] = len(near) - self._max_rows
        near = near[: self._max_rows]
        self._engaged = {lbl for _, lbl, _, _, _, _ in near}

        rows: List[Row] = []
        for gap, lbl, cp_now, ph, off, age in near:
            try:
                Jp, Jpd = cp_jacobian(lbl)
            except (KeyError, AttributeError, TypeError):
                self.diag['no_kin'] += 1
                continue
            row = shadow_row(cp_now, Jp, Jpd, ph, qdot,
                             rho=off + self._inflate * age, r_j=0.0,
                             d_safe=self._d_safe, with_kappa=self._kappa)
            if row is None:
                self.diag['degenerate'] += 1
                continue
            a, h, cdot, kap, _n, _L = row
            if float(np.linalg.norm(a)) < self._min_lev:
                # No leverage: the row cannot be satisfied by any q̈, so it
                # would be a constraint the QP can only pay slack for. See
                # test_self_shadow_derivatives' adjacency test for the case
                # where this is exact rather than merely small.
                self.diag['leverage'] += 1
                continue
            rows.append((a, h, cdot, f'ssb:{lbl}'))
            if kappa_terms is not None:
                kappa_terms.append(kap)
        self.diag['rows'] = len(rows)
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
    cdot_mode: str = 'coded',
    pieces: str = 'off',
) -> SelfCollisionRowBuilder:
    """Parse the ``*_sc`` capsules from *urdf_path* and wire up a builder.

    ``exclude_pairs`` should carry Franka's own SRDF ``reason="Never"`` list —
    without it the builder checks 47 pairs, 23 of which the manufacturer states
    cannot collide at any configuration, and several of those (link1/link3 above
    all) interpenetrate by centimetres at the home pose purely because every
    capsule radius already includes ``safety_distance``.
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
                                   release=release, gap_vel_alpha=gap_vel_alpha,
                                   cdot_mode=cdot_mode, pieces=pieces)


# ═════════════════════════════════════════════════════════════════════════════
#  The constraint set
# ═════════════════════════════════════════════════════════════════════════════
#
# Everything above builds ONE family of rows. This assembles all of them into
# the matrices the QP solves, and it is stateful: the barrier smoothing, the
# per-track obstacle-velocity filter and the frame counters have to persist
# between rebuilds.
#
# Runs at the CONSTRAINT rate (50 Hz), never on the QP tick, which is why it may
# allocate freely. The QP tick only reads the snapshot it returns.

FR3_JOINTS = [f'fr3_joint{i}' for i in range(1, 8)]
# Keys as they appear in franka_description/robots/fr3/joint_limits.yaml
FR3_JOINT_KEYS = [f'joint{i}' for i in range(1, 8)]

# One slack per CONSTRAINT FAMILY. A single shared slack couples families that
# have nothing to do with each other and are not even in the same units: on
# hardware a joint-limit row (radians) drove the shared slack to 3.37, and that
# same 3.37 relaxed every SELF-COLLISION row (metres) until the firmware had to
# fire self_collision_avoidance_violation on its own. Separate slacks let one
# family yield without disarming the others.
NV         = 7
#: Most CONSECUTIVE frames the residual's rotation guard may discard for one
#: control point before it accepts one anyway. Not a parameter: it bounds how
#: long a held estimate may go unrefreshed, which is a property of the failure
#: mode rather than a gain to tune.
#:
#: Without it, a nearest point alternating between two surface patches every
#: frame has NO pair of consecutive frames sharing a normal, so every frame is
#: rejected and v_obs freezes at whatever it was — indefinitely. Held is the
#: right answer for one bad frame and the wrong answer for a permanent one:
#: a stale-low estimate under-tightens the barrier exactly when the geometry is
#: too confusing to read, which is the worst time to be optimistic.
#:
#: 3 frames is 100 ms at 30 Hz, the same order as obstacle_velocity_min_frames,
#: and short enough that a genuinely accelerating obstacle is re-measured well
#: inside the barrier's own 0.3 s time constant.
#:
#: COUNTED IN FRAMES IS WHAT WENT WRONG. The perception stream is a parameter
#: now (848x480x90 since 2026-09-21), and at 84 Hz these 3 frames are 36 ms:
#: the guard gives up 2.8x sooner and the artefact it exists to suppress comes
#: straight through. The duration is what was reasoned about, so the duration
#: is what is configured — `obstacle_velocity_rot_hold_s` — and this stays only
#: as the fallback for a config that predates it.
_ROT_HOLD_MAX = 3

#: [s] the duration the 3 frames above stood for, at the 30 Hz they were
#: measured at. Default for `obstacle_velocity_rot_hold_s`.
_ROT_HOLD_S = 0.10

#: Hard cap on the median history when its window is a DURATION. Only there to
#: bound memory if the stream stalls; the window does the filtering. A constant
#: on purpose — deriving it from a nominal rate is how a 30 Hz assumption would
#: creep back in and silently shorten an 84 Hz stream's window.
_VMED_MAX_TAPS = 64

#: [s] longest gap over which the identity test's PHYSICAL term keeps growing.
#:
#: That term is ``obstacle_velocity_max · Δt`` — how far the fastest obstacle
#: the filter admits could have travelled — and it is the right bound for one
#: or two dropped depth frames. Left uncapped it grows without limit, so a
#: control point that went out of the obstacle horizon for ten seconds would
#: come back with a 20 m threshold and no jump could ever trip it. That is the
#: worst case for the anchor it protects: the residual would difference a
#: distance measured ten seconds ago against this one and call the quotient a
#: velocity.
#:
#: 0.2 s is ~6 frames at 30 Hz, an order of magnitude above the dropped-frame
#: case it exists to tolerate and well below any gap over which a difference
#: quotient is still a derivative. Not a parameter: it is the point at which
#: the previous sample stops being a neighbour, which is a property of the
#: estimator rather than a gain.
_IDENT_DT_MAX = 0.2

G_OBS, G_SC, G_QLIM, G_SING, G_CAP, G_SPD, G_SSB = 0, 1, 2, 3, 4, 5, 6

#: Rate-independent tuning: see the module that documents why every
#: window on this path is a duration and not a frame count.
from franka_experiments.utils.rate_scaling import ema_alpha_for, frames_for


def _approach_weight(v_o: float, v_ref: float) -> float:
    """Smoothstep of the conditioned closing speed: 0 static, 1 at ``v_ref``."""
    x = min(max(float(v_o) / max(float(v_ref), 1e-6), 0.0), 1.0)
    return x * x * (3.0 - 2.0 * x)

#: The link the ISO 'reduced' mode's 250 mm/s row is built on, and the one
#: ``iso_safety_monitor`` applies its copy of the same cap to (its
#: ``iso_tcp_link`` parameter defaults to this). Last entry of
#: ``robot.segment_links`` in fr3_complete.yaml.
FR3_TCP_LINK = 'fr3_link8'
#: One slack per constraint FAMILY. `ssb` is LAST and is APPENDED, never
#: inserted: every diagnostic that zips a slack vector against GROUP_NAMES, and
#: every bag column derived from one, keeps its position. The column exists
#: whether or not `ssb_rows_enabled` is set — an always-zero slack on a family
#: with no rows costs one decision variable and keeps the decision-vector
#: layout a constant of the BUILD rather than a function of a flag, which is
#: what makes a flags-off run comparable with a flags-on one.
N_SLACK = 7
GROUP_NAMES = ('obs', 'sc', 'qlim', 'sing', 'cap', 'spd', 'ssb')
NX = NV + N_SLACK   # [qddot(7), s_obs, s_sc, s_qlim, s_sing, s_cap, s_spd, s_ssb]

# Livelock escape (Phase 3c): obstacle rows closer than this [m] are all
# removed from the escape direction, up to this many of them.
_LOCK_ROW_H = 0.05
_LOCK_MAX_ROWS = 3

# h̄ stored on a retreat-cap row. Cap rows are not barriers — their RHS is
# overwritten in the QP tick — but they live in the same h_bar array, which is
# ALSO read by `n_active_cps` (count of h̄ < 0) and by the argmin that picks
# which row labels the CBFDIAG line. A large positive sentinel keeps them out of
# both without needing a mask in either place, and without inf ever entering the
# arithmetic.
CAP_H_SENTINEL = 1.0e3


def row_slack_slots(P) -> int:
    """Number of per-row obstacle slack columns appended after the family slacks.

    0 in the default ``obstacle_slack_mode: family`` (decision vector width NX,
    the historical layout); ``obstacle_row_slack_slots`` in ``row_l1``. Shared by
    the row builder (width of G) and the node (width of P, q and the box), so the
    two can never disagree about the layout.
    """
    if str(getattr(P, 'obstacle_slack_mode', 'family')) != 'row_l1':
        return 0
    return int(getattr(P, 'obstacle_row_slack_slots', 0))


# ── Immutable snapshots (atomic-swap shared state) ───────────────────────────

# ═══════════════════════════════════════════════════════════════════════════
# Evidence-conditioned barrier trust
# ═══════════════════════════════════════════════════════════════════════════
# One thesis, three mechanisms, each behind its own flag and each OFF by
# default: a row should be tightened, held or relaxed by what the perception
# chain has actually EARNED on that row, measured, rather than by a hand-set
# constant or by a velocity covariance that does not predict the error that
# actually hurts. The error that hurts is the reported DISTANCE being
# optimistic, and it is measurable against a simulator's ground truth.
#
# Every function here is pure and importable without rclpy, so the tests
# exercise the arithmetic and the gates directly.

#: Evidence classes, worst (most tightening) last. The class of a row is a
#: statement about the MEASUREMENTS behind it, never about its distance.
EV_FRESH = 'fresh'          # confirmed track, updated on this frame
EV_YOUNG = 'young'          # a track, but below the frames_seen gate
EV_COASTING = 'coasting'    # a confirmed track that stopped being updated
EV_UNTRACKED = 'untracked'  # track_id 0: this frame's pixel and nothing else
EV_REMEMBERED = 'remembered'  # no measurement at all; a memory row


def evidence_class(track_id: int, frames_seen: int, *, min_frames: int,
                   stale: bool) -> str:
    """Which evidence class a row belongs to.

    ``stale`` is the caller's answer to "has this track stopped being
    updated?", which only a consumer holding history can know: ``frames_seen``
    counts measurements, so a track coasting through an occlusion keeps its
    count frozen rather than growing. A frozen count with the track still
    present is the signature of exactly the regime where the measured distance
    optimism has its tail, and it is invisible to any single frame.
    """
    if int(track_id) == 0:
        return EV_UNTRACKED
    if stale:
        return EV_COASTING
    if int(frames_seen) < int(min_frames):
        return EV_YOUNG
    return EV_FRESH


def evidence_margin(cls: str, margins: dict) -> float:
    """Metres of tightening for an evidence class; 0.0 for an unknown one.

    Clamped at 0 from below on purpose: this term exists to make a row HARDER,
    and a negative entry in the configuration would quietly turn the mechanism
    into a relaxation. Unknown classes contribute nothing, so adding a class
    later cannot change an old configuration's behaviour.
    """
    m = float(margins.get(cls, 0.0))
    if not np.isfinite(m) or m < 0.0:
        return 0.0
    return m


def fitted_rate(samples) -> float:
    """Magnitude of the least-squares time slope of a vector sequence.

    ``samples`` is an iterable of ``(t, vec)``. Returns ``0.0`` for fewer than
    three samples or a degenerate time span, which is the conservative answer
    everywhere this is used (a rate of 0 means "no rotation observed", hence an
    infinite radius of curvature and no relaxation).

    A least-squares slope and not a difference of the two endpoints: the normal
    arrives at the perception rate and is already EMA-smoothed, so a two-point
    difference over one rebuild is dominated by its noise. The same fitted-slope
    discipline a surface-point velocity needs, for the same reason.
    """
    pts = [(float(t), np.asarray(v, dtype=np.float64)) for t, v in samples]
    if len(pts) < 3:
        return 0.0
    t = np.array([a for a, _ in pts])
    V = np.stack([b for _, b in pts])
    dt = t - t.mean()
    den = float(dt @ dt)
    if den <= 1e-12:
        return 0.0
    slope = (dt[:, None] * (V - V.mean(axis=0))).sum(axis=0) / den
    r = float(np.linalg.norm(slope))
    return r if np.isfinite(r) else 0.0


def measured_curvature_radius(v_perp_norm: float, normal_rate: float, *,
                              rate_floor: float) -> float:
    """rho_c estimated from the rotation of the contact normal, or ``inf``.

    For a locally spherical obstacle at centre distance rho_c,

        n_hatdot = (I - n n^T) v_rel / rho_c   ==>   rho_c = ||v_perp|| / ||n_hatdot||

    so the radius the curvature term needs is observable from the normal the
    perception chain already publishes, instead of being assumed. A flat
    surface -- a desk, a wall, the floor -- produces no normal rotation, so the
    estimate diverges and the curvature term vanishes on exactly those rows.

    Conservative in every direction it can be wrong. kappa = ||v_perp||^2/rho_c,
    so OVERestimating kappa is unsafe and overestimating kappa means
    UNDERestimating rho_c. Measurement noise inflates the observed rate, which
    would shrink rho_c, so ``rate_floor`` is subtracted from it first; a rate at
    or below the floor is read as no rotation at all and returns ``inf``.
    """
    r = float(normal_rate) - float(rate_floor)
    v = float(v_perp_norm)
    if not np.isfinite(r) or r <= 0.0 or not np.isfinite(v) or v <= 0.0:
        return float('inf')
    rho = v / r
    return rho if np.isfinite(rho) and rho > 0.0 else float('inf')


def segment_point_distance(a: np.ndarray, b: np.ndarray, p: np.ndarray) -> float:
    """Distance from point ``p`` to the segment ``a``--``b``."""
    ab = np.asarray(b, dtype=np.float64) - np.asarray(a, dtype=np.float64)
    ap = np.asarray(p, dtype=np.float64) - np.asarray(a, dtype=np.float64)
    den = float(ab @ ab)
    t = 0.0 if den <= 1e-18 else float(np.clip((ap @ ab) / den, 0.0, 1.0))
    return float(np.linalg.norm(ap - t * ab))


def in_self_mask(cam: np.ndarray, p: np.ndarray, points, *,
                 halo_rad: float, depth_tol: float) -> bool:
    """Would the perception chain's own self-mask have deleted ``p``?

    This is the predicate `real_time_distance` actually implements, and it is
    NOT occlusion. Per ``fr3_complete.yaml`` `mask:`, the exclusion mask is the
    robot's DILATED SILHOUETTE -- 12 px around the body and 24 px around the
    end effector, which is why this takes an angular halo rather than a metric
    radius -- gated in depth by ``depth_gate_bias_m + depth_gate_tol_m``. A
    pixel is dropped when it falls inside that halo AND sits within the
    tolerance of the robot's own modelled range. Depth ORDER is irrelevant: the
    config says so in as many words, "a hand a metre in front of the arm is as
    invisible as one touching it", and the depth gate is what bounds it.

    Measured on `pentagon_sweep` (the OPEN_ISSUES S5 cell), of 7 disappearances
    of a track that was within 25 cm, this predicate explains 2 and
    :func:`in_self_shadow` explains 0 -- both of the two sitting inside the EE
    halo at a range difference of ~10 cm. That is the whole reason this
    function exists: requiring true occlusion asks for the one thing the mask
    does not need, so the memory never armed on the failure it was built for.

    ``points`` are (position, is_ee) pairs; the halo is doubled for the end
    effector exactly as ``ee_mask_dilate_px`` doubles it in the image.
    """
    cam = np.asarray(cam, dtype=np.float64)
    p = np.asarray(p, dtype=np.float64)
    d = p - cam
    L = float(np.linalg.norm(d))
    if L <= 1e-9:
        return False
    u = d / L
    for q, is_ee in points:
        q = np.asarray(q, dtype=np.float64)
        r = q - cam
        Lq = float(np.linalg.norm(r))
        if Lq <= 1e-9:
            continue
        if abs(L - Lq) > float(depth_tol):      # the depth gate keeps it
            continue
        cos = float(np.clip((r / Lq) @ u, -1.0, 1.0))
        if math.acos(cos) <= float(halo_rad) * (2.0 if is_ee else 1.0):
            return True
    return False


def in_self_shadow(cam: np.ndarray, p: np.ndarray, polyline, radius: float) -> bool:
    """Is ``p`` hidden from ``cam`` by the robot's own body?

    The body is the polyline through the robot's control points -- the same
    points the barrier is built on -- thickened by ``radius``. ``p`` is in the
    shadow when the ray from the camera to ``p`` passes within ``radius`` of a
    polyline vertex that lies BETWEEN the camera and ``p``; a part of the arm
    behind the obstacle hides nothing.

    This is the mechanism that makes the obstacle memory specific to a
    manipulator: the thing that most often hides the obstacle is the robot
    itself, and the self-mask then deletes those pixels from the depth image,
    so the barrier goes quiet exactly when the obstacle is nearest.
    """
    cam = np.asarray(cam, dtype=np.float64)
    p = np.asarray(p, dtype=np.float64)
    d = p - cam
    L = float(np.linalg.norm(d))
    if L <= 1e-9:
        return False
    u = d / L
    for q in polyline:
        q = np.asarray(q, dtype=np.float64)
        s = float((q - cam) @ u)
        if s <= 0.0 or s >= L:            # behind the camera, or past p
            continue
        if float(np.linalg.norm((cam + s * u) - q)) <= float(radius):
            return True
    return False


def memory_surface_gap(cp_now: np.ndarray, p_last: np.ndarray, v_last: np.ndarray,
                       *, offset: float, age: float, inflate_mps: float) -> tuple:
    """``(gap, n_hat, d_centre)`` of a remembered obstacle, propagated to now.

    The remembered point is carried forward at its last measured velocity and
    the remembered SURFACE is then eroded by ``inflate_mps * age``, a bound on
    how wrong that propagation may be. The erosion is what makes a longer hold
    strictly more conservative rather than a stale certainty: the row tightens
    as the memory ages and nothing about it ever relaxes.

    ``offset`` is the capsule radius plus the mask-dilation margin that
    perception had already subtracted when the track was last seen
    (``d_centre - LinkDistance.distance``), carried so a memory row speaks the
    same units as the live row it replaces and cannot double-count it.
    """
    cp_now = np.asarray(cp_now, dtype=np.float64)
    p_prop = np.asarray(p_last, dtype=np.float64) + np.asarray(
        v_last, dtype=np.float64) * float(age)
    delta = cp_now - p_prop
    d_ctr = float(np.linalg.norm(delta))
    if d_ctr <= 1e-9:
        return 0.0, np.array([1.0, 0.0, 0.0]), 0.0
    n_hat = delta / d_ctr
    gap = d_ctr - float(offset) - float(inflate_mps) * float(age)
    return float(gap), n_hat, d_ctr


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
    # ── Obstacle track (LinkDistance.track_id / frames_seen / … ) ───────────
    # All four DEFAULT to the "no track" state, which is what a publisher that
    # knows nothing about tracking emits and what every pre-tracker bag
    # deserialises to. With the defaults every consumer below contributes
    # exactly zero, so a missing tracker degrades to the residual estimator
    # rather than to a wrong number.
    v_vec: Optional[np.ndarray] = None   # (3,) obstacle velocity, BASE frame
    frames_seen: int = 0                 # perception UPDATES behind v_vec
    vel_cov: Optional[np.ndarray] = None  # (3, 3) cov of v_vec, BASE frame
    track_id: int = 0                    # 0 = no track (diagnostic only)
    # ── Latency compensation (enable_latency_compensation) ──────────────────
    a_vec: Optional[np.ndarray] = None   # (3,) obstacle acceleration, BASE
    pos_cov: Optional[np.ndarray] = None  # (3, 3) P_pp of the track position
    pv_cov: Optional[np.ndarray] = None   # (3, 3) P_pv cross block
    # ── Control-point identity ──────────────────────────────────────────────
    # 'link#k' with k POSITIONAL over every entry of the MultiLinkDistance,
    # valid or not — the label cbf_safety_filter._on_distances builds and the
    # same one perception_msgs uses for skip_keys. This is the key of every
    # per-control-point filter in ConstraintBuilder, so it must not depend on
    # which rows survived a filter: see the comment at the build site.
    #
    # '' means "no label supplied" and falls back to counting kept rows, which
    # is the pre-fix behaviour and what the replay harness and the unit tests
    # construct. Identical to the fixed path whenever nothing is dropped.
    cp_label: str = ''
    # ── Sensor range uncertainty (enable_sensor_range_uncertainty) ──────────
    # RAW range from the camera to this obstacle point, camera frame [m] — see
    # LinkDistance.range_m. Independent of the track fields above: this is a
    # property of the CURRENT frame's pixel, not of accumulated evidence, so
    # unlike v_vec/vel_cov it is never gated on frames_seen. None (the "no
    # measurement" default, same convention as v_vec) contributes exactly
    # zero.
    range_m: Optional[float] = None


class ObstacleSnap(NamedTuple):
    items: tuple        # tuple[_Obstacle, ...]
    stamp: float        # RECEIPT time [s] (node clock). Every staleness check
                        # uses this and only this — distance_timeout is tuned
                        # against transport age and its semantics are unchanged.
    t_cap: float        # CAPTURE time [s]: MultiLinkDistance.header.stamp, i.e.
                        # the depth frame this measurement came from. Used ONLY
                        # to differentiate d in _obstacle_speed. Receipt time
                        # carries transport + executor-scheduling jitter, and
                        # dividing Δd by a jittered Δt puts that jitter straight
                        # into v_obs — which now drives the k1 anticipation
                        # term, the retreat cap AND (with the Phase-1 flag on)
                        # a term that SQUARES it. Falls back to `stamp` when the
                        # header stamp is missing or implausible.
    shadows: tuple = ()
                        # tuple[Shadow, ...] — this frame's SSB measurements
                        # (LinkDistance.shadow_*). Default empty, which is what
                        # a publisher without the fields produces and what the
                        # flag-off path keeps, so the SSB family contributes no
                        # row unless something was actually shadowed.


class ConstraintSnap(NamedTuple):
    A:         np.ndarray  # (n_c, NV)     aᵢ = n̂ᵢᵀ Jᵢ rows
    h_bar:     np.ndarray  # (n_c,)        barrier values h̄ᵢ
    jdot_qdot: np.ndarray  # (n_c,)        ċᵢ = n̂ᵢᵀ(J̇ᵢ q̇) at the snapshot q̇
    G:         np.ndarray  # (n_c, NV+1)   prebuilt [−A | −1] for the QP
    t_dist:    float       # stamp of the distance data the geometry is based on
    links:     tuple       # (n_c,) link names, DIAGNOSTIC only — not used by QP
    d_obs_min: float       # [m] closest OBSTACLE surface gap this snapshot, or
                           # +inf when no obstacle row was built. NOT min(h_bar):
                           # h_bar also holds joint-limit rows (radians) and
                           # self-collision rows, so its argmin is meaningless as
                           # a distance. Published on cbf_status for the
                           # commander's phase governor.
    group:     np.ndarray  # (n_c,) constraint family per row → its slack column
    d_sc_min:  float       # [m] closest self-collision capsule gap, or +inf
    v_obs:     np.ndarray  # (n_c,) obstacle closing speed along n̂ [m/s], >= 0.
                           # Zero for self-collision and joint-limit rows: both
                           # sides of those are the robot's own, already in q̇.
                           # EXCEPTION, enable_vobs_in_hdot: on an obstacle row
                           # with a confirmed track this is the SIGNED n̂ᵀv_track
                           # (clamped to ±vobs_hdot_max), so a receding obstacle
                           # makes it negative and relaxes k1·ḣ.
    b_ff:      np.ndarray  # (n_c,) additive RHS feedforward, or None when
                           # enable_velocity_feedforward is off. None (not a
                           # zeros array) so the QP tick can skip the add
                           # entirely and stay bit-identical to the pre-Phase-1
                           # expression. Non-zero only on OBSTACLE rows, and
                           # already signed to TIGHTEN (≤ 0).
    cap_v:     np.ndarray  # (n_cap,) [m/s] the rate each RATE-CAP row allows.
                           # Two families share this block: retreat caps (a
                           # separation rate along n̂) and task-space speed caps
                           # (a point's own speed along its direction of
                           # travel). Both are stored with a negated row, so the
                           # generic G = [−A | −e] turns them into UPPER bounds,
                           # and both take their RHS from retreat_cap_rhs.
    n_cap:     int         # how many rate-cap rows. Always the LAST n_cap rows,
                           # so the QP tick addresses them with a SLICE (a view)
                           # rather than a boolean mask (a copy) — the only
                           # reason their position in the snapshot is pinned.
                           # 0 disables the whole branch.
    n_rtr:     int         # of those, how many are RETREAT caps. They come
                           # first in the block, so retreat is [-n_cap:][:n_rtr]
                           # and task-space speed is [-n_cap:][n_rtr:]. Keeps
                           # the two diagnostics apart without a per-tick mask.
    esc_bias:  Optional[np.ndarray] = None
                           # (NV,) [rad/s²] lateral-evasion bias to ADD to
                           # q̈_nom, or None when the flag is off or nothing is
                           # engaged. NOT a row and NOT a constraint: it moves
                           # the QP's objective, so it cannot loosen a barrier
                           # or make the problem infeasible — the worst case for
                           # a wrong escape direction is a worse tracking error.
                           # Computed at the 50 Hz rebuild, where the obstacle
                           # velocity and the Jacobians already are; the 100 Hz
                           # tick only adds it. See utils.cbf_evasion.
    esc_w_max: float = 0.0
                           # largest per-row evasion urgency in [0, 1] this
                           # snapshot. DIAGNOSTIC: it is the honest answer to
                           # "can the robot still brake out of this?", and 1.0
                           # means demonstrably not.
    outrun_bias: Optional[np.ndarray] = None
                           # (NV,) [rad/s²] Phase-2 escape bias to ADD to
                           # q̈_nom, or None when enable_outrun_evasion is off,
                           # nothing is closing, or every closing obstacle can
                           # still be outrun. Like esc_bias it moves the
                           # OBJECTIVE only. See utils.evasion_direction.
    livelock_dir: Optional[np.ndarray] = None
                           # (NV,) UNIT joint-space direction for the livelock
                           # escape (Phase 3c): the most achievable direction
                           # tangential to the closest obstacle row, projected
                           # onto that row's nullspace, or None when the flag
                           # is off or there is no obstacle row. The NODE owns
                           # the detector and the magnitude; this is only
                           # "which way is sideways here".
    k0_row: Optional[np.ndarray] = None
                           # (n_c,) per-row HOCBF position gain from the zone
                           # ladder, or None when enable_zone_ladder is off.
                           # None is load-bearing: build_row_rhs then evaluates
                           # the SCALAR expression it always did, which is what
                           # the flags-off regression asserts is bit-identical.
                           # Non-obstacle rows carry k0_cbf verbatim.
    k1_row: Optional[np.ndarray] = None
                           # (n_c,) ditto for the velocity gain. This is the
                           # one that matters for smoothness: k1 multiplies a
                           # DERIVATIVE of a measured signal, and against the
                           # arm's own velocity it crosses unity gain at
                           # omega = k1, i.e. 1.67 Hz at the shipped 10.5 —
                           # which is where the hardware log rings (1.9 Hz).
                           # The notice rung drops that crossover to 1.11 Hz.
    zone_row: Optional[np.ndarray] = None
                           # (n_c,) int index into cbf_zones.ZONE_NAMES, the
                           # nearest rung for each row. DIAGNOSTIC ONLY — every
                           # actual decision uses the blended weights, never
                           # this argmax. Printed by CBFDIAG so a log line says
                           # which rung the arm believes it is on.
    h_pen_row: Optional[np.ndarray] = None
                           # (n_c,) [m] FLOOR on h̄ inside the k0 term of the
                           # obstacle rows (−inf elsewhere), or None when
                           # retreat_excess_speed_max is 0. The row's rest
                           # speed is v_obs + (k0/k1)·|h̄|; flooring |h̄| at
                           # dv·k1/k0 bounds the part that does NOT come from
                           # the obstacle's own speed to dv. See build_row_rhs.
    kappa: Optional[np.ndarray] = None
                           # (n_c,) [m/s²] the CURVATURE term of ḧ,
                           # κᵢ = ṅ̂ᵢᵀv_rel,ᵢ = ‖(I−n̂n̂ᵀ)v_rel‖²/ρ_c ≥ 0, or
                           # None when enable_curvature_term is off. None (not
                           # a zeros array) so the QP tick skips the add and
                           # stays bit-identical to the pre-curvature build.
                           # Enters the RHS exactly like jdot_qdot — same sign,
                           # same place — because ḧ = aᵀq̈ + n̂ᵀJ̇ₚq̇ + κ, and the
                           # HOCBF row is aᵀq̈ ≥ −k₁ḣ − k₀h̄ − ċ − κ.
                           # Nonzero only on OBSTACLE rows of a CONFIRMED,
                           # moving track: κ RELAXES the row, so claiming it
                           # without evidence of the obstacle's velocity — or
                           # on a surface whose true ρ_c is larger than
                           # assumed — would be unsafe. Zero on
                           # self-collision, joint-limit and rate-cap rows.
    around_geom: Optional[tuple] = None
                           # (h̄, Jp (3,nv), n̂ (3,), label) of the CLOSEST
                           # obstacle row, or None when enable_go_around is off
                           # or no obstacle row was built. Consumed by the QP
                           # tick's go-around bias (utils.go_around); the
                           # geometry is frozen at this rebuild like every row.
    tppc_geom: Optional[tuple] = None
                           # R6 (opt-in): (h̄, Jp, n̂, label, p_cp, o, v_o, offset)
                           # of the CLOSEST obstacle row, or None when
                           # tppc_enabled is off. offset = d_ctr − d. Consumed
                           # only by utils.tppc (QP target, never a row).
    tppc_jd: Optional[np.ndarray] = None
                           # R6 v1 (opt-in): J̇ₚq̇ (3,) of the same CLOSEST row as
                           # tppc_geom (None when tppc_enabled is off). Used only
                           # by the v1 circulation row's drift term.
    # ── provenance: how old this snapshot is, and what it cost ──────────────
    # Published on /cbf_status so the age of the geometry a command came from is
    # readable off a bag. `t_dist` above is the RECEIPT time of that frame;
    # these three are the capture time, the build time and the build cost, which
    # is what a staleness argument actually needs (OPEN_ISSUES F5). NaN means
    # the snapshot was built by something that does not fill them (a test
    # harness), never a measured zero.
    capture_stamp: float = float('nan')
                           # [s] ObstacleSnap.t_cap of the depth frame this
                           # geometry was computed from — NOT the newest frame
                           # the node holds.
    built_stamp:   float = float('nan')
                           # [s] node clock when this snapshot was built.
    build_wall_ms: float = float('nan')
                           # [ms] wall time ConstraintBuilder.build took.
    # ── Self-Shadow Barrier (ssb_rows_enabled) ──────────────────────────────
    d_ssb_min: float = float('inf')
                           # [m] closest SHADOW surface gap this snapshot, or
                           # +inf when no SSB row was built. Kept SEPARATE from
                           # d_obs_min on purpose: d_obs_min is published on
                           # /cbf_status and read by the commander's phase
                           # governor, and feeding it a lower-trust number
                           # would change the commander's behaviour through a
                           # channel that has nothing to do with the barrier.
    n_ssb: int = 0         # how many SSB rows this snapshot carries.
    # Stage 5 extension (opt-in consumers only; diagnostics otherwise):
    # the capsule-pair index of each G_SC row, in row order (None = no sc
    # builder), and the receipt stamp of the joint state the rows were built at.
    sc_pairs: Optional[tuple] = None
    state_stamp: float = float('nan')
                           # DIAGNOSTIC: the row count is the honest measure of
                           # how much conservatism the mechanism is adding.



def build_optional_row_builders(P, kin, log):
    """Construct the self-collision and singularity row builders, or neither.

    Both are OPTIONAL by design and both fail soft: the obstacle rows and the
    hard state box are the primary protection, so a URDF that will not build or
    a frame that does not resolve must degrade to "that family is off" and log
    it — never take the safety filter down at boot, where it would leave the
    arm with no filter at all.

    Returns the keyword arguments :class:`ConstraintBuilder` expects, so the
    caller writes ``ConstraintBuilder(..., **build_optional_row_builders(...))``
    and never sees the six pieces of self-collision plumbing (the capsule model
    carries the hand and fingers, so its q/v vectors are longer than the arm's
    and need an index map built once).

    Pinocchio and ``utils.kinematics`` are imported HERE, not at module scope:
    ``kinematics`` pulls in rclpy, and everything else in this module is pure
    numpy and must stay importable — and testable — with no ROS installed.
    """
    import pinocchio as pin

    from franka_experiments.utils.cbf_singularity import SingularityRowBuilder
    from franka_experiments.utils.kinematics import (
        CBFKinematics, build_urdf_with_sc)

    sc_rows = sc_kin = sc_qi = sc_vi = sc_q = sc_v = sing_rows = None
    ssb_rows = None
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
                gap_vel_alpha=P.self_collision_gap_vel_alpha,
                cdot_mode=str(getattr(P, 'self_collision_cdot', 'coded')),
                pieces=str(getattr(P, 'self_collision_pieces', 'off')))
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

    # ── Self-Shadow Barrier rows ─────────────────────────────────────────
    # Needs no model and no URDF of its own: the rows are built on the SAME
    # control points and the SAME Jacobians the obstacle rows use, so this is
    # only a policy object. It still fails soft, for the same reason as the two
    # above: the obstacle rows and the hard box are the primary protection.
    if bool(getattr(P, 'ssb_rows_enabled', False)):
        try:
            ssb_rows = ShadowRowBuilder(
                d_safe=float(getattr(P, 'ssb_d_safe', 0.05)),
                horizon=float(getattr(P, 'ssb_row_horizon', 0.20)),
                max_rows=int(getattr(P, 'ssb_max_rows', 4)),
                release=float(getattr(P, 'ssb_row_release', 1.0)),
                hold_s=float(getattr(P, 'ssb_hold_s', 0.10)),
                inflate_mps=float(getattr(P, 'ssb_inflate_speed_mps', 0.0)),
                min_leverage=float(P.cbf_min_leverage),
                with_kappa=False)
            log.info(f'self-shadow rows: {ssb_rows.describe()}')
        except Exception as exc:
            ssb_rows = None
            log.error(f'self-shadow rows DISABLED — setup failed: {exc}')
    else:
        log.info('self-shadow rows OFF (cbf.ssb_rows_enabled)')

    return dict(sc_rows=sc_rows, sc_kin=sc_kin, sc_qi=sc_qi, sc_vi=sc_vi,
                sc_q=sc_q, sc_v=sc_v, sing_rows=sing_rows, ssb_rows=ssb_rows)


class ConstraintBuilder:
    """Assembles every CBF row into one immutable :class:`ConstraintSnap`.

    Owns the state that must survive between rebuilds: the asymmetric barrier
    smoothing (``_h_smooth``), the per-track obstacle closing-speed filter
    (``_obs_vel``) and its frame counters, the "this joint-limit row has been
    binding forever" counter, and the resolved Pinocchio frame ids.

    Everything else comes from ``P`` (the parameter namespace) or per call, so
    the same builder can be driven by a replay harness with no ROS at all.

    ``diag_*`` attributes are read by the node's CBFDIAG line and by nothing
    else; they are attributes rather than return values because several are
    maxima accumulated across the per-row loop.
    """

    def __init__(self, P, kin, *, q_min, q_max, acc_lb, acc_ub,
                 sc_rows=None, sc_kin=None, sc_qi=None, sc_vi=None,
                 sc_q=None, sc_v=None, sing_rows=None, ssb_rows=None,
                 logger=None,
                 qdot_max=None, brake_acc=None, control_point_jacobian=None):
        self._P, self._kin, self._log = P, kin, logger
        # Optional for generic rigid-point callers and analytic test harnesses.
        # The torque node supplies the perception geometry's exact derivatives.
        self._control_point_jacobian = control_point_jacobian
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
        # compute_opts (2026-12-01, utils/compute_opts.py): o5 rebuild hot spots, o6 frame cache.
        from franka_experiments.utils.compute_opts import parse_compute_opts
        self._copts = parse_compute_opts(getattr(P, 'compute_opts', ''))
        if 'o6' in self._copts:
            for _k in (kin, sc_kin):
                if _k is not None and hasattr(_k, 'frame_cache'):
                    _k.frame_cache = True
        self._sc_qi, self._sc_vi = sc_qi, sc_vi
        self._sc_q, self._sc_v = sc_q, sc_v
        self._sing_rows = sing_rows
        # Self-Shadow Barrier policy object; None = the family is off. It needs
        # no model of its own: its rows are built on the same control points
        # and the same Jacobians the obstacle rows use.
        self._ssb_rows = ssb_rows
        self._h_smooth, self._obs_vel, self._obs_frames = {}, {}, {}
        # Per-label median window for the CONSUMED closing speed, same
        # bounded key set (one per control point).
        self._obs_vmed: dict = {}

        # ── Rate-independent conditioning of v_obs ───────────────────────────
        # Every device that conditions this estimate — the differencing
        # interval, the EMA, the median window, the rotation hold, the
        # evidence gates — was tuned against a 30 Hz perception stream, and
        # three of the five were expressed as FRAME COUNTS. The stream is a
        # parameter (`camera_depth_profile`, 848x480x90 since 2026-09-21), and
        # the constraint builder runs at `cbf_update_rate_hz` (50 Hz): at 30 Hz
        # input it saw the same frame twice out of three rebuilds, at 84 Hz it
        # sees a new one every time. So the windows shrank by up to 1.65x and
        # the differencing noise grew by the same factor — on the one quantity
        # this repo has already watched make the arm oscillate (see
        # `obstacle_velocity_alpha` in fr3_control.yaml and the measured square
        # wave in `_residual_velocity`).
        #
        # Everything here is therefore a DURATION, and the frame counts the
        # gates still need are derived from the rate the stream is MEASURED at
        # (set_input_rate, called by the node). The frame-counted parameters
        # remain as fallbacks so an unmigrated config behaves exactly as before.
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
        # WHICH OBSTACLE each control point was looking at last frame:
        # (track_id, closest_point_human, capture stamp). One entry per label,
        # so the key set stays bounded exactly like every dict above — the
        # identity is stored as a VALUE and never enters the key, because
        # track ids are never reused and keying on them would leak.
        self._obs_ident: dict = {}
        # Gap-scheduled aggressiveness, or None when the flag is off — and None
        # is what keeps the QP rows bit-identical, because the node then passes
        # no per-row gain vectors and build_row_rhs falls back to the scalars.
        self._zones = ladder_from_params(P, logger)
        # ── Evidence-conditioned trust (all three default OFF) ──────────
        #: (frames_seen, t_cap) last seen per control-point label, so a track
        #: that stops being UPDATED can be told from one that is still being
        #: measured. frames_seen alone cannot say this: it counts measurements,
        #: so a coasting track simply freezes it.
        self._ev_seen: dict = {}
        #: track_id -> remembered obstacle. See _remember_obstacle.
        self._obs_mem: dict = {}
        #: label -> deque of (t, n_hat) for the fitted normal rotation rate.
        self._curv_nhat_hist: dict = {}
        # R10 (hocbf_geometric_term): per control point, (capture time, perceived n) of the last window.
        self._r10_nhat_hist: dict = {}
        #: Every control-point label that has carried a live obstacle row. The
        #: robot's own body for the self-occlusion test is rebuilt from these
        #: through kinematics, so it is available on a rebuild with no rows.
        self._cp_labels: set = set()
        self.diag_ev_margin = 0.0   # largest evidence tightening this rebuild
        self.diag_ev_class = ''     # ... and the class that produced it
        self.diag_mem_rows = 0      # memory rows emitted this rebuild
        # Why a remembered obstacle did NOT become a row, by reason. Without
        # this, "mem=0/2" is indistinguishable between a healthy hold (the
        # track is still being measured) and a mechanism that cannot emit.
        self.diag_mem_skip = dict(live=0, expired=0, gate=0, no_frame=0,
                                  kin=0, degenerate=0, leverage=0)
        self.diag_mem_held = 0      # obstacles currently remembered
        self.diag_rho_meas = 0.0    # largest MEASURED rho_c used [m]
        self.diag_rho_n = 0         # rows whose rho_c came from the normal
        self.diag_h_hold = self.diag_v_obs = 0.0
        # Control point behind diag_v_obs. That maximum is taken over ALL rows
        # while `vel[obs/rob/rel]` on the same CBFDIAG line belongs to the row
        # holding d_min, so the two disagree whenever a row OTHER than the
        # closest one is the one claiming a closing speed — the multi-obstacle
        # case. Without this the line looks self-contradictory.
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
        # enable_curvature_term: largest κ = ṅ̂ᵀv_rel [m/s²] that went into a
        # row this rebuild, and on how many rows. 0.0/0 with the flag off.
        self.diag_kappa = 0.0
        self.diag_kappa_n = 0
        # R10 (opt-in): largest geometric lower bound kappa [m/s^2] / rows with kappa > 0; most negative
        # obstacle-acceleration bound [m/s^2] / rows carrying it. 0.0/0 with the flags off.
        self.diag_r10_geo = 0.0
        self.diag_r10_geo_n = 0
        self.diag_r10_acc = 0.0
        self.diag_r10_acc_n = 0
        self.diag_r10_on = False
        self.diag_hstand = 0.0      # largest speed-proportional standoff [m]
        # Tangential steering (cbf_qp_assembly.tangential_bias), set by the
        # FILTER after build() because it needs the assembled rows. Declared in
        # __init__ AND reset in build() like every other diag_* field: miss one
        # and logging_utils' getattr(..., 0.0) reports a confident "the
        # steering never fired", which is the one direction a diagnostic must
        # not fail in.
        self.diag_tan      = 0.0   # [rad/s^2] ||bias|| actually added (post-EMA)
        self.diag_tan_raw  = 0.0   # [rad/s^2] ||bias|| this tick, pre-cap
        self.diag_tan_n    = 0     # rows that contributed a nonzero bias
        self.diag_tan_row  = '-'   # label of the largest contributor
        self.diag_tan_mix  = 0.0   # 1 = command's own sideways part, 0 = drift
        self.diag_ga = self.diag_ga_w = self.diag_ga_vt = 0.0  # go-around (node fills)
        self.diag_ga_head = 0
        self.diag_fast = 0          # rows whose track passed the fast-track test
        self.diag_sigma = float('nan')
        self.diag_esc_w = 0.0
        self.diag_outrun_r = 0.0    # largest closing/outrunnable ratio this rebuild
        self.diag_outrun_w = 0.0    # largest lateral blend weight this rebuild
        self.diag_w = self.diag_wq = None
        # Residual frames REJECTED because n̂ rotated too far between them.
        # Cumulative, never reset: the question it answers is "does this guard
        # ever fire on the real robot", and a per-rebuild counter would only
        # ever be read as 0 or 1. See _obstacle_speed.
        self.diag_rot_reject = 0
        # Control points whose closing-speed state was DISCARDED because their
        # nearest obstacle changed identity. Cumulative and never reset, for
        # the same reason as diag_rot_reject, and read the same way: nid= in
        # CBFDIAG climbing while two obstacles are in view is the guard
        # working; nid= pinned at 0 through a two-obstacle run says the
        # identity signal never fired and the threshold is wrong.
        # See _obstacle_identity_changed.
        self.diag_ident_reset = 0
        self.diag_slot_overflow = 0   # obstacle rows sharing the family slack (row_l1)

    # ── Rate-dependent gates ────────────────────────────────────────────────

    def _apply_input_rate(self, hz: float) -> None:
        """Derive the frame-counted evidence gates from a perception rate.

        The gates stay counts of MEASUREMENTS on purpose — a track coasting
        through an occlusion must not accumulate evidence it does not have, and
        `_tracked_velocity` documents that — but how many measurements make up
        the evidence WINDOW the tuning reasoned about depends on the rate. So
        the span is configured and the count is derived.
        """
        span = float(getattr(self._P, 'obstacle_velocity_min_span_s', 0.0))
        ff_span = float(getattr(self._P, 'velocity_feedforward_min_span_s', 0.0))
        if span > 0.0:
            self._min_frames_eff = frames_for(span, hz, minimum=2)
        if ff_span > 0.0:
            self._ff_min_frames_eff = frames_for(ff_span, hz, minimum=2)

    def set_input_rate(self, hz: float) -> bool:
        """Re-derive the gates for a measured perception rate. True if changed.

        Called by the node when its estimate of the distance stream's rate
        moves materially. Nothing here touches state that a row depends on
        mid-solve: the counts are read at the top of the next `build`.
        """
        if not (hz > 0.0):
            return False
        before = (self._min_frames_eff, self._ff_min_frames_eff)
        self._in_hz = float(hz)
        self._apply_input_rate(self._in_hz)
        return (self._min_frames_eff, self._ff_min_frames_eff) != before

    def build(self, js, obs, now):
        if now - obs.stamp > self._P.distance_timeout:
            return None
        _t_build = time.perf_counter()

        # with_jdot=True: also run computeJointJacobiansTimeVariation so that
        # point_jacobian() can return J̇p — needed for the J̇q̇ term of d̈
        # (h̄ has relative degree 2). One extra O(nv) backward pass at 50 Hz.
        self._kin.update(js.q, js.qdot, with_jdot=True)
        rows_a, rows_h, rows_jdq = [], [], []
        # Label per kept row. Perception sends one entry per CONTROL POINT, so
        # several rows share a robot_link_name; the #k suffix is that entry's
        # POSITION in the MultiLinkDistance (Obstacle.cp_label), so a label
        # names the same control point on both sides of the wire and from one
        # frame to the next. Diagnostic in the snapshot — the QP never reads it
        # — but the same string keys every per-control-point filter below, so it
        # is not free to drift.
        rows_link     = []
        rows_group    = []          # constraint family per row (G_OBS/G_SC/G_QLIM)
        rows_vobs     = []          # obstacle closing speed along n̂ [m/s]
        # FALLBACK label counter, used only for obstacles that arrive without a
        # cp_label (the replay harness and the unit tests). See the label block
        # in the loop.
        link_seen: dict = {}
        d_sc_min      = np.inf      # closest self-collision surface gap [m]
        sc_pairs      = None        # pair index per G_SC row (Stage 5 extension)
        d_ssb_min     = np.inf      # closest SELF-SHADOW surface gap [m]
        n_weak        = 0           # obstacles dropped this tick for low leverage
        min_a_dropped = np.inf      # smallest ‖a‖ among the dropped ones (debug)
        d_obs_min     = np.inf      # closest obstacle gap, obstacle rows only
        # Retreat-cap rows are collected here and spliced in as the TRAILING
        # rows of the snapshot (see the block after the self-collision rows), so
        # the mask is a contiguous tail slice instead of a per-append flag on
        # every one of the four row builders.
        cap_a, cap_val, cap_grp, cap_link = [], [], [], []
        # (Jp, clearance, label, v_app) per kept obstacle control point. The
        # task-space speed rows are built from these AFTER the self-collision
        # pass, so they can fold d_sc_min into each point's clearance. v_app is
        # the SAME conditioned, clamped closing speed the obstacle row and the
        # retreat cap consume — carried through rather than recomputed, so the
        # ISO speed cap cannot end up bounding a different obstacle than the
        # barrier it is supposed to back up.
        spd_pts: list[tuple[np.ndarray, float, str, float]] = []
        # Phase-1 RHS feedforward, one entry per OBSTACLE row in append order.
        # Scattered onto the full-length vector via grp == G_OBS at the end, so
        # it survives any future reordering of the row builders.
        obs_bff: list[float] = []
        # Curvature term κ of ḧ, same per-OBSTACLE-row-in-append-order contract
        # as obs_bff and scattered the same way. Always filled (0.0 with the
        # flag off); whether the SNAPSHOT carries it is decided once, by the
        # flag, at the end of build().
        obs_kappa: list[float] = []
        # Zone ladder: the MEASURED surface gap of each obstacle row, same
        # per-OBSTACLE-row-in-append-order contract as obs_bff. The measured
        # gap and not the tightened h̄, because the zone boundaries are a
        # statement about where the obstacle IS — the number the operator reads
        # off the log and off the tape measure. Feeding h̄ would make the rungs
        # move whenever the uncertainty margin or the braking term moved, i.e.
        # the one thing an explicit ladder exists to stop.
        obs_dz: list[float] = []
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
        around_best = None          # (h̄, Jp, n̂, label) of the closest obstacle row
        go_on = bool(getattr(self._P, 'enable_go_around', False))
        tppc_best = None            # R6: (h̄, Jp, n̂, label, p_cp, o, v_o, offset)
        tppc_on = (bool(getattr(self._P, 'tppc_enabled', False))   # geometry only (QP target), never a row
                   or bool(getattr(self._P, 'tppc_study_shadow', False)))  # TPPC on/off campaign, B arm
        tppc_jd = None              # R6 v1: J̇ₚq̇ of the tppc_best row
        gate_on = bool(getattr(self._P, 'margin_gate_on_approach', False))
        gate_v = float(getattr(self._P, 'margin_gate_ref_speed', 0.15))
        self.diag_gate_w = 1.0      # smallest approach weight applied this rebuild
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
        # ── Curvature term of ḧ (enable_curvature_term) ─────────────────────
        # Read once per rebuild, like every other flag: the row loop must not
        # pay a getattr per obstacle. `curv_r_obs` is an UPPER bound on the
        # obstacle's radius of curvature and `curv_kap_max` the clamp on κ —
        # both are safety-directed, see the per-row block below.
        curv_on = bool(getattr(self._P, 'enable_curvature_term', False))
        curv_r_obs = float(getattr(self._P, 'curvature_obstacle_radius', 0.30))
        curv_kap_max = float(getattr(self._P, 'curvature_kappa_max', 2.0))
        # ── Evidence-conditioned trust: read once per rebuild ───────────────
        ev_on = bool(getattr(self._P, 'enable_evidence_margin', False))
        ev_margins = {
            EV_FRESH: float(getattr(self._P, 'evidence_margin_fresh_m', 0.0)),
            EV_YOUNG: float(getattr(self._P, 'evidence_margin_young_m', 0.0)),
            EV_COASTING: float(getattr(self._P, 'evidence_margin_coasting_m', 0.0)),
            EV_UNTRACKED: float(getattr(self._P, 'evidence_margin_untracked_m', 0.0)),
        }
        ev_grace = float(getattr(self._P, 'evidence_coast_grace_s', 0.07))
        mem_on = bool(getattr(self._P, 'enable_obstacle_memory', False))
        # R8 (opt-in): one memory row per control point that saw the track (F-8-169) and the two
        # missing terms of the memory row's own ḣ (F-8-166). Off = the shipped single-row memory.
        mem_all = mem_on and bool(getattr(self._P, 'memory_all_control_points', False))
        mem_hdot = mem_on and bool(getattr(self._P, 'memory_hdot_terms', False))
        mem_pending: dict = {}      # track id -> {control point: entry} measured in THIS rebuild
        rho_meas_on = bool(getattr(self._P, 'curvature_radius_from_normal', False))
        rho_win = float(getattr(self._P, 'curvature_normal_window_s', 0.20))
        rho_floor = float(getattr(self._P, 'curvature_normal_rate_floor', 0.30))
        self.diag_ev_margin = 0.0
        self.diag_ev_class = ''
        self.diag_mem_rows = 0
        for _k in self.diag_mem_skip:
            self.diag_mem_skip[_k] = 0
        self.diag_rho_meas = 0.0
        self.diag_rho_n = 0
        #: Control points seen live this rebuild, by track id: a remembered
        #: obstacle that is visible again is released rather than doubled.
        live_tracks: set = set()
        self.diag_kappa = 0.0      # largest κ put into a row this rebuild
        # R10 (opt-in, default off): lower bounds of the omitted h_ddot terms, read once per rebuild.
        r10_geo = getattr(self._P, 'hocbf_geometric_term', 'off') == 'measured'
        r10_acc_mode = getattr(self._P, 'hocbf_obstacle_accel', 'off')
        r10_acc = r10_acc_mode in ('bound', 'estimate')
        r10_on = r10_geo or r10_acc
        self.diag_r10_on = r10_on
        r10_win = float(getattr(self._P, 'hocbf_geometric_window_s', 0.30))
        r10_amax = float(getattr(self._P, 'hocbf_obstacle_accel_max', 0.0))
        r10_asig = float(getattr(self._P, 'hocbf_obstacle_accel_sigma', 0.0))
        self.diag_r10_geo = 0.0
        self.diag_r10_geo_n = 0
        self.diag_r10_acc = 0.0
        self.diag_r10_acc_n = 0
        self.diag_kappa_n = 0      # how many rows carried a nonzero κ
        self.diag_hstand = 0.0
        # Tangential steering (cbf_qp_assembly.tangential_bias), set by the
        # FILTER after build() because it needs the assembled rows. Declared in
        # __init__ AND reset in build() like every other diag_* field: miss one
        # and logging_utils' getattr(..., 0.0) reports a confident "the
        # steering never fired", which is the one direction a diagnostic must
        # not fail in.
        self.diag_tan      = 0.0   # [rad/s^2] ||bias|| actually added (post-EMA)
        self.diag_tan_raw  = 0.0   # [rad/s^2] ||bias|| this tick, pre-cap
        self.diag_tan_n    = 0     # rows that contributed a nonzero bias
        self.diag_tan_row  = '-'   # label of the largest contributor
        self.diag_tan_mix  = 0.0   # 1 = command's own sideways part, 0 = drift
        self.diag_ga = self.diag_ga_w = self.diag_ga_vt = 0.0  # go-around (node fills)
        self.diag_ga_head = 0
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

        for ob in obs.items:
            # obstacle_horizon is a COMPUTATIONAL cutoff, NOT a safety gate: the
            # linear HOCBF row self-deactivates at large d (its lower bound
            # −k0·h̄ becomes very negative), and the k1·ḣ̄ + jdq terms let a fast
            # approach engage the row gradually from afar — so activation is now
            # continuous. We skip only obstacles so far that engaging them would
            # need a physically unrealistic approach speed (at 1.2 m with the
            # current k0/k1 that is ≈ −2.4 m/s, beyond human motion), purely to
            # bound/stabilize n_c and avoid OSQP setup() churn. Replaces the old
            # d_safe+cbf_activation_margin step gate.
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

            # Configured samples are origin interpolations (except the rigid
            # fingertip). End-link labels are identities, not attachments.
            # Unlabelled generic obstacles retain the rigid-point interface.
            if self._control_point_jacobian is not None and ob.cp_label:
                Jp, Jpd = self._control_point_jacobian(ob.cp_label)
            else:
                Jp, Jpd = self._kin.point_jacobian(fid, ob.pr)
            a      = (n_w @ Jp).astype(np.float64)      # (NV,)  aᵢ = n̂ᵀ Jp
            a_norm = float(np.linalg.norm(a))
            # Drop constraints with too little leverage on q̈ along THIS
            # obstacle's normal. Replaces the old cond(Jp)>1e5 test: cond(Jp)
            # measured the conditioning of the whole 3×7 map, not the leverage
            # of the specific row aᵢ the QP actually uses — a high cond only
            # weakens ‖aᵢ‖ when n̂ aligns with the ill-conditioned singular
            # direction, so it dropped direction-OK constraints and was an
            # indirect proxy for the weak case (see CBF review notes).
            if a_norm < self._P.cbf_min_leverage:
                n_weak       += 1
                min_a_dropped = min(min_a_dropped, a_norm)
                continue

            # Barrier argument is the SURFACE gap published by perception
            # (ob.d = LinkDistance.distance), not ‖pr − ph‖.  pr is the control
            # point on the segment AXIS, so ‖pr − ph‖ omits both the capsule
            # radius (0.05 m) and the pixel-dilation margin DistanceEngine
            # already subtracted (0.014 m at Z = 0.5 m, ~0.11 m at Z = 2 m).
            # Using it made the filter believe it was 6–16 cm farther from the
            # obstacle than perception reported — an optimistic bias in exactly
            # the unsafe direction, and a direct cause of contact while the CBF
            # still read a positive h̄.  ob.d is finite by construction: the
            # publisher sets valid=False otherwise and _on_distances drops it.
            #
            # a and jdq are UNCHANGED and remain exact: d_surface = d_ctr − r −
            # margin with r constant, so ḋ_surface = ḋ_ctr = n̂ᵀJp q̇.  Only the
            # zeroth-order term of the HOCBF moves.
            # Asymmetric smoothing of the barrier — obstacle rows ONLY.
            #
            # Obstacle h comes from the camera at ~30 Hz while the QP runs at
            # 100 Hz, so it sits frozen for a tick or two and then jumps:
            # measured, d_min repeated its exact value on 7 of 26 consecutive
            # diagnostic lines and then moved 24 mm, which k0 = 25 turns into a
            # 0.60 rad/s² step in the constraint — 31% of h_qp's whole range in
            # one tick. That staircase is the jerk felt on approach.
            #
            # Self-collision and joint-limit rows are NOT smoothed and do not
            # need to be: their h is built from joint states, which arrive far
            # faster than the QP and never staircase.
            #
            # Asymmetric, in the same spirit as distance_engine's own LPF one
            # layer upstream: a CLOSER measurement is taken instantly (no lag
            # where it would cost safety), while RECOVERY is rate-limited. So
            # h_eff <= the raw measurement at every instant — strictly more
            # conservative than the unsmoothed value, never less.
            #
            # EMA rather than a rate limit: a rate limit leaves a corner at both
            # ends of the ramp, and sizing it is awkward — 0.5 m/s allows 10 mm
            # per rebuild, larger than the 9 mm rises actually seen, so it never
            # engaged at all. The EMA has no corner and its effect scales with
            # the step. Same shape distance_engine already uses on its own
            # moving-away branch.
            #
            # An earlier attempt extrapolated h forward with ḣ = aᵀq̇ instead.
            # That assumes a static obstacle, so when the human is the one
            # moving the prediction is wrong and the correction at the next
            # frame is BIGGER than the step it was meant to remove — on the
            # logged sequence 0.124 -> 0.112 -> 0.121 it made the worst step
            # grow from 12 mm to 13 mm. Rate-limiting cannot do that.
            h_raw  = ob.d - self._P.d_safe
            # Stable positional label from the wire (see Obstacle.cp_label).
            # The fallback counter is advanced HERE rather than after the
            # finiteness guard below, so that even the no-label path indexes
            # rows that reached this point instead of rows that survived every
            # later filter.
            if ob.cp_label:
                lbl = ob.cp_label
            else:
                k_fb = link_seen.get(ob.link, 0)
                link_seen[ob.link] = k_fb + 1
                lbl = f'{ob.link}#{k_fb}'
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
            if self._obstacle_identity_changed(lbl, ob, obs.t_cap):
                self.diag_ident_reset += 1
                self._obs_vel.pop(lbl, None)
                self._obs_frames.pop(lbl, None)
                self._obs_nhat.pop(lbl, None)
                self._obs_rothold.pop(lbl, None)
                self._obs_vmed.pop(lbl, None)
                self._unc_ema.pop(lbl, None)
                self._r10_nhat_hist.pop(lbl, None)

            # Obstacle velocity along n̂ (>0 = closing). CONSERVATIVE CLAMP: only
            # the approaching half is used. A positive v_obs makes ḣ more
            # negative, so the constraint demands MORE retreat — the term can
            # only ever tighten the QP, never loosen it. Trusting the receding
            # half would mean relaxing a barrier on a 30 Hz vision estimate.
            v_o = 0.0
            fast = self._fast_track(ob, n_w)
            if fast:
                self.diag_fast += 1
            if self._P.obstacle_velocity_enabled:
                if self._P.obstacle_velocity_source == 'tracker':
                    # The tracked 3D velocity projected on n̂. The residual's
                    # per-label state (_obs_vel / _obs_frames) is deliberately
                    # NOT advanced here: the two estimators must not share a
                    # filter, or switching source at runtime would hand the new
                    # one the old one's memory.
                    v_o = max(self._obstacle_speed_tracked(
                        ob, n_w, lbl, obs.t_cap), 0.0)
                    n_seen = int(ob.frames_seen)
                    # ── Residual floor ──────────────────────────────────────
                    # The tracked velocity is the velocity of a CLUSTER
                    # CENTROID, and a person is one cluster: on the hand bags a
                    # reaching hand measured 0.22-0.27 m/s on the residual and
                    # 0.003 m/s on the projected track (93-100 % of approaching
                    # samples under half the residual), because the body's
                    # centroid barely moves while the limb closes. And with no
                    # track at all — the scene guard, a young track, a point
                    # outside every cluster — the tracker's answer is exactly
                    # 0, i.e. the static-obstacle assumption, where the residual
                    # would have reported the approach. Both are the measured
                    # reactivity regression.
                    #
                    # So the residual keeps running underneath and the QP gets
                    # the LARGER closing speed. Both estimates are clamped to
                    # the approaching half, so max() can only tighten — the
                    # convention every estimate here is held to — and a track
                    # that is right is never overruled downward. The residual
                    # runs its own per-label state exactly as in 'residual'
                    # mode, so flipping the source or the flag at runtime hands
                    # nobody a foreign filter's memory.
                    # GATED ON DISTANCE. The floor exists for the close-in
                    # case, where a limb's motion is invisible to a track that
                    # follows the body's centroid; far away only the tracker's
                    # opinion should reach the QP, and letting the residual
                    # in out there is exposure bought for nothing.
                    #
                    # NOT otherwise filtered, and that is a measured decision
                    # rather than an omission: on genuinely static obstacle
                    # frames of rosbag/{arm_complex,arm_repeated} the shipped
                    # EMA residual has a p99 of 0.017-0.029 m/s and never
                    # exceeds 0.15 m/s, so it is not what makes the arm rough.
                    # A 0.2 s windowed baseline and a 5-tap median were both
                    # tried on the same data: neither improved on the EMA, and
                    # the window was worse (p99 0.031-0.035). The noise on
                    # this path is the TRACKER's, and it is fixed where it is
                    # made — see KalmanTrack's robust update.
                    gap_gate = self._P.obstacle_velocity_residual_floor_gap
                    if (self._P.obstacle_velocity_residual_floor
                            and (gap_gate <= 0.0 or h < gap_gate)):
                        v_res = max(self._obstacle_speed(
                            lbl, ob.d, obs.t_cap, float(a @ js.qdot), n_w), 0.0)
                        if v_res > v_o:
                            v_o = v_res
                        # The frame gates read "enough evidence behind this
                        # estimate"; whichever estimator has more counts.
                        n_seen = max(n_seen, self._obs_frames.get(lbl, 0))
                else:
                    v_o = max(self._obstacle_speed(
                        lbl, ob.d, obs.t_cap, float(a @ js.qdot), n_w), 0.0)
                    n_seen = self._obs_frames.get(lbl, 0)
                if v_o > self.diag_v_obs:
                    self.diag_v_obs = v_o
                    self.diag_v_obs_link = lbl
            else:
                n_seen = self._obs_frames.get(lbl, 0)
            # ── MEDIAN over the last few perception frames ──────────────
            # On the FINAL estimate, whichever of the two produced it: on
            # hardware both are noisy and the QP only ever sees the max — and
            # the row is binding on literally every tick (measured correlation
            # 0.9999 between the commanded radial acceleration and −h_qp), so
            # whatever moves this comes straight out of the joints.
            #
            # Chosen by measuring the alternatives on the v_obs series of a
            # hardware log with a STATIC obstacle and the arm moving, against
            # what each costs on a real approach:
            #
            #   filter        step into h_qp (p95)   level p90   lag
            #   none                 2.26 rad/s²       0.177     —
            #   median 3             1.06              0.144     1 frame
            #   MEDIAN 5             0.60              0.078     2 frames
            #   EMA 0.6              0.71              0.121     4 frames
            #   rate limit 4 m/s²    2.26              0.177     0-3 frames
            #
            # The rate limit was implemented and removed: the artefact steps
            # are only marginally faster than a limb could physically move, so
            # a physically honest bound never binds — and its lag is worst for
            # the FASTEST approaches, which is backwards. A median's lag is
            # (k−1)/2 frames whatever the speed, and it REJECTS the isolated
            # excursions this noise is made of instead of averaging them in.
            #
            # Keyed on the CAPTURE stamp, so the window is a time window: the
            # builder runs at 50 Hz on a 30 Hz stream and would otherwise
            # count the same frame twice.
            # The window is a DURATION when one is configured. The table above
            # was measured on a 30 Hz stream, where 5 taps spanned 167 ms; five
            # taps of an 84 Hz stream span 100 ms and reject less of exactly
            # the noise that table is about. With `obstacle_velocity_median_s`
            # set, taps are dropped by age and the count follows the rate.
            k_med = int(self._P.obstacle_velocity_median)
            if k_med > 1:
                hist = self._obs_vmed.setdefault(lbl, [])
                if hist and obs.t_cap - hist[-1][0] <= 1e-4:
                    hist[-1] = (obs.t_cap, v_o)
                else:
                    hist.append((obs.t_cap, v_o))
                if self._vmed_window_s > 0.0:
                    t_min = obs.t_cap - self._vmed_window_s
                    while len(hist) > 2 and hist[0][0] < t_min:
                        hist.pop(0)
                    # A constant cap on top, purely so a stalled stream cannot
                    # grow the list without bound. Deliberately NOT derived
                    # from an assumed rate: a cap that assumed 30 Hz would trim
                    # an 84 Hz stream's window back to 5 taps and quietly undo
                    # the duration above. 64 taps is past any window this
                    # parameter admits at any rate the camera can deliver.
                    while len(hist) > _VMED_MAX_TAPS:
                        hist.pop(0)
                else:
                    while len(hist) > k_med:
                        hist.pop(0)
                if 'o5' in self._copts:
                    v_med = _median_exact([x[1] for x in hist])     # compute_opts o5
                else:
                    v_med = float(np.median([x[1] for x in hist]))
                # A fast-trusted track is not the artefact the median exists
                # for (see _fast_track): its rising edge passes at once, the
                # median still governs the decay and every other row.
                v_o = max(v_med, v_o) if fast else v_med

            # ── Tracked obstacle velocity INSIDE ḣ (enable_vobs_in_hdot) ─────
            # ḣ = aᵀq̇ − n̂ᵀv_obs with the track's own 3D velocity, SIGNED: an
            # obstacle moving away relaxes k1·ḣ, which is correct because this
            # is a term on ḣ, not on h. `a` is untouched (v_obs does not depend
            # on q̈), so only the known term of the row changes. Replaces v_o
            # in ḣ for this row — adding both would count the velocity twice.
            # Only |n̂ᵀv| is clamped, so a dirty track cannot blow up the RHS.
            # Same confirmation gate as every other track-derived term. The
            # retreat cap and the evasion keep using v_o.
            v_hdot, vobs_track = v_o, False
            if (vobs_in_hdot and ob.v_vec is not None
                    and (ob.frames_seen >= self._min_frames_eff or fast)):
                vn = float(n_w @ np.asarray(ob.v_vec, dtype=np.float64))
                if np.isfinite(vn):
                    lim = max(vobs_hdot_max, self._fast_max) if fast else vobs_hdot_max
                    v_hdot = float(np.clip(vn, -lim, lim))
                    vobs_track = True
            # NOT appended here. v_obs is indexed BY ROW in the QP
            # (h_qp = k1*(A@qdot - v_obs) + ...), so it has to be appended in
            # lockstep with rows_a, inside the finiteness guard below. Appending
            # it at this point meant that one obstacle dropped by that guard
            # shifted every LATER row's v_obs by one: the moving obstacle's
            # closing speed landed on the static obstacle's row, and on the
            # self-collision rows that expect exactly 0.0. Invisible with a
            # single obstacle row, which is why it survived.

            # ── Phase 1: obstacle-velocity feedforward ──────────────────────
            # (a) tightens the barrier by the obstacle's stopping distance,
            # (b) adds a separately-gained RHS term. Both computed HERE, at the
            # 50 Hz rebuild, so the 100 Hz QP tick pays nothing for them.
            # v_app is the already-clamped, already-EMA'd closing speed — the
            # same signal the k1 term and the retreat cap use, deliberately not
            # a second filter on the same physical quantity.
            #
            # ORDERING IS DELIBERATE: this runs AFTER `self._h_smooth[lbl] = h`
            # above, so the EMA state keeps tracking the MEASURED barrier. Were
            # the braked value stored instead, next frame's smoothing would
            # start from an already-tightened h and the term would compound
            # frame over frame into an unbounded drift.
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

            # ── Phase 3: uncertainty-derived tightening ─────────────────────
            # Placed here for the SAME reason the braking term is: after
            # `self._h_smooth[lbl] = h`, so the recovery EMA keeps tracking the
            # MEASURED barrier. Storing a tightened h would make next frame's
            # smoothing start from an already-tightened value and the term
            # would compound frame over frame into an unbounded drift.
            #
            # Gated on the same frame count as the velocity itself: a track one
            # measurement old has an enormous covariance by construction (it
            # starts at sigma_v0 = 1 m/s), and ungated that would slam the
            # margin to its clamp every single time a new track appears —
            # shrinking the workspace on the arrival of an obstacle rather than
            # on any property of it.
            if (self._P.enable_uncertainty_margin
                    and n_seen >= self._P.obstacle_velocity_min_frames):
                h_unc = uncertainty_margin(
                    n_w, ob.vel_cov, k_sigma=self._P.uncertainty_k_sigma,
                    t_latency=self._P.link_speed_reaction_s,
                    margin_max=self._P.velocity_braking_margin_max)
                # SMOOTHED across rebuilds. This is a margin against what the
                # estimator admits it does not know, not a measurement of the
                # world, and nothing about it is urgent to a tick. Unsmoothed
                # it was: on the hardware log it sat at its floor of 0.032 m
                # and jumped to 0.106 whenever the control point matched a
                # different track, i.e. 1.85 rad/s² of step in h_qp — the
                # second largest source of the jitter, from a term that is
                # supposed to be a slowly-varying standoff.
                a_u = float(self._P.uncertainty_margin_alpha)
                if a_u > 0.0:
                    prev = self._unc_ema.get(lbl, h_unc)
                    h_unc = a_u * prev + (1.0 - a_u) * h_unc
                self._unc_ema[lbl] = h_unc
                # Approach gate (margin_gate_on_approach): the covariance never
                # reaches zero, so ungated this term subtracted ~3.5 cm from a
                # STATIC obstacle permanently (DIAG sim and both IRIM sessions)
                # and the k0 term pushed the arm off it. Weighted by the
                # conditioned closing speed, the same v_o the standoff uses.
                # The EMA above keeps tracking the ungated value, so the margin
                # comes back at full size the moment the obstacle approaches.
                if gate_on:
                    w_g = _approach_weight(v_o, gate_v)
                    self.diag_gate_w = min(self.diag_gate_w, w_g)
                    h_unc *= w_g
                h -= h_unc
                if h_unc > self.diag_hunc:
                    self.diag_hunc = h_unc

            # ── Phase 4: latency compensation ────────────────────────────────
            # After the smoothing store, like the two terms above, so the
            # recovery EMA keeps tracking the MEASURED barrier. Gated on the
            # same frame count as the velocity: a track one update old has a
            # covariance that would slam the margin to its clamp every time
            # an obstacle appears.
            if (self._P.enable_latency_compensation
                    and n_seen >= self._P.obstacle_velocity_min_frames
                    and ob.v_vec is not None):
                h_pred, h_lat_unc = latency_compensation_terms(
                    n_w, ob.v_vec, ob.a_vec, ob.pos_cov, ob.pv_cov, ob.vel_cov,
                    t_blind=self._P.latency_t_blind, k_sigma=self._P.latency_k_sigma,
                    margin_max=self._P.latency_margin_max)
                h_lat = min(h_pred + h_lat_unc, self._P.latency_margin_max)
                if gate_on:     # same approach gate as the uncertainty margin
                    h_lat *= _approach_weight(v_o, gate_v)
                h -= h_lat
                if h_lat > self.diag_hlat:
                    self.diag_hlat = h_lat

            # ── Sensor range uncertainty (enable_sensor_range_uncertainty) ──
            # After the smoothing store, like every term above, so it never
            # compounds. UNLIKE Phase 3/4 this is NOT gated on n_seen /
            # obstacle_velocity_min_frames: it prices the raw depth pixel THIS
            # frame's row was built from, not an accumulated track estimate,
            # so it is exactly as available on a brand-new detection (frame 1)
            # as on a track that has been confirmed for a second. Additive
            # with Phase 3/4 — three independent `h -=` statements, no shared
            # clamp between them; see the composition test.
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

            # ── Speed-proportional standoff (enable_velocity_standoff) ──────
            # d_safe_eff = d_safe + time_s·v_app: the barrier moves out
            # LINEARLY with the closing speed, so a fast obstacle is avoided
            # from further away and a slow one is let closer. v_o is the
            # conditioned approaching half (median, deadband, residual floor),
            # the same number the k1 term and the retreat cap consume. After
            # the smoothing store like the terms above, so it never compounds.
            #
            # Rise instant, decay EMA'd — the asymmetry cbf_h_recovery_alpha
            # uses: tightening answers this frame's measurement, relaxing
            # claims the danger has passed. The decay runs even while the
            # frame gate holds the raw value at 0, so a track that drops out
            # releases the barrier smoothly instead of stepping it by k0·h_std.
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

            # ── N1: evidence-keyed distance margin (enable_evidence_margin) ─
            # One scalar tightening, chosen by what the perception chain has
            # EARNED on this row. The class comes from fields already on the
            # wire plus one thing only a consumer with history can know: has
            # this track stopped being updated? frames_seen counts measurements
            # and therefore freezes while a track coasts, so a frozen count on
            # a still-present track is the signature of the regime where the
            # measured distance optimism has its tail (p90 +6 cm, max +12.8 cm
            # against ground truth) -- and it is invisible to any single frame.
            #
            # Replaces, rather than supplements, the covariance-based margin:
            # that one prices the uncertainty of the obstacle's VELOCITY, which
            # is not the quantity that was measured to be wrong.
            if ev_on:
                prev_ev = self._ev_seen.get(lbl)
                n_now = int(ob.frames_seen)
                if prev_ev is None or prev_ev[0] != n_now:
                    self._ev_seen[lbl] = (n_now, obs.t_cap)
                    ev_stale = False
                else:
                    ev_stale = (obs.t_cap - prev_ev[1]) > ev_grace
                ev_cls = evidence_class(
                    ob.track_id, n_now,
                    min_frames=self._P.obstacle_velocity_min_frames, stale=ev_stale)
                h_ev = evidence_margin(ev_cls, ev_margins)
                h -= h_ev
                if h_ev > self.diag_ev_margin:
                    self.diag_ev_margin = h_ev
                    self.diag_ev_class = ev_cls

            # ċᵢ = n̂ᵀ(J̇p q̇): centripetal/Coriolis part of d̈ that does NOT
            # depend on q̈ (the relative-degree-2 term previously omitted).
            # Frozen at this snapshot's q̇ (js.qdot); the QP refreshes only aᵀq̇.
            jdq = float(n_w @ (Jpd @ js.qdot))          # scalar ċᵢ

            # ── κᵢ: the CURVATURE term of ḧ (enable_curvature_term) ─────────
            # ḧ is not aᵀq̈ + ċ. The normal itself rotates, and the full second
            # derivative of the gap is
            #     ḧ = n̂ᵀ(J̇ₚq̇ + Jₚq̈) + ṅ̂ᵀv_rel − n̂ᵀa_o,    v_rel = Jₚq̇ − v_o.
            # For a locally spherical obstacle of curvature radius r_o seen
            # from a control point at centre distance ρ_c,
            #     ṅ̂ = (I − n̂n̂ᵀ)v_rel / ρ_c   ⇒   κ = ṅ̂ᵀv_rel
            #                                      = ‖(I − n̂n̂ᵀ)v_rel‖²/ρ_c ≥ 0,
            # so the HOCBF row becomes aᵀq̈ ≥ −k₁ḣ − k₀h̄ − ċ − κ: κ sits in the
            # RHS exactly where ċ does. Omitting it makes the filter brake (or
            # push outward) while the arm slides AROUND an obstacle, which is
            # the one motion we want: at v⊥ = 0.3 m/s and ρ_c = 0.15 m it is
            # 0.6 m/s², larger than k₀h̄ at h̄ = 2 cm. cbfpy and oscbf get this
            # term for free from autodiff; we write it out.
            #
            # The obstacle's own acceleration term −n̂ᵀa_o is deliberately NOT
            # included (the references omit it too): a_vec is the tracker's
            # second derivative and the noisiest thing it publishes, and the
            # term carries no sign guarantee.
            #
            # SAFETY. κ ≥ 0 RELAXES the row, so overestimating it is unsafe,
            # and κ is overestimated whenever ρ_c is underestimated. Three
            # guards, all one-directional:
            #  1. ρ_c = d_ctr + curvature_obstacle_radius, with the parameter an
            #     UPPER bound on the obstacle's radius of curvature. d_ctr is
            #     the control-point AXIS to obstacle-surface-point distance, so
            #     it already carries the robot capsule radius and perception's
            #     dilation margin — both of which only make ρ_c larger, i.e.
            #     κ smaller. A flat wall or a room surface has ρ_c → ∞ and
            #     therefore κ → 0, which is the conservative limit this
            #     formula degrades to on its own.
            #  2. Only rows of a CONFIRMED track with a velocity vector get a
            #     κ at all — the same evidence gate as enable_vobs_in_hdot.
            #     An untracked row, a row whose track is too young, a
            #     self-collision row and a joint-limit row all keep κ = 0.
            #  3. A hard clamp at curvature_kappa_max, and 0 for anything
            #     non-finite.
            # Note κ depends on v_rel only through its component PERPENDICULAR
            # to n̂, and the clamp enable_vobs_in_hdot applies to v_hdot is on
            # the NORMAL component — so the two uses of the track velocity are
            # consistent by construction: substituting the clamped normal part
            # leaves (I − n̂n̂ᵀ)v_rel untouched.
            #
            # LIMITATION: like ċ, κ is quadratic in q̇ but is frozen at this
            # 50 Hz rebuild's q̇, while the QP refreshes aᵀq̇ at its own rate.
            # It therefore goes stale faster than the k₁ term. Task 5 of
            # OSCBF_ALIGNMENT_PLAN.md (single-rate geometry) is where it moves
            # to the QP rate.
            kap_i = 0.0
            if (curv_on and ob.v_vec is not None
                    and (ob.frames_seen >= self._min_frames_eff or fast)):
                v_rel = Jp @ js.qdot - np.asarray(ob.v_vec, dtype=np.float64)
                v_perp = v_rel - n_w * float(n_w @ v_rel)
                # ── N3: rho_c MEASURED, not assumed ────────────────────
                # The constant below is a hand-set upper bound on the
                # obstacle's curvature radius, applied to EVERY row -- so in a
                # furnished room the desk, the bench and the wall all get the
                # curvature of a ball, and kappa over-relaxes exactly the rows
                # that should never have had one. Measured on
                # pentagon_wander_close: that cost 4.3 cm of margin and left
                # 2.2 mm of true clearance.
                #
                # rho_c is observable instead. n_hatdot = (I-n n^T)v_rel/rho_c,
                # so rho_c = ||v_perp||/||n_hatdot||, and a flat surface
                # produces no normal rotation at all -> rho_c -> inf,
                # kappa -> 0. The max() keeps it one-directional: the estimate
                # is used ONLY where it is LARGER than the constant, so this
                # can never relax a row more than the constant-radius version
                # already did.
                rho_c = d_ctr + curv_r_obs
                if rho_meas_on:
                    hist = self._curv_nhat_hist.setdefault(lbl, [])
                    hist.append((float(obs.t_cap), np.array(n_w, copy=True)))
                    while hist and (obs.t_cap - hist[0][0]) > rho_win:
                        hist.pop(0)
                    rho_hat = measured_curvature_radius(
                        float(np.linalg.norm(v_perp)), fitted_rate(hist),
                        rate_floor=rho_floor)
                    if rho_hat > rho_c:
                        rho_c = rho_hat
                        self.diag_rho_n += 1
                        if np.isfinite(rho_hat) and rho_hat > self.diag_rho_meas:
                            self.diag_rho_meas = float(rho_hat)
                if rho_c > 1e-6:
                    kap_i = float(v_perp @ v_perp) / rho_c
                if not np.isfinite(kap_i) or kap_i < 0.0:
                    kap_i = 0.0
                kap_i = min(kap_i, curv_kap_max)

            # ── R10 (opt-in): LOWER BOUNDS of the two omitted terms of ḧ ────
            # ḧ = aᵀq̈ + ċ + κ − n̂ᵀa_o for a rigidly translating obstacle (utils/hocbf_terms.py). Only on rows whose
            # tracked velocity is already in ḣ (vobs_track): v_rel needs it, and every other row keeps the shipped
            # static-obstacle assumption unchanged. Both terms share κ's RHS slot (they are known, q̈-free parts of
            # ḧ); the geometric one is ≥ 0 and capped, the acceleration one is in [−a_max, 0].
            r10_i = 0.0
            if r10_on and vobs_track:
                if r10_geo:
                    tc = float(obs.t_cap)
                    hist10 = self._r10_nhat_hist.setdefault(lbl, [])
                    if not hist10 or tc > hist10[-1][0]:     # one sample per perception frame, not per rebuild
                        hist10.append((tc, np.array(n_w, copy=True)))
                    while hist10 and tc - hist10[0][0] > r10_win + 1e-9:
                        hist10.pop(0)
                    v_rel10 = Jp @ js.qdot - np.asarray(ob.v_vec, dtype=np.float64)
                    g10 = geometric_kappa_lower_bound(normal_rate_fit(hist10), n_w, v_rel10, ob.vel_cov, d_ctr)['kappa']
                    if g10 > 0.0:
                        r10_i += g10
                        self.diag_r10_geo_n += 1
                        self.diag_r10_geo = max(self.diag_r10_geo, g10)
                if r10_acc:
                    b10 = obstacle_accel_lower_bound(n_w, mode=r10_acc_mode, a_max=r10_amax,
                                                     a_hat=ob.a_vec, sigma_a=r10_asig)
                    if b10 < 0.0:
                        r10_i += b10
                        self.diag_r10_acc_n += 1
                        self.diag_r10_acc = min(self.diag_r10_acc, b10)
                if not np.isfinite(r10_i):
                    r10_i = 0.0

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
                obs_kappa.append(kap_i + r10_i)
                if kap_i > 0.0:
                    self.diag_kappa_n += 1
                    if kap_i > self.diag_kappa:
                        self.diag_kappa = kap_i
                obs_dz.append(float(ob.d))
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
                # ── N2 bookkeeping: what is live, where the arm is, and what
                # is worth remembering (enable_obstacle_memory) ──────────────
                if mem_on:
                    # The LABEL, not the position: the shadow test runs on a
                    # rebuild that may have no live row at all -- which is the
                    # only kind of rebuild it is ever asked about -- so the arm
                    # has to be re-evaluated from kinematics there, not carried
                    # over from rows that no longer exist.
                    self._cp_labels.add(lbl)
                    tid = int(ob.track_id)
                    if tid:
                        live_tracks.add(tid)
                        if mem_all and int(ob.frames_seen) >= int(self._P.memory_min_frames):
                            # Every control point, however far: the trigger gap is a property of the
                            # TRACK (tested after the loop). The link that gets close while the track
                            # is hidden is often not the one that was closest when it vanished. Two
                            # clusters on one control point ('link#k.2'): the closer one is kept.
                            base = lbl.partition('.')[0]
                            best = mem_pending.setdefault(tid, {}).get(base)
                            if best is None or float(ob.d) < best['d']:
                                mem_pending[tid][base] = dict(
                                    p=np.array(ob.ph, copy=True),
                                    v=(np.zeros(3) if ob.v_vec is None
                                       else np.array(ob.v_vec, dtype=np.float64, copy=True)),
                                    t=float(obs.t_cap), offset=float(d_ctr - ob.d),
                                    lbl=base, d=float(ob.d))
                        elif (not mem_all
                                and int(ob.frames_seen) >= int(self._P.memory_min_frames)
                                and float(ob.d) <= float(self._P.memory_trigger_gap_m)):
                            self._obs_mem[tid] = dict(
                                p=np.array(ob.ph, copy=True),
                                v=(np.zeros(3) if ob.v_vec is None
                                   else np.array(ob.v_vec, dtype=np.float64, copy=True)),
                                t=float(obs.t_cap),
                                # d_centre - surface gap = capsule radius + the
                                # mask-dilation margin perception had already
                                # subtracted. Carried so a memory row speaks
                                # the same units as the live row it stands in
                                # for and cannot double-count either.
                                offset=float(d_ctr - ob.d),
                                lbl=lbl, d=float(ob.d))
                if go_on and (around_best is None or h < around_best[0]):
                    around_best = (float(h), Jp, n_w, lbl)
                if tppc_on and (tppc_best is None or h < tppc_best[0]):
                    tppc_best = (float(h), Jp, n_w, lbl, np.array(ob.pr, dtype=np.float64),
                                 np.array(ob.ph, dtype=np.float64),
                                 None if ob.v_vec is None else np.array(ob.v_vec, dtype=np.float64),
                                 float(d_ctr - ob.d))
                    tppc_jd = np.array(Jpd @ js.qdot, dtype=np.float64) if Jpd is not None else None

                # Retreat cap for THIS control point, on the same normal. One
                # per kept obstacle row, so the cap set follows the barrier set
                # exactly and adds no activation churn of its own. Stored with
                # −a: the generic G = [−A | −e] then yields +aᵀq̈, an upper
                # bound, while every other row keeps its lower one.
                # One cap row per kept obstacle row, ALWAYS — the distance
                # dependence lives in the cap VALUE (retreat_cap_speed's relief
                # term saturates it at max_speed far from the barrier), not in
                # whether the row exists. Gating the row instead would add
                # activation churn to n_c and put a step in the bound at
                # whatever distance the gate sat.
                if self._P.retreat_cap_enabled:
                    cap_a.append(-a)
                    cap_val.append(self._retreat_cap(v_o, h))
                    cap_grp.append(G_CAP)
                    cap_link.append(f'cap:{lbl}')
                if self._P.link_speed_rows_enabled:
                    spd_pts.append((Jp, ob.d, f'spd:{lbl}', v_o))

                # ── Lateral evasion (utils.cbf_evasion) ─────────────────────
                # "Can this control point still brake out of this?" — answered
                # from the robot's OWN acceleration box in its CURRENT pose,
                # which is what makes it a statement about the robot's limits
                # rather than a tuned threshold. When the answer is no, the
                # escape direction comes from the obstacle's tracked VELOCITY:
                # the residual estimator has no direction in it and could never
                # have supported this.
                #
                # Everything here is a bias on the objective, never a row, so a
                # wrong answer costs tracking error and nothing else.
                if self._P.enable_lateral_evasion:
                    esc_rows.append(self._escape_row(ob, a, Jp, h, v_o, js.qdot))

                # ── Outrun test + lateral escape (utils.evasion_direction) ──
                # "Can this point outrun the obstacle along n̂ AT ALL?" —
                # answered from the joint VELOCITY box in closed form. If not,
                # a bias toward the fastest direction ⟂ v_obs, blended in
                # smoothly with the closing/authority ratio. Objective only.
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

        # ── N2: occlusion-aware obstacle memory ─────────────────────────────
        # A confirmed track that was CLOSE and then vanished keeps its row for
        # memory_hold_s at a conservatively propagated position.
        #
        # Why this is a manipulator problem and not the mobile-robot one that
        # OGM-CBF already solves with an occupancy map: here the body that most
        # often hides the obstacle is the robot's OWN, and the self-mask then
        # deletes those pixels from the depth image on purpose. So the barrier
        # does not merely lose a distant obstacle -- it goes quiet exactly when
        # the obstacle is nearest and behind the hand. Measured on
        # pentagon_wander_close: on 4.4% of ticks the filter believed
        # everything was at or beyond d_safe while the arm was truly inside it,
        # and at the worst instant it read 0.100 m against a true 0.0022 m.
        #
        # The rows are ADDED, never substituted for a live one, and the
        # remembered surface is eroded by memory_inflate_speed_mps per second
        # of age, so the mechanism can only ever add constraints and a longer
        # hold is strictly more conservative. They are appended HERE, after the
        # obstacle loop and before every other family, so the per-obstacle-row
        # arrays (obs_bff, obs_kappa, obs_dz, obs_w) keep their append-order
        # contract with the G_OBS mask.
        for tid, entries in mem_pending.items():
            if min(e['d'] for e in entries.values()) <= float(self._P.memory_trigger_gap_m):
                # Entries of control points not measured this time stay and expire on their own age.
                self._obs_mem.update({(tid, base): e for base, e in entries.items()})
        if mem_on and self._obs_mem:
            cam = np.array([float(getattr(self._P, 'memory_camera_x', 0.0)),
                            float(getattr(self._P, 'memory_camera_y', 0.0)),
                            float(getattr(self._P, 'memory_camera_z', 0.0))])
            occl_req = bool(getattr(self._P, 'memory_require_occlusion', False))
            self_r = float(getattr(self._P, 'memory_self_radius_m', 0.08))
            halo_rad = float(getattr(self._P, 'memory_mask_halo_rad', 0.0278))
            mask_depth_tol = float(getattr(self._P, 'memory_mask_depth_tol_m', 0.16))
            hold_s = float(self._P.memory_hold_s)
            infl = float(self._P.memory_inflate_speed_mps)
            self_poly = None            # built once, lazily, if asked for
            for key in list(self._obs_mem):
                mem = self._obs_mem[key]
                tid = key[0] if isinstance(key, tuple) else key
                age = float(obs.t_cap) - mem['t']
                # A track being MEASURED this rebuild emits no memory row and
                # keeps its entry: the entry was just refreshed by the loop
                # above and is what will be held the moment the track vanishes.
                # Deleting it here instead would throw away the memory on every
                # frame the obstacle is visible, which is every frame before
                # the only one that matters.
                if tid in live_tracks:
                    self.diag_mem_skip['live'] += 1
                    continue
                # Released when the memory has expired, or when the clock went
                # backwards (a bag jump), or -- with the shadow test on -- when
                # the arm does not explain the disappearance, so the obstacle
                # most likely left rather than hid.
                if age > hold_s or age < 0.0:
                    self.diag_mem_skip['expired'] += 1
                    del self._obs_mem[key]
                    continue
                # The robot's own body, NOW, from the control points the
                # barrier is built on. Evaluated from kinematics rather than
                # from this rebuild's rows, because the rebuild that needs the
                # answer is precisely the one whose rows have vanished.
                #
                # An empty or unevaluable point set KEEPS the memory: not being
                # able to prove the arm explains the disappearance is not
                # evidence that the obstacle left, and the time bound still
                # releases it.
                #
                # The test is the SELF-MASK, not occlusion. Asking for true
                # occlusion was measurably the wrong question: on
                # pentagon_wander_close it explained 0 of 10 disappearances of
                # a close track and on pentagon_sweep 0 of 7, because the mask
                # is a dilated silhouette with a depth gate and does not care
                # which of the two is in front. The mask predicate explains 2
                # of those 7. See in_self_mask.
                #
                # EVERY configured control point, not just the labels that
                # carried an obstacle row. The mask is the whole robot's
                # silhouette, and the link that explains a disappearance is
                # usually NOT the link the vanished row was on: on
                # pentagon_sweep both explained events sit on fr3_link8, which
                # never carried a row, so a polyline built from row labels
                # alone missed them and the gate released every memory.
                if occl_req and self_poly is None:
                    self_poly = []
                    labels = getattr(self._kin, '_control_points', None)
                    labels = list(labels) if labels else list(self._cp_labels)
                    for lab in labels:
                        try:
                            pos = self._kin.control_point_position(lab)
                        except (KeyError, AttributeError):
                            continue
                        link = lab.partition('#')[0]
                        self_poly.append(
                            (pos, link.endswith(('link7', 'link8')) or 'hand' in link))
                if occl_req and self_poly and not in_self_mask(
                        cam, mem['p'] + mem['v'] * age, self_poly,
                        halo_rad=halo_rad, depth_tol=mask_depth_tol):
                    self.diag_mem_skip['gate'] += 1
                    del self._obs_mem[key]
                    continue
                lbl_m = mem['lbl']
                fid_m = self._frame_id(lbl_m.partition('#')[0])
                if fid_m is None or self._control_point_jacobian is None:
                    self.diag_mem_skip['no_frame'] += 1
                    continue
                try:
                    cp_now = self._kin.control_point_position(lbl_m)
                    Jp_m, Jpd_m = self._control_point_jacobian(lbl_m)
                except (KeyError, AttributeError):
                    self.diag_mem_skip['kin'] += 1
                    continue
                gap_m, n_m, d_ctr_m = memory_surface_gap(
                    cp_now, mem['p'], mem['v'],
                    offset=mem['offset'], age=age, inflate_mps=infl)
                if d_ctr_m <= 1e-6:
                    self.diag_mem_skip['degenerate'] += 1
                    continue
                a_m = (n_m @ Jp_m).astype(np.float64)
                if float(np.linalg.norm(a_m)) < self._P.cbf_min_leverage:
                    self.diag_mem_skip['leverage'] += 1
                    continue
                h_m = gap_m - self._P.d_safe
                jdq_m = float(n_m @ (Jpd_m @ js.qdot)) if Jpd_m is not None else 0.0
                if not (np.all(np.isfinite(a_m)) and np.isfinite(h_m)
                        and np.isfinite(jdq_m)):
                    continue
                rows_a.append(a_m)
                rows_h.append(h_m)
                rows_jdq.append(jdq_m)
                rows_group.append(G_OBS)
                # Shipped: v_obs = 0 ("the propagation already moved the obstacle").
                # memory_hdot_terms: h = |p - (p_last + v age)| - offset - infl age - d_safe, so
                # ḣ = aᵀq̇ - (n̂ᵀv + infl). Moving the obstacle in h and differentiating that motion
                # in ḣ are two different terms of the HOCBF row, not a double count (F-8-166).
                v_m = 0.0
                if mem_hdot:
                    lim = float(getattr(self._P, 'vobs_hdot_max', 2.0))
                    v_m = float(np.clip(n_m @ mem['v'], -lim, lim)) + infl
                rows_vobs.append(v_m)
                obs_bff.append(0.0)
                # No curvature relaxation without a measurement to support it.
                obs_kappa.append(0.0)
                obs_dz.append(float(gap_m))
                obs_w.append(risk_slack_weight(
                    h_m, w_max=self._P.slack_weight_max,
                    rho=self._P.slack_weight_rho,
                    alpha=self._P.slack_weight_alpha)
                    if self._P.enable_weighted_slack else 1.0)
                rows_link.append(f'mem:{lbl_m}')
                if gap_m < d_obs_min:
                    d_obs_min = gap_m
                self.diag_mem_rows += 1
        self.diag_mem_held = len(self._obs_mem) if mem_on else 0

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
                # Criticality weight for THIS row, in radians. Same logistic
                # and same normalisation as the obstacle family, its own rho —
                # but scored on the margin left AFTER BRAKING, not on the raw h.
                # Raw h weights far too late: at the distance where the box
                # already clips joint2 (0.335 rad at 1.02 rad/s) a rho = 0.40
                # logistic scores only 1.07, essentially neutral. The
                # post-braking margin is 0.0 there and saturates the weight,
                # while a joint parked at the same distance stays neutral. That
                # is the difference between "near a limit" and "closing on a
                # limit", and only the second is a problem.
                qlim_w.append(risk_slack_weight(
                    joint_limit_risk_margin(a, h, js.qdot, self._a_auth),
                    w_max=self._P.slack_weight_max, rho=self._P.slack_weight_rho_qlim,
                    alpha=self._P.slack_weight_alpha)
                    if (self._P.enable_weighted_slack and self._P.slack_weight_rho_qlim > 0.0) else 1.0)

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
                sc_pairs = self._sc_rows.last_row_pairs
            except Exception as exc:
                self._log.error(
                    f'self-collision rows skipped this tick: {exc}',
                    throttle_duration_sec=2.0)

        # ── Self-Shadow Barrier rows ────────────────────────────────────────
        # The returns the depth self-filter DELETED and the robot's own
        # geometry cannot account for (utils/self_shadow, and the `ssb_*` keys
        # in fr3_complete.yaml). Their own family, their own slack price and
        # their own d_safe, because their evidence is weaker by construction:
        # the perception chain threw these pixels away on the grounds that they
        # MIGHT be the robot.
        #
        # AFTER every other family and BEFORE the rate caps, which must stay
        # the trailing n_cap rows. Strictly additive: nothing above is read or
        # changed, so with no shadow measurement (and with the flag off) every
        # array here is exactly what it was.
        #
        # No κ on these rows, deliberately. κ ≥ 0 RELAXES a row, and it is the
        # part of ḧ that tangential motion produces for free; claiming it on
        # the lowest-trust family — against a surface whose identity is the
        # thing in doubt — would be buying a relaxation with the evidence we
        # are least sure of. `shadow_row` computes it either way so it can be
        # logged, and `enable_curvature_term` keeps owning the obstacle family.
        n_ssb = 0
        # Every rebuild, not only the ones carrying a measurement: the HOLD
        # exists precisely for the frames where `obs.shadows` is empty, and
        # gating the call on a non-empty stream would make it unreachable.
        # A rebuild with nothing held returns [] after one dict lookup.
        if self._ssb_rows is not None:
            try:
                for a, h, jdq, lbl in self._ssb_rows.build(
                        obs.shadows, getattr(obs, 't_cap', obs.stamp),
                        cp_position=self._kin.control_point_position,
                        cp_jacobian=self._control_point_jacobian,
                        qdot=js.qdot):
                    rows_a.append(a)
                    rows_h.append(h)
                    rows_jdq.append(jdq)
                    rows_group.append(G_SSB)
                    rows_vobs.append(0.0)   # a frozen measurement; nothing
                                            # external moves it, and the hold's
                                            # erosion already prices its age
                    rows_link.append(lbl)
                    n_ssb += 1
                d_ssb_min = self._ssb_rows.last_min_gap
                # A DROPPED candidate row is announced, never silent. The
                # builder discards candidates three ways -- the `max_rows` cap,
                # the `cbf_min_leverage` gate, and a degenerate/absent
                # kinematic point -- and each one removes a row that the
                # mechanism itself judged worth building. `n_ssb` on
                # /cbf_status counts what SURVIVED, so without this line the
                # difference is invisible in the logs and a cap that is always
                # saturating looks identical to a quiet scene.
                _d = self._ssb_rows.diag
                _lost = (int(_d.get('capped', 0)) + int(_d.get('leverage', 0))
                         + int(_d.get('degenerate', 0)) + int(_d.get('no_kin', 0)))
                if _lost:
                    self._log.warning(
                        f'self-shadow: {_lost} candidate row(s) dropped '
                        f'(capped {_d.get("capped", 0)}, no leverage '
                        f'{_d.get("leverage", 0)}, degenerate '
                        f'{_d.get("degenerate", 0)}, no kinematics '
                        f'{_d.get("no_kin", 0)}); {n_ssb} kept',
                        throttle_duration_sec=2.0)
            except Exception as exc:
                self._log.error(
                    f'self-shadow rows skipped this tick: {exc}',
                    throttle_duration_sec=2.0)

        if n_weak > 0:
            # Previously this drop was silent (no log/counter). Throttled so a
            # persistently weak-leverage obstacle can't spam the log.
            self._log.warn(
                f'{n_weak} obstacle(s) dropped: CBF leverage ‖a‖ < cbf_min_leverage='
                f'{self._P.cbf_min_leverage:.3g} (min ‖a‖={min_a_dropped:.3g})',
                throttle_duration_sec=2.0)

        # A joint-limit row that binds tick after tick means the trajectory is
        # asking for a pose outside the usable range — the QP will pay slack
        # forever and the arm will drift off the path. That is a commander/
        # workspace problem the filter cannot fix, so say so out loud rather
        # than let it show up as a mysterious tracking error.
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

        # ── Task-space speed rows ───────────────────────────────────────────
        # Built here, after the self-collision pass, because each point's
        # clearance is min(its own obstacle gap, the closest self-collision
        # gap): a near self-collision is a whole-arm geometric event and must
        # slow every control point, not only the pair that reported it.
        #
        # ── ISO 10218-2:2025 Annex L (roadmap Step 5) ───────────────────────
        # With ``iso_ssm_speed_rows`` the OBSTACLE term is replaced by the
        # separation-distance bound: the largest speed at which this control
        # point can still stop before the gap closes to C + Z_d + Z_r, given
        # the reaction time, the realized deceleration and the human's approach
        # speed. The requirement (``S >= S_p``) is **[R]**; enforcing it per
        # control point through a task-space speed row, rather than on "any
        # hazardous moving part" as a whole, is a conservative reading **[E]**.
        #
        # The SELF-COLLISION term is untouched either way: a self-collision gap
        # is not an ISO separation distance and has no C, no Z_d and no human
        # in it. The two are still combined with min(), so whichever is tighter
        # binds.
        #
        # And the row stays SLACK-RELAXABLE. A hard row plus the state box can
        # be infeasible when the arm is already over the cap — which is the one
        # state where the bound matters most and an infeasible QP is the worst
        # possible answer. What makes the bound enforced rather than merely
        # preferred is the independent monitor (iso_safety_monitor), not this
        # row; the row's job is to shape the command so the monitor never fires.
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

        # ── ISO 'reduced' mode: one extra TCP speed row (roadmap Step 9) ────
        # ISO 10218-1:2025 (5.5.3) / -2:2025 (5.5.6) cap reduced speed at
        # 250 mm/s and REQUIRE it for manual modes — that number is **[S]**.
        # Applying it as a cell-wide derate during automatic operation is a
        # local choice **[E]**, and it is NOT a substitute for a rated
        # speed-monitoring function: this row is slack-relaxable like every
        # other, and the QP is single-channel Python.
        #
        # Built on the control point of FR3_TCP_LINK — the same link
        # iso_safety_monitor applies its copy of this cap to, so the two
        # channels bound the same body. When no control point on that link
        # reported an obstacle this frame, it falls back to the LAST entry,
        # which is the one furthest along the kinematic chain that did: capping
        # the nearest thing to the TCP is the conservative answer, and capping
        # nothing would be the wrong one.
        #
        # The TCP's own SSM row is kept alongside this one. They are different
        # bounds and min() of the two is what actually binds.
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

        # ── Rate-cap rows (TRAILING, so the QP addresses them by slice) ─────
        # Retreat caps and task-space speed caps share one tail block: both are
        # UPPER bounds of the form aᵀq̇ ≤ v, stored with a negated row and given
        # their RHS by the same retreat_cap_rhs. Only the slack family differs,
        # and rows_group already carries that.
        # Appended after the stuck-joint-limit bookkeeping above on purpose:
        # that loop keys off the label prefix, and these carry 'cap:'/'spd:'.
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
        # Per-row l1 obstacle slack (obstacle_slack_mode: row_l1) appends
        # obstacle_row_slack_slots columns after the six family slacks; the
        # node prices them linearly. 'family' (default) keeps width NX.
        n_slot = row_slack_slots(self._P)
        G     = np.zeros((n_c, NX + n_slot))
        G[:, :NV] = -A
        # Slack column. Phase 2 replaces the literal −1.0 with −1/wᵢ on obstacle
        # rows, which is the WHOLE of the weighted-slack change: NX, P, N_SLACK,
        # build_osqp_A and setup() are all untouched, and the QP tick does not
        # even know it happened. With the flag off the literal is written
        # unchanged, so G is bit-identical to the pre-Phase-2 build.
        # m is the slack MULTIPLIER: the row reads aᵀq̈ + mᵢ·s_g ≥ bᵢ, so a
        # larger m means more relief per unit of paid slack. m = w_max/wᵢ, NOT
        # 1/wᵢ — see risk_slack_weight's normalisation note: 1/wᵢ inflates the
        # shared slack and its ½ρs² cost by up to w_max², which would make the
        # obstacle family out-price the tracking objective. With w_max/wᵢ the
        # most critical row keeps exactly today's multiplier of 1.0 and only the
        # distant rows move. Non-obstacle rows stay at 1.0 untouched.
        # ── Zone ladder: per-obstacle-row gains and priority ────────────────
        # Each obstacle row is scheduled off ITS OWN gap. Never off d_obs_min:
        # a control point half a metre from anything has no business being
        # driven at priority bandwidth because a different control point on a
        # different link happens to be at 6 cm. The scheduling is per row for
        # the same reason the barrier is.
        #
        # None when the flag is off, and None all the way through: the snapshot
        # carries None, the node passes None, and build_row_rhs then evaluates
        # the scalar expression it always did — bit-identical, asserted.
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
                # ONLY obstacle rows are scheduled. Self-collision, joint-limit
                # and singularity rows keep the scalar gains, because their
                # "distance" is a capsule gap or a radian and the rungs are
                # calibrated in obstacle metres. Scheduling them off an
                # obstacle ladder would be a category error that happens to
                # type-check.
        # ── Bounded depth push (retreat_excess_speed_max) ────────────────
        # A barrier row demands n̂ᵀJq̈ ≥ −k1·ḣ − k0·h̄. With h̄ < 0 the k0 term
        # keeps accelerating the arm until k1·(v_obs − v) + k0·|h̄| = 0, i.e. it
        # rests at v = v_obs + (k0/k1)·|h̄|. h̄ is NOT the depth inside d_safe
        # any more: it also carries the speed-proportional margins (standoff,
        # latency, uncertainty), so the excess over the obstacle's own speed
        # grew with that speed and with every margin stacked on it — the arm
        # fled at ~2x the approach speed (0.3 -> 0.65 m/s, 0.6 -> 1.15 m/s in
        # the closed-loop replay). Flooring h̄ in the k0 term at
        # −dv·k1/k0 caps that excess at dv. The k1·v_obs term is untouched, so
        # the arm still matches however fast the obstacle comes in.
        h_pen_row = None
        dv_pen = float(getattr(self._P, 'retreat_excess_speed_max', 0.0))
        if dv_pen > 0.0 and idx_obs.size:
            kk0 = k0_row if k0_row is not None else np.full(n_c, float(self._P.k0_cbf))
            kk1 = k1_row if k1_row is not None else np.full(n_c, float(self._P.k1_cbf))
            h_pen_row = np.full(n_c, -np.inf)
            h_pen_row[idx_obs] = -dv_pen * kk1[idx_obs] / np.maximum(kk0[idx_obs], 1e-9)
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
        # The zone multiplier COMPOSES with the criticality one rather than
        # replacing it: they answer different questions. Criticality asks "of
        # the rows engaged right now, which can afford to yield"; the ladder
        # asks "how close is this one to the skin".
        #
        # They pull in opposite directions on the same axis and that is exactly
        # why multiplying is coherent. The criticality factor is w_max/w, which
        # lies in [1, w_max]: it LOOSENS distant rows, saturating at 1 (today's
        # value) for a violated one. The ladder factor lies in [m_hold, 1]: it
        # TIGHTENS close rows and is exactly 1 outside the priority rung. So each
        # is inert where the other is doing its work, the product stays in
        # [m_hold, w_max], and — the invariant that matters — it is never
        # LOOSER than criticality alone would have made it, because the ladder
        # factor never exceeds 1.
        if m_zone is not None:
            m_row = m_zone if m_row is None else m_row * m_zone
        slack_col = NV + grp
        self.diag_slot_overflow = 0
        if n_slot:
            # Obstacle row k (in row order) owns slack column NX + k. Rows past
            # the last slot keep the shared family column, so the QP stays
            # feasible; the overflow is counted and logged, never silent.
            idx_o = np.flatnonzero(grp == G_OBS)
            k_own = min(idx_o.size, n_slot)
            slack_col = slack_col.copy()
            slack_col[idx_o[:k_own]] = NX + np.arange(k_own)
            self.diag_slot_overflow = int(idx_o.size - k_own)
            if self.diag_slot_overflow:
                self._log.warn(
                    f'{self.diag_slot_overflow} obstacle row(s) beyond '
                    f'obstacle_row_slack_slots={n_slot} share the family slack',
                    throttle_duration_sec=2.0)
        if m_row is None:
            G[np.arange(n_c), slack_col] = -1.0
        else:
            G[np.arange(n_c), slack_col] = -m_row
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
        # ── Curvature term κ, scattered onto the OBSTACLE rows ──────────────
        # Same by-family scatter as b_ff, and for the same reason. None when
        # the flag is off, so the QP tick's RHS expression is bit-identical to
        # the pre-curvature build — that is what the flags-off regression
        # asserts. A row-count mismatch degrades to "no curvature term", which
        # is the SAFE direction: κ only ever relaxes a row.
        kappa_v = None
        if curv_on or r10_on:
            kappa_v = np.zeros(n_c, dtype=np.float64)
            idx_k = np.flatnonzero(grp == G_OBS)
            if idx_k.size == len(obs_kappa):
                kappa_v[idx_k] = obs_kappa
            else:
                self._log.error(
                    f'curvature term disabled this tick: {idx_k.size} '
                    f'obstacle rows vs {len(obs_kappa)} kappa terms',
                    throttle_duration_sec=2.0)
                kappa_v = None
                self.diag_kappa = 0.0
                self.diag_kappa_n = 0
                # R10: the acceleration bound (<= 0) is lost with it here; this branch cannot be reached with
                # the current builders (every obstacle row appends exactly one entry), and it logs if it ever is.
                self.diag_r10_geo = self.diag_r10_geo_n = 0
                self.diag_r10_acc = self.diag_r10_acc_n = 0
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
                                    k0_row, k1_row, zone_row, h_pen_row,
                                    kappa_v,
                                    around_geom=around_best,
                                    tppc_geom=tppc_best,
                                    tppc_jd=tppc_jd,
                                    d_ssb_min=float(d_ssb_min),
                                    n_ssb=int(n_ssb),
                                    capture_stamp=float(getattr(obs, 't_cap',
                                                                obs.stamp)),
                                    built_stamp=float(now),
                                    build_wall_ms=(time.perf_counter()
                                                   - _t_build) * 1e3,
                                    sc_pairs=sc_pairs,
                                    state_stamp=float(js.stamp))

    def _escape_row(self, ob, a: np.ndarray, Jp: np.ndarray, h: float,
                    v_obs: float, qdot: np.ndarray):
        """``(g, w)`` for one control point: escape direction in joint space,
        and how badly the normal direction is losing.

        ``g = êᵀJ_p`` rather than ``ê`` because the bias is added to ``q̈_nom``,
        which lives in joint space — and because ``‖g‖`` is exactly the leverage
        test the caller needs: an escape direction the arm cannot move along
        from this configuration has a small ``‖g‖`` and is dropped, instead of
        being normalised into a full-strength command built from nothing.

        ``h_dot = aᵀq̇ − v_obs`` is the barrier's true rate, INCLUDING the
        obstacle's own motion. That is the point: a control point standing still
        next to an obstacle closing at 1.5 m/s has ``aᵀq̇ = 0`` and is in serious
        trouble, and only the ``−v_obs`` term says so.

        The braking authority uses the STATIC acceleration box, not the
        velocity-tightened one the QP is handed — the tightened box is rebuilt
        per 100 Hz tick and this runs at 50 Hz. The static box OVERSTATES what
        is available, which under-reports urgency, so ``lateral_evasion_authority``
        (< 1) covers both that and the fact that the same acceleration budget
        must also serve every other row and the tracking objective.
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

        Sideways is defined by the obstacle's velocity when there is one
        (Phase 2's ``lateral_direction``, ⟂ v_obs) and by the barrier normal
        otherwise (the fastest direction ⟂ n̂ — a static obstacle has no
        line of travel to step off, so "around it" is all that is left). The
        joint-space image ``êᵀJ_p`` is then projected onto the NULLSPACE of the
        row — and of every other obstacle row that is nearly binding
        (``extra_rows``, the closest few with h < 5 cm) — so the nudge has
        exactly zero first-order effect on any barrier that matters: it can
        neither help nor hurt the retreat, only move the arm around. In a
        wedge that is what makes the difference: the two walls alternate as
        the closest row, a single-row nullspace flips with them and the arm
        jiggles between the walls (measured, scripts/cbf_scenarios.py);
        removing both normals leaves the way OUT. Normalised; the node owns
        the magnitude.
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
        e = lateral_direction(axis, Jp, self._qdot_box, d_vec, v_min=0.0,
                              fast='o5' in self._copts)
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
        """(NV,) joint-space escape bias for one control point, or ``None``.

        The retreat authority ``v_avail`` comes from the velocity box the
        filter enforces; ``v_close`` is the SAME clamped closing speed the
        barrier and the retreat cap consume, so the three agree on what the
        obstacle is doing. Returns ``None`` — never a zeros vector — whenever
        nothing is to be added, so the snapshot field stays ``None`` and the
        flag-off / static-obstacle paths are bit-identical.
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
        # The trigger reads the CONDITIONED closing speed, the same number the
        # barrier and the retreat cap consume; the track VECTOR is used only
        # for the direction, which is the one thing a scalar cannot give. The
        # two were split before, and it showed: on a static obstacle with the
        # measured camera noise the deadband held v_obs at exactly zero while
        # this fired at full urgency off the raw vector.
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

        WHY A SECOND GATE
        -----------------
        ``obstacle_velocity_min_frames`` / ``_min_span_s`` hold every track's
        velocity at 0 for ~265 ms, because on hardware most tracks live two
        frames and report their own prior (sigma_v0) as a velocity. That is the
        right default and the wrong answer for a thrown object: on the
        2026-09-30 ball throws (rosbag/ball_throws_2, 2.6-4.5 m/s) the ball
        reached the arm in less than the gate, so its velocity never reached
        the QP and the barrier acted on position alone, 30-110 ms before
        contact.

        The two cases differ in something the track REPORTS about itself: a
        prior-dominated track has a velocity covariance as large as its
        velocity, a real fast object has a closing speed several sigma above
        zero. So a track younger than the span gate is trusted when

            n̂ᵀv − k·sqrt(n̂ᵀ P_vv n̂)  >=  v_fast   and   frames_seen >= n_min

        Measured on the replay of that bag (scripts/ball_throw_eval.py,
        k=2, v_fast=1.0 m/s): true on the ball in 7 of 9 passes, a median
        ~180 ms before closest approach; everywhere else ~15 rows a minute, the
        throwers' own arms included. Static clutter never passes it: its
        closing speed p99 is 0.86 m/s at sigma 0.06.

        Only the APPROACHING half can pass (v_fast > 0), so the gate can only
        tighten the QP, like every other term on this path.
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
        """Component of the TRACKED obstacle velocity along n̂, in m/s.

        THE SIGN, derived rather than asserted, because it is the one thing that
        would silently invert the whole feature. ``n_w`` points OBSTACLE →
        CONTROL POINT. The gap closes at

            ḋ = n̂ᵀ(ṗ_robot − ṗ_obs)

        and the residual estimator this replaces defines

            v_obs = aᵀq̇ − ḋ = n̂ᵀṗ_robot − ḋ = n̂ᵀ ṗ_obs .

        So the tracked estimate is the PLAIN projection, no sign flip: an
        obstacle moving along +n̂ is moving toward the control point and yields
        a positive (closing) ``v_obs``, exactly as the residual does. The two
        estimators are therefore interchangeable at this call site, which is
        what makes ``obstacle_velocity_source`` a one-line switch rather than a
        second convention.

        NO FINITE DIFFERENCE AND NO EMA HERE, deliberately. The Kalman filter
        upstream already smooths and differentiates in one step, with a gain
        derived from the ratio of process to measurement noise. Running the
        α = 0.7 EMA on top would re-introduce the ~75 ms of lag this whole
        pipeline exists to remove — and would do it to a signal that is already
        smoothed, i.e. pay the cost twice for none of the benefit.

        A MEDIAN AND A DEADBAND, though, because the noise on this path is not
        the kind an EMA removes and it is not small. Measured by replaying the
        real centroid sequences of rosbag/arm_complex — a scene whose obstacles
        do not move — through the shipped filter: the tracked speed has a
        median of 0.06 m/s, a p90 of 0.19-0.25 m/s and excursions past 1.6 m/s,
        and no tuning removes it (q_jerk and sigma_meas were swept over three
        decades each, sigma_v0 and the frame gate too; the numbers barely
        move). It is the centroid of a depth blob genuinely wandering as the
        visible surface changes, and a Kalman filter differentiating it
        faithfully. Through k1 = 10.5 that wander was putting a p99 step of
        2.95 rad/s² into the row's right-hand side every tick, which is the
        jitter this arm was showing on a STATIC obstacle.

        The two answers were chosen by measuring, on the same sequences, what
        each costs on a real approach:

        * ``track_median`` samples, median: 1.66 → 0.84 m/s peak, 2.95 → 2.33
          rad/s² of step, and NOTHING lost on a real approach (0.30 / 0.60 /
          1.01 m/s reported for 0.3 / 0.6 / 1.0 m/s of truth). A wander
          excursion lasts a frame or two; a real approach does not.
        * ``track_deadband``: the p90 of a static scene falls to EXACTLY zero,
          so a static obstacle contributes nothing at all — no k1 term, no
          moving retreat cap, no evasion trigger. It costs the deadband
          itself: 1.0 m/s reports 0.84. That is the reason the residual floor
          exists and is NOT deadbanded — on the same static scenes its p99 is
          0.017-0.029 m/s, so it is quiet where this is loud, and close in it
          reports the limb the centroid cannot see. The max() takes whichever
          is larger, so the pair is quiet AND reactive.

        Together: 2.95 → 1.41 rad/s² of step, static scenes exactly silent.

        Returns 0.0 — the safe value, which contributes nothing — whenever the
        track is absent or too young. ``obstacle_velocity_min_frames`` is a
        gate on MEASUREMENTS, not on age: a track coasting through an occlusion
        does not accumulate evidence it does not have.
        """
        fast = self._fast_track(ob, n_w)
        if ob.v_vec is None or (ob.frames_seen < self._min_frames_eff and not fast):
            return 0.0
        v = float(n_w @ np.asarray(ob.v_vec, dtype=np.float64))
        if not np.isfinite(v):
            return 0.0
        # Same clamp as the residual path, and for the same reason: one bad
        # depth frame must not be able to fabricate metres per second. The
        # tracker makes that far less likely, not impossible. A fast-trusted
        # track has already shown its speed clears its own uncertainty, so it
        # gets the higher ceiling a thrown object needs.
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

        THE FAILURE THIS EXISTS FOR
        ---------------------------
        Every temporal filter on this path is keyed on the control point and
        assumes the control point keeps looking at the same obstacle. It does
        not. ``closest_point_human`` is the argmin over ALL obstacle pixels, so
        with two obstacles in the scene — the classic one static, one moving —
        a control point's nearest body switches the instant the moving one gets
        closer, and switches back when it leaves.

        The residual estimator is the one that breaks, and it breaks loudly. It
        computes ``v_obs = aᵀq̇ − ḋ`` with ``ḋ = (d_now − d_prev)/dt``, so across
        a switch it differences the distance to TWO DIFFERENT OBSTACLES: a 9 cm
        step over one 33 ms frame reads as 2.7 m/s of approach, clamped only by
        ``obstacle_velocity_max``. Measured on hardware, ``vobs`` sat at exactly
        the 2.0 m/s clamp while the row holding d_min reported 0.067 m/s. And
        v_obs is not a diagnostic: it enters the row's right-hand side through
        ``k1`` (10.5, so ~19 rad/s² of demanded retreat), scales the retreat
        cap, and drives the outrun/escalation test — that run ended in a
        ``joint_velocity_violation`` reflex.

        None of the three existing guards covers it. The normal-rotation guard
        does not fire when the two obstacles lie in roughly the same direction
        from the control point. The 5-frame median rejects isolated excursions,
        and a switch is not isolated — it persists as long as the new obstacle
        stays nearest. The distance engine's own approach-spike rejection sees
        the step, rate-limits it for one frame and then CONFIRMS it, which is
        the right answer for a distance and exactly the wrong input for a
        finite difference.

        WHAT IS RESET, AND WHY THE BARRIER IS NOT
        -----------------------------------------
        Only the closing-speed state: the residual's (d, t, v) anchor, its
        frame counter, its previous normal and hold counter, the median window,
        and the uncertainty EMA. After the reset ``_obstacle_speed`` sees no
        previous frame, re-anchors on the new body and returns 0.0 — the
        documented "no estimate" value, which contributes nothing and can only
        loosen the barrier relative to a fabricated number, never relative to a
        true one.

        Nothing is lost by that, and this is the point: the TRACKER estimate is
        memoryless (``_obstacle_speed_tracked`` projects the new track's own
        Kalman velocity on n̂ and holds no per-label state), so on a switch to a
        tracked obstacle the correct velocity is available on the very same
        frame. ``v_obs = max(tracker, residual)`` therefore keeps reporting the
        new obstacle's real closing speed while dropping the artefact.

        ``_h_smooth`` is deliberately NOT reset. It is an asymmetric rate limit
        on the barrier itself — closer accepted instantly, recovery limited —
        and both halves are already the conservative answer across a switch: a
        jump to a NEARER obstacle is taken at once, a jump to a farther one is
        ramped instead of being handed over as an instant loosening. Resetting
        it would convert the second case into exactly that loosening.

        THE TWO SIGNALS
        ---------------
        * ``track_id`` — authoritative and free. Ids are never reused, so
          nonzero → different nonzero cannot false-positive. A transition to or
          from 0 is NOT treated as a change: 0 means "no confirmed track behind
          this point", which a single obstacle produces routinely (occlusion,
          the scene guard, a young track), and resetting on every track dropout
          would silence the residual precisely in the case it exists to cover.
        * a jump in ``closest_point_human`` — the fallback that covers the
          untracked case, and the one that would have caught the hardware run,
          where the seven control points that spiked together had no track at
          all. Physical criterion, the same shape as the distance engine's own
          spike rejection: the nearest obstacle point cannot have travelled
          further than the fastest obstacle this filter admits,

              ‖Δp_h‖ > max(jump_min, obstacle_velocity_max · Δt)

          so the bound relaxes honestly when a frame is dropped — Δt capped at
          ``_IDENT_DT_MAX``, past which the previous sample is not a neighbour
          and its anchor is stale anyway. ``jump_min``
          is a floor for short Δt, sized ABOVE the argmin's own patch hopping
          (a hop to a neighbouring patch moves the point ~5 cm, per the residual
          docstring) and below the separation of two distinct obstacles. At the
          2.0 m/s clamp and 33 ms the physical term is 6.7 cm, so the floor is
          what binds at frame rate.

        ``obstacle_velocity_identity_jump <= 0.0`` disables the WHOLE guard,
        both signals, and restores the previous behaviour bit-for-bit.

        Returns False on first sight — there is no previous frame to have
        changed from, and nothing to reset — while still recording the identity.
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
        """Component of the OBSTACLE's velocity along n̂, in m/s, >0 = closing.

        The gap closes at  ḋ = n̂ᵀ(ṗ_robot − ṗ_obs) = aᵀq̇ − v_obs, so the
        obstacle's contribution is the RESIDUAL

            v_obs = aᵀq̇ − ḋ_measured

        Estimated this way, not by differentiating ``closest_point_human``:
        that point is the argmin over depth pixels and the engine's own
        docstring calls it memoryless — it jumps between surface patches frame
        to frame, so its derivative is mostly artefact. ``d`` is the signal the
        engine already conditions, with an asymmetric LPF and an approach-spike
        rejection on top.

        Splitting it this way also puts each half on the clock it deserves:
        aᵀq̇ stays fresh at the QP rate (joint states are fast and clean), while
        only the noisy 30 Hz half is filtered.

        ``stamp`` is the depth frame's CAPTURE time (``_ObstacleSnap.t_cap``),
        not the receipt time it used to be. Δd was being divided by a Δt that
        carried transport and executor-scheduling jitter, so that jitter went
        straight into v_obs — and v_obs now drives three consumers (the k1
        anticipation term, the retreat cap, and the Phase-1 braking term, which
        squares it). Same arithmetic, correct clock.

        THE ROTATION GUARD, AND THE ARTEFACT IT EXISTS FOR
        --------------------------------------------------
        The residual differences two quantities measured along n̂ and assumes n̂
        is THE SAME DIRECTION in both frames. It is not. ``closest_point_human``
        is an argmin over depth pixels, so when it hops to a neighbouring
        surface patch the normal rotates, ``aᵀq̇`` and ``ḋ`` stop referring to
        the same axis, and their difference is not an obstacle velocity — it is
        the projection error of a rotation.

        That error has a sign. ``v_obs`` is clamped to the approaching half and
        then combined with ``max()``, so symmetric rotation noise clamped at
        zero and maximised has a POSITIVE mean: on a stationary obstacle the
        estimator manufactures approach speed rather than averaging to nothing.
        Measured on hardware with a genuinely static obstacle, v_obs went
        0.000 -> 0.085 -> 0.000 -> 0.035 m/s as a square wave, and through
        k1 = 10.5 each of those edges is a ~0.9 rad/s² step in a row that was
        binding on every tick. Two of those edges are the two largest jumps in
        the whole log.

        So: when n̂ has rotated by more than ``obstacle_velocity_normal_rot_max``
        radians since the frame this one is differenced against, the residual is
        DISCARDED and the previous estimate is held. Held, not decayed — the
        estimator does not know the obstacle slowed down, and every quantity on
        this path is held to "may only tighten". The baseline is re-anchored so
        the next clean frame differences against the new geometry.

        Sizing the threshold: with the arm at 0.12 m/s and a 0.2 m gap, honest
        tangential motion turns n̂ by 4 mm / 200 mm = 0.02 rad per 33 ms frame,
        while a hop to a patch 5 cm away turns it by 0.25 rad. 0.15 rad sits an
        order of magnitude above the first and well below the second. 0.0
        disables the guard, which is the bit-identical legacy path.

        This is a HYPOTHESIS about where the artefact comes from, not a measured
        fact — the normal is not in any existing log. ``diag_rot_reject`` counts
        how often it fires precisely so the next hardware run decides.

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
        # HOLD until the anchor is old enough to difference against.
        #
        # `d_dot = Δd/dt` divides a distance that carries a fixed amount of
        # depth noise by this interval, so the noise the QP sees is inversely
        # proportional to it — and dt is set by the PERCEPTION RATE, which is a
        # parameter of the camera profile and not of this estimator. At 30 Hz it
        # was 33 ms, at 84 Hz the builder finds a new frame on every 20 ms
        # rebuild: 1.65x the noise into k1 = 10.5, on the term whose edges this
        # repo has already measured as ~0.9 rad/s² steps in a binding row.
        #
        # Holding the anchor instead of accepting the short interval keeps the
        # derivative's noise gain, the EMA's time constant, the median's window
        # and the rotation hold at the durations they were tuned with, at ANY
        # input rate — and costs nothing in freshness where it matters: `h`
        # itself still uses the newest distance on every rebuild. 0 disables
        # the floor and restores the original per-frame behaviour.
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
        # EMA weight from the TIME CONSTANT when one is configured. The config
        # documents `obstacle_velocity_alpha: 0.7` as "~75 ms at the 30 Hz
        # update", which is a statement about a duration that a per-update
        # weight cannot keep: the same 0.7 is 56 ms once the builder advances 50
        # times a second. alpha = exp(-dt/tau) holds the 75 ms instead.
        a = (ema_alpha_for(self._vres_tau, dt) if self._vres_tau > 0.0
             else self._P.obstacle_velocity_alpha)
        v = a * v_prev + (1.0 - a) * v_raw
        self._obs_vel[lbl] = (d_now, stamp, v)
        return v

    def _frame_id(self, link: str) -> int | None:
        if link not in self._fid_cache:
            self._fid_cache[link] = self._kin.resolve_frame_id(link)
        return self._fid_cache[link]
