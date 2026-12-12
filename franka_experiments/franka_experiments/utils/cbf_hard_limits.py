"""Hard state-limit shielding for the acceleration-level CBF filter (pure numpy).

* :func:`hard_accel_box`: per-joint q̈ bounds keeping BOTH velocity and position inside their limits, the
  intersection of (1) the static authority ±q̈_max, (2) the one-step velocity bound |q̇ + q̈·Δt| ≤ v_cap, (3) a
  position-aware cap v = √(2·η·a·h) near q_min/q_max (h = distance to the limit). With η < 1 riding the braking curve
  never demands more than the static box.
* :func:`apply_slew_limit`: intersect a box with |q̈ − q̈_prev| ≤ Δ; never empty (disjoint boxes pin q̈ to the slew
  edge nearest the safety box: continuity first, the margins absorb the transient).
* :func:`workspace_face_rows`: HOCBF row ingredients for an axis-aligned Cartesian box on one robot point.
"""

from __future__ import annotations

import numpy as np


# ── FR3 position-based joint-velocity envelope ──────────────────────────────
#
# The firmware does NOT enforce a flat |q̇| ≤ q̇_max. Near a position limit the
# admissible speed collapses along
#
#     q̇_max,i(q) = min( q̇_lim,i , max(0, −v_off,i + sqrt(2·a_i·(q_ref,i − q))) )
#
# and it is THIS curve, not the flat limit, that the `joint_velocity_violation`
# reflex applies. The constants are libfranka's own — rate_limiting.h,
# computeUpperLimitsJointVelocity / computeLowerLimitsJointVelocity.
#
# WHY NOT franka_description. ``robots/fr3/joint_limits.yaml`` carries a
# ``position_based_velocity_limits`` block, and ``load_franka_joint_limits``
# reads it. Its ``deceleration_limit`` matches the a_i here EXACTLY, but its
# ``velocity_offset`` is meant to be ADDED where libfranka SUBTRACTS, and the
# implied q_ref is the position limit itself rather than a point inside it.
# Both differences are permissive and they compound: at q4 = −3.024 rad that
# parametrisation admits −1.005 rad/s where the firmware admits −0.138 — 7.3x.
# Every hardware abort in ``franka_logs/2026091[45]_*`` is a joint sitting in
# the band between the two curves, moving SLOWLY and close to an end stop:
#
#   run 20260915_080123  j4  q=−3.0241  q̇=−0.175  firmware −0.138  (1.26x)
#   run 20260915_080040  j6  q=+4.4644  q̇=+0.489  firmware +0.435  (1.12x)
#   run 20260915_075903  j4  q=−3.0249  q̇=−0.143  firmware −0.131  (1.09x)
#   run 20260914_144329  j2  q=−1.5820  q̇=−0.842  firmware −0.841  (1.00x)
#   run 20260914_141401  j4  q=−2.9640  q̇=−0.529  firmware −0.520  (1.02x)
#
# None of them was anywhere near its flat q̇_max (the worst was 0.85 of it), so
# no flat-limit guard could have caught any of them.
#
# Note the curve reaches zero INSIDE the mechanical range — q_ref is −3.0481 on
# joint4 against a −3.0770 limit, 4.5205 on joint6 against 4.6216 — so the last
# ~0.03 / ~0.10 rad of travel admit no motion at all. ``max(0, ·)`` keeps it
# there instead of going imaginary.

FR3_VEL_LIMIT = np.array([2.62, 2.62, 2.62, 2.62, 5.26, 4.18, 5.26])
"""[rad/s] flat per-joint velocity limit (the min(·) branch)."""

FR3_MAX_JOINT_ACCEL = 10.0
"""[rad/s²] the FR3's rated joint acceleration limit, all seven joints.

libfranka's ``kMaxJointAcceleration`` (rate_limiting.h), and the only number the
robot publishes for q̈ — ``joint_limits.yaml`` has no ``acceleration`` field, so
``deceleration_limit`` had been standing in for it. That substitution is exact
in the braking direction (it IS the braking authority) and wrong in the other:
it reads 17 rad/s² on joints 5 and 7, 70% above what the arm can deliver.

Commanding what the arm cannot deliver is not a free optimism. The barrier's
ḧ ≥ −k1ḣ − k0h is written in the q̈ the QP CHOOSES, and holds only insofar as
that q̈ is the one the joints produce; ``trk_err`` in CBFDIAG is the measured
gap, and it reached 18 rad/s² on the run this constant was added for."""

FR3_VEL_OFFSET = np.array([0.30, 0.20, 0.20, 0.30, 0.35, 0.35, 0.35])
"""[rad/s] v_off, SUBTRACTED from the square root — a penalty, not a bonus."""

FR3_VEL_SLOPE = np.array([12.0, 5.17, 7.00, 8.00, 34.0, 11.0, 34.0])
"""2·a_i [rad/s²]; identical to 2× franka_description's deceleration_limit."""

FR3_VEL_Q_REF_UPPER = np.array(
    [2.75010, 1.79180, 2.90650, -0.14580, 2.81010, 4.52050, 3.01960])
"""[rad] q_ref for the upper branch — inside q_max, not equal to it."""

FR3_VEL_Q_REF_LOWER = np.array(
    [-2.75010, -1.79180, -2.90650, -3.04810, -2.81010, 0.54092, -3.01960])
"""[rad] q_ref for the lower branch — inside q_min, not equal to it."""


def fr3_velocity_envelope(q: np.ndarray, margin: float = 1.0):
    """Firmware-admissible ``(q̇_upper, q̇_lower)`` at configuration *q*.

    Args:
        q: (7,) joint positions [rad].
        margin: fraction of the firmware envelope to return, in (0, 1]. Below 1
            the caller bites before the reflex does, which is the whole point of
            having a software guard at all.

    Returns:
        ``(upper, lower)``, both (7,), with ``upper ≥ 0 ≥ lower``. At and beyond
        a reference position the corresponding side is exactly 0 — "this joint
        may not move further that way", which is what the firmware means.
    """
    up = np.minimum(FR3_VEL_LIMIT, np.maximum(
        0.0, -FR3_VEL_OFFSET + np.sqrt(np.maximum(
            0.0, FR3_VEL_SLOPE * (FR3_VEL_Q_REF_UPPER - q)))))
    lo = np.maximum(-FR3_VEL_LIMIT, np.minimum(
        0.0, FR3_VEL_OFFSET - np.sqrt(np.maximum(
            0.0, FR3_VEL_SLOPE * (q - FR3_VEL_Q_REF_LOWER)))))
    return margin * up, margin * lo


def hard_accel_box(
    q: np.ndarray,
    qdot: np.ndarray,
    *,
    acc_lb: np.ndarray,      # (n,) static lower accel bound (< 0)
    acc_ub: np.ndarray,      # (n,) static upper accel bound (> 0)
    qdot_max: np.ndarray,    # (n,) official per-joint |q̇| limit
    v_margin: float,         # fraction of qdot_max actually allowed (e.g. 0.9)
    q_min: np.ndarray,
    q_max: np.ndarray,
    q_margin: float,         # [rad] stay this far from the position limits
    brake_eta: float,        # fraction of decel authority for the braking curve
    dt: float,               # one-step horizon (nominal QP period)
    relax_dt: float | None = None,   # approach horizon; None → dt (legacy)
    clip_to_limits: bool = False,    # keep the box inside [acc_lb, acc_ub]
    firmware_envelope: bool = True,  # also obey the FR3 position-based q̇ limit
    brake_acc: np.ndarray | None = None,  # braking authority; None → min(|lb|,|ub|)
) -> tuple[np.ndarray, np.ndarray]:
    """Per-joint q̈ box enforcing velocity AND position limits. Returns (lb, ub).

    Feasibility guard: when lb > ub (conflicting demands) the box collapses onto lb ("brake away from the lower
    limit"). ``clip_to_limits`` closes the other side: a joint past its braking curve gets lb = (v_lb − q̇)/dt far
    above acc_ub, a box the controller cannot deliver; clipped into the acceleration limits after the guard, the
    demand is everything the joint has. Off = the previous arithmetic.

    ``relax_dt``: below a cap the allowed q̈ is (v_bound − q̇)/relax_dt, acting well before the cap (the one-step form
    engages only in the last q̈_max·dt, too late against the controller's checks); past it the one-step dt applies, so
    braking is never softened. ``None`` = one-step.

    ``firmware_envelope`` (default on) intersects the velocity bound with :func:`fr3_velocity_envelope`, the firmware's
    own curve, which can be tighter than the brake_eta curve built from q_min/q_max.
    """
    # Distance to the (margin-shrunk) position limits, floored at 0 so a
    # config already past the margin yields v_cap = 0 (full stop demand),
    # never a NaN.
    h_up = np.maximum(q_max - q_margin - q, 0.0)
    h_lo = np.maximum(q - q_margin - q_min, 0.0)

    # Decel authority of the braking curve: min of the static bounds scaled by η < 1, or ``brake_acc`` when given
    # (the box is what the QP may COMMAND, the curve what the joint has for STOPPING at a limit).
    base = (np.minimum(np.abs(acc_lb), np.abs(acc_ub)) if brake_acc is None
            else np.asarray(brake_acc, dtype=float))
    a_auth = brake_eta * base

    v_cap = v_margin * qdot_max
    v_ub = np.minimum(v_cap, np.sqrt(2.0 * a_auth * h_up))
    v_lb = np.maximum(-v_cap, -np.sqrt(2.0 * a_auth * h_lo))

    # The firmware's own envelope, on top of ours and under the same margin.
    if firmware_envelope:
        env_up, env_lo = fr3_velocity_envelope(q, margin=v_margin)
        v_ub = np.minimum(v_ub, env_up)
        v_lb = np.maximum(v_lb, env_lo)

    # Approaching a bound → relax_dt (early, gentle). Already past it → dt
    # (one step, full authority). np.where keeps this branch-free and per-joint.
    rdt = dt if relax_dt is None else float(relax_dt)
    dt_ub = np.where(v_ub >= qdot, rdt, dt)
    dt_lb = np.where(v_lb <= qdot, rdt, dt)

    ub = np.minimum(acc_ub, (v_ub - qdot) / dt_ub)
    lb = np.maximum(acc_lb, (v_lb - qdot) / dt_lb)
    ub = np.maximum(ub, lb)          # feasibility guard (priority to lb)
    if clip_to_limits:
        lb = np.minimum(lb, acc_ub)  # never ask for more than the joint has
        ub = np.minimum(ub, acc_ub)
        ub = np.maximum(ub, lb)      # keep the (possibly degenerate) box ordered
    return lb, ub


def position_velocity_accel_box(
    q: np.ndarray,
    qdot: np.ndarray,
    *,
    acc_lb: np.ndarray,
    acc_ub: np.ndarray,
    qdot_max: np.ndarray,
    v_margin: float,
    q_min: np.ndarray,
    q_max: np.ndarray,
    q_margin: float,
    brake_eta: float,
    dt: float,
    relax_dt: float | None = None,
    out_lb: np.ndarray = None,   # (n,) OUTPUT buffer, written in place
    out_ub: np.ndarray,      # (n,) OUTPUT buffer, written in place
    clip_to_limits: bool = False,
    firmware_envelope: bool = True,
    brake_acc: np.ndarray | None = None,
) -> tuple[np.ndarray, np.ndarray]:
    """:func:`hard_accel_box` written into the caller's pre-allocated buffers, with the ``(ratio, bite)`` diagnostics
    the CBFDIAG / VELHI logging reads. Delegates to :func:`hard_accel_box` (one tested braking curve).

    Returns:
        ``(ratio, bite)``: *ratio* = ``|q̇|`` over the bound in the direction of travel (the envelope with
        ``firmware_envelope``, else the flat q̇_max); *bite* = joints whose box was tightened by the position or
        velocity bound rather than the static accel box.
    """
    lb, ub = hard_accel_box(
        q, qdot, acc_lb=acc_lb, acc_ub=acc_ub, qdot_max=qdot_max,
        v_margin=v_margin, q_min=q_min, q_max=q_max, q_margin=q_margin,
        brake_eta=brake_eta, dt=dt, relax_dt=relax_dt, clip_to_limits=clip_to_limits,
        firmware_envelope=firmware_envelope, brake_acc=brake_acc)
    out_lb[:] = lb
    out_ub[:] = ub
    if firmware_envelope:
        # Ratio against the bound that can actually abort the run: the FIRMWARE
        # envelope in the direction of travel, not the flat limit. Same [0, 1]
        # scale, so VELHI / CBFDIAG read unchanged — but on the five recorded
        # aborts the flat ratio peaked at 0.57 while this one crossed 1.0, which
        # is the difference between a diagnostic and a warning.
        env_up, env_lo = fr3_velocity_envelope(q)
        bound = np.where(qdot >= 0.0, env_up, env_lo)
        ratio = np.abs(qdot) / np.maximum(np.abs(bound), 1e-6)
    else:
        ratio = np.abs(qdot) / qdot_max
    bite = (ub < acc_ub - 1e-9) | (lb > acc_lb + 1e-9)
    return ratio, bite


def apply_slew_limit(
    lb: np.ndarray,
    ub: np.ndarray,
    qddot_prev: np.ndarray,
    delta: float,
) -> tuple[np.ndarray, np.ndarray]:
    """Intersect (lb, ub) with the continuity box q̈_prev ± delta (a 50 Hz snapshot can jump the QP solution by more
    than the arm can track). Never empty: disjoint boxes pin the result to the slew edge nearest the safety box, so
    a temporarily unreachable bound is approached at the maximum admissible rate.
    """
    lo_s = qddot_prev - delta
    hi_s = qddot_prev + delta
    lo = np.maximum(lb, lo_s)
    hi = np.minimum(ub, hi_s)

    # Disjoint cases: safety box entirely above / below the slew box.
    above = lb > hi_s                # must accelerate up faster than allowed
    below = ub < lo_s                # must accelerate down faster than allowed
    lo = np.where(above, hi_s, np.where(below, lo_s, lo))
    hi = np.where(above, hi_s, np.where(below, lo_s, hi))
    return lo, hi


# TODO[LEGACY]: used only by test/test_cbf_hard_constraints.py; workspace rows reverted in 4d4d450 | confidence: medium | superseded-by: none | flagged: 2026-09-01
def workspace_face_rows(
    p: np.ndarray,        # (3,) constrained point, world/base frame
    Jp: np.ndarray,       # (3, nv) point Jacobian
    Jpd_qd: np.ndarray,   # (3,)   J̇p @ q̇  (drift term)
    ws_min: np.ndarray,   # (3,)
    ws_max: np.ndarray,   # (3,)
    margin: float,        # [m] barrier zero this far inside each face
    horizon: float,       # [m] emit a row only when h < horizon
) -> list[tuple[np.ndarray, float, float, str]]:
    """HOCBF row ingredients for an axis-aligned Cartesian box: per face, h = distance inside the (margin-shrunk) box;
    only faces with h < horizon yield a row. Returns ``(a_row (nv,), h, jdq, label)`` tuples with the obstacle-row
    semantics a·q̈ + jdq ≥ −k1·(a·q̇) − k0·h.
    """
    rows: list[tuple[np.ndarray, float, float, str]] = []
    axes = ('x', 'y', 'z')
    for k in range(3):
        # Lower face:  h = p_k − ws_min_k − margin,  ḣ = +ṗ_k
        h_lo = float(p[k] - ws_min[k] - margin)
        if h_lo < horizon:
            rows.append((Jp[k].copy(), h_lo, float(Jpd_qd[k]),
                         f'ws:{axes[k]}-'))
        # Upper face:  h = ws_max_k − margin − p_k,  ḣ = −ṗ_k
        h_hi = float(ws_max[k] - margin - p[k])
        if h_hi < horizon:
            rows.append((-Jp[k], h_hi, float(-Jpd_qd[k]),
                         f'ws:{axes[k]}+'))
    return rows


def velocity_accel_box(
    qdot: np.ndarray,
    *,
    acc_lb: np.ndarray,      # (n,) static lower accel bound (< 0)
    acc_ub: np.ndarray,      # (n,) static upper accel bound (> 0)
    qdot_max: np.ndarray,    # (n,) official per-joint |qdot| limit
    v_margin: float,         # fraction of qdot_max actually allowed
    dt: float,               # one-step horizon (nominal QP period)
    out_lb: np.ndarray,      # (n,) OUTPUT buffer, written in place
    out_ub: np.ndarray,      # (n,) OUTPUT buffer, written in place
) -> tuple[np.ndarray, np.ndarray]:
    """Tighten the per-joint q̈ box so |q̇| cannot exceed v_margin*qdot_max after one step:

        qddot_ub = min( +decel,  (+v_margin*qdot_max - qdot)/dt )
        qddot_lb = max( -decel,  (-v_margin*qdot_max - qdot)/dt )

    Only the velocity-increasing direction is curtailed: full braking authority is kept. Superseded in the filter by
    position_velocity_accel_box (adds the position braking curve); kept for callers without position limits.

    Args:
        qdot: (n,) measured joint velocities [rad/s].
        acc_lb, acc_ub: (n,) static acceleration bounds.
        qdot_max: (n,) per-joint velocity limit [rad/s].
        v_margin: fraction of *qdot_max* allowed, in (0, 1].
        dt: one-step horizon [s] (the nominal QP period).
        out_lb, out_ub: (n,) buffers receiving the bounds, written in place.

    Returns:
        ``(ratio, bite)`` diagnostics: ``|q̇| / qdot_max`` per joint, and the joints tightened by the velocity bound.
    """
    vmax   = v_margin * qdot_max
    ub_vel = (vmax - qdot) / dt
    lb_vel = (-vmax - qdot) / dt
    ub = np.minimum(acc_ub, ub_vel)
    lb = np.maximum(acc_lb, lb_vel)
    # Feasibility guard: if already past v_margin*qdot_max by more than one
    # tick's decel authority, the velocity bound would invert the box (lb > ub).
    # Clamp ub UP to lb (NOT lb down — that could exceed -decel and violate the
    # accel limit) → forces qddot = -decel, i.e. hardest legal braking.
    ub = np.maximum(ub, lb)

    ratio = np.abs(qdot) / qdot_max
    bite  = (ub < acc_ub - 1e-9) | (lb > acc_lb + 1e-9)

    out_lb[:] = lb
    out_ub[:] = ub
    return ratio, bite
