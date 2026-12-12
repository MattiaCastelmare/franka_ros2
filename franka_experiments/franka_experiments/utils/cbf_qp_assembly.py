"""The OSQP problem matrices of the acceleration-level CBF filter.

* :func:`build_osqp_A` / :func:`build_osqp_bounds`: ``A = [G ; I]`` and its ``(l, u)``
* :func:`build_row_rhs`: the right-hand side of every row for one QP tick
* :func:`pad_rows_to_block`: row-count quantisation (one OSQP pattern for many n_c)
* :func:`tangential_bias`: nudge the QP target sideways around a close row
* the fallback ladder (:func:`accept_iterate`, :func:`box_only_solve`, :func:`braking_command`)

The rows themselves come from utils.cbf_state_rows; the cost matrix and the solve belong to the node.
"""

from __future__ import annotations

from typing import Optional, Tuple

import numpy as np
import scipy.sparse as sparse

from franka_experiments.utils.cbf_state_rows import G_OBS, G_SC, retreat_cap_rhs


def build_osqp_A(G: Optional[np.ndarray], nv: int,
                 n_slack: int = 1) -> sparse.csc_matrix:
    """Build the native-OSQP constraint matrix ``A = [ G ; I ]``.

    Rows ``0..n_c-1`` are the CBF rows (``[-A | -e_group]``, the slack column of the row's family); the trailing
    ``nv + n_slack`` identity rows carry the box (joint q̈ limits, ``slack >= 0``). The CBF block keeps a FULL dense
    sparsity pattern (explicit zeros included), so ``prob.update(Ax=...)`` stays valid when a Jacobian entry passes
    through zero.

    Args:
        G: ``(n_c, nv + n_slack)`` CBF row block, or ``None`` when ``n_c == 0`` (identity block only).
        nv: Number of joint variables.
        n_slack: Number of slack variables after them (one per constraint FAMILY).

    Returns:
        The CSC constraint matrix, in the row order of :func:`build_osqp_bounds`.
    """
    n_x = nv + n_slack
    box = sparse.identity(n_x, format='csc')
    if G is None:                       # n_c == 0 → box bounds only
        return box
    if G.shape[1] != n_x:
        raise ValueError(
            f'G has {G.shape[1]} columns, expected nv + n_slack = {n_x}')
    n_c  = G.shape[0]
    rows = np.repeat(np.arange(n_c), n_x)
    cols = np.tile(np.arange(n_x), n_c)
    cbf  = sparse.csc_matrix((G.ravel(), (rows, cols)), shape=(n_c, n_x))
    return sparse.vstack([cbf, box], format='csc')


def build_osqp_bounds(
    G: Optional[np.ndarray],
    h_qp: Optional[np.ndarray],
    box_lb: np.ndarray,
    box_ub: np.ndarray,
) -> Tuple[np.ndarray, np.ndarray]:
    """``(l, u)`` for ``l <= A x <= u``: CBF rows one-sided (``-inf <= G x <= h_qp``), then the box.

    Args:
        G: ``(n_c, nv + n_slack)`` CBF row block, or ``None`` when ``n_c == 0``.
        h_qp: ``(n_c,)`` upper bounds of the CBF rows, or ``None``.
        box_lb, box_ub: box bounds, owned by the caller.

    Returns:
        ``(l, u)``; without rows the caller's own box arrays, by reference (no allocation).
    """
    if G is None:
        return box_lb, box_ub
    n_c = G.shape[0]
    l = np.concatenate([np.full(n_c, -np.inf), box_lb])
    u = np.concatenate([h_qp,                  box_ub])
    return l, u


def build_row_rhs(con, qdot, qdot_cbf, *, k0: float, k1: float,
                  retreat_horizon: float, speed_horizon: float,
                  zoned: bool = True):
    """The right-hand side ``h_qp`` of every CBF row, for one QP tick.

    * BARRIER rows (obstacle, self-collision, joint limit, singularity): ``h_qp = k1·ḣ + k0·h̄ + ċ`` with
      ``ḣ = aᵀq̇_cbf − v_obs``; aᵀq̇ is refreshed at the QP rate, ċ and h̄ come from the 50 Hz snapshot. k1 takes the
      lightly smoothed ``qdot_cbf`` (a derivative multiplied straight into the bound).
    * the velocity feedforward ``b_ff`` when the snapshot carries it (None = bit-identical expression).
    * RATE-CAP rows (retreat caps, then speed caps), the TRAILING ``n_cap`` rows: stored negated (upper bounds),
      RHS ``(v_cap − aᵀq̇)/T`` on the RAW q̇. Positive indices: with no speed rows a negative slice would select nothing.

    Args:
        con: the :class:`~franka_experiments.utils.cbf_state_rows.ConstraintSnap`.
        qdot: (nv,) measured joint velocity.
        qdot_cbf: (nv,) smoothed velocity, for the ``k1`` term only.
        k0, k1: class-K gains (fallback when the snapshot carries per-row zone-ladder gains).
        zoned: honour the per-row gains; False forces the scalar expression (the regression compares both).
        retreat_horizon, speed_horizon: [s] enforcement horizons of the two rate-cap families.

    Returns:
        ``(h_qp, (retreat_rate, retreat_cap, link_speed, link_speed_cap))``: the bounds and the four CBFDIAG figures
        of the caps (0.0 when a family has no rows).
    """
    # Per-row gains (zone ladder) or scalars: the same expression either way (numpy broadcasts both).
    kk0, kk1 = k0, k1
    if zoned:
        if getattr(con, 'k0_row', None) is not None:
            kk0 = con.k0_row
        if getattr(con, 'k1_row', None) is not None:
            kk1 = con.k1_row
    h_k0 = con.h_bar
    h_pen = getattr(con, 'h_pen_row', None)
    if h_pen is not None:
        # Bounded depth push: the k0 term sees h̄ no deeper than the floor, so
        # the rest speed v_obs + (k0/k1)·|h̄| exceeds the obstacle's own speed
        # by at most retreat_excess_speed_max. See ConstraintBuilder.
        h_k0 = np.maximum(h_k0, h_pen)
    h_qp = kk1 * (con.A @ qdot_cbf - con.v_obs) + kk0 * h_k0 + con.jdot_qdot
    if con.b_ff is not None:
        h_qp += con.b_ff

    rtr = rtr_cap = spd = spd_cap = 0.0
    if con.n_cap:
        n_c, k, r = con.A.shape[0], con.n_cap, con.n_rtr
        t0 = n_c - k
        rate = -(con.A[t0:] @ qdot)      # aᵀq̇ on the cap rows, >0 = the
                                         # bounded direction of that family
        if r:
            h_qp[t0:t0 + r] = retreat_cap_rhs(con.A[t0:t0 + r], qdot,
                                              con.cap_v[:r], retreat_horizon)
            rtr, rtr_cap = float(np.max(rate[:r])), float(np.min(con.cap_v[:r]))
        if k > r:
            h_qp[t0 + r:] = retreat_cap_rhs(con.A[t0 + r:], qdot,
                                            con.cap_v[r:], speed_horizon)
            spd, spd_cap = float(np.max(rate[r:])), float(np.min(con.cap_v[r:]))
    return h_qp, (rtr, rtr_cap, spd, spd_cap)


# Shape constants of tangential_bias's two blends: the WIDTH of a transition, not a gain (cbf_tangential_gain and
# cbf_tangential_filter_alpha are the tuning knobs).
_TB_BLEND_FRAC = 0.15   # q̈_nom's orthogonal part must reach this fraction of
                        # ‖q̈_nom‖ before it alone drives the bias direction —
                        # below it the qdot fallback is blended in smoothly.
_TB_DRIFT_REF  = 0.05   # [rad/s] orthogonal q̇ magnitude at which the qdot
                        # fallback reaches full confidence. Below it the
                        # fallback is faded toward zero rather than normalised
                        # to a full-scale, noise-driven direction.


def pad_rows_to_block(G: Optional[np.ndarray], h_qp: Optional[np.ndarray],
                      block: int) -> Tuple[Optional[np.ndarray],
                                           Optional[np.ndarray]]:
    """Round the CBF row block up to a multiple of ``block`` with inert rows.

    OSQP's sparsity pattern depends on the ROW COUNT, and n_c changes almost every rebuild: a new ``osqp.OSQP()`` +
    factorization per change starved the executor's IO thread. With blocks, n_c in 33..48 is one pattern, one
    ``setup()``, warm start kept. Padding rows are zero on the joint columns with −1 on the last slack column and
    +inf on the right (``−s <= +inf``): always satisfied, never active.

    Args:
        G: ``(n_c, nv + n_slack)`` row block, or ``None``.
        h_qp: ``(n_c,)`` right-hand side, or ``None``.
        block: quantisation step (``<= 1`` disables).

    Returns:
        ``(G, h_qp)``: the caller's arrays by reference when no padding is needed.
    """
    if G is None or h_qp is None or block <= 1:
        return G, h_qp
    n_c = G.shape[0]
    n_pad = -(-n_c // block) * block         # ceil(n_c / block) * block
    if n_pad == n_c:
        return G, h_qp
    G_out = np.zeros((n_pad, G.shape[1]), dtype=np.float64)
    G_out[:n_c] = G
    G_out[n_c:, -1] = -1.0
    h_out = np.empty(n_pad, dtype=np.float64)
    h_out[:n_c] = h_qp
    h_out[n_c:] = np.inf
    return G_out, h_out


def tangential_bias(qddot_nom: np.ndarray, qdot: np.ndarray, con, *,
                    gain: float, engage_margin: float,
                    max_bias: float = None) -> np.ndarray:
    """The sideways nudge to ADD to q̈_nom, so the QP steers AROUND a close obstacle/self-collision row instead of
    only backing off it.

    The rows stay untouched. With one active row, argmin ‖q̈ − q̈_nom‖ is the projection of q̈_nom onto the row's
    hyperplane: no tangential term, no tangential motion. For each OBSTACLE/SELF-COLLISION row inside
    ``engage_margin`` two sources of "sideways", both orthogonal to â by construction (v − (v·â)â), are blended:
    q̈_nom's own orthogonal component (amplify the existing intent) and, as a fallback, the filtered q̇'s.

    Both blends are SMOOTHSTEPS (a hard switch flipped the bias between unrelated directions on noise): the q̈_nom /
    q̇ blend ramps over ``_TB_BLEND_FRAC · ‖q̈_nom‖``, and the q̇ fallback is weighted by ``‖q̇_perp‖ / _TB_DRIFT_REF``
    clamped to [0, 1]. Rows add up and the total is norm-clamped to ``max_bias``. Stateless: the smoothing across
    ticks is the caller's EMA (cbf_tangential_filter_alpha).

    Args:
        qddot_nom: (nv,) the tracking command the bias is added to.
        qdot: (nv,) the FILTERED joint velocity (``CBFSafetyFilter._qdot_cbf``): it is normalised into a direction.
        con: the :class:`~franka_experiments.utils.cbf_state_rows.ConstraintSnap`.
        gain: multiplier on the tangential term (0 → exact zeros).
        engage_margin: [m] a row contributes only below this barrier value.
        max_bias: [rad/s²] cap on ``‖bias‖`` (``None``/``<= 0``: none).

    Returns:
        (nv,) the bias to add (zeros when nothing is engaged, so an EMA decays cleanly).
    """
    if gain <= 0.0 or con is None or con.A.shape[0] == 0:
        return np.zeros_like(qddot_nom)
    mask = ((con.group == G_OBS) | (con.group == G_SC)) & (con.h_bar < engage_margin)
    idx = np.flatnonzero(mask)
    if idx.size == 0:
        return np.zeros_like(qddot_nom)
    nom_norm = float(np.linalg.norm(qddot_nom))
    if nom_norm < 1e-9:
        return np.zeros_like(qddot_nom)   # no direction to amplify or scale to
    bias = np.zeros_like(qddot_nom)
    for i in idx:
        a = con.A[i]
        a2 = float(a @ a)
        if a2 < 1e-12:
            continue
        a_hat = a / np.sqrt(a2)

        qn_perp = qddot_nom - float(qddot_nom @ a_hat) * a_hat
        qn_perp_norm = float(np.linalg.norm(qn_perp))
        s = float(np.clip(qn_perp_norm / (_TB_BLEND_FRAC * nom_norm), 0.0, 1.0))
        s = s * s * (3.0 - 2.0 * s)                       # smoothstep(s)

        v_perp = qdot - float(qdot @ a_hat) * a_hat
        v_perp_norm = float(np.linalg.norm(v_perp))
        if v_perp_norm > 1e-9:
            conf = float(np.clip(v_perp_norm / _TB_DRIFT_REF, 0.0, 1.0))
            fallback = (v_perp / v_perp_norm) * (conf * nom_norm)
        else:
            fallback = np.zeros_like(qddot_nom)

        perp = s * qn_perp + (1.0 - s) * fallback
        w = float(np.clip((engage_margin - con.h_bar[i]) / engage_margin, 0.0, 1.0))
        bias += w * perp
    bias *= gain
    if max_bias is not None and max_bias > 0.0:
        bias_norm = float(np.linalg.norm(bias))
        if bias_norm > max_bias:
            bias *= max_bias / bias_norm
    return bias


# ═════════════════════════════════════════════════════════════════════════════
#  Never "no solution": the fallback ladder
# ═════════════════════════════════════════════════════════════════════════════
# Every CBF row has a slack, and the hard box is built non-empty (feasibility guard, non-empty slew interval), so the
# QP always HAS a solution; what can fail is OSQP FINDING it within its budget. Then:
#   level 0  the full problem; a SOLVED_INACCURATE iterate is accepted too, clipped into the hard box
#   level 1  the same objective over the box alone (rows dropped this tick): a projection, a few iterations
#   level 2  clip(-k_brake * qdot, lb, ub), no solver
# Levels 1-2 are reported as a safety-chain fault, but both are finite commands inside every hard limit.

OSQP_LEVEL_FULL, OSQP_LEVEL_BOX, OSQP_LEVEL_BRAKE = 0, 1, 2
LEVEL_NAMES = ('full', 'box-only', 'brake')


def accept_iterate(x, status_val: int, box_lb: np.ndarray, box_ub: np.ndarray,
                   nv: int, *, solved: int, inaccurate: int):
    """The decision vector to use from one OSQP solve, or ``None`` (max_iter, infeasible, non-finite: next rung).
    Solved and inaccurate iterates are accepted with the joint block clipped into the hard box.
    """
    if x is None or not np.all(np.isfinite(x)):
        return None
    if status_val not in (solved, inaccurate):
        return None
    # Clip into the hard box in both accepted cases: OSQP meets constraints only to eps_abs, and the box is the one
    # constraint that must hold exactly (the rows are soft).
    y = np.array(x, dtype=np.float64, copy=True)
    np.clip(y[:nv], box_lb[:nv], box_ub[:nv], out=y[:nv])
    return y


def box_only_solve(P_csc, qvec: np.ndarray, box_lb: np.ndarray, box_ub: np.ndarray,
                   *, max_iter: int):
    """Level 1: the same objective over the hard box alone, on a fresh OSQP instance (no state shared with the warm
    start that just failed). Returns the decision vector or ``None``.
    """
    import osqp
    n = qvec.size
    prob = osqp.OSQP()
    prob.setup(P=P_csc, q=qvec, A=sparse.identity(n, format='csc'),
               l=box_lb, u=box_ub, warm_start=False, max_iter=int(max_iter),
               eps_abs=1e-6, eps_rel=1e-6, verbose=False)
    res = prob.solve()
    x = res.x
    if (res.info.status_val not in (osqp.constant('OSQP_SOLVED'),
                                    osqp.constant('OSQP_SOLVED_INACCURATE'))
            or x is None or not np.all(np.isfinite(x))):
        return None
    y = np.array(x, dtype=np.float64, copy=True)
    np.clip(y, box_lb, box_ub, out=y)
    return y


def braking_command(qdot: np.ndarray, acc_lb: np.ndarray, acc_ub: np.ndarray,
                    *, k_brake: float) -> np.ndarray:
    """Level 2: ``clip(-k_brake * qdot, lb, ub)`` — closed form, always finite,
    always inside the box handed in. Pass the TIGHTENED box, not the static
    limits, so the braking step also honours the velocity/position caps."""
    return np.clip(-float(k_brake) * np.asarray(qdot, dtype=np.float64),
                   acc_lb, acc_ub)
