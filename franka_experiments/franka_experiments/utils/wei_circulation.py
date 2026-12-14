"""Wei et al. circulation inequality, as a LITERATURE COMPARATOR (experiment/cbf-reactivity, R4, opt-in).

Shiqing Wei et al., "Collision Avoidance for Convex Primitives via Differentiable Optimization Based
High-Order Control Barrier Functions", Sec. VII-B (Algorithm 1, Eq. 37) with the FR3 choices of Sec. VIII-A
(Eq. 43). Record: docs/framework_study/refactoring/R4_WEI_CIRCULATION.md (math, the W/A split, tests).

What is Wei's (W) and what is ours (A), in one place:

* W  c = Phi a_phi with the fixed 7-DOF pairing c = [0, -a3, a2, -a5, a4, -a7, a6] (1-indexed; joint 1
     carries no component), unnormalised, fixed sign. Identical to the paper and to the official code.
* W  a_phi = sum_i w_i a_i, w = softmax(-eta h): the gradient of the log-sum-exp smooth minimum (Eq. 38)
     with respect to the individual barriers, times their q̈-coefficients.
* W  d = d1 (1 - exp(d2 (phi - d3))) + d4 (exp(-(||q̇||/d5)^2) - 1) (Eq. 43), u_e = zeta = 0, so the
     distance to the equilibrium set is ||q̇|| (Eq. 39, joint limits not active).
* A1 the barriers are OUR distance rows h̄_i [m] and a_i = n̂_iᵀJ_i [m/rad] (ConstraintSnap.A, physical,
     never normalised). No scaling-factor geometry.
* A2 the individual safety rows STAY; no aggregate safety row is added.
* A3 only OBSTACLE rows (group G_OBS) enter the aggregate; every other family keeps its rows.
* A4 phi0 = ln(K)/eta, i.e. phi = -(1/eta) ln sum exp(-eta h_i) in [h_min - ln K/eta, h_min], so phi
     vanishes where the individual rows' equilibrium is (h_min = 0) and does not jump when far rows appear.
* A5 units: d_ours(phi, v) = L * d_paper(phi / L, v) and eta_ours = eta / L, with ONE length scale L [m]
     (paper h-unit per metre of gap; derived from the authors' ellipsoids, R4 §3.1). The paper's numbers are
     the parameters; L is the only new constant.
* A6 'hard': the row is hard; an infeasible solve falls back to the unchanged baseline solve and is
     reported as such. 'soft': safety-priority two-solve (baseline first, then the circulation row with its
     own slack and every family slack capped at its baseline value).
* A7 ||c|| below min_norm: the row is not added (status 'degenerate'), never divided by.

Pure functions; the node owns the OSQP instances and the publication.
"""
from __future__ import annotations

from typing import Optional, Tuple

import numpy as np

from franka_experiments.utils.cbf_qp_assembly import (
    build_osqp_A, build_osqp_bounds, pad_rows_to_block)
from franka_experiments.utils.cbf_state_rows import G_OBS, NV

MODES = ('off', 'hard', 'soft')

#: Diagnostic status codes (cbf_circulation_diag 'status').
ST_INACTIVE = 0         # no obstacle row this tick: nothing to circulate around
ST_SOLVED = 1           # circulation solve accepted
ST_DEGENERATE = 2       # ||c|| < min_norm: row not added (A7)
ST_HARD_INFEASIBLE = 3  # 'hard' solve failed -> unchanged baseline solve used (A6, NOT a hard success)
ST_SOFT_FAILED = 4      # 'soft' second solve failed -> baseline command kept
ST_SOFT_PRIORITY = 5    # 'soft' second solve broke a slack cap beyond tolerance -> baseline kept
ST_BASE_FAILED = 6      # 'soft': the baseline itself fell back -> its fallback stands, no second solve
STATUS_NAMES = ('inactive', 'solved', 'degenerate', 'hard_infeasible', 'soft_failed',
                'soft_priority_reject', 'base_failed')

#: OSQP's default eps_abs (both QPs run at OSQP defaults): the slack-cap check allows this much on
#: top of wei_circ_slack_tol, since a box bound is itself only met to the solver tolerance.
SOLVER_TOL = 1e-3
_EXP_CLIP = 50.0        # overflow guard on the activation exponent: d ~ -d1*e^50, non-binding (A7)


# ── C1: the physical coefficients of the obstacle rows ─────────────────────────────────────
def obstacle_rows(A: np.ndarray, h_bar: np.ndarray, group: np.ndarray, n_c: int
                  ) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
    """(A_obs, h_obs, idx): the q̈-coefficients a_i = n̂_iᵀJ_i [m/rad] and barrier values h̄_i [m] of the
    OBSTACLE rows among the first n_c rows. Straight from the snapshot: the same numbers G = [-A | -e]
    carries, never the normalised or padded solver rows."""
    g = np.asarray(group[:n_c])
    idx = np.flatnonzero(g == G_OBS)
    return np.asarray(A[idx], dtype=np.float64), np.asarray(h_bar[idx], dtype=np.float64), idx


# ── C2: Wei's fixed skew-symmetric direction ────────────────────────────────────────────────
def wei_direction(a: np.ndarray) -> np.ndarray:
    """c = Phi a = [0, -a[2], a[1], -a[4], a[3], -a[6], a[5]] (0-indexed), Sec. VIII-A / official code.
    cᵀa = 0 identically; joint 1 (index 0) carries no circulation component."""
    a = np.asarray(a, dtype=np.float64)
    return np.array([0.0, -a[2], a[1], -a[4], a[3], -a[6], a[5]])


#: Phi as a matrix (c = PHI @ a), for tests and documentation. Skew-symmetric, rank 6.
PHI = np.zeros((NV, NV))
for _i, _j in ((1, 2), (3, 4), (5, 6)):
    PHI[_i, _j], PHI[_j, _i] = -1.0, 1.0


# ── C3: the activation d, after the unit conversion ─────────────────────────────────────────
def activation(phi: float, qdot_norm: float, *, L: float, d1: float, d2: float, d3: float,
               d4: float, d5: float) -> float:
    """d [m/s²] = L * d_paper(phi/L, ||q̇||), d_paper = d1(1 - e^{d2(x - d3)}) + d4(e^{-(v/d5)²} - 1).

    phi [m], qdot_norm [rad/s]. Monotone decreasing in phi and in ||q̇||; d(0, 0) = L d1 (1 - e^{-d2 d3}) > 0.
    The exponent is clipped at _EXP_CLIP (overflow guard only: d is then hugely negative = non-binding)."""
    x = float(phi) / L
    e = min(d2 * (x - d3), _EXP_CLIP)
    d_paper = -d1 * np.expm1(e) + d4 * np.expm1(-(float(qdot_norm) / d5) ** 2)
    return float(L * d_paper)


# ── C4/C5: the smooth-min aggregate (single row = K = 1) ────────────────────────────────────
def aggregate(A_obs: np.ndarray, h_obs: np.ndarray, *, eta: float, L: float
              ) -> Tuple[float, np.ndarray, np.ndarray]:
    """(phi [m], a_phi [m/rad], w): phi = -(1/eta') ln sum exp(-eta' h_i), eta' = eta / L (A4, A5),
    evaluated with the h_min shift (no overflow for any eta'·h); w = softmax(-eta' h) = dphi/dh_i;
    a_phi = wᵀA_obs. K = 1 gives phi = h, a_phi = a exactly."""
    h = np.asarray(h_obs, dtype=np.float64)
    if h.size == 0:
        raise ValueError('aggregate needs at least one obstacle row')
    if not np.all(np.isfinite(h)):
        raise ValueError('non-finite barrier value')
    et = float(eta) / float(L)
    hmin = float(h.min())
    z = np.exp(-et * (h - hmin))            # in (0, 1], the minimum's term is exactly 1
    s = float(z.sum())
    phi = hmin - np.log(s) / et
    w = z / s
    return float(phi), w @ np.asarray(A_obs, dtype=np.float64), w


def circulation_row(A: np.ndarray, h_bar: np.ndarray, group: np.ndarray, n_c: int,
                    qdot: np.ndarray, P) -> dict:
    """Everything the QP needs from this tick, plus diagnostics. P: the node's parameter namespace."""
    A_obs, h_obs, idx = obstacle_rows(A, h_bar, group, n_c)
    out = dict(n_obs=int(idx.size), phi=np.nan, h_min=np.nan, d=np.nan, c=None, a_phi=None,
               c_norm=0.0, a_norm=0.0, orth=np.nan, w_max=np.nan, i_max=-1, status=ST_INACTIVE)
    if idx.size == 0:
        return out
    L = float(P.wei_circ_length_scale)
    phi, a_phi, w = aggregate(A_obs, h_obs, eta=P.wei_circ_eta, L=L)
    c = wei_direction(a_phi)
    cn, an = float(np.linalg.norm(c)), float(np.linalg.norm(a_phi))
    d = activation(phi, float(np.linalg.norm(qdot)), L=L, d1=P.wei_circ_d1, d2=P.wei_circ_d2,
                   d3=P.wei_circ_d3, d4=P.wei_circ_d4, d5=P.wei_circ_d5)
    k = int(np.argmax(w))
    out.update(phi=phi, h_min=float(h_obs.min()), d=d, c=c, a_phi=a_phi, c_norm=cn, a_norm=an,
               orth=float(c @ a_phi) / max(cn * an, 1e-300), w_max=float(w[k]), i_max=int(idx[k]),
               status=ST_DEGENERATE if cn < float(P.wei_circ_min_norm) else ST_SOLVED)
    return out


# ── QP problems (the same P, q, box, rows and solver settings as the baseline) ──────────────
def hard_problem(G: np.ndarray, h_qp: np.ndarray, c: np.ndarray, d: float, box_lb: np.ndarray,
                 box_ub: np.ndarray, *, n_slack: int, block: int):
    """(A_csc, l, u, n_rows) of the baseline problem plus ONE hard row cᵀq̈ >= d, written in the
    baseline's own convention G x <= h as [-c | 0] x <= -d. Padded exactly like the baseline, the
    circulation row LAST, so the sparsity pattern changes only when the baseline's would."""
    Gp, hp = pad_rows_to_block(G, h_qp, block)
    row = np.zeros((1, Gp.shape[1]))
    row[0, :NV] = -c
    Gc = np.vstack([Gp, row])
    hc = np.append(hp, -float(d))
    l, u = build_osqp_bounds(Gc, hc, box_lb, box_ub)
    return build_osqp_A(Gc, NV, n_slack), l, u, Gc.shape[0]


def soft_problem(G: np.ndarray, h_qp: np.ndarray, c: np.ndarray, d: float, box_lb: np.ndarray,
                 box_ub: np.ndarray, s_base: np.ndarray, *, n_slack: int, block: int, tol: float):
    """(A_csc, l, u, n_rows) over x = [q̈; s_family; s_c]: the baseline rows with a zero s_c column, the
    row cᵀq̈ + s_c >= d as [-c | 0 | -1] x <= -d, s_c >= 0, and every family slack capped at
    min(its own bound, s_base_g + tol) — no family may relax more than the baseline did (A6)."""
    Gp, hp = pad_rows_to_block(G, h_qp, block)
    m = Gp.shape[0]
    Gx = np.zeros((m + 1, Gp.shape[1] + 1))
    Gx[:m, :Gp.shape[1]] = Gp
    Gx[m, :NV] = -c
    Gx[m, -1] = -1.0
    hx = np.append(hp, -float(d))
    lb = np.append(box_lb, 0.0)
    ub = np.append(box_ub, np.inf)
    cap = np.asarray(s_base, dtype=np.float64)[:n_slack] + float(tol)
    ub[NV:NV + n_slack] = np.minimum(ub[NV:NV + n_slack], np.maximum(cap, 0.0))
    l, u = build_osqp_bounds(Gx, hx, lb, ub)
    return build_osqp_A(Gx, NV, n_slack + 1), l, u, Gx.shape[0]


def soft_objective(P_csc, qvec: np.ndarray, rho_c: float):
    """The baseline objective with one more diagonal entry rho_c for s_c (½ρ_c s_c²), q extended by 0."""
    import scipy.sparse as sparse
    return (sparse.block_diag([P_csc, sparse.csc_matrix([[float(rho_c)]])], format='csc'),
            np.append(qvec, 0.0))


def priority_ok(s_new: np.ndarray, s_base: np.ndarray, *, tol: float, solver_tol: float) -> bool:
    """True when no family slack exceeds its baseline value by more than tol + solver_tol."""
    return bool(np.all(np.asarray(s_new) <= np.asarray(s_base) + float(tol) + float(solver_tol)))


#: Layout of /NS_1/cbf_circulation_diag (one row per QP tick with the mode on).
DIAG_FIELDS = ('t', 'mode', 'status', 'n_obs', 'phi', 'h_min', 'd', 'c_norm', 'a_norm', 'orth',
               'w_max', 'i_max', 'qdot_norm', 'ctq', 'residual', 's_c', 'ctq_base', 'slack_obs_base',
               'slack_obs', 'slack_max_base', 'slack_max', 'solve_ms_circ', 'iters_circ')


def diag_row(t: float, mode: int, info: dict, qdot_norm: float, ctq: float, s_c: float,
             ctq_base: float, s_base: Optional[np.ndarray], s_out: Optional[np.ndarray],
             solve_ms: float, iters: int) -> list:
    nan = float('nan')
    sb = s_base if s_base is not None else None
    so = s_out if s_out is not None else None
    return [t, float(mode), float(info['status']), float(info['n_obs']), info['phi'], info['h_min'],
            info['d'], info['c_norm'], info['a_norm'], info['orth'], info['w_max'], float(info['i_max']),
            qdot_norm, ctq, (ctq - info['d']) if np.isfinite(info['d']) else nan, s_c, ctq_base,
            float(sb[G_OBS]) if sb is not None else nan, float(so[G_OBS]) if so is not None else nan,
            float(np.max(sb)) if sb is not None else nan, float(np.max(so)) if so is not None else nan,
            solve_ms, float(iters)]
