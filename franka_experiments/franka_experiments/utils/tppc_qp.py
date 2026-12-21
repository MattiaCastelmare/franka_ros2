"""TPPC v3 / v4 / v5: circulation INSIDE the single safety QP (EXPERIMENTAL, opt-in, default off).

TPPC unified campaign (docs/framework_study/campaigns/tppc_unified_20261218/CAMPAIGN_PLAN.md). Selected by
``tppc_formulation`` (default 'bias' = v0 / v1 / v2 exactly as before). With 'row' (v3), 'objective' (v4) or
'row_task' (v5) NO joint bias is added to q̈_nom: the QP target is the nominal, and circulation enters the QP itself.

Common to all three (identical to v0, same functions and parameters): the engagement weight w (predicted task
conflict over the commander's preview, smoothstep, rate limit w_rate) and, for v3 / v4, the tangent t̂ (v0's
``select_tangent``: goal side, commit rule, turn-rate blending).

Relative tangential dynamics at the control point p (Cartesian, not only the mapped J_p q̈):
    v_t = t̂ᵀ(J_p q̇ − v_o),     v̇_t = t̂ᵀ(J_p q̈ + J̇_p q̇ − a_o) + ṫᵀ(J_p q̇ − v_o).
Frozen direction (ṫ = 0) and constant obstacle velocity (a_o = 0, the REF's obstacle-acceleration compensation is
off) give v̇_t ≈ cᵀq̈ + t̂ᵀJ̇_p q̇ with c = J_pᵀt̂. The desired first-order convergence of v_t to v_c is
    a_des = clip(k_c (v_c − v_t), −a_max, a_max),      residual  e(q̈) = cᵀq̈ − r,   r = a_des − t̂ᵀJ̇_p q̇.

v3 (row): one soft row  √w (cᵀq̈ − r) + s_c ≥ 0,  s_c ≥ 0,  cost ½ρ_c s_c²  (ρ_c constant).
    At the optimum s_c = √w·max(0, r − cᵀq̈), so the price is ½ w ρ_c max(0, r − cᵀq̈)²: a squared HINGE of the
    residual, weighted by w. w = 0 makes the row 0·q̈ + s_c ≥ 0, satisfied by s_c = 0 at zero cost: EXACT
    deactivation, fixed sparsity pattern (the row and the column are always allocated).
v4 (objective): ½ λ_c w (cᵀq̈ − r)²  added to the objective, i.e. P_qq = I + λ_c w ccᵀ, q_q = −q̈_nom − λ_c w r c
    (OSQP ½xᵀPx + qᵀx). Two-sided: it also pulls cᵀq̈ DOWN when the target is exceeded. No extra variable.
    With λ_c = ρ_c, v3 and v4 have the same objective on {cᵀq̈ ≤ r} and differ only above the target.
v5 (row_task): v3's row with a task-aware tangent (``select_task_tangent``, below).
"""
from __future__ import annotations

from dataclasses import dataclass, field
from typing import Optional

import numpy as np
import scipy.sparse as sparse

from franka_experiments.utils.go_around import _smoothstep
from franka_experiments.utils.tppc import TPPCState, predict_conflict, select_tangent

FORMULATIONS = ('bias', 'row', 'objective', 'row_task')
VERSION = {'bias': 'v0', 'row': 'v3', 'objective': 'v4', 'row_task': 'v5'}

# v5 selector constants (fixed before any run; CAMPAIGN_PLAN.md §5.3). Dimensionless cost terms.
V5_W = dict(progress=1.0, lateral=1.0, effort=0.25, clearance=4.0, switch=0.3)
V5_CANDIDATES = ('rejoin', 'forward', '+binormal', '-binormal')


ACTIVATIONS = ('predictive', 'reactive')


def current_gap(geom: tuple) -> float:
    """The perceived surface gap d̂ of the TPPC control point NOW: ‖p − o‖ − offset (offset = d_centre − d̂, the
    capsule radius plus perception's mask margin; tppc_geom). The same quantity predict_conflict reproduces at the
    control point, so h_now = d̂ − d_safe and ĥ speak the same units."""
    _h_bar, _Jp, _n, _lbl, p, o, _v_o, offset = geom
    return float(np.linalg.norm(np.asarray(p, float) - np.asarray(o, float))) - float(offset)


def engage(state: TPPCState, geom: Optional[tuple], prev: Optional[dict], dt: float, *, d_safe: float, r_o: float,
           h_e: float, w_rate: float = 4.0, activation: str = 'predictive', diag: Optional[dict] = None):
    """v0's engagement, verbatim (tppc.tppc_step lines 'ok' .. 'state.w'): updates state.w (and clears state.t at
    w = 0). Returns (ok, h_hat, k_star, r_goal, n_unit, v_o).

    activation (final campaign, 2026-12-19; default 'predictive' = exactly v0's):
      'predictive'  w_target = smoothstep((h_e − ĥ)/h_e),     ĥ = min over the task preview of the predicted gap − d_safe
      'reactive'    w_target = smoothstep((h_e − h_now)/h_e), h_now = d̂(t) − d_safe, the CURRENT perceived gap
    Only the barrier value fed to the smoothstep differs. The preview is still read in both modes: r_goal (hence the
    tangent), the smoothstep, h_e, the rate limit and every other quantity are identical. The returned h_hat is the
    value that drove w; diag (optional) receives both h_pred and h_now."""
    ok = geom is not None and prev is not None and np.isfinite(geom[0])
    h_hat, k_star, r_goal, n, v_o = float('inf'), -1, None, None, None
    if ok:
        _h_bar, _Jp, n, _lbl, p, o, v_o, offset = geom
        n = np.asarray(n, dtype=np.float64)
        n = n / max(float(np.linalg.norm(n)), 1e-12)
        v_o = np.zeros(3) if v_o is None else np.asarray(v_o, dtype=np.float64)
        h_hat, k_star, r_goal = predict_conflict(prev, np.asarray(p, float), np.asarray(o, float), n, v_o,
                                                 r_o, offset, d_safe, h_e)
        if activation != 'predictive' or diag is not None:
            h_now = current_gap(geom) - d_safe
            if diag is not None:
                diag.update(h_pred=float(h_hat), h_now=float(h_now))
            if activation == 'reactive':
                h_hat = h_now
            elif activation != 'predictive':
                raise ValueError(f'activation must be one of {ACTIVATIONS}')
    w_target = _smoothstep((h_e - h_hat) / h_e) if (ok and h_e > 0.0) else 0.0
    state.w = float(np.clip(state.w + np.clip(w_target - state.w, -w_rate * dt, w_rate * dt), 0.0, 1.0))
    if state.w <= 0.0:
        state.t = None
    return ok, h_hat, k_star, r_goal, n, v_o


def circulation_terms(t: np.ndarray, Jp: np.ndarray, qdot: np.ndarray, v_o: np.ndarray,
                      jd: Optional[np.ndarray], *, k_c: float, v_c: float, a_max: float) -> dict:
    """c = J_pᵀt̂, v_t, a_des, t̂ᵀJ̇_p q̇ and r = a_des − t̂ᵀJ̇_p q̇ (residual e = cᵀq̈ − r)."""
    t = np.asarray(t, dtype=np.float64)
    vt = float(t @ (Jp @ qdot - v_o))
    a_des = float(np.clip(k_c * (v_c - vt), -a_max, a_max))
    jdt = float(t @ jd) if jd is not None else 0.0
    c = Jp.T @ t
    return dict(c=c, vt=vt, a_des=a_des, jdt=jdt, r=a_des - jdt, c_norm=float(np.linalg.norm(c)))


# ── v3 / v5: the scaled soft row ─────────────────────────────────────────────────────────────────────────────
def row_coeffs(c: np.ndarray, r: float, w: float):
    """(a, b) of the row aᵀq̈ + s_c ≥ b, written for OSQP as  −aᵀq̈ − s_c ≤ −b:  a = √w c, b = √w r."""
    sw = float(np.sqrt(max(w, 0.0)))
    return sw * np.asarray(c, dtype=np.float64), sw * float(r)


def augment_row(Gp: Optional[np.ndarray], hp: Optional[np.ndarray], nx: int, nv: int,
                a: Optional[np.ndarray], b: Optional[float]):
    """Append the circulation column and row to the (padded) family block. a None = inactive: −s_c ≤ +inf
    (inert, like a padding row). Always one more row and one more column, so the pattern only depends on the
    family row count."""
    m = 0 if Gp is None else Gp.shape[0]
    G2 = np.zeros((m + 1, nx + 1))
    if m:
        G2[:m, :nx] = Gp
    G2[m, -1] = -1.0
    h2 = np.empty(m + 1)
    if m:
        h2[:m] = hp
    if a is None:
        h2[m] = np.inf
    else:
        G2[m, :nv] = -a
        h2[m] = -float(b)
    return G2, h2


def objective_row(P_csc, qvec: np.ndarray, rho_c: float):
    """The family objective with one more diagonal entry ρ_c for s_c, q extended by 0."""
    return (sparse.block_diag([P_csc, sparse.csc_matrix([[float(rho_c)]])], format='csc'),
            np.append(qvec, 0.0))


# ── v4: the rank-one Hessian ─────────────────────────────────────────────────────────────────────────────────
def dense_triu_template(P_diag: np.ndarray, nv: int) -> sparse.csc_matrix:
    """Upper-triangular CSC with a FULL nv×nv upper block on q̈ (explicit zeros kept) and the diagonal elsewhere:
    the pattern every v4 tick shares, so OSQP's update(Px=…) never needs a new setup."""
    n = len(P_diag)
    indptr, indices, data = [0], [], []
    for j in range(n):
        rows = list(range(j + 1)) if j < nv else [j]
        indices += rows
        data += [float(P_diag[j]) if i == j else 0.0 for i in rows]
        indptr.append(len(indices))
    return sparse.csc_matrix((np.array(data), np.array(indices), np.array(indptr)), shape=(n, n))


def objective_hessian_data(template: sparse.csc_matrix, nv: int, c: np.ndarray, lam_w: float) -> np.ndarray:
    """Px for the template: P_qq = I + λw ccᵀ (upper triangle, column-major), other entries unchanged."""
    data = template.data.copy()
    k = 0
    for j in range(nv):
        for i in range(j + 1):
            data[k] = (1.0 if i == j else 0.0) + lam_w * float(c[i]) * float(c[j])
            k += 1
    return data


def objective_linear(qvec: np.ndarray, nv: int, c: np.ndarray, r: float, lam_w: float) -> np.ndarray:
    """q with q_q = −q̈_nom − λw r c (qvec already holds −q̈_nom)."""
    q = qvec.copy()
    q[:nv] -= lam_w * float(r) * np.asarray(c, dtype=np.float64)
    return q


# ── v5: task-aware predictive tangent ────────────────────────────────────────────────────────────────────────
@dataclass
class V5State:
    u: Optional[np.ndarray] = None           # last selected direction (unit, world)
    k: int = -1
    switches: int = 0
    picks: list = field(default_factory=lambda: [0] * len(V5_CANDIDATES))
    last: Optional[dict] = None              # diagnostic of the last evaluation


def task_direction(prev: dict) -> Optional[np.ndarray]:
    """Unit direction of the reference's own motion over the first preview interval (local path tangent)."""
    if prev is None or len(prev['P']) < 2:
        return None
    u = prev['P'][1] - prev['P'][0]
    nu = float(np.linalg.norm(u))
    return u / nu if nu > 1e-9 else None


def candidates(n: np.ndarray, r_goal: Optional[np.ndarray], d_task: Optional[np.ndarray]) -> list:
    """[(name, unit u or None)] in the tangent plane P_n = I − n̂n̂ᵀ."""
    P = np.eye(3) - np.outer(n, n)

    def unit(v):
        if v is None:
            return None
        u = P @ v
        nu = float(np.linalg.norm(u))
        return u / nu if nu > 1e-3 * max(float(np.linalg.norm(v)), 1e-9) else None
    u_r, u_f = unit(r_goal), unit(d_task)
    base = u_f if u_f is not None else u_r
    b = None
    if base is not None:
        b = np.cross(n, base)
        nb = float(np.linalg.norm(b))
        b = b / nb if nb > 1e-9 else None
    return [('rejoin', u_r), ('forward', u_f), ('+binormal', b), ('-binormal', None if b is None else -b)]


def score(u: np.ndarray, *, Jp: np.ndarray, Jee: np.ndarray, d_task: Optional[np.ndarray], n: np.ndarray,
          G: np.ndarray, tau: np.ndarray, c0: np.ndarray, v_o: np.ndarray, r_o: float, offset: float,
          d_safe: float, h_m: float, v_c: float, t_prev: Optional[np.ndarray]) -> tuple:
    """Cost of circulating along u (lower is better), and its terms.

    The QP realises a demand on the row cᵀq̈ ≥ … with the minimum-norm change Δq̈ = c/‖c‖² per unit tangential
    acceleration (c = J_pᵀu; no other row active). That change moves
      the control point by  w_u = J_p c/‖c‖²   (tangential component 1, plus a normal/binormal side effect),
      the END-EFFECTOR by   e_u = J_ee c/‖c‖²  (the task's own point; differs from the CP's motion).
    progress  = d̂ᵀe_u                     task advance induced at the EE (local path tangent d̂: no reward for
                                          cutting to a distant point, a chord has less tangent projection)
    lateral   = ‖(I − d̂d̂ᵀ) e_u‖           EE motion off the path (shortcut inward or detour outward alike)
    effort    = σ̄/‖c‖ − 1                 realisability: joint effort per unit tangential acceleration, relative
                                          to the CP's mean singular value σ̄ = ‖J_p‖_F/√3
    clearance = mean_k max(0, h_m − m_k)²/h_m²,  m_k = ‖G_k + v_c τ_k w_u − (c0 + v_o τ_k)‖ − r_o − offset − d_safe
                                          (preview carried to the CP, displaced along the realised direction at
                                          the circulation speed; obstacle at constant tracked velocity)
    switch    = (1 − uᵀt_prev)/2          temporal consistency (0 when unchanged, 1 when reversed)
    """
    c = Jp.T @ u
    cc = float(c @ c)
    if cc < 1e-10:
        return np.inf, dict(degenerate=True)
    dq = c / cc
    w_u = Jp @ dq
    e_u = Jee @ dq
    if d_task is not None:
        prog = float(d_task @ e_u)
        lat = float(np.linalg.norm(e_u - prog * d_task))
    else:
        prog, lat = 0.0, float(np.linalg.norm(e_u))
    sig = float(np.linalg.norm(Jp)) / np.sqrt(3.0)
    eff = sig / np.sqrt(cc) - 1.0
    P = G + (v_c * tau)[:, None] * w_u[None, :]
    C = c0[None, :] + tau[:, None] * v_o[None, :]
    m = np.linalg.norm(P - C, axis=1) - r_o - offset - d_safe
    clr = float(np.mean(np.maximum(0.0, h_m - m) ** 2)) / max(h_m * h_m, 1e-12)
    sw = 0.0 if t_prev is None else 0.5 * (1.0 - float(u @ t_prev))
    W = V5_W
    J = -W['progress'] * prog + W['lateral'] * lat + W['effort'] * eff + W['clearance'] * clr + W['switch'] * sw
    return J, dict(progress=prog, lateral=lat, effort=eff, clearance=clr, switch=sw, m_min=float(np.min(m)),
                   normal_side=float(n @ w_u))


def select_task_tangent(v5: V5State, state: TPPCState, geom: tuple, prev: dict, r_goal: Optional[np.ndarray],
                        Jee: np.ndarray, qdot: np.ndarray, dt: float, *, d_safe: float, r_o: float, h_e: float,
                        h_commit: float, v_c: float, turn_tau: float):
    """v5: score the candidates, then hand the winner to v0's select_tangent as its target (so the commit rule
    near contact and the turn-rate blending are v0's, unchanged). Returns (t̂ or None, name)."""
    h_bar, Jp, n, _lbl, p, o, v_o, offset = geom
    n = np.asarray(n, dtype=np.float64)
    n = n / max(float(np.linalg.norm(n)), 1e-12)
    v_o = np.zeros(3) if v_o is None else np.asarray(v_o, dtype=np.float64)
    p = np.asarray(p, dtype=np.float64)
    d_task = task_direction(prev)
    G = p + (prev['P'] - prev['p_ee'])
    tau = np.asarray(prev['tau'], dtype=np.float64)
    c0 = np.asarray(o, dtype=np.float64) - r_o * n
    t_prev = state.t
    best, costs, terms = -1, [], []
    for k, (_name, u) in enumerate(candidates(n, r_goal, d_task)):
        if u is None:
            costs.append(np.inf); terms.append(None)
            continue
        J, tr = score(u, Jp=Jp, Jee=Jee, d_task=d_task, n=n, G=G, tau=tau, c0=c0, v_o=v_o, r_o=r_o,
                      offset=offset, d_safe=d_safe, h_m=h_e, v_c=v_c, t_prev=t_prev)
        costs.append(J); terms.append(tr)
    costs = np.asarray(costs)
    if not np.any(np.isfinite(costs)):
        v5.last = dict(costs=costs, k=-1)
        return select_tangent(state, n, r_goal, v_o, Jp, Jp @ qdot, h_bar, h_commit, dt, turn_tau)[0], 'fallback'
    best = int(np.argmin(costs))
    u_best = candidates(n, r_goal, d_task)[best][1]
    if v5.k >= 0 and best != v5.k:
        v5.switches += 1
    v5.k, v5.u = best, u_best.copy()
    v5.picks[best] += 1
    v5.last = dict(costs=costs, k=best, terms=terms[best])
    tp, _src = select_tangent(state, n, u_best, v_o, Jp, Jp @ qdot, h_bar, h_commit, dt, turn_tau)
    return tp, V5_CANDIDATES[best]
