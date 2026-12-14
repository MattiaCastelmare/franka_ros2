"""Task-Preserving Predictive Circulation (TPPC), prototype v0 (R6, opt-in, default off).

v0 is a PREDICTIVE GEOMETRIC DIRECTION-SELECTION method (not yet the rollout-based method). Around the CLOSEST
obstacle control point, driven by the TASK'S OWN FUTURE: the commander publishes a preview of its reference
p_ref(t + tau_k) (``publish_task_preview``) and this module

1. predicts whether the task, carried rigidly to the control point, will come close to the obstacle within the
   preview horizon (obstacle extrapolated with its tracked velocity), and engages only then (``w``);
2. picks the tangent at the control point that leads around the obstacle TOWARD the first preview point that is
   clear of it (shortest way around a sphere lies in span{r_0, r_goal}: t = P_n r_goal / |P_n r_goal|);
3. reshapes the nominal at the control point: the task's own tangential push is never reduced, only raised to the
   circulation demand a_c = k_c (v_c - t^T (v - v_o)); the push INTO the obstacle is removed only while closing and
   only near it; the binormal component, orientation and null space are untouched.

Like go_around this only moves the QP TARGET: no row, margin or box changes, so it cannot loosen a constraint.
The local sphere model (centre = surface point - r_o n) is used for DIRECTION only, never for safety.

Note for v1 (QP row): t ⟂ n in Cartesian space does NOT make the joint rows Jp^T t and Jp^T n orthogonal
(their inner product is t^T Jp Jp^T n, nonzero in general), so a circulation row is not decoupled from the
barrier row in the QP metric; v1 must not rely on that.
"""
from __future__ import annotations

from dataclasses import dataclass
from typing import Optional

import numpy as np

from franka_experiments.utils.go_around import _dls, _smoothstep


@dataclass
class TPPCState:
    t: Optional[np.ndarray] = None        # tangent kept (unit, 3)
    w: float = 0.0                        # rate-limited engagement
    bias: Optional[np.ndarray] = None     # last joint bias (nv)


def parse_preview(data) -> Optional[dict]:
    """Float64MultiArray data [stamp, p_ee(3), K, tau(K), P(3K)] -> dict, or None if malformed."""
    a = np.asarray(data, dtype=np.float64)
    if a.size < 5:
        return None
    K = int(a[4])
    if K < 1 or a.size != 5 + 4 * K:
        return None
    return dict(stamp=float(a[0]), p_ee=a[1:4].copy(), tau=a[5:5 + K].copy(),
                P=a[5 + K:].reshape(K, 3).copy())


def _seg_clearance(a, b, c):
    """(distance from c to segment ab, parameter s* in [0, 1])."""
    d = b - a
    L2 = float(d @ d)
    s = 0.0 if L2 < 1e-12 else float(np.clip((c - a) @ d / L2, 0.0, 1.0))
    return float(np.linalg.norm(a + s * d - c)), s


def predict_conflict(prev: dict, p: np.ndarray, o: np.ndarray, n: np.ndarray, v_o: np.ndarray,
                     r_o: float, offset: float, d_safe: float, h_e: float):
    """Predicted clearance of the task at the control point.

    g_k = p + (P_k - p_ee): the reference's future displacement carried to the CP. c(tau) = o - r_o n + v_o tau.
    m_k = min(clearance of g_k, of the segment g_{k-1} -> g_k when its closest point is interior) - r_o - offset,
    where offset = d_ctr - d makes m at the CP equal the perceived surface gap d (same units as h_bar + d_safe).
    Returns (h_hat = min_k m_k - d_safe, k_star, r_goal = g_exit - c(tau_exit)).
    """
    c0 = o - r_o * n
    G = p + (prev['P'] - prev['p_ee'])
    tau = prev['tau']
    m = np.empty(len(tau))
    a = p
    for k in range(len(tau)):
        ck = c0 + v_o * tau[k]
        dk = float(np.linalg.norm(G[k] - ck))
        ds, s = _seg_clearance(a, G[k], ck)
        if 0.0 < s < 1.0:
            dk = min(dk, ds)
        m[k] = dk - r_o - offset
        a = G[k]
    k_star = int(np.argmin(m))
    h_hat = float(m[k_star]) - d_safe
    k_e = len(tau) - 1
    for k in range(k_star, len(tau)):
        if m[k] - d_safe > h_e:
            k_e = k
            break
    r_goal = G[k_e] - (c0 + v_o * tau[k_e])
    return h_hat, k_star, r_goal


def select_tangent(state: TPPCState, n: np.ndarray, r_goal: Optional[np.ndarray], v_o: np.ndarray,
                   Jp: np.ndarray, v: np.ndarray, h_bar: float, h_commit: float, dt: float,
                   turn_tau: float, eps: float = 0.02):
    """Task-consistent tangent: toward the clear preview point; head-on -> the side the obstacle comes from,
    else the fastest Cartesian direction oriented by the current motion. Near contact (h_bar < h_commit) the kept
    side never flips (it may only turn toward the target)."""
    P = np.eye(3) - np.outer(n, n)
    cand, src = None, 'none'
    if r_goal is not None:
        u = P @ r_goal
        nu = float(np.linalg.norm(u))
        if nu > eps * max(float(np.linalg.norm(r_goal)), 1e-9):
            cand, src = u / nu, 'goal'
    if cand is None:
        u = -(P @ v_o)
        if float(np.linalg.norm(u)) > 0.05:
            cand, src = u / float(np.linalg.norm(u)), 'obstacle'
    if cand is None:
        U, _, _ = np.linalg.svd(P @ Jp)
        u = P @ U[:, 0]
        nu = float(np.linalg.norm(u))
        if nu > 1e-9:
            u /= nu
            cand, src = (u if float(u @ (P @ v)) >= 0.0 else -u), 'fast'
    tp = None
    if state.t is not None:
        tp = P @ state.t
        ntp = float(np.linalg.norm(tp))
        tp = tp / ntp if ntp > 1e-6 else None
    if tp is None:
        tp = cand
    elif cand is not None:
        if not (h_bar < h_commit and float(cand @ tp) <= 0.0):   # committed near contact: never flip
            beta = min(dt / max(turn_tau, 1e-6), 1.0)
            tn = P @ ((1.0 - beta) * tp + beta * cand)
            ntn = float(np.linalg.norm(tn))
            tp = tn / ntn if ntn > 1e-6 else cand
    state.t = tp
    return tp, src


def tppc_step(state: TPPCState, qddot_nom: np.ndarray, qdot: np.ndarray, geom: Optional[tuple],
              prev: Optional[dict], dt: float, *, d_safe: float, r_o: float, h_e: float, h_cut: float,
              h_commit: float, k_c: float, v_c: float, a_max: float, max_bias: float, max_jerk: float,
              damping: float, turn_tau: float, w_rate: float = 4.0, diag: Optional[dict] = None) -> np.ndarray:
    """One QP tick. geom = (h_bar, Jp, n, label, p_cp, o, v_o, offset) of the closest obstacle row, or None.
    prev = parse_preview(...) or None (stale / absent): everything fades out at the rate limits.
    Returns the joint bias to ADD to q̈_nom."""
    nv = qddot_nom.shape[0]
    if state.bias is None:
        state.bias = np.zeros(nv)
    if diag is not None:
        diag.update(w=0.0, h_hat=float('inf'), vt=0.0, src='-')
    ok = geom is not None and prev is not None and np.isfinite(geom[0])
    raw = np.zeros(nv)
    h_hat, r_goal = float('inf'), None
    if ok:
        h_bar, Jp, n, _lbl, p, o, v_o, offset = geom
        n = np.asarray(n, dtype=np.float64)
        n = n / max(float(np.linalg.norm(n)), 1e-12)
        v_o = np.zeros(3) if v_o is None else np.asarray(v_o, dtype=np.float64)
        h_hat, _k, r_goal = predict_conflict(prev, np.asarray(p, float), np.asarray(o, float), n, v_o,
                                             r_o, offset, d_safe, h_e)
    w_target = _smoothstep((h_e - h_hat) / h_e) if (ok and h_e > 0.0) else 0.0
    state.w = float(np.clip(state.w + np.clip(w_target - state.w, -w_rate * dt, w_rate * dt), 0.0, 1.0))
    if state.w <= 0.0:
        state.t = None
    elif ok:
        v = Jp @ qdot
        tp, src = select_tangent(state, n, r_goal, v_o, Jp, v, h_bar, h_commit, dt, turn_tau)
        if tp is not None:
            a_task = Jp @ qddot_nom
            v_rel = v - v_o
            vt = float(tp @ v_rel)
            a_t = float(tp @ a_task)
            a_c = float(np.clip(k_c * (v_c - vt), -a_max, a_max))
            d_t = state.w * (max(a_t, a_c) - a_t)            # never reduces the task's own tangential push
            a_n = float(n @ a_task)
            closing = float(n @ v_rel) < 0.0
            w_n = state.w * _smoothstep((h_cut - h_bar) / h_cut) if h_cut > 0.0 else 0.0
            d_n = -w_n * a_n if (a_n < 0.0 and closing) else 0.0  # inward push removed only near and closing
            raw = _dls(Jp, d_t * tp + d_n * n, damping)
            nb = float(np.linalg.norm(raw))
            if max_bias > 0.0 and nb > max_bias:
                raw *= max_bias / nb
            if diag is not None:
                diag.update(w=state.w, h_hat=h_hat, vt=vt, src=src)
    d = raw - state.bias
    nd = float(np.linalg.norm(d))
    lim = max_jerk * dt
    if nd > lim > 0.0:
        d *= lim / nd
    state.bias = state.bias + d
    return state.bias.copy()


# ── v1 (R6 iteration 3, opt-in `tppc_qp_row: soft`, default 'off' = v0 exactly) ─────────────────────────────
# A SOFT circulation row inside the QP, solved lexicographically with the R4 machinery (wei_circulation's
# priority rule and the filter's second OSQP instance):
#   1. the UNCHANGED baseline QP (with the v0 target) gives q̈_base and the family slacks s*;
#   2. min ½‖q̈ − q̈_tgt‖² + ½ρ s_c² + (baseline slack terms) subject to every baseline row and box, every family
#      slack ≤ s* + tol, the circulation row  t̂ᵀ(J_p q̈ + J̇_p q̇) + s_c ≥ a_req,  s_c ≥ 0,
#      and the NORMAL GUARD  n̂ᵀJ_p q̈ ≥ n̂ᵀJ_p q̈_base  (same CP, same normal as the closest barrier row);
#   3. accepted only if solved, the slack caps hold and the guard holds; else the baseline command.
# Joint-space coupling: t̂ ⟂ n̂ in Cartesian space, but the rows c = J_pᵀt̂ and a_n = J_pᵀn̂ are NOT orthogonal
# in the QP metric (identity on q̈): cᵀa_n = t̂ᵀJ_pJ_pᵀn̂ ≠ 0. The minimum-change correction that satisfies the
# circulation row (∝ c) therefore also changes the CP's normal acceleration by (t̂ᵀJ_pJ_pᵀn̂)·(…). The guard makes
# that coupling unable to reduce the normal (away-from-obstacle) acceleration below the baseline's: circulation
# never trades safety-direction acceleration for tangential motion, and the baseline's retreat is never reduced.
# The coupling cosine kappa = cᵀa_n / (‖c‖‖a_n‖) is reported every tick.
QP_ROW_MODES = ('off', 'soft')
ROW_STATUS = ('inactive', 'satisfied', 'relaxed', 'priority_reject', 'failed', 'base_failed')
RS_INACTIVE, RS_SATISFIED, RS_RELAXED, RS_PRIORITY, RS_FAILED, RS_BASE_FAILED = range(6)
S_C_SATISFIED = 1e-3      # [m/s^2] absolute floor of the 'satisfied' test
S_C_REL = 0.01            # a quadratic soft row always leaves s_c = r / (1 + rho |c|^2) > 0: 'satisfied' means
                          # s_c <= max(S_C_SATISFIED, S_C_REL * requested increase d - c^T q̈_base)


def row_satisfied(s_c: float, d: float, ctq_base: float) -> bool:
    return s_c <= max(S_C_SATISFIED, S_C_REL * max(d - ctq_base, 0.0))


def circulation_row(state: TPPCState, geom: Optional[tuple], jd: Optional[np.ndarray], qdot: np.ndarray, *,
                    k_c: float, v_c: float, a_max: float) -> Optional[dict]:
    """The v1 row for this tick, from the tangent and weight v0 has just updated (state), or None.

    a_req = w · clip(k_c (v_c − t̂ᵀ(v − v_o)), ±a_max): the CP's tangential acceleration relative to the obstacle
    (a_o taken as 0) must reach the circulation demand; when the CP already circulates faster than v_c, a_req < 0
    and the row only limits tangential braking. Row: cᵀq̈ ≥ d with c = J_pᵀt̂, d = a_req − t̂ᵀ(J̇_p q̇).
    """
    if geom is None or state.t is None or state.w <= 0.0 or not np.isfinite(geom[0]):
        return None
    _h, Jp, n, _lbl, _p, _o, v_o, _off = geom
    n = np.asarray(n, dtype=np.float64)
    n = n / max(float(np.linalg.norm(n)), 1e-12)
    t = np.asarray(state.t, dtype=np.float64)
    v_o = np.zeros(3) if v_o is None else np.asarray(v_o, dtype=np.float64)
    vt = float(t @ (Jp @ qdot - v_o))
    a_req = state.w * float(np.clip(k_c * (v_c - vt), -a_max, a_max))
    jdt = float(t @ jd) if jd is not None else 0.0
    c = Jp.T @ t
    a_n = Jp.T @ n
    cn, an = float(np.linalg.norm(c)), float(np.linalg.norm(a_n))
    if cn < 1e-6 or an < 1e-9:
        return None
    return dict(c=c, d=a_req - jdt, a_n=a_n, a_req=a_req, jdt=jdt, vt=vt,
                kappa=float(c @ a_n) / (cn * an), t=t)


def soft_guarded_problem(G, h_qp, c, d, a_n, an_base, box_lb, box_ub, s_base, *, n_slack: int, block: int,
                         tol: float):
    """wei_circulation.soft_problem plus ONE hard guard row a_nᵀq̈ ≥ an_base, written as [−a_n | 0 | 0] x ≤
    −an_base. x = [q̈; s_family; s_c]. Rows: padded baseline, circulation, guard (fixed order -> stable pattern)."""
    from franka_experiments.utils.cbf_qp_assembly import build_osqp_A, build_osqp_bounds, pad_rows_to_block
    nv = c.shape[0]
    Gp, hp = pad_rows_to_block(G, h_qp, block)
    m = Gp.shape[0]
    Gx = np.zeros((m + 2, Gp.shape[1] + 1))
    Gx[:m, :Gp.shape[1]] = Gp
    Gx[m, :nv] = -c
    Gx[m, -1] = -1.0
    Gx[m + 1, :nv] = -a_n
    hx = np.append(hp, [-float(d), -float(an_base)])
    lb = np.append(box_lb, 0.0)
    ub = np.append(box_ub, np.inf)
    cap = np.asarray(s_base, dtype=np.float64)[:n_slack] + float(tol)
    ub[nv:nv + n_slack] = np.minimum(ub[nv:nv + n_slack], np.maximum(cap, 0.0))
    l, u = build_osqp_bounds(Gx, hx, lb, ub)
    return build_osqp_A(Gx, nv, n_slack + 1), l, u, Gx.shape[0]


def task_progress_cos(t: Optional[np.ndarray], prev: Optional[dict]) -> float:
    """cos(t̂, direction of the reference's own motion P_2 − P_1); nan if unavailable. Diagnostic only."""
    if t is None or prev is None or len(prev['P']) < 2:
        return float('nan')
    u = prev['P'][1] - prev['P'][0]
    nu = float(np.linalg.norm(u))
    return float(t @ u) / nu if nu > 1e-9 else float('nan')


# ── v2 (R6 iteration 4, opt-in `tppc_policy: rollout`, default 'geometric' = v0/v1 exactly) ────────────────
# MULTI-POLICY PREDICTIVE CIRCULATION. v0's engagement (predicted task conflict) is kept; v0's geometric tangent
# is REPLACED by a choice among four circumvention policies spanning the obstacle tangent plane,
#     +t1, −t1, +t2, −t2,   t1 = P_n r_goal (or P_n of the task direction), t2 = n̂ × t1,
# each scored by a short numerical rollout of the arm and the obstacle. The chosen direction then drives v0's
# objective reshaping and v1's soft row (v1's normal guard unchanged). Nominal tracking and retreat are NOT
# candidates: they stay with the safety QP (and are modelled inside every rollout as the task term and the
# predicted barrier response). Inputs are the filter's own perception rows, joint state, Jacobian, joint limits
# and the commander's preview: never simulator ground truth.
#
# Rollout model (lightweight, per candidate, H = horizon, N steps): joint state integrated with q̈ = J⁺_DLS a,
# Jacobian frozen at the CP (first-order kinematics p = p0 + J_p Δq), q̈ clipped to the acceleration caps, q̇ to
# the velocity limits, q checked against the position limits; obstacle = v0's sphere model moving with its
# tracked velocity. Cartesian command at the CP each step:
#   a = K_p (g − p) + K_d (v_g − v)                       task (preview mapped to the CP)
#     + v0 reshaping along u_k = P_{n_k} u / |·|          (raise tangential to the circulation demand; cut the
#                                                           inward push while closing and near)
#     + HOCBF response  a_n ≥ −2γ ḣ − γ² h                 (the barrier the safety QP would enforce)
# Cost (lower is better): −progress along the task direction, mean deviation from the reference, clearance
# margin and d_safe-violation penalties, pull-back toward the base axis, saturation / limit violations,
# acceleration changes. Hysteresis: the held policy gets a bonus and may change only after a dwell time,
# except when it is predicted to violate d_safe and another is not.
POLICIES = ('+t1', '-t1', '+t2', '-t2')
V2_KP, V2_KD = 25.0, 10.0              # task-tracking model at the CP (≈ commander gains)
V2_GAMMA = 4.0                         # [1/s] predicted barrier response (HOCBF, both poles at −γ)
V2_W = dict(progress=4.0, dev=2.0, margin=200.0, viol=50.0, pull=4.0, sat=1.0, limit=10.0, smooth=0.002)
V2_MARGIN = 0.05                       # [m] clearance above d_safe below which the margin penalty starts


@dataclass
class TPPCV2State:
    u: Optional[np.ndarray] = None     # held policy direction (world, unit)
    k: int = -1                        # held policy index into POLICIES (for the diagnostic)
    t_sel: float = -1e9                # last selector run
    t_switch: float = -1e9             # last change of policy
    switches: int = 0
    runs: int = 0
    ms_sum: float = 0.0
    ms_max: float = 0.0
    costs: Optional[np.ndarray] = None
    picks: Optional[list] = None       # selections per policy


def candidate_basis(n: np.ndarray, r_goal: Optional[np.ndarray], d_task: Optional[np.ndarray]) -> list:
    P = np.eye(3) - np.outer(n, n)
    t1 = None
    for ref in (r_goal, d_task, np.array([0.0, 0.0, 1.0]), np.array([1.0, 0.0, 0.0])):
        if ref is None:
            continue
        u = P @ ref
        nu = float(np.linalg.norm(u))
        if nu > 1e-3 * max(float(np.linalg.norm(ref)), 1e-9):
            t1 = u / nu
            break
    t2 = np.cross(n, t1)
    t2 /= max(float(np.linalg.norm(t2)), 1e-12)
    return [t1, -t1, t2, -t2]


def _preview_interp(prev: dict, p0: np.ndarray):
    """Reference carried to the CP: (tau grid starting at 0, positions, velocities). g(0) is extrapolated back
    linearly from the first two preview points (the preview starts at tau_1 > 0)."""
    G = p0 + (prev['P'] - prev['p_ee'])
    tau = prev['tau']
    if len(tau) > 1:
        g0 = G[0] - (G[1] - G[0]) * tau[0] / max(tau[1] - tau[0], 1e-6)
    else:
        g0 = G[0]
    tau = np.r_[0.0, tau]
    G = np.vstack([g0, G])
    V = np.gradient(G, tau, axis=0)
    return tau, G, V


def rollout_cost(u: np.ndarray, *, p0, q0, qd0, Jp, c0, v_o, r_o, offset, d_safe, w, ref, d_task,
                 lo, hi, qd_max, q_lo, q_hi, H, N, k_c, v_c, a_max, h_cut, damping) -> tuple:
    """(cost, terms dict) of holding circulation direction u for H seconds (see the block comment)."""
    tau_g, G, V = ref
    dt = H / N
    q, qd = q0.copy(), qd0.copy()
    qdd_prev = None
    h_min, dev, marg, sat, lim, smooth = np.inf, 0.0, 0.0, 0, 0, 0.0
    for k in range(N):
        ts = k * dt
        p = p0 + Jp @ (q - q0)
        v = Jp @ qd
        c = c0 + v_o * ts
        r = p - c
        dist = max(float(np.linalg.norm(r)), 1e-9)
        nk = r / dist
        h = dist - r_o - offset - d_safe
        hd = float(nk @ (v - v_o))
        g = np.array([np.interp(ts, tau_g, G[:, i]) for i in range(3)])
        vg = np.array([np.interp(ts, tau_g, V[:, i]) for i in range(3)])
        dev += float(np.linalg.norm(g - p))
        a = V2_KP * (g - p) + V2_KD * (vg - v)
        uk = u - (u @ nk) * nk
        nu = float(np.linalg.norm(uk))
        if nu > 1e-6:
            uk /= nu
            at = float(uk @ a)
            ac = float(np.clip(k_c * (v_c - float(uk @ (v - v_o))), -a_max, a_max))
            a = a + w * (max(at, ac) - at) * uk
        an = float(nk @ a)
        if an < 0.0 and hd < 0.0 and h_cut > 0.0:
            a = a - w * _smoothstep((h_cut - h) / h_cut) * an * nk
        a_min_n = -2.0 * V2_GAMMA * hd - V2_GAMMA ** 2 * h
        an = float(nk @ a)
        if an < a_min_n:
            a = a + (a_min_n - an) * nk
        qdd = _dls(Jp, a, damping)
        qdd_c = np.clip(qdd, lo, hi)
        sat += int(np.any(qdd_c != qdd))
        if qdd_prev is not None:
            smooth += float(np.linalg.norm(qdd_c - qdd_prev))
        qdd_prev = qdd_c
        qd = qd + qdd_c * dt
        qd_c = np.clip(qd, -qd_max, qd_max)
        sat += int(np.any(qd_c != qd))
        qd = qd_c
        q = q + qd * dt
        lim += int(np.any(q < q_lo) or np.any(q > q_hi))
        p1 = p0 + Jp @ (q - q0)
        h1 = float(np.linalg.norm(p1 - (c0 + v_o * (ts + dt)))) - r_o - offset - d_safe
        h_min = min(h_min, h1)
        marg += max(0.0, V2_MARGIN - h1) ** 2
    pK = p0 + Jp @ (q - q0)
    progress = float((pK - p0) @ d_task) if d_task is not None else 0.0
    pull = max(0.0, float(np.hypot(p0[0], p0[1]) - np.hypot(pK[0], pK[1])))
    terms = dict(progress=progress, dev=dev / N, margin=marg / N, viol=max(0.0, -h_min), pull=pull,
                 sat=sat / (2.0 * N), limit=lim / N, smooth=smooth / N, h_min=h_min)
    W = V2_W
    cost = (-W['progress'] * progress + W['dev'] * terms['dev'] + W['margin'] * terms['margin']
            + W['viol'] * terms['viol'] + W['pull'] * pull + W['sat'] * terms['sat']
            + W['limit'] * terms['limit'] + W['smooth'] * terms['smooth'])
    return cost, terms


def select_policy(v2: TPPCV2State, now: float, cands: list, costs: np.ndarray, viol: np.ndarray, *,
                  hysteresis: float, dwell: float) -> None:
    """Hysteresis + dwell. The held policy is the candidate most aligned with the held direction."""
    if v2.picks is None:
        v2.picks = [0] * len(POLICIES)
    if v2.u is None:
        k_new = int(np.argmin(costs))
    else:
        k_held = int(np.argmax([float(c @ v2.u) for c in cands]))
        adj = costs.copy()
        adj[k_held] -= hysteresis
        k_best = int(np.argmin(adj))
        unsafe = viol[k_held] > 0.0 and np.any(viol <= 0.0)
        if unsafe:
            k_best = int(np.argmin(np.where(viol <= 0.0, costs, np.inf)))
        k_new = k_best if (k_best != k_held and (unsafe or now - v2.t_switch >= dwell)) else k_held
        if k_new != k_held:
            v2.switches += 1
            v2.t_switch = now
    if v2.u is None:
        v2.t_switch = now
    v2.u = cands[k_new].copy()
    v2.k = k_new
    v2.costs = costs
    v2.picks[k_new] += 1


def tppc_step_v2(state: TPPCState, v2: TPPCV2State, qddot_nom: np.ndarray, q: np.ndarray, qdot: np.ndarray,
                 geom: Optional[tuple], prev: Optional[dict], dt: float, now: float, *, lo, hi, qd_max, q_lo,
                 q_hi, period: float, horizon: float, steps: int, hysteresis: float, dwell: float,
                 d_safe: float, r_o: float, h_e: float, h_cut: float, h_commit: float, k_c: float, v_c: float,
                 a_max: float, max_bias: float, max_jerk: float, damping: float, turn_tau: float,
                 w_rate: float = 4.0, diag: Optional[dict] = None) -> np.ndarray:
    """v0's tick (engagement, reshaping, bias limits: same code path and parameters) with the tangent chosen by
    the rollout selector (run every `period` s while engaged). Returns the joint bias to ADD to q̈_nom."""
    import time as _time
    nv = qddot_nom.shape[0]
    if state.bias is None:
        state.bias = np.zeros(nv)
    if diag is not None:
        diag.update(w=0.0, h_hat=float('inf'), vt=0.0, src='-')
    ok = geom is not None and prev is not None and np.isfinite(geom[0])
    raw = np.zeros(nv)
    h_hat, r_goal = float('inf'), None
    if ok:
        h_bar, Jp, n, _lbl, p, o, v_o, offset = geom
        p, o = np.asarray(p, float), np.asarray(o, float)
        n = np.asarray(n, dtype=np.float64)
        n = n / max(float(np.linalg.norm(n)), 1e-12)
        v_o = np.zeros(3) if v_o is None else np.asarray(v_o, dtype=np.float64)
        h_hat, _k, r_goal = predict_conflict(prev, p, o, n, v_o, r_o, offset, d_safe, h_e)
    w_target = _smoothstep((h_e - h_hat) / h_e) if (ok and h_e > 0.0) else 0.0
    state.w = float(np.clip(state.w + np.clip(w_target - state.w, -w_rate * dt, w_rate * dt), 0.0, 1.0))
    if state.w <= 0.0:
        state.t = None
        v2.u, v2.k = None, -1
    elif ok:
        if v2.u is None or now - v2.t_sel >= period:
            t0 = _time.perf_counter()
            ref = _preview_interp(prev, p)
            dg = ref[1][-1] - ref[1][0]
            d_task = dg / float(np.linalg.norm(dg)) if float(np.linalg.norm(dg)) > 1e-6 else None
            cands = candidate_basis(n, r_goal, d_task)
            c0 = o - r_o * n
            res = [rollout_cost(u, p0=p, q0=np.asarray(q, float), qd0=np.asarray(qdot, float), Jp=Jp, c0=c0,
                                v_o=v_o, r_o=r_o, offset=offset, d_safe=d_safe, w=state.w, ref=ref,
                                d_task=d_task, lo=lo, hi=hi, qd_max=qd_max, q_lo=q_lo, q_hi=q_hi, H=horizon,
                                N=steps, k_c=k_c, v_c=v_c, a_max=a_max, h_cut=h_cut, damping=damping)
                   for u in cands]
            costs = np.array([r[0] for r in res])
            viol = np.array([r[1]['viol'] for r in res])
            select_policy(v2, now, cands, costs, viol, hysteresis=hysteresis, dwell=dwell)
            v2.t_sel = now
            ms = (_time.perf_counter() - t0) * 1e3
            v2.runs += 1
            v2.ms_sum += ms
            v2.ms_max = max(v2.ms_max, ms)
        P = np.eye(3) - np.outer(n, n)
        tp = P @ v2.u
        ntp = float(np.linalg.norm(tp))
        if ntp > 1e-3:
            state.t = tp / ntp
        tp = state.t
        if tp is not None:
            v = Jp @ qdot
            a_task = Jp @ qddot_nom
            v_rel = v - v_o
            vt = float(tp @ v_rel)
            a_t = float(tp @ a_task)
            a_c = float(np.clip(k_c * (v_c - vt), -a_max, a_max))
            d_t = state.w * (max(a_t, a_c) - a_t)
            a_n = float(n @ a_task)
            closing = float(n @ v_rel) < 0.0
            w_n = state.w * _smoothstep((h_cut - h_bar) / h_cut) if h_cut > 0.0 else 0.0
            d_n = -w_n * a_n if (a_n < 0.0 and closing) else 0.0
            raw = _dls(Jp, d_t * tp + d_n * n, damping)
            nb = float(np.linalg.norm(raw))
            if max_bias > 0.0 and nb > max_bias:
                raw *= max_bias / nb
            if diag is not None:
                diag.update(w=state.w, h_hat=h_hat, vt=vt, src=POLICIES[v2.k] if v2.k >= 0 else '-')
    d = raw - state.bias
    nd = float(np.linalg.norm(d))
    lim = max_jerk * dt
    if nd > lim > 0.0:
        d *= lim / nd
    state.bias = state.bias + d
    return state.bias.copy()
