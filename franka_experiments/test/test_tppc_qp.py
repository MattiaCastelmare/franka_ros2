"""TPPC v3 / v4 / v5 (utils/tppc_qp.py; cbf_safety_filter._solve with tppc_formulation != 'bias').

Mathematical implementation tests required by the TPPC unified campaign plan (§6): row sign, Cartesian mapping,
objective gradient, Hessian symmetry / PSD / fixed pattern, activation and deactivation, zero weight, slack handling,
feasibility and fallback, no change to the family safety rows, v3 = v4 below the target, v5 candidates.
"""
from types import SimpleNamespace as NS

import numpy as np
import osqp
import pytest
import scipy.sparse as sp

from franka_experiments.nodes.cbf_safety_filter import CBFSafetyFilter
from franka_experiments.utils import tppc as v0
from franka_experiments.utils import tppc_qp as tq
from franka_experiments.utils.cbf_qp_assembly import build_osqp_A, build_osqp_bounds
from franka_experiments.utils.cbf_state_rows import NV, NX, N_SLACK, G_OBS

RNG = np.random.default_rng(7)


def _solve(P, q, A, l, u):
    m = osqp.OSQP()
    m.setup(P=P, q=q, A=A, l=l, u=u, verbose=False, eps_abs=1e-9, eps_rel=1e-9, max_iter=200000, polish=True)
    r = m.solve()
    assert r.info.status_val in (1, 2), r.info.status
    return r.x


def _family_problem(G=None, h=None, qnom=None):
    P = sp.diags(np.r_[np.ones(NV), np.full(N_SLACK, 1000.0)], format='csc')
    q = np.zeros(NX)
    q[:NV] = -(qnom if qnom is not None else RNG.normal(size=NV))
    lb = np.r_[np.full(NV, -20.0), np.zeros(N_SLACK)]
    ub = np.r_[np.full(NV, 20.0), np.full(N_SLACK, np.inf)]
    return P, q, G, h, lb, ub


def _row_qp(Pf, q, G, h, lb, ub, a, b, rho):
    G2, h2 = tq.augment_row(G, h, NX, NV, a, b)
    P2, q2 = tq.objective_row(Pf, q, rho)
    l, u = build_osqp_bounds(G2, h2, np.append(lb, 0.0), np.append(ub, np.inf))
    return _solve(P2, q2, build_osqp_A(G2, NV, N_SLACK + 1), l, u)


def _plain(Pf, q, G, h, lb, ub):
    l, u = build_osqp_bounds(G, h, lb, ub)
    return _solve(Pf, q, build_osqp_A(G, NV, N_SLACK), l, u)


# ── row sign and slack ───────────────────────────────────────────────────────────────────────────────────────
def test_row_enforces_lower_bound_on_tangential_acceleration_and_slack_is_hinge():
    qnom = np.zeros(NV)
    Pf, q, G, h, lb, ub = _family_problem(qnom=qnom)
    c = RNG.normal(size=NV); r, w, rho = 2.0, 0.64, 100.0
    a, b = tq.row_coeffs(c, r, w)
    x = _row_qp(Pf, q, G, h, lb, ub, a, b, rho)
    qdd, sc = x[:NV], x[-1]
    # nominal (0) is below the target: the QP raises c^T qdd toward r
    assert c @ qdd > 0.0
    # s_c = sqrt(w) * max(0, r - c^T qdd)  (hinge)
    assert sc == pytest.approx(np.sqrt(w) * max(0.0, r - c @ qdd), abs=1e-6)
    # closed form without other rows: c^T qdd = r * rho w |c|^2 / (1 + rho w |c|^2)
    k = rho * w * (c @ c)
    assert c @ qdd == pytest.approx(r * k / (1.0 + k), rel=1e-5)
    # the change is along c only (minimum-norm)
    assert np.linalg.norm(qdd - (qdd @ c) / (c @ c) * c) < 1e-6


def test_row_is_inactive_when_the_nominal_already_exceeds_the_target():
    c = RNG.normal(size=NV)
    qnom = 3.0 * c / (c @ c)            # c^T qnom = 3 > r
    Pf, q, G, h, lb, ub = _family_problem(qnom=qnom)
    a, b = tq.row_coeffs(c, 1.0, 1.0)
    x = _row_qp(Pf, q, G, h, lb, ub, a, b, 100.0)
    np.testing.assert_allclose(x[:NV], qnom, atol=1e-6)
    assert x[-1] == pytest.approx(0.0, abs=1e-7)


# ── Cartesian mapping ────────────────────────────────────────────────────────────────────────────────────────
def test_circulation_terms_use_cartesian_acceleration_and_relative_velocity():
    Jp = RNG.normal(size=(3, NV)); qd = RNG.normal(size=NV); v_o = RNG.normal(size=3); jd = RNG.normal(size=3)
    t = np.array([0.0, 1.0, 0.0])
    ct = tq.circulation_terms(t, Jp, qd, v_o, jd, k_c=3.0, v_c=0.25, a_max=2.5)
    assert ct['vt'] == pytest.approx(t @ (Jp @ qd - v_o))
    assert ct['a_des'] == pytest.approx(np.clip(3.0 * (0.25 - ct['vt']), -2.5, 2.5))
    qdd = RNG.normal(size=NV)
    # e(qdd) = c^T qdd - r = t^T(J qdd + Jdot qdot) - a_des
    assert ct['c'] @ qdd - ct['r'] == pytest.approx(t @ (Jp @ qdd + jd) - ct['a_des'])
    assert ct['c_norm'] == pytest.approx(np.linalg.norm(Jp.T @ t))


# ── v4 objective: gradient, Hessian ──────────────────────────────────────────────────────────────────────────
def _full_from_triu(T):
    D = T.toarray()
    return D + np.triu(D, 1).T


def test_objective_gradient_and_hessian_match_the_cost():
    Pf = sp.diags(np.r_[np.ones(NV), np.full(N_SLACK, 1000.0)], format='csc')
    T = tq.dense_triu_template(Pf.diagonal(), NV)
    c = RNG.normal(size=NV); r = 0.7; lam_w = 37.0
    qnom = RNG.normal(size=NV)
    qvec = np.zeros(NX); qvec[:NV] = -qnom
    Pm = T.copy(); Pm.data = tq.objective_hessian_data(T, NV, c, lam_w)
    Pfull = _full_from_triu(Pm)
    qv = tq.objective_linear(qvec, NV, c, r, lam_w)
    np.testing.assert_allclose(Pfull, Pfull.T)
    assert np.min(np.linalg.eigvalsh(Pfull)) > 0.0
    np.testing.assert_allclose(Pfull[:NV, :NV], np.eye(NV) + lam_w * np.outer(c, c), atol=1e-12)

    def cost(x):
        qq = x[:NV]
        return 0.5 * (qq - qnom) @ (qq - qnom) + 0.5 * lam_w * (c @ qq - r) ** 2 + 0.5 * 1000.0 * x[NV:] @ x[NV:]
    x = RNG.normal(size=NX)
    g_num = np.array([(cost(x + e) - cost(x - e)) / 2e-6 for e in np.eye(NX) * 1e-6])
    np.testing.assert_allclose(Pfull @ x + qv, g_num, rtol=1e-5, atol=1e-5)
    # cost difference = quadratic form + constant
    x2 = RNG.normal(size=NX)
    f = lambda z: 0.5 * z @ Pfull @ z + qv @ z
    assert cost(x2) - cost(x) == pytest.approx(f(x2) - f(x), rel=1e-9)


def test_hessian_pattern_is_fixed_and_zero_weight_is_the_family_objective():
    Pf = sp.diags(np.r_[np.ones(NV), np.full(N_SLACK, 1000.0)], format='csc')
    T = tq.dense_triu_template(Pf.diagonal(), NV)
    d0 = tq.objective_hessian_data(T, NV, np.zeros(NV), 0.0)
    d1 = tq.objective_hessian_data(T, NV, RNG.normal(size=NV), 5.0)
    assert len(d0) == len(d1) == NV * (NV + 1) // 2 + N_SLACK
    Pm = T.copy(); Pm.data = d0
    np.testing.assert_allclose(_full_from_triu(Pm), Pf.toarray())
    # OSQP keeps the explicit zeros: update(Px=…) with a non-zero c works without a new setup
    m = osqp.OSQP()
    G = None
    l, u = build_osqp_bounds(G, None, np.r_[np.full(NV, -20.0), np.zeros(N_SLACK)],
                             np.r_[np.full(NV, 20.0), np.full(N_SLACK, np.inf)])
    m.setup(P=Pm, q=np.zeros(NX), A=build_osqp_A(None, NV, N_SLACK), l=l, u=u, verbose=False)
    m.update(Px=d1)
    assert m.solve().info.status_val == 1


# ── v3 = v4 below the target (λ_c = ρ_c), v4 differs above it ───────────────────────────────────────────────
def test_v3_equals_v4_when_the_target_is_not_reached_and_differs_above_it():
    c = RNG.normal(size=NV); rho, w = 100.0, 0.5
    for qnom, same in ((np.zeros(NV), True), (5.0 * c / (c @ c), False)):
        Pf, q, G, h, lb, ub = _family_problem(qnom=qnom)
        r = 1.0
        a, b = tq.row_coeffs(c, r, w)
        x3 = _row_qp(Pf, q, G, h, lb, ub, a, b, rho)
        T = tq.dense_triu_template(Pf.diagonal(), NV)
        Pm = T.copy(); Pm.data = tq.objective_hessian_data(T, NV, c, rho * w)
        l, u = build_osqp_bounds(None, None, lb, ub)
        x4 = _solve(Pm, tq.objective_linear(q, NV, c, r, rho * w), build_osqp_A(None, NV, N_SLACK), l, u)
        if same:
            np.testing.assert_allclose(x3[:NV], x4[:NV], atol=1e-6)
        else:
            assert c @ x4[:NV] < c @ x3[:NV] - 1e-3        # v4 pulls the excess down, v3 leaves it


# ── zero weight / inactive = the family QP exactly; family rows untouched ────────────────────────────────────
def test_zero_weight_row_reproduces_the_family_qp_and_leaves_the_safety_rows():
    m = 5
    G = np.zeros((m, NX)); G[:, :NV] = RNG.normal(size=(m, NV)); G[:, NV + G_OBS] = -1.0
    h = RNG.normal(size=m)
    Pf, q, _, _, lb, ub = _family_problem()
    x0 = _plain(Pf, q, G, h, lb, ub)
    c = RNG.normal(size=NV)
    for a, b in (tq.row_coeffs(c, 2.0, 0.0), (None, None)):
        G2, h2 = tq.augment_row(G, h, NX, NV, a, b)
        np.testing.assert_array_equal(G2[:m, :NX], G)
        np.testing.assert_array_equal(G2[:m, -1], 0.0)
        np.testing.assert_array_equal(h2[:m], h)
        x = _row_qp(Pf, q, G, h, lb, ub, a, b, 100.0)
        np.testing.assert_allclose(x[:NX], x0, atol=1e-6)
        assert x[-1] == pytest.approx(0.0, abs=1e-7)


def test_row_keeps_the_qp_feasible_against_a_conflicting_hard_box():
    # the box forbids any positive c^T qdd: the soft row cannot make the QP infeasible, its slack takes it
    c = np.zeros(NV); c[0] = 1.0
    Pf, q, G, h, lb, ub = _family_problem(qnom=np.zeros(NV))
    ub = ub.copy(); ub[0] = -1.0
    a, b = tq.row_coeffs(c, 2.0, 1.0)
    x = _row_qp(Pf, q, G, h, lb, ub, a, b, 100.0)
    assert x[0] <= -1.0 + 1e-6
    assert x[-1] == pytest.approx(2.0 - x[0], abs=1e-5)


# ── engagement and tangent = v0's code path ──────────────────────────────────────────────────────────────────
def _geom(p, n, o, v_o, Jp, h=0.05):
    return (h, Jp, n, 'fr3_link7#0', p, o, v_o, 0.02)


def _prev(p_ee, d, K=10, H=1.5):
    tau = np.linspace(H / K, H, K)
    return dict(stamp=0.0, p_ee=p_ee, tau=tau, P=p_ee + tau[:, None] * d[None, :])


def test_engagement_and_tangent_equal_v0_on_a_sequence():
    s0, s3 = v0.TPPCState(bias=np.zeros(NV)), v0.TPPCState(bias=np.zeros(NV))
    Jp = RNG.normal(size=(3, NV)) * 0.3
    qd = RNG.normal(size=NV) * 0.1
    kw = dict(d_safe=0.10, r_o=0.05, h_e=0.10)
    for k in range(60):
        p = np.array([0.5, 0.0 + 0.004 * k, 0.4]); o = np.array([0.5, 0.25, 0.4])
        n = (p - o) / np.linalg.norm(p - o)
        g = _geom(p, n, o, np.array([0.0, -0.05, 0.0]), Jp, h=float(np.linalg.norm(p - o)) - 0.12)
        prev = _prev(p, np.array([0.0, 0.2, 0.0]))
        v0.tppc_step(s0, np.zeros(NV), qd, g, prev, 0.01, h_cut=0.1, h_commit=0.05, k_c=3.0, v_c=0.25,
                     a_max=2.5, max_bias=8.0, max_jerk=10.0, damping=0.05, turn_tau=0.3, **kw)
        ok, _hh, _k, r_goal, nn, v_o = tq.engage(s3, g, prev, 0.01, **kw)
        if s3.w > 0.0 and ok:
            v0.select_tangent(s3, nn, r_goal, v_o, Jp, Jp @ qd, g[0], 0.05, 0.01, 0.3)
        assert s3.w == pytest.approx(s0.w)
        assert (s3.t is None) == (s0.t is None)
        if s0.t is not None:
            np.testing.assert_allclose(s3.t, s0.t, atol=1e-12)
    assert s0.w > 0.0                     # the sequence did engage


def test_engagement_deactivates_without_preview_or_geometry():
    s = v0.TPPCState(w=0.03)
    for _ in range(5):
        ok, *_ = tq.engage(s, None, None, 0.01, d_safe=0.1, r_o=0.05, h_e=0.1)
    assert not ok and s.w == 0.0 and s.t is None


# ── final campaign: reactive vs predictive activation (tppc_activation) ─────────────────────────────────────
def _seq(activation, record=None):
    s = v0.TPPCState(bias=np.zeros(NV))
    Jp = np.random.default_rng(3).normal(size=(3, NV)) * 0.3
    qd = np.random.default_rng(4).normal(size=NV) * 0.1
    ws, ts = [], []
    for k in range(80):
        p = np.array([0.5, 0.0 + 0.004 * k, 0.4]); o = np.array([0.5, 0.30, 0.27])
        n = (p - o) / np.linalg.norm(p - o)
        g = _geom(p, n, o, np.array([0.0, -0.05, 0.0]), Jp, h=float(np.linalg.norm(p - o)) - 0.12)
        prev = _prev(p, np.array([0.0, 0.2, 0.0]))
        hd = {}
        ok, hh, _k, r_goal, nn, v_o = tq.engage(s, g, prev, 0.01, d_safe=0.10, r_o=0.05, h_e=0.10,
                                                activation=activation, diag=hd)
        if record is not None:
            record.append((hh, hd, g))
        if s.w > 0.0 and ok:
            v0.select_tangent(s, nn, r_goal, v_o, Jp, Jp @ qd, g[0], 0.05, 0.01, 0.3)
        ws.append(s.w); ts.append(None if s.t is None else s.t.copy())
    return np.array(ws), ts


def test_predictive_activation_is_bit_identical_to_the_previous_engagement():
    # default argument, explicit 'predictive', and the diag dict must not change w or the tangent
    s_a, s_b = v0.TPPCState(bias=np.zeros(NV)), v0.TPPCState(bias=np.zeros(NV))
    rec = []
    w_def, t_def = _seq('predictive', rec)
    for hh, hd, _g in rec:
        assert hh == hd['h_pred']                    # the value that drove w is the preview minimum
    w_ref, t_ref = [], []
    Jp = np.random.default_rng(3).normal(size=(3, NV)) * 0.3
    qd = np.random.default_rng(4).normal(size=NV) * 0.1
    for k in range(80):                              # the pre-campaign call signature (no activation, no diag)
        p = np.array([0.5, 0.0 + 0.004 * k, 0.4]); o = np.array([0.5, 0.30, 0.27])
        n = (p - o) / np.linalg.norm(p - o)
        g = _geom(p, n, o, np.array([0.0, -0.05, 0.0]), Jp, h=float(np.linalg.norm(p - o)) - 0.12)
        prev = _prev(p, np.array([0.0, 0.2, 0.0]))
        ok, _hh, _k, r_goal, nn, v_o = tq.engage(s_b, g, prev, 0.01, d_safe=0.10, r_o=0.05, h_e=0.10)
        if s_b.w > 0.0 and ok:
            v0.select_tangent(s_b, nn, r_goal, v_o, Jp, Jp @ qd, g[0], 0.05, 0.01, 0.3)
        w_ref.append(s_b.w); t_ref.append(None if s_b.t is None else s_b.t.copy())
    np.testing.assert_array_equal(w_def, np.array(w_ref))
    for a, b in zip(t_def, t_ref):
        assert (a is None) == (b is None)
        if a is not None:
            np.testing.assert_array_equal(a, b)


def test_reactive_activation_uses_the_current_perceived_gap_only():
    rec = []
    w, _t = _seq('reactive', rec)
    for hh, hd, g in rec:
        d_now = float(np.linalg.norm(g[4] - g[5])) - g[7]
        assert hh == pytest.approx(d_now - 0.10, abs=1e-12)
        assert hd['h_now'] == pytest.approx(hh, abs=1e-12)
    # target = smoothstep((h_e - h_now)/h_e); w follows it under the same 4 /s rate limit
    w_tgt = np.array([tq._smoothstep((0.10 - hh) / 0.10) for hh, _hd, _g in rec])
    wp = 0.0
    for k in range(len(w)):
        wp = float(np.clip(wp + np.clip(w_tgt[k] - wp, -0.04, 0.04), 0.0, 1.0))
        assert w[k] == pytest.approx(wp, abs=1e-12)


def test_reactive_activation_engages_later_than_predictive_on_an_approach():
    w_p, _ = _seq('predictive')
    w_r, _ = _seq('reactive')
    first = lambda w: int(np.flatnonzero(w > 0.0)[0]) if (w > 0).any() else 10**9
    assert first(w_p) < first(w_r) < 10**9


def test_reactive_activation_keeps_the_tangent_law_given_the_same_state():
    # identical inputs to select_tangent -> identical tangent: only w's source differs between the modes
    n = np.array([0.0, -1.0, 0.0]); r_goal = np.array([0.0, 0.1, 0.2]); v_o = np.zeros(3)
    Jp = RNG.normal(size=(3, NV)) * 0.3
    sa, sb = v0.TPPCState(w=0.5), v0.TPPCState(w=0.9)
    ta, _ = v0.select_tangent(sa, n, r_goal, v_o, Jp, np.zeros(3), 0.05, 0.05, 0.01, 0.3)
    tb, _ = v0.select_tangent(sb, n, r_goal, v_o, Jp, np.zeros(3), 0.05, 0.05, 0.01, 0.3)
    np.testing.assert_array_equal(ta, tb)


def test_unknown_activation_is_refused():
    s = v0.TPPCState()
    Jp = np.eye(3, NV)
    p = np.array([0.5, 0.0, 0.4]); o = np.array([0.5, 0.2, 0.4]); n = (p - o) / np.linalg.norm(p - o)
    with pytest.raises(ValueError):
        tq.engage(s, _geom(p, n, o, np.zeros(3), Jp), _prev(p, np.array([0.0, 0.2, 0.0])), 0.01,
                  d_safe=0.1, r_o=0.05, h_e=0.1, activation='sometimes')


# ── v5 selector ──────────────────────────────────────────────────────────────────────────────────────────────
def test_v5_candidates_lie_in_the_tangent_plane_and_selection_is_one_of_them():
    n = np.array([0.0, -1.0, 0.0])
    cands = tq.candidates(n, np.array([0.3, 0.2, 0.1]), np.array([1.0, 0.5, 0.0]))
    assert [c[0] for c in cands] == list(tq.V5_CANDIDATES)
    for _name, u in cands:
        assert u is not None and abs(u @ n) < 1e-12 and np.linalg.norm(u) == pytest.approx(1.0)
    Jp = RNG.normal(size=(3, NV)) * 0.4; Jee = Jp + RNG.normal(size=(3, NV)) * 0.05
    p = np.array([0.5, 0.1, 0.4]); o = p - 0.12 * n
    g = _geom(p, n, o, np.zeros(3), Jp)
    prev = _prev(p, np.array([0.2, 0.0, 0.0]))
    st, v5 = v0.TPPCState(w=0.5), tq.V5State()
    t, name = tq.select_task_tangent(v5, st, g, prev, np.array([0.3, 0.2, 0.1]), Jee, np.zeros(NV), 0.01,
                                     d_safe=0.1, r_o=0.05, h_e=0.1, h_commit=0.05, v_c=0.25, turn_tau=0.3)
    assert name in tq.V5_CANDIDATES and abs(t @ n) < 1e-9
    assert np.all(np.isfinite(v5.last['costs'][[0, 1, 2, 3]]))
    np.testing.assert_allclose(t, v5.u, atol=1e-9)        # first selection: no blending yet


def test_v5_score_rewards_task_progress_and_penalises_lateral_ee_motion():
    n = np.array([0.0, 0.0, 1.0])
    Jp = np.zeros((3, NV)); Jp[0, 0] = Jp[1, 1] = Jp[2, 2] = 0.5
    Jee = Jp.copy()
    kw = dict(Jp=Jp, Jee=Jee, d_task=np.array([1.0, 0.0, 0.0]), n=n, G=np.zeros((3, 3)) + [0, 0, 1.0],
              tau=np.array([0.1, 0.2, 0.3]), c0=np.zeros(3), v_o=np.zeros(3), r_o=0.0, offset=0.0, d_safe=0.1,
              h_m=0.1, v_c=0.25, t_prev=None)
    j_fwd, tf = tq.score(np.array([1.0, 0.0, 0.0]), **kw)
    j_lat, tl = tq.score(np.array([0.0, 1.0, 0.0]), **kw)
    j_back, tb = tq.score(np.array([-1.0, 0.0, 0.0]), **kw)
    assert tf['progress'] > 0 > tb['progress'] and tl['lateral'] > tf['lateral']
    assert j_fwd < j_lat and j_fwd < j_back         # equal weights: pure lateral and pure backward tie
    assert j_lat == pytest.approx(j_back)


# ── node: _solve with the formulation inactive = historical _solve ───────────────────────────────────────────
def _node(mode, info):
    P = NS(qp_row_block=16, osqp_max_iter=20000, accept_inaccurate_qp=True, k_brake=3.0, tppc_circ_rho=100.0)
    Pf = sp.diags(np.r_[np.ones(NV), np.full(N_SLACK, 1000.0)], format='csc')
    node = NS(P=P, _P_csc=Pf, _qvec=np.r_[-RNG.normal(size=NV) * 0 - 1.0, np.zeros(N_SLACK)],
              _box_lb=np.r_[np.full(NV, -20.0), np.zeros(N_SLACK)],
              _box_ub=np.r_[np.full(NV, 20.0), np.full(N_SLACK, 1e6)],
              _state_lb=-np.ones(NV) * 20., _state_ub=np.ones(NV) * 20.,
              _prev_nc=-1, _osqp_prob=None, _diag_slack=np.zeros(N_SLACK),
              _qp_fail_count=0, _fallback_count=[0, 0, 0],
              get_logger=lambda: NS(error=lambda *a, **k: None, info=lambda *a, **k: None))
    if mode is not None:
        node._circ_mode, node._circ_tick, node._circ_last, node._circ_v5 = mode, info, None, None
        node._circ_stats = dict(ticks=0, active=0, binding=0, sc_sum=0.0, sc_max=0.0, fallback=0)
        node._circ_P = (tq.objective_row(Pf, node._qvec, 100.0)[0] if mode != 'objective'
                        else tq.dense_triu_template(Pf.diagonal(), NV))
        node._circ_qp = lambda *a: CBFSafetyFilter._circ_qp(node, *a)
        node._circ_done = lambda *a: CBFSafetyFilter._circ_done(node, *a)
    return node


@pytest.mark.parametrize('mode', ['row', 'objective', 'row_task'])
def test_node_solve_with_no_circulation_equals_the_historical_solve(mode):
    m = 3
    G = np.zeros((m, NX)); G[:, :NV] = RNG.normal(size=(m, NV)); G[:, NV + G_OBS] = -1.0
    h = RNG.normal(size=m) - 1.0
    qd = np.zeros(NV)
    ref = CBFSafetyFilter._solve(_node(None, None), G, h, m, qd)
    out = CBFSafetyFilter._solve(_node(mode, None), G, h, m, qd)
    np.testing.assert_allclose(out[0], ref[0], atol=1e-5)
    assert out[4] == ref[4] == 0
    assert out[1] == pytest.approx(ref[1], abs=1e-5)


@pytest.mark.parametrize('mode', ['row', 'objective'])
def test_node_solve_with_circulation_moves_the_tangential_acceleration_up(mode):
    m = 3
    G = np.zeros((m, NX)); G[:, :NV] = RNG.normal(size=(m, NV)) * 0.1; G[:, NV + G_OBS] = -1.0
    h = np.full(m, 50.0)
    c = RNG.normal(size=NV)
    info = dict(c=c, r=float(c @ np.ones(NV)) + 2.0, w=1.0)     # nominal is +1 (qvec = -1)
    ref = CBFSafetyFilter._solve(_node(None, None), G, h, m, np.zeros(NV))
    node = _node(mode, info)
    out = CBFSafetyFilter._solve(node, G, h, m, np.zeros(NV))
    assert c @ out[0] > c @ ref[0] + 1.0
    assert len(node._diag_slack_full) == N_SLACK         # s_c never leaks into the family slack layout
    assert node._circ_stats['active'] == 1
    if mode == 'row':
        assert node._circ_last['s_c'] > 0.0
