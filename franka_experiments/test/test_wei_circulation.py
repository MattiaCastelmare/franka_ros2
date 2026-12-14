"""R4: Wei et al. circulation inequality (utils/wei_circulation.py and CBFSafetyFilter._solve_wei).

C1 coefficient extraction, C2 direction, C3 activation, C4 single row, C5 smooth-min aggregate, and the
QP layer (hard / soft / fallback / degenerate / slack priority) through the production _solve path on a
node stub with a real OSQP instance. Record: docs/framework_study/refactoring/R4_WEI_CIRCULATION.md.
"""
from types import SimpleNamespace as NS

import numpy as np
import pytest
import scipy.sparse as sp

from franka_experiments.nodes.cbf_safety_filter import CBFSafetyFilter
from franka_experiments.utils import wei_circulation as wei
from franka_experiments.utils.cbf_qp_assembly import build_qp_objective
from franka_experiments.utils.cbf_state_rows import G_OBS, G_SC, N_SLACK, NV, NX
from franka_experiments.utils.config import load_package_yaml

PAPER = dict(L=0.045, d1=600.0, d2=2.0, d3=0.02, d4=0.1, d5=10.0)
WP = NS(wei_circ_length_scale=0.045, wei_circ_eta=5.0, wei_circ_d1=600.0, wei_circ_d2=2.0,
        wei_circ_d3=0.02, wei_circ_d4=0.1, wei_circ_d5=10.0, wei_circ_rho=1000.0,
        wei_circ_slack_tol=1e-6, wei_circ_min_norm=1e-6)


# ── C1 ──────────────────────────────────────────────────────────────────────────────────────
def test_c1_obstacle_rows_are_the_snapshot_coefficients_unnormalised():
    rng = np.random.default_rng(1)
    A = rng.normal(size=(5, NV)) * np.array([[0.1], [2.0], [0.5], [3.0], [0.01]])
    grp = np.array([G_OBS, G_SC, G_OBS, G_OBS, 4])
    hb = np.array([0.01, 0.0, 0.2, -0.003, 0.5])
    G = np.zeros((5, NX)); G[:, :NV] = -A
    G[np.arange(5), NV + grp] = -1.0
    Ao, ho, idx = wei.obstacle_rows(A, hb, grp, 5)
    assert idx.tolist() == [0, 2, 3]
    np.testing.assert_array_equal(Ao, A[idx])            # bit-exact, no normalisation
    np.testing.assert_array_equal(Ao, -G[idx, :NV])     # = the solver row's q̈ block, sign restored
    np.testing.assert_array_equal(ho, hb[idx])
    assert not np.allclose(np.linalg.norm(Ao, axis=1), 1.0)
    # n_c bounds the scan: rows beyond n_c are not read
    assert wei.obstacle_rows(A, hb, grp, 2)[2].tolist() == [0]


# ── C2 ──────────────────────────────────────────────────────────────────────────────────────
def test_c2_direction_is_the_exact_paper_and_code_mapping():
    a = np.arange(1.0, 8.0)                               # a1..a7 = 1..7 (1-indexed)
    np.testing.assert_array_equal(wei.wei_direction(a), [0, -3, 2, -5, 4, -7, 6])
    np.testing.assert_array_equal(wei.PHI @ a, wei.wei_direction(a))
    assert np.allclose(wei.PHI, -wei.PHI.T) and np.linalg.matrix_rank(wei.PHI) == 6


def test_c2_orthogonality_and_degenerate_directions():
    rng = np.random.default_rng(2)
    for a in rng.normal(size=(2000, NV)) * rng.lognormal(size=(2000, 1)):
        c = wei.wei_direction(a)
        assert abs(c @ a) <= 1e-12 * (np.linalg.norm(a) ** 2 + 1e-300)
        assert c[0] == 0.0
    e0 = np.zeros(NV); e0[0] = 0.7                        # gradient purely along joint 1 -> c = 0
    assert np.linalg.norm(wei.wei_direction(e0)) == 0.0
    assert np.isclose(np.linalg.norm(wei.wei_direction(np.r_[0, 1, 0, 0, 0, 0, 0.0])), 1.0)


# ── C3 ──────────────────────────────────────────────────────────────────────────────────────
def _d_paper(x, v, d1=600.0, d2=2.0, d3=0.02, d4=0.1, d5=10.0):
    return d1 * (1 - np.exp(d2 * (x - d3))) + d4 * (np.exp(-(v / d5) ** 2) - 1)


def test_c3_activation_is_the_paper_function_after_the_unit_conversion():
    L = PAPER['L']
    for x in (-0.05, 0.0, 0.01, 0.02, 0.1, 0.4):
        for v in (0.0, 0.3, 2.0):
            assert wei.activation(L * x, v, **PAPER) == pytest.approx(L * _d_paper(x, v), rel=1e-12,
                                                                     abs=1e-12)
    d00 = wei.activation(0.0, 0.0, **PAPER)
    assert d00 == pytest.approx(L * 600 * (1 - np.exp(-0.04))) and d00 > 0
    assert wei.activation(L * 0.02, 0.0, **PAPER) == pytest.approx(0.0, abs=1e-12)   # zero at phi = L d3
    ph = np.linspace(-0.01, 0.05, 200)
    assert np.all(np.diff([wei.activation(p, 0.0, **PAPER) for p in ph]) < 0)       # decreasing in phi
    vs = np.linspace(0, 5, 50)
    assert np.all(np.diff([wei.activation(0.0, v, **PAPER) for v in vs]) < 0)       # decreasing in |q̇|
    # d1*d2 is unit-free: the slope at phi = L d3 is -d1 d2 for any L
    for LL in (0.01, 0.045, 1.0):
        p = dict(PAPER, L=LL); e = 1e-9
        s = (wei.activation(LL * 0.02 + e, 0, **p) - wei.activation(LL * 0.02 - e, 0, **p)) / (2 * e)
        assert s == pytest.approx(-1200.0, rel=1e-5)


def test_c3_overflow_guard_is_finite_and_non_binding():
    d = wei.activation(10.0, 0.0, **PAPER)
    assert np.isfinite(d) and d < -1e20
    assert np.isfinite(wei.activation(-10.0, 1e3, **PAPER))


# ── C4 / C5 ─────────────────────────────────────────────────────────────────────────────────
def test_c4_single_row_aggregate_is_the_row_itself():
    a = np.array([[0.1, -0.4, 0.3, 0.2, 0.0, -0.1, 0.05]])
    phi, ap, w = wei.aggregate(a, np.array([0.0123]), eta=5.0, L=0.045)
    assert phi == 0.0123 and np.array_equal(ap, a[0]) and w.tolist() == [1.0]


def test_c5_smooth_min_bounds_weights_gradient_and_stability():
    rng = np.random.default_rng(3)
    eta, L = 5.0, 0.045
    et = eta / L
    for _ in range(200):
        K = rng.integers(2, 12)
        h = rng.uniform(-0.01, 0.3, K)
        A = rng.normal(size=(K, NV))
        phi, ap, w = wei.aggregate(A, h, eta=eta, L=L)
        assert h.min() - np.log(K) / et - 1e-12 <= phi <= h.min() + 1e-15       # A4 bounds
        assert np.isclose(w.sum(), 1.0) and np.all(w >= 0)
        np.testing.assert_allclose(ap, w @ A, rtol=1e-12)
        e = 1e-7                                                             # w = dphi/dh
        fd = [(wei.aggregate(A, h + e * np.eye(K)[i], eta=eta, L=L)[0]
               - wei.aggregate(A, h - e * np.eye(K)[i], eta=eta, L=L)[0]) / (2 * e) for i in range(K)]
        np.testing.assert_allclose(fd, w, atol=1e-6)
    # equal barriers: phi = h - ln K / eta', uniform weights
    phi, _, w = wei.aggregate(np.eye(NV)[:4], np.full(4, 0.05), eta=eta, L=L)
    assert phi == pytest.approx(0.05 - np.log(4) / et) and np.allclose(w, 0.25)
    # extreme spread: no overflow, one-hot weights
    phi, _, w = wei.aggregate(np.eye(NV)[:3], np.array([0.0, 1e3, 1e6]), eta=eta, L=L)
    assert phi == pytest.approx(0.0, abs=1e-15) and w.tolist() == [1.0, 0.0, 0.0]
    # a far row entering range barely moves phi (A4: no K jump)
    h2 = np.array([0.0, 0.002])
    p2 = wei.aggregate(np.eye(NV)[:2], h2, eta=eta, L=L)[0]
    p3 = wei.aggregate(np.eye(NV)[:3], np.r_[h2, 0.3], eta=eta, L=L)[0]
    assert abs(p3 - p2) < 1e-12
    with pytest.raises(ValueError):
        wei.aggregate(np.zeros((0, NV)), np.zeros(0), eta=eta, L=L)
    with pytest.raises(ValueError):
        wei.aggregate(np.eye(NV)[:1], np.array([np.nan]), eta=eta, L=L)


def test_c5_opposing_gradients_cancel_to_a_degenerate_row():
    a = np.array([0.0, 0.3, -0.2, 0.1, 0.0, 0.4, 0.0])
    A = np.vstack([a, -a]); hb = np.array([0.0, 0.0])
    info = wei.circulation_row(A, hb, np.array([G_OBS, G_OBS]), 2, np.zeros(NV), WP)
    assert info['status'] == wei.ST_DEGENERATE and info['c_norm'] < 1e-12
    info = wei.circulation_row(A, hb, np.array([G_SC, G_SC]), 2, np.zeros(NV), WP)
    assert info['status'] == wei.ST_INACTIVE and info['n_obs'] == 0


# ── QP layer through the production solve path ─────────────────────────────────────────────
class _Pub:
    def __init__(self):
        self.rows = []

    def publish(self, m):
        self.rows.append(list(m.data))


def _node(mode, box=5.0, rho_obs=1000.0, rho_sc=20000.0):
    rho = {G_OBS: rho_obs, G_SC: rho_sc}
    P_csc, qvec = build_qp_objective(NV, N_SLACK, rho)
    P = NS(qp_row_block=1, osqp_max_iter=4000, accept_inaccurate_qp=False, k_brake=3.0,
           qp_failure_policy='brake', obstacle_row_osqp_eps_rel=1e-5, **vars(WP))
    box = np.broadcast_to(np.asarray(box, float), (NV,))
    n = NS(P=P, _P_csc=P_csc, _qvec=qvec.copy(),
           _box_lb=np.r_[-box, np.zeros(N_SLACK)], _box_ub=np.r_[box, np.full(N_SLACK, 1e6)],
           _state_lb=-np.ones(NV) * 5, _state_ub=np.ones(NV) * 5, _prev_nc=-1, _osqp_prob=None,
           _diag_slack=np.zeros(N_SLACK), _diag_slack_full=np.zeros(N_SLACK), _qp_fail_count=0,
           _fallback_count=[0, 0, 0], _n_slack=N_SLACK, _n_slot=0,
           _wei_mode=wei.MODES.index(mode), _wei_prob=None, _wei_key=None,
           _wei_counts=[0] * len(wei.STATUS_NAMES), _wei_pub=_Pub(), _wei_msg=NS(data=[]),
           get_logger=lambda: NS(error=lambda *a, **k: None, warn=lambda *a, **k: None))
    n._wei_P_soft = wei.soft_objective(P_csc, n._qvec, P.wei_circ_rho)[0]
    n._solve = lambda *a: CBFSafetyFilter._solve(n, *a)
    n._wei_osqp = lambda *a: CBFSafetyFilter._wei_osqp(n, *a)
    n._wei_accept = lambda *a, **k: CBFSafetyFilter._wei_accept(n, *a, **k)
    return n


def _rows(A, grp, rhs):
    A = np.atleast_2d(A)
    G = np.zeros((A.shape[0], NX)); G[:, :NV] = -A
    G[np.arange(A.shape[0]), NV + np.asarray(grp)] = -1.0
    con = NS(A=A, h_bar=np.zeros(A.shape[0]), group=np.asarray(grp), G=G)
    return G, np.asarray(rhs, float), con


def _run(mode, A, grp, nom, box=5.0, h_bar=None):
    n = _node(mode, box=box)
    G, h, con = _rows(A, grp, np.zeros(np.atleast_2d(A).shape[0]))
    if h_bar is not None:
        con.h_bar = np.asarray(h_bar, float)
    n._qvec[:NV] = -np.asarray(nom, float)
    out = CBFSafetyFilter._solve_wei(n, G, h, G.shape[0], np.zeros(NV), con, 0.0)
    return n, out, con, G, h


A1 = np.array([0.05, 0.4, 0.1, -0.3, 0.05, 0.2, 0.0])           # one obstacle row at its boundary


def test_off_and_inactive_paths_equal_the_baseline_solve():
    nom = -4 * A1 / np.linalg.norm(A1)
    nb = _node('off'); G, h, con = _rows(A1, [G_OBS], [0.0]); nb._qvec[:NV] = -nom
    base = CBFSafetyFilter._solve(nb, G, h, 1, np.zeros(NV))
    nsc = _node('off'); Gs, hs, _ = _rows(A1, [G_SC], [0.0]); nsc._qvec[:NV] = -nom
    base_sc = CBFSafetyFilter._solve(nsc, Gs, hs, 1, np.zeros(NV))
    for mode in ('hard', 'soft'):
        n, out, *_ = _run(mode, A1, [G_SC], nom)            # no obstacle row -> inactive
        np.testing.assert_allclose(out[0], base_sc[0], atol=1e-4)   # same _solve; F-8-118 rho timing
        assert n._wei_pub.rows[-1][2] == wei.ST_INACTIVE
    assert base[4] == 0


@pytest.mark.parametrize('mode', ['hard', 'soft'])
def test_boundary_equilibrium_is_rejected_and_a_tangent_command_results(mode):
    nom = -4 * A1 / np.linalg.norm(A1)                      # task pushes straight into the obstacle
    nb = _node('off'); G, h, con = _rows(A1, [G_OBS], [0.0]); nb._qvec[:NV] = -nom
    q0 = CBFSafetyFilter._solve(nb, G, h, 1, np.zeros(NV))[0]
    c = wei.wei_direction(A1); d = wei.activation(0.0, 0.0, **PAPER)
    assert abs(c @ q0) < 1e-3 * d                           # baseline: no tangential motion (Prop. 2)
    n, out, *_ = _run(mode, A1, [G_OBS], nom)
    q = out[0]
    assert out[4] == 0 and n._wei_pub.rows[-1][2] == wei.ST_SOLVED
    s_c = n._wei_pub.rows[-1][wei.DIAG_FIELDS.index('s_c')]
    if mode == 'hard':
        assert c @ q >= d - 1e-3 * (1 + d)                 # hard row satisfied
    else:                                                  # soft: c^T q̈ + s_c >= d, s_c priced by rho_c
        assert c @ q + s_c >= d - 1e-3 * (1 + d)
        assert 0 <= s_c <= 2 * d / (WP.wei_circ_rho * (c @ c)) + 1e-3
        assert c @ q >= 0.98 * d
    assert A1 @ q + n._diag_slack_full[G_OBS] >= -1e-3      # safety row (with its slack) satisfied
    assert n._diag_slack_full[G_OBS] <= max(float(nb._diag_slack_full[G_OBS]), 0) + 1e-3


def test_hard_infeasible_falls_back_to_the_unchanged_baseline_and_says_so():
    nom = -4 * A1 / np.linalg.norm(A1)
    c = wei.wei_direction(A1); d = wei.activation(0.0, 0.0, **PAPER)
    box = 0.5 * d / np.abs(c).sum()                        # max c^T q̈ over the box = d/2 < d
    nb = _node('off', box=box); G, h, con = _rows(A1, [G_OBS], [0.0]); nb._qvec[:NV] = -nom
    base = CBFSafetyFilter._solve(nb, G, h, 1, np.zeros(NV))
    n, out, *_ = _run('hard', A1, [G_OBS], nom, box=box)
    assert n._wei_pub.rows[-1][2] == wei.ST_HARD_INFEASIBLE and n._wei_counts[wei.ST_HARD_INFEASIBLE] == 1
    np.testing.assert_allclose(out[0], base[0], atol=1e-9)
    assert out[4] == 0                                     # the baseline solved: no brake
    # soft in the same state: second solve feasible via s_c, slack never above baseline
    n, out, *_ = _run('soft', A1, [G_OBS], nom, box=box)
    r = n._wei_pub.rows[-1]
    assert r[2] == wei.ST_SOLVED and r[wei.DIAG_FIELDS.index('s_c')] > 0
    assert n._diag_slack_full[G_OBS] <= base[1] + 1e-3


def test_hard_can_raise_safety_slack_soft_cannot():
    # two obstacle rows at the boundary, e1 and e2; c = Phi a_phi is orthogonal to a_phi = (e1+e2)/2
    # but not to e1 or e2. With q̈_2 capped by the box, c^T q̈ >= d can only be met by relaxing row 1.
    A = np.zeros((2, NV)); A[0, 1] = 1.0; A[1, 2] = 1.0
    nom = np.zeros(NV); nom[1] = nom[2] = -3.0
    box = np.full(NV, 5.0); box[1] = 30.0; box[2] = 0.2     # phi = -ln2/eta' -> d = 7.3 m/s²
    nb = _node('off', box=box); G, h, con = _rows(A, [G_OBS, G_OBS], [0.0, 0.0]); nb._qvec[:NV] = -nom
    CBFSafetyFilter._solve(nb, G, h, 2, np.zeros(NV))
    s0 = float(nb._diag_slack_full[G_OBS])
    nh, oh, *_ = _run('hard', A, [G_OBS, G_OBS], nom, box=box)
    ns, os_, *_ = _run('soft', A, [G_OBS, G_OBS], nom, box=box)
    sh, ss = float(nh._diag_slack_full[G_OBS]), float(ns._diag_slack_full[G_OBS])
    assert nh._wei_pub.rows[-1][2] == wei.ST_SOLVED
    assert sh > s0 + 0.5                                   # hard circulation bought by safety slack
    assert ss <= s0 + 1e-3                                 # soft: priority kept
    assert ns._wei_pub.rows[-1][wei.DIAG_FIELDS.index('s_c')] > 0.1


def test_degenerate_direction_leaves_the_baseline_untouched():
    a = np.zeros(NV); a[0] = 0.5                            # along joint 1 -> c = 0
    nom = -3 * a
    nb = _node('off'); G, h, con = _rows(a, [G_OBS], [0.0]); nb._qvec[:NV] = -nom
    base = CBFSafetyFilter._solve(nb, G, h, 1, np.zeros(NV))
    for mode in ('hard', 'soft'):
        n, out, *_ = _run(mode, a, [G_OBS], nom)
        assert n._wei_pub.rows[-1][2] == wei.ST_DEGENERATE
        # the same _solve on a fresh OSQP instance: equal up to OSQP's time-based adaptive rho (F-8-118)
        np.testing.assert_allclose(out[0], base[0], atol=1e-4)


def test_far_from_the_obstacle_the_row_is_inert():
    nom = -4 * A1 / np.linalg.norm(A1)
    nb = _node('off'); G, h, con = _rows(A1, [G_OBS], [10.0]); nb._qvec[:NV] = -nom
    base = CBFSafetyFilter._solve(nb, G, h, 1, np.zeros(NV))[0]
    for mode in ('hard', 'soft'):
        n = _node(mode); G, h, con = _rows(A1, [G_OBS], [10.0]); con.h_bar = np.array([0.25])
        n._qvec[:NV] = -nom
        out = CBFSafetyFilter._solve_wei(n, G, h, 1, np.zeros(NV), con, 0.0)
        np.testing.assert_allclose(out[0], base, atol=2e-3)
        assert n._wei_pub.rows[-1][wei.DIAG_FIELDS.index('d')] < -1e3


def test_problem_builders_keep_every_baseline_row_and_bound():
    rng = np.random.default_rng(4)
    G = rng.normal(size=(5, NX)); h = rng.normal(size=5)
    lb = np.r_[-np.ones(NV), np.zeros(N_SLACK)]; ub = np.r_[np.ones(NV), np.full(N_SLACK, 1e6)]
    c = rng.normal(size=NV)
    Ax, l, u, nr = wei.hard_problem(G, h, c, 0.7, lb, ub, n_slack=N_SLACK, block=4)
    Ad = Ax.toarray()
    assert nr == 9 and Ad.shape == (9 + NX, NX)
    np.testing.assert_array_equal(Ad[:5], G)
    np.testing.assert_array_equal(Ad[8, :NV], -c) and np.testing.assert_array_equal(u[:5], h)
    assert u[8] == -0.7 and np.all(np.isinf(u[5:8])) and np.all(np.isinf(l[:9]))
    np.testing.assert_array_equal(l[9:], lb) and np.testing.assert_array_equal(u[9:], ub)
    sb = np.array([0.3, 0, 0, 0, 0, 0, 0.0])
    Ax, l, u, nr = wei.soft_problem(G, h, c, 0.7, lb, ub, sb, n_slack=N_SLACK, block=1, tol=1e-6)
    Ad = Ax.toarray()
    np.testing.assert_array_equal(Ad[:5, :NX], G) and np.all(Ad[:5, NX] == 0)
    assert Ad[5, NX] == -1 and u[5] == -0.7
    np.testing.assert_allclose(u[6 + NV:6 + NX], sb + 1e-6)
    assert l[-1] == 0 and np.isinf(u[-1])
    P2, q2 = wei.soft_objective(sp.eye(NX, format='csc'), np.zeros(NX), 1234.0)
    assert P2.shape == (NX + 1, NX + 1) and P2[NX, NX] == 1234.0 and q2.shape == (NX + 1,)
    assert wei.priority_ok(sb + 5e-4, sb, tol=1e-6, solver_tol=1e-3)
    assert not wei.priority_ok(sb + 2e-3, sb, tol=1e-6, solver_tol=1e-3)


def test_yaml_default_is_off_and_carries_the_paper_numbers():
    p = load_package_yaml('franka_experiments', 'config/fr3_control.yaml')['params']
    assert p['wei_circulation'] == 'off'
    assert (p['wei_circ_eta'], p['wei_circ_d1'], p['wei_circ_d2'], p['wei_circ_d3'], p['wei_circ_d4'],
            p['wei_circ_d5']) == (5.0, 600.0, 2.0, 0.02, 0.1, 10.0)
    assert p['wei_circ_length_scale'] == 0.045
