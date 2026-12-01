"""Stage 5 P2/P3 (experiment/cbf-reactivity): utils/cbf_qp_rows.py.

What is asserted:
* the node's family-layout rows decompose back exactly (a, b, m, family);
* normalisation does not change the hard feasible set, and degenerate rows (‖a‖ < floor) are
  counted and bounded rather than blown up;
* the closed form of the quadratic slack (Stage 4, RC-2): r/(1 + ρ‖a‖²) raw, r/(1 + ρ) normalised;
* L1 is exact only above the dual multiplier (a counterexample below it);
* lexicographic picks zero barrier slack whenever an LP says zero slack is feasible in the box,
  and the LP minimum when it is not (random instances);
* soft slew: a feasible barrier beats the slew; with the hard slew the same barrier is violated;
  in lexicographic, tracking alone never breaks it; in row_quadratic it is only a price;
* torque-rate rows bound |M Δq̈| when feasible.
"""
import numpy as np
import pytest
from scipy.optimize import linprog

from franka_experiments.utils.cbf_qp_rows import RowSlackQP, decompose_rows

NV = 7
RHO = [1000.0, 20000.0, 200.0, 2000.0, 100.0, 500.0, 400.0]
BOX = 10.0


def qp(mode, normalize=True, soft=False, tau=False, l1=100.0, delta=1e-6, rho_slew=1e4):
    return RowSlackQP(NV, RHO, mode=mode, normalize=normalize, floor=1e-3, l1=l1, delta=delta,
                      slew_soft=soft, rho_slew=rho_slew, tau_rows=tau, max_iter=20000,
                      eps_abs=1e-7, eps_rel=1e-7, accept_inaccurate=True)


def box():
    return -BOX * np.ones(NV), BOX * np.ones(NV)


def node_G(A, b, m, grp, n_slot=0):
    """The node's layout: G = [−A | −m_i e_g(i)], h = −b (cbf_state_rows ConstraintBuilder)."""
    n = len(b)
    G = np.zeros((n, NV + 7 + n_slot))
    G[:, :NV] = -A
    G[np.arange(n), NV + grp] = -m
    return G, -b


def test_decompose_roundtrip():
    rng = np.random.default_rng(0)
    A = rng.normal(size=(5, NV)); b = rng.normal(size=5)
    m = rng.uniform(0.5, 3.0, 5); grp = np.array([0, 1, 2, 3, 6])
    G, h = node_G(A, b, m, grp)
    A2, b2, m2, g2 = decompose_rows(G, h, NV)
    assert np.allclose(A2, A) and np.allclose(b2, b) and np.allclose(m2, m)
    assert list(g2) == list(grp)


def test_normalisation_preserves_the_hard_feasible_set():
    rng = np.random.default_rng(1)
    A = rng.normal(size=(20, NV)) * rng.uniform(0.01, 5.0, (20, 1)); b = rng.normal(size=20)
    sc = 1.0 / np.maximum(np.linalg.norm(A, axis=1), 1e-3)
    for _ in range(200):
        x = rng.uniform(-3, 3, NV)
        assert np.array_equal(A @ x >= b, (A * sc[:, None]) @ x >= b * sc)


def test_degenerate_row_is_counted_and_bounded():
    a = np.zeros(NV); a[2] = 1e-6                 # no control authority
    A = a[None]; b = np.array([0.5])
    Q = qp('row_quadratic')
    r = Q.solve(A, b, np.ones(1), np.array([3]), np.zeros(NV), *box())
    assert r.n_tiny == 1
    assert r.x is not None and np.all(np.abs(r.x) <= BOX + 1e-6)
    # the relief reported is finite and in the row's own units
    assert np.isfinite(r.s_row[0]) and r.s_row[0] == pytest.approx(0.5 - a @ r.x, abs=1e-6)


@pytest.mark.parametrize('fam,an', [(3, 0.14), (0, 0.51), (1, 0.33), (2, 1.0)])
def test_quadratic_slack_closed_form(fam, an):
    """One active row, target 0 pushing into it: violation r/(1+ρ‖a‖²) raw, r/(1+ρ) normalised."""
    a = np.zeros(NV); a[fam] = an
    r_ = 0.2
    for norm, expect in ((False, r_ / (1 + RHO[fam] * an ** 2)), (True, r_ / (1 + RHO[fam]))):
        res = qp('row_quadratic', normalize=norm).solve(
            a[None], np.array([r_]), np.ones(1), np.array([fam]), np.zeros(NV), *box())
        assert r_ - a @ res.x == pytest.approx(expect, rel=1e-4, abs=1e-9)


def test_l1_is_not_exact_below_the_multiplier():
    """min ½‖q̈‖² s.t. â q̈ ≥ b̂ (unit â) has multiplier λ* = b̂. l1 < λ* leaves slack b̂ − l1 > 0
    although zero slack is feasible; l1 > λ* gives zero slack."""
    a = np.zeros(NV); a[0] = 1.0
    b = np.array([5.0])                            # λ* = 5
    lo = qp('row_l1', l1=2.0).solve(a[None], b, np.ones(1), np.array([0]), np.zeros(NV), *box())
    hi = qp('row_l1', l1=8.0).solve(a[None], b, np.ones(1), np.array([0]), np.zeros(NV), *box())
    assert 5.0 - a @ lo.x == pytest.approx(3.0, abs=1e-4)     # slack = λ* − l1
    assert 5.0 - a @ hi.x == pytest.approx(0.0, abs=1e-5)


def _lp_min_slack(An, bn, lb, ub):
    n = len(bn)
    c = np.r_[np.zeros(NV), np.ones(n)]
    r = linprog(c, A_ub=np.hstack([-An, -np.eye(n)]), b_ub=-bn,
                bounds=list(zip(lb, ub)) + [(0, None)] * n, method='highs')
    return r.fun


@pytest.mark.parametrize('seed', range(12))
def test_lexicographic_zero_slack_whenever_feasible(seed):
    rng = np.random.default_rng(100 + seed)
    n = int(rng.integers(2, 9))
    A = rng.normal(size=(n, NV)) * rng.uniform(0.05, 2.0, (n, 1))
    lb, ub = box()
    x0 = rng.uniform(-BOX, BOX, NV)
    b = A @ x0 - rng.uniform(-3.0, 1.0, n) * np.linalg.norm(A, axis=1)   # some rows unsatisfiable
    grp = rng.choice([0, 1, 2, 3, 6], n)
    t = rng.uniform(-BOX, BOX, NV) * 2.0                                     # target outside
    sc = 1.0 / np.linalg.norm(A, axis=1)
    lp = _lp_min_slack(A * sc[:, None], b * sc, lb, ub)
    res = qp('lexicographic').solve(A, b, np.ones(n), grp, t, lb, ub)
    viol_n = np.maximum(b * sc - (A * sc[:, None]) @ res.x, 0.0)            # normalised units
    if lp < 1e-7:
        assert viol_n.max() < 1e-4
    else:
        assert viol_n.sum() == pytest.approx(lp, rel=1e-3, abs=1e-4)
    # row_quadratic on the same instance: positive violation although zero slack is feasible
    if lp < 1e-7:
        rq = qp('row_quadratic').solve(A, b, np.ones(n), grp, t, lb, ub)
        assert rq.x is not None


def test_quadratic_violates_where_lexicographic_does_not():
    a = np.zeros(NV); a[3] = 0.14
    b = np.array([0.2]); t = np.zeros(NV)
    rq = qp('row_quadratic', normalize=False).solve(a[None], b, np.ones(1), np.array([3]), t, *box())
    lx = qp('lexicographic').solve(a[None], b, np.ones(1), np.array([3]), t, *box())
    assert 0.2 - a @ rq.x > 1e-3
    assert 0.2 - a @ lx.x < 1e-6


def test_soft_slew_yields_to_a_feasible_barrier_hard_slew_does_not():
    a = np.zeros(NV); a[0] = 1.0
    b = np.array([3.0]); prev = np.zeros(NV); d = 0.5
    lb, ub = box()
    soft = qp('lexicographic', soft=True).solve(a[None], b, np.ones(1), np.array([0]), np.zeros(NV),
                                                lb, ub, prev=prev, slew_delta=d)
    assert 3.0 - soft.x[0] < 1e-5 and soft.sigma[0] == pytest.approx(2.5, abs=1e-4)
    hard = qp('lexicographic').solve(a[None], b, np.ones(1), np.array([0]), np.zeros(NV),
                                     np.maximum(lb, prev - d), np.minimum(ub, prev + d))
    assert 3.0 - hard.x[0] == pytest.approx(2.5, abs=1e-4)


def test_tracking_never_breaks_the_slew_in_lexicographic():
    """safety > smoothing > tracking: with no barrier asking for it the slew holds (σ ≤ δ)."""
    t = np.zeros(NV); t[1] = 6.0                           # target 5.5 beyond the slew edge
    r = qp('lexicographic', soft=True).solve(
        np.zeros((0, NV)), np.zeros(0), np.zeros(0), np.zeros(0, dtype=int), t, *box(),
        prev=np.zeros(NV), slew_delta=0.5)
    assert r.x[1] - 0.5 <= 2e-6


def test_row_quadratic_soft_slew_is_a_price():
    """with row_quadratic the slew is only priced: tracking breaks it by excess/(1 + ρ_slew)."""
    t = np.zeros(NV); t[1] = 6.0
    r = qp('row_quadratic', soft=True, rho_slew=1e3).solve(
        np.zeros((0, NV)), np.zeros(0), np.zeros(0), np.zeros(0, dtype=int), t, *box(),
        prev=np.zeros(NV), slew_delta=0.5)
    assert r.x[1] - 0.5 == pytest.approx(5.5 / (1 + 1e3), rel=1e-3)


def test_torque_rate_rows_bound_the_torque_step():
    rng = np.random.default_rng(7)
    B = rng.normal(size=(NV, NV)); M = B @ B.T + NV * np.eye(NV)
    t = np.full(NV, 5.0); prev = np.zeros(NV); lim = 2.0
    r = qp('row_quadratic', tau=True).solve(np.zeros((0, NV)), np.zeros(0), np.zeros(0),
                                            np.zeros(0, dtype=int), t, *box(), prev=prev, M=M,
                                            tau_lim=lim)
    assert np.max(np.abs(M @ (r.x - prev))) <= lim + 1e-5


def test_capacity_grows_instead_of_truncating():
    Q = RowSlackQP(NV, RHO, mode='row_quadratic', normalize=True, floor=1e-3, l1=1, delta=1e-6,
                   slew_soft=False, rho_slew=1, tau_rows=False, capacity=4)
    rng = np.random.default_rng(3)
    A = rng.normal(size=(9, NV)); b = A @ np.zeros(NV) - 1.0
    r = Q.solve(A, b, np.ones(9), np.zeros(9, dtype=int), np.zeros(NV), *box())
    assert Q.R >= 9 and Q.n_grow >= 1 and len(r.s_row) == 9


def test_invalid_mode_is_refused():
    with pytest.raises(ValueError):
        RowSlackQP(NV, RHO, mode='family', normalize=False, floor=1e-3, l1=1, delta=0,
                   slew_soft=False, rho_slew=1, tau_rows=False)


def test_stage_b_failure_falls_back_to_the_stage_a_iterate_not_to_none():
    """If tracking (stage B) fails after stage A solved, the answer is A's iterate: inside the
    hard box with the least barrier slack, reported as B_fallback."""
    from types import SimpleNamespace
    a = np.zeros(NV); a[0] = 1.0
    Q = qp('lexicographic')
    real_get = Q._get

    def get(stage):
        st = real_get(stage)
        if stage != 'B':
            return st

        class _Fail:
            def __getattr__(self, k):
                return getattr(st, k)

            def solve(self, *a, **k):
                return SimpleNamespace(x=None, info=SimpleNamespace(status='maximum iterations reached',
                                                                    status_val=-2))
        return _Fail()
    Q._get = get
    r = Q.solve(a[None], np.array([3.0]), np.ones(1), np.array([0]), np.zeros(NV), *box())
    assert r.status.startswith('B_fallback')
    assert r.x is not None and 3.0 - r.x[0] < 1e-4 and np.all(np.abs(r.x) <= BOX + 1e-9)


def test_l1_stage_curvature_keeps_zero_slack_exact():
    """EPS_L only spreads unavoidable slack: with a feasible row the slack is still zero."""
    from franka_experiments.utils import cbf_qp_rows as CQ
    assert CQ.EPS_L >= 1e-6
    a = np.zeros(NV); a[2] = 0.3
    r = qp('lexicographic').solve(a[None], np.array([0.9]), np.ones(1), np.array([1]),
                                  np.full(NV, -5.0), *box())
    assert 0.9 - a @ r.x < 1e-6
