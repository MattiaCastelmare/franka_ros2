"""compute_opts (2026-12-01, experiment/cbf-reactivity): each optimisation against the code it
replaces, on the same inputs. Unit level only; the node-level regression is the offline replay of
recorded cells (evidence `cbf_reactivity/compute_opts_20261201/`).

Bit-identical where the arithmetic is unchanged (o5, o6, o8 data path), within the last bits where
only the evaluation order changes (o7), within the solver tolerance where a different but
mathematically identical QP is solved (o2, o3).
"""
import os
from types import SimpleNamespace

import numpy as np
import pytest

from franka_experiments.utils.compute_opts import VALID, parse_compute_opts
from franka_experiments.utils.cbf_qp_assembly import tangential_bias, tangential_bias_vec
from franka_experiments.utils.cbf_qp_rows import RowSlackQP
from franka_experiments.utils.cbf_state_rows import (
    G_CAP, G_OBS, G_QLIM, G_SC, ConstraintSnap, _median_exact)
from franka_experiments.utils.evasion_direction import lateral_direction

NV = 7
RHO = [1e3, 1e3, 1e2, 1e2, 1e1, 1e1, 1e3]


# ── parsing / defaults ────────────────────────────────────────────────────────

def test_parse():
    assert parse_compute_opts('') == frozenset()
    assert parse_compute_opts(None) == frozenset()
    assert parse_compute_opts(' o2 , O7 ') == {'o2', 'o7'}
    assert parse_compute_opts('all') == frozenset(VALID)
    for bad in ('o4', 'o1', 'all,o2', 'fast'):
        with pytest.raises(ValueError):
            parse_compute_opts(bad)


def test_yaml_default_is_empty_and_spec_declares_it():
    import yaml
    from franka_experiments.utils.config import CBF_PARAM_SPEC
    path = os.path.join(os.path.dirname(__file__), '..', 'config', 'fr3_control.yaml')
    with open(path) as f:
        assert yaml.safe_load(f)['params']['compute_opts'] == ''
    assert CBF_PARAM_SPEC['compute_opts'][0] == 'str'


def test_shipped_yaml_declares_through_the_spec():
    """The whole shipped params block goes through declare_from_spec (the node's own path) on a
    stub node. Regression for the first version of this key, whose spec rejected '' as an empty
    string: the node would not have started on the shipped YAML."""
    import yaml
    from franka_experiments.utils.config import CBF_PARAM_SPEC
    from franka_experiments.utils.params import declare_from_spec

    class _P:
        def __init__(self, v):
            self.value = v

    class _Log:
        def error(self, *a, **k): pass
        warn = warning = info = error

    class _Node:
        def __init__(self):
            self._v = {}
        def declare_parameter(self, name, default, *a, **k):
            self._v[name] = default
            return _P(default)
        def get_parameter(self, name):
            return _P(self._v[name])
        def get_logger(self):
            return _Log()

    path = os.path.join(os.path.dirname(__file__), '..', 'config', 'fr3_control.yaml')
    with open(path) as f:
        params = yaml.safe_load(f)['params']
    P = declare_from_spec(_Node(), params, CBF_PARAM_SPEC, source=path)
    assert P.compute_opts == '' and parse_compute_opts(P.compute_opts) == frozenset()


def test_row_slack_qp_defaults_are_historical():
    q = RowSlackQP(NV, RHO, mode='lexicographic', normalize=True, floor=1e-3, l1=1.0, delta=1e-5,
                   slew_soft=False, rho_slew=1.0, tau_rows=False)
    assert (q.certificate_skip, q.capacity_policy, q.skip_unchanged) == (False, 'grow', False)


# ── o7: tangential bias ───────────────────────────────────────────────────────

def _con(A, h, group):
    n = A.shape[0]
    return ConstraintSnap(
        A=A, h_bar=np.asarray(h, float), jdot_qdot=np.zeros(n), G=None, t_dist=0.0,
        links=tuple(f'l#{i}' for i in range(n)), d_obs_min=float(np.min(h)) if n else np.inf,
        group=np.asarray(group), d_sc_min=np.inf, v_obs=np.zeros(n), b_ff=None,
        cap_v=np.zeros(0), n_cap=0, n_rtr=0)


@pytest.mark.parametrize('seed', range(200))
def test_o7_tangential_bias_vec_matches_loop(seed):
    rng = np.random.default_rng(seed)
    n = int(rng.integers(0, 9))
    A = rng.normal(size=(n, NV)) * rng.choice([1e-7, 0.1, 1.0], size=(n, 1))
    h = rng.uniform(-0.05, 0.5, size=n)
    grp = rng.choice([G_OBS, G_SC, G_QLIM, G_CAP], size=n)
    con = _con(A, h, grp)
    qn = rng.normal(size=NV) * rng.choice([0.0, 1e-10, 1.0, 5.0])
    qd = rng.normal(size=NV) * rng.choice([0.0, 1e-3, 0.3])
    kw = dict(gain=float(rng.choice([0.0, 0.5, 1.0])), engage_margin=0.30,
              max_bias=float(rng.choice([0.0, 2.0])))
    d1, d2 = {}, {}
    b1 = tangential_bias(qn, qd, con, diag=d1, **kw)
    b2 = tangential_bias_vec(qn, qd, con, diag=d2, **kw)
    np.testing.assert_allclose(b2, b1, rtol=1e-12, atol=1e-13)
    assert d1.keys() == d2.keys()
    for k in d1:
        if isinstance(d1[k], str):
            assert d1[k] == d2[k], k
        else:
            assert d2[k] == pytest.approx(d1[k], rel=1e-12, abs=1e-13), k


# ── o5: lateral direction and median ──────────────────────────────────────────

@pytest.mark.parametrize('seed', range(200))
def test_o5_lateral_direction_fast_is_bit_identical(seed):
    rng = np.random.default_rng(seed)
    v = rng.normal(size=3) * rng.choice([0.05, 1.0])
    Jp = rng.normal(size=(3, NV)) * rng.choice([1e-6, 0.3, 1.0])
    qmax = rng.uniform(0.5, 2.6, size=NV)
    qmin = None if seed % 2 else -rng.uniform(0.2, 2.6, size=NV)
    d = rng.normal(size=3) * rng.choice([0.0, 1.0])
    kw = dict(v_min=float(rng.choice([0.0, 0.15])), qdot_min=qmin)
    e1 = lateral_direction(v, Jp, qmax, d, **kw)
    e2 = lateral_direction(v, Jp, qmax, d, fast=True, **kw)
    if e1 is None:
        assert e2 is None
    else:
        assert np.array_equal(e1, e2)


@pytest.mark.parametrize('seed', range(300))
def test_o5_median_exact_is_bit_identical(seed):
    rng = np.random.default_rng(seed)
    n = int(rng.integers(1, 65))
    vals = list(rng.normal(size=n) * rng.choice([1e-3, 1.0, 1e3]))
    if seed % 7 == 0:
        vals = [round(x, 1) for x in vals]           # ties
    a = float(np.median(vals))
    b = _median_exact(vals)
    assert (a == b) or (np.isnan(a) and np.isnan(b))


# ── o6: frame cache ───────────────────────────────────────────────────────────

def test_o6_frame_cache_is_bit_identical():
    pin = pytest.importorskip('pinocchio')
    from franka_experiments.utils.kinematics import CBFKinematics, build_urdf_no_hand
    model = pin.buildModelFromUrdf(build_urdf_no_hand())
    k0, k1 = CBFKinematics(model), CBFKinematics(model)
    k1.frame_cache = True
    rng = np.random.default_rng(0)
    frames = [model.getFrameId(f.name) for f in model.frames][1:]
    for _ in range(20):
        q = rng.uniform(-1.5, 1.5, size=model.nq)
        qd = rng.normal(size=model.nv)
        for k in (k0, k1):
            k.update(q, qd)
        for _ in range(3):                           # repeated queries hit the cache
            for f in frames[::3]:
                p = rng.normal(size=3) * 0.1 + k0.data.oMf[f].translation
                a0, b0 = k0.point_jacobian(f, p)
                a1, b1 = k1.point_jacobian(f, p)
                assert np.array_equal(a0, a1) and np.array_equal(b0, b1)
                assert np.array_equal(k0.point_jacobian_pos(f, p), k1.point_jacobian_pos(f, p))
    # the cache is emptied by update(): a new state never reads the old frame Jacobian
    q = rng.uniform(-1.5, 1.5, size=model.nq)
    k1.update(q, np.zeros(model.nv)); k0.update(q, np.zeros(model.nv))
    f = frames[-1]
    p = k0.data.oMf[f].translation.copy()
    assert np.array_equal(k0.point_jacobian(f, p)[0], k1.point_jacobian(f, p)[0])


# ── o2 / o3 / o8: the P2 QP ───────────────────────────────────────────────────

def _qp(**kw):
    return RowSlackQP(NV, RHO, mode='lexicographic', normalize=True, floor=1e-3, l1=1.0,
                      delta=1e-5, slew_soft=False, rho_slew=1.0, tau_rows=False, max_iter=20000,
                      eps_abs=1e-7, eps_rel=1e-7, **kw)


def _instance(rng, n, feasible_at_target=False):
    A = rng.normal(size=(n, NV))
    target = rng.normal(size=NV) * 3.0
    if feasible_at_target:
        b = A @ np.clip(target, -10, 10) - rng.uniform(0.0, 1.0, size=n)
    else:
        b = A @ rng.normal(size=NV) + rng.uniform(-0.5, 2.0, size=n)
    grp = rng.choice([G_OBS, G_SC, G_QLIM, G_CAP], size=n)
    m = np.ones(n)
    return A, b, m, grp, target


def _solve(Q, inst, lb=-10.0, ub=10.0, prev=None):
    A, b, m, grp, target = inst
    return Q.solve(A, b, m, grp, target, lb * np.ones(NV), ub * np.ones(NV), prev=prev)


@pytest.mark.parametrize('seed', range(40))
def test_o2_certificate_skip_same_optimum(seed):
    rng = np.random.default_rng(seed)
    inst = _instance(rng, int(rng.integers(1, 20)), feasible_at_target=bool(seed % 2))
    r0 = _solve(_qp(), inst)
    Q = _qp(certificate_skip=True)
    r1 = _solve(Q, inst)
    assert r0.x is not None and r1.x is not None
    np.testing.assert_allclose(r1.x, r0.x, atol=2e-4)
    if seed % 2:                                     # target clipped is a certificate
        assert Q.n_cert_skip == 1 and r1.n_solves == 1 and r1.lex_sum == 0.0


def test_o2_no_certificate_when_rows_conflict():
    # two opposite rows that cannot both hold: no certificate, stage A runs
    A = np.zeros((2, NV)); A[0, 0], A[1, 0] = 1.0, -1.0
    b = np.array([1.0, 1.0])
    Q = _qp(certificate_skip=True)
    r = Q.solve(A, b, np.ones(2), np.array([G_OBS, G_OBS]), np.zeros(NV),
                -10 * np.ones(NV), 10 * np.ones(NV))
    assert Q.n_cert_skip == 0 and r.n_solves == 2 and r.lex_sum > 0.5


def test_o2_certificate_needs_exact_satisfaction_and_box():
    A = np.zeros((1, NV)); A[0, 0] = 1.0
    t = np.zeros(NV); t[0] = 0.5
    assert RowSlackQP._zero_slack_certificate(A, np.array([0.5]), np.array([True]), t,
                                              -np.ones(NV), np.ones(NV), None) is not None
    assert RowSlackQP._zero_slack_certificate(A, np.array([0.5 + 1e-12]), np.array([True]), t,
                                              -np.ones(NV), np.ones(NV), None) is None
    prev = np.zeros(NV); prev[0] = 2.0              # satisfies the row but leaves the box
    assert RowSlackQP._zero_slack_certificate(A, np.array([0.6]), np.array([True]), t,
                                              -np.ones(NV), np.ones(NV), prev) is None


def test_o3_buckets_and_dwell():
    assert [RowSlackQP._bucket(n) for n in (0, 1, 8, 9, 29, 47, 64, 65, 83, 129, 300)] == \
        [8, 8, 8, 16, 32, 48, 64, 80, 96, 256, 512]
    Q = _qp(capacity_policy='bucket')
    rng = np.random.default_rng(1)

    def ok(n):                                       # well-posed: no failure, so no reset()
        r = _solve(Q, _instance(rng, n, feasible_at_target=True))
        assert r.status == 'solved', r.status
    ok(30); assert Q.R == 32
    ok(70); assert Q.R == 80                                     # grows at once
    for k in range(RowSlackQP.SHRINK_DWELL - 1):
        ok(30); assert Q.R == 80                                 # dwell
    ok(30); assert Q.R == 32                                     # shrinks
    assert ('B', 32) in Q._inst and ('B', 80) in Q._inst          # instances kept


@pytest.mark.parametrize('seed', range(30))
def test_o3_bucket_same_optimum_as_grow(seed):
    rng = np.random.default_rng(100 + seed)
    # zero-slack-feasible instances: stage B's optimum is then unique and independent of stage A's
    # numerics. (With unavoidable slack the lexicographic stage B inherits stage A's tolerance-level
    # error, and OSQP's time-based adaptive-rho schedule makes even two identical calls differ; that
    # case is measured against same-configuration repeats in the replay regression.)
    insts = [_instance(rng, int(rng.integers(1, 90)), feasible_at_target=True) for _ in range(6)]
    Q0, Q1 = _qp(), _qp(capacity_policy='bucket')
    for inst in insts:
        r0, r1 = _solve(Q0, inst), _solve(Q1, inst)
        np.testing.assert_allclose(r1.x, r0.x, atol=2e-4)


@pytest.mark.parametrize('seed', range(20))
def test_o8_skip_unchanged_same_iterates(seed):
    """Same A, changing bounds/target (the 100 Hz pattern between two 50 Hz rebuilds)."""
    rng = np.random.default_rng(200 + seed)
    A, b, m, grp, target = _instance(rng, int(rng.integers(1, 30)), feasible_at_target=True)
    b = b - 0.3                                       # margin, so the perturbed bounds stay feasible
    Q0, Q1 = _qp(), _qp(skip_unchanged=True)
    for k in range(6):
        if k == 3:
            A = A + 0.01 * rng.normal(size=A.shape)                 # a rebuild
        bk = b + 0.05 * rng.normal(size=b.shape)
        tk = target + 0.1 * rng.normal(size=NV)
        r0 = _solve(Q0, (A, bk, m, grp, tk))
        r1 = _solve(Q1, (A, bk, m, grp, tk))
        np.testing.assert_allclose(r1.x, r0.x, atol=1e-6)
    st = Q1._inst[('B', Q1.R)]
    assert st.n_skip_Ax >= 4 and st.n_skip_Px >= 4
