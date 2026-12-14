"""R6 TPPC v0 (utils/tppc.py): essential unit checks. Pure numpy, no ROS."""
import numpy as np
import pytest

from franka_experiments.utils import tppc

NV = 7
KW = dict(d_safe=0.10, r_o=0.05, h_e=0.10, h_cut=0.10, h_commit=0.05, k_c=3.0, v_c=0.25, a_max=2.5,
          max_bias=8.0, max_jerk=1e6, damping=0.05, turn_tau=0.3, w_rate=1e6)


def _jp():
    J = np.zeros((3, NV))
    J[:, :3] = np.eye(3)          # CP moves like the first three joints
    return J


def _preview(p_ee, pts, H=1.5):
    K = len(pts)
    return dict(stamp=0.0, p_ee=np.asarray(p_ee, float), tau=np.linspace(H / K, H, K),
                P=np.asarray(pts, float))


def _geom(p, o, v_o=None, offset=0.0):
    p, o = np.asarray(p, float), np.asarray(o, float)
    n = (p - o) / np.linalg.norm(p - o)
    h_bar = np.linalg.norm(p - o) - offset - 0.10
    return (h_bar, _jp(), n, 'cp', p, o, v_o, offset)


def test_parse_preview_roundtrip_and_malformed():
    data = [1.0, 0.1, 0.2, 0.3, 2, 0.5, 1.0, 1, 2, 3, 4, 5, 6]
    pv = tppc.parse_preview(data)
    assert pv['P'].shape == (2, 3) and np.allclose(pv['P'][1], [4, 5, 6]) and np.allclose(pv['tau'], [0.5, 1.0])
    assert tppc.parse_preview([1.0, 0, 0, 0, 3, 0.1]) is None


def test_blocked_path_engages_while_far_and_clear_path_does_not():
    p = np.array([0.0, 0.0, 0.0])
    o = np.array([0.0, 0.40, 0.0])                     # obstacle surface point 0.40 m ahead
    # task goes straight through the obstacle -> engaged although the CP is 0.4 m away
    pv = _preview(p, [[0.0, y, 0.0] for y in np.linspace(0.1, 1.0, 10)])
    h, _, _ = tppc.predict_conflict(pv, p, o, np.array([0, -1.0, 0]), np.zeros(3), 0.05, 0.0, 0.10, 0.10)
    assert h < 0.0
    # task goes the other way -> not engaged
    pv2 = _preview(p, [[0.0, -y, 0.0] for y in np.linspace(0.1, 1.0, 10)])
    h2, _, _ = tppc.predict_conflict(pv2, p, o, np.array([0, -1.0, 0]), np.zeros(3), 0.05, 0.0, 0.10, 0.10)
    assert h2 > 0.10


def test_moving_obstacle_whose_prediction_misses_does_not_engage():
    p = np.zeros(3)
    o = np.array([0.0, 0.0, 0.20])                     # close now, moving away fast
    pv = _preview(p, [[0.0, 0.0, 0.0]] * 10)           # task holds still
    h, _, _ = tppc.predict_conflict(pv, p, o, np.array([0, 0, -1.0]), np.array([0, 0, 0.5]), 0.05, 0.0, 0.10, 0.10)
    assert h == pytest.approx(0.20 + 0.05 - 0.05 + 0.5 * 0.15 - 0.10, abs=1e-6)  # first sample tau = 0.15 s
    assert h > 0.10


@pytest.mark.parametrize('side', [+1.0, -1.0])
def test_tangent_follows_the_preview_side(side):
    """CP below the obstacle on x; the task's clear point lies on +-z beyond it: tangent points to that side."""
    p = np.array([0.0, 0.0, 0.0])
    o = np.array([0.0, 0.15, 0.0])
    pts = [[0.0, 0.1 * k, side * 0.02 * k] for k in range(1, 11)]
    st = tppc.TPPCState()
    g = _geom(p, o)
    diag = {}
    tppc.tppc_step(st, np.zeros(NV), np.zeros(NV), g, _preview(p, pts), 0.01, diag=diag, **KW)
    assert diag['src'] == 'goal' and np.sign(st.t[2]) == side and abs(st.t[1]) < 1e-9


def test_never_reduces_task_tangential_push_and_cuts_inward_only_when_closing():
    p = np.zeros(3)
    o = np.array([0.0, 0.12, 0.0])                     # near: h_bar = 0.02
    pts = [[0.0, 0.05 * k, 0.03 * k] for k in range(1, 11)]
    J = _jp()
    # strong task push along +z (tangent side) and into the obstacle (+y), arm closing (v_y > 0)
    qdd = np.zeros(NV); qdd[1] = 1.0; qdd[2] = 5.0
    qd = np.zeros(NV); qd[1] = 0.1
    st = tppc.TPPCState()
    b = tppc.tppc_step(st, qdd, qd, _geom(p, o), _preview(p, pts), 0.01, **KW)
    a_new = J @ (qdd + b)
    assert a_new[2] >= 5.0 - 1e-6                      # tangential push not reduced
    assert a_new[1] < 1.0 * 0.5                        # inward push cut while closing
    # separating: inward-pointing task accel is NOT cut
    st2 = tppc.TPPCState()
    qd2 = np.zeros(NV); qd2[1] = -0.1
    b2 = tppc.tppc_step(st2, qdd, qd2, _geom(p, o), _preview(p, pts), 0.01, **KW)
    assert (J @ (qdd + b2))[1] == pytest.approx(1.0, abs=0.05)


def test_zero_bias_without_preview_or_geometry_and_jerk_bound():
    st = tppc.TPPCState()
    assert not np.any(tppc.tppc_step(st, np.ones(NV), np.zeros(NV), None, None, 0.01, **KW))
    kw = dict(KW, max_jerk=10.0)
    p = np.zeros(3); o = np.array([0.0, 0.12, 0.0])
    pts = [[0.0, 0.05 * k, 0.03 * k] for k in range(1, 11)]
    st = tppc.TPPCState()
    b = tppc.tppc_step(st, np.zeros(NV), np.zeros(NV), _geom(p, o), _preview(p, pts), 0.01, **kw)
    assert np.linalg.norm(b) <= 10.0 * 0.01 + 1e-12


def test_commit_never_flips_near_contact():
    p = np.zeros(3); o = np.array([0.0, 0.12, 0.0])    # h_bar = 0.02 < h_commit
    st = tppc.TPPCState(t=np.array([0.0, 0.0, 1.0]))
    pts = [[0.0, 0.05 * k, -0.03 * k] for k in range(1, 11)]   # goal now on -z
    tppc.tppc_step(st, np.zeros(NV), np.zeros(NV), _geom(p, o), _preview(p, pts), 0.01, **KW)
    assert st.t[2] > 0.99


# ── v1: soft circulation row (utils/tppc.py circulation_row / soft_guarded_problem) ──────────────────────────
def _coupled_jp():
    """A Jacobian whose joint rows for t = e_z and n = e_y are NOT orthogonal (t^T J J^T n != 0)."""
    J = np.zeros((3, NV))
    J[0, 0] = 1.0
    J[1, 1] = 1.0
    J[2, 1] = 0.8      # joint 2 moves the CP along n AND t
    J[2, 2] = 0.6
    return J


def test_v1_row_definition_and_joint_space_coupling():
    J = _coupled_jp()
    n = np.array([0.0, 1.0, 0.0])
    t = np.array([0.0, 0.0, 1.0])                      # Cartesian t ⟂ n
    st = tppc.TPPCState(t=t, w=0.5)
    geom = (0.05, J, n, 'cp', np.zeros(3), np.array([0.0, -0.1, 0.0]), None, 0.0)
    jd = np.array([0.0, 0.0, 0.3])
    r = tppc.circulation_row(st, geom, jd, np.zeros(NV), k_c=3.0, v_c=0.25, a_max=2.5)
    assert np.allclose(r['c'], J.T @ t) and np.allclose(r['a_n'], J.T @ n)
    assert r['a_req'] == pytest.approx(0.5 * 0.75) and r['d'] == pytest.approx(0.5 * 0.75 - 0.3)
    assert abs(t @ n) < 1e-12 and abs(r['kappa']) > 0.5     # Cartesian orthogonal, joint rows coupled
    assert tppc.circulation_row(tppc.TPPCState(t=t, w=0.0), geom, jd, np.zeros(NV),
                                k_c=3.0, v_c=0.25, a_max=2.5) is None


def _solve_guarded(c, d, a_n, an_base, rho=1000.0):
    import osqp
    from franka_experiments.utils import wei_circulation as wei
    from franka_experiments.utils.cbf_qp_assembly import build_qp_objective
    from franka_experiments.utils.cbf_state_rows import N_SLACK
    P, q = build_qp_objective(NV, N_SLACK, {})
    Ps, _ = wei.soft_objective(P, q, rho)
    lb = np.r_[-10 * np.ones(NV), np.zeros(N_SLACK)]
    ub = np.r_[10 * np.ones(NV), np.full(N_SLACK, np.inf)]
    G = np.zeros((1, NV + N_SLACK))                    # one inert baseline row
    Ax, l, u, _ = tppc.soft_guarded_problem(G, np.array([1.0]), c, d, a_n, an_base, lb, ub,
                                            np.zeros(N_SLACK), n_slack=N_SLACK, block=1, tol=1e-6)
    prob = osqp.OSQP()
    prob.setup(P=Ps, q=np.zeros(Ps.shape[0]), A=Ax, l=l, u=u, verbose=False, eps_abs=1e-7, eps_rel=1e-7)
    return prob.solve().x


def test_v1_guard_blocks_coupling_into_the_obstacle_and_slack_relaxes_only_when_needed():
    J = _coupled_jp()
    n, t = np.array([0.0, 1.0, 0.0]), np.array([0.0, 0.0, 1.0])
    c, a_n = J.T @ t, J.T @ n
    # nominal 0, baseline q̈ = 0 -> an_base = 0. Without the guard the min-norm fix (∝ c) would move the CP
    # along n as well (coupling); with it the normal acceleration stays >= the baseline's.
    x = _solve_guarded(c, 1.0, a_n, 0.0)
    # quadratic slack: s_c = r / (1 + rho |c|^2) = 1/1001 -> satisfied within 1 % of the requested increase
    assert c @ x[:NV] == pytest.approx(1.0, abs=2e-3) and x[-1] < 0.01 * 1.0
    assert a_n @ x[:NV] >= -1e-6
    xf = (c / (c @ c)) * 1.0                                                   # unguarded min-norm fix
    assert abs(a_n @ xf) > 0.1                                                 # the coupling is real
    # a demand beyond the box is RELAXED through s_c, never through a family slack
    x2 = _solve_guarded(c, 1e3, a_n, 0.0)
    assert x2[-1] > 1.0 and np.all(x2[NV:NV + 7] <= 1e-5) and np.all(np.abs(x2[:NV]) <= 10 + 1e-2)


def test_v1_progress_cos():
    pv = _preview(np.zeros(3), [[0.0, 0.1 * k, 0.0] for k in range(1, 11)])
    assert tppc.task_progress_cos(np.array([0.0, 1.0, 0.0]), pv) == pytest.approx(1.0)
    assert np.isnan(tppc.task_progress_cos(None, pv))


# ── v2: multi-policy rollout selection ───────────────────────────────────────────────────────────────────────
def test_v2_candidates_span_the_tangent_plane():
    n = np.array([0.0, -1.0, 0.0])
    c = tppc.candidate_basis(n, np.array([0.0, 0.3, 0.2]), None)
    assert len(c) == 4 and all(abs(u @ n) < 1e-12 and abs(np.linalg.norm(u) - 1) < 1e-12 for u in c)
    assert np.allclose(c[0], [0, 0, 1]) and np.allclose(c[1], -c[0]) and abs(c[0] @ c[2]) < 1e-12
    assert np.allclose(c[3], -c[2])


def _v2_kw(p, o, pts, qd0=None):
    n = (p - o) / np.linalg.norm(p - o)
    pv = _preview(p, pts)
    ref = tppc._preview_interp(pv, p)
    dg = ref[1][-1] - ref[1][0]
    return n, dict(p0=p, q0=np.zeros(NV), qd0=np.zeros(NV) if qd0 is None else qd0, Jp=_jp(),
                   c0=o - 0.05 * n, v_o=np.zeros(3), r_o=0.05, offset=0.0, d_safe=0.10, w=1.0, ref=ref,
                   d_task=dg / np.linalg.norm(dg), lo=-10 * np.ones(NV), hi=10 * np.ones(NV),
                   qd_max=2 * np.ones(NV), q_lo=-3 * np.ones(NV), q_hi=3 * np.ones(NV), H=1.0, N=10,
                   k_c=3.0, v_c=0.25, a_max=2.5, h_cut=0.10, damping=0.05)


def test_v2_rollout_prefers_the_side_the_task_continues_on_and_keeps_clearance():
    """Static obstacle on the path; the task passes it on +z. +z must cost less than -z, and no candidate
    rollout may predict a d_safe violation from a safe start (the modelled barrier response)."""
    p, o = np.zeros(3), np.array([0.0, 0.25, 0.0])
    pts = [[0.0, 0.05 * k, 0.012 * k * k] for k in range(1, 11)]
    n, kw = _v2_kw(p, o, pts)
    cands = tppc.candidate_basis(n, np.array([0.0, 0.0, 1.0]), kw['d_task'])
    res = [tppc.rollout_cost(u, **kw) for u in cands]
    up = int(np.argmax([u[2] for u in cands]))
    down = int(np.argmin([u[2] for u in cands]))
    assert res[up][0] < res[down][0]
    assert all(r[1]['h_min'] > -0.01 and np.isfinite(r[0]) for r in res)


def test_v2_hysteresis_dwell_and_safety_override():
    cands = tppc.candidate_basis(np.array([0.0, -1.0, 0.0]), np.array([0.0, 0.0, 1.0]), None)
    v2 = tppc.TPPCV2State()
    tppc.select_policy(v2, 0.0, cands, np.array([0.0, 1.0, 1.0, 1.0]), np.zeros(4), hysteresis=0.2, dwell=0.4)
    assert v2.k == 0
    # slightly better elsewhere: held (hysteresis)
    tppc.select_policy(v2, 1.0, cands, np.array([0.0, 1.0, -0.1, 1.0]), np.zeros(4), hysteresis=0.2, dwell=0.4)
    assert v2.k == 0 and v2.switches == 0
    # clearly better elsewhere: switches, then held during the dwell even if another becomes better
    tppc.select_policy(v2, 2.0, cands, np.array([0.0, 1.0, -1.0, 1.0]), np.zeros(4), hysteresis=0.2, dwell=0.4)
    assert v2.k == 2 and v2.switches == 1
    tppc.select_policy(v2, 2.1, cands, np.array([-5.0, 1.0, 0.0, 1.0]), np.zeros(4), hysteresis=0.2, dwell=0.4)
    assert v2.k == 2
    # ... unless the held policy is predicted to violate d_safe and another is not
    tppc.select_policy(v2, 2.2, cands, np.array([-5.0, 1.0, 0.0, 1.0]), np.array([0.0, 0.0, 0.02, 0.0]),
                       hysteresis=0.2, dwell=0.4)
    assert v2.k == 0 and v2.switches == 2
