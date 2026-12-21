"""Hard-constraint ablation campaign (EXPERIMENTAL, 2026-12-16): the declared box and the hard-slack solve.

Pins that
* with every term on, the declared (unrepaired) box equals the shipped hard_accel_box wherever the shipped
  box applied no repair;
* each term is removed in isolation (velocity envelope / position braking / acceleration box), and removing
  the acceleration box does not change the braking authority of the position curve;
* an empty box is reported, not repaired; the strict slew intersection does not yield;
* the production _solve: an empty declared box -> status -100 and the UNCHANGED brake fallback; a hard
  family slack (bound [0, 0]) turns a slack-feasible QP into a primal-infeasible one, reported by OSQP.
"""
from types import SimpleNamespace as NS

import numpy as np
import osqp
import pytest

from franka_experiments.nodes.cbf_safety_filter import CBFSafetyFilter
from franka_experiments.utils.cbf_hard_limits import (
    declared_hard_box, fr3_velocity_envelope, hard_accel_box, strict_slew_intersection)
from franka_experiments.utils.cbf_qp_assembly import build_qp_objective
from franka_experiments.utils.cbf_state_rows import G_OBS, N_SLACK, NV, NX

ACC = np.array([6.0, 2.585, 3.5, 4.0, 6.0, 5.5, 6.0])
BRAKE = np.minimum(np.array([15., 7.5, 10., 12.5, 15., 20., 20.]), 10.0)   # deceleration_limit capped at 10
BRAKE = np.minimum(BRAKE, ACC)                                             # as the node does
QMIN = np.array([-2.7437, -1.7837, -2.9007, -3.0421, -2.8065, 0.5445, -3.0159])
QMAX = np.array([2.7437, 1.7837, 2.9007, -0.1518, 2.8065, 4.5169, 3.0159])
QDMAX = np.array([2.62, 2.62, 2.62, 2.62, 5.26, 4.18, 5.26])
KW = dict(acc_lb=-ACC, acc_ub=ACC, qdot_max=QDMAX, v_margin=0.7, q_min=QMIN, q_max=QMAX, q_margin=0.05,
          brake_eta=0.6, brake_acc=BRAKE, dt=0.01, relax_dt=0.10)


def _shipped(q, v):
    return hard_accel_box(q, v, clip_to_limits=True, firmware_envelope=True, **KW)


def test_declared_box_equals_shipped_where_no_repair():
    rng = np.random.default_rng(1216)
    n_cmp = n_conf = 0
    for _ in range(4000):
        q = rng.uniform(QMIN, QMAX)
        v = rng.uniform(-1, 1, 7) * QDMAX * rng.choice([0.2, 0.7, 1.0])
        lb_s, ub_s = _shipped(q, v)
        lb_d, ub_d = declared_hard_box(q, v, **KW)
        ok = lb_d <= ub_d
        n_cmp += ok.sum()
        n_conf += (~ok).sum()
        np.testing.assert_array_equal(lb_d[ok], lb_s[ok])
        np.testing.assert_array_equal(ub_d[ok], ub_s[ok])
        # where the declared box is empty, the shipped one silently repaired it to a point
        assert np.all(lb_s[~ok] == ub_s[~ok])
    assert n_cmp > 10000 and n_conf > 0


def test_terms_are_removed_in_isolation():
    q = np.array([0.0, -0.7, 0.0, -0.30, 0.0, 1.57, 0.7])          # joint 4 near its upper limit
    v = np.array([0.3, 0.2, -0.1, 0.6, 0.0, 0.1, 0.0])
    h_up = np.maximum(QMAX - 0.05 - q, 0.0)
    v_pos = np.sqrt(2 * 0.6 * BRAKE * h_up)
    env_up, _ = fr3_velocity_envelope(q, margin=0.7)
    v_vel = np.minimum(0.7 * QDMAX, env_up)
    for use_v, use_p, v_ub in ((True, False, v_vel), (False, True, v_pos),
                               (True, True, np.minimum(v_vel, v_pos)), (False, False, None)):
        for use_a in (True, False):
            _, ub = declared_hard_box(q, v, use_accel=use_a, use_velocity=use_v, use_position=use_p, **KW)
            if v_ub is None:
                exp = np.full(7, np.inf)
            else:
                exp = (v_ub - v) / np.where(v_ub >= v, 0.10, 0.01)
            if use_a:
                exp = np.minimum(ACC, exp)
            np.testing.assert_allclose(ub, exp)
    # Removing the acceleration box does not change the braking authority: the position curve is the same
    # with brake_acc fixed whatever acc_lb / acc_ub are.
    kw2 = dict(KW, acc_lb=-100 * ACC, acc_ub=100 * ACC)
    _, ub1 = declared_hard_box(q, v, use_accel=False, use_velocity=False, **KW)
    _, ub2 = declared_hard_box(q, v, use_accel=False, use_velocity=False, **kw2)
    np.testing.assert_array_equal(ub1, ub2)


def test_empty_box_is_reported_not_repaired():
    q = np.array([0.0, -0.7, 0.0, -2.35, 0.0, 1.57, 0.7])
    v = np.zeros(7); v[1] = 0.7 * 2.62 + 0.2                          # 0.2 rad/s over the cap
    lb, ub = declared_hard_box(q, v, **KW)
    assert lb[1] == -ACC[1] and ub[1] == pytest.approx(-0.2 / 0.01) and lb[1] > ub[1]
    lb_s, ub_s = _shipped(q, v)
    assert lb_s[1] == ub_s[1] == -ACC[1]                             # the shipped guard pins it instead
    # no velocity / position term: no empty box from that conflict
    lb, ub = declared_hard_box(q, v, use_velocity=False, use_position=False, **KW)
    assert np.all(lb <= ub)


def test_strict_slew_does_not_yield():
    lo, hi = strict_slew_intersection(np.full(7, 3.0), np.full(7, 4.0), np.zeros(7), 0.5)
    assert np.all(lo > hi)
    lo, hi = strict_slew_intersection(np.full(7, -1.0), np.full(7, 4.0), np.zeros(7), 0.5)
    np.testing.assert_array_equal(lo, -0.5); np.testing.assert_array_equal(hi, 0.5)


def _node(box_lb, box_ub, slack_ub, hc_on=True):
    Pm, q = build_qp_objective(NV, N_SLACK, {g: 1e3 for g in range(N_SLACK)})
    return NS(P=NS(qp_row_block=1, osqp_max_iter=20000, accept_inaccurate_qp=True, k_brake=3.),
              _P_csc=Pm, _qvec=q.copy(),
              _box_lb=np.r_[box_lb, np.zeros(N_SLACK)], _box_ub=np.r_[box_ub, slack_ub],
              _state_lb=-ACC.copy(), _state_ub=ACC.copy(),
              _prev_nc=-1, _osqp_prob=None, _diag_slack=np.zeros(N_SLACK),
              _qp_fail_count=0, _fallback_count=[0, 0, 0], _hc_on=hc_on, _hc_status=1, _hc_iters=0,
              get_logger=lambda: NS(error=lambda *a, **k: None))


def test_solve_empty_declared_box_brakes_with_status():
    lb, ub = -ACC.copy(), ACC.copy(); lb[1], ub[1] = 1.0, -1.0
    node = _node(lb, ub, np.full(N_SLACK, 1e6))
    v = np.array([1., -1., .5, -.5, .2, -.2, .1])
    cmd, _, _, _, level = CBFSafetyFilter._solve(node, None, None, 0, v)
    assert node._hc_status == -100 and level == 2
    np.testing.assert_allclose(cmd, np.clip(-3. * v, -ACC, ACC))     # the unchanged fallback, shipped box
    # without the campaign flag the same box goes to OSQP (which refuses it): not -100
    node = _node(lb, ub, np.full(N_SLACK, 1e6), hc_on=False)
    CBFSafetyFilter._solve(node, None, None, 0, v)
    assert node._hc_status == -200


def test_hard_family_slack_makes_conflict_primal_infeasible():
    G = np.zeros((1, NX)); G[0, 0] = -1.0; G[0, NV + G_OBS] = -1.0
    h = np.array([-5.0])                                             # q̈_0 + s_obs >= 5, box q̈_0 <= 6
    box_ub = ACC.copy(); box_ub[0] = 4.0
    soft = _node(-ACC, box_ub, np.full(N_SLACK, 1e6))
    cmd, slack, _, _, level = CBFSafetyFilter._solve(soft, G, h, 1, np.zeros(7))
    assert level == 0 and soft._hc_status == osqp.constant('OSQP_SOLVED') and slack == pytest.approx(1.0, abs=5e-2)
    s_ub = np.full(N_SLACK, 1e6); s_ub[G_OBS] = 0.0
    hard = _node(-ACC, box_ub, s_ub)
    cmd, slack, _, _, level = CBFSafetyFilter._solve(hard, G, h, 1, np.zeros(7))
    assert level == 2 and hard._hc_status == osqp.constant('OSQP_PRIMAL_INFEASIBLE')
    # feasible hard case: the row is satisfied exactly with zero slack
    box_ub[0] = 6.0
    hard = _node(-ACC, box_ub, s_ub)
    cmd, slack, _, _, level = CBFSafetyFilter._solve(hard, G, h, 1, np.zeros(7))
    assert level == 0 and cmd[0] >= 5.0 - 2e-3 and slack <= 1e-3
