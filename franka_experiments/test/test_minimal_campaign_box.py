"""Minimal-architecture campaign (EXPERIMENTAL, 2026-12-18): STEP 4 box switches of cbf_safety_filter.

Pins that
* with the defaults, ``_step4_box`` computes exactly the previous inline STEP 4 (shipped state box, the fallback's
  snapshot of it, then the slew limit with yield);
* ``minimal_campaign_qp_slew`` false removes ONLY the slew limit from the QP box (the fallback snapshot is the
  same shipped state box);
* ``minimal_campaign_firmware_envelope`` false removes ONLY the FR3 position-dependent envelope from the QP box:
  the flat cap ``0.7·q̇_max``, the acceleration box and the position braking curve stay, and the fallback
  snapshot keeps the shipped box (with the envelope).
"""
from types import SimpleNamespace as NS

import numpy as np
import pytest

from franka_experiments.nodes.cbf_safety_filter import CBFSafetyFilter
from franka_experiments.utils.cbf_hard_limits import apply_slew_limit, fr3_velocity_envelope, hard_accel_box
from franka_experiments.utils.cbf_state_rows import N_SLACK, NV

ACC = np.array([6.0, 2.585, 3.5, 4.0, 6.0, 5.5, 6.0])
BRAKE = np.minimum(np.minimum(np.array([15., 7.5, 10., 12.5, 15., 20., 20.]), 10.0), ACC)
QMIN = np.array([-2.7437, -1.7837, -2.9007, -3.0421, -2.8065, 0.5445, -3.0159])
QMAX = np.array([2.7437, 1.7837, 2.9007, -0.1518, 2.8065, 4.5169, 3.0159])
QDMAX = np.array([2.62, 2.62, 2.62, 2.62, 5.26, 4.18, 5.26])
KW = dict(acc_lb=-ACC, acc_ub=ACC, qdot_max=QDMAX, v_margin=0.7, q_min=QMIN, q_max=QMAX, q_margin=0.05,
          brake_eta=0.6, brake_acc=BRAKE, dt=0.01, relax_dt=0.10, clip_to_limits=True)
DELTA = 0.5


def _node(qp_slew=True, fw_env=True, prev=None):
    return NS(P=NS(velocity_box_margin=0.7, position_margin_rad=0.05, position_brake_eta=0.6,
                   accel_box_clip_to_limits=True, slew_box_enabled=True, slew_yields_to_state_box=True),
              _lb=-ACC, _ub=ACC, _qdot_max=QDMAX, _q_min=QMIN, _q_max=QMAX, _dt_qp=0.01, _brake_acc=BRAKE,
              _box_lb=np.r_[np.zeros(NV), np.zeros(N_SLACK)], _box_ub=np.r_[np.zeros(NV), np.full(N_SLACK, 9.)],
              _state_lb=np.zeros(NV), _state_ub=np.zeros(NV),
              _qddot_prev=np.zeros(NV) if prev is None else prev, _diag_slew_conflict=np.zeros(NV, bool),
              _slew_conflict_ticks=0, _slew_conflict_joint_ticks=0, _mc_qp_slew=qp_slew, _mc_fw_env=fw_env)


def _states(n=400, seed=1218):
    rng = np.random.default_rng(seed)
    for _ in range(n):
        q = rng.uniform(QMIN, QMAX)
        v = rng.uniform(-1.0, 1.0, NV) * 0.8 * QDMAX
        yield q, v, rng.uniform(-ACC, ACC)


def test_default_is_the_previous_inline_step4():
    for q, v, prev in _states():
        n = _node(prev=prev)
        CBFSafetyFilter._step4_box(n, q, v, DELTA, 0.10, {})
        slb, sub = hard_accel_box(q, v, firmware_envelope=True, **KW)
        np.testing.assert_array_equal(n._state_lb, slb)
        np.testing.assert_array_equal(n._state_ub, sub)
        elb, eub = apply_slew_limit(slb, sub, prev, DELTA, yield_to_state_box=True)
        np.testing.assert_array_equal(n._box_lb[:NV], elb)
        np.testing.assert_array_equal(n._box_ub[:NV], eub)
        np.testing.assert_array_equal(n._box_ub[NV:], 9.)            # slack bounds untouched


def test_qp_slew_off_removes_only_the_slew():
    n_diff = 0
    for q, v, prev in _states():
        n = _node(qp_slew=False, prev=prev)
        CBFSafetyFilter._step4_box(n, q, v, DELTA, 0.10, {})
        slb, sub = hard_accel_box(q, v, firmware_envelope=True, **KW)
        np.testing.assert_array_equal(n._box_lb[:NV], slb)           # QP box = shipped state box
        np.testing.assert_array_equal(n._box_ub[:NV], sub)
        np.testing.assert_array_equal(n._state_lb, slb)              # fallback snapshot unchanged
        assert not n._diag_slew_conflict.any()
        elb, eub = apply_slew_limit(slb, sub, prev, DELTA, yield_to_state_box=True)
        n_diff += int(np.any(elb != slb) or np.any(eub != sub))
    assert n_diff > 100                                              # the slew did bite in the default


def test_firmware_envelope_off_keeps_flat_cap_accel_and_braking():
    n_wider = 0
    for q, v, prev in _states():
        n = _node(fw_env=False, qp_slew=False, prev=prev)
        CBFSafetyFilter._step4_box(n, q, v, DELTA, 0.10, {})
        slb, sub = hard_accel_box(q, v, firmware_envelope=True, **KW)
        np.testing.assert_array_equal(n._state_lb, slb)              # the fallback keeps the envelope
        np.testing.assert_array_equal(n._state_ub, sub)
        nlb, nub = hard_accel_box(q, v, firmware_envelope=False, **KW)
        np.testing.assert_array_equal(n._box_lb[:NV], nlb)
        np.testing.assert_array_equal(n._box_ub[:NV], nub)
        n_wider += int(np.any(nub > sub + 1e-12) or np.any(nlb < slb - 1e-12))
    assert n_wider > 0                                               # the envelope did bind somewhere
    # A joint where the envelope binds but neither the flat cap nor the braking curve does: joint 4 near its
    # upper reference, moving up slowly.
    q = np.array([0.0, -0.7, 0.0, -0.45, 0.0, 1.57, 0.7]); v = np.zeros(NV); v[3] = 0.3
    env_up, _ = fr3_velocity_envelope(q, margin=0.7)
    flat = 0.7 * QDMAX
    with_env = hard_accel_box(q, v, firmware_envelope=True, **KW)[1]
    no_env = hard_accel_box(q, v, firmware_envelope=False, **KW)[1]
    assert env_up[3] < flat[3]
    # flat cap still enforced without the envelope: one step cannot push q̇ above 0.7·q̇_max
    vv = np.zeros(NV); vv[0] = flat[0] - 0.01
    assert hard_accel_box(np.zeros(NV), vv, firmware_envelope=False, **KW)[1][0] == pytest.approx(0.01 / 0.10)
    # position braking still enforced without the envelope: at the margin, moving toward the limit -> brake
    qq = q.copy(); qq[0] = QMAX[0] - 0.05; vb = np.zeros(NV); vb[0] = 0.5
    assert hard_accel_box(qq, vb, firmware_envelope=False, **KW)[1][0] == pytest.approx(-ACC[0])
    assert no_env[3] >= with_env[3]
