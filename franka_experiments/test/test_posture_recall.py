"""Posture recall of the pick & place OSC (utils/osc.py, from kuka-thales 21/11/2026, V3 drift of 20/11)."""

import math
import os

import numpy as np
import pytest

from franka_experiments.utils.osc import PostureRecall, RecallParams, solve_ik
from franka_experiments.utils.cbf_hard_limits import FR3_VEL_Q_REF_LOWER, FR3_VEL_Q_REF_UPPER

Q_HOME = np.array([0.0, -0.785, 0.0, -2.356, 0.0, 1.578, 0.785])     # pick_place.yaml null_space.q_home
DT = 0.01


def _run(rec, seconds, pos, rot, d_min=float('inf')):
    events = []
    for _ in range(int(round(seconds / DT))):
        w, ev = rec.update(DT, pos, rot, d_min)
        if ev:
            events.append(ev)
    return w, events


def test_a_short_dodge_does_not_engage():
    rec = PostureRecall(RecallParams())
    w, ev = _run(rec, 1.4, 0.30, 0.0)
    assert ev == [] and w == 0.0 and not rec.active
    _run(rec, 0.1, 0.01, 0.0)                    # error gone: the timer restarts
    w, ev = _run(rec, 1.4, 0.30, 0.0)
    assert ev == [] and w == 0.0


def test_a_lasting_error_engages_ramps_in_and_releases_near_the_reference():
    rec = PostureRecall(RecallParams())
    w, ev = _run(rec, 1.5 + DT, 0.50, 0.0)
    assert ev == ['engage'] and rec.active and 0.0 < w < 0.1
    w, _ = _run(rec, 0.5, 0.50, 0.0)
    assert w == pytest.approx(1.0)
    # still active between e_off and e_on (hysteresis)
    w, ev = _run(rec, 1.0, 0.10, 0.0)
    assert ev == [] and rec.active
    w, ev = _run(rec, 0.25, 0.02, 0.05)
    assert ev == ['release'] and not rec.active and w == pytest.approx(0.5, abs=0.02)
    w, _ = _run(rec, 0.3, 0.02, 0.05)
    assert w == 0.0


def test_the_tilt_alone_engages():
    """V3: tool tilted > 30 deg 56 % of the run, also with a smaller position error."""
    rec = PostureRecall(RecallParams())
    _, ev = _run(rec, 1.6, 0.05, math.radians(45.0))
    assert ev == ['engage']
    _, ev = _run(rec, 0.1, 0.02, math.radians(20.0))   # position fine, tilt not yet
    assert ev == [] and rec.active


def test_obstacle_gate():
    rec = PostureRecall(RecallParams(d_clear=0.30))
    _, ev = _run(rec, 3.0, 0.50, 0.0, d_min=0.20)
    assert ev == []
    _, ev = _run(rec, 1.6, 0.50, 0.0, d_min=0.50)
    assert ev == ['engage']


def test_disabled_never_engages():
    rec = PostureRecall(RecallParams(enabled=False))
    w, ev = _run(rec, 5.0, 1.0, 2.0)
    assert ev == [] and w == 0.0


def test_joint_law_is_speed_capped_and_damped():
    rec = PostureRecall(RecallParams(k_p=1.0, k_v=4.0, v_max=0.3))
    q, q_ref = np.zeros(7), np.array([1.0, -0.1, 0.0, 0.0, 0.0, 0.0, 0.0])
    a = rec.qddot(q, np.zeros(7), q_ref)
    assert a[0] == pytest.approx(4.0 * 0.3) and a[1] == pytest.approx(-0.4)
    assert rec.qddot(q, np.array([0.3, -0.1, 0, 0, 0, 0, 0]), q_ref) == pytest.approx(np.zeros(7))
    # simulated: converges without overshoot past q_ref on joint 1
    qd = np.zeros(7)
    for _ in range(2000):
        qd += rec.qddot(q, qd, q_ref) * DT
        q += qd * DT
        assert q[0] <= 1.0 + 1e-3
    assert np.allclose(q, q_ref, atol=1e-3)


@pytest.fixture(scope='module')
def model():
    pin = pytest.importorskip('pinocchio')
    from franka_experiments.utils.kinematics import (
        generate_urdf_from_xacro, resolve_arm_joint_ids, resolve_frame_id)
    m = pin.buildModelFromXML(generate_urdf_from_xacro())
    ids = resolve_arm_joint_ids(m)
    return m, m.createData(), resolve_frame_id(m, 'fr3_hand_tcp'), [m.joints[i].idx_q for i in ids]


def _fk(model, q):
    import pinocchio as pin
    m, d, fid, idx = model
    qf = pin.neutral(m)
    qf[idx] = q
    pin.forwardKinematics(m, d, qf)
    pin.updateFramePlacement(m, d, fid)
    return d.oMf[fid].translation.copy(), d.oMf[fid].rotation.copy()


def _ranges():
    from franka_experiments.utils.config import load_franka_joint_limits
    jl = load_franka_joint_limits([f'joint{i}' for i in range(1, 8)])
    lo = np.maximum(jl['q_min'], FR3_VEL_Q_REF_LOWER) + 0.05    # recall_ik_margin
    hi = np.minimum(jl['q_max'], FR3_VEL_Q_REF_UPPER) - 0.05
    return lo, hi


def test_ik_postures_of_the_task_references_inside_the_cbf_ranges(model):
    """The IK seeded at the task home posture: q_home itself, the shifted home and the pick."""
    import pinocchio as pin
    m, d, fid, idx = model
    lo, hi = _ranges()
    p_home, R_home = _fk(model, Q_HOME)
    q, ep, er = solve_ik(m, d, fid, idx, pin.neutral(m), Q_HOME, p_home, R_home, lo, hi)
    assert ep < 1e-3 and er < 5e-3 and np.allclose(q, Q_HOME, atol=1e-2)
    # the task home 0.10 m higher, the pick 0.28 to the side and 0.14 lower (pick_place.yaml geometry)
    for p in (p_home + [0.0, 0.0, 0.10], p_home + [0.0, 0.28, -0.04], p_home + [0.0, -0.28, -0.04]):
        q, ep, er = solve_ik(m, d, fid, idx, pin.neutral(m), Q_HOME, p, R_home, lo, hi)
        assert ep < 1e-3 and er < 5e-3, (p, ep, er)
        assert np.all(q >= lo - 1e-9) and np.all(q <= hi + 1e-9)
