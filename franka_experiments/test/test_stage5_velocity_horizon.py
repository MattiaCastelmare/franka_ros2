"""Stage 5 P4 (experiment/cbf-reactivity): hard_accel_box cap_lookahead_s / qdot_offset.

* with both arguments at their defaults the box is BIT-IDENTICAL to the historical one;
* the lookahead only tightens, and only on the side the joint is moving toward;
* sampled-data property: a box-respecting q̈ held for Δ ≤ T keeps q̇ under the q-dependent cap far
  more often with the horizon box than with the nominal one (open-loop kinematics, random states
  near the caps), and the remaining cases are second order.
"""
import numpy as np

from franka_experiments.utils.cbf_hard_limits import fr3_velocity_envelope, hard_accel_box

Q_MIN = np.array([-2.7437, -1.7837, -2.9007, -3.0421, -2.8065, 0.5445, -3.0159])
Q_MAX = np.array([2.7437, 1.7837, 2.9007, -0.1518, 2.8065, 4.5169, 3.0159])
QD_MAX = np.array([2.62, 2.62, 2.62, 2.62, 5.26, 4.18, 5.26])
ACC = np.array([10.0, 10.0, 10.0, 10.0, 10.0, 10.0, 10.0])
KW = dict(acc_lb=-ACC, acc_ub=ACC, qdot_max=QD_MAX, v_margin=0.7, q_min=Q_MIN, q_max=Q_MAX,
          q_margin=0.05, brake_eta=0.6, dt=0.01, relax_dt=0.10, clip_to_limits=True)


def _states(n, seed=0):
    rng = np.random.default_rng(seed)
    for _ in range(n):
        q = Q_MIN + 0.05 + rng.random(7) * (Q_MAX - Q_MIN - 0.1)
        qd = rng.uniform(-1.0, 1.0, 7) * 0.7 * QD_MAX
        yield q, qd


def test_defaults_are_bit_identical():
    for q, qd in _states(300):
        lb0, ub0 = hard_accel_box(q, qd, **KW)
        lb1, ub1 = hard_accel_box(q, qd, **KW, cap_lookahead_s=None, qdot_offset=None)
        assert np.array_equal(lb0, lb1) and np.array_equal(ub0, ub1)


def test_lookahead_only_tightens_the_side_moved_toward():
    for q, qd in _states(300, seed=1):
        lb0, ub0 = hard_accel_box(q, qd, **KW)
        lb1, ub1 = hard_accel_box(q, qd, **KW, cap_lookahead_s=0.1)
        up = qd > 0
        assert np.all(ub1[up] <= ub0[up] + 1e-12)
        assert np.all(lb1[~up] >= lb0[~up] - 1e-12)
        assert np.array_equal(ub1[~up & (qd < 0)], ub0[~up & (qd < 0)])


def test_qdot_offset_is_the_velocity_the_box_is_built_for():
    for q, qd in _states(100, seed=2):
        off = np.full(7, 0.05)
        a = hard_accel_box(q, qd, **KW, qdot_offset=off)
        b = hard_accel_box(q, qd + off, **KW)
        assert np.allclose(a[0], b[0]) and np.allclose(a[1], b[1])


def _cap(q):
    up, lo = fr3_velocity_envelope(q, margin=0.7)
    h_up = np.maximum(Q_MAX - 0.05 - q, 0.0); h_lo = np.maximum(q - 0.05 - Q_MIN, 0.0)
    a = 0.6 * ACC
    up = np.minimum(np.minimum(up, 0.7 * QD_MAX), np.sqrt(2 * a * h_up))
    lo = np.maximum(np.maximum(lo, -0.7 * QD_MAX), -np.sqrt(2 * a * h_lo))
    return up, lo


def _violations(T_hold, lookahead, n=4000, seed=3):
    rng = np.random.default_rng(seed)
    bad = 0; worst = 0.0
    for _ in range(n):
        # states close to a position-dependent cap, moving toward it
        q = Q_MIN + 0.05 + rng.random(7) * (Q_MAX - Q_MIN - 0.1)
        up, lo = _cap(q)
        qd = np.where(rng.random(7) < 0.5, up, lo) * rng.uniform(0.7, 1.0, 7)
        lb, ub = hard_accel_box(q, qd, **KW, cap_lookahead_s=lookahead)
        qdd = np.where(qd > 0, ub, lb)                   # the most aggressive admissible command
        for dt in np.linspace(0.002, T_hold, 6):
            q1 = q + qd * dt + 0.5 * qdd * dt * dt
            v1 = qd + qdd * dt
            u1, l1 = _cap(q1)
            ex = np.max(np.maximum(v1 - u1, l1 - v1))
            if ex > 1e-6:
                bad += 1; worst = max(worst, ex)
                break
    return bad, worst


def test_horizon_box_reduces_sampled_data_excess():
    b0, w0 = _violations(0.03, None)
    b1, w1 = _violations(0.03, 0.10)
    assert b0 > 0                                   # the defect exists with the nominal box
    assert b1 < 0.2 * b0                            # and the horizon box removes most of it
    assert w1 <= w0
