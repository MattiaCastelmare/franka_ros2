"""8/12/2026: the null-space terms of ruckig_follower.null_gradient (joint limits, wrist, person), without ROS."""
import types

import numpy as np

from franka_thales_experiments.nodes.ruckig_follower import RuckigFollower


def _fake(**kw):
    f = types.SimpleNamespace(k_null=0.0, q_rest=np.zeros(7), ns_lim=0.0, ns_band=0.3, lo=-np.ones(7) * 2.0,
                              hi=np.ones(7) * 2.0, ns_wrist=0.0, ns_person=0.0, ns_person_m=0.25, _skel=None, _pin=None)
    f.__dict__.update(kw)
    return f


def test_off_is_rest_posture_only():
    f = _fake(k_null=0.2, q_rest=np.ones(7))
    g = RuckigFollower.null_gradient(f, np.zeros(7), np.zeros(7))
    assert np.allclose(g, 0.2 * np.ones(7))


def test_limit_term_pushes_away_from_the_near_limit():
    f = _fake(ns_lim=1.0)
    q = np.zeros(7)
    q[3], q[5] = 1.9, -1.95            # 0.1 / 0.05 rad from the upper / lower limit
    g = RuckigFollower.null_gradient(f, q, q)
    assert g[3] < 0.0 and g[5] > 0.0   # back from the limits
    assert np.allclose(np.delete(g, [3, 5]), 0.0)   # joints far from their limits untouched


def test_wrist_term_keeps_joint_7():
    f = _fake(ns_wrist=0.5)
    q, q0 = np.zeros(7), np.zeros(7)
    q[6], q0[6] = 0.4, 0.1
    g = RuckigFollower.null_gradient(f, q, q0)
    assert np.isclose(g[6], 0.5 * (0.1 - 0.4)) and np.allclose(g[:6], 0.0)


def test_person_term_needs_a_fresh_skeleton():
    f = _fake(ns_person=1.0)          # no skeleton, no pinocchio: nothing
    g = RuckigFollower.null_gradient(f, np.zeros(7), np.zeros(7))
    assert np.allclose(g, 0.0)


def test_person_term_moves_the_elbow_away_from_a_hand_at_it():
    import pinocchio as pin
    from franka_thales_experiments.utils.robot_description import tcp_frame, urdf_xml
    from franka_thales_experiments.nodes.ruckig_follower import JOINTS
    m = pin.buildModelFromXML(urdf_xml())
    d = m.createData()
    idx = [m.joints[m.getJointId(n)].idx_q for n in JOINTS]
    f = _fake(ns_person=1.0, ns_person_m=0.25, lo=-np.ones(7) * 3.0, hi=np.ones(7) * 3.0)
    f._pin = (pin, m, d, m.getFrameId(tcp_frame()), idx, pin.neutral(m))
    f.get_clock = lambda: types.SimpleNamespace(now=lambda: types.SimpleNamespace(nanoseconds=0))
    q = np.array([0.0, -0.7, 0.0, -2.36, 0.0, 1.57, 0.7])
    x = pin.neutral(m); x[idx] = q
    pin.framesForwardKinematics(m, d, x)
    elbow = d.oMf[m.getFrameId('fr3_link4')].translation.copy()
    hand = elbow + np.array([0.0, 0.0, 0.10])          # a hand 10 cm over the elbow
    f._skel = (0.0, hand[None, :])
    g = RuckigFollower.null_gradient(f, q, q)
    x2 = x.copy(); x2[idx] = q + 0.01 * g
    pin.framesForwardKinematics(m, d, x2)
    moved = d.oMf[m.getFrameId('fr3_link4')].translation
    assert np.linalg.norm(moved - hand) > np.linalg.norm(elbow - hand)   # the elbow goes away from the hand


def test_ik_error_corresponds_to_the_returned_joints():
    def fk_jac(q, jac=True):
        pose = np.eye(4)
        pose[:3, 3] = q[:3]
        return pose, np.eye(6, 7) if jac else None

    f = _fake(fk_jac=fk_jac, ik_iters=1, ik_sleep=0., ik_w=np.ones(6))
    target = np.eye(4)
    target[0, 3] = 0.045
    q, error = RuckigFollower.ik(f, target, np.zeros(7))
    assert np.isclose(error, np.linalg.norm(target[:3, 3] - fk_jac(q)[0][:3, 3]))


def test_position_restored_whatever_the_tilt_and_the_null_space_did():
    """21/12: the point last, the tilt gives way; a joint at its limit stays there."""
    A = np.eye(6, 7) + 0.3 * np.eye(6, 7, 1)

    def fk_jac(q, jac=True):
        pose = np.eye(4)
        pose[:3, 3] = (A @ q)[:3]
        return pose, A if jac else None

    target = np.eye(4)
    target[:3, 3] = 0.05, -0.02, 0.03
    f = _fake(fk_jac=fk_jac, ik_iters=1, ik_sleep=0., ik_w=np.ones(6), k_null=0.2, q_rest=np.ones(7), ns_iters=1, ik_restore=4)
    f.lo, f.hi = -4.0 * np.ones(7), 4.0 * np.ones(7)
    f.lo[0] = f.hi[0] = 0.0
    f.restore_position = lambda T, q: RuckigFollower.restore_position(f, T, q)
    f.null_gradient = lambda q, q0: RuckigFollower.null_gradient(f, q, q0)
    q, error = RuckigFollower.ik(f, target, np.zeros(7))
    assert error < 6e-4 and q[0] == 0.0
