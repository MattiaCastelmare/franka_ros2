"""19/11 review: the force estimate at a stretched elbow and the give goal kept off it (follow/grasp_cycle.py)."""
import numpy as np

from franka_thales_experiments.follow.grasp_cycle import GraspCycleMixin, _dls_force


def test_force_estimate_stays_finite_at_a_singular_jacobian():
    J = np.zeros((6, 6))
    J[:5, :5] = np.eye(5)   # one direction lost: the stretched elbow (smallest singular value 0)
    f = _dls_force(J, np.full(6, 0.3))
    assert np.isfinite(f).all() and np.abs(f).max() < 1.0   # the plain pinv(J^T) of a near-singular J gave 1e5-1e6 N
    J2 = np.eye(6)
    assert np.allclose(_dls_force(J2, np.arange(6.0)), np.arange(6.0) / (1 + 0.05 ** 2))


class Fake(GraspCycleMixin):
    give_shoulder_z, give_wrist, give_arm_max = 0.30, 0.268, 0.70


def test_give_goal_clamped_to_a_bent_elbow():
    f = Fake()
    far = np.array([0.0, 0.95, 0.32])   # a hand 95 cm out: the elbow would be straight
    g = f.give_clamp(far)
    dz = g[2] + 0.268 - 0.30
    assert np.isclose(np.hypot(np.linalg.norm(g[:2]), dz), 0.70) and g[2] == far[2]
    near = np.array([0.1, 0.5, 0.32])
    assert np.allclose(f.give_clamp(near), near)   # within reach: untouched
