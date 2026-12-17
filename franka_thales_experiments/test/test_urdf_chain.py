import numpy as np

from franka_thales_experiments.utils.urdf_chain import (
    axis_angle_matrix,
    damped_pseudoinverse,
    matrix_to_quaternion,
    orientation_error,
    quaternion_to_matrix,
    rpy_to_matrix,
)

READY = np.array([0., -np.pi / 4, 0., -3 * np.pi / 4, 0., np.pi / 2, np.pi / 4])


def test_chain_structure(chain):
    assert chain.joint_names == [f"fr3_joint{i}" for i in range(1, 8)]
    assert np.isclose(chain.upper[1], 1.8361)
    assert np.isclose(chain.max_velocity[5], 4.18)


def test_ready_pose(chain):
    T = chain.forward(READY)
    assert np.allclose(T[:3, 3], [0.306890567, 0., 0.486882052], atol=1e-8)
    assert np.allclose(T[:3, 2], [0., 0., -1.], atol=1e-9)


def test_seventh_joint_only_move():
    from franka_thales_experiments.nodes.pose_server import plan_phases
    target = READY.copy()
    target[-1] += 0.2
    points = plan_phases(READY, target, 0.3, 2.5)
    assert len(points) == 1 and np.allclose(points[0][0], target)


def test_jacobian_matches_finite_differences(chain):
    rng = np.random.default_rng(0)
    for _ in range(20):
        q = rng.uniform(chain.lower, chain.upper)
        J = chain.jacobian(q)
        T0 = chain.forward(q)
        eps = 1e-6
        for i in range(chain.n_joints):
            dq = np.zeros(chain.n_joints)
            dq[i] = eps
            T1 = chain.forward(q + dq)
            assert np.allclose((T1[:3, 3] - T0[:3, 3]) / eps, J[:3, i], atol=1e-5)
            # Angular velocity: vee of (R1 R0^T - I) / eps
            dR = (T1[:3, :3] @ T0[:3, :3].T - np.eye(3)) / eps
            w = np.array([dR[2, 1], dR[0, 2], dR[1, 0]])
            assert np.allclose(w, J[3:, i], atol=1e-5)


def test_point_jacobian_on_intermediate_link(chain):
    q = READY.copy()
    point = [0.1, 0.02, -0.2]
    positions, jacobians = chain.point_jacobians(q, [("fr3_link2", point)])
    eps = 1e-6
    for i in range(chain.n_joints):
        dq = np.zeros(chain.n_joints)
        dq[i] = eps
        p1, _ = chain.point_jacobians(q + dq, [("fr3_link2", point)])
        assert np.allclose((p1[0] - positions[0]) / eps, jacobians[0][:, i], atol=1e-5)
    # The joints after fr3_link2 do not move the point
    assert np.allclose(jacobians[0][:, 2:], 0.0)


def test_quaternion_roundtrip():
    rng = np.random.default_rng(1)
    for _ in range(50):
        R = rpy_to_matrix(*rng.uniform(-np.pi, np.pi, 3))
        assert np.allclose(quaternion_to_matrix(matrix_to_quaternion(R)), R, atol=1e-9)


def test_orientation_error_is_axis_angle():
    R0 = rpy_to_matrix(0.2, -0.4, 1.0)
    axis = np.array([1.0, 2.0, -0.5])
    axis /= np.linalg.norm(axis)
    for angle in (0.0, 0.3, 2.0, np.pi - 1e-8):
        R1 = axis_angle_matrix(axis, angle) @ R0
        e = orientation_error(R1, R0)
        assert np.isclose(np.linalg.norm(e), angle, atol=1e-6)
        if angle > 0.0:
            assert np.allclose(e / np.linalg.norm(e), axis, atol=1e-5)


def test_damped_pseudoinverse_is_exact_away_from_singularities(chain):
    q = READY.copy()
    J = chain.jacobian(q)
    assert np.allclose(J @ damped_pseudoinverse(J), np.eye(6), atol=1e-8)


def test_damped_pseudoinverse_is_bounded_at_singularity(chain):
    # Mathematical singularity only, outside the physical joint limits.
    J = chain.jacobian(np.zeros(chain.n_joints))
    assert np.linalg.svd(J, compute_uv=False)[-1] < 1e-9
    assert np.all(np.isfinite(damped_pseudoinverse(J)))
    assert np.linalg.norm(damped_pseudoinverse(J), 2) < 1.0 / 0.05 + 1e-6
