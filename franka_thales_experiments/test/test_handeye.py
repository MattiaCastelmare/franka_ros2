import numpy as np
from scipy.spatial.transform import Rotation

from franka_thales_experiments.utils import handeye as he


def _pose(rng, t_scale=0.3, r_scale=0.6):
    return he.to_matrix(rng.normal(size=3) * r_scale, rng.normal(size=3) * t_scale)


def _dataset(n=25, noise_m=0.0, noise_deg=0.0, seed=0):
    rng = np.random.default_rng(seed)
    X = he.to_matrix([2.0, -0.4, 0.3], [1.5, 0.1, 1.0])     # base → camera
    Y = he.to_matrix([0.1, 0.2, -0.3], [0.02, -0.01, 0.06])  # flangia → tag
    A, B = [], []
    for _ in range(n):
        Ai = _pose(rng)
        Bi = he.invert(X) @ Ai @ Y
        noise = he.to_matrix(np.radians(noise_deg) * rng.normal(size=3), noise_m * rng.normal(size=3))
        A.append(Ai)
        B.append(Bi @ noise)
    return X, Y, A, B


def _err(T1, T2):
    E = he.invert(T1) @ T2
    return np.linalg.norm(E[:3, 3]) * 1000, he.rotation_deg(E[:3, :3])


def test_exact_data_recovers_x_and_y():
    X, Y, A, B = _dataset()
    out = he.solve(A, B)
    assert _err(out["X"], X)[0] < 1e-3 and _err(out["X"], X)[1] < 1e-4
    assert _err(out["Y"], Y)[0] < 1e-3
    assert out["acceptable"]


def test_noisy_data_within_millimetres():
    X, Y, A, B = _dataset(noise_m=0.002, noise_deg=0.3, seed=1)
    out = he.solve(A, B)
    t_mm, r_deg = _err(out["X"], X)
    assert t_mm < 5.0 and r_deg < 0.5
    assert out["acceptable"]


def test_outlier_is_rejected():
    X, Y, A, B = _dataset(n=20, noise_m=0.001, seed=2)
    B[7] = B[7] @ he.to_matrix([0.0, 0.0, 0.5], [0.15, 0.0, 0.0])   # rilevamento sbagliato
    out = he.solve(A, B)
    assert 7 not in out["kept"]
    assert _err(out["X"], X)[0] < 3.0


def test_bad_data_is_not_acceptable():
    rng = np.random.default_rng(3)
    A = [_pose(rng) for _ in range(15)]
    B = [_pose(rng) for _ in range(15)]                # no relation with A
    assert not he.solve(A, B)["acceptable"]


def test_transform_dict_round_trip():
    T = he.to_matrix([0.3, -0.2, 1.0], [1.0, 2.0, 3.0])
    d = he.transform_dict(T, "base_link", "camera_color_optical_frame")
    q = [d["rotation"][k] for k in "xyzw"]
    R = Rotation.from_quat(q).as_matrix()
    assert np.allclose(R, T[:3, :3], atol=1e-5)
    assert d["translation"] == {"x": 1.0, "y": 2.0, "z": 3.0}


def test_noisy_tag_rotation_does_not_spoil_the_camera():
    """The iisy case: a noisy tag rotation (5°), a good centre (2 mm lateral, 8 mm in
    depth). The camera must still come within a few millimetres."""
    rng = np.random.default_rng(4)
    X = he.to_matrix([2.0, -0.4, 0.3], [1.5, 0.1, 1.0])
    Y = he.to_matrix([0.1, 0.2, -0.3], [0.07, -0.01, 0.05])
    A, B = [], []
    for _ in range(25):
        Ai = _pose(rng)
        Bi = he.invert(X) @ Ai @ Y
        Bi[:3, :3] = Bi[:3, :3] @ Rotation.from_rotvec(np.radians(5) * rng.normal(size=3)).as_matrix()
        Bi[:3, 3] += np.array([0.002, 0.002, 0.008]) * rng.normal(size=3)
        A.append(Ai)
        B.append(Bi)
    out = he.solve(A, B)
    t_mm, r_deg = _err(out["X"], X)
    assert t_mm < 6.0 and r_deg < 0.5, (t_mm, r_deg)
    assert out["acceptable"]
