"""Hand-eye solver, fixed camera and tag on the end effector: X T_C_T(i) = T_B_E(i) Y, X = base -> camera,
Y = flange -> tag. Median initial guess, outliers out (3 MAD), SE(3) least squares with Huber loss, test errors.
X is refined from the tag CENTRES only (refine_points, depth weighted DEPTH_WEIGHT): on the iisy the tag's measured
rotation is off by 1-15 deg and its depth by ~1 cm, its lateral position by ~3 mm. Pure numpy."""

import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

# Acceptance threshold: mean error of the tag centre on the test set
ACCEPT_TRANSLATION_MM = 10.0
# Weight of the depth (camera z axis) against the lateral directions in the residuals:
# about the ratio of their measurement errors (~3 mm lateral, ~10 mm in depth)
DEPTH_WEIGHT = 1.0 / 3.0


def invert(T):
    Ti = np.eye(4)
    Ti[:3, :3] = T[:3, :3].T
    Ti[:3, 3] = -T[:3, :3].T @ T[:3, 3]
    return Ti


def to_matrix(rotvec, t):
    T = np.eye(4)
    T[:3, :3] = Rotation.from_rotvec(rotvec).as_matrix()
    T[:3, 3] = t
    return T


def rotation_deg(R):
    return float(np.degrees(np.linalg.norm(Rotation.from_matrix(R).as_rotvec())))


def closure_errors(X, Y, A, B):
    """Closure error per sample: (translation [m], rotation [deg]).
    E_i = inv(X·B_i)·(A_i·Y) should be the identity."""
    t_err, r_err = [], []
    for Ai, Bi in zip(A, B):
        E = invert(X @ Bi) @ (Ai @ Y)
        t_err.append(float(np.linalg.norm(E[:3, 3])))
        r_err.append(rotation_deg(E[:3, :3]))
    return np.array(t_err), np.array(r_err)


def _closest_to_median(candidates):
    t = np.array([c[:3, 3] for c in candidates])
    return candidates[int(np.argmin(np.linalg.norm(t - np.median(t, axis=0), axis=1)))].copy()


def initial_guess(A, B):
    """X from the median of A_i·inv(B_i) (the tag about at the EE origin), then Y given X."""
    X = _closest_to_median([Ai @ invert(Bi) for Ai, Bi in zip(A, B)])
    Y = _closest_to_median([invert(Ai) @ X @ Bi for Ai, Bi in zip(A, B)])
    return X, Y


def reject_outliers(A, B):
    """Indices of the samples with a closure error within median + 3 MAD (at least 20 mm).

    Unlike franka_ros2 the error is computed after a first robust optimisation
    (Huber) on all the samples, not on the initial estimate: that one assumes the tag about
    at the EE origin, and with the tag mounted a few centimetres off it inflates the error of all
    the samples until a wrong detection hides among them.
    """
    if len(A) < 5:
        return list(range(len(A)))
    X, Y = refine(*initial_guess(A, B), A, B)
    t, r = closure_errors(X, Y, A, B)
    err = t + 0.1 * np.radians(r)
    med = np.median(err)
    threshold = max(med + 3.0 * np.median(np.abs(err - med)), 0.020)
    return [i for i in range(len(A)) if err[i] <= threshold]


def refine(X0, Y0, A, B):
    """Least squares on the 12 parameters (rotvec + translation of X and Y), Huber loss."""
    def pack(T):
        return np.concatenate([Rotation.from_matrix(T[:3, :3]).as_rotvec(), T[:3, 3]])

    def residuals(x):
        X, Y = to_matrix(x[0:3], x[3:6]), to_matrix(x[6:9], x[9:12])
        res = []
        for Ai, Bi in zip(A, B):
            E = invert(X @ Bi) @ (Ai @ Y)
            res.append(Rotation.from_matrix(E[:3, :3]).as_rotvec())
            res.append(E[:3, 3])
        return np.concatenate(res)

    sol = least_squares(residuals, np.concatenate([pack(X0), pack(Y0)]), method="trf",
                        loss="huber", max_nfev=5000, ftol=1e-12, xtol=1e-12)
    return to_matrix(sol.x[0:3], sol.x[3:6]), to_matrix(sol.x[6:9], sol.x[9:12])


def refine_points(X0, p0, A, B, depth_weight=DEPTH_WEIGHT):
    """X (base → camera) and p (the tag centre in the flange) from the tag centres alone:
    inv(X)·A_i·p = the centre measured in the camera. Residuals in the camera, the depth weighted depth_weight."""
    W = np.array([1.0, 1.0, depth_weight])

    def residuals(x):
        Xi = invert(to_matrix(x[0:3], x[3:6]))
        p = np.append(x[6:9], 1.0)
        return np.concatenate([W * ((Xi @ Ai @ p)[:3] - Bi[:3, 3]) for Ai, Bi in zip(A, B)])

    x0 = np.concatenate([Rotation.from_matrix(X0[:3, :3]).as_rotvec(), X0[:3, 3], p0])
    sol = least_squares(residuals, x0, method="trf", loss="huber", f_scale=0.01, max_nfev=5000)
    return to_matrix(sol.x[0:3], sol.x[3:6]), sol.x[6:9]


def center_errors(X, p, A, B):
    """Error of the predicted tag centre (inv(X)·A_i·p) against the measured one, in the camera:
    (3D, lateral, depth) in metres."""
    e = np.array([(invert(X) @ Ai @ np.append(p, 1.0))[:3] - Bi[:3, 3] for Ai, Bi in zip(A, B)])
    return np.linalg.norm(e, axis=1), np.linalg.norm(e[:, :2], axis=1), np.abs(e[:, 2])


def pose_diversity(A):
    """Singular values of the axes of the relative rotations between consecutive samples:
    rotations about all three axes are needed (the smallest at least 0.1)."""
    axes = []
    for A0, A1 in zip(A[:-1], A[1:]):
        rv = Rotation.from_matrix((invert(A1) @ A0)[:3, :3]).as_rotvec()
        if np.linalg.norm(rv) > 1e-6:
            axes.append(rv / np.linalg.norm(rv))
    if len(axes) < 3:
        return np.zeros(3)
    return np.linalg.svd(np.array(axes), compute_uv=False)


def solve(A, B, test_ratio=0.2, seed=123):
    """The full calibration. A = T_B_E(i), B = T_C_T(i) (lists of 4x4).

    Returns a dict with X, Y, the train and test errors (means), the indices used and the verdict.
    """
    keep = reject_outliers(A, B)
    A, B = [A[i] for i in keep], [B[i] for i in keep]
    n = len(A)
    if n < 3:
        raise ValueError(f"At least 3 valid samples needed, {n} left")
    n_test = max(1, int(n * test_ratio)) if (test_ratio > 0 and n >= 5) else 0
    perm = np.random.RandomState(seed).permutation(n)
    test, train = sorted(perm[:n_test].tolist()), sorted(perm[n_test:].tolist())

    At, Bt = [A[i] for i in train], [B[i] for i in train]
    X0, Y = refine(*initial_guess(At, Bt), At, Bt)
    X, p = refine_points(X0, Y[:3, 3], At, Bt)
    Y = Y.copy()
    Y[:3, 3] = p
    A_te, B_te = ([A[i] for i in test], [B[i] for i in test]) if test else (At, Bt)
    tr = center_errors(X, p, At, Bt)
    te = center_errors(X, p, A_te, B_te)
    _, r_te = closure_errors(X, Y, A_te, B_te)
    t_mm = float(np.mean(te[0])) * 1000
    return {
        "X": X, "Y": Y, "kept": keep, "n_train": len(train), "n_test": len(test),
        "train_mm": float(np.mean(tr[0])) * 1000,
        "test_mm": t_mm,
        "test_lateral_mm": float(np.mean(te[1])) * 1000,
        "test_depth_mm": float(np.mean(te[2])) * 1000,
        # For information only: the measured tag rotation is the noisiest datum
        "test_deg": float(np.mean(r_te)),
        "diversity": pose_diversity(A),
        "acceptable": t_mm < ACCEPT_TRANSLATION_MM,
    }


def transform_dict(T, parent, child):
    """Formato di camera_extrinsics.yaml (letto da easy_torque e human.launch.py)."""
    q = Rotation.from_matrix(T[:3, :3]).as_quat()  # x, y, z, w
    return {
        "parent_frame": parent,
        "child_frame": child,
        "translation": {k: round(float(v), 6) for k, v in zip("xyz", T[:3, 3])},
        "rotation": {k: round(float(v), 6) for k, v in zip("xyzw", q)},
    }
