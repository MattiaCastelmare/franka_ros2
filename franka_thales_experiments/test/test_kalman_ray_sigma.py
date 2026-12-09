"""Landmark Kalman: the D455 depth error lies along the camera ray (30/11 lab, daylight)."""
import numpy as np
from types import SimpleNamespace

from franka_thales_experiments.utils.hand_kalman_stage import KalmanFilter6D, KalmanStage


def _stage(k):
    stage = KalmanStage.__new__(KalmanStage)
    stage.ray_sigma_k, stage.camera_position = k, np.array([0.74, 2.10, 0.61])
    return stage


def test_covariance_is_wider_along_the_ray_only():
    z = np.array([0.0, 0.5, 0.2])
    C = _stage(0.004)._ray_covariance(z, 0.003)
    u = (z - [0.74, 2.10, 0.61]) / np.linalg.norm(z - [0.74, 2.10, 0.61])
    r2 = float(np.sum((z - [0.74, 2.10, 0.61]) ** 2))
    assert np.isclose(np.sqrt(u @ C @ u), 0.004 * r2)                 # along the ray: k * range^2
    w = np.cross(u, [0.0, 0.0, 1.0]); w /= np.linalg.norm(w)
    assert np.isclose(np.sqrt(w @ C @ w), 0.003)                      # across it: unchanged


def test_a_depth_jump_moves_the_palm_less_and_a_side_move_as_before():
    cam = np.array([0.74, 2.10, 0.61]); p0 = np.array([0.0, 0.5, 0.2])
    u = (p0 - cam) / np.linalg.norm(p0 - cam); side = np.cross(u, [0, 0, 1.0]); side /= np.linalg.norm(side)
    out = {}
    for k in (0.0, 0.004):
        st = _stage(k)
        res = []
        for step in (0.04 * u, 0.04 * side):   # one frame 4 cm off: along the ray (depth), across it (a real side move)
            kf = KalmanFilter6D(sigma_accel=8.0); kf.initialize(p0, 0.003)
            for _ in range(30):
                kf.predict(1 / 60); kf.update(p0, st._ray_covariance(p0, 0.003) if k else 0.003, 1e9)
            kf.predict(1 / 60); kf.update(p0 + step, st._ray_covariance(p0 + step, 0.003) if k else 0.003, 1e9)
            res.append(float(np.linalg.norm(kf.x[:3] - p0)))
        out[k] = res
    assert out[0.004][0] < 0.7 * out[0.0][0]          # the depth jump: 28 -> 17 mm
    assert abs(out[0.004][1] - out[0.0][1]) < 1e-3    # the side move: the same
