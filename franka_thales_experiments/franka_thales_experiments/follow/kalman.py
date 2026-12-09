"""Constant-velocity Kalman filter on the palm (13/11/2026, the user: "the least delay, very reactive, but not nervous").

Instead of a low-pass (which can only trade jitter for lag), a state estimator: position and velocity of the palm, white-noise
acceleration model (sigma_a, the hand's typical accelerations) and the tracker's position noise (sigma_m). Its velocity estimate lets the
palm be predicted to "now" (the frame's age, see predict_latency), the delay compensation of Xiao & Chen (DSCC 2019 / IJIRA 2020: Kalman
estimate + model prediction for a robot following a target seen by a slow, delayed camera). Same call as OneEuroPoint3D: (x, dt) -> (x, v).
"""
import numpy as np


class CVKalman:
    def __init__(self, sigma_a=3.0, sigma_m=0.006):
        self.qa, self.r = sigma_a ** 2, sigma_m ** 2
        self.x = None  # 3 x 2: [position, velocity] per axis
        self.P = None  # 2 x 2, the same for every axis (same noise per axis)

    def __call__(self, z, dt):
        z = np.asarray(z, float)
        if self.x is None or dt <= 0.0 or dt > 0.2:
            self.x = np.column_stack([z, np.zeros(3)])
            self.P = np.array([[self.r, 0.0], [0.0, 0.25]])
            return self.x[:, 0].copy(), self.x[:, 1].copy()
        F = np.array([[1.0, dt], [0.0, 1.0]])
        Q = self.qa * np.array([[dt ** 4 / 4.0, dt ** 3 / 2.0], [dt ** 3 / 2.0, dt ** 2]])
        self.x = self.x @ F.T
        self.P = F @ self.P @ F.T + Q
        S = self.P[0, 0] + self.r
        K = self.P[:, 0] / S
        innov = z - self.x[:, 0]
        self.x = self.x + np.outer(innov, K)
        self.P = self.P - np.outer(K, self.P[0, :])
        return self.x[:, 0].copy(), self.x[:, 1].copy()
