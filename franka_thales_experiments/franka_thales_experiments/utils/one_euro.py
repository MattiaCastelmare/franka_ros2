"""The One Euro filter (Casiez, Roussel, Vogel, CHI 2012): strong smoothing while slow, little lag while fast.

OneEuroPoint3D: a 3D point with dt given, also returns the filtered velocity (follower, follow node).
OneEuroKeypoints: hand keypoints with timestamps, speed in hand sizes per second (hand detectors)."""
import numpy as np


class OneEuroPoint3D:
    """One Euro filter (Casiez, Roussel, Vogel, CHI 2012) on a 3D point: strong smoothing when the hand is slow
    (tracker jitter), little lag when it moves fast. Also returns the filtered velocity."""

    def __init__(self, min_cutoff, beta, d_cutoff):
        self.min_cutoff, self.beta, self.d_cutoff = min_cutoff, beta, d_cutoff
        self.x = self.dx = None

    @staticmethod
    def _alpha(cutoff, dt):
        tau = 1.0 / (2.0 * np.pi * cutoff)
        return 1.0 / (1.0 + tau / dt)

    def __call__(self, x, dt):
        if self.x is None or dt <= 0.0 or dt > 0.2:
            self.x, self.dx, self.x_raw = x.copy(), np.zeros(3), x.copy()
            return self.x, self.dx
        dx = (x - self.x_raw) / dt  # derivative of the raw signal (Casiez et al.), then low-passed at d_cutoff
        self.x_raw = x.copy()
        self.dx = self.dx + self._alpha(self.d_cutoff, dt) * (dx - self.dx)
        cutoff = self.min_cutoff + self.beta * float(np.linalg.norm(self.dx))
        self.x = self.x + self._alpha(cutoff, dt) * (x - self.x)
        return self.x.copy(), self.dx.copy()


class OneEuroKeypoints:
    """One-Euro filter (Casiez et al. 2012) on hand keypoints, speed in hand sizes/s.
    Tuned offline (6 bags): MCP jitter 0.035 -> 0.020 hand sizes, lag ~0.02 hand sizes."""

    def __init__(self, min_cutoff=3.0, beta=5.0, d_cutoff=1.0):
        self.min_cutoff, self.beta, self.d_cutoff = min_cutoff, beta, d_cutoff
        self.x = self.dx = self.t = None

    def __call__(self, t, x, scale):
        if self.x is None or not 0.0 < t - self.t <= 0.2:
            self.x, self.dx, self.t = x, np.zeros_like(x), t
            return x

        dt = t - self.t
        alpha = lambda fc: 1.0 / (1.0 + 1.0 / (2.0 * np.pi * fc * dt))
        self.dx = self.dx + alpha(self.d_cutoff) * ((x - self.x) / dt / scale - self.dx)
        self.x = self.x + alpha(self.min_cutoff + self.beta * np.abs(self.dx)) * (x - self.x)
        self.t = t
        return self.x
