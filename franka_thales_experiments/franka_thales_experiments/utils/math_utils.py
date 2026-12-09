"""Pure math helpers: minimum-jerk, cosine ramp, clamp, low-pass filter, skew matrix,
chi-square gate conversion, basis across a direction."""

from __future__ import annotations

import math

import numpy as np


# MOVED here from nodes/experiment_logger.py (Phase 3): finite-float
# coercion is generic numeric hygiene. Body unchanged.


def unit(vector):
    """The unit vector of `vector`; None if it is not finite or ~zero."""
    vector = np.asarray(vector, dtype=float)
    if not np.isfinite(vector).all():
        return None
    norm = float(np.linalg.norm(vector))
    return None if norm <= 1e-12 else vector / norm


def linear_rate(history):
    """Least-squares slope of (t, value) samples; None with < 3 samples or a degenerate fit."""
    if len(history) < 3:
        return None
    t, v = np.array(history, dtype=float).T
    tc = t - t.mean()
    denom = float(tc @ tc)
    if denom <= 1e-12:
        return None
    rate = float(tc @ (v - v.mean()) / denom)
    return rate if np.isfinite(rate) else None


def rpy_to_matrix(roll: float, pitch: float, yaw: float) -> np.ndarray:
    """URDF fixed-axis XYZ convention: R = Rz(yaw) Ry(pitch) Rx(roll)."""
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return np.array([
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr],
    ])
