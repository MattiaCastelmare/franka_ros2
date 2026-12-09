"""9/12/2026 (lab Alienware, the user: the twin at real time, 1.0): np.cross and np.linalg.norm on single 3-vectors cost ~20 us and
~2 us in numpy (argument handling, moveaxis), and the person model and the 1 kHz controller call them ~10^5 times per simulated
second. Same results for a single 3-vector (norm: up to the last bit of rounding); anything else goes to numpy unchanged."""
import math

import numpy as np

_cross, _norm = np.cross, np.linalg.norm


def fcross(a, b, *args, **kw):
    if not args and not kw:
        a_, b_ = np.asarray(a, float), np.asarray(b, float)
        if a_.shape == (3,) and b_.shape == (3,):
            a0, a1, a2 = a_.tolist()
            b0, b1, b2 = b_.tolist()
            return np.array([a1 * b2 - a2 * b1, a2 * b0 - a0 * b2, a0 * b1 - a1 * b0])
    return _cross(a, b, *args, **kw)


def fnorm(x, *args, **kw):
    if not args and not kw:
        x_ = np.asarray(x)
        if x_.ndim == 1 and x_.size <= 4 and x_.dtype.kind in 'fiu':
            return math.sqrt(sum(v * v for v in x_.tolist()))
    return _norm(x, *args, **kw)
