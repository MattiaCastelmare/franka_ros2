"""Rate-independent filter weights: a time constant instead of a per-frame alpha."""

from __future__ import annotations

import math


def ema_alpha_for(tau_s: float, dt: float) -> float:
    """EMA weight on the PREVIOUS value, alpha = exp(-dt / tau_s) (new = alpha * prev + (1 - alpha) * measurement).
    0.0 for tau_s <= 0 or an unusable dt."""
    if not (tau_s > 0.0) or not math.isfinite(tau_s):
        return 0.0
    if dt is None or not math.isfinite(dt) or dt <= 0.0:
        return 0.0
    return float(math.exp(-float(dt) / float(tau_s)))


