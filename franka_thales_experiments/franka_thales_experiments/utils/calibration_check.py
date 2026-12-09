"""Calibration drift check: residual = measured depth - model depth over the pixels the projected robot covers.

The model depth at a pixel is the nearest mesh sample (the front surface), the statistic the median (robust to
the arm being occluded). The absolute value carries a mesh-sampling bias (-0.9 to +6 cm from 300 to 20000
samples per link, one extrinsic), so it is a DRIFT detector: record baseline_m right after a calibration you
trust, and a later shift means the camera, the mount or the extrinsic file moved. Pure numpy."""

from __future__ import annotations

from typing import Dict, NamedTuple, Optional

import numpy as np


class CalibrationResidual(NamedTuple):
    """One check: median_m (measured - model, > 0 = the model in front of the real arm), mad_m (its spread), n_pixels,
    coverage (model pixels with a valid depth), leak_frac (arm pixels more than gate_m in front of the model, i.e.
    phantoms the depth gate would keep) and gate_m."""

    median_m: float
    mad_m: float
    n_pixels: int
    coverage: float
    leak_frac: float = float('nan')
    gate_m: float = float('nan')

    def is_suspicious(self, baseline_m: Optional[float] = None,
                      tol_m: float = 0.03) -> bool:
        """Has the residual DRIFTED from a baseline you recorded when it was good?

        Returns ``False`` when no baseline is given — the absolute value carries
        a sampling bias of several centimetres (see the module docstring), so
        judging it against zero would fire on a perfectly good calibration and
        the warning would rightly be ignored.
        """
        if baseline_m is None or self.n_pixels < 50 or not np.isfinite(self.median_m):
            return False
        return abs(self.median_m - float(baseline_m)) > float(tol_m)

    def describe(self, baseline_m: Optional[float] = None,
                 tol_m: float = 0.03) -> str:
        if self.n_pixels < 50:
            return (f'calibration check inconclusive: only {self.n_pixels} '
                    f'covered pixels (coverage {self.coverage:.0%})')
        head = (f'calibration residual measured − model = '
                f'{self.median_m * 100:+.1f} cm (spread {self.mad_m * 100:.1f} '
                f'cm) over {self.n_pixels} px, coverage {self.coverage:.0%}')
        if np.isfinite(self.leak_frac):
            head += (f', {self.leak_frac:.1%} of them in front of the '
                     f'{self.gate_m * 100:.0f} cm depth gate (phantoms on the arm)')
        if baseline_m is None:
            return (head + ' — no baseline set, so this is a reading and not a '
                    'verdict. Record it as tracking.calibration_check.'
                    'baseline_m right after a calibration you trust; a later '
                    'SHIFT from it is what means the geometry moved.')
        d = self.median_m - float(baseline_m)
        if self.is_suspicious(baseline_m, tol_m):
            return (head + f' — DRIFTED {d * 100:+.1f} cm from the baseline. '
                    'The robot mask is being subtracted from the wrong place, '
                    'so the arm is partly reading as its own obstacle. '
                    'Re-run the hand-eye calibration.')
        return head + f' — {d * 100:+.1f} cm from baseline, within tolerance.'


def calibration_residual(
    link_samples_base: Dict[str, np.ndarray],
    R_base: np.ndarray,
    t_base: np.ndarray,
    K: np.ndarray,
    depth_m: np.ndarray,
    *,
    min_depth: float = 0.15,
    max_depth: float = 4.0,
    step: int = 4,
    gate_m: Optional[float] = None,
) -> CalibrationResidual:
    """Projected robot model (link samples in the base frame) against the measured depth in METRES (the caller converts:
    a wrong scale would look like a calibration error). step subsamples the model points; gate_m (depth gate bias +
    tol) enables leak_frac."""
    pts = [np.asarray(v, dtype=np.float64) for v in link_samples_base.values()
           if v is not None and len(v)]
    if not pts or depth_m is None:
        return CalibrationResidual(float('nan'), float('nan'), 0, 0.0)
    P = np.concatenate(pts)[::max(1, int(step))]

    R = np.asarray(R_base, dtype=np.float64)
    t = np.asarray(t_base, dtype=np.float64).ravel()
    p_cam = (R.T @ (P - t).T).T
    z = p_cam[:, 2]
    ok = z > 1e-3
    if not np.any(ok):
        return CalibrationResidual(float('nan'), float('nan'), 0, 0.0)
    p_cam, z = p_cam[ok], z[ok]

    K = np.asarray(K, dtype=np.float64)
    u = np.rint(K[0, 0] * p_cam[:, 0] / z + K[0, 2]).astype(np.int64)
    v = np.rint(K[1, 1] * p_cam[:, 1] / z + K[1, 2]).astype(np.int64)
    H, W = depth_m.shape
    inside = (u >= 0) & (u < W) & (v >= 0) & (v < H)
    u, v, z = u[inside], v[inside], z[inside]
    if u.size == 0:
        return CalibrationResidual(float('nan'), float('nan'), 0, 0.0)

    # Model FRONT surface per pixel: the minimum model depth among the samples
    # landing on it. np.minimum.at rather than a sort — the arrays are small and
    # this keeps the intent visible.
    flat = v * W + u
    model = np.full(H * W, np.inf)
    np.minimum.at(model, flat, z)

    covered = np.flatnonzero(np.isfinite(model))
    meas = depth_m.reshape(-1)[covered]
    valid = (meas >= min_depth) & (meas <= max_depth)
    n_cov = int(covered.size)
    if not np.any(valid):
        return CalibrationResidual(float('nan'), float('nan'), 0,
                                   0.0 if n_cov == 0 else 0.0)

    res = meas[valid] - model[covered][valid]
    med = float(np.median(res))
    mad = float(np.median(np.abs(res - med)))
    leak = float('nan') if gate_m is None else float(np.mean(res < -float(gate_m)))
    return CalibrationResidual(med, mad, int(valid.sum()),
                               float(valid.sum()) / max(1, n_cov), leak,
                               float('nan') if gate_m is None else float(gate_m))
