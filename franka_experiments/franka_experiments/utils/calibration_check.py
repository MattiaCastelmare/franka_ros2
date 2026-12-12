"""Is the hand-eye calibration still the one this camera was calibrated with?

The distance pipeline assumes that the link meshes projected through ``camera_extrinsics.yaml`` land on the robot's
actual pixels; with a stale extrinsic the mask is subtracted in the wrong place and the arm becomes its own obstacle,
with no error anywhere. This compares model and measurement:

    residual = depth_measured(u, v) − depth_model(u, v)

over the pixels the model covers, the model depth being the MINIMUM over the samples landing on a pixel (its front
surface: back-facing samples are invisible) and the statistic the MEDIAN (robust to real occlusions).

A DRIFT detector, not an absolute verdict: the model side is biased far by the sampling density (median −0.9 /
+1.4 / +6.0 cm at 300 / 3000 / 20000 samples per link, one scene and extrinsic). That bias cancels between runs, so
record the value right after a calibration you trust (``baseline_m``) and a later shift means the geometry moved (a
knocked camera, a loose mount, a file that no longer matches the rig). It cannot tell a bad extrinsic from a bad
URDF or depth scale. Pure numpy.
"""

from __future__ import annotations

from typing import Dict, NamedTuple, Optional

import numpy as np


class CalibrationResidual(NamedTuple):
    """Outcome of one check.

    Attributes:
        median_m: [m] median of ``measured − model``; POSITIVE = measured surface FARTHER than the model. NaN when
            nothing was covered.
        mad_m: [m] its median absolute deviation: a large median with a small spread is a rigid offset (stale
            extrinsic), a large spread a shape/scale problem.
        n_pixels: pixels with both a model depth and a valid measurement (small counts: the median means little).
        coverage: fraction of the model's pixels with a valid measurement.
        leak_frac: fraction of those pixels more than ``gate_m`` IN FRONT of the model, i.e. arm pixels the depth
            gate would keep as obstacles (NaN without a gate): what says whether bias + tol is wide enough.
        gate_m: the gate ``leak_frac`` was computed against.
    """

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
    """Compare the projected robot model against the measured depth.

    Args:
        link_samples_base: link name → (M, 3) mesh sample points already in BASE
            frame (i.e. the same points ``MaskBuilder`` projects, after their
            link transform). Values are concatenated; the split by link is
            irrelevant here and only kept so the caller can pass its own dict.
        R_base / t_base: camera→base extrinsic, the same pair the rest of the
            pipeline uses. ``p_cam = R_baseᵀ (p_base − t_base)``.
        K: (3, 3) depth intrinsics.
        depth_m: (H, W) depth in METRES. Note metres, not the raw millimetre
            uint16 — the caller converts, because the scale factor is the
            caller's business and getting it wrong here would look exactly like
            a calibration error.
        min_depth / max_depth: validity band for a measurement, matching the
            distance engine's own.
        step: subsample the model points by this factor. The check runs at most
            once a second, and a few thousand samples already pin a median.
        gate_m: [m] the mask's depth gate (``depth_gate_bias_m +
            depth_gate_tol_m``). When given, ``leak_frac`` is the share of arm
            pixels measured more than this in front of the model.

    Returns:
        A :class:`CalibrationResidual`.
    """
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
