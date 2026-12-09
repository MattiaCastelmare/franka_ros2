"""Robot mask, rebuilt every frame on a downsampled image (mask_downsample, default 4: < 2 ms) and upsampled
with INTER_NEAREST.

Outputs at full depth resolution: robot_mask, search_exclusion_mask (dilated beyond it), contours, ee_source_mask
(where the end-effector dilation dominates), dilation_margins_px (body, ee) and robot_depth, the robot's own
depth per pixel (+inf elsewhere). robot_depth lets DistanceEngine keep what is in front of the arm: a silhouette
alone hides a hand inside the dilation halo at any depth (4-8 cm at 1.5 m), while less dilation lets robot pixels
leak as obstacles at ~0. Its holes (sparse mesh samples) are filled by a min-filter with the dilation's element."""
from __future__ import annotations

from typing import Dict, List, Optional, Tuple

import cv2
import numpy as np


class MaskBuilder:
    """Builds and caches robot mask, exclusion mask, and contours."""

    def __init__(
        self,
        link_mesh_samples: Dict[str, np.ndarray],
        R_base: np.ndarray,
        t_base: np.ndarray,
        ee_link: str,
        mask_cfg: dict,
        skip_max: int = 4,
        link_thresh_m: float = 0.01,
        logger=None,
    ):
        #: Finite stand-in for +inf while the depth buffer is min-filtered:
        #: cv2 will not erode an array containing inf. Far beyond any depth the
        #: camera reports (distance.max_depth_m is 4 m), so it can never be
        #: mistaken for a real surface, and it is restored to inf afterwards.
        self._depth_far_sentinel = 1.0e6
        #: (H, W) float32, the robot's expected depth per pixel; +inf where the
        #: robot is not. Empty until the first rebuild().
        self.robot_depth = None
        self._zbuf = None
        self._samples     = link_mesh_samples
        self._R_base      = R_base
        self._t_base      = t_base
        self._ee_link     = ee_link
        self._cfg         = mask_cfg
        self._skip_max    = skip_max
        self._link_thresh = link_thresh_m
        self._log         = logger
        self._ds          = max(1, int(mask_cfg.get('mask_downsample', 4)))

        self._K: Optional[np.ndarray] = None

        self._frame_skip   = 0
        self._last_t_vecs: Dict[str, np.ndarray] = {}

        # Pre-allocated downsampled mask buffers (re-used across rebuilds).
        self._buf_ds_shape: Optional[Tuple[int, int]] = None
        self._mask_normal_buf: Optional[np.ndarray] = None
        self._mask_ee_buf: Optional[np.ndarray] = None

        self.robot_mask: Optional[np.ndarray] = None
        self.search_exclusion_mask: Optional[np.ndarray] = None
        self.contours: Optional[list] = None
        self.ee_source_mask: Optional[np.ndarray] = None
        self.dilation_margins_px: Tuple[int, int] = (0, 0)

    def set_intrinsics(self, K: np.ndarray):
        self._K = K

    def needs_rebuild(self, transforms: dict) -> bool:
        self._frame_skip += 1
        if self._frame_skip >= self._skip_max:
            self._frame_skip = 0
            return True
        for name, (_, t_new) in transforms.items():
            t_old = self._last_t_vecs.get(name)
            if t_old is None or np.linalg.norm(t_new - t_old) > self._link_thresh:
                self._frame_skip = 0
                return True
        return False

    def rebuild(self, transforms: dict, depth_shape: Tuple[int, int]):
        """Recompute all mask outputs on a downsampled image, then upsample."""
        if self._K is None:
            return

        H, W = depth_shape
        ds   = self._ds
        Hds  = max(1, H // ds)
        Wds  = max(1, W // ds)

        # Scale dilation radii to downsampled space (min 1 to preserve connectivity)
        dilate_px    = max(1, int(self._cfg['robot_mask_dilate_px'])     // ds)
        ee_dilate_px = max(1, int(self._cfg['ee_mask_dilate_px'])         // ds)
        extra_px     =        int(self._cfg['search_exclusion_extra_px']) // ds

        ds_shape = (Hds, Wds)
        if self._buf_ds_shape != ds_shape:
            self._buf_ds_shape    = ds_shape
            self._mask_normal_buf = np.zeros(ds_shape, dtype=np.uint8)
            self._mask_ee_buf     = np.zeros(ds_shape, dtype=np.uint8)
            self._zbuf            = np.empty(ds_shape, dtype=np.float32)
        else:
            self._mask_normal_buf[:] = 0
            self._mask_ee_buf[:]     = 0
        mask_normal = self._mask_normal_buf
        mask_ee     = self._mask_ee_buf
        # +inf = "the robot is not at this pixel". np.minimum.at then writes the
        # nearest projected sample, which is what a z-buffer is.
        zbuf = self._zbuf
        zbuf[:] = np.inf

        for link_name, pts_local in self._samples.items():
            if link_name not in transforms:
                continue
            R, t = transforms[link_name]
            pts_base = (R @ pts_local.T).T + t

            p_cam    = (self._R_base.T @ (pts_base - self._t_base).T).T
            in_front = p_cam[:, 2] > 0
            p_cam    = p_cam[in_front]
            if p_cam.shape[0] == 0:
                continue

            uv = (self._K @ p_cam.T).T
            us = (uv[:, 0] / uv[:, 2]).astype(int)
            vs = (uv[:, 1] / uv[:, 2]).astype(int)

            # Boundary check at full resolution, then scale to downsampled coords
            ok = (us >= 0) & (us < W) & (vs >= 0) & (vs < H)
            us = us[ok] // ds
            vs = vs[ok] // ds

            if link_name == self._ee_link:
                mask_ee[vs, us] = 255
            else:
                mask_normal[vs, us] = 255

            # The nearest sample depth per pixel (np.minimum.at: repeated indices keep the minimum).
            np.minimum.at(zbuf, (vs, us), p_cam[ok, 2].astype(np.float32))

        mask_normal = _dilate(mask_normal, dilate_px)
        mask_ee     = _dilate(mask_ee,     ee_dilate_px)

        # End-effector margin data for DistanceEngine (the dilation converted back to metres and subtracted, so an obstacle at
        # the dilated border reads ~0): True where the EE dilation dominates the body one; ties go to the EE (the larger,
        # conservative margin). Computed before np.maximum, consistent with the winning pixel.
        ee_source_ds = (mask_ee >= mask_normal) & (mask_ee > 0)

        combined_u8 = np.maximum(mask_normal, mask_ee)   # (Hds, Wds) uint8

        # Contours computed on downsampled mask; coordinates scaled to full res
        contours_ds, _ = cv2.findContours(
            combined_u8, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        self.contours = [c * ds for c in contours_ds]

        # Upsample to full resolution with nearest-neighbour (preserves edges)
        combined_full      = cv2.resize(combined_u8, (W, H), interpolation=cv2.INTER_NEAREST)
        self.robot_mask    = combined_full > 0

        # Exclusion mask: apply extra dilation on downsampled image, then upsample
        excl_ds = combined_u8.copy()
        if extra_px > 0:
            excl_ds = _dilate(excl_ds, extra_px)
        excl_full = cv2.resize(excl_ds, (W, H), interpolation=cv2.INTER_NEAREST)
        self.search_exclusion_mask = excl_full > 0

        # The EE origin through the same extra dilation band as excl_ds, upsampled with NEAREST like the exclusion mask.
        ee_source_u8 = ee_source_ds.astype(np.uint8) * 255
        if extra_px > 0:
            ee_source_u8 = _dilate(ee_source_u8, extra_px)
        ee_source_full = cv2.resize(ee_source_u8, (W, H), interpolation=cv2.INTER_NEAREST)
        self.ee_source_mask = ee_source_full > 0

        # Depth buffer: fill the holes with a min-filter over the mask's structuring element (the buffer then covers the
        # exclusion mask exactly), then upsample. +inf (no robot) is kept apart by eroding a finite sentinel.
        far = float(self._depth_far_sentinel)
        z_fin = np.where(np.isfinite(zbuf), zbuf, far).astype(np.float32)
        r_fill = max(dilate_px, ee_dilate_px) + max(extra_px, 0)
        if r_fill > 0:
            z_fin = cv2.erode(z_fin, _kernel(r_fill))
        z_fin[z_fin >= far - 1e-3] = np.inf
        self.robot_depth = cv2.resize(z_fin, (W, H),
                                      interpolation=cv2.INTER_NEAREST)

        # The ACTUAL total margins at full resolution: the dilation radius is
        # applied in the downsampled space, so a radius of N downsampled px is
        # N·ds px at full resolution. The base dilation + the extra per source are added.
        self.dilation_margins_px = (
            dilate_px * ds + extra_px * ds,        # margin_body_px
            ee_dilate_px * ds + extra_px * ds,     # margin_ee_px
        )

        self._last_t_vecs = {n: t.copy() for n, (_, t) in transforms.items()}

    def invalidate(self):
        self._frame_skip  = self._skip_max
        self._last_t_vecs = {}


def _kernel(r: int):
    """The structuring element ``_dilate`` uses, exposed so the depth buffer can
    be eroded with exactly the same shape the mask was dilated with."""
    return cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2 * r + 1, 2 * r + 1))


def _dilate(mask: np.ndarray, r: int) -> np.ndarray:
    if r <= 0 or not np.any(mask):
        return mask
    k = 2 * r + 1
    return cv2.dilate(mask, _kernel(r))
