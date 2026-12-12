"""mask.halo_margin_mode: border — the halo margin is paid only next to the halo.

The exclusion halo hides the part of an obstacle that sits inside it, so the
pixel that stands in for that part (the one next to the border) must report
the margin; a pixel far from the robot in the image hides nothing.
"""

import numpy as np

from franka_experiments.utils.distance_engine import DistanceEngine, _DEPTH_TO_M
from franka_experiments.utils.mask_builder import MaskBuilder

H, W = 120, 160
FX = 100.0
K = np.array([[FX, 0.0, W / 2], [0.0, FX, H / 2], [0.0, 0.0, 1.0]])
Z_ROBOT = 1.0


def builder(mode, **extra):
    # A vertical bar of samples 1 m in front of the camera (camera frame = base frame).
    ys = np.linspace(-0.3, 0.3, 200)
    pts = np.stack([np.zeros_like(ys), ys, np.full_like(ys, Z_ROBOT)], axis=1)
    cfg = {'mask_downsample': 4, 'robot_mask_dilate_px': 4, 'ee_mask_dilate_px': 4,
           'search_exclusion_extra_px': 12, 'halo_margin_mode': mode, **extra}
    mb = MaskBuilder({'link_1': pts}, np.eye(3), np.zeros(3), 'link_6', cfg)
    mb.set_intrinsics(K)
    mb.rebuild({'link_1': (np.eye(3), np.zeros(3))}, (H, W))
    return mb


def test_all_mode_leaves_no_factor():
    assert builder('all').halo_factor is None


def test_factor_is_one_at_the_border_and_falls_to_zero_far_away():
    mb = builder('border', halo_border_slack_px=4, halo_border_taper=1.0)
    f, ex = mb.halo_factor, mb.search_exclusion_mask
    row = f[H // 2]
    cols = np.flatnonzero(ex[H // 2])
    right = cols.max()
    assert np.all(row[ex[H // 2]] == 1.0)               # inside the exclusion
    assert row[right + 1] == 1.0                         # just beyond the border
    assert row[-1] == 0.0                                # far away
    assert np.all(np.diff(row[right:]) <= 1e-6)          # never grows moving away


def _engine():
    return DistanceEngine({'min_depth_m': 0.15, 'max_depth_m': 4.0, 'lpf_alpha': 0.0})


def _report(mb, obstacle_col):
    depth = np.zeros((H, W), dtype=np.uint16)
    depth[H // 2 - 2:H // 2 + 3, obstacle_col] = np.uint16(Z_ROBOT / _DEPTH_TO_M)
    cp = [{'point': np.array([0.0, 0.0, Z_ROBOT], np.float32), 'radius': 0.0, 'seg_idx': 0,
           'cp_idx': 0, 'start_link': 'link_1', 'end_link': 'link_1'}]
    kw = dict(depth=depth, cx_f32=np.float32(K[0, 2]), cy_f32=np.float32(K[1, 2]),
              fx_inv_f32=np.float32(1 / FX), fy_inv_f32=np.float32(1 / FX),
              R_base_f32=np.eye(3, dtype=np.float32), t_base_f32=np.zeros(3, np.float32),
              control_points=cp, x=(0, W), y=(0, H), step=1,
              search_exclusion_mask=mb.search_exclusion_mask,
              ee_source_mask=mb.ee_source_mask, dilation_margins_px=mb.dilation_margins_px,
              halo_factor=mb.halo_factor)
    res, _ = _engine().compute(**kw)
    return res[0].distance


def test_border_mode_matches_all_next_to_the_halo_and_drops_the_margin_far_away():
    legacy, border = builder('all'), builder('border', halo_border_slack_px=4, halo_border_taper=1.0)
    right = np.flatnonzero(legacy.search_exclusion_mask[H // 2]).max()
    near, far = right + 1, W - 5
    margin_m = legacy.dilation_margins_px[0] * Z_ROBOT / FX
    assert abs(_report(border, near) - _report(legacy, near)) < 1e-6
    geometric = (far - W / 2) * Z_ROBOT / FX
    assert abs(_report(legacy, far) - (geometric - margin_m)) < 0.01
    assert abs(_report(border, far) - geometric) < 0.01
