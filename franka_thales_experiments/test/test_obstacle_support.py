"""Obstacle pixels need neighbours at a similar depth (1/12 lab: single noisy depth pixels stopped the gesture)."""
import numpy as np

from franka_thales_experiments.utils.distance_engine import DistanceEngine


def engine(k):
    return DistanceEngine({'min_depth_m': 0.2, 'max_depth_m': 4.0, 'obstacle_min_support': k})


def grid(points, x0=10, y0=10, step=6):
    """(row, col, Z) on the step grid -> ug, vg, Z as compute() has them"""
    r, c, z = (np.array(v) for v in zip(*points))
    return (x0 + c * step).astype(np.int32), (y0 + r * step).astype(np.int32), z.astype(np.float32), (x0, 800, y0, 470, step)


def test_a_lone_pixel_is_noise_a_hand_is_not():
    hand = [(r, c, 1.80 + 0.005 * (r + c)) for r in range(20, 24) for c in range(30, 33)]   # 4 x 3 cells: a hand at 1.8 m, step 6
    lone = [(5, 5, 1.20)]                                                                     # one pixel, nearer
    pair = [(8, 50, 1.50), (8, 51, 1.90)]                                                     # two neighbours at different depths
    ug, vg, Z, roi = grid(hand + lone + pair)
    keep = engine(3)._supported(ug, vg, Z, roi)
    assert keep[:len(hand)].all()
    assert not keep[len(hand):].any()


def test_off_by_default():
    assert engine(0)._min_support == 0


def _scene(mode, obstacle_cols):
    """A 848x480 depth image: background far (3.5 m), a robot mask block, a 5x5-cell obstacle at 1.8 m; one control point."""
    H, W, step, fx = 480, 848, 6, 427.0
    depth = np.full((H, W), 3500, np.uint16)
    mask = np.zeros((H, W), bool); mask[200:280, 380:460] = True          # the robot, excluded
    c0, c1 = obstacle_cols
    depth[220:250, c0:c1] = 1800                                            # the obstacle, 1.8 m
    eng = DistanceEngine({'min_depth_m': 0.2, 'max_depth_m': 4.0, 'margin_mode': mode})
    cx, cy = np.float32(W / 2), np.float32(H / 2)
    cp = {'point': np.array([0.0, 0.0, 1.8], np.float32), 'radius': 0.05, 'seg_idx': 0, 'cp_idx': 0, 'start_link': 'link_6', 'end_link': 'tool0'}
    res, _ = eng.compute(depth, cx, cy, np.float32(1 / fx), np.float32(1 / fx), np.eye(3, dtype=np.float32), np.zeros(3, np.float32),
                         [cp], np.array([0, W]), np.array([0, H]), step, mask, ee_source_mask=mask, dilation_margins_px=(12, 24))
    return float(res[0].distance)


def test_margin_only_at_the_mask_edge():
    # control point at the image centre (424, 240), 1.8 m; obstacle far from the mask: columns 600-630 (the lateral gap is the truth)
    true_far = (600 - 424) * 1.8 / 427.0 - 0.05
    assert abs(_scene('edge', (600, 630)) - true_far) < 0.02          # seen in full: the real gap
    assert _scene('all', (600, 630)) < true_far - 0.04                 # before: 5 cm less (the arm's 12 px margin at 1.8 m)
    # touching the mask (columns 460-490): the hidden-part margin still applies
    assert abs(_scene('edge', (460, 490)) - _scene('all', (460, 490))) < 1e-6
