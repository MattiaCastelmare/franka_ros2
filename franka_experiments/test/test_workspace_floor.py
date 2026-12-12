"""DistanceEngine min_obstacle_z_m: the table the robot stands on is not an obstacle.

A camera 1 m above the base looks straight down at a table 4 cm under it. Without the floor
the table is the nearest obstacle of a control point 30 cm up; with min_obstacle_z_m it is
dropped, and anything standing on the table is still seen.
"""

import numpy as np

from franka_experiments.utils.distance_engine import DistanceEngine

W = H = 160
FX = FY = 200.0
CX = CY = 80.0
STEP = 4
CAM_HEIGHT = 1.0
TABLE_Z = -0.04
# camera → base: optical z (forward) down, y opposite to the base y
R_DOWN = np.diag([1.0, -1.0, -1.0]).astype(np.float32)
T_CAM = np.array([0.0, 0.0, CAM_HEIGHT], dtype=np.float32)
CP = {'point': np.array([0.0, 0.0, 0.30]), 'seg_idx': 4, 'cp_idx': 0, 'radius': 0.05,
      'start_link': 'link_4', 'end_link': 'link_4'}


def _table(box_top_z=None):
    """Depth [mm] of the table; with box_top_z a box in the middle of the image."""
    depth = np.full((H, W), int(round((CAM_HEIGHT - TABLE_Z) * 1000)), dtype=np.uint16)
    if box_top_z is not None:
        depth[60:100, 60:100] = int(round((CAM_HEIGHT - box_top_z) * 1000))
    return depth


def _distance(min_obstacle_z, depth):
    cfg = {'min_depth_m': 0.15, 'max_depth_m': 4.0, 'lpf_alpha': 0.0}
    if min_obstacle_z is not None:
        cfg['min_obstacle_z_m'] = min_obstacle_z
    results, _ = DistanceEngine(cfg).compute(
        depth=depth, cx_f32=np.float32(CX), cy_f32=np.float32(CY),
        fx_inv_f32=np.float32(1.0 / FX), fy_inv_f32=np.float32(1.0 / FY),
        R_base_f32=R_DOWN, t_base_f32=T_CAM, control_points=[CP],
        x=np.array([0, W]), y=np.array([0, H]), step=STEP, search_exclusion_mask=None)
    return results[0].distance


def test_without_the_floor_the_table_is_the_obstacle():
    d = _distance(None, _table())
    assert abs(d - (0.30 - TABLE_Z - 0.05)) < 0.01


def test_the_floor_drops_the_table():
    assert _distance(0.03, _table()) == float('inf')


def test_an_object_on_the_table_is_still_seen():
    d = _distance(0.03, _table(box_top_z=0.15))
    assert abs(d - (0.30 - 0.15 - 0.05)) < 0.01
