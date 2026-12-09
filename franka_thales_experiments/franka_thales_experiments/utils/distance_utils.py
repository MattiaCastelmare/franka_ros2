"""Utility functions for real-time robot-obstacle distance estimation.

Ported from franka_simulation/src/utils.py with hardcoded paths removed; capsules from
:mod:`utils.robot_description`.
All file-loading helpers now accept an explicit path argument.
"""
import numpy as np

from franka_thales_experiments.utils.robot_description import control_points as robot_control_points

# MOVED to utils/config.py (Phase 2). Re-exported under the original names
# so every existing call site keeps working unchanged.
# find_pt_confidence MOVED to utils/perception_msgs.py (Phase 2);
# re-exported so existing call sites keep working.


def get_rotation_from_quaternion(q) -> np.ndarray:
    """Convert a quaternion message object to a 3x3 rotation matrix."""
    qx, qy, qz, qw = q.x, q.y, q.z, q.w
    return np.array([
        [1 - 2*(qy*qy + qz*qz), 2*(qx*qy - qz*qw), 2*(qx*qz + qy*qw)],
        [2*(qx*qy + qz*qw), 1 - 2*(qx*qx + qz*qz), 2*(qy*qz - qx*qw)],
        [2*(qx*qz - qy*qw), 2*(qy*qz + qx*qw), 1 - 2*(qx*qx + qy*qy)],
    ], dtype=float)


# ── Geometric helpers (used by RealTimeDistanceNode) ─────────────────────────


def base_to_cam_z(
    p_base,
    R_base: np.ndarray,
    t_base: np.ndarray,
) -> float:
    """Return the Z-depth (metres, camera frame) of a point in base frame."""
    if p_base is None:
        return 0.0
    p_cam = R_base.T @ (np.asarray(p_base) - t_base)
    return float(p_cam[2])


def compute_roi(
    exclusion_mask,
    H: int,
    W: int,
    margin: int,
    roi_pad_px: int,
) -> tuple:
    """Compute the search-ROI bounding box around the robot exclusion mask.

    Returns (x0, y0, x1, y1) clamped to the image interior (minus *margin*).
    Falls back to the full interior rectangle when the mask is empty or None.
    """
    if exclusion_mask is None:
        return (margin, margin, W - margin, H - margin)
    ys, xs = np.where(exclusion_mask)
    if xs.size == 0 or ys.size == 0:
        return (margin, margin, W - margin, H - margin)
    return (
        max(margin,     int(xs.min()) - roi_pad_px),
        max(margin,     int(ys.min()) - roi_pad_px),
        min(W - margin, int(xs.max()) + roi_pad_px),
        min(H - margin, int(ys.max()) + roi_pad_px),
    )


def define_control_points(
    transforms: dict,
    robot_cfg: dict,
    distance_cfg: dict = None,
) -> list:
    """Build the ordered list of control points along the robot.

    Each entry is a dict with keys:
      point, seg_idx, cp_idx, radius, start_link, end_link
    (see :func:`utils.robot_description.control_points`; ``distance_cfg`` is unused).
    """
    return robot_control_points(transforms, robot_cfg)

