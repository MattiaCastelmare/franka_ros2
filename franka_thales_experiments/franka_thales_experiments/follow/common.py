"""Constants and small geometry helpers shared by the parts of handover_manager."""
import numpy as np

from franka_thales_experiments.utils.robot_description import joint_names as _joint_names
JOINTS = _joint_names()   # fr3_joint1 ... fr3_joint7
DOWN = np.array([0.0, 0.0, -1.0])


def stamp(h):
    return h.stamp.sec + 1e-9 * h.stamp.nanosec


def vertical(R):
    """R turned to the tool pointing straight down, same heading."""
    x = R[:, 0] - (R[:, 0] @ DOWN) * DOWN
    if np.linalg.norm(x) < 1e-3:
        x = R[:, 1] - (R[:, 1] @ DOWN) * DOWN
    x /= np.linalg.norm(x)
    return np.column_stack([x, np.cross(DOWN, x), DOWN])


def look_at(R, z_dir, max_tilt):
    """R with its approach axis towards z_dir, at most max_tilt from straight down, heading kept."""
    z = z_dir / max(np.linalg.norm(z_dir), 1e-9)
    tilt = np.arccos(np.clip(z @ DOWN, -1.0, 1.0))
    if tilt > max_tilt:
        h = z - (z @ DOWN) * DOWN
        z = np.cos(max_tilt) * DOWN + np.sin(max_tilt) * h / max(np.linalg.norm(h), 1e-9)
    x = R[:, 0] - (R[:, 0] @ z) * z
    x /= max(np.linalg.norm(x), 1e-9)
    return np.column_stack([x, np.cross(z, x), z])
