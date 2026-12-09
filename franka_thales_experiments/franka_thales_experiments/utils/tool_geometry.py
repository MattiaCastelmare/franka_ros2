"""What is mounted on the flange (gripper, D405, its bracket) as points on the end-effector link.

KUKA's meshes stop at the flange, so without this the robot mask and its depth buffer know
nothing of the tool: the camera sees the gripper and the D405 as an obstacle touching the arm.
The shapes are described in ``meshes.tool_shapes`` of fr3_complete.yaml, in the ``tool0`` frame
(z out of the flange), as boxes and cylinders; they are sampled on their surface and expressed
in the frame of ``meshes.tool_link`` (link_6, the last link with a mesh, rigid with tool0), so
they move with it and get its end-effector dilation in the mask.

Pure numpy, no ROS: the robot mask, the simulated depth camera and the extrinsics refinement
all sample the same shapes.
"""

from __future__ import annotations

import numpy as np

# link_6 -> tool0 of KUKA's iisy URDF (joint link6-tool0: xyz 0 0 -0.178, rpy 0 pi 0)
LINK6_TO_TOOL0_R = np.diag([-1.0, 1.0, -1.0])
LINK6_TO_TOOL0_T = np.array([0.0, 0.0, -0.178])


def _sample_box(center, size, n, rng):
    """n points on the surface of an axis-aligned box, by face area."""
    c, s = np.asarray(center, float), np.asarray(size, float)
    areas = np.array([s[1] * s[2], s[1] * s[2], s[0] * s[2], s[0] * s[2],
                      s[0] * s[1], s[0] * s[1]])
    face = rng.choice(6, size=n, p=areas / areas.sum())
    p = rng.uniform(-0.5, 0.5, size=(n, 3)) * s
    axis, sign = face // 2, np.where(face % 2 == 0, -0.5, 0.5)
    p[np.arange(n), axis] = sign * s[axis]
    return p + c


def _sample_cylinder(center, radius, z0, z1, n, rng):
    """n points on a cylinder along tool0 z (side and caps), by area."""
    r, h = float(radius), float(z1 - z0)
    side, cap = 2 * np.pi * r * h, np.pi * r * r
    kind = rng.choice(3, size=n, p=np.array([side, cap, cap]) / (side + 2 * cap))
    th = rng.uniform(0, 2 * np.pi, n)
    rr = np.where(kind == 0, r, r * np.sqrt(rng.uniform(0, 1, n)))
    z = np.where(kind == 0, rng.uniform(z0, z1, n), np.where(kind == 1, z0, z1))
    cx, cy = float(center[0]), float(center[1])
    return np.column_stack([cx + rr * np.cos(th), cy + rr * np.sin(th), z])


def sample_tool0(shapes: list, points_per_shape: int, seed: int = 0) -> np.ndarray:
    """Surface points of ``shapes`` in the tool0 frame, (N, 3)."""
    rng = np.random.default_rng(seed)
    out = []
    for s in shapes:
        if s['type'] == 'box':
            out.append(_sample_box(s['center'], s['size'], points_per_shape, rng))
        elif s['type'] == 'cylinder':
            out.append(_sample_cylinder(s['center'], s['radius'], s['z'][0], s['z'][1],
                                        points_per_shape, rng))
        else:
            raise ValueError(f"tool shape {s.get('name')}: type must be box or cylinder")
    return np.vstack(out) if out else np.empty((0, 3))


def tool0_to_link6(points: np.ndarray) -> np.ndarray:
    """Points of the tool0 frame expressed in link_6."""
    return points @ LINK6_TO_TOOL0_R.T + LINK6_TO_TOOL0_T


def tool_samples(mesh_cfg: dict, points_per_shape: int | None = None, seed: int = 0):
    """(link, (N, 3) points in that link) of ``meshes.tool_shapes``; None without shapes."""
    shapes = mesh_cfg.get('tool_shapes') or []
    if not shapes:
        return None
    link = mesh_cfg.get('tool_link', 'link_6')
    n = int(points_per_shape or mesh_cfg.get('tool_points_per_shape', 1000))
    pts = sample_tool0(shapes, n, seed)
    # the KUKA: shapes in tool0, moved to link_6; the FR3 (1/12/2026): shapes given directly in tool_link (fr3_link8)
    return link, (tool0_to_link6(pts) if link == 'link_6' else pts)
