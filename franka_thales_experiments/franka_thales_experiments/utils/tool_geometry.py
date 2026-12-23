"""Sample the FR3 tool shapes directly in their configured link frame."""
from __future__ import annotations

import numpy as np


# The D405 on its support, boxes in the camera's optical frame (min, max) [m]; 23/12/2026, on the D455 images of the real arm: the
# body 42 x 42 x 23 mm, the lens 9 mm off its middle; the plug and the cable's stiff end on its side
D405_BODY = ((-0.012, -0.021, -0.0229), (0.030, 0.021, 0.0001))
D405_PLUG = ((-0.045, -0.008, -0.020), (-0.012, 0.008, -0.004))


def d405_shapes(ext, taped=False, margin=0.01):
    """meshes.tool_shapes from the hand-eye calibration (fr3_link8 -> optical frame): the camera's body, the black support between it and
    the flange, the plug; boxes turned as the camera ('quat', xyzw, in fr3_link8), margin [m] on every side (the calibrations agree to about 1 cm).
    taped (22/12): no support, the body alone with 2 cm for the tape and the plug."""
    q, t = np.array([ext['rotation'][k] for k in 'xyzw'], float), np.array([ext['translation'][k] for k in 'xyz'], float)
    q = q / np.linalg.norm(q)

    def shape(name, lo, hi, m):
        a, b = np.asarray(lo) - m, np.asarray(hi) + m
        return {'name': name, 'type': 'box', 'center': [round(float(v), 4) for v in _rotation(q) @ ((a + b) / 2) + t],
                'size': [round(float(v), 4) for v in b - a], 'quat': [round(float(v), 6) for v in q]}

    if taped:
        return [shape('d405', *D405_BODY, 0.02)]
    # the support: as wide as the body, from the flange's face (z = 0) to the body, 1 cm further towards the flange's axis
    support = ((D405_BODY[0][0], D405_BODY[0][1], -t[2]), (D405_BODY[1][0], D405_BODY[1][1] + 0.01, D405_BODY[0][2]))
    return [shape('d405', *D405_BODY, margin), shape('d405_support', *support, margin), shape('d405_plug', *D405_PLUG, margin)]


def _rotation(q):
    x, y, z, w = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def _sample_box(center, size, n, rng, quat=None):
    """n points on the surface of a box (axis-aligned, or turned by quat xyzw), by face area."""
    c, s = np.asarray(center, float), np.asarray(size, float)
    areas = np.array([s[1] * s[2], s[1] * s[2], s[0] * s[2], s[0] * s[2],
                      s[0] * s[1], s[0] * s[1]])
    face = rng.choice(6, size=n, p=areas / areas.sum())
    p = rng.uniform(-0.5, 0.5, size=(n, 3)) * s
    axis, sign = face // 2, np.where(face % 2 == 0, -0.5, 0.5)
    p[np.arange(n), axis] = sign * s[axis]
    return (p if quat is None else p @ _rotation(quat).T) + c


def _sample_cylinder(center, radius, z0, z1, n, rng):
    """n points on a cylinder along tool link z (side and caps), by area."""
    r, h = float(radius), float(z1 - z0)
    side, cap = 2 * np.pi * r * h, np.pi * r * r
    kind = rng.choice(3, size=n, p=np.array([side, cap, cap]) / (side + 2 * cap))
    th = rng.uniform(0, 2 * np.pi, n)
    rr = np.where(kind == 0, r, r * np.sqrt(rng.uniform(0, 1, n)))
    z = np.where(kind == 0, rng.uniform(z0, z1, n), np.where(kind == 1, z0, z1))
    cx, cy = float(center[0]), float(center[1])
    return np.column_stack([cx + rr * np.cos(th), cy + rr * np.sin(th), z])


def sample_tool(shapes: list, points_per_shape: int, seed: int = 0) -> np.ndarray:
    """Surface points of ``shapes`` in the tool link frame, (N, 3)."""
    rng = np.random.default_rng(seed)
    out = []
    for s in shapes:
        if s['type'] == 'box':
            out.append(_sample_box(s['center'], s['size'], points_per_shape, rng, s.get('quat')))
        elif s['type'] == 'cylinder':
            out.append(_sample_cylinder(s['center'], s['radius'], s['z'][0], s['z'][1],
                                        points_per_shape, rng))
        else:
            raise ValueError(f"tool shape {s.get('name')}: type must be box or cylinder")
    return np.vstack(out) if out else np.empty((0, 3))


def tool_samples(mesh_cfg: dict, points_per_shape: int | None = None, seed: int = 0):
    """(link, (N, 3) points in that link) of ``meshes.tool_shapes``; None without shapes."""
    shapes = mesh_cfg.get('tool_shapes') or []
    if not shapes:
        return None
    link = mesh_cfg['tool_link']
    n = int(points_per_shape or mesh_cfg.get('tool_points_per_shape', 1000))
    pts = sample_tool(shapes, n, seed)
    return link, pts
