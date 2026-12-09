"""Depth-aware connected components of the obstacle pixels (used by DistanceEngine for one row per object).

Two pixels are linked only if they are grid neighbours AND their depths differ by less than ``depth_jump``: plain 2D
connectivity fuses a hand with the wall behind it (they touch in the image), and the result is no physical object.
The engine samples the ROI every ``step`` pixels, so the labelling runs on that grid, where neighbours are adjacent.
"""

from __future__ import annotations

import numpy as np


def _neighbour_edges(idx: np.ndarray, Zg: np.ndarray, dv: int, du: int,
                     depth_jump: float):
    """Index pairs of occupied, adjacent cells whose depths are compatible.

    One vectorised pass per offset: slice the index image against a shifted copy
    of itself and keep the positions where BOTH cells hold a point and the two
    depths differ by less than ``depth_jump``. No Python loop over pixels.
    """
    H, W = idx.shape
    v0, v1 = (dv, H) if dv >= 0 else (0, H + dv)
    u0, u1 = (du, W) if du >= 0 else (0, W + du)
    if v1 <= v0 or u1 <= u0:
        return np.empty(0, np.int64), np.empty(0, np.int64)
    a = idx[v0 - dv:v1 - dv, u0 - du:u1 - du]
    b = idx[v0:v1, u0:u1]
    za = Zg[v0 - dv:v1 - dv, u0 - du:u1 - du]
    zb = Zg[v0:v1, u0:u1]
    m = (a >= 0) & (b >= 0) & (np.abs(za - zb) <= depth_jump)
    return a[m].astype(np.int64), b[m].astype(np.int64)


def label_points(u: np.ndarray, v: np.ndarray, z: np.ndarray, *, step: int = 1,
                 connectivity: int = 8, depth_jump: float = 0.10):
    """``(n_labels, labels)``: one label per input point (pixel u, v, depth z)."""
    n = u.size
    if n == 0:
        return 0, np.empty(0, np.int64)
    st = max(1, int(step))
    uu = (u.astype(np.int64) - int(u.min())) // st
    vv = (v.astype(np.int64) - int(v.min())) // st
    idx = np.full((int(vv.max()) + 1, int(uu.max()) + 1), -1, dtype=np.int64)
    idx[vv, uu] = np.arange(n, dtype=np.int64)
    Zg = np.zeros(idx.shape, dtype=np.float64)
    Zg[vv, uu] = z

    # Each unordered neighbour pair is generated exactly once: right and down
    # for 4-connectivity, plus the two diagonals for 8.
    offsets = [(0, 1), (1, 0)]
    if int(connectivity) == 8:
        offsets += [(1, 1), (1, -1)]
    pairs = [_neighbour_edges(idx, Zg, dv, du, float(depth_jump))
             for dv, du in offsets]
    src = np.concatenate([p[0] for p in pairs]) if pairs else np.empty(0, np.int64)
    dst = np.concatenate([p[1] for p in pairs]) if pairs else np.empty(0, np.int64)

    from scipy.sparse import coo_matrix
    from scipy.sparse.csgraph import connected_components
    g = coo_matrix((np.ones(src.size, dtype=np.int8), (src, dst)), shape=(n, n))
    return connected_components(g, directed=False, return_labels=True)


