#!/usr/bin/env python3
"""Fit the render camera's pinhole intrinsics (focal length, principal point) in the 950x590 crop used by compose3,
from the green nominal-path markers of one raw frame. The camera pose is the fixed GUI pose of render_cell.sh.
Visualisation only (arrows of plan §8). Runs on the host.

usage: python3 -I calib.py <raw.mkv> <frame index> <out.json>
"""
import json, subprocess, sys

import numpy as np
from scipy.optimize import minimize
from scipy.spatial import cKDTree

POS = np.array([1.018, -0.628, 0.742])
QX, QY, QZ, QW = -0.1793, 0.0520, 0.9435, 0.2737


def rot(x, y, z, w):
    n = np.sqrt(x * x + y * y + z * z + w * w); x, y, z, w = x / n, y / n, z / n, w / n
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


R = rot(QX, QY, QZ, QW)          # camera -> world


def project(P, f, cx, cy):
    Pc = (np.asarray(P) - POS) @ R    # world -> camera (rows)
    x, y, z = Pc[..., 0], Pc[..., 1], Pc[..., 2]
    return np.stack([cx - f * y / x, cy - f * z / x], -1)


if __name__ == '__main__':
    raw, k, out = sys.argv[1], int(sys.argv[2]), sys.argv[3]
    img = subprocess.run(['ffmpeg', '-loglevel', 'error', '-i', raw, '-vf', f'select=eq(n\\,{k}),crop=950:590:0:49',
                          '-frames:v', '1', '-f', 'rawvideo', '-pix_fmt', 'rgb24', '-'], capture_output=True,
                         check=True).stdout
    I = np.frombuffer(img, np.uint8).reshape(590, 950, 3).astype(int)
    r, g, b = I[..., 0], I[..., 1], I[..., 2]
    m = (g > 140) & (g > r + 60) & (g > b + 50)
    vs, us = np.nonzero(m)
    G = np.stack([us, vs], 1).astype(float)
    a = np.linspace(0, 2 * np.pi, 720, endpoint=False)
    C = np.stack([np.full_like(a, 0.4), 0.25 * np.cos(a), 0.45 + 0.25 * np.sin(a)], 1)
    tree = cKDTree(G)

    def cost(th):
        uv = project(C, *th)
        d, _ = tree.query(uv)                                # every projected circle point near a green pixel
        d2, _ = cKDTree(uv).query(G)                         # every green pixel near the projected circle
        return float(np.mean(np.minimum(d, 30) ** 2) + np.mean(np.minimum(d2, 30) ** 2))

    best = None
    for f in np.linspace(300, 1600, 27):
        for cx in np.linspace(300, 700, 9):
            for cy in np.linspace(150, 450, 7):
                c = cost((f, cx, cy))
                if best is None or c < best[0]:
                    best = (c, (f, cx, cy))
    res = minimize(cost, best[1], method='Nelder-Mead', options=dict(xatol=0.05, fatol=1e-4, maxiter=4000))
    f, cx, cy = res.x
    uv = project(C, f, cx, cy)
    d, _ = tree.query(uv)
    rep = dict(f=float(f), cx=float(cx), cy=float(cy), green_px=int(len(G)), cost=float(res.fun),
               circle_px_median_err=float(np.median(d)), circle_px_p90_err=float(np.percentile(d, 90)),
               frame=k, raw=raw)
    json.dump(rep, open(out, 'w'), indent=1)
    print(json.dumps(rep))
