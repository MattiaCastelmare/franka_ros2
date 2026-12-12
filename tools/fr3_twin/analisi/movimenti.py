#!/usr/bin/env python3
"""12/12/2026 (the user: "oscillations and up-and-down motions must be kept to the minimum"): in the FOLLOW phases of twin runs, from
the recorded joints (FR3 DH kinematics): joint 7 travel and reversals (moves > 0.15 rad), the TCP's vertical travel and its up/down
reversals (moves > 1 cm), the TCP path length. python3 movimenti.py NAME=RUN,RUN ..."""
import sys
from pathlib import Path
import numpy as np
R = Path.home() / 'Desktop/franka_ros2/risultati'
A = [0, 0, 0, 0.0825, -0.0825, 0, 0.088, 0]
D = [0.333, 0, 0.316, 0, 0.384, 0, 0, 0.107]
AL = [0, -np.pi / 2, np.pi / 2, np.pi / 2, -np.pi / 2, np.pi / 2, np.pi / 2, 0]


def tcp(q):
    T = np.eye(4)
    for i, th in enumerate(list(q) + [0.0]):
        ca, sa, ct, st = np.cos(AL[i]), np.sin(AL[i]), np.cos(th), np.sin(th)
        T = T @ np.array([[ct, -st, 0, A[i]], [st * ca, ct * ca, -sa, -sa * D[i]], [st * sa, ct * sa, ca, ca * D[i]], [0, 0, 0, 1]])
    return (T @ np.array([0, 0, 0.1034, 1.0]))[:3]


def reversals(x, thr):
    segs, acc = [], 0.0
    for v in np.diff(x):
        if acc == 0.0 or np.sign(v) == np.sign(acc):
            acc += v
        else:
            if abs(acc) > thr:
                segs.append(np.sign(acc))
            acc = v
    if abs(acc) > thr:
        segs.append(np.sign(acc))
    return sum(1 for a, b in zip(segs, segs[1:]) if a != b)


for arg in sys.argv[1:]:
    name, runs = arg.split('=')
    j7, j7r, zt, zr, path = [], [], [], [], []
    for r in runs.split(','):
        z = np.load(R / f'joints_{r}.npz', allow_pickle=True)
        js, ph, pt = z['js'], list(z['ph']), z['ph_t']
        for i, p in enumerate(ph):
            if p != 'FOLLOW':
                continue
            t1 = pt[i + 1] if i + 1 < len(pt) else pt[i] + 5
            Q = js[(js[:, 0] >= pt[i]) & (js[:, 0] < t1)][::20, 1:8]
            if len(Q) < 3:
                continue
            P = np.array([tcp(q) for q in Q])
            j7.append(float(np.abs(np.diff(Q[:, 6])).sum())); j7r.append(reversals(Q[:, 6], 0.15))
            zt.append(float(np.abs(np.diff(P[:, 2])).sum())); zr.append(reversals(P[:, 2], 0.01))
            path.append(float(np.linalg.norm(np.diff(P, axis=0), axis=1).sum()))
    j7, j7r, zt, zr, path = map(np.array, (j7, j7r, zt, zr, path))
    print(f'{name:10s} approaches {len(j7):3d} | wrist: {j7.mean():.2f} rad, reversals {j7r.mean():.1f} (>=2: {100 * np.mean(j7r >= 2):.0f} %) | '
          f'TCP up/down: {100 * zt.mean():.0f} cm, reversals {zr.mean():.1f} (>=2: {100 * np.mean(zr >= 2):.0f} %) | path {100 * path.mean():.0f} cm')
