#!/usr/bin/env python3
"""TPPC final campaign, plan §7.1: a geometric model of what the depth pipeline can see (IN THE CONTAINER).

Obstacle surface (sphere or axis-aligned box) sampled densely; a point is kept if
  (1) it faces the camera (self-occlusion by the obstacle), and
  (2) it is NOT deleted by the self-filter blind shell (F-8-21): deleted if, seen from the camera, it lies within
      (CP radius + dil) of some control point's line of sight and less than `shell` (0.16 m) in FRONT of that CP's
      surface (robot occlusion of the obstacle is also removed: points BEHIND a CP's sphere are hidden).
For one control point: truth gap, gap to the nearest visible point (occlusion only), and gap to the nearest point
that survives both (the model's best-case perceived gap). Approximation: the arm is modelled by the 11 truth CP
spheres only, so the silhouette is under-estimated (links between CPs are not modelled).
usage: visible_gap_model.py <cell_dir> <cp_label> <t1,t2,...> <out.json> [--shell 0.16 --dil 0.02]"""
import json, sys
import numpy as np
CAM = np.array([1.993009, 0.032024, 1.080394])
cell, cpn, tl, outp = sys.argv[1].rstrip('/'), sys.argv[2], [float(x) for x in sys.argv[3].split(',')], sys.argv[4]
SHELL = float(sys.argv[sys.argv.index('--shell') + 1]) if '--shell' in sys.argv else 0.16
DIL = float(sys.argv[sys.argv.index('--dil') + 1]) if '--dil' in sys.argv else 0.02
z = np.load(cell + '/truth.npz', allow_pickle=True)
T0 = json.load(open(cell + '/run_manifest_sim.json'))['episode']['t_start_sim']
lab = list(z['labels']); rc = z['cp_radius']; i0 = lab.index(cpn)
he = z['obstacle_half_extents'][0] if 'obstacle_half_extents' in z.files else None
BOX = he is not None and np.all(np.isfinite(he)) and float(np.max(he)) > 0
if BOX:
    he = np.asarray(he, float); g = np.linspace(-1, 1, 61); A_, B_ = np.meshgrid(g, g); A_, B_ = A_.ravel(), B_.ravel()
    S_, U_ = [], []
    for ax in range(3):
        o1, o2 = [k for k in range(3) if k != ax]
        for sg in (-1.0, 1.0):
            P_ = np.zeros((len(A_), 3)); P_[:, ax] = sg * he[ax]; P_[:, o1] = A_ * he[o1]; P_[:, o2] = B_ * he[o2]
            N_ = np.zeros((len(A_), 3)); N_[:, ax] = sg
            S_.append(P_); U_.append(N_)
    S_, U_ = np.vstack(S_), np.vstack(U_)
else:
    R = float(z['obstacle_radius'][0])
    U_ = np.random.default_rng(0).normal(size=(40000, 3)); U_ /= np.linalg.norm(U_, axis=1, keepdims=True); S_ = R * U_
rows = []
for tq in tl:
    k = int(np.argmin(np.abs(z['t'] - T0 - tq)))
    s = z['p'][k, 0] + S_
    vis = ((CAM - s) * U_).sum(1) > 0
    ray = s - CAM; ds = np.linalg.norm(ray, axis=1); ur = ray / ds[:, None]
    keep = vis.copy()
    for j in range(len(lab)):
        c = z['cp'][k, j]; vc = c - CAM; along = ur @ vc                     # CP centre projected on each ray
        perp = np.linalg.norm(vc[None, :] - along[:, None] * ur, axis=1)
        inside = perp < rc[j] + DIL
        front = (along - rc[j]) - ds                                         # > 0: point in front of the CP surface
        keep &= ~(inside & (front > 0) & (front < SHELL))                    # blind shell
        keep &= ~(inside & (front <= 0))                                     # hidden behind the arm
    cp = z['cp'][k, i0]
    d = np.linalg.norm(s - cp, axis=1) - rc[i0]
    rows.append(dict(t=tq, truth_gap=round(float(z['gap'][k, i0].min()), 4),
                     visible_gap=round(float(d[vis].min()), 4) if vis.any() else None,
                     surviving_gap=round(float(d[keep].min()), 4) if keep.any() else None,
                     visible_pts=int(vis.sum()), surviving_pts=int(keep.sum())))
json.dump(dict(cell=cell.split('/')[-1], cp=cpn, shell=SHELL, dil=DIL, rows=rows), open(outp, 'w'), indent=1)
for r in rows: print(r)
