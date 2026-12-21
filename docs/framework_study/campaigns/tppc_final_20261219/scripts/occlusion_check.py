#!/usr/bin/env python3
"""TPPC final campaign, plan §7.1 (sphere or axis-aligned box): is the truth-nearest obstacle point visible to the depth camera? IN THE CONTAINER.

For a control point and a list of episode times: the truth-nearest point of the (spherical) obstacle to the CP, whether
it faces the camera (front hemisphere as seen from the camera centre; self-occlusion by the obstacle only, the arm's
own occlusion is not modelled), and the gap to the nearest VISIBLE surface point, i.e. the best any single-view depth
measurement could report. Camera centre = the sim depth frame of the `diag` scene (camera_extrinsics_diag.yaml).
usage: occlusion_check.py <cell_dir> <cp_label> <t1,t2,...> <out.json>
"""
import json, sys
import numpy as np
MINCOS = float(sys.argv[sys.argv.index('--mincos') + 1]) if '--mincos' in sys.argv else 0.0   # 0.2 = 78 deg incidence

CAM = np.array([1.993009, 0.032024, 1.080394])
cell, cpn, tl, outp = sys.argv[1].rstrip('/'), sys.argv[2], [float(x) for x in sys.argv[3].split(',')], sys.argv[4]
z = np.load(cell + '/truth.npz', allow_pickle=True)
T0 = json.load(open(cell + '/run_manifest_sim.json'))['episode']['t_start_sim']
lab = list(z['labels']); i = lab.index(cpn)
R = float(z['obstacle_radius'][0]); rc = float(z['cp_radius'][i])
he = z['obstacle_half_extents'][0] if 'obstacle_half_extents' in z.files else None
BOX = he is not None and np.all(np.isfinite(he)) and float(np.max(he)) > 0
if BOX:                                   # box: dense grid on the 6 faces, outward face normals (final campaign)
    he = np.asarray(he, float); g = np.linspace(-1, 1, 121); A_, B_ = np.meshgrid(g, g); A_, B_ = A_.ravel(), B_.ravel()
    S_, U_ = [], []
    for ax in range(3):
        o1, o2 = [k for k in range(3) if k != ax]
        for sg in (-1.0, 1.0):
            P_ = np.zeros((len(A_), 3)); P_[:, ax] = sg * he[ax]; P_[:, o1] = A_ * he[o1]; P_[:, o2] = B_ * he[o2]
            N_ = np.zeros((len(A_), 3)); N_[:, ax] = sg
            S_.append(P_); U_.append(N_)
    S_, U_ = np.vstack(S_), np.vstack(U_)
else:
    u = np.random.default_rng(0).normal(size=(200000, 3)); u /= np.linalg.norm(u, axis=1, keepdims=True)
rows = []
for tq in tl:
    k = int(np.argmin(np.abs(z['t'] - T0 - tq)))
    cp, p = z['cp'][k, i], z['p'][k, 0]
    if BOX:
        s, u = p + S_, U_
    else:
        s = p + R * u
    vc_ = CAM - s; vis = (vc_ * u).sum(1) > MINCOS * np.linalg.norm(vc_, axis=1)   # MINCOS > 0 drops grazing surfaces
    d = np.linalg.norm(s - cp, axis=1) - rc
    j = int(np.argmin(d)); jv = int(np.flatnonzero(vis)[np.argmin(d[vis])])
    los = (CAM - s[j]) / np.linalg.norm(CAM - s[j])
    rows.append(dict(t=tq, truth_gap=round(float(d[j]), 4), nearest_visible=bool(vis[j]),
                     visible_gap=round(float(d[jv]), 4), excess=round(float(d[jv] - d[j]), 4),
                     normal_to_camera_deg=round(float(np.degrees(np.arccos(np.clip(los @ u[j], -1, 1)))), 1)))
json.dump(dict(cell=cell.split('/')[-1], cp=cpn, camera=CAM.tolist(), rows=rows), open(outp, 'w'), indent=1)
print(json.dumps(rows))
