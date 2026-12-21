#!/usr/bin/env python3
"""TPPC final campaign, plan §7.1: is the obstacle inside the depth self-filter's blind shell (F-8-21)? IN THE CONTAINER.

Approximation from truth only (no image): seen from the camera centre, the obstacle centre is 'inside the arm's
silhouette' when some control point's line of sight is within (CP radius + obstacle radius + dilation) of the
obstacle's, angularly; it is 'in the blind shell' when, in addition, the obstacle surface is in FRONT of that CP
by less than depth_gate_bias + depth_gate_tol = 0.16 m (fr3_complete.yaml). Such pixels are deleted as robot
(F-8-21), so the obstacle can disappear from perception while the arm approaches it from behind (camera view).
usage: blindshell_check.py <cell_dir> <t1,t2,...> <out.json> [--shell 0.16 --dil 0.02]"""
import json, sys
import numpy as np
CAM = np.array([1.993009, 0.032024, 1.080394])
cell, tl, outp = sys.argv[1].rstrip('/'), [float(x) for x in sys.argv[2].split(',')], sys.argv[3]
SHELL = float(sys.argv[sys.argv.index('--shell') + 1]) if '--shell' in sys.argv else 0.16
DIL = float(sys.argv[sys.argv.index('--dil') + 1]) if '--dil' in sys.argv else 0.02
z = np.load(cell + '/truth.npz', allow_pickle=True)
T0 = json.load(open(cell + '/run_manifest_sim.json'))['episode']['t_start_sim']
lab = list(z['labels']); rc = z['cp_radius']; R = float(z['obstacle_radius'][0])
rows = []
for tq in tl:
    k = int(np.argmin(np.abs(z['t'] - T0 - tq)))
    o = z['p'][k, 0]; do = np.linalg.norm(o - CAM); uo = (o - CAM) / do
    hits = []
    for i, l in enumerate(lab):
        c = z['cp'][k, i]; dc = np.linalg.norm(c - CAM); uc = (c - CAM) / dc
        ang = float(np.arccos(np.clip(uo @ uc, -1, 1)))
        lateral = ang * min(do, dc)                       # metric separation of the two lines of sight
        overlap = lateral < rc[i] + R + DIL
        front = (dc - rc[i]) - (do - R)                    # >0: obstacle's near surface in front of the CP's surface
        if overlap and 0.0 < front < SHELL:
            hits.append(dict(cp=l, lateral=round(float(lateral), 3), front=round(float(front), 3)))
    rows.append(dict(t=tq, truth_min_gap=round(float(z['gap'][k].min()), 4), in_shell=bool(hits), hits=hits))
json.dump(dict(cell=cell.split('/')[-1], shell=SHELL, dil=DIL, rows=rows), open(outp, 'w'), indent=1)
for r in rows: print(r['t'], r['truth_min_gap'], r['in_shell'], [(h['cp'], h['lateral'], h['front']) for h in r['hits']][:4])
