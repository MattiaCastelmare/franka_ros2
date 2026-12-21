#!/usr/bin/env python3
"""TPPC final campaign (box-aware copy of R4 render_prep.py): per cell, the episode start T0 (manifest t_start_sim) and the STATIC obstacles' ground-truth poses after T0
(truth.npz; static = displacement < 1 mm over the episode), as one JSON line. Runs IN THE CONTAINER.
usage: render_prep.py <cell_dir>"""
import json, os, sys
import numpy as np
rd = sys.argv[1]
man = json.load(open(os.path.join(rd, 'run_manifest_sim.json')))
t0, t1 = float(man['episode']['t_start_sim']), float(man['episode']['t_end_sim'])
z = np.load(os.path.join(rd, 'truth.npz'), allow_pickle=True)
t, p = z['t'], z['p']
he = z['obstacle_half_extents'] if 'obstacle_half_extents' in z.files else None
w = (t >= t0 + 0.2) & (t <= t1)
static, moving = [], []
for k in range(p.shape[1]):
    pk = p[w, k]
    disp = float(np.max(np.linalg.norm(pk - pk[0], axis=1))) if len(pk) else None
    (static if disp is not None and disp < 1e-3 else moving).append(dict(name=str(z['obstacle_names'][k]), xyz=pk[0].tolist(),
                                                                          r=float(z['obstacle_radius'][k]), disp=disp,
                                                                          half=(None if he is None or not np.all(np.isfinite(he[k])) or float(np.max(he[k])) <= 0 else he[k].tolist())))
print(json.dumps(dict(cell=os.path.basename(rd.rstrip('/')), t0=t0, t1=t1, static=static, moving=moving)))
