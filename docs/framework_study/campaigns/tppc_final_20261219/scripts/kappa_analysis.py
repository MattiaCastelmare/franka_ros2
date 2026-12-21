#!/usr/bin/env python3
"""TPPC final campaign, plan §7.3: coupling between the circulation direction c = J_pᵀt̂ and the obstacle rows. IN THE CONTAINER.

For every engaged tick (circulation row present, QP level 0) of a cell's tppc_study.pkl:
  κ_self  = cᵀa / (|c||a|)  with a = J_pᵀn̂ of the SAME control point (t̂ ⟂ n̂ in Cartesian space, but
            n̂ᵀJ_pJ_pᵀt̂ ≠ 0 in general). Sign: κ < 0 means a step of q̈ along +c lowers the CP's normal acceleration
            (pushes it toward the obstacle); κ > 0 means it also pushes away.
  κ_rows  = the same cosine against every obstacle HOCBF row aᵢ of the QP (all control points); its minimum is the
            worst leak into any obstacle barrier.
  leak    = aᵢᵀc / |c|² : normal-acceleration change of row i per unit of tangential-acceleration change produced
            by a step along c (the unconstrained v3 increment is exactly along c, since the Hessian block is I).
Plus, for the same ticks: the row's binding (s_c > 0), the circulation shortfall, and the obstacle slack.
usage: kappa_analysis.py <cell_dir> <out.json>
"""
import json, pickle, sys
import numpy as np
from franka_experiments.utils.cbf_state_rows import G_OBS

NV = 7
cell, outp = sys.argv[1].rstrip('/'), sys.argv[2]
T0 = json.load(open(cell + '/run_manifest_sim.json'))['episode']['t_start_sim']
K = dict(t=[], ks=[], kmin=[], kmax=[], leak_self=[], leak_min=[], bind=[], s_obs=[], w=[], hbar=[], same=[],
         kact=[], n_act=[])
with open(cell + '/tppc_study.pkl', 'rb') as fh:
    while True:
        try:
            r = pickle.load(fh)
        except (EOFError, pickle.UnpicklingError):
            break
        if r.get('kind') == 'header' or r.get('circ') is None or r['level'] != 0:
            continue
        t = r['t'] - T0
        if not (0.0 <= t <= 30.5):
            continue
        ci, g = r['circ'], r['geom']
        Jp = np.asarray(g[1], float); n = np.asarray(g[2], float); n /= np.linalg.norm(n)
        c = np.asarray(ci['c'], float); cn = float(np.linalg.norm(c))
        a = Jp.T @ n
        if cn < 1e-6 or np.linalg.norm(a) < 1e-6:
            continue
        ks = float(c @ a / (cn * np.linalg.norm(a)))
        rows, act = [], []
        y = r.get('y')
        if r['n_c']:
            Gm = np.asarray(r['G'], float)
            for i in np.flatnonzero(np.asarray(r['group']) == G_OBS):
                ai = -Gm[i, :NV]                                 # family row: -aᵢᵀq̈ - s ≤ hᵢ  ⇒ aᵢ = -G[i,:NV]
                na = float(np.linalg.norm(ai))
                if na > 1e-9:
                    rows.append((float(c @ ai / (cn * na)), float(c @ ai / cn ** 2)))
                    if y is not None and i < len(y) and abs(float(y[i])) > 1e-6:   # obstacle row active (dual ≠ 0)
                        act.append(float(c @ ai / (cn * na)))
        K['t'].append(t); K['ks'].append(ks); K['leak_self'].append(float(c @ a / cn ** 2))
        K['kmin'].append(min(x[0] for x in rows) if rows else np.nan)
        K['kmax'].append(max(x[0] for x in rows) if rows else np.nan)
        K['leak_min'].append(min(x[1] for x in rows) if rows else np.nan)
        K['kact'].append(min(act) if act else np.nan); K['n_act'].append(len(act))
        K['bind'].append(float((r.get('circ_sol') or {}).get('s_c', 0.0) or 0.0) > 1e-4)
        K['s_obs'].append(float(r['x'][NV + G_OBS]) if r.get('x') is not None else np.nan)
        K['w'].append(float(ci['w'])); K['hbar'].append(float(g[0]))
K = {k: np.asarray(v, float) for k, v in K.items()}


def st(x):
    x = x[np.isfinite(x)]
    if not len(x):
        return None
    q = np.percentile(x, [10, 25, 50, 75, 90])
    return dict(n=int(len(x)), mean=round(float(x.mean()), 3), p10=round(q[0], 3), p25=round(q[1], 3),
                median=round(q[2], 3), p75=round(q[3], 3), p90=round(q[4], 3), min=round(float(x.min()), 3),
                max=round(float(x.max()), 3))


b = K['bind'] > 0.5
near = K['hbar'] < 0.05
out = dict(cell=cell.split('/')[-1], ticks=int(len(K['t'])),
           kappa_self=st(K['ks']), kappa_self_abs_gt_0p3=round(float(np.mean(np.abs(K['ks']) > 0.3)), 3),
           kappa_self_lt_m0p3=round(float(np.mean(K['ks'] < -0.3)), 3),
           kappa_rows_min=st(K['kmin']), kappa_rows_min_lt_m0p3=round(float(np.nanmean(K['kmin'] < -0.3)), 3),
           active_obs_rows_frac=round(float(np.mean(K['n_act'] > 0)), 3),
           kappa_active_rows_min=st(K['kact']),
           kappa_active_rows_min_lt_m0p3=round(float(np.mean(K['kact'][np.isfinite(K['kact'])] < -0.3)), 3)
           if np.isfinite(K['kact']).any() else None,
           leak_self=st(K['leak_self']), leak_rows_min=st(K['leak_min']),
           binding_frac=round(float(b.mean()), 3),
           kappa_self_when_binding=st(K['ks'][b]), kappa_rows_min_when_binding=st(K['kmin'][b]),
           kappa_self_when_hbar_lt_5cm=st(K['ks'][near]),
           s_obs_when_binding_and_kmin_lt_m0p3=st(K['s_obs'][b & (K['kmin'] < -0.3)]),
           s_obs_when_binding_and_kmin_ge_m0p3=st(K['s_obs'][b & (K['kmin'] >= -0.3)]))
json.dump(out, open(outp, 'w'), indent=1)
np.savez_compressed(outp.replace('.json', '.npz'), **K)
print(json.dumps({k: out[k] for k in ('cell', 'ticks', 'kappa_self', 'kappa_self_lt_m0p3', 'kappa_rows_min_lt_m0p3',
                                      'binding_frac', 'kappa_self_when_binding')}))
